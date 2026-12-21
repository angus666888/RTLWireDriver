//
//  RTLWireDriver.cpp
//  RTLWireDriver
//
//  Complete Phase 1 + 2 + 3 implementation:
//  - IOEthernetController lifecycle, PCIe BAR mapping, MSI + Filter interrupt
//  - AppleVTD-safe Tx/Rx DMA rings with Checksum Offload, TSO v2, 802.1Q VLAN
//  - Unified PHY / Clause 45 MMD / GPHY OCP 10M..5G auto-negotiation & EEE
//  - Linux r8169_firmware.c micro-patch engine & per-chip stability patches
//  - Multicast CRC32 hash filter, Jumbo Frames (up to 9000 MTU), Coalescing,
//    LTR, PCIe ASPM L1 + CLKREQ#, and Sleep/Wake (D3<->D0) full state recovery.
//

#include "RTLWireDriver.hpp"

#include <IOKit/IOLib.h>
#include <IOKit/IOKitKeys.h>
#include <libkern/OSByteOrder.h>
#include <pexpert/pexpert.h>

#define super IOEthernetController
OSDefineMetaClassAndStructors(RTLWireDriver, IOEthernetController)

namespace {

static constexpr uint32_t kWatchdogIntervalMs = 4000U;
static constexpr uint32_t kMaxJumboMtu        = 9000U;

static IOPMPowerState kRTLPowerStates[kRTLPowerStateCount] = {
    // kRTLPowerStateOff (D3 / Sleep)
    {
        kIOPMPowerStateVersion1,
        0,
        0,
        0,
        0, 0, 0, 0, 0, 0, 0, 0
    },
    // kRTLPowerStateOn (D0 / Active)
    {
        kIOPMPowerStateVersion1,
        kIOPMDeviceUsable | kIOPMPowerOn,
        kIOPMPowerOn,
        kIOPMPowerOn,
        0, 0, 0, 0, 0, 0, 0, 0
    }
};

static const char *familyToString(RTLChipFamily family) {
    switch (family) {
        case RTLChipFamily::RTL810x: return "RTL810x (100M PCIe)";
        case RTLChipFamily::RTL8168: return "RTL8168/8111 (1G PCIe)";
        case RTLChipFamily::RTL8125: return "RTL8125 (2.5G PCIe)";
        case RTLChipFamily::RTL8126: return "RTL8126 (5G PCIe)";
        default:                     return "Unknown";
    }
}

} // anonymous namespace

// ============================================================================
// IOService Lifecycle
// ============================================================================

bool RTLWireDriver::init(OSDictionary *properties) {
    if (!super::init(properties)) {
        return false;
    }

    bzero(&fMacAddress, sizeof(fMacAddress));
    for (uint32_t i = 0; i < kRTLMediumCount; ++i) {
        fMediumTable[i] = nullptr;
    }

    return true;
}

void RTLWireDriver::free() {
    if (fIfnet) {
        ifnet_release(fIfnet);
        fIfnet = nullptr;
    }
    fDmaRing.cleanup();
    OSSafeReleaseNULL(fMediumDict);
    OSSafeReleaseNULL(fWatchdogTimer);
    OSSafeReleaseNULL(fIntrSource);
    OSSafeReleaseNULL(fWorkLoop);
    OSSafeReleaseNULL(fMmioMap);
    fHal.cleanup();
    fPciDevice = nullptr;

    super::free();
}

bool RTLWireDriver::start(IOService *provider) {
    if (!super::start(provider)) {
        RTL_ERR("super::start failed");
        return false;
    }

    fPciDevice = OSDynamicCast(IOPCIDevice, provider);
    if (!fPciDevice) {
        RTL_ERR("Provider is not an IOPCIDevice");
        return false;
    }

    if (!fPciDevice->open(this)) {
        RTL_ERR("Failed to open IOPCIDevice");
        fPciDevice = nullptr;
        return false;
    }

    loadConfiguration();

    // Enable Bus Master & MMIO, disable legacy I/O space
    fPciDevice->setBusMasterEnable(true);
    fPciDevice->setMemoryEnable(true);
    fPciDevice->setIOEnable(false);
    fPciDevice->enablePCIPowerManagement();

    if (!mapDeviceRegisters()) {
        RTL_ERR("Failed to map PCIe MMIO BAR");
        goto fail;
    }

    if (!fHal.init(fPciDevice, fMmioMap, fConfig)) {
        RTL_ERR("HAL initialization failed");
        goto fail;
    }

    if (!fHal.identifyChip()) {
        RTL_ERR("Chip identification failed");
        goto fail;
    }

    fPhy.init(&fHal, fConfig);

    if (!fHal.readMacAddress(fMacAddress.bytes)) {
        RTL_ERR("Unable to read valid hardware MAC address");
        goto fail;
    }

    // Allocate AppleVTD-safe Tx/Rx DMA rings & IOMMU-mapped buffer pools
    if (!fDmaRing.init(fMtu, fConfig.debugLog)) {
        RTL_ERR("Failed to allocate AppleVTD-safe DMA rings");
        goto fail;
    }

    // Initial clean reset + firmware patches + quiescent ASPM L1 state
    if (!fHal.softReset()) {
        RTL_ERR("Initial hardware soft reset failed");
        goto fail;
    }

    RTLFirmware::applyChipPatches(fHal, fPhy, fConfig.debugLog);
    fHal.writeMacAddress(fMacAddress.bytes);
    fHal.disableInterrupts();
    fHal.configureWol(false);
    fHal.setAspmClkReqEnable(fConfig.enableASPM);

    if (!setupInterrupts()) {
        RTL_ERR("Failed to set up interrupt event source");
        goto fail;
    }

    fWatchdogTimer = IOTimerEventSource::timerEventSource(this, &RTLWireDriver::watchdogTimeout);
    if (!fWatchdogTimer || fWorkLoop->addEventSource(fWatchdogTimer) != kIOReturnSuccess) {
        RTL_ERR("Failed to create or attach watchdog timer");
        goto fail;
    }

    if (!createMediumDictionary()) {
        RTL_ERR("Failed to publish IONetworkMedium dictionary");
        goto fail;
    }

    publishDiagnosticProperties();

    if (!attachInterface(reinterpret_cast<IONetworkInterface **>(&fNetif), true)) {
        RTL_ERR("attachInterface failed");
        goto fail;
    }

    RTL_LOG("Started %s [MAC=%02x:%02x:%02x:%02x:%02x:%02x, IRQ=%s, ASPM=%s, EEE=%s]",
            fHal.getChipName(),
            fMacAddress.bytes[0], fMacAddress.bytes[1], fMacAddress.bytes[2],
            fMacAddress.bytes[3], fMacAddress.bytes[4], fMacAddress.bytes[5],
            fUsingMsi ? "MSI" : "INTx",
            fHal.isAspmActive() ? "L1+CLKREQ" : "Off",
            fConfig.enableEEE ? "On" : "Off");

    registerService();
    return true;

fail:
    stop(provider);
    return false;
}

void RTLWireDriver::stop(IOService *provider) {
    if (fIfnet) {
        ifnet_release(fIfnet);
        fIfnet = nullptr;
    }
    if (fNetif) {
        detachInterface(fNetif);
        OSSafeReleaseNULL(fNetif);
    }

    if (fWatchdogTimer) {
        fWatchdogTimer->cancelTimeout();
        fWatchdogArmed = false;
        if (fWorkLoop) {
            fWorkLoop->removeEventSource(fWatchdogTimer);
        }
        OSSafeReleaseNULL(fWatchdogTimer);
    }

    if (fIntrSource) {
        fIntrSource->disable();
        if (fWorkLoop) {
            fWorkLoop->removeEventSource(fIntrSource);
        }
        OSSafeReleaseNULL(fIntrSource);
    }

    if (fHal.isInitialized()) {
        fHal.disableInterrupts();
        fHal.stopTxRx();
        fHal.cleanup();
    }

    fDmaRing.cleanup();
    OSSafeReleaseNULL(fMediumDict);
    OSSafeReleaseNULL(fMmioMap);

    if (fPciDevice) {
        if (fPciDevice->isOpen(this)) {
            fPciDevice->close(this);
        }
        fPciDevice = nullptr;
    }

    super::stop(provider);
}

// ============================================================================
// Configuration & Hardware Setup Helpers
// ============================================================================

bool RTLWireDriver::readConfigBool(const char *propName, const char *bootArgName, bool defaultVal) const {
    bool result = defaultVal;

    // 1. Info.plist driver personality
    if (OSBoolean *b = OSDynamicCast(OSBoolean, getProperty(propName))) {
        result = b->getValue();
    } else if (OSNumber *n = OSDynamicCast(OSNumber, getProperty(propName))) {
        result = (n->unsigned32BitValue() != 0);
    }

    // 2. OpenCore DeviceProperties on IOPCIDevice provider
    if (fPciDevice) {
        if (OSObject *devProp = fPciDevice->getProperty(propName)) {
            if (OSBoolean *b = OSDynamicCast(OSBoolean, devProp)) {
                result = b->getValue();
            } else if (OSNumber *n = OSDynamicCast(OSNumber, devProp)) {
                result = (n->unsigned32BitValue() != 0);
            } else if (OSData *d = OSDynamicCast(OSData, devProp)) {
                const uint32_t len = d->getLength();
                const uint8_t *bytes = static_cast<const uint8_t *>(d->getBytesNoCopy());
                if (bytes && len >= 1) {
                    result = (bytes[0] != 0);
                }
            }
        }
    }

    // 3. Kernel boot-args override (highest precedence)
    if (bootArgName) {
        int32_t bootVal = 0;
        if (PE_parse_boot_argn(bootArgName, &bootVal, sizeof(bootVal))) {
            result = (bootVal != 0);
        }
    }

    return result;
}

void RTLWireDriver::loadConfiguration() {
    fConfig.enableASPM  = readConfigBool("EnableASPM",  "rtlwire_aspm",  true);
    fConfig.enableClkPM = readConfigBool("EnableClkPM", "rtlwire_clkpm", false);
    fConfig.enableEEE  = readConfigBool("EnableEEE",  "rtlwire_eee",  false);
    fConfig.enableLTR  = readConfigBool("EnableLTR",  "rtlwire_ltr",  true);
    fConfig.enableMSI  = readConfigBool("EnableMSI",  "rtlwire_msi",  true);
    fConfig.enableWOL  = readConfigBool("EnableWOL",  "rtlwire_wol",  false);
    fConfig.debugLog   = readConfigBool("DebugLog",   "rtlwire_debug", false);
}

bool RTLWireDriver::mapDeviceRegisters() {
    static constexpr UInt8 kCandidateBars[] = {
        kIOPCIConfigBaseAddress2,
        kIOPCIConfigBaseAddress0,
        kIOPCIConfigBaseAddress4
    };

    for (UInt8 bar : kCandidateBars) {
        IODeviceMemory *mem = fPciDevice->getDeviceMemoryWithRegister(bar);
        if (!mem || mem->getLength() < 0x100) {
            continue;
        }

        IOMemoryMap *map = fPciDevice->mapDeviceMemoryWithRegister(bar);
        if (map && map->getVirtualAddress() != 0) {
            fMmioMap = map;
            RTL_DBG(fConfig.debugLog, "Mapped MMIO BAR 0x%02x (len=%llu bytes)",
                    bar, static_cast<unsigned long long>(map->getLength()));
            return true;
        }
        OSSafeReleaseNULL(map);
    }

    return false;
}

bool RTLWireDriver::setupInterrupts() {
    if (!fWorkLoop) {
        return false;
    }

    int selectedIndex = 0;
    fUsingMsi = false;

    if (fConfig.enableMSI) {
        for (int idx = 0; idx < 16; ++idx) {
            int intType = 0;
            if (fPciDevice->getInterruptType(idx, &intType) != kIOReturnSuccess) {
                break;
            }
            if ((intType & kIOInterruptTypePCIMessaged) != 0) {
                selectedIndex = idx;
                fUsingMsi = true;
                break;
            }
        }
    }

    fIntrSource = IOFilterInterruptEventSource::filterInterruptEventSource(
        this,
        &RTLWireDriver::interruptOccurred,
        &RTLWireDriver::interruptFilter,
        fPciDevice,
        selectedIndex);

    if (!fIntrSource) {
        RTL_ERR("filterInterruptEventSource failed (index=%d)", selectedIndex);
        return false;
    }

    if (fWorkLoop->addEventSource(fIntrSource) != kIOReturnSuccess) {
        RTL_ERR("Failed to add interrupt source to workloop");
        OSSafeReleaseNULL(fIntrSource);
        return false;
    }

    return true;
}

void RTLWireDriver::addMediumEntry(OSDictionary *dict,
                                   RTLMediumIndex index,
                                   IOMediumType type,
                                   UInt64 speedBps) {
    IONetworkMedium *medium = IONetworkMedium::medium(type, speedBps, 0, index);
    if (!medium) {
        return;
    }
    if (IONetworkMedium::addMedium(dict, medium)) {
        fMediumTable[index] = medium;
    }
    medium->release();
}

bool RTLWireDriver::createMediumDictionary() {
    fMediumDict = OSDictionary::withCapacity(kRTLMediumCount);
    if (!fMediumDict) {
        return false;
    }

    const uint32_t maxSpeed = fHal.getMaxSpeedMbps();

    addMediumEntry(fMediumDict, kRTLMediumAuto,    kIOMediumEthernetAuto, 0);
    addMediumEntry(fMediumDict, kRTLMedium10Half,  kIOMediumEthernet10BaseT | kIOMediumOptionHalfDuplex, 10ULL * 1000000ULL);
    addMediumEntry(fMediumDict, kRTLMedium10Full,  kIOMediumEthernet10BaseT | kIOMediumOptionFullDuplex, 10ULL * 1000000ULL);
    addMediumEntry(fMediumDict, kRTLMedium100Half, kIOMediumEthernet100BaseTX | kIOMediumOptionHalfDuplex, 100ULL * 1000000ULL);
    addMediumEntry(fMediumDict, kRTLMedium100Full, kIOMediumEthernet100BaseTX | kIOMediumOptionFullDuplex, 100ULL * 1000000ULL);

    if (maxSpeed >= 1000) {
        addMediumEntry(fMediumDict, kRTLMedium1000Full, kIOMediumEthernet1000BaseT | kIOMediumOptionFullDuplex, 1000ULL * 1000000ULL);
    }
    if (maxSpeed >= 2500) {
        addMediumEntry(fMediumDict, kRTLMedium2500Full, kIOMediumEthernet2500BaseT | kIOMediumOptionFullDuplex, 2500ULL * 1000000ULL);
    }
    if (maxSpeed >= 5000) {
        addMediumEntry(fMediumDict, kRTLMedium5000Full, kIOMediumEthernet5000BaseT | kIOMediumOptionFullDuplex, 5000ULL * 1000000ULL);
    }

    if (!publishMediumDictionary(fMediumDict)) {
        return false;
    }

    fSelectedMediumIdx = kRTLMediumAuto;
    setSelectedMedium(fMediumTable[kRTLMediumAuto]);
    return true;
}

void RTLWireDriver::publishDiagnosticProperties() {
    setProperty("RTLChipName", fHal.getChipName());
    setProperty("RTLChipFamily", familyToString(fHal.getChipFamily()));
    setProperty("RTLMacVersion", static_cast<unsigned long long>(fHal.getMacVersion()), 32);
    setProperty("RTLXid", static_cast<unsigned long long>(fHal.getXid()), 32);
    setProperty("RTLMaxSpeedMbps", static_cast<unsigned long long>(fHal.getMaxSpeedMbps()), 32);
    setProperty("RTLInterruptMode", fUsingMsi ? "MSI" : "INTx");
    setProperty("RTLASPMConfigured", fConfig.enableASPM);
    setProperty("RTLASPMActive", fHal.isAspmActive());
    setProperty("RTLClkPMActive", fHal.isClkPmActive());
    setProperty("RTLEEEConfigured", fConfig.enableEEE);
    setProperty("RTLLTRConfigured", fConfig.enableLTR);
    setProperty("RTLAppleVTDSafe", true);
}

// ============================================================================
// Hardware Bring-Up, Multicast Filter & Recovery
// ============================================================================

bool RTLWireDriver::bringUpHardware() {
    if (!fHal.isInitialized() || !fDmaRing.isAllocated()) {
        return false;
    }

    // 1. Disable ASPM during reset & register programming (Linux r8169 order)
    fHal.setAspmClkReqEnable(false);

    if (!fHal.softReset()) {
        RTL_ERR("bringUpHardware: softReset failed");
        return false;
    }

    // 2. Apply embedded per-chip firmware & PHY stability patches
    RTLFirmware::applyChipPatches(fHal, fPhy, fConfig.debugLog);

    // 3. Program MAC address & reset DMA descriptor rings
    fHal.writeMacAddress(fMacAddress.bytes);
    fDmaRing.resetRings();

    // 4. Configure DMA ring IOVAs, Tx/Rx burst, Jumbo, Coalescing & LTR
    fHal.configureDmaRegisters(fDmaRing.getTxRingIova(), fDmaRing.getRxRingIova(), fMtu);

    // 5. Restore multicast hash table & Rx accept mode
    applyMulticastAndRxMode();

    // 6. Enable MAC Tx/Rx engines
    fHal.startTxRx();

    // 7. Power up PHY, apply EEE & configure medium negotiation
    fPhy.powerUp();
    fPhy.configureMedium(fSelectedMediumIdx);

    // 8. Re-arm PCIe ASPM L1 + CLKREQ# + Exit-L1 now that hardware is active
    const bool useClkPm = fConfig.enableClkPM || !fHal.isLinkUp();
    fHal.setAspmClkReqEnable(fConfig.enableASPM, useClkPm);
    setProperty("RTLASPMActive", fHal.isAspmActive());
    setProperty("RTLClkPMActive", fHal.isClkPmActive());

    // 9. Enable full interrupt mask (Rx/Tx/Link/Error)
    fIntrMask = fHal.getDefaultInterruptMask();
    __atomic_store_n(&fPendingIntrStatus, 0U, __ATOMIC_RELEASE);

    if (fIntrSource) {
        fIntrSource->enable();
    }
    fHal.enableInterrupts(fIntrMask);

    return true;
}

void RTLWireDriver::recoverHardware() {
    RTL_ERR("Recovering hardware after PCIe/Tx error...");

    if (IOOutputQueue *queue = getOutputQueue()) {
        queue->stop();
    }

    if (fWatchdogTimer) {
        fWatchdogTimer->cancelTimeout();
        fWatchdogArmed = false;
    }
    if (fIntrSource) {
        fIntrSource->disable();
    }

    fHal.disableInterrupts();
    fHal.stopTxRx();

    if (bringUpHardware()) {
        updateLinkStatus();
        if (IOOutputQueue *queue = getOutputQueue()) {
            queue->start();
        }
    }
}

uint32_t RTLWireDriver::etherCrc32(const uint8_t *data, uint32_t len) {
    // IEEE 802.3 big-endian CRC32 (matches Linux ether_crc for Realtek MAR0/MAR4)
    uint32_t crc = 0xFFFFFFFFU;
    for (uint32_t i = 0; i < len; ++i) {
        uint8_t cur = data[i];
        for (int bit = 0; bit < 8; ++bit) {
            const uint32_t carry = ((crc >> 31) ^ (cur & 1U)) & 1U;
            crc <<= 1;
            if (carry) {
                crc ^= 0x04C11DB7U;
            }
            cur >>= 1;
        }
    }
    return crc;
}

void RTLWireDriver::applyMulticastAndRxMode() {
    if (!fHal.isInitialized()) {
        return;
    }

    if (fPromiscuous || fAllMulticast) {
        fHal.setMulticastFilter(0xFFFFFFFFU, 0xFFFFFFFFU);
    } else {
        // Realtek PCIe MACs (8168/8125/8126) expect byte-swapped & inverted register order
        const uint32_t mar0 = OSSwapInt32(fMulticastFilter[1]);
        const uint32_t mar4 = OSSwapInt32(fMulticastFilter[0]);
        fHal.setMulticastFilter(mar0, mar4);
    }

    const bool hasMulticast = (fMulticastFilter[0] != 0 || fMulticastFilter[1] != 0);
    fHal.setRxMode(fPromiscuous, fAllMulticast, hasMulticast);
}


void RTLWireDriver::recordRxIfnetStats(uint64_t packets, uint64_t bytes, uint64_t errors) {
    if (packets == 0 && bytes == 0 && errors == 0) {
        return;
    }
    if (!fIfnet && fNetif) {
        char ifName[32] {};
        const char *prefix = fNetif->getNamePrefix();
        if (prefix) {
            snprintf(ifName, sizeof(ifName), "%s%u", prefix, static_cast<unsigned>(fNetif->getUnitNumber()));
            ifnet_t found = nullptr;
            if (ifnet_find_by_name(ifName, &found) == 0 && found != nullptr) {
                fIfnet = found;
            }
        }
    }
    if (fIfnet) {
        ifnet_stat_increment_in(fIfnet, packets, bytes, errors);
    }
}

// ============================================================================
// WorkLoop & Interface Configuration
// ============================================================================

bool RTLWireDriver::createWorkLoop() {
    fWorkLoop = IOWorkLoop::workLoop();
    return (fWorkLoop != nullptr);
}

IOWorkLoop *RTLWireDriver::getWorkLoop() const {
    return fWorkLoop;
}

IOOutputQueue *RTLWireDriver::createOutputQueue() {
    return IOBasicOutputQueue::withTarget(this, RTLDmaRing::kTxDescCount * 2U);
}

bool RTLWireDriver::configureInterface(IONetworkInterface *interface) {
    if (!super::configureInterface(interface)) {
        return false;
    }

    IONetworkData *data = interface->getNetworkData(kIONetworkStatsKey);
    if (data) {
        fNetStats = static_cast<IONetworkStats *>(const_cast<void *>(data->getBuffer()));
    }

    data = interface->getNetworkData(kIOEthernetStatsKey);
    if (data) {
        fEtherStats = static_cast<IOEthernetStats *>(const_cast<void *>(data->getBuffer()));
    }

    return true;
}

// ============================================================================
// Enable / Disable & Data-Path (Tx)
// ============================================================================

IOReturn RTLWireDriver::enable(IONetworkInterface *netif) {
    (void)netif;
    if (fNetifEnabled) {
        return kIOReturnSuccess;
    }

    if (fCurrentPowerState != kRTLPowerStateOn) {
        RTL_DBG(fConfig.debugLog, "enable() deferred while power state is Off");
        return kIOReturnNotReady;
    }

    if (!bringUpHardware()) {
        return kIOReturnIOError;
    }

    __atomic_store_n(&fNetifEnabled, true, __ATOMIC_RELEASE);
    updateLinkStatus();

    // If link is still negotiating at cold boot (e.g. 2.5GBASE-T), poll briefly
    // for up to 5s so we never miss the initial Link UP transition.
    if (!fLinkUp && fWatchdogTimer) {
        fLinkPollRetries = 5U;
        fWatchdogTimer->setTimeoutMS(1000U);
        fWatchdogArmed = true;
    }

    if (IOOutputQueue *queue = getOutputQueue()) {
        queue->setCapacity(RTLDmaRing::kTxDescCount * 2U);
        queue->start();
    }

    RTL_DBG(fConfig.debugLog, "Interface enabled");
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::disable(IONetworkInterface *netif) {
    (void)netif;
    if (!fNetifEnabled) {
        return kIOReturnSuccess;
    }

    if (IOOutputQueue *queue = getOutputQueue()) {
        queue->stop();
        queue->setCapacity(0);
        queue->flush();
    }

    fNetifEnabled = false;

    if (fWatchdogTimer) {
        fWatchdogTimer->cancelTimeout();
        fWatchdogArmed = false;
    }

    if (fIntrSource) {
        fIntrSource->disable();
    }

    fHal.disableInterrupts();
    fHal.stopTxRx();
    fDmaRing.resetRings();

    // Keep ASPM L1 + CLKREQ# enabled when interface is down so CPU Package C-states stay deep
    fHal.setAspmClkReqEnable(fConfig.enableASPM);

    fLinkUp = false;
    setLinkStatus(kIONetworkLinkValid);

    RTL_DBG(fConfig.debugLog, "Interface disabled");
    return kIOReturnSuccess;
}

UInt32 RTLWireDriver::outputPacket(mbuf_t m, void *param) {
    (void)param;
    if (!m) {
        return kIOReturnOutputDropped;
    }

    if (!__atomic_load_n(&fNetifEnabled, __ATOMIC_ACQUIRE) ||
        !__atomic_load_n(&fLinkUp, __ATOMIC_ACQUIRE) ||
        __atomic_load_n(&fCurrentPowerState, __ATOMIC_ACQUIRE) != kRTLPowerStateOn) {
        freePacket(m);
        return kIOReturnOutputDropped;
    }

    UInt32 csumDemand = 0;
    getChecksumDemand(m, kChecksumFamilyTCPIP, &csumDemand);

    mbuf_tso_request_flags_t tsoFlags = 0;
    u_int32_t tsoMss = 0;
    (void)mbuf_get_tso_requested(m, &tsoFlags, &tsoMss);

    u_int16_t vlanTag = 0;
    const bool hasVlan = (mbuf_get_vlan_tag(m, &vlanTag) == 0);

    const UInt32 result = fDmaRing.transmitPacket(
        m, fHal, csumDemand, tsoFlags, tsoMss, hasVlan, vlanTag, fNetStats);

    if (result == kIOReturnOutputSuccess || result == kIOReturnOutputDropped) {
        freePacket(m);
    }
    // On kIOReturnOutputStall: do NOT free m; IOOutputQueue will retry when TxOK services the queue

    return result;
}

void RTLWireDriver::getPacketBufferConstraints(IOPacketBufferConstraints *constraints) const {
    if (!constraints) {
        return;
    }
    constraints->alignStart  = kIOPacketBufferAlign1;
    constraints->alignLength = kIOPacketBufferAlign1;
}

// ============================================================================
// Metadata, Medium, Address, Multicast, Jumbo & Offloads
// ============================================================================

const OSString *RTLWireDriver::newVendorString() const {
    return OSString::withCString("Realtek");
}

const OSString *RTLWireDriver::newModelString() const {
    return OSString::withCString(fHal.getChipName());
}

IOReturn RTLWireDriver::selectMedium(const IONetworkMedium *medium) {
    if (!medium) {
        medium = fMediumTable[kRTLMediumAuto];
    }
    if (!medium) {
        return kIOReturnUnsupported;
    }

    const uint32_t idx = medium->getIndex();
    if (idx >= kRTLMediumCount) {
        return kIOReturnBadArgument;
    }

    fSelectedMediumIdx = static_cast<RTLMediumIndex>(idx);
    setSelectedMedium(medium);

    if (fNetifEnabled && fCurrentPowerState == kRTLPowerStateOn) {
        fPhy.configureMedium(fSelectedMediumIdx);
        updateLinkStatus();
    }

    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::getHardwareAddress(IOEthernetAddress *addr) {
    if (!addr) {
        return kIOReturnBadArgument;
    }
    bcopy(&fMacAddress, addr, sizeof(IOEthernetAddress));
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::setHardwareAddress(const IOEthernetAddress *addr) {
    if (!addr) {
        return kIOReturnBadArgument;
    }
    bcopy(addr, &fMacAddress, sizeof(IOEthernetAddress));
    if (fHal.isInitialized()) {
        fHal.writeMacAddress(fMacAddress.bytes);
    }
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::setPromiscuousMode(bool active) {
    fPromiscuous = active;
    applyMulticastAndRxMode();
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::setMulticastMode(bool active) {
    fAllMulticast = active;
    applyMulticastAndRxMode();
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::setMulticastList(IOEthernetAddress *addrs, UInt32 count) {
    fMulticastFilter[0] = 0;
    fMulticastFilter[1] = 0;

    if (addrs && count > 0) {
        for (UInt32 i = 0; i < count; ++i) {
            const uint32_t crc = etherCrc32(addrs[i].bytes, kIOEthernetAddressSize);
            // Realtek uses the upper 6 bits of the non-inverted Ethernet CRC
            const uint32_t bit = (crc >> 26) & 0x3FU;
            fMulticastFilter[bit >> 5] |= (1U << (bit & 31U));
        }
    }

    applyMulticastAndRxMode();
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::getMaxPacketSize(UInt32 *maxSize) const {
    if (!maxSize) {
        return kIOReturnBadArgument;
    }
    *maxSize = fMtu + kIOEthernetCRCSize + 14U;
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::getMinPacketSize(UInt32 *minSize) const {
    if (!minSize) {
        return kIOReturnBadArgument;
    }
    *minSize = kIOEthernetMinPacketSize;
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::setMaxPacketSize(UInt32 maxSize) {
    if (maxSize < kIOEthernetMaxPacketSize) {
        return kIOReturnBadArgument;
    }

    const uint32_t newMtu = maxSize - (kIOEthernetCRCSize + 14U);
    if (newMtu > 1500U && (!rtlSupportsJumbo(fHal.getMacVersion(), fHal.getChipFamily()) || newMtu > kMaxJumboMtu)) {
        return kIOReturnUnsupported;
    }

    if (newMtu == fMtu) {
        return kIOReturnSuccess;
    }

    const bool wasEnabled = fNetifEnabled;
    if (wasEnabled) {
        if (IOOutputQueue *queue = getOutputQueue()) {
            queue->stop();
        }
        if (fIntrSource) {
            fIntrSource->disable();
        }
        fHal.disableInterrupts();
        fHal.stopTxRx();
    }

    if (!fDmaRing.resizeRxBuffers(newMtu)) {
        return kIOReturnNoMemory;
    }

    fMtu = newMtu;

    if (wasEnabled) {
        bringUpHardware();
        updateLinkStatus();
        if (IOOutputQueue *queue = getOutputQueue()) {
            queue->start();
        }
    }

    RTL_LOG("Updated MTU to %u bytes (maxPacketSize=%u)", fMtu, maxSize);
    return kIOReturnSuccess;
}

UInt32 RTLWireDriver::getFeatures() const {
    UInt32 features = kIONetworkFeatureMultiPages | kIONetworkFeatureHardwareVlan;
    if (rtlUsesTxDescV2(fHal.getMacVersion())) {
        features |= kIONetworkFeatureTSOIPv4 | kIONetworkFeatureTSOIPv6;
    }
    return features;
}

IOReturn RTLWireDriver::getChecksumSupport(UInt32 *checksumMask,
                                           UInt32 checksumFamily,
                                           bool isOutput) {
    if (!checksumMask) {
        return kIOReturnBadArgument;
    }

    if (checksumFamily != kChecksumFamilyTCPIP) {
        *checksumMask = 0;
        return kIOReturnUnsupported;
    }

    if (isOutput) {
        *checksumMask = kChecksumIP | kChecksumTCP | kChecksumUDP;
        if (rtlUsesTxDescV2(fHal.getMacVersion())) {
            *checksumMask |= kChecksumTCPIPv6 | kChecksumUDPIPv6;
        }
    } else {
        *checksumMask = kChecksumIP | kChecksumTCP | kChecksumUDP |
                        kChecksumTCPIPv6 | kChecksumUDPIPv6;
    }
    return kIOReturnSuccess;
}

// ============================================================================
// Interrupt Handling (Primary Filter + WorkLoop Handler)
// ============================================================================

bool RTLWireDriver::interruptFilter(OSObject *owner, IOFilterInterruptEventSource *src) {
    (void)src;
    auto *self = static_cast<RTLWireDriver *>(owner);
    if (!self || !self->fNetifEnabled) {
        return false;
    }

    const uint32_t status = self->fHal.readInterruptStatus();
    if (status == 0xFFFFFFFFU || (status & self->fIntrMask) == 0) {
        return false;
    }

    if (rtlIs8125Family(self->fHal.getMacVersion())) {
        self->fHal.write32(RTLReg::IntrMask_8125, 0);
    } else {
        self->fHal.write16(RTLReg::IntrMask_8168, 0);
    }

    __atomic_fetch_or(&self->fPendingIntrStatus, status, __ATOMIC_RELEASE);
    return true;
}

void RTLWireDriver::interruptOccurred(OSObject *owner, IOInterruptEventSource *src, int count) {
    (void)src;
    (void)count;
    auto *self = static_cast<RTLWireDriver *>(owner);
    if (!self || !self->fNetifEnabled) {
        return;
    }

    // Drain all pending events in a bounded loop so edge-triggered MSI never misses
    // packets arriving between ackInterruptStatus() and unmasking IntrMask.
    uint32_t status = __atomic_exchange_n(&self->fPendingIntrStatus, 0U, __ATOMIC_ACQ_REL);

    IOOutputQueue *queue = self->getOutputQueue();

    for (uint32_t pass = 0; pass < 8U; ++pass) {
        if (pass > 0 || status == 0) {
            const uint32_t liveStatus = self->fHal.readInterruptStatus();
            if (liveStatus != 0xFFFFFFFFU) {
                status |= (liveStatus & self->fIntrMask);
            }
        }
        if (status == 0) {
            break;
        }

        self->fHal.ackInterruptStatus(status);

        if ((status & RTLBits::IntrSYSErr) != 0) {
            RTL_ERR("PCIe system error interrupt (ISR=0x%08x)", status);
            self->recoverHardware();
            return;
        }

        if ((status & (RTLBits::IntrTxOK | RTLBits::IntrTxErr)) != 0) {
            if (self->fDmaRing.reclaimTx() > 0 && queue && queue->getSize() > 0) {
                queue->service();
            }
        }

        if ((status & (RTLBits::IntrRxOK | RTLBits::IntrRxErr |
                       RTLBits::IntrRxOverflow | RTLBits::IntrRxFIFOOver)) != 0) {
            self->fDmaRing.pollRx(self, self->fNetif, self->fNetStats, 128U);
        }

        if ((status & RTLBits::IntrLinkChg) != 0) {
            self->updateLinkStatus();
        }

        status = 0;
    }

    if (self->fNetifEnabled && self->fCurrentPowerState == kRTLPowerStateOn) {
        if (rtlIs8125Family(self->fHal.getMacVersion())) {
            self->fHal.write32(RTLReg::IntrMask_8125, self->fIntrMask);
        } else {
            self->fHal.write16(RTLReg::IntrMask_8168, static_cast<uint16_t>(self->fIntrMask & 0xFFFFU));
        }
        self->fHal.pciCommit();

        // Final ring sweep after unmasking to close any edge-triggered MSI race window
        self->fDmaRing.pollRx(self, self->fNetif, self->fNetStats, 32U);
        if (self->fDmaRing.reclaimTx() > 0) {
            if (IOOutputQueue *queue = self->getOutputQueue()) {
                queue->service();
            }
        }
    }
}

void RTLWireDriver::watchdogTimeout(OSObject *owner, IOTimerEventSource *src) {
    (void)src;
    auto *self = static_cast<RTLWireDriver *>(owner);
    if (!self) {
        return;
    }

    self->fWatchdogArmed = false;
    if (!self->fNetifEnabled || self->fCurrentPowerState != kRTLPowerStateOn) {
        return;
    }

    if (!self->fLinkUp) {
        if (self->fHal.isLinkUp()) {
            self->fLinkPollRetries = 0;
            self->updateLinkStatus();
        } else if (self->fLinkPollRetries > 0 && self->fWatchdogTimer) {
            --self->fLinkPollRetries;
            self->fWatchdogTimer->setTimeoutMS(1000U);
            self->fWatchdogArmed = true;
        }
        return;
    }

    // Reclaim any completed descriptors missed during coalescing
    const uint32_t reclaimed = self->fDmaRing.reclaimTx();
    if (reclaimed > 0) {
        if (IOOutputQueue *queue = self->getOutputQueue()) {
            queue->service();
        }
    }

    const uint32_t busy = self->fDmaRing.getTxBusyCount();
    const uint64_t currentSeq = self->fDmaRing.getTxReclaimSeq();

    if (busy == 0) {
        self->fLastTxReclaimSeq = currentSeq;
        if (self->fWatchdogTimer && self->fLinkUp) {
            self->fWatchdogTimer->setTimeoutMS(kWatchdogIntervalMs);
            self->fWatchdogArmed = true;
        }
        return;
    }

    // Only declare a true Tx hang if ZERO descriptors completed over the entire 4s window
    if (currentSeq == self->fLastTxReclaimSeq) {
        RTL_ERR("Tx hang detected (%u descriptors stalled for %ums); recovering NIC",
                busy, kWatchdogIntervalMs);
        self->recoverHardware();
        return;
    }

    self->fLastTxReclaimSeq = currentSeq;
    if (self->fWatchdogTimer) {
        self->fWatchdogTimer->setTimeoutMS(kWatchdogIntervalMs);
        self->fWatchdogArmed = true;
    }
}

void RTLWireDriver::updateLinkStatus() {
    const bool up = fHal.isLinkUp();
    if (!up) {
        if (fLinkUp) {
            RTL_LOG("Link down");
        }
        fLinkUp = false;
        fLinkSpeedMbps = 0;
        if (fWatchdogTimer && fWatchdogArmed) {
            fWatchdogTimer->cancelTimeout();
            fWatchdogArmed = false;
        }
        // Cable unplugged: engage full ASPM L1 + CLKREQ# for deepest CPU Package C-state
        fHal.setAspmClkReqEnable(fConfig.enableASPM, true);
        setProperty("RTLASPMActive", fHal.isAspmActive());
        setProperty("RTLClkPMActive", fHal.isClkPmActive());
        setProperty("RTLLinkSpeedMbps", 0ULL, 32);
        setLinkStatus(kIONetworkLinkValid);
        return;
    }

    const uint32_t speedMbps = fHal.readLinkSpeedMbps();
    const bool fullDuplex    = fHal.isFullDuplex();

    const IONetworkMedium *activeMedium = fMediumTable[kRTLMediumAuto];
    switch (speedMbps) {
        case 5000: activeMedium = fMediumTable[kRTLMedium5000Full]; break;
        case 2500: activeMedium = fMediumTable[kRTLMedium2500Full]; break;
        case 1000: activeMedium = fMediumTable[kRTLMedium1000Full]; break;
        case 100:  activeMedium = fullDuplex ? fMediumTable[kRTLMedium100Full] : fMediumTable[kRTLMedium100Half]; break;
        case 10:   activeMedium = fullDuplex ? fMediumTable[kRTLMedium10Full]  : fMediumTable[kRTLMedium10Half];  break;
        default:   break;
    }

    if (!fLinkUp || fLinkSpeedMbps != speedMbps) {
        RTL_LOG("Link up: %u Mbps %s-duplex", speedMbps, fullDuplex ? "full" : "half");
        fLinkSpeedMbps = speedMbps;
    }

    __atomic_store_n(&fLinkUp, true, __ATOMIC_RELEASE);
    // Link active: keep ASPM L1 ON (still allows CPU C-states), gate CLKREQ#/ClkPM per EnableClkPM
    // so active Ping/TCP avoids ~200us PLL re-lock latency on every packet.
    fHal.setAspmClkReqEnable(fConfig.enableASPM, fConfig.enableClkPM);
    setProperty("RTLASPMActive", fHal.isAspmActive());
    setProperty("RTLClkPMActive", fHal.isClkPmActive());
    setProperty("RTLLinkSpeedMbps", static_cast<unsigned long long>(speedMbps), 32);
    setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive,
                  activeMedium,
                  static_cast<UInt64>(speedMbps) * 1000000ULL);
    if (fWatchdogTimer && !fWatchdogArmed) {
        fLastTxReclaimSeq = fDmaRing.getTxReclaimSeq();
        fWatchdogTimer->setTimeoutMS(kWatchdogIntervalMs);
        fWatchdogArmed = true;
    }
}

// ============================================================================
// Power Management (Sleep / Wake Full State Recovery)
// ============================================================================

IOReturn RTLWireDriver::registerWithPolicyMaker(IOService *policyMaker) {
    if (!policyMaker) {
        return kIOReturnBadArgument;
    }
    return policyMaker->registerPowerDriver(this, kRTLPowerStates, kRTLPowerStateCount);
}

unsigned long RTLWireDriver::maxCapabilityForDomainState(IOPMPowerFlags domainState) {
    return (domainState & kIOPMPowerOn) ? kRTLPowerStateOn : kRTLPowerStateOff;
}

unsigned long RTLWireDriver::initialPowerStateForDomainState(IOPMPowerFlags domainState) {
    return (domainState & kIOPMPowerOn) ? kRTLPowerStateOn : kRTLPowerStateOff;
}

unsigned long RTLWireDriver::powerStateForDomainState(IOPMPowerFlags domainState) {
    return (domainState & kIOPMPowerOn) ? kRTLPowerStateOn : kRTLPowerStateOff;
}

IOReturn RTLWireDriver::powerStateAction(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3) {
    (void)arg1;
    (void)arg2;
    (void)arg3;
    auto *self = static_cast<RTLWireDriver *>(owner);
    if (!self) {
        return kIOReturnBadArgument;
    }
    const unsigned long newState = reinterpret_cast<uintptr_t>(arg0);
    self->handlePowerStateChange(newState);
    return kIOReturnSuccess;
}

IOReturn RTLWireDriver::setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) {
    (void)whatDevice;
    if (powerStateOrdinal >= kRTLPowerStateCount) {
        return kIOReturnBadArgument;
    }
    if (powerStateOrdinal == fCurrentPowerState) {
        return kIOPMAckImplied;
    }

    if (fWorkLoop) {
        fWorkLoop->runAction(&RTLWireDriver::powerStateAction,
                             this,
                             reinterpret_cast<void *>(static_cast<uintptr_t>(powerStateOrdinal)));
    } else {
        handlePowerStateChange(powerStateOrdinal);
    }

    return kIOPMAckImplied;
}

void RTLWireDriver::handlePowerStateChange(unsigned long newPowerState) {
    if (newPowerState == fCurrentPowerState) {
        return;
    }

    if (newPowerState == kRTLPowerStateOff) {
        RTL_DBG(fConfig.debugLog, "Entering Sleep (D3)");

        if (IOOutputQueue *queue = getOutputQueue()) {
            queue->stop();
        }
        if (fWatchdogTimer) {
            fWatchdogTimer->cancelTimeout();
            fWatchdogArmed = false;
        }
        if (fIntrSource) {
            fIntrSource->disable();
        }

        if (fHal.isInitialized()) {
            fHal.disableInterrupts();
            fHal.stopTxRx();
            fHal.setAspmClkReqEnable(false);
            fHal.configureWol(fConfig.enableWOL);
            if (!fConfig.enableWOL) {
                fPhy.powerDown();
            }
        }

        fLinkUp = false;
        setLinkStatus(kIONetworkLinkValid);
        fCurrentPowerState = kRTLPowerStateOff;
    } else {
        RTL_DBG(fConfig.debugLog, "Waking from Sleep (D0)");

        if (fPciDevice) {
            fPciDevice->setBusMasterEnable(true);
            fPciDevice->setMemoryEnable(true);
            fPciDevice->setIOEnable(false);
            fPciDevice->enablePCIPowerManagement();
        }

        fCurrentPowerState = kRTLPowerStateOn;

        if (fHal.isInitialized()) {
            fHal.configureWol(false);

            if (fNetifEnabled) {
                if (bringUpHardware()) {
                    updateLinkStatus();
                    if (IOOutputQueue *queue = getOutputQueue()) {
                        queue->start();
                    }
                }
            } else {
                if (fHal.softReset()) {
                    RTLFirmware::applyChipPatches(fHal, fPhy, fConfig.debugLog);
                    fHal.writeMacAddress(fMacAddress.bytes);
                }
                fHal.setAspmClkReqEnable(fConfig.enableASPM);
            }
        }
    }
}
