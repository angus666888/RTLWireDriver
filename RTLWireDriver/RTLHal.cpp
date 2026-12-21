//
//  RTLHal.cpp
//  RTLWireDriver
//
//  Implementation of the Realtek PCIe Hardware Abstraction Layer (HAL),
//  covering 810x (100M), 8168/8111/8411/E2600 (1G), 8125/E3000 (2.5G),
//  and 8126A/E5000 (5G) families.
//

#include "RTLHal.hpp"
#include <libkern/OSByteOrder.h>

namespace {

// Ordered from newest to oldest silicon revisions, matching Linux r8169 rtl_chip_infos[].
static constexpr RTLChipInfo kRTLChipTable[] = {
    // 5G PCIe: RTL8126A / Killer E5000
    { 0x7CF, 0x64A, RTLMacVersion::MAC_VER_70, RTLChipFamily::RTL8126, "RTL8126A (Rev 3)", 5000 },
    { 0x7CF, 0x649, RTLMacVersion::MAC_VER_70, RTLChipFamily::RTL8126, "RTL8126A (Rev 2)", 5000 },
    { 0x7CF, 0x648, RTLMacVersion::MAC_VER_70, RTLChipFamily::RTL8126, "RTL8126A (Rev 1)", 5000 },

    // 2.5G PCIe: RTL8125BP / CP / D / B / A / Killer E3000
    { 0x7CF, 0x681, RTLMacVersion::MAC_VER_66, RTLChipFamily::RTL8125, "RTL8125BP (Rev 2)", 2500 },
    { 0x7CF, 0x680, RTLMacVersion::MAC_VER_66, RTLChipFamily::RTL8125, "RTL8125BP (Rev 1)", 2500 },
    { 0x7CF, 0x708, RTLMacVersion::MAC_VER_65, RTLChipFamily::RTL8125, "RTL8125CP",         2500 },
    { 0x7CF, 0x689, RTLMacVersion::MAC_VER_64, RTLChipFamily::RTL8125, "RTL8125D (Rev 2)",  2500 },
    { 0x7CF, 0x688, RTLMacVersion::MAC_VER_64, RTLChipFamily::RTL8125, "RTL8125D (Rev 1)",  2500 },
    { 0x7CF, 0x641, RTLMacVersion::MAC_VER_63, RTLChipFamily::RTL8125, "RTL8125B (Rev 2)",  2500 },
    { 0x7CF, 0x640, RTLMacVersion::MAC_VER_63, RTLChipFamily::RTL8125, "RTL8125B (Rev 1)",  2500 },
    { 0x7CF, 0x609, RTLMacVersion::MAC_VER_61, RTLChipFamily::RTL8125, "RTL8125A (Rev 2)",  2500 },
    { 0x7CF, 0x608, RTLMacVersion::MAC_VER_60, RTLChipFamily::RTL8125, "RTL8125A (Rev 1)",  2500 },

    // 1G PCIe: RTL8168FP / EP / H / KB / KD / 8411B / GU / G / 8411 / F / E / D / C / B
    { 0x7CF, 0x54B, RTLMacVersion::MAC_VER_53, RTLChipFamily::RTL8168, "RTL8168FP/8117 (Rev 2)", 1000 },
    { 0x7CF, 0x54A, RTLMacVersion::MAC_VER_52, RTLChipFamily::RTL8168, "RTL8168FP/8117 (Rev 1)", 1000 },
    { 0x7CF, 0x548, RTLMacVersion::MAC_VER_52, RTLChipFamily::RTL8168, "RTL8168FP/8117",         1000 },
    { 0x7CF, 0x549, RTLMacVersion::MAC_VER_48, RTLChipFamily::RTL8168, "RTL8168KD/8111KD",       1000 },
    { 0x7CF, 0x502, RTLMacVersion::MAC_VER_51, RTLChipFamily::RTL8168, "RTL8168EP/8111EP (Rev 3)", 1000 },
    { 0x7CF, 0x501, RTLMacVersion::MAC_VER_50, RTLChipFamily::RTL8168, "RTL8168EP/8111EP (Rev 2)", 1000 },
    { 0x7CF, 0x500, RTLMacVersion::MAC_VER_49, RTLChipFamily::RTL8168, "RTL8168EP/8111EP (Rev 1)", 1000 },
    { 0x7CF, 0x541, RTLMacVersion::MAC_VER_46, RTLChipFamily::RTL8168, "RTL8168H/8111H (Rev 2)",   1000 },
    { 0x7CF, 0x540, RTLMacVersion::MAC_VER_46, RTLChipFamily::RTL8168, "RTL8168H/8111H (Rev 1)",   1000 },
    { 0x7CF, 0x5C8, RTLMacVersion::MAC_VER_44, RTLChipFamily::RTL8168, "RTL8411B",                 1000 },
    { 0x7CF, 0x509, RTLMacVersion::MAC_VER_42, RTLChipFamily::RTL8168, "RTL8168GU/8111GU",         1000 },
    { 0x7CF, 0x4C1, RTLMacVersion::MAC_VER_40, RTLChipFamily::RTL8168, "RTL8168G/8111G (Rev 2)",   1000 },
    { 0x7CF, 0x4C0, RTLMacVersion::MAC_VER_40, RTLChipFamily::RTL8168, "RTL8168G/8111G (Rev 1)",   1000 },
    { 0x7CF, 0x488, RTLMacVersion::MAC_VER_38, RTLChipFamily::RTL8168, "RTL8411",                  1000 },
    { 0x7CF, 0x481, RTLMacVersion::MAC_VER_36, RTLChipFamily::RTL8168, "RTL8168F/8111F (Rev 2)",   1000 },
    { 0x7CF, 0x480, RTLMacVersion::MAC_VER_35, RTLChipFamily::RTL8168, "RTL8168F/8111F (Rev 1)",   1000 },
    { 0x7CF, 0x2C9, RTLMacVersion::MAC_VER_34, RTLChipFamily::RTL8168, "RTL8168E-VL (Rev 2)",      1000 },
    { 0x7CF, 0x2C8, RTLMacVersion::MAC_VER_34, RTLChipFamily::RTL8168, "RTL8168E-VL (Rev 1)",      1000 },
    { 0x7CF, 0x2C2, RTLMacVersion::MAC_VER_33, RTLChipFamily::RTL8168, "RTL8168E/8111E (Rev 2)",   1000 },
    { 0x7CF, 0x2C1, RTLMacVersion::MAC_VER_32, RTLChipFamily::RTL8168, "RTL8168E/8111E (Rev 1)",   1000 },
    { 0x7CF, 0x28C, RTLMacVersion::MAC_VER_28, RTLChipFamily::RTL8168, "RTL8168DP (Rev 3)",        1000 },
    { 0x7CF, 0x288, RTLMacVersion::MAC_VER_27, RTLChipFamily::RTL8168, "RTL8168DP (Rev 2)",        1000 },
    { 0x7CF, 0x283, RTLMacVersion::MAC_VER_26, RTLChipFamily::RTL8168, "RTL8168D/8111D (Rev 2)",   1000 },
    { 0x7CF, 0x281, RTLMacVersion::MAC_VER_25, RTLChipFamily::RTL8168, "RTL8168D/8111D (Rev 1)",   1000 },
    { 0x7CF, 0x3CB, RTLMacVersion::MAC_VER_24, RTLChipFamily::RTL8168, "RTL8168CP (Rev 2)",        1000 },
    { 0x7CF, 0x3C8, RTLMacVersion::MAC_VER_23, RTLChipFamily::RTL8168, "RTL8168CP (Rev 1)",        1000 },
    { 0x7CF, 0x3C4, RTLMacVersion::MAC_VER_22, RTLChipFamily::RTL8168, "RTL8168C/8111C (Rev 3)",   1000 },
    { 0x7CF, 0x3C2, RTLMacVersion::MAC_VER_20, RTLChipFamily::RTL8168, "RTL8168C/8111C (Rev 2)",   1000 },
    { 0x7CF, 0x3C0, RTLMacVersion::MAC_VER_19, RTLChipFamily::RTL8168, "RTL8168C/8111C (Rev 1)",   1000 },
    { 0x7CF, 0x380, RTLMacVersion::MAC_VER_12, RTLChipFamily::RTL8168, "RTL8168B/8111B (Rev 2)",   1000 },
    { 0x7CF, 0x300, RTLMacVersion::MAC_VER_11, RTLChipFamily::RTL8168, "RTL8168B/8111B (Rev 1)",   1000 },

    // 100M PCIe: RTL8107E / 8106E / 8402 / 8105E / 8401 / 8103E / 8102E / 8101E
    { 0x7CF, 0x44C, RTLMacVersion::MAC_VER_43, RTLChipFamily::RTL810x, "RTL8106EUS/8107E",         100 },
    { 0x7CF, 0x448, RTLMacVersion::MAC_VER_39, RTLChipFamily::RTL810x, "RTL8106E",                 100 },
    { 0x7CF, 0x440, RTLMacVersion::MAC_VER_37, RTLChipFamily::RTL810x, "RTL8402",                  100 },
    { 0x7CF, 0x40C, RTLMacVersion::MAC_VER_30, RTLChipFamily::RTL810x, "RTL8105E (Rev 2)",         100 },
    { 0x7CF, 0x408, RTLMacVersion::MAC_VER_29, RTLChipFamily::RTL810x, "RTL8105E (Rev 1)",         100 },
    { 0x7CF, 0x240, RTLMacVersion::MAC_VER_29, RTLChipFamily::RTL810x, "RTL8401",                  100 },
    { 0x7CF, 0x248, RTLMacVersion::MAC_VER_17, RTLChipFamily::RTL810x, "RTL8102EL/8103E",          100 },
    { 0x7CF, 0x348, RTLMacVersion::MAC_VER_14, RTLChipFamily::RTL810x, "RTL8102E",                 100 },
    { 0x7CF, 0x340, RTLMacVersion::MAC_VER_10, RTLChipFamily::RTL810x, "RTL8101E/8100E",           100 },
};

} // anonymous namespace

RTLHal::~RTLHal() {
    cleanup();
}

bool RTLHal::init(IOPCIDevice *pciDevice, IOMemoryMap *mmioMap, const RTLDriverConfig &config) {
    if (!pciDevice || !mmioMap) {
        return false;
    }

    cleanup();

    fPciDevice  = pciDevice;
    fMmioBase   = reinterpret_cast<volatile uint8_t *>(mmioMap->getVirtualAddress());
    fMmioLength = mmioMap->getLength();
    fConfig     = config;

    if (!fMmioBase || fMmioLength < 0x100) {
        RTL_ERR("HAL init failed: invalid MMIO map (base=%p, len=%llu)",
                const_cast<const uint8_t *>(fMmioBase), static_cast<unsigned long long>(fMmioLength));
        fMmioBase  = nullptr;
        fPciDevice = nullptr;
        return false;
    }

    fOcpLock = IOSimpleLockAlloc();
    if (!fOcpLock) {
        RTL_ERR("HAL init failed: IOSimpleLockAlloc returned nullptr");
        fMmioBase  = nullptr;
        fPciDevice = nullptr;
        return false;
    }

    fPciVendorId = fPciDevice->configRead16(kIOPCIConfigVendorID);
    fPciDeviceId = fPciDevice->configRead16(kIOPCIConfigDeviceID);

    probePciExpressCap();
    return true;
}

void RTLHal::cleanup() {
    if (fOcpLock) {
        IOSimpleLockFree(fOcpLock);
        fOcpLock = nullptr;
    }
    fMmioBase          = nullptr;
    fMmioLength        = 0;
    fPciDevice         = nullptr;
    fAspmActive        = false;
    fClkPmActive       = false;
    fPcieCapOffset     = 0;
    fPcieAspmL1Capable = false;
    fPcieClkPmCapable  = false;
}

// ============================================================================
// MMIO Primitives
// ============================================================================

uint8_t RTLHal::read8(uint16_t reg) const {
    return *(fMmioBase + reg);
}

uint16_t RTLHal::read16(uint16_t reg) const {
    return OSReadLittleInt16(fMmioBase, reg);
}

uint32_t RTLHal::read32(uint16_t reg) const {
    return OSReadLittleInt32(fMmioBase, reg);
}

void RTLHal::write8(uint16_t reg, uint8_t val) const {
    *(fMmioBase + reg) = val;
}

void RTLHal::write16(uint16_t reg, uint16_t val) const {
    OSWriteLittleInt16(fMmioBase, reg, val);
}

void RTLHal::write32(uint16_t reg, uint32_t val) const {
    OSWriteLittleInt32(fMmioBase, reg, val);
}

void RTLHal::pciCommit() const {
    (void)read8(RTLReg::ChipCmd);
}

// ============================================================================
// Config Register Lock/Unlock & Safe RMW
// ============================================================================

void RTLHal::unlockConfigRegs() const {
    write8(RTLReg::Cfg9346, RTLBits::Cfg9346_Unlock);
}

void RTLHal::lockConfigRegs() const {
    write8(RTLReg::Cfg9346, RTLBits::Cfg9346_Lock);
}

void RTLHal::modifyConfig2(uint8_t clearBits, uint8_t setBits) {
    unlockConfigRegs();
    uint8_t val = read8(RTLReg::Config2);
    val = static_cast<uint8_t>((val & ~clearBits) | setBits);
    write8(RTLReg::Config2, val);
    lockConfigRegs();
}

void RTLHal::modifyConfig3(uint8_t clearBits, uint8_t setBits) {
    unlockConfigRegs();
    uint8_t val = read8(RTLReg::Config3);
    val = static_cast<uint8_t>((val & ~clearBits) | setBits);
    write8(RTLReg::Config3, val);
    lockConfigRegs();
}

void RTLHal::modifyConfig5(uint8_t clearBits, uint8_t setBits) {
    unlockConfigRegs();
    uint8_t val = read8(RTLReg::Config5);
    val = static_cast<uint8_t>((val & ~clearBits) | setBits);
    write8(RTLReg::Config5, val);
    lockConfigRegs();
}

// ============================================================================
// XID Chip Identification
// ============================================================================

bool RTLHal::identifyChip() {
    const uint32_t txConfig = read32(RTLReg::TxConfig);
    if (txConfig == 0xFFFFFFFFU || txConfig == 0x00000000U) {
        RTL_ERR("Invalid TxConfig=0x%08x (MMIO unreachable or device detached)", txConfig);
        return false;
    }

    fXid = (txConfig >> 20) & 0xFCFU;

    for (const auto &entry : kRTLChipTable) {
        if ((fXid & entry.xidMask) == entry.xidValue) {
            fMacVersion   = entry.macVersion;
            fChipFamily   = entry.family;
            fChipName     = entry.name;
            fMaxSpeedMbps = entry.maxSpeedMbps;

            if (fPciVendorId == 0x10EC) {
                if (fPciDeviceId == 0x2600) {
                    fChipName = "Killer E2600 (RTL8168H)";
                } else if (fPciDeviceId == 0x3000) {
                    fChipName = "Killer E3000 (RTL8125B)";
                } else if (fPciDeviceId == 0x5000) {
                    fChipName = "Killer E5000 (RTL8126A)";
                }
            }

            RTL_LOG("Identified %s [PCI %04x:%04x, XID=0x%03x, MAC_VER=%u, max=%uMbps]",
                    fChipName, fPciVendorId, fPciDeviceId, fXid,
                    static_cast<unsigned>(fMacVersion), fMaxSpeedMbps);
            return true;
        }
    }

    if (fPciVendorId == 0x10EC) {
        switch (fPciDeviceId) {
            case 0x8126:
            case 0x5000:
                fMacVersion   = RTLMacVersion::MAC_VER_70;
                fChipFamily   = RTLChipFamily::RTL8126;
                fChipName     = "RTL8126A (Generic Fallback)";
                fMaxSpeedMbps = 5000;
                break;
            case 0x8125:
            case 0x2502:
            case 0x3000:
                fMacVersion   = RTLMacVersion::MAC_VER_63;
                fChipFamily   = RTLChipFamily::RTL8125;
                fChipName     = "RTL8125 (Generic Fallback)";
                fMaxSpeedMbps = 2500;
                break;
            case 0x8168:
            case 0x8161:
            case 0x8162:
            case 0x2600:
                fMacVersion   = RTLMacVersion::MAC_VER_46;
                fChipFamily   = RTLChipFamily::RTL8168;
                fChipName     = "RTL8168/8111 (Generic Fallback)";
                fMaxSpeedMbps = 1000;
                break;
            case 0x8136:
                fMacVersion   = RTLMacVersion::MAC_VER_39;
                fChipFamily   = RTLChipFamily::RTL810x;
                fChipName     = "RTL810x (Generic Fallback)";
                fMaxSpeedMbps = 100;
                break;
            default:
                break;
        }
    }

    if (fChipFamily != RTLChipFamily::Unknown) {
        RTL_LOG("Unknown XID=0x%03x for PCI %04x:%04x -> using fallback %s",
                fXid, fPciVendorId, fPciDeviceId, fChipName);
        return true;
    }

    RTL_ERR("Unsupported chip: PCI %04x:%04x, TxConfig=0x%08x, XID=0x%03x",
            fPciVendorId, fPciDeviceId, txConfig, fXid);
    return false;
}

// ============================================================================
// Reset, Quiesce & DMA / Jumbo / Coalescing / LTR / Multicast
// ============================================================================

bool RTLHal::waitTxRxFifoEmpty(uint32_t timeoutMs) {
    if (static_cast<uint8_t>(fMacVersion) < static_cast<uint8_t>(RTLMacVersion::MAC_VER_25)) {
        return true;
    }

    const uint32_t loops = timeoutMs * 10;
    for (uint32_t i = 0; i < loops; ++i) {
        const uint32_t rxCfg = read32(RTLReg::RxConfig);
        if ((rxCfg & (RTLBits::RxCfg_RxFifoEmpty | RTLBits::RxCfg_TxFifoEmpty)) ==
            (RTLBits::RxCfg_RxFifoEmpty | RTLBits::RxCfg_TxFifoEmpty)) {
            return true;
        }
        IODelay(100);
    }

    RTL_DBG(fConfig.debugLog, "waitTxRxFifoEmpty timed out (RxConfig=0x%08x)", read32(RTLReg::RxConfig));
    return false;
}

void RTLHal::stopTxRx() {
    if (rtlHasMacOcp(fMacVersion)) {
        write32(RTLReg::MISC, read32(RTLReg::MISC) | RTLBits::Misc_RxDvGatedEn);
        IODelay(2000);
        waitTxRxFifoEmpty(20);
    }

    write8(RTLReg::ChipCmd, 0x00);
    pciCommit();
}

void RTLHal::startTxRx() {
    if (rtlHasMacOcp(fMacVersion)) {
        write32(RTLReg::MISC, read32(RTLReg::MISC) & ~RTLBits::Misc_RxDvGatedEn);
    }
    write8(RTLReg::ChipCmd, RTLBits::CmdTxEnb | RTLBits::CmdRxEnb);
    pciCommit();
}

bool RTLHal::softReset(uint32_t timeoutMs) {
    if (fAspmActive) {
        setAspmClkReqEnable(false);
    }

    disableInterrupts();
    stopTxRx();

    write8(RTLReg::ChipCmd, RTLBits::CmdReset);
    pciCommit();

    const uint32_t loops = timeoutMs * 10;
    for (uint32_t i = 0; i < loops; ++i) {
        if ((read8(RTLReg::ChipCmd) & RTLBits::CmdReset) == 0) {
            if (rtlHasMacOcp(fMacVersion)) {
                write32(RTLReg::MISC, read32(RTLReg::MISC) & ~RTLBits::Misc_RxDvGatedEn);
            }
            return true;
        }
        IODelay(100);
    }

    RTL_ERR("Hardware softReset timed out after %ums (ChipCmd=0x%02x)",
            timeoutMs, read8(RTLReg::ChipCmd));
    return false;
}

void RTLHal::applyChipSpecificInit() {
    if (fMacVersion == RTLMacVersion::MAC_VER_46 || fMacVersion == RTLMacVersion::MAC_VER_48) {
        // Linux r8169 rtl_hw_start_8168h_1(): EPHY, FIFO watermarks, pause thresholds & MAC OCP
        struct EphyEntry { uint16_t reg; uint16_t clearMask; uint16_t setBits; };
        static constexpr EphyEntry kEphy8168H[] = {
            { 0x1E, 0x0800, 0x0001 },
            { 0x1D, 0x0000, 0x0800 },
            { 0x05, 0xFFFF, 0x2089 },
            { 0x06, 0xFFFF, 0x5881 },
            { 0x04, 0xFFFF, 0x854A },
            { 0x01, 0xFFFF, 0x068B }
        };
        for (const auto &e : kEphy8168H) {
            uint16_t val = 0;
            if (e.clearMask == 0xFFFFU) {
                ephyWrite(e.reg, e.setBits);
            } else if (ephyRead(e.reg, val)) {
                ephyWrite(e.reg, static_cast<uint16_t>((val & ~e.clearMask) | e.setBits));
            }
        }

        // Set FIFO sizes (tx_hi=0x08, tx_lo=0x10, rx_hi=0x02, rx_lo=0x06) & pause thresholds
        eriWrite(0x0C8, RTLBits::EriMask0101, 0x00080002U);
        eriWrite(0x0E8, RTLBits::EriMask0101, 0x00100006U);
        eriWrite(0x0CC, RTLBits::EriMask0001, 0x00000038U);
        eriWrite(0x0D0, RTLBits::EriMask0001, 0x00000048U);

        // MAC OCP DMA & packet pacing registers for 8168H
        macOcpWrite(0xC0B4, 0x000CU);
        macOcpWrite(0xEB58, 0x0001U);
        macOcpModify(0xE614, 0x0700U, 0x0200U);
        macOcpModify(0xE63E, 0x0C00U, 0x0000U);
        macOcpModify(0xE63E, 0x0030U, 0x0020U);
        macOcpModify(0xEB6A, 0x00FFU, 0x0033U);
        macOcpModify(0xEB50, 0x03E0U, 0x0040U);
        macOcpModify(0xE056, 0x00F0U, 0x0030U);
        macOcpWrite(0xE040, 0x1000U);
        macOcpModify(0xEA1C, 0x0003U, 0x0001U);
        macOcpModify(0xE0C0, 0x4F0FU, 0x4403U);
        macOcpModify(0xE052, 0x0080U, 0x0068U);
        macOcpModify(0xD430, 0x0FFFU, 0x047FU);
    } else if (rtlIs8125Family(fMacVersion)) {
        // Linux r8169 rtl_hw_start_8125b() EPHY tuning
        if (fMacVersion == RTLMacVersion::MAC_VER_63) {
            struct EphyEntry { uint16_t reg; uint16_t clearMask; uint16_t setBits; };
            static constexpr EphyEntry kEphy8125B[] = {
                { 0x0B, 0xFFFF, 0xA908 },
                { 0x1E, 0xFFFF, 0x20EB },
                { 0x4B, 0xFFFF, 0xA908 },
                { 0x5E, 0xFFFF, 0x20EB },
                { 0x22, 0x0030, 0x0020 },
                { 0x62, 0x0030, 0x0020 }
            };
            for (const auto &e : kEphy8125B) {
                uint16_t val = 0;
                if (e.clearMask == 0xFFFFU) {
                    ephyWrite(e.reg, e.setBits);
                } else if (ephyRead(e.reg, val)) {
                    ephyWrite(e.reg, static_cast<uint16_t>((val & ~e.clearMask) | e.setBits));
                }
            }
        }

        // Linux r8169 rtl_hw_start_8125_common():
        // Force single-queue Ring 0, standard 16-byte Tx/Rx descriptors, disable UPS & MSI-X vec map
        if (fMmioLength > RTLReg::PauseCtrl_8125 + 2) {
            write16(RTLReg::PauseCtrl_8125, 0x221BU);
        }
        if (fMmioLength > RTLReg::RssCtrl_8125 + 4) {
            write32(RTLReg::RssCtrl_8125, 0x00000000U);
        }
        if (fMmioLength > RTLReg::QNumCtrl_8125 + 2) {
            write16(RTLReg::QNumCtrl_8125, 0x0000U);
        }

        // Clear MSI-X / legacy vector mapping so unified IntrMask_8125/IntrStatus_8125 fires MSI cleanly
        write8(RTLReg::IntCfg0_8125, static_cast<uint8_t>(read8(RTLReg::IntCfg0_8125) & ~RTLBits::IntCfg0_Enable));
        write8(RTLReg::IntCfg1_8125, 0x00U);

        // Disable Rx descriptor v3 extended format & new Tx descriptor format (critical on cold boot!)
        write8(RTLReg::RxDescCtrl_8125, static_cast<uint8_t>(read8(RTLReg::RxDescCtrl_8125) & ~0x02U));
        macOcpModify(0xEB58, 0x0001U, 0x0000U);

        // Disable UPS (Ultra Power Saving) & clean MAC OCP multicast/pacing regs
        macOcpModify(0xD40A, 0x0010U, 0x0000U);
        write8(RTLReg::Config1, static_cast<uint8_t>(read8(RTLReg::Config1) & ~0x10U));
        macOcpWrite(0xC140, 0xFFFFU);
        macOcpWrite(0xC142, 0xFFFFU);
        macOcpModify(0xC0B4, 0x0000U, 0x000CU);
    } else if (rtlHasMacOcp(fMacVersion)) {
        // 8168G / 8411B / 8168EP / 8168FP pause & FIFO thresholds
        eriWrite(0x0C8, RTLBits::EriMask0101, 0x00080002U);
        eriWrite(0x0E8, RTLBits::EriMask0101, 0x00100006U);
        eriWrite(0x0CC, RTLBits::EriMask0001, 0x00000038U);
        eriWrite(0x0D0, RTLBits::EriMask0001, 0x00000048U);
        macOcpModify(0xC0B4, 0x0000U, 0x000CU);
    }
}

void RTLHal::configureDmaRegisters(uint64_t txRingIova, uint64_t rxRingIova, uint32_t mtu) {
    unlockConfigRegs();

    // 1. CPlusCmd: Rx checksum offload + VLAN stripping + PCI multiple R/W
    uint16_t cpCmd = static_cast<uint16_t>(read16(RTLReg::CPlusCmd) |
                                           RTLBits::CPlus_RxChkSum |
                                           RTLBits::CPlus_RxVlan |
                                           RTLBits::CPlus_PCIMulRW);
    write16(RTLReg::CPlusCmd, cpCmd);

    // 2. Apply chip-specific EPHY / FIFO / OCP tuning (8168G/H/EP/FP)
    applyChipSpecificInit();

    // 3. Jumbo / RxMaxSize / MaxTxPacketSize
    configureJumbo(mtu);

    // 4. Program 64-bit IOVA descriptor ring base addresses (High before Low)
    write32(RTLReg::TxDescStartAddrHigh, static_cast<uint32_t>(txRingIova >> 32));
    write32(RTLReg::TxDescStartAddrLow,  static_cast<uint32_t>(txRingIova & 0xFFFFFFFFULL));
    write32(RTLReg::TxHDescStartAddrHigh, 0);
    write32(RTLReg::TxHDescStartAddrLow,  0);

    write32(RTLReg::RxDescAddrHigh, static_cast<uint32_t>(rxRingIova >> 32));
    write32(RTLReg::RxDescAddrLow,  static_cast<uint32_t>(rxRingIova & 0xFFFFFFFFULL));

    // 5. Interrupt Coalescing & LTR
    configureInterruptCoalescing();
    enableLtr(fConfig.enableLTR);

    lockConfigRegs();
    pciCommit();

    // 6. Enable CmdTxEnb | CmdRxEnb BEFORE programming TxConfig & RxConfig
    //    (required on Realtek 8168B..H so DMA burst & accept masks latch properly).
    startTxRx();

    // 7. TxConfig: standard interframe gap + unlimited DMA burst
    uint32_t txCfg = RTLBits::TxIfgNormal | RTLBits::TxDmaUnlimited;
    if (rtlIs8125Family(fMacVersion)) {
        txCfg |= RTLBits::TxAutoFifo;
        write8(RTLReg::TDFNR, 0x10U);
        if (fMmioLength > RTLReg::RssCtrl_8125 + 4) {
            write32(RTLReg::RssCtrl_8125, 0x00000000U);
        }
    }
    write32(RTLReg::TxConfig, txCfg);

    // 8. RxConfig: unlimited DMA burst + unicast/broadcast/multicast
    //    On 8125/8126, bits [15:14] are RX128_INT_EN | RX_MULTI_EN (do not set bit 13 from 8168 FifoThreshNone).
    uint32_t rxCfg = RTLBits::RxCfg_DmaUnlimited |
                     RTLBits::RxCfg_AcceptBroadcast |
                     RTLBits::RxCfg_AcceptMulticast |
                     RTLBits::RxCfg_AcceptMyPhys;
    if (rtlIs8125Family(fMacVersion)) {
        rxCfg |= RTLBits::RxCfg_FetchDflt8125 | RTLBits::RxCfg_Rx128IntEn | RTLBits::RxCfg_RxMultiEn;
    } else {
        rxCfg |= RTLBits::RxCfg_FifoThreshNone;
    }
    write32(RTLReg::RxConfig, rxCfg);
    pciCommit();
}

void RTLHal::configureJumbo(uint32_t mtu) {
    // Frame size = Ethernet header (14) + VLAN (4) + payload (mtu) + FCS (4) + slack
    const uint32_t maxFrame = mtu + 22U;
    const uint16_t rxMaxSize = static_cast<uint16_t>(maxFrame > 0x3FFFU ? 0x3FFFU : maxFrame);
    const bool isJumbo = (mtu > 1500U) && rtlSupportsJumbo(fMacVersion, fChipFamily);

    unlockConfigRegs();
    write16(RTLReg::RxMaxSize, rxMaxSize);

    if (rtlIs8125Family(fMacVersion)) {
        // 8125/8126: MTPS at 0x03EC in units of 128 bytes (0x3F = unlimited / 9K+)
        if (fMmioLength > RTLReg::MaxTxPacketSize_8125) {
            write8(RTLReg::MaxTxPacketSize_8125, 0x3FU);
        }
        write8(RTLReg::MaxTxPacketSize, 0x3FU);
    } else {
        // 8168/810x: MaxTxPacketSize (0xEC) in units of 128 bytes
        write8(RTLReg::MaxTxPacketSize, 0x3FU);
        uint8_t cfg3 = read8(RTLReg::Config3);
        uint8_t cfg4 = read8(RTLReg::Config4);
        if (isJumbo) {
            cfg3 |= RTLBits::Config3_JumboEn0;
            cfg4 |= RTLBits::Config4_JumboEn1;
        } else {
            cfg3 = static_cast<uint8_t>(cfg3 & ~RTLBits::Config3_JumboEn0);
            cfg4 = static_cast<uint8_t>(cfg4 & ~RTLBits::Config4_JumboEn1);
        }
        write8(RTLReg::Config3, cfg3);
        write8(RTLReg::Config4, cfg4);
    }
    lockConfigRegs();
    pciCommit();
}

void RTLHal::configureInterruptCoalescing() {
    if (rtlIs8125Family(fMacVersion)) {
        // 8125/8126 Interrupt Mitigation v2: low-latency coalescing
        write16(RTLReg::IntMitiV2_0_Rx, 0x0000U);
        write16(RTLReg::IntMitiV2_0_Tx, 0x0000U);
    } else {
        // 8168/810x: zero artificial coalescing delay (matches Linux r8169 default)
        // to maximize multi-stream TSO upload & BIDIR throughput.
        write16(RTLReg::IntrMitigate, 0x0000U);
    }
}

void RTLHal::enableLtr(bool enable) {
    if (!rtlHasMacOcp(fMacVersion)) {
        return;
    }

    if (rtlIs8125Family(fMacVersion)) {
        if (enable) {
            write8(RTLReg::ComboLtrExtend,
                   static_cast<uint8_t>(read8(RTLReg::ComboLtrExtend) | RTLBits::ComboLtrExtendEn));
            // Standard Linux r8169 active/idle LTR latency values for 8125/8126
            macOcpModify(0xC0B0, 0x0000U, 0x0001U);
        } else {
            write8(RTLReg::ComboLtrExtend,
                   static_cast<uint8_t>(read8(RTLReg::ComboLtrExtend) & ~RTLBits::ComboLtrExtendEn));
        }
    } else {
        // 8168G/H/EP/FP LTR control via MAC OCP 0xC0B4
        if (enable) {
            macOcpModify(0xC0B4, 0x0000U, 0x0008U);
        } else {
            macOcpModify(0xC0B4, 0x0008U, 0x0000U);
        }
    }
}

void RTLHal::setMulticastFilter(uint32_t mar0, uint32_t mar4) {
    write32(RTLReg::MAR0, mar0);
    write32(RTLReg::MAR4, mar4);
    pciCommit();
}

void RTLHal::setRxMode(bool promiscuous, bool allMulticast, bool acceptMulticast) {
    uint32_t rxCfg = read32(RTLReg::RxConfig) & ~RTLBits::RxCfg_AcceptMask;
    rxCfg |= RTLBits::RxCfg_AcceptBroadcast | RTLBits::RxCfg_AcceptMyPhys;

    if (promiscuous) {
        rxCfg |= RTLBits::RxCfg_AcceptAllPhys | RTLBits::RxCfg_AcceptMulticast;
    } else if (allMulticast || acceptMulticast) {
        rxCfg |= RTLBits::RxCfg_AcceptMulticast;
    }

    write32(RTLReg::RxConfig, rxCfg);
    pciCommit();
}

// ============================================================================
// Unified Interrupt & TxPoll Abstraction
// ============================================================================

void RTLHal::disableInterrupts() {
    if (rtlIs8125Family(fMacVersion)) {
        write32(RTLReg::IntrMask_8125, 0);
        write32(RTLReg::IntrStatus_8125, RTLBits::IntrMaskAll32);
    } else {
        write16(RTLReg::IntrMask_8168, 0);
        write16(RTLReg::IntrStatus_8168, static_cast<uint16_t>(RTLBits::IntrMaskAll16));
    }
    pciCommit();
}

void RTLHal::enableInterrupts(uint32_t mask) {
    if (rtlIs8125Family(fMacVersion)) {
        uint8_t cfg0 = read8(RTLReg::IntCfg0_8125);
        write8(RTLReg::IntCfg0_8125, static_cast<uint8_t>(cfg0 & ~RTLBits::IntCfg0_Enable));
        write32(RTLReg::IntrStatus_8125, RTLBits::IntrMaskAll32);
        write32(RTLReg::IntrMask_8125, mask);
    } else {
        write16(RTLReg::IntrStatus_8168, static_cast<uint16_t>(RTLBits::IntrMaskAll16));
        write16(RTLReg::IntrMask_8168, static_cast<uint16_t>(mask & 0xFFFFU));
    }
    pciCommit();
}

uint32_t RTLHal::readInterruptStatus() const {
    if (rtlIs8125Family(fMacVersion)) {
        return read32(RTLReg::IntrStatus_8125);
    }
    return static_cast<uint32_t>(read16(RTLReg::IntrStatus_8168));
}

void RTLHal::ackInterruptStatus(uint32_t status) const {
    if (rtlIs8125Family(fMacVersion)) {
        write32(RTLReg::IntrStatus_8125, status);
    } else {
        write16(RTLReg::IntrStatus_8168, static_cast<uint16_t>(status & 0xFFFFU));
    }
}

uint32_t RTLHal::getDefaultInterruptMask() const {
    return RTLBits::IntrRxOK |
           RTLBits::IntrRxErr |
           RTLBits::IntrTxOK |
           RTLBits::IntrTxErr |
           RTLBits::IntrRxOverflow |
           RTLBits::IntrLinkChg |
           RTLBits::IntrRxFIFOOver |
           RTLBits::IntrSYSErr;
}

void RTLHal::triggerTxPoll(bool highPriority) const {
    if (rtlIs8125Family(fMacVersion)) {
        write8(RTLReg::TxPoll_8125, highPriority ? RTLBits::TxPoll8125_HPQ : RTLBits::TxPoll8125_NPQ);
    } else {
        write8(RTLReg::TxPoll_8168, highPriority ? RTLBits::TxPoll8168_HPQ : RTLBits::TxPoll8168_NPQ);
    }
}

// ============================================================================
// ERI (Extended Register Interface)
// ============================================================================

bool RTLHal::eriRead(uint32_t addr, uint32_t &outVal, uint32_t type) {
    if (!rtlHasEri(fMacVersion) || (addr & 3U) != 0) {
        return false;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);

    write32(RTLReg::ERIAR, RTLBits::EriReadCmd | type | RTLBits::EriMask1111 | (addr & 0x0FFFU));

    bool ok = false;
    for (uint32_t i = 0; i < 100; ++i) {
        IODelay(100);
        if ((read32(RTLReg::ERIAR) & RTLBits::EriFlag) != 0) {
            outVal = read32(RTLReg::ERIDR);
            ok = true;
            break;
        }
    }

    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return ok;
}

bool RTLHal::eriWrite(uint32_t addr, uint32_t mask, uint32_t val, uint32_t type) {
    if (!rtlHasEri(fMacVersion) || (addr & 3U) != 0 || mask == 0) {
        return false;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);

    write32(RTLReg::ERIDR, val);
    write32(RTLReg::ERIAR, RTLBits::EriWriteCmd | type | mask | (addr & 0x0FFFU));

    bool ok = false;
    for (uint32_t i = 0; i < 100; ++i) {
        IODelay(100);
        if ((read32(RTLReg::ERIAR) & RTLBits::EriFlag) == 0) {
            ok = true;
            break;
        }
    }

    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return ok;
}

bool RTLHal::eriModify(uint32_t addr, uint32_t clearBits, uint32_t setBits, uint32_t type) {
    uint32_t val = 0;
    if (!eriRead(addr, val, type)) {
        return false;
    }
    val = (val & ~clearBits) | setBits;
    return eriWrite(addr, RTLBits::EriMask1111, val, type);
}

// ============================================================================
// MAC OCP & GPHY OCP Indirect Buses (8168G+ / 8125 / 8126)
// ============================================================================

uint16_t RTLHal::macOcpRead(uint32_t reg) {
    if (!rtlHasMacOcp(fMacVersion) || (reg & 1U) != 0) {
        return 0;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::OCPDR, reg << 15);
    const uint16_t val = static_cast<uint16_t>(read32(RTLReg::OCPDR) & RTLBits::OcpDataMask);
    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return val;
}

void RTLHal::macOcpWrite(uint32_t reg, uint16_t val) {
    if (!rtlHasMacOcp(fMacVersion) || (reg & 1U) != 0) {
        return;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::OCPDR, RTLBits::OcpFlag | (reg << 15) | static_cast<uint32_t>(val));
    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
}

void RTLHal::macOcpModify(uint32_t reg, uint16_t clearBits, uint16_t setBits) {
    if (!rtlHasMacOcp(fMacVersion) || (reg & 1U) != 0) {
        return;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::OCPDR, reg << 15);
    uint16_t val = static_cast<uint16_t>(read32(RTLReg::OCPDR) & RTLBits::OcpDataMask);
    val = static_cast<uint16_t>((val & ~clearBits) | setBits);
    write32(RTLReg::OCPDR, RTLBits::OcpFlag | (reg << 15) | static_cast<uint32_t>(val));
    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
}

bool RTLHal::gphyOcpRead(uint32_t reg, uint16_t &outVal) {
    if (!rtlHasGphyOcp(fMacVersion) || (reg & 1U) != 0) {
        return false;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::GPHY_OCP, reg << 15);

    bool ok = false;
    for (uint32_t i = 0; i < 20; ++i) {
        IODelay(25);
        const uint32_t raw = read32(RTLReg::GPHY_OCP);
        if ((raw & RTLBits::OcpFlag) != 0) {
            outVal = static_cast<uint16_t>(raw & RTLBits::OcpDataMask);
            ok = true;
            break;
        }
    }

    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return ok;
}

bool RTLHal::gphyOcpWrite(uint32_t reg, uint16_t val) {
    if (!rtlHasGphyOcp(fMacVersion) || (reg & 1U) != 0) {
        return false;
    }

    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::GPHY_OCP, RTLBits::OcpFlag | (reg << 15) | static_cast<uint32_t>(val));

    bool ok = false;
    for (uint32_t i = 0; i < 20; ++i) {
        IODelay(25);
        if ((read32(RTLReg::GPHY_OCP) & RTLBits::OcpFlag) == 0) {
            ok = true;
            break;
        }
    }

    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return ok;
}

bool RTLHal::gphyOcpModify(uint32_t reg, uint16_t clearBits, uint16_t setBits) {
    uint16_t val = 0;
    if (!gphyOcpRead(reg, val)) {
        return false;
    }
    val = static_cast<uint16_t>((val & ~clearBits) | setBits);
    return gphyOcpWrite(reg, val);
}

// ============================================================================
// PCIe PHY (EPHY) Access
// ============================================================================

bool RTLHal::ephyRead(uint16_t reg, uint16_t &outVal) {
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::EPHYAR, RTLBits::EphyReadCmd | (static_cast<uint32_t>(reg & 0x7FU) << RTLBits::EphyRegShift));

    bool ok = false;
    for (uint32_t i = 0; i < 100; ++i) {
        IODelay(10);
        const uint32_t raw = read32(RTLReg::EPHYAR);
        if ((raw & RTLBits::EphyFlag) != 0) {
            outVal = static_cast<uint16_t>(raw & RTLBits::EphyDataMask);
            ok = true;
            break;
        }
    }

    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return ok;
}

bool RTLHal::ephyWrite(uint16_t reg, uint16_t val) {
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(fOcpLock);
    write32(RTLReg::EPHYAR,
            RTLBits::EphyWriteCmd |
            (static_cast<uint32_t>(reg & 0x7FU) << RTLBits::EphyRegShift) |
            static_cast<uint32_t>(val));

    bool ok = false;
    for (uint32_t i = 0; i < 100; ++i) {
        IODelay(10);
        if ((read32(RTLReg::EPHYAR) & RTLBits::EphyFlag) == 0) {
            ok = true;
            break;
        }
    }

    IOSimpleLockUnlockEnableInterrupt(fOcpLock, state);
    return ok;
}

// ============================================================================
// MAC Address Access
// ============================================================================

bool RTLHal::isValidMac(const uint8_t mac[6]) const {
    if ((mac[0] & 0x01U) != 0) {
        return false;
    }
    bool allZero = true;
    bool allFF   = true;
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0x00U) allZero = false;
        if (mac[i] != 0xFFU) allFF   = false;
    }
    return !allZero && !allFF;
}

bool RTLHal::readMacAddress(uint8_t outMac[6]) {
    for (uint16_t i = 0; i < 6; ++i) {
        outMac[i] = read8(static_cast<uint16_t>(RTLReg::MAC0 + i));
    }

    if (isValidMac(outMac)) {
        return true;
    }

    if (rtlHasMacOcp(fMacVersion)) {
        const uint16_t w0 = macOcpRead(0xC000);
        const uint16_t w1 = macOcpRead(0xC002);
        const uint16_t w2 = macOcpRead(0xC004);
        outMac[0] = static_cast<uint8_t>(w0 & 0xFFU);
        outMac[1] = static_cast<uint8_t>((w0 >> 8) & 0xFFU);
        outMac[2] = static_cast<uint8_t>(w1 & 0xFFU);
        outMac[3] = static_cast<uint8_t>((w1 >> 8) & 0xFFU);
        outMac[4] = static_cast<uint8_t>(w2 & 0xFFU);
        outMac[5] = static_cast<uint8_t>((w2 >> 8) & 0xFFU);

        if (isValidMac(outMac)) {
            writeMacAddress(outMac);
            return true;
        }
    }

    RTL_ERR("Failed to read valid MAC address (%02x:%02x:%02x:%02x:%02x:%02x)",
            outMac[0], outMac[1], outMac[2], outMac[3], outMac[4], outMac[5]);
    return false;
}

void RTLHal::writeMacAddress(const uint8_t mac[6]) {
    const uint32_t mac0 = static_cast<uint32_t>(mac[0]) |
                          (static_cast<uint32_t>(mac[1]) << 8) |
                          (static_cast<uint32_t>(mac[2]) << 16) |
                          (static_cast<uint32_t>(mac[3]) << 24);
    const uint32_t mac4 = static_cast<uint32_t>(mac[4]) |
                          (static_cast<uint32_t>(mac[5]) << 8);

    unlockConfigRegs();
    write32(RTLReg::MAC4, mac4);
    write32(RTLReg::MAC0, mac0);
    lockConfigRegs();
    pciCommit();
}

// ============================================================================
// PCIe ASPM L1 + CLKREQ# + Exit-L1 Power Management Engine
// ============================================================================

void RTLHal::probePciExpressCap() {
    fPcieCapOffset     = 0;
    fPcieAspmL1Capable = false;
    fPcieClkPmCapable  = false;

    if (!fPciDevice) {
        return;
    }

    UInt8 offset = 0;
    if (fPciDevice->findPCICapability(kIOPCIPCIExpressCapability, &offset) == 0 || offset == 0) {
        return;
    }

    fPcieCapOffset = offset;
    const uint32_t linkCap = fPciDevice->configRead32(static_cast<UInt8>(fPcieCapOffset + RTLBits::PcieCapLinkCap));
    fPcieAspmL1Capable = (linkCap & RTLBits::PcieLinkCap_AspmL1) != 0;
    fPcieClkPmCapable  = (linkCap & RTLBits::PcieLinkCap_ClkPm) != 0;

    // Bump PCIe Max Read Request Size (DevCtrl +0x08 bits [14:12]) to 4096B (0x5)
    // matching Linux r8169 pcie_set_readrq(pdev, 4096) for high-throughput TSO DMA.
    const UInt8 devCtrlOff = static_cast<UInt8>(fPcieCapOffset + 0x08U);
    uint16_t devCtrl = fPciDevice->configRead16(devCtrlOff);
    devCtrl = static_cast<uint16_t>((devCtrl & ~0x7000U) | 0x5000U);
    fPciDevice->configWrite16(devCtrlOff, devCtrl);
}

void RTLHal::enableExitL1() {
    const uint8_t ver = static_cast<uint8_t>(fMacVersion);
    if (ver >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_34) &&
        ver <= static_cast<uint8_t>(RTLMacVersion::MAC_VER_36)) {
        eriModify(0x0D4, 0, 0x1F00U);
    } else if (ver >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_37) &&
               ver <= static_cast<uint8_t>(RTLMacVersion::MAC_VER_38)) {
        eriModify(0x0D4, 0, 0x0C00U);
    } else if (ver >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_40) &&
               ver <= static_cast<uint8_t>(RTLMacVersion::MAC_VER_53)) {
        eriModify(0x0D4, 0, 0x1F80U);
        macOcpModify(0xC0AC, 0, 0x1F80U);
    } else if (ver >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_60)) {
        macOcpModify(0xC0AC, 0, 0x1F80U);
    }
}

void RTLHal::disableExitL1() {
    const uint8_t ver = static_cast<uint8_t>(fMacVersion);
    if (ver >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_34) &&
        ver <= static_cast<uint8_t>(RTLMacVersion::MAC_VER_38)) {
        eriModify(0x0D4, 0x1F00U, 0);
    } else if (ver >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_40)) {
        if (ver <= static_cast<uint8_t>(RTLMacVersion::MAC_VER_53)) {
            eriModify(0x0D4, 0x1F80U, 0);
        }
        macOcpModify(0xC0AC, 0x1F80U, 0);
    }
}

void RTLHal::applyPcieLinkControlAspm(bool enableAspm, bool enableClkPm) {
    if (!fPciDevice || fPcieCapOffset == 0) {
        return;
    }

    const UInt8 linkCtrlOffset = static_cast<UInt8>(fPcieCapOffset + RTLBits::PcieCapLinkCtrl);
    uint16_t linkCtrl = fPciDevice->configRead16(linkCtrlOffset);

    if (enableAspm && fPcieAspmL1Capable) {
        linkCtrl = static_cast<uint16_t>((linkCtrl & ~RTLBits::PcieLinkCtrl_AspmMask) | RTLBits::PcieLinkCtrl_AspmL1);
        if (enableClkPm && fPcieClkPmCapable) {
            linkCtrl = static_cast<uint16_t>(linkCtrl | RTLBits::PcieLinkCtrl_ClkPmEn);
        } else {
            linkCtrl = static_cast<uint16_t>(linkCtrl & ~RTLBits::PcieLinkCtrl_ClkPmEn);
        }
    } else {
        linkCtrl = static_cast<uint16_t>(linkCtrl & ~(RTLBits::PcieLinkCtrl_AspmMask | RTLBits::PcieLinkCtrl_ClkPmEn));
    }

    fPciDevice->configWrite16(linkCtrlOffset, linkCtrl);
}

void RTLHal::setAspmClkReqEnable(bool enableAspm, bool enableClkReq) {
    if (!rtlSupportsAspm(fMacVersion)) {
        fAspmActive  = false;
        fClkPmActive = false;
        return;
    }

    const bool shouldEnableAspm  = enableAspm && fConfig.enableASPM && fPcieAspmL1Capable;
    const bool shouldEnableClkPm = shouldEnableAspm && enableClkReq && fPcieClkPmCapable;

    if (shouldEnableAspm) {
        enableExitL1();

        unlockConfigRegs();
        write8(RTLReg::Config5, static_cast<uint8_t>(read8(RTLReg::Config5) | RTLBits::Config5_ASPM_en));

        if (shouldEnableClkPm) {
            if (rtlIs8125NewClkReq(fMacVersion)) {
                write8(RTLReg::IntCfg0_8125, static_cast<uint8_t>(read8(RTLReg::IntCfg0_8125) | RTLBits::IntCfg0_ClkReqEn));
            } else {
                write8(RTLReg::Config2, static_cast<uint8_t>(read8(RTLReg::Config2) | RTLBits::Config2_ClkReqEn));
            }
        } else {
            if (rtlIs8125NewClkReq(fMacVersion)) {
                write8(RTLReg::IntCfg0_8125, static_cast<uint8_t>(read8(RTLReg::IntCfg0_8125) & ~RTLBits::IntCfg0_ClkReqEn));
            } else {
                write8(RTLReg::Config2, static_cast<uint8_t>(read8(RTLReg::Config2) & ~RTLBits::Config2_ClkReqEn));
            }
        }
        lockConfigRegs();

        if (rtlHasMacOcp(fMacVersion)) {
            if (shouldEnableClkPm) {
                write32(RTLReg::MISC, read32(RTLReg::MISC) | RTLBits::Misc_PwmEn);
            } else {
                write32(RTLReg::MISC, read32(RTLReg::MISC) & ~RTLBits::Misc_PwmEn);
            }
        }

        pciCommit();
        applyPcieLinkControlAspm(true, shouldEnableClkPm);
        fAspmActive  = true;
        fClkPmActive = shouldEnableClkPm;
    } else {
        applyPcieLinkControlAspm(false, false);

        if (rtlHasMacOcp(fMacVersion)) {
            write32(RTLReg::MISC, read32(RTLReg::MISC) & ~RTLBits::Misc_PwmEn);
        }

        unlockConfigRegs();
        if (rtlIs8125NewClkReq(fMacVersion)) {
            write8(RTLReg::IntCfg0_8125, static_cast<uint8_t>(read8(RTLReg::IntCfg0_8125) & ~RTLBits::IntCfg0_ClkReqEn));
        } else {
            write8(RTLReg::Config2, static_cast<uint8_t>(read8(RTLReg::Config2) & ~RTLBits::Config2_ClkReqEn));
        }
        write8(RTLReg::Config5, static_cast<uint8_t>(read8(RTLReg::Config5) & ~RTLBits::Config5_ASPM_en));
        lockConfigRegs();

        disableExitL1();
        pciCommit();
        fAspmActive  = false;
        fClkPmActive = false;
    }
}

// ============================================================================
// Link Status & Wake-on-LAN Helpers
// ============================================================================

bool RTLHal::isLinkUp() const {
    return (read8(RTLReg::PHYstatus) & RTLBits::PhySts_LinkUp) != 0;
}

uint32_t RTLHal::readLinkSpeedMbps() const {
    const uint16_t status = rtlIs8125Family(fMacVersion)
                          ? read16(RTLReg::PHYstatus)
                          : static_cast<uint16_t>(read8(RTLReg::PHYstatus));

    if ((status & RTLBits::PhySts_LinkUp) == 0) {
        return 0;
    }
    if (rtlIs8126(fMacVersion) && (status & RTLBits::PhySts_5000bpsF)) {
        return 5000;
    }
    if (rtlIs8125Family(fMacVersion) && (status & RTLBits::PhySts_2500bpsF)) {
        return 2500;
    }
    if (status & RTLBits::PhySts_1000bpsF) {
        return 1000;
    }
    if (status & RTLBits::PhySts_100bps) {
        return 100;
    }
    if (status & RTLBits::PhySts_10bps) {
        return 10;
    }
    return 0;
}

bool RTLHal::isFullDuplex() const {
    return (read8(RTLReg::PHYstatus) & RTLBits::PhySts_FullDup) != 0;
}

void RTLHal::configureWol(bool enable) {
    unlockConfigRegs();
    if (enable) {
        write8(RTLReg::Config3, static_cast<uint8_t>(read8(RTLReg::Config3) | RTLBits::Config3_MagicPkt));
        write8(RTLReg::Config5, static_cast<uint8_t>((read8(RTLReg::Config5) | RTLBits::Config5_LanWake) &
                                                     ~(RTLBits::Config5_UWF | RTLBits::Config5_MWF | RTLBits::Config5_BWF)));
    } else {
        write8(RTLReg::Config3, static_cast<uint8_t>(read8(RTLReg::Config3) & ~(RTLBits::Config3_MagicPkt | RTLBits::Config3_LinkUp)));
        write8(RTLReg::Config5, static_cast<uint8_t>(read8(RTLReg::Config5) &
                                                     ~(RTLBits::Config5_LanWake | RTLBits::Config5_UWF | RTLBits::Config5_MWF | RTLBits::Config5_BWF)));
    }
    lockConfigRegs();
    pciCommit();
}
