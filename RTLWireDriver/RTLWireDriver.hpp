//
//  RTLWireDriver.hpp
//  RTLWireDriver
//
//  Modern, zero-dependency macOS IOKit Ethernet controller driver for
//  Realtek PCIe NICs (810x / 8168 / 8111 / 8411 / 8125 / 8126 / Killer).
//

#ifndef RTLWireDriver_hpp
#define RTLWireDriver_hpp

#include "RTLHardware.hpp"
#include "RTLHal.hpp"
#include "RTLPhy.hpp"
#include "RTLFirmware.hpp"
#include "RTLDmaRing.hpp"

#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOFilterInterruptEventSource.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <IOKit/network/IOBasicOutputQueue.h>
#include <IOKit/network/IONetworkMedium.h>
#include <net/if_media.h>
#include <net/kpi_interface.h>

// Ensure 2.5G / 5G medium constants compile cleanly across macOS 12..26.5 SDKs
#ifndef IFM_2500_T
#define IFM_2500_T 30
#endif
#ifndef IFM_5000_T
#define IFM_5000_T 31
#endif
#ifndef kIOMediumEthernet2500BaseT
#define kIOMediumEthernet2500BaseT (kIOMediumEthernet | IFM_2500_T)
#endif
#ifndef kIOMediumEthernet5000BaseT
#define kIOMediumEthernet5000BaseT (kIOMediumEthernet | IFM_5000_T)
#endif

enum RTLPowerState : unsigned long {
    kRTLPowerStateOff = 0,
    kRTLPowerStateOn  = 1,
    kRTLPowerStateCount
};

class RTLWireDriver : public IOEthernetController {
    OSDeclareDefaultStructors(RTLWireDriver)

public:
    // IOService Lifecycle
    virtual bool init(OSDictionary *properties) override;
    virtual void free() override;
    virtual bool start(IOService *provider) override;
    virtual void stop(IOService *provider) override;

    // IONetworkController / IOEthernetController Overrides
    virtual IOReturn enable(IONetworkInterface *netif) override;
    virtual IOReturn disable(IONetworkInterface *netif) override;
    virtual UInt32   outputPacket(mbuf_t m, void *param) override;
    virtual void     getPacketBufferConstraints(IOPacketBufferConstraints *constraints) const override;
    virtual IOOutputQueue *createOutputQueue() override;
    virtual const OSString *newVendorString() const override;
    virtual const OSString *newModelString() const override;
    virtual IOReturn selectMedium(const IONetworkMedium *medium) override;
    virtual bool     configureInterface(IONetworkInterface *interface) override;
    virtual bool     createWorkLoop() override;
    virtual IOWorkLoop *getWorkLoop() const override;

    // Ethernet Address, Filters, MTU & Offloads
    virtual IOReturn getHardwareAddress(IOEthernetAddress *addr) override;
    virtual IOReturn setHardwareAddress(const IOEthernetAddress *addr) override;
    virtual IOReturn setPromiscuousMode(bool active) override;
    virtual IOReturn setMulticastMode(bool active) override;
    virtual IOReturn setMulticastList(IOEthernetAddress *addrs, UInt32 count) override;
    virtual IOReturn getMaxPacketSize(UInt32 *maxSize) const override;
    virtual IOReturn getMinPacketSize(UInt32 *minSize) const override;
    virtual IOReturn setMaxPacketSize(UInt32 maxSize) override;
    virtual UInt32   getFeatures() const override;
    virtual IOReturn getChecksumSupport(UInt32 *checksumMask,
                                        UInt32 checksumFamily,
                                        bool isOutput) override;

    // Power Management (Sleep / Wake)
    virtual IOReturn registerWithPolicyMaker(IOService *policyMaker) override;
    virtual IOReturn setPowerState(unsigned long powerStateOrdinal, IOService *whatDevice) override;
    virtual unsigned long maxCapabilityForDomainState(IOPMPowerFlags domainState) override;
    virtual unsigned long initialPowerStateForDomainState(IOPMPowerFlags domainState) override;
    virtual unsigned long powerStateForDomainState(IOPMPowerFlags domainState) override;

    // Helpers invoked by RTLDmaRing on Rx path
    mbuf_t allocRxPacket(UInt32 size) { return allocatePacket(size); }
    void   applyRxChecksum(mbuf_t m, UInt32 mask) {
        setChecksumResult(m, kChecksumFamilyTCPIP, mask, mask);
    }
    void   recordRxIfnetStats(uint64_t packets, uint64_t bytes, uint64_t errors);

private:
    // Initialization & Teardown Helpers
    void loadConfiguration();
    bool readConfigBool(const char *propName, const char *bootArgName, bool defaultVal) const;
    bool mapDeviceRegisters();
    bool setupInterrupts();
    bool createMediumDictionary();
    void addMediumEntry(OSDictionary *dict, RTLMediumIndex index, IOMediumType type, UInt64 speedBps);
    void publishDiagnosticProperties();

    // Hardware Bring-up, Recovery & Runtime Helpers
    bool bringUpHardware();
    void recoverHardware();
    void applyMulticastAndRxMode();
    void updateLinkStatus();
    void handlePowerStateChange(unsigned long newPowerState);
    static uint32_t etherCrc32(const uint8_t *data, uint32_t len);

    // Static WorkLoop Trampolines
    static bool interruptFilter(OSObject *owner, IOFilterInterruptEventSource *src);
    static void interruptOccurred(OSObject *owner, IOInterruptEventSource *src, int count);
    static void watchdogTimeout(OSObject *owner, IOTimerEventSource *src);
    static IOReturn powerStateAction(OSObject *owner, void *arg0, void *arg1, void *arg2, void *arg3);

    // Provider, MMIO, HAL, PHY & DMA Engine
    IOPCIDevice        *fPciDevice      { nullptr };
    IOMemoryMap        *fMmioMap        { nullptr };
    RTLHal              fHal            {};
    RTLPhy              fPhy            {};
    RTLDmaRing          fDmaRing        {};
    RTLDriverConfig     fConfig         {};

    // WorkLoop & Event Sources
    IOWorkLoop                   *fWorkLoop       { nullptr };
    IOFilterInterruptEventSource *fIntrSource     { nullptr };
    IOTimerEventSource           *fWatchdogTimer  { nullptr };
    bool                          fUsingMsi       { false };
    bool                          fWatchdogArmed  { false };

    // Networking State
    IOEthernetInterface *fNetif         { nullptr };
    ifnet_t              fIfnet         { nullptr };
    IONetworkStats      *fNetStats      { nullptr };
    IOEthernetStats     *fEtherStats    { nullptr };
    OSDictionary        *fMediumDict    { nullptr };
    const IONetworkMedium *fMediumTable[kRTLMediumCount] {};
    RTLMediumIndex       fSelectedMediumIdx { kRTLMediumAuto };
    IOEthernetAddress    fMacAddress    {};

    // Hardware / Filter / Power State
    uint32_t             fMtu               { 1500U };
    uint32_t             fMulticastFilter[2]{ 0U, 0U };
    uint32_t             fIntrMask          { 0U };
    volatile uint32_t    fPendingIntrStatus { 0U };
    uint64_t             fLastTxReclaimSeq  { 0ULL };
    uint8_t              fLinkPollRetries   { 0U };
    unsigned long        fCurrentPowerState { kRTLPowerStateOn };
    bool                 fNetifEnabled      { false };
    bool                 fLinkUp            { false };
    uint32_t                      fLinkSpeedMbps   { 0 };
    bool                 fPromiscuous       { false };
    bool                 fAllMulticast      { false };
};

#endif /* RTLWireDriver_hpp */
