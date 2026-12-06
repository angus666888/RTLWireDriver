//
//  RTLHal.hpp
//  RTLWireDriver
//
//  Hardware Abstraction Layer (HAL) decoupling register I/O, XID chip
//  identification, soft reset, 16/32-bit interrupt & TxPoll routing,
//  ERI / OCP / EPHY indirect buses, MAC address access, DMA/Jumbo/
//  Multicast/Coalescing setup, LTR, and PCIe ASPM L1 + CLKREQ# power management.
//

#ifndef RTLHal_hpp
#define RTLHal_hpp

#include "RTLHardware.hpp"
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/pci/IOPCIDevice.h>

class RTLHal {
public:
    RTLHal() = default;
    ~RTLHal();

    RTLHal(const RTLHal &) = delete;
    RTLHal &operator=(const RTLHal &) = delete;

    // Lifecycle
    bool init(IOPCIDevice *pciDevice, IOMemoryMap *mmioMap, const RTLDriverConfig &config);
    void cleanup();
    bool isInitialized() const { return fMmioBase != nullptr && fPciDevice != nullptr; }

    // MMIO Primitives
    uint8_t  read8(uint16_t reg) const;
    uint16_t read16(uint16_t reg) const;
    uint32_t read32(uint16_t reg) const;
    void     write8(uint16_t reg, uint8_t val) const;
    void     write16(uint16_t reg, uint16_t val) const;
    void     write32(uint16_t reg, uint32_t val) const;
    void     pciCommit() const;

    // Config Register Lock/Unlock (Cfg9346)
    void unlockConfigRegs() const;
    void lockConfigRegs() const;
    void modifyConfig2(uint8_t clearBits, uint8_t setBits);
    void modifyConfig3(uint8_t clearBits, uint8_t setBits);
    void modifyConfig5(uint8_t clearBits, uint8_t setBits);

    // Chip Identification via TxConfig XID
    bool          identifyChip();
    uint32_t      getXid() const { return fXid; }
    RTLMacVersion getMacVersion() const { return fMacVersion; }
    RTLChipFamily getChipFamily() const { return fChipFamily; }
    const char   *getChipName() const { return fChipName; }
    uint32_t      getMaxSpeedMbps() const { return fMaxSpeedMbps; }
    uint16_t      getPciVendorId() const { return fPciVendorId; }
    uint16_t      getPciDeviceId() const { return fPciDeviceId; }

    // Reset, Quiesce & Hardware Init
    bool softReset(uint32_t timeoutMs = 100);
    bool waitTxRxFifoEmpty(uint32_t timeoutMs = 20);
    void stopTxRx();
    void startTxRx();

    // DMA, Jumbo, Multicast, Coalescing & LTR Configuration
    void applyChipSpecificInit();
    void configureDmaRegisters(uint64_t txRingIova, uint64_t rxRingIova, uint32_t mtu);
    void configureJumbo(uint32_t mtu);
    void configureInterruptCoalescing();
    void enableLtr(bool enable);
    void setMulticastFilter(uint32_t mar0, uint32_t mar4);
    void setRxMode(bool promiscuous, bool allMulticast, bool acceptMulticast);

    // Unified Interrupt Abstraction (810x/8168 16-bit vs 8125/8126 32-bit)
    void     disableInterrupts();
    void     enableInterrupts(uint32_t mask);
    uint32_t readInterruptStatus() const;
    void     ackInterruptStatus(uint32_t status) const;
    uint32_t getDefaultInterruptMask() const;

    // Unified TxPoll Abstraction (810x/8168 0x38 vs 8125/8126 0x90)
    void triggerTxPoll(bool highPriority = false) const;

    // ERI (Extended Register Interface)
    bool     eriRead(uint32_t addr, uint32_t &outVal, uint32_t type = RTLBits::EriTypeExgmac);
    bool     eriWrite(uint32_t addr, uint32_t mask, uint32_t val, uint32_t type = RTLBits::EriTypeExgmac);
    bool     eriModify(uint32_t addr, uint32_t clearBits, uint32_t setBits, uint32_t type = RTLBits::EriTypeExgmac);

    // OCP Indirect Bus (MAC OCP & GPHY OCP for 8168G+/8125/8126)
    uint16_t macOcpRead(uint32_t reg);
    void     macOcpWrite(uint32_t reg, uint16_t val);
    void     macOcpModify(uint32_t reg, uint16_t clearBits, uint16_t setBits);

    bool     gphyOcpRead(uint32_t reg, uint16_t &outVal);
    bool     gphyOcpWrite(uint32_t reg, uint16_t val);
    bool     gphyOcpModify(uint32_t reg, uint16_t clearBits, uint16_t setBits);

    // PCIe PHY (EPHY) Access
    bool     ephyRead(uint16_t reg, uint16_t &outVal);
    bool     ephyWrite(uint16_t reg, uint16_t val);

    // MAC Address Access
    bool readMacAddress(uint8_t outMac[6]);
    void writeMacAddress(const uint8_t mac[6]);

    // PCIe ASPM L1 + CLKREQ# + Exit-L1 Power Management Engine
    void setAspmClkReqEnable(bool enableAspm, bool enableClkReq = true);
    bool isAspmActive() const { return fAspmActive; }
    bool isClkPmActive() const { return fClkPmActive; }
    bool isPcieAspmL1Capable() const { return fPcieAspmL1Capable; }
    bool isPcieClkPmCapable() const { return fPcieClkPmCapable; }

    // Link Status Helpers (PHYstatus 0x6C)
    bool     isLinkUp() const;
    uint32_t readLinkSpeedMbps() const;
    bool     isFullDuplex() const;

    // Wake-on-LAN basic register helper
    void configureWol(bool enable);

private:
    void probePciExpressCap();
    void enableExitL1();
    void disableExitL1();
    void applyPcieLinkControlAspm(bool enableAspm, bool enableClkPm);
    bool isValidMac(const uint8_t mac[6]) const;

    IOPCIDevice        *fPciDevice         { nullptr };
    volatile uint8_t   *fMmioBase          { nullptr };
    IOByteCount         fMmioLength        { 0 };
    IOSimpleLock       *fOcpLock           { nullptr };

    RTLDriverConfig     fConfig            {};
    uint16_t            fPciVendorId       { 0 };
    uint16_t            fPciDeviceId       { 0 };
    uint32_t            fXid               { 0 };
    RTLMacVersion       fMacVersion        { RTLMacVersion::Unknown };
    RTLChipFamily       fChipFamily        { RTLChipFamily::Unknown };
    const char         *fChipName          { "Unknown" };
    uint32_t            fMaxSpeedMbps      { 1000 };

    uint8_t             fPcieCapOffset     { 0 };
    bool                fPcieAspmL1Capable { false };
    bool                fPcieClkPmCapable  { false };
    bool                fAspmActive        { false };
    bool                fClkPmActive       { false };
};

#endif /* RTLHal_hpp */
