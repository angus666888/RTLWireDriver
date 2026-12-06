//
//  RTLHardware.hpp
//  RTLWireDriver
//
//  Hardware register definitions, chip family/MAC version enumerations,
//  XID lookup metadata, PHY/MMD/Firmware constants, and 16-byte DMA
//  descriptors ported from Linux mainline r8169 unified PCIe architecture.
//

#ifndef RTLHardware_hpp
#define RTLHardware_hpp

#include <libkern/OSTypes.h>
#include <IOKit/IOLib.h>

// ============================================================================
// Logging Helpers
// ============================================================================

#define RTL_LOG(fmt, ...) IOLog("RTLWireDriver: " fmt "\n", ##__VA_ARGS__)
#define RTL_ERR(fmt, ...) IOLog("RTLWireDriver [ERR]: " fmt "\n", ##__VA_ARGS__)
#define RTL_DBG(enabled, fmt, ...)                                      \
    do {                                                                \
        if (enabled) {                                                  \
            IOLog("RTLWireDriver [DBG]: " fmt "\n", ##__VA_ARGS__);     \
        }                                                               \
    } while (0)

// ============================================================================
// Driver Runtime Configuration (boot-args > DeviceProperties > Info.plist)
// ============================================================================

struct RTLDriverConfig {
    bool enableASPM  { true };
    bool enableClkPM { false };
    bool enableEEE   { false };
    bool enableLTR  { true };
    bool enableMSI  { true };
    bool enableWOL  { false };
    bool debugLog   { false };
};

// ============================================================================
// Chip Family & MAC Version Enumerations (PCIe Families Only)
// ============================================================================

enum class RTLChipFamily : uint8_t {
    Unknown = 0,
    RTL810x,    // 100M PCIe: 8101E..8107E, 8401, 8402
    RTL8168,    // 1G PCIe:   8168B..H, EP, FP, KB, KD, 8411/B, 8118/8119, Killer E2600
    RTL8125,    // 2.5G PCIe: 8125A/B/BP/CP/D, Killer E3000
    RTL8126     // 5G PCIe:   8126A, Killer E5000
};

// Mirrors Linux mainline r8169 mac_version ordering for PCIe chips.
enum class RTLMacVersion : uint8_t {
    Unknown = 0,

    // 100M PCIe (8101E / 8102E / 8103E)
    MAC_VER_07 = 7,   // RTL8101E
    MAC_VER_08 = 8,   // RTL8101E
    MAC_VER_09 = 9,   // RTL8101E
    MAC_VER_10 = 10,  // RTL8100E / 8101E
    MAC_VER_14 = 14,  // RTL8102E
    MAC_VER_17 = 17,  // RTL8102EL / 8103E

    // 1G PCIe Early (8168B / C / CP / D / DP)
    MAC_VER_11 = 11,  // RTL8168B rev 1
    MAC_VER_12 = 12,  // RTL8168B rev 2
    MAC_VER_19 = 19,  // RTL8168C rev 1
    MAC_VER_20 = 20,  // RTL8168C rev 2
    MAC_VER_22 = 22,  // RTL8168C rev 3
    MAC_VER_23 = 23,  // RTL8168CP rev 1
    MAC_VER_24 = 24,  // RTL8168CP rev 2
    MAC_VER_25 = 25,  // RTL8168D rev 1
    MAC_VER_26 = 26,  // RTL8168D rev 2
    MAC_VER_27 = 27,  // RTL8168DP rev 2
    MAC_VER_28 = 28,  // RTL8168DP rev 3

    // 100M PCIe Mid (8105E / 8401)
    MAC_VER_29 = 29,  // RTL8105E rev 1 / RTL8401
    MAC_VER_30 = 30,  // RTL8105E rev 2

    // 1G PCIe Mid (8168E / E-VL / F / 8411) & 100M (8402 / 8106E)
    MAC_VER_32 = 32,  // RTL8168E rev 1
    MAC_VER_33 = 33,  // RTL8168E rev 2
    MAC_VER_34 = 34,  // RTL8168E-VL
    MAC_VER_35 = 35,  // RTL8168F rev 1
    MAC_VER_36 = 36,  // RTL8168F rev 2
    MAC_VER_37 = 37,  // RTL8402 (100M)
    MAC_VER_38 = 38,  // RTL8411 (1G)
    MAC_VER_39 = 39,  // RTL8106E (100M)

    // 1G PCIe Modern (8168G / GU / 8411B / H / EP / FP / KB / KD) & 8107E
    MAC_VER_40 = 40,  // RTL8168G / 8111G
    MAC_VER_42 = 42,  // RTL8168GU / 8111GU (ASPM erratum)
    MAC_VER_43 = 43,  // RTL8106EUS / 8107E (100M, ASPM erratum)
    MAC_VER_44 = 44,  // RTL8411B
    MAC_VER_46 = 46,  // RTL8168H / 8111H / 8118 / 8119 / Killer E2600 / 8168KB
    MAC_VER_48 = 48,  // RTL8168H rev B / 8168KD
    MAC_VER_49 = 49,  // RTL8168EP rev 1
    MAC_VER_50 = 50,  // RTL8168EP rev 2
    MAC_VER_51 = 51,  // RTL8168EP rev 3
    MAC_VER_52 = 52,  // RTL8168FP / RTL8117
    MAC_VER_53 = 53,  // RTL8168FP rev 2

    // 2.5G PCIe (RTL8125A / B / D / CP / BP, Killer E3000)
    MAC_VER_60 = 60,  // RTL8125A rev 1
    MAC_VER_61 = 61,  // RTL8125A rev 2
    MAC_VER_63 = 63,  // RTL8125B / Killer E3000
    MAC_VER_64 = 64,  // RTL8125D
    MAC_VER_65 = 65,  // RTL8125CP
    MAC_VER_66 = 66,  // RTL8125BP

    // 5G PCIe (RTL8126A / Killer E5000)
    MAC_VER_70 = 70   // RTL8126A rev 1/2/3
};

// Chip family & capability predicates
static inline bool rtlIs8125Family(RTLMacVersion v) {
    return static_cast<uint8_t>(v) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_60);
}

static inline bool rtlIs8126(RTLMacVersion v) {
    return v == RTLMacVersion::MAC_VER_70;
}

static inline bool rtlIs8125NewClkReq(RTLMacVersion v) {
    return static_cast<uint8_t>(v) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_64);
}

static inline bool rtlHasMacOcp(RTLMacVersion v) {
    return static_cast<uint8_t>(v) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_40);
}

static inline bool rtlHasGphyOcp(RTLMacVersion v) {
    return static_cast<uint8_t>(v) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_40);
}

static inline bool rtlHasEri(RTLMacVersion v) {
    return static_cast<uint8_t>(v) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_25);
}

static inline bool rtlUsesTxDescV2(RTLMacVersion v) {
    // 8102E (VER_14) and 8168C+ (VER_19+) through 8126A use TD1 (v2) checksum/TSO layout.
    return v != RTLMacVersion::MAC_VER_07 &&
           v != RTLMacVersion::MAC_VER_08 &&
           v != RTLMacVersion::MAC_VER_09 &&
           v != RTLMacVersion::MAC_VER_10 &&
           v != RTLMacVersion::MAC_VER_11 &&
           v != RTLMacVersion::MAC_VER_12 &&
           v != RTLMacVersion::Unknown;
}

static inline bool rtlSupportsAspm(RTLMacVersion v) {
    if (static_cast<uint8_t>(v) < static_cast<uint8_t>(RTLMacVersion::MAC_VER_32)) {
        return false;
    }
    if (v == RTLMacVersion::MAC_VER_42 || v == RTLMacVersion::MAC_VER_43) {
        return false;
    }
    return true;
}

static inline bool rtlSupportsJumbo(RTLMacVersion v, RTLChipFamily family) {
    if (family == RTLChipFamily::RTL810x) {
        return false;
    }
    return static_cast<uint8_t>(v) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_19);
}

struct RTLChipInfo {
    uint32_t      xidMask;
    uint32_t      xidValue;
    RTLMacVersion macVersion;
    RTLChipFamily family;
    const char   *name;
    uint32_t      maxSpeedMbps;
};

// ============================================================================
// Medium Enumeration
// ============================================================================

enum RTLMediumIndex : uint32_t {
    kRTLMediumAuto = 0,
    kRTLMedium10Half,
    kRTLMedium10Full,
    kRTLMedium100Half,
    kRTLMedium100Full,
    kRTLMedium1000Full,
    kRTLMedium2500Full,
    kRTLMedium5000Full,
    kRTLMediumCount
};

// ============================================================================
// Register Offsets (MMIO BAR)
// ============================================================================

namespace RTLReg {
    static constexpr uint16_t MAC0                = 0x00;
    static constexpr uint16_t MAC4                = 0x04;
    static constexpr uint16_t MAR0                = 0x08;
    static constexpr uint16_t MAR4                = 0x0C;
    static constexpr uint16_t CounterAddrLow      = 0x10;
    static constexpr uint16_t CounterAddrHigh     = 0x14;
    static constexpr uint16_t LEDSEL0_8125        = 0x18;
    static constexpr uint16_t TxDescStartAddrLow  = 0x20;
    static constexpr uint16_t TxDescStartAddrHigh = 0x24;
    static constexpr uint16_t TxHDescStartAddrLow = 0x28;
    static constexpr uint16_t TxHDescStartAddrHigh= 0x2C;

    static constexpr uint16_t IntCfg0_8125        = 0x34;
    static constexpr uint16_t ChipCmd             = 0x37;
    static constexpr uint16_t TxPoll_8168         = 0x38;
    static constexpr uint16_t IntrMask_8125       = 0x38;
    static constexpr uint16_t IntrMask_8168       = 0x3C;
    static constexpr uint16_t IntrStatus_8125     = 0x3C;
    static constexpr uint16_t IntrStatus_8168     = 0x3E;

    static constexpr uint16_t TxConfig            = 0x40;
    static constexpr uint16_t RxConfig            = 0x44;
    static constexpr uint16_t TCTR                = 0x48;
    static constexpr uint16_t Cfg9346             = 0x50;
    static constexpr uint16_t Config0             = 0x51;
    static constexpr uint16_t Config1             = 0x52;
    static constexpr uint16_t Config2             = 0x53;
    static constexpr uint16_t Config3             = 0x54;
    static constexpr uint16_t Config4             = 0x55;
    static constexpr uint16_t Config5             = 0x56;
    static constexpr uint16_t TDFNR               = 0x57;
    static constexpr uint16_t TimerInt            = 0x58;

    static constexpr uint16_t PHYAR               = 0x60;
    static constexpr uint16_t CSIDR               = 0x64;
    static constexpr uint16_t CSIAR               = 0x68;
    static constexpr uint16_t PHYstatus           = 0x6C;
    static constexpr uint16_t MACDBG              = 0x6D;
    static constexpr uint16_t GPIO                = 0x6E;
    static constexpr uint16_t PMCH                = 0x6F;

    static constexpr uint16_t ERIDR               = 0x70;
    static constexpr uint16_t ERIAR               = 0x74;
    static constexpr uint16_t IntCfg1_8125        = 0x7A;
    static constexpr uint16_t EPHY_RXER_NUM       = 0x7C;
    static constexpr uint16_t EPHYAR              = 0x80;

    static constexpr uint16_t TxPoll_8125         = 0x90;
    static constexpr uint16_t IntMitiV2_0_Rx      = 0xA0;
    static constexpr uint16_t IntMitiV2_0_Tx      = 0xA8;

    static constexpr uint16_t OCPDR               = 0xB0;
    static constexpr uint16_t OCPAR               = 0xB4;
    static constexpr uint16_t ComboLtrExtend      = 0xB6;
    static constexpr uint16_t GPHY_OCP            = 0xB8;

    static constexpr uint16_t RDSAR1              = 0xD0;
    static constexpr uint16_t MCU                 = 0xD3;
    static constexpr uint16_t RxMaxSize           = 0xDA;
    static constexpr uint16_t CPlusCmd            = 0xE0;
    static constexpr uint16_t IntrMitigate        = 0xE2;
    static constexpr uint16_t RxDescAddrLow       = 0xE4;
    static constexpr uint16_t RxDescAddrHigh      = 0xE8;
    static constexpr uint16_t MaxTxPacketSize     = 0xEC;
    static constexpr uint16_t MISC                = 0xF0;
    static constexpr uint16_t MISC2               = 0xF2;

    static constexpr uint16_t MaxTxPacketSize_8125= 0x03EC;
    static constexpr uint16_t SwTailPtr0_8125     = 0x2800;
    static constexpr uint16_t HwCloPtr0_8125      = 0x2802;
    static constexpr uint16_t RssCtrl_8125        = 0x4500;
    static constexpr uint16_t QNumCtrl_8125       = 0x4800;
    static constexpr uint16_t RxDescCtrl_8125     = 0x00D8;
    static constexpr uint16_t PauseCtrl_8125      = 0x0382;
}

// ============================================================================
// Register Bit Definitions
// ============================================================================

namespace RTLBits {
    // ChipCmd (0x37)
    static constexpr uint8_t CmdReset        = (1U << 4);
    static constexpr uint8_t CmdRxEnb        = (1U << 3);
    static constexpr uint8_t CmdTxEnb        = (1U << 2);
    static constexpr uint8_t RxBufEmpty      = (1U << 0);

    // TxPoll
    static constexpr uint8_t TxPoll8168_HPQ  = (1U << 7);
    static constexpr uint8_t TxPoll8168_NPQ  = (1U << 6);
    static constexpr uint8_t TxPoll8125_NPQ  = (1U << 0);
    static constexpr uint8_t TxPoll8125_HPQ  = (1U << 1);

    // Interrupt Status / Mask bits
    static constexpr uint32_t IntrRxOK       = (1U << 0);
    static constexpr uint32_t IntrRxErr      = (1U << 1);
    static constexpr uint32_t IntrTxOK       = (1U << 2);
    static constexpr uint32_t IntrTxErr      = (1U << 3);
    static constexpr uint32_t IntrRxOverflow = (1U << 4);
    static constexpr uint32_t IntrLinkChg    = (1U << 5);
    static constexpr uint32_t IntrRxFIFOOver = (1U << 6);
    static constexpr uint32_t IntrTxDescUnav = (1U << 7);
    static constexpr uint32_t IntrSWInt      = (1U << 8);
    static constexpr uint32_t IntrPCS        = (1U << 14);
    static constexpr uint32_t IntrSYSErr     = (1U << 15);
    static constexpr uint32_t IntrMaskAll16  = 0xFFFFU;
    static constexpr uint32_t IntrMaskAll32  = 0xFFFFFFFFU;

    // IntCfg0_8125 (0x34)
    static constexpr uint8_t IntCfg0_Enable    = (1U << 0);
    static constexpr uint8_t IntCfg0_ClkReqEn  = (1U << 3);

    // TxConfig (0x40)
    static constexpr uint32_t TxIfgNormal     = (3U << 24);
    static constexpr uint32_t TxDmaUnlimited  = (7U << 8);
    static constexpr uint32_t TxAutoFifo      = (1U << 7);

    // RxConfig (0x44)
    static constexpr uint32_t RxCfg_FetchDflt8125   = (0x8U << 27);
    static constexpr uint32_t RxCfg_Rx128IntEn      = (1U << 15);
    static constexpr uint32_t RxCfg_RxMultiEn       = (1U << 14);
    static constexpr uint32_t RxCfg_EarlyOff        = (1U << 11);
    static constexpr uint32_t RxCfg_FifoThreshNone  = (7U << 13);
    static constexpr uint32_t RxCfg_DmaUnlimited    = (7U << 8);
    static constexpr uint32_t RxCfg_AcceptErr       = (1U << 5);
    static constexpr uint32_t RxCfg_AcceptRunt      = (1U << 4);
    static constexpr uint32_t RxCfg_AcceptBroadcast = (1U << 3);
    static constexpr uint32_t RxCfg_AcceptMulticast = (1U << 2);
    static constexpr uint32_t RxCfg_AcceptMyPhys    = (1U << 1);
    static constexpr uint32_t RxCfg_AcceptAllPhys   = (1U << 0);
    static constexpr uint32_t RxCfg_RxFifoEmpty     = (1U << 16);
    static constexpr uint32_t RxCfg_TxFifoEmpty     = (1U << 17);
    static constexpr uint32_t RxCfg_AcceptMask      = 0x3FU;

    // Cfg9346 (0x50)
    static constexpr uint8_t Cfg9346_Lock    = 0x00U;
    static constexpr uint8_t Cfg9346_Unlock  = 0xC0U;

    // Config2 (0x53)
    static constexpr uint8_t Config2_ClkReqEn = (1U << 7);
    static constexpr uint8_t Config2_MSIEn    = (1U << 5);

    // Config3 (0x54)
    static constexpr uint8_t Config3_MagicPkt = (1U << 5);
    static constexpr uint8_t Config3_LinkUp   = (1U << 4);
    static constexpr uint8_t Config3_JumboEn0 = (1U << 2);

    // Config4 (0x55)
    static constexpr uint8_t Config4_JumboEn1 = (1U << 1);

    // Config5 (0x56)
    static constexpr uint8_t Config5_BWF      = (1U << 6);
    static constexpr uint8_t Config5_MWF      = (1U << 5);
    static constexpr uint8_t Config5_UWF      = (1U << 4);
    static constexpr uint8_t Config5_SpiEn    = (1U << 3);
    static constexpr uint8_t Config5_LanWake  = (1U << 1);
    static constexpr uint8_t Config5_ASPM_en  = (1U << 0);

    // PHYAR (0x60)
    static constexpr uint32_t PhyarFlag       = 0x80000000U;
    static constexpr uint32_t PhyarWriteCmd   = 0x80000000U;
    static constexpr uint32_t PhyarReadCmd    = 0x00000000U;
    static constexpr uint32_t PhyarRegShift   = 16U;
    static constexpr uint32_t PhyarDataMask   = 0x0000FFFFU;

    // PHYstatus (0x6C)
    static constexpr uint16_t PhySts_5000bpsF = (1U << 12);
    static constexpr uint16_t PhySts_2500bpsF = (1U << 10);
    static constexpr uint16_t PhySts_TBI      = (1U << 7);
    static constexpr uint16_t PhySts_TxFlow   = (1U << 6);
    static constexpr uint16_t PhySts_RxFlow   = (1U << 5);
    static constexpr uint16_t PhySts_1000bpsF = (1U << 4);
    static constexpr uint16_t PhySts_100bps   = (1U << 3);
    static constexpr uint16_t PhySts_10bps    = (1U << 2);
    static constexpr uint16_t PhySts_LinkUp   = (1U << 1);
    static constexpr uint16_t PhySts_FullDup  = (1U << 0);

    // CPlusCmd (0xE0)
    static constexpr uint16_t CPlus_RxVlan    = (1U << 6);
    static constexpr uint16_t CPlus_RxChkSum  = (1U << 5);
    static constexpr uint16_t CPlus_PCIDAC    = (1U << 4);
    static constexpr uint16_t CPlus_PCIMulRW  = (1U << 3);

    // ComboLtrExtend (0xB6)
    static constexpr uint8_t ComboLtrExtendEn = (1U << 0);

    // MISC (0xF0)
    static constexpr uint32_t Misc_TxPlaRst    = (1U << 29);
    static constexpr uint32_t Misc_DisableLan  = (1U << 23);
    static constexpr uint32_t Misc_PwmEn       = (1U << 22);
    static constexpr uint32_t Misc_RxDvGatedEn = (1U << 19);
    static constexpr uint32_t Misc_EarlyTally  = (1U << 16);

    // ERIAR (0x74)
    static constexpr uint32_t EriFlag          = 0x80000000U;
    static constexpr uint32_t EriWriteCmd      = 0x80000000U;
    static constexpr uint32_t EriReadCmd       = 0x00000000U;
    static constexpr uint32_t EriTypeExgmac    = (0x00U << 16);
    static constexpr uint32_t EriTypeMsix      = (0x01U << 16);
    static constexpr uint32_t EriTypeAsf       = (0x02U << 16);
    static constexpr uint32_t EriMask0001      = (0x1U << 12);
    static constexpr uint32_t EriMask0010      = (0x2U << 12);
    static constexpr uint32_t EriMask0100      = (0x4U << 12);
    static constexpr uint32_t EriMask1000      = (0x8U << 12);
    static constexpr uint32_t EriMask0011      = (0x3U << 12);
    static constexpr uint32_t EriMask0101      = (0x5U << 12);
    static constexpr uint32_t EriMask1100      = (0xCU << 12);
    static constexpr uint32_t EriMask1111      = (0xFU << 12);

    // OCPDR (0xB0) / GPHY_OCP (0xB8)
    static constexpr uint32_t OcpFlag          = 0x80000000U;
    static constexpr uint32_t OcpDataMask      = 0x0000FFFFU;

    // EPHYAR (0x80)
    static constexpr uint32_t EphyFlag         = 0x80000000U;
    static constexpr uint32_t EphyWriteCmd     = 0x80000000U;
    static constexpr uint32_t EphyReadCmd      = 0x00000000U;
    static constexpr uint32_t EphyRegShift     = 16U;
    static constexpr uint32_t EphyDataMask     = 0x0000FFFFU;

    // PCIe Capability offsets
    static constexpr uint8_t  PcieCapLinkCap   = 0x0CU;
    static constexpr uint8_t  PcieCapLinkCtrl  = 0x10U;
    static constexpr uint32_t PcieLinkCap_AspmL0s   = (1U << 10);
    static constexpr uint32_t PcieLinkCap_AspmL1    = (1U << 11);
    static constexpr uint32_t PcieLinkCap_ClkPm     = (1U << 18);
    static constexpr uint16_t PcieLinkCtrl_AspmMask = 0x0003U;
    static constexpr uint16_t PcieLinkCtrl_AspmL0s  = 0x0001U;
    static constexpr uint16_t PcieLinkCtrl_AspmL1   = 0x0002U;
    static constexpr uint16_t PcieLinkCtrl_ClkPmEn  = (1U << 8);
}

// ============================================================================
// Standard MII & Clause 45 MMD Constants
// ============================================================================

namespace RTLMii {
    static constexpr uint8_t  BMCR             = 0x00; // Basic Mode Control
    static constexpr uint8_t  BMSR             = 0x01; // Basic Mode Status
    static constexpr uint8_t  PHYSID1          = 0x02;
    static constexpr uint8_t  PHYSID2          = 0x03;
    static constexpr uint8_t  ADVERTISE        = 0x04;
    static constexpr uint8_t  LPA              = 0x05;
    static constexpr uint8_t  CTRL1000         = 0x09;
    static constexpr uint8_t  STAT1000         = 0x0A;
    static constexpr uint8_t  MMD_CTRL         = 0x0D;
    static constexpr uint8_t  MMD_DATA         = 0x0E;
    static constexpr uint8_t  PAGE_SELECT      = 0x1F;

    // BMCR bits
    static constexpr uint16_t BMCR_RESET       = (1U << 15);
    static constexpr uint16_t BMCR_SPEED100    = (1U << 13);
    static constexpr uint16_t BMCR_ANENABLE    = (1U << 12);
    static constexpr uint16_t BMCR_PDOWN       = (1U << 11);
    static constexpr uint16_t BMCR_ISOLATE     = (1U << 10);
    static constexpr uint16_t BMCR_ANRESTART   = (1U << 9);
    static constexpr uint16_t BMCR_FULLDPLX    = (1U << 8);
    static constexpr uint16_t BMCR_SPEED1000   = (1U << 6);

    // ADVERTISE bits
    static constexpr uint16_t ADV_CSMA         = 0x0001U;
    static constexpr uint16_t ADV_10HALF       = 0x0020U;
    static constexpr uint16_t ADV_10FULL       = 0x0040U;
    static constexpr uint16_t ADV_100HALF      = 0x0080U;
    static constexpr uint16_t ADV_100FULL      = 0x0100U;
    static constexpr uint16_t ADV_PAUSE_CAP    = 0x0400U;
    static constexpr uint16_t ADV_PAUSE_ASYM   = 0x0800U;

    // CTRL1000 bits
    static constexpr uint16_t ADV_1000HALF     = 0x0100U;
    static constexpr uint16_t ADV_1000FULL     = 0x0200U;

    // MMD_CTRL function bits
    static constexpr uint16_t MMD_FUNC_ADDR    = 0x0000U;
    static constexpr uint16_t MMD_FUNC_DATA    = 0x4000U;

    // MMD Device Addresses
    static constexpr uint8_t  MDIO_MMD_AN      = 7;
    static constexpr uint16_t MDIO_AN_EEE_ADV  = 0x003C; // 100M/1G EEE
    static constexpr uint16_t MDIO_AN_EEE_ADV2 = 0x003E; // 2.5G/5G EEE
    static constexpr uint16_t MDIO_AN_10GBT_C  = 0x0020; // MultiGBASE-T AN Control
    static constexpr uint16_t ADV_2500FULL_MMD = (1U << 7);
    static constexpr uint16_t ADV_5000FULL_MMD = (1U << 8);
    static constexpr uint16_t EEE_ADV_100FULL  = (1U << 1);
    static constexpr uint16_t EEE_ADV_1000FULL = (1U << 2);
    static constexpr uint16_t EEE_ADV2_2500    = (1U << 0);
    static constexpr uint16_t EEE_ADV2_5000    = (1U << 1);

    // GPHY OCP direct standard register base (8168G+/8125/8126)
    static constexpr uint32_t GPHY_OCP_STD_BASE = 0xA400U;
    static constexpr uint32_t GPHY_OCP_EEE_ADV  = 0xA5D0U;
    static constexpr uint32_t GPHY_OCP_MULTIG   = 0xA5D4U;
    static constexpr uint32_t GPHY_OCP_EEE_ADV2 = 0xA6D4U;
}

// ============================================================================
// 16-Byte Hardware DMA Descriptors (Little-Endian, 256-Byte Ring Alignment)
// ============================================================================

struct alignas(16) RTLTxDesc {
    uint32_t opts1;     // OWN, EOR, FS, LS, TSO / v1 csum / len
    uint32_t opts2;     // VLAN tag, v2 csum, TSO MSS (8102E/8168C+/8125/8126)
    uint64_t addr;      // 64-bit DMA bus address (IOVA-safe via IODMACommand)
};
static_assert(sizeof(RTLTxDesc) == 16, "RTLTxDesc must be exactly 16 bytes");

struct alignas(16) RTLRxDesc {
    uint32_t opts1;     // OWN, EOR, FS, LS, error flags, frame length / buffer size
    uint32_t opts2;     // VLAN tag, IPv4/IPv6/TCP/UDP checksum status, RSS
    uint64_t addr;      // 64-bit DMA bus address (IOVA-safe via IODMACommand)
};
static_assert(sizeof(RTLRxDesc) == 16, "RTLRxDesc must be exactly 16 bytes");

namespace RTLDescBits {
    // Common opts1 bits
    static constexpr uint32_t DescOwn         = (1U << 31);
    static constexpr uint32_t RingEnd         = (1U << 30);
    static constexpr uint32_t FirstFrag       = (1U << 29);
    static constexpr uint32_t LastFrag        = (1U << 28);
    static constexpr uint32_t TxLenMask       = 0x0000FFFFU;

    // Tx v1 (8168B / 8101E) opts1
    static constexpr uint32_t TD0_LargeSend   = (1U << 27);
    static constexpr uint32_t TD0_IP_CS       = (1U << 18);
    static constexpr uint32_t TD0_UDP_CS      = (1U << 17);
    static constexpr uint32_t TD0_TCP_CS      = (1U << 16);
    static constexpr uint32_t TD0_MSS_SHIFT   = 16U;

    // Tx v2 (8102E / 8168C+ / 8125 / 8126) opts1 & opts2
    static constexpr uint32_t TD1_GTSENV4     = (1U << 26); // opts1
    static constexpr uint32_t TD1_GTSENV6     = (1U << 25); // opts1
    static constexpr uint32_t TD1_GTTCPHO_SH  = 18U;        // opts1
    static constexpr uint32_t TD1_GTTCPHO_MAX = 0x70U;

    static constexpr uint32_t TD1_UDP_CS      = (1U << 31); // opts2
    static constexpr uint32_t TD1_TCP_CS      = (1U << 30); // opts2
    static constexpr uint32_t TD1_IPv4_CS     = (1U << 29); // opts2
    static constexpr uint32_t TD1_IPv6_CS     = (1U << 28); // opts2
    static constexpr uint32_t TD1_TCPHO_SH    = 18U;        // opts2
    static constexpr uint32_t TD1_TCPHO_MAX   = 0x3FFU;
    static constexpr uint32_t TD1_MSS_SHIFT   = 18U;        // opts2
    static constexpr uint32_t TD_MSS_MAX      = 0x07FFU;
    static constexpr uint32_t TxVlanTag       = (1U << 17); // opts2

    // Rx opts1
    static constexpr uint32_t RxRes           = (1U << 21);
    static constexpr uint32_t RxRunt          = (1U << 20);
    static constexpr uint32_t RxCRC           = (1U << 19);
    static constexpr uint32_t RxPID1          = (1U << 18);
    static constexpr uint32_t RxPID0          = (1U << 17);
    static constexpr uint32_t RxIPF           = (1U << 16);
    static constexpr uint32_t RxUDPF          = (1U << 15);
    static constexpr uint32_t RxTCPF          = (1U << 14);
    static constexpr uint32_t RxLengthMask    = 0x00003FFFU;

    // Rx opts2
    static constexpr uint32_t RxVlanTag       = (1U << 16);
    static constexpr uint32_t RxVlanMask      = 0x0000FFFFU;
    static constexpr uint32_t RxV4F           = (1U << 30); // IPv4 frame (8168C+/8125/8126)
    static constexpr uint32_t RxV6F           = (1U << 31); // IPv6 frame (8168C+/8125/8126)
}

// ============================================================================
// Linux r8169_firmware.c Micro-Patch Opcodes
// ============================================================================

enum RTLFwOpcode : uint8_t {
    kRTLFwPhyRead              = 0x0,
    kRTLFwPhyDataOr            = 0x1,
    kRTLFwPhyDataAnd           = 0x2,
    kRTLFwPhyBjmpN             = 0x3,
    kRTLFwPhyMdioChg           = 0x4,
    kRTLFwPhyClearReadCount    = 0x7,
    kRTLFwPhyWrite             = 0x8,
    kRTLFwPhyReadCountEqSkip   = 0x9,
    kRTLFwPhyCompEqSkipN       = 0xA,
    kRTLFwPhyCompNeqSkipN      = 0xB,
    kRTLFwPhyWritePrevious     = 0xC,
    kRTLFwPhySkipN             = 0xD,
    kRTLFwPhyDelayMs           = 0xE
};

#endif /* RTLHardware_hpp */
