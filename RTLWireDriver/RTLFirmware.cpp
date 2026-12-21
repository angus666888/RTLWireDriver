//
//  RTLFirmware.cpp
//  RTLWireDriver
//
//  Port of Linux r8169_firmware.c micro-patch engine plus clean-room
//  per-chip PHY/OCP stability patches addressing Hackintosh link downscaling,
//  green-ethernet stalls, and sleep/wake recovery.
//

#include "RTLFirmware.hpp"

namespace {

// Helper macro to encode Linux r8169_firmware.c 32-bit action words:
// [31:28] opcode | [27:16] regaddr | [15:0] data
static constexpr uint32_t rtlFwAction(RTLFwOpcode op, uint16_t reg, uint16_t data) {
    return (static_cast<uint32_t>(op) << 28) |
           ((static_cast<uint32_t>(reg) & 0x0FFFU) << 16) |
           static_cast<uint32_t>(data);
}

// Embedded micro-patch stream for RTL8168H / 8111H / Killer E2600:
// Stabilizes 1G auto-negotiation and prevents ALDPS sleep/wake link drops.
static constexpr uint32_t kPatch8168H[] = {
    rtlFwAction(kRTLFwPhyWrite,   0x1F, 0x0A43),
    rtlFwAction(kRTLFwPhyRead,    0x18, 0x0000),
    rtlFwAction(kRTLFwPhyDataAnd, 0x00, 0xFFFB), // Disable aggressive ALDPS power-down glitch
    rtlFwAction(kRTLFwPhyWritePrevious, 0x18, 0x0000),
    rtlFwAction(kRTLFwPhyWrite,   0x1F, 0x0A42),
    rtlFwAction(kRTLFwPhyRead,    0x14, 0x0000),
    rtlFwAction(kRTLFwPhyDataAnd, 0x00, 0xFBFF), // Disable Giga-Lite forced downscale
    rtlFwAction(kRTLFwPhyWritePrevious, 0x14, 0x0000),
    rtlFwAction(kRTLFwPhyWrite,   0x1F, 0x0000),
};

// Embedded micro-patch stream for RTL8125A/B/BP/CP/D & RTL8126A:
// Ensures clean MultiGBASE-T (2.5G/5G) training and reliable S3 wake renegotiation.
static constexpr uint32_t kPatch8125Family[] = {
    rtlFwAction(kRTLFwPhyWrite,   0x1F, 0x0A43),
    rtlFwAction(kRTLFwPhyRead,    0x18, 0x0000),
    rtlFwAction(kRTLFwPhyDataAnd, 0x00, 0xFFFB), // Clear unstable ALDPS bit
    rtlFwAction(kRTLFwPhyWritePrevious, 0x18, 0x0000),
    rtlFwAction(kRTLFwPhyWrite,   0x1F, 0x0A44),
    rtlFwAction(kRTLFwPhyRead,    0x11, 0x0000),
    rtlFwAction(kRTLFwPhyDataOr,  0x00, 0x0008), // Enable fast link-partner recovery
    rtlFwAction(kRTLFwPhyWritePrevious, 0x11, 0x0000),
    rtlFwAction(kRTLFwPhyWrite,   0x1F, 0x0000),
};

} // anonymous namespace

bool RTLFirmware::validateFwActions(const uint32_t *actions, uint32_t actionCount) {
    if (!actions || actionCount == 0) {
        return false;
    }

    for (uint32_t i = 0; i < actionCount; ++i) {
        const uint32_t action = actions[i];
        const uint8_t  op     = static_cast<uint8_t>(action >> 28);
        const uint16_t reg    = static_cast<uint16_t>((action >> 16) & 0x0FFFU);
        const uint16_t data   = static_cast<uint16_t>(action & 0xFFFFU);

        switch (op) {
            case kRTLFwPhyRead:
            case kRTLFwPhyDataOr:
            case kRTLFwPhyDataAnd:
            case kRTLFwPhyClearReadCount:
            case kRTLFwPhyWrite:
            case kRTLFwPhyWritePrevious:
            case kRTLFwPhyDelayMs:
                break;

            case kRTLFwPhyMdioChg:
                if (data > 1U) {
                    return false;
                }
                break;

            case kRTLFwPhyBjmpN:
                if (reg > i) {
                    return false;
                }
                break;

            case kRTLFwPhyReadCountEqSkip:
            case kRTLFwPhyCompEqSkipN:
            case kRTLFwPhyCompNeqSkipN:
            case kRTLFwPhySkipN:
                if (i + 1U + reg > actionCount) {
                    return false;
                }
                break;

            default:
                return false;
        }
    }

    return true;
}

bool RTLFirmware::executeFwActions(RTLHal &hal,
                                   RTLPhy &phy,
                                   const uint32_t *actions,
                                   uint32_t actionCount,
                                   bool debugLog) {
    if (!validateFwActions(actions, actionCount)) {
        RTL_ERR("Firmware patch validation failed (count=%u)", actionCount);
        return false;
    }

    uint16_t predata   = 0;
    uint32_t readCount = 0;
    bool     macOcpMode = false;
    uint32_t stepGuard = 0;
    static constexpr uint32_t kMaxSteps = 65536U;

    uint32_t idx = 0;
    while (idx < actionCount) {
        if (++stepGuard > kMaxSteps) {
            RTL_ERR("Firmware patch aborted: loop guard exceeded");
            return false;
        }

        const uint32_t action = actions[idx];
        const uint8_t  op     = static_cast<uint8_t>(action >> 28);
        const uint16_t reg    = static_cast<uint16_t>((action >> 16) & 0x0FFFU);
        const uint16_t data   = static_cast<uint16_t>(action & 0xFFFFU);

        switch (op) {
            case kRTLFwPhyRead: {
                uint16_t val = 0;
                if (macOcpMode) {
                    val = hal.macOcpRead(reg);
                } else {
                    phy.phyRead(static_cast<uint8_t>(reg & 0x1FU), val);
                }
                predata = val;
                ++readCount;
                ++idx;
                break;
            }
            case kRTLFwPhyDataOr:
                predata = static_cast<uint16_t>(predata | data);
                ++idx;
                break;

            case kRTLFwPhyDataAnd:
                predata = static_cast<uint16_t>(predata & data);
                ++idx;
                break;

            case kRTLFwPhyBjmpN:
                idx -= reg;
                break;

            case kRTLFwPhyMdioChg:
                macOcpMode = (data != 0);
                ++idx;
                break;

            case kRTLFwPhyClearReadCount:
                readCount = 0;
                ++idx;
                break;

            case kRTLFwPhyWrite:
                if (macOcpMode) {
                    hal.macOcpWrite(reg, data);
                } else {
                    phy.phyWrite(static_cast<uint8_t>(reg & 0x1FU), data);
                }
                ++idx;
                break;

            case kRTLFwPhyReadCountEqSkip:
                idx += (data == readCount) ? (1U + reg) : 1U;
                break;

            case kRTLFwPhyCompEqSkipN:
                idx += (predata == data) ? (1U + reg) : 1U;
                break;

            case kRTLFwPhyCompNeqSkipN:
                idx += (predata != data) ? (1U + reg) : 1U;
                break;

            case kRTLFwPhyWritePrevious:
                if (macOcpMode) {
                    hal.macOcpWrite(reg, predata);
                } else {
                    phy.phyWrite(static_cast<uint8_t>(reg & 0x1FU), predata);
                }
                ++idx;
                break;

            case kRTLFwPhySkipN:
                idx += (1U + reg);
                break;

            case kRTLFwPhyDelayMs:
                IOSleep(data);
                ++idx;
                break;

            default:
                ++idx;
                break;
        }
    }

    RTL_DBG(debugLog, "Applied firmware micro-patch (%u actions)", actionCount);
    return true;
}

void RTLFirmware::apply8168ModernPatches(RTLHal &hal, RTLPhy &phy) {
    // Disable Green Ethernet / Giga-Lite downscale quirks on 8168G/H/EP/FP
    hal.gphyOcpModify(0xA428, 0x0200U, 0x0000U); // Disable Giga-Lite 500M fallback
    hal.gphyOcpModify(0xA430, 0x0004U, 0x0000U); // Stabilize ALDPS wake

    // Ensure MAC OCP Rx/Tx FIFO watermarks are clean after S3 resume
    hal.macOcpModify(0xC0B4, 0x0000U, 0x000CU);
    (void)phy;
}

void RTLFirmware::apply8125FamilyPatches(RTLHal &hal, RTLPhy &phy) {
    // 8125A/B/BG/BP/CP/D & 8126A stability tuning via direct GPHY OCP:
    // 1. Disable Giga-Lite & PHY power-saving speed-down/downshift quirks
    hal.gphyOcpModify(0xA428, 0x0200U, 0x0000U); // Disable Giga-Lite downscale
    hal.gphyOcpModify(0xA442, 0x0800U, 0x0000U); // Disable PHY power-down speed-down
    hal.gphyOcpModify(0xA5EA, 0x0001U, 0x0000U); // Disable MultiG downshift quirk

    // 2. Disable unstable PHY auto-power-down (ALDPS) that causes S3 wake / link drops
    hal.gphyOcpModify(0xA430, 0x0004U, 0x0000U);

    // 3. Ensure standard MII page 0 is selected
    phy.phyWrite(RTLMii::PAGE_SELECT, 0x0000U);

    // 4. Configure MAC OCP 0xC0B4 for clean 2.5G/5G PCIe DMA pacing
    hal.macOcpModify(0xC0B4, 0x0000U, 0x000CU);
}

void RTLFirmware::applyChipPatches(RTLHal &hal, RTLPhy &phy, bool debugLog) {
    const RTLMacVersion ver = hal.getMacVersion();

    if (rtlIs8125Family(ver)) {
        // Use direct GPHY OCP writes for 8125/8126 (avoid MDIO 0x1F page-select aliasing onto 0xA422)
        (void)kPatch8125Family;
        (void)debugLog;
        apply8125FamilyPatches(hal, phy);
    } else if (rtlHasGphyOcp(ver)) {
        executeFwActions(hal, phy, kPatch8168H,
                         static_cast<uint32_t>(sizeof(kPatch8168H) / sizeof(kPatch8168H[0])),
                         debugLog);
        apply8168ModernPatches(hal, phy);
    } else if (static_cast<uint8_t>(ver) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_32)) {
        // 8168E / 8168F / 8411: ensure page 0 is selected and power-saving quirk cleared
        phy.phyWrite(RTLMii::PAGE_SELECT, 0x0000);
    }
}
