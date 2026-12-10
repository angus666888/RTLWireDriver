//
//  RTLPhy.cpp
//  RTLWireDriver
//
//  Unified Realtek PHY / MDIO / MMD / GPHY OCP implementation.
//

#include "RTLPhy.hpp"

void RTLPhy::init(RTLHal *hal, const RTLDriverConfig &config) {
    fHal    = hal;
    fConfig = config;
}

// ============================================================================
// Unified MDIO / GPHY OCP Access
// ============================================================================

bool RTLPhy::phyRead(uint8_t reg, uint16_t &outVal) {
    if (!fHal || !fHal->isInitialized()) {
        return false;
    }

    if (rtlHasGphyOcp(fHal->getMacVersion())) {
        const uint32_t ocpReg = RTLMii::GPHY_OCP_STD_BASE + (static_cast<uint32_t>(reg & 0x1FU) * 2U);
        return fHal->gphyOcpRead(ocpReg, outVal);
    }

    // Legacy PHYAR (0x60) for 810x / 8168B..F
    fHal->write32(RTLReg::PHYAR,
                  RTLBits::PhyarReadCmd | (static_cast<uint32_t>(reg & 0x1FU) << RTLBits::PhyarRegShift));

    for (uint32_t i = 0; i < 100; ++i) {
        IODelay(25);
        const uint32_t raw = fHal->read32(RTLReg::PHYAR);
        if ((raw & RTLBits::PhyarFlag) != 0) {
            outVal = static_cast<uint16_t>(raw & RTLBits::PhyarDataMask);
            IODelay(20);
            return true;
        }
    }

    RTL_DBG(fConfig.debugLog, "phyRead(0x%02x) timed out", reg);
    return false;
}

bool RTLPhy::phyWrite(uint8_t reg, uint16_t val) {
    if (!fHal || !fHal->isInitialized()) {
        return false;
    }

    if (rtlHasGphyOcp(fHal->getMacVersion())) {
        const uint32_t ocpReg = RTLMii::GPHY_OCP_STD_BASE + (static_cast<uint32_t>(reg & 0x1FU) * 2U);
        return fHal->gphyOcpWrite(ocpReg, val);
    }

    fHal->write32(RTLReg::PHYAR,
                  RTLBits::PhyarWriteCmd |
                  (static_cast<uint32_t>(reg & 0x1FU) << RTLBits::PhyarRegShift) |
                  static_cast<uint32_t>(val));

    for (uint32_t i = 0; i < 100; ++i) {
        IODelay(25);
        if ((fHal->read32(RTLReg::PHYAR) & RTLBits::PhyarFlag) == 0) {
            IODelay(20);
            return true;
        }
    }

    RTL_DBG(fConfig.debugLog, "phyWrite(0x%02x, 0x%04x) timed out", reg, val);
    return false;
}

bool RTLPhy::phyModify(uint8_t reg, uint16_t clearBits, uint16_t setBits) {
    uint16_t val = 0;
    if (!phyRead(reg, val)) {
        return false;
    }
    val = static_cast<uint16_t>((val & ~clearBits) | setBits);
    return phyWrite(reg, val);
}

// ============================================================================
// Clause 45 MMD over Clause 22 (0x0D / 0x0E)
// ============================================================================

bool RTLPhy::mmdRead(uint8_t devad, uint16_t reg, uint16_t &outVal) {
    if (!phyWrite(RTLMii::MMD_CTRL, static_cast<uint16_t>(RTLMii::MMD_FUNC_ADDR | (devad & 0x1FU)))) {
        return false;
    }
    if (!phyWrite(RTLMii::MMD_DATA, reg)) {
        return false;
    }
    if (!phyWrite(RTLMii::MMD_CTRL, static_cast<uint16_t>(RTLMii::MMD_FUNC_DATA | (devad & 0x1FU)))) {
        return false;
    }
    return phyRead(RTLMii::MMD_DATA, outVal);
}

bool RTLPhy::mmdWrite(uint8_t devad, uint16_t reg, uint16_t val) {
    if (!phyWrite(RTLMii::MMD_CTRL, static_cast<uint16_t>(RTLMii::MMD_FUNC_ADDR | (devad & 0x1FU)))) {
        return false;
    }
    if (!phyWrite(RTLMii::MMD_DATA, reg)) {
        return false;
    }
    if (!phyWrite(RTLMii::MMD_CTRL, static_cast<uint16_t>(RTLMii::MMD_FUNC_DATA | (devad & 0x1FU)))) {
        return false;
    }
    return phyWrite(RTLMii::MMD_DATA, val);
}

bool RTLPhy::mmdModify(uint8_t devad, uint16_t clearBits, uint16_t setBits, uint16_t reg) {
    uint16_t val = 0;
    if (!mmdRead(devad, reg, val)) {
        return false;
    }
    val = static_cast<uint16_t>((val & ~clearBits) | setBits);
    return mmdWrite(devad, reg, val);
}

// ============================================================================
// Power, Reset, EEE & Medium Auto-Negotiation (10M / 100M / 1G / 2.5G / 5G)
// ============================================================================

void RTLPhy::powerUp() {
    if (!fHal || !fHal->isInitialized()) {
        return;
    }

    // Ensure PHY is on standard register page 0 (both GPHY OCP 8168G+/8125/8126
    // and legacy PHYAR 8168C..F/8411 where BIOS/Windows may leave an extended page active).
    if (rtlHasGphyOcp(fHal->getMacVersion()) ||
        static_cast<uint8_t>(fHal->getMacVersion()) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_19)) {
        phyWrite(RTLMii::PAGE_SELECT, 0x0000);
    }

    // Wake internal PHY from power-down / isolate state
    phyModify(RTLMii::BMCR, RTLMii::BMCR_PDOWN | RTLMii::BMCR_ISOLATE, 0);
    IOSleep(10);
}

void RTLPhy::powerDown() {
    if (!fHal || !fHal->isInitialized()) {
        return;
    }
    phyModify(RTLMii::BMCR, 0, RTLMii::BMCR_PDOWN);
}

void RTLPhy::resetPhy() {
    if (!fHal || !fHal->isInitialized()) {
        return;
    }

    phyModify(RTLMii::BMCR, RTLMii::BMCR_PDOWN, RTLMii::BMCR_RESET);
    for (uint32_t i = 0; i < 50; ++i) {
        IOSleep(2);
        uint16_t bmcr = 0;
        if (phyRead(RTLMii::BMCR, bmcr) && (bmcr & RTLMii::BMCR_RESET) == 0) {
            return;
        }
    }
}

void RTLPhy::configureEee(bool enable) {
    if (!fHal || !fHal->isInitialized()) {
        return;
    }

    const RTLMacVersion ver = fHal->getMacVersion();
    const uint32_t maxSpeed = fHal->getMaxSpeedMbps();

    if (rtlHasGphyOcp(ver)) {
        // 8168G+ / 8125 / 8126: configure 100M/1G EEE via GPHY OCP 0xA5D0
        uint16_t eee1 = 0;
        if (enable) {
            eee1 = RTLMii::EEE_ADV_100FULL;
            if (maxSpeed >= 1000) {
                eee1 = static_cast<uint16_t>(eee1 | RTLMii::EEE_ADV_1000FULL);
            }
        }
        fHal->gphyOcpWrite(RTLMii::GPHY_OCP_EEE_ADV, eee1);

        // 8125 / 8126: configure 2.5G/5G EEE via GPHY OCP 0xA6D4
        if (rtlIs8125Family(ver)) {
            uint16_t eee2 = 0;
            if (enable) {
                eee2 = RTLMii::EEE_ADV2_2500;
                if (maxSpeed >= 5000) {
                    eee2 = static_cast<uint16_t>(eee2 | RTLMii::EEE_ADV2_5000);
                }
            }
            fHal->gphyOcpWrite(RTLMii::GPHY_OCP_EEE_ADV2, eee2);
        }

        // MAC-side EEE enable/disable via MAC OCP 0xE040 (8168G+/8125/8126)
        if (enable) {
            fHal->macOcpModify(0xE040, 0, 0x0003U);
        } else {
            fHal->macOcpModify(0xE040, 0x0003U, 0);
        }
    } else if (static_cast<uint8_t>(ver) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_32)) {
        // 8168E / 8168F / 8411: standard Clause 45 MMD 7.0x003C
        uint16_t eee1 = 0;
        if (enable) {
            eee1 = static_cast<uint16_t>(RTLMii::EEE_ADV_100FULL |
                                         (maxSpeed >= 1000 ? RTLMii::EEE_ADV_1000FULL : 0));
        }
        mmdWrite(RTLMii::MDIO_MMD_AN, RTLMii::MDIO_AN_EEE_ADV, eee1);
    }

    RTL_DBG(fConfig.debugLog, "EEE %s", enable ? "enabled" : "disabled");
}

void RTLPhy::configureMedium(RTLMediumIndex medium) {
    if (!fHal || !fHal->isInitialized()) {
        return;
    }

    const RTLMacVersion ver = fHal->getMacVersion();
    const uint32_t maxSpeed = fHal->getMaxSpeedMbps();

    // Ensure standard page 0 is selected before accessing MII AN registers
    if (rtlHasGphyOcp(ver) ||
        static_cast<uint8_t>(ver) >= static_cast<uint8_t>(RTLMacVersion::MAC_VER_19)) {
        phyWrite(RTLMii::PAGE_SELECT, 0x0000);
    }

    uint16_t adv100  = RTLMii::ADV_CSMA | RTLMii::ADV_PAUSE_CAP | RTLMii::ADV_PAUSE_ASYM;
    uint16_t adv1000 = 0;
    uint16_t advMultiG = 0;
    uint16_t bmcr    = RTLMii::BMCR_ANENABLE | RTLMii::BMCR_ANRESTART;
    if (maxSpeed >= 1000) {
        bmcr |= RTLMii::BMCR_SPEED1000 | RTLMii::BMCR_FULLDPLX;
    }

    switch (medium) {
        case kRTLMedium10Half:
            adv100 |= RTLMii::ADV_10HALF;
            break;
        case kRTLMedium10Full:
            adv100 |= RTLMii::ADV_10FULL;
            break;
        case kRTLMedium100Half:
            adv100 |= RTLMii::ADV_100HALF;
            break;
        case kRTLMedium100Full:
            adv100 |= RTLMii::ADV_100FULL;
            break;
        case kRTLMedium1000Full:
            if (maxSpeed >= 1000) {
                adv1000 = RTLMii::ADV_1000FULL;
            }
            break;
        case kRTLMedium2500Full:
            if (maxSpeed >= 2500) {
                advMultiG = RTLMii::ADV_2500FULL_MMD;
            }
            break;
        case kRTLMedium5000Full:
            if (maxSpeed >= 5000) {
                advMultiG = RTLMii::ADV_5000FULL_MMD;
            }
            break;
        case kRTLMediumAuto:
        default:
            adv100 |= RTLMii::ADV_10HALF | RTLMii::ADV_10FULL |
                      RTLMii::ADV_100HALF | RTLMii::ADV_100FULL;
            if (maxSpeed >= 1000) {
                adv1000 = RTLMii::ADV_1000FULL;
            }
            if (maxSpeed >= 2500) {
                advMultiG |= RTLMii::ADV_2500FULL_MMD;
            }
            if (maxSpeed >= 5000) {
                advMultiG |= RTLMii::ADV_5000FULL_MMD;
            }
            break;
    }

    // Snapshot pre-existing advertisement & link state BEFORE modifying registers.
    // On many 8168 boards, BIOS/UEFI/WoL standby leaves the PHY linked at 10/100M
    // with BMCR_ANENABLE=1 but CTRL1000=0 (speed-down). We must ONLY skip ANRESTART
    // if the link is already UP at full maxSpeed AND advertisements already match!
    uint16_t oldAdv100 = 0;
    uint16_t oldAdv1000 = 0;
    uint16_t oldAdvMultiG = 0;
    uint16_t curBmcr = 0;
    const uint32_t curSpeed = fHal->readLinkSpeedMbps();
    const bool adv100Match = phyRead(RTLMii::ADVERTISE, oldAdv100) && (oldAdv100 == adv100);
    const bool adv1000Match = (maxSpeed < 1000) ||
                              (phyRead(RTLMii::CTRL1000, oldAdv1000) &&
                               ((oldAdv1000 & (RTLMii::ADV_1000FULL | RTLMii::ADV_1000HALF)) == adv1000));
    bool advMultiGMatch = true;
    if (rtlIs8125Family(ver)) {
        const uint16_t multiGMask = RTLMii::ADV_2500FULL_MMD | RTLMii::ADV_5000FULL_MMD;
        advMultiGMatch = fHal->gphyOcpRead(RTLMii::GPHY_OCP_MULTIG, oldAdvMultiG) &&
                         ((oldAdvMultiG & multiGMask) == advMultiG);
    }

    // Apply EEE setting prior to restarting auto-negotiation
    configureEee(fConfig.enableEEE);

    // 10/100M advertisement
    phyWrite(RTLMii::ADVERTISE, adv100);

    // 1000BASE-T advertisement
    if (maxSpeed >= 1000) {
        phyWrite(RTLMii::CTRL1000, adv1000);
    }

    // 2.5GBASE-T / 5GBASE-T MultiGBASE-T advertisement (8125 / 8126)
    if (rtlIs8125Family(ver)) {
        // Realtek 8125/8126 expose MultiG AN control at GPHY OCP 0xA5D4 (mirrors MMD 7.0x0020)
        fHal->gphyOcpModify(RTLMii::GPHY_OCP_MULTIG,
                            RTLMii::ADV_2500FULL_MMD | RTLMii::ADV_5000FULL_MMD,
                            advMultiG);
    }

    // Only skip ANRESTART when already linked at full maxSpeed with identical advertisements
    const bool alreadyOptimalAutoUp = (medium == kRTLMediumAuto) &&
                                      fHal->isLinkUp() &&
                                      (curSpeed >= maxSpeed) &&
                                      adv100Match &&
                                      adv1000Match &&
                                      advMultiGMatch &&
                                      phyRead(RTLMii::BMCR, curBmcr) &&
                                      ((curBmcr & RTLMii::BMCR_ANENABLE) != 0);
    if (!alreadyOptimalAutoUp) {
        phyWrite(RTLMii::BMCR, bmcr);
    }
    RTL_DBG(fConfig.debugLog,
            "PHY medium=%u configured (curSpeed=%uMbps adv100=0x%04x adv1000=0x%04x advMG=0x%04x restart=%u)",
            static_cast<unsigned>(medium), curSpeed, adv100, adv1000, advMultiG,
            alreadyOptimalAutoUp ? 0U : 1U);
}
