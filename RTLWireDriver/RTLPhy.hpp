//
//  RTLPhy.hpp
//  RTLWireDriver
//
//  Unified Realtek PHY / MDIO / Clause 45 MMD / GPHY OCP driver supporting
//  10M / 100M / 1G / 2.5G / 5G auto-negotiation, forced media, and EEE.
//

#ifndef RTLPhy_hpp
#define RTLPhy_hpp

#include "RTLHal.hpp"

class RTLPhy {
public:
    RTLPhy() = default;

    void init(RTLHal *hal, const RTLDriverConfig &config);

    // Unified Clause 22 MDIO / GPHY OCP PHY Access
    bool phyRead(uint8_t reg, uint16_t &outVal);
    bool phyWrite(uint8_t reg, uint16_t val);
    bool phyModify(uint8_t reg, uint16_t clearBits, uint16_t setBits);

    // Clause 45 MMD Access (for 2.5G/5G MultiGBASE-T & EEE)
    bool mmdRead(uint8_t devad, uint16_t reg, uint16_t &outVal);
    bool mmdWrite(uint8_t devad, uint16_t reg, uint16_t val);
    bool mmdModify(uint8_t devad, uint16_t clearBits, uint16_t setBits, uint16_t reg);

    // Lifecycle & Negotiation
    void powerUp();
    void powerDown();
    void resetPhy();
    void configureEee(bool enable);
    void configureMedium(RTLMediumIndex medium);

private:
    RTLHal          *fHal    { nullptr };
    RTLDriverConfig  fConfig {};
};

#endif /* RTLPhy_hpp */
