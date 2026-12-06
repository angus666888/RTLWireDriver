//
//  RTLFirmware.hpp
//  RTLWireDriver
//
//  Linux r8169_firmware.c micro-patch interpreter & embedded per-chip
//  PHY/OCP stability patches for Hackintosh sleep/wake and link stability.
//

#ifndef RTLFirmware_hpp
#define RTLFirmware_hpp

#include "RTLHal.hpp"
#include "RTLPhy.hpp"

class RTLFirmware {
public:
    // Apply built-in per-MAC-version PHY/OCP stability patches
    static void applyChipPatches(RTLHal &hal, RTLPhy &phy, bool debugLog);

    // Execute a Linux rtl_nic/*.fw 32-bit action stream (r8169_firmware.c format)
    static bool executeFwActions(RTLHal &hal,
                                 RTLPhy &phy,
                                 const uint32_t *actions,
                                 uint32_t actionCount,
                                 bool debugLog);

private:
    static bool validateFwActions(const uint32_t *actions, uint32_t actionCount);
    static void apply8168ModernPatches(RTLHal &hal, RTLPhy &phy);
    static void apply8125FamilyPatches(RTLHal &hal, RTLPhy &phy);
};

#endif /* RTLFirmware_hpp */
