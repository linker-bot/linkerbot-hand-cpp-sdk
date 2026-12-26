#pragma once

#include "../../detail/checked_optional.hpp"
#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/protocol/modbus_registers.hpp>

namespace linkerbot::hand::unified_detail {
    inline constexpr std::pair<const char *, CommandSemantic> kModbusCommands[]{
        {"angles", CommandSemantic::kAngles},
        {"speeds", CommandSemantic::kSpeeds},
        {"torques", CommandSemantic::kTorques},
        {"current_limits", CommandSemantic::kCurrentLimits},
        {"temperature_limits", CommandSemantic::kTemperatureLimits},
        {"stall_thresholds", CommandSemantic::kStallThresholds},
        {"stall_detection_times", CommandSemantic::kStallDetectionTimes},
        {"stall_hold_torques", CommandSemantic::kStallHoldTorques},
    };

    inline constexpr std::pair<const char *, TelemetrySemantic> kModbusReads[]{
        {"angles", TelemetrySemantic::kAngles},
        {"measured_speeds", TelemetrySemantic::kMeasuredSpeeds},
        {"configured_speeds", TelemetrySemantic::kConfiguredSpeeds},
        {"configured_angles", TelemetrySemantic::kConfiguredAngles},
        {"configured_torques", TelemetrySemantic::kConfiguredTorques},
        {"torques", TelemetrySemantic::kTorques},
        {"currents", TelemetrySemantic::kCurrents},
        {"current_limits", TelemetrySemantic::kCurrentLimits},
        {"temperatures", TelemetrySemantic::kTemperatures},
        {"temperature_limits", TelemetrySemantic::kTemperatureLimits},
        {"faults", TelemetrySemantic::kFaults},
        {"stall_thresholds", TelemetrySemantic::kStallThresholds},
        {"stall_detection_times", TelemetrySemantic::kStallDetectionTimes},
        {"stall_hold_torques", TelemetrySemantic::kStallHoldTorques},
        {"force_fns", TelemetrySemantic::kForceFns},
        {"force_fts", TelemetrySemantic::kForceFts},
        {"force_fds", TelemetrySemantic::kForceFds},
        {"force_px", TelemetrySemantic::kForcePx},
    };

    inline const HandRS485Config &serial_config(const HandDeviceConfig &config) {
        return detail::checked_value(config.rs485, "Modbus requires an RS485 configuration");
    }

    DeviceCapabilities modbus_capabilities(const HandDeviceConfig &config);
} // namespace linkerbot::hand::unified_detail
