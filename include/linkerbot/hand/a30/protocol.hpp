#pragma once

#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/protocol/hop_objects.hpp>

namespace linkerbot::hand::a30 {
    // A30 exposes twenty-one installed axes in a physical 36-byte object.
    // Never reuse O30's compact map, including when only the thumb rolls.
    inline constexpr std::array<std::string_view, 21> kJointNames{
        "thumb_roll", "thumb_yaw",  "index_yaw", "middle_yaw", "ring_yaw",   "pinky_yaw", "thumb_cmc",
        "index_mcp",  "middle_mcp", "ring_mcp",  "pinky_mcp",  "thumb_mcp",  "index_pip", "middle_pip",
        "ring_pip",   "pinky_pip",  "thumb_ip",  "index_dip",  "middle_dip", "ring_dip",  "pinky_dip"};
    inline constexpr size_t kJointCount = kJointNames.size();
    inline constexpr uint8_t kWireSize = 36;
    inline constexpr std::array<std::string_view, kWireSize> kPhysicalJointNames = [] {
        std::array<std::string_view, kWireSize> names{};
        names[0] = kJointNames[0];
        names[1] = "index_roll";
        names[2] = "middle_roll";
        names[3] = "ring_roll";
        names[4] = "pinky_roll";
        for (size_t i = 1; i < kJointNames.size(); ++i) {
            names[i + 4] = kJointNames[i];
        }
        constexpr std::string_view extra[]{"wrist_roll", "wrist_yaw",  "wrist_pitch", "palm_roll",
                                           "palm_yaw",   "palm_pitch", "reserve_1",   "reserve_2",
                                           "reserve_3",  "reserve_4",  "reserve_5"};
        for (size_t i = 25; i < kWireSize; ++i) {
            names[i] = extra[i - 25];
        }
        return names;
    }();
    inline const std::vector<uint8_t> kSlots{0,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14,
                                             15, 16, 17, 18, 19, 20, 21, 22, 23, 24};
    inline const std::vector<uint8_t> &installed_slots(const std::vector<std::string> &names) {
        if (names.size() != kJointCount || !std::equal(names.begin(), names.end(), kJointNames.begin())) {
            throw std::invalid_argument("A30 requires the 21 installed joints in the verified order");
        }
        return kSlots;
    }

    inline constexpr uint8_t kMapping = 0x25;

    inline void check_mapping(const std::vector<uint8_t> &value) {
        if (value.size() != 1 || value[0] != 0) {
            throw UnsupportedOperationError("A30 requires joint mapping disabled (MI 0x00/SI 0x25)");
        }
    }

    // Accept split, out-of-order replies only inside this exact request.
    inline hand::protocol::TransactionPlan transaction(uint32_t id, uint8_t mi, uint8_t offset, uint8_t length,
                                                       const std::vector<uint8_t> &values, bool configured,
                                                       bool can_fd) {
        return hand::protocol::hop::range_transaction(id, mi, offset, length, values, configured, can_fd);
    }

    struct Object {
        uint8_t mi;
        bool configured;
    };
    template <typename Semantic> struct Channel {
        const char *name;
        Semantic semantic;
        Object object;
    };

    inline constexpr Channel<CommandSemantic> kCommands[]{
        {"angles", CommandSemantic::kAngles, {0x01, false}},
        {"speeds", CommandSemantic::kSpeeds, {0x02, true}},
        {"accelerations", CommandSemantic::kAccelerations, {0x03, true}},
        {"current_limits", CommandSemantic::kCurrentLimits, {0x04, true}},
        {"voltage_limits", CommandSemantic::kVoltageLimits, {0x05, true}},
        {"temperature_limits", CommandSemantic::kTemperatureLimits, {0x07, true}},
        {"torques_limits", CommandSemantic::kTorqueLimits, {0x06, true}},
        {"motion_times", CommandSemantic::kMotionTimes, {0x08, true}},
        {"stall_detection_times", CommandSemantic::kStallDetectionTimes, {0x09, true}},
        {"stall_thresholds", CommandSemantic::kStallThresholds, {0x0a, true}},
        {"stall_hold_currents", CommandSemantic::kStallHoldCurrents, {0x0b, true}},
    };
    inline constexpr Channel<TelemetrySemantic> kTelemetry[]{
        {"angles", TelemetrySemantic::kAngles, {0x01, false}},
        {"measured_speeds", TelemetrySemantic::kMeasuredSpeeds, {0x02, false}},
        {"configured_speeds", TelemetrySemantic::kConfiguredSpeeds, {0x02, true}},
        {"configured_accelerations", TelemetrySemantic::kConfiguredAccelerations, {0x03, true}},
        {"currents", TelemetrySemantic::kCurrents, {0x04, false}},
        {"current_limits", TelemetrySemantic::kCurrentLimits, {0x04, true}},
        {"configured_angles", TelemetrySemantic::kConfiguredAngles, {0x01, true}},
        {"voltage_limits", TelemetrySemantic::kVoltageLimits, {0x05, true}},
        {"temperature_limits", TelemetrySemantic::kTemperatureLimits, {0x07, true}},
        {"voltages", TelemetrySemantic::kVoltages, {0x05, false}},
        {"torques", TelemetrySemantic::kTorques, {0x06, false}},
        {"torques_limits", TelemetrySemantic::kTorqueLimits, {0x06, true}},
        {"temperatures", TelemetrySemantic::kTemperatures, {0x07, false}},
        {"motion_times", TelemetrySemantic::kMotionTimes, {0x08, true}},
        {"stall_detection_times", TelemetrySemantic::kStallDetectionTimes, {0x09, true}},
        {"stall_thresholds", TelemetrySemantic::kStallThresholds, {0x0a, true}},
        {"stall_hold_currents", TelemetrySemantic::kStallHoldCurrents, {0x0b, true}},
        {"faults", TelemetrySemantic::kFaults, {0x0c, false}},
    };

    inline Object object(CommandSemantic semantic) {
        for (const auto &entry : kCommands) {
            if (entry.semantic == semantic) {
                return entry.object;
            }
        }
        throw UnsupportedOperationError("unsupported A30 command");
    }

    inline Object object(TelemetrySemantic semantic) {
        for (const auto &entry : kTelemetry) {
            if (entry.semantic == semantic) {
                return entry.object;
            }
        }
        throw UnsupportedOperationError("unsupported A30 telemetry");
    }
} // namespace linkerbot::hand::a30
