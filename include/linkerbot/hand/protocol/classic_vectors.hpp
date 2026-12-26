#pragma once

#include <linkerbot/hand/l20/protocol_backend.hpp>
#include <linkerbot/hand/l20lite/protocol_backend.hpp>
#include <linkerbot/hand/l6/protocol_backend.hpp>
#include <linkerbot/hand/o6/protocol_backend.hpp>

namespace linkerbot::hand::protocol::classic {
    // Preserve the device bytes (including 255) until the caller applies its range policy.
    using Bytes = std::vector<uint8_t>;
    inline constexpr auto finish = [](const auto &raw) { return Progress::complete(Bytes(raw.begin(), raw.end())); };

    // A bare query can return live measurements even if a write to the
    // same opcode updates a setting. Never infer the read view from TX.
    struct SixChannel {
        const char *command;
        const char *telemetry;
        uint8_t opcode;
        bool configured = false;
    };
    inline constexpr SixChannel kL6Channels[]{
        {"angles", "angles", l6::kAngleOpcode},
        {"current_limits", "current_limits", l6::kCurrentLimitOpcode, true},
        {"torques", "torques", l6::kTorqueOpcode, true},
        {"speeds", "configured_speeds", l6::kSpeedOpcode, true},
        {"position_kp", "position_kp", l6::kPositionKpOpcode, true},
        {"position_kd", "position_kd", l6::kPositionKdOpcode, true},
        {"torque_kd", "torque_kd", l6::kTorqueKdOpcode, true},
        {nullptr, "temperatures", l6::kTemperatureOpcode},
        {nullptr, "faults", l6::kFaultOpcode},
        {nullptr, "currents", l6::kCurrentOpcode},
        {nullptr, "limit_compensations", l6::kLimitCompensationOpcode, true},
        {"stall_detection_times", "stall_detection_times", l6::kStallTimeOpcode, true},
        {"stall_thresholds", "stall_thresholds", l6::kStallThresholdOpcode, true},
        {"stall_hold_currents", "stall_hold_currents", l6::kStallTorqueOpcode, true},
    };
    inline constexpr SixChannel kO6Channels[]{
        {"angles", "angles", o6::protocol::kAngleOpcode},
        {"current_limits", "currents", o6::protocol::kCurrentOpcode},
        {"speeds", "configured_speeds", o6::protocol::kSpeedOpcode, true},
        {"accelerations", "configured_accelerations", o6::protocol::kAccelerationOpcode, true},
        {nullptr, "temperatures", o6::protocol::kTemperatureOpcode},
        {nullptr, "faults", o6::protocol::kFaultOpcode},
        {"stall_thresholds", "stall_thresholds", o6::protocol::kStallThresholdOpcode, true},
        {"stall_detection_times", "stall_detection_times", o6::protocol::kStallTimeOpcode, true},
        {"stall_hold_currents", "stall_hold_currents", o6::protocol::kStallTorqueOpcode, true},
    };

    // Select only SDK layouts. User-defined layouts cannot index our fixed-size arrays.
    inline const l20::FrameParts *finger_parts(uint8_t opcode) {
        for (auto parts : {&l20::kAngleFrames, &l20::kSpeedFrames, &l20::kCurrentFrames, &l20::kFaultFrames,
                           &l20::kTemperatureFrames}) {
            if (parts->front().cmd == opcode) {
                return parts;
            }
        }
        return nullptr;
    }

    using Banks = std::array<l20lite::FramePart, 2>;
    inline const Banks *bank_parts(uint8_t opcode) {
        using namespace l20lite;
        static constexpr Banks banks[] = {{kAngleFrameA, kAngleFrameB}, {kCurrentFrameA, kCurrentFrameB},
                                          {kSpeedFrameA, kSpeedFrameB}, {kAccelFrameA, kAccelFrameB},
                                          {kTempFrameA, kTempFrameB},   {kFaultFrameA, kFaultFrameB}};
        for (const auto &parts : banks) {
            if (parts.front().cmd == opcode) {
                return &parts;
            }
        }
        return nullptr;
    }

    inline TransactionPlan read_vector(uint32_t id, const uint8_t opcode) {
        if (auto parts = finger_parts(opcode)) {
            return l20::protocol::read_joints(id, *parts, "raw", finish);
        }
        if (auto parts = bank_parts(opcode)) {
            return l20lite::protocol::read_dual_frame(id, parts->front(), parts->back(), "raw",
                                                      l20lite::kVectorInterFrameDelay, finish);
        }
        throw std::invalid_argument("unknown classic vector opcode");
    }

    template <size_t N> inline std::array<uint8_t, N> checked(const Bytes &values) {
        if (values.size() != N) {
            throw std::invalid_argument("invalid classic vector size");
        }
        std::array<uint8_t, N> result{};
        std::copy(values.begin(), values.end(), result.begin());
        return result;
    }

    inline std::vector<can::Message> write_vector(uint32_t id, const uint8_t opcode, const Bytes &values) {
        if (auto parts = finger_parts(opcode)) {
            auto raw = checked<l20::kJointCount>(values);
            return l20::joint_messages(id, *parts, &raw);
        }
        if (auto parts = bank_parts(opcode)) {
            return l20lite::protocol::write_dual_frame(id, parts->front(), parts->back(), "raw",
                                                       l20lite::kVectorInterFrameDelay,
                                                       checked<l20lite::kJointCount>(values))
                .frames;
        }
        throw std::invalid_argument("unknown classic vector opcode");
    }
}
