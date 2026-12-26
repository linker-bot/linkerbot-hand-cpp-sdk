#pragma once

#include <linkerbot/hand/l20/fault.hpp>
#include <linkerbot/hand/l20lite/fault.hpp>
#include <linkerbot/hand/l6/fault.hpp>
#include <linkerbot/hand/o30/fault.hpp>

#include <algorithm>
#include <string_view>
#include <utility>
#include <vector>

namespace linkerbot::hand {
    struct FaultFlag {
        uint8_t mask;
        const char *name;
        const char *description;
        unsigned priority = 0; // Stable public code order can differ from description order.

        template <typename Code>
        constexpr FaultFlag(Code code, const char *name, const char *const description, unsigned priority = 0)
            : mask(static_cast<uint8_t>(code)), name(name), description(description), priority(priority) {}
    };

    struct FaultProfile {
        const char *name;
        std::vector<FaultFlag> flags;
        uint8_t defined = 0;
        std::vector<FaultFlag> ordered;

        FaultProfile(const char *name, std::vector<FaultFlag> flags)
            : name(name), flags(std::move(flags)), ordered(this->flags) {
            for (const auto &flag : ordered) {
                defined |= flag.mask;
            }
            std::stable_sort(ordered.begin(), ordered.end(),
                             [](const auto &a, const auto &b) { return a.priority < b.priority; });
        }

        [[nodiscard]] std::vector<std::string_view> codes(uint8_t raw) const {
            const auto status = decode_fault_status(raw, defined);
            std::vector<std::string_view> result;
            for (const auto &flag : ordered) {
                if (status.known_bits & flag.mask) {
                    result.emplace_back(flag.name);
                }
            }
            if (status.reserved_bits) {
                result.emplace_back("unknown_fault");
            }
            return result;
        }
    };

    // Families are shared by protocols, not inferred from the model alone:
    // e.g. L6 classic and L6 HOP have different meanings for the same bit.
    inline const std::vector<FaultProfile> &fault_profiles() {
        using Joint = o30::FaultCode;
        using Servo = l20lite::FaultCode;
        using L6 = l6::FaultCode;
        using L20 = l20::L20FaultCode;
        static const auto profiles = [] {
            std::vector<FaultFlag> joint{{Joint::kHandLayerStall, "hand_layer_stall", "Hand layer stall"},
                                         {Joint::kActuatorLayerStall, "actuator_layer_stall", "Actuator layer stall"},
                                         {Joint::kOverCurrent, "over_current", "Overcurrent"},
                                         {Joint::kOverTemperature, "over_temperature", "Overtemperature"},
                                         {Joint::kActuatorAbnormal, "actuator_abnormal", "Actuator abnormal"},
                                         {Joint::kActuatorOffline, "actuator_offline", "Actuator offline"}};
            auto a30 = joint;
            a30.emplace_back(0x20, "actuator_reconnected", "Actuator reconnected (unstable communication)");
            std::vector<FaultFlag> servo{{Servo::kOverload, "load_overload", "Load overload", 1},
                                         {Servo::kOvercurrent, "over_current", "Overcurrent"},
                                         {Servo::kOvertemp, "over_temperature", "Overtemperature"},
                                         {Servo::kEncoder, "magnetic_encoder_abnormal", "Magnetic encoder abnormal", 1},
                                         {Servo::kVoltage, "voltage_abnormal", "Overvoltage or undervoltage", 1}};
            std::vector<FaultFlag> l6{{L6::kMcuOvertemp, "mcu_over_temperature", "MCU overtemperature"},
                                      {L6::kMotorOvertemp, "motor_over_temperature", "Motor overtemperature"},
                                      {L6::kOverload2, "overload_2", "Overload 2"},
                                      {L6::kOverload1, "overload_1", "Overload 1"},
                                      {L6::kPhaseAOvercurrent, "phase_a_over_current", "Phase A overcurrent"},
                                      {L6::kPhaseCOvercurrent, "phase_c_over_current", "Phase C overcurrent"},
                                      {L6::kPhaseBOvercurrent, "phase_b_over_current", "Phase B overcurrent"}};
            std::vector<FaultFlag> l20{
                {L20::kMotorCommAbnormal, "motor_communication_abnormal", "Motor communication abnormal", 3},
                {L20::kSoftRotorLock, "soft_rotor_lock", "Software-detected overcurrent", 3},
                {L20::kOverTemperature, "over_temperature", "Overtemperature", 1},
                {L20::kSelfCheckAbnormal, "motor_self_test_abnormal", "Motor self-test abnormal", 3},
                {L20::kVoltageAbnormal, "voltage_abnormal", "Motor voltage abnormal", 2},
                {L20::kMotorStallFault, "motor_stall", "Motor stall", 3},
                {L20::kMotorOverCurrent, "over_current", "Overcurrent"},
                {L20::kMotorRotorLock, "motor_rotor_lock", "Motor rotor lock", 3}};
            auto rtu = l20;
            for (auto &flag : rtu) {
                if (flag.mask == static_cast<uint8_t>(L20::kSoftRotorLock)) {
                    flag.description = "Software overcurrent or equivalent protection";
                }
            }
            return std::vector<FaultProfile>{{"joint", joint}, {"A30", a30}, {"servo", servo},
                                             {"L6", l6},       {"L20", l20}, {"L20 Modbus", rtu}};
        }();
        return profiles;
    }
} // namespace linkerbot::hand
