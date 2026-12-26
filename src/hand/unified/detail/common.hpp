#pragma once

#include <cstdint>

#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/identity.hpp>

namespace linkerbot::hand::unified_detail {
    [[nodiscard]] const char *model_name(Model model) noexcept;
    [[nodiscard]] uint32_t classic_address(HandSide side);
    [[nodiscard]] inline O6Protocol resolve_o6_protocol(const HandDeviceConfig &config) {
        if (config.o6_protocol != O6Protocol::kAuto) {
            return config.o6_protocol;
        }
        if (config.model == Model::kUnknown) {
            return O6Protocol::kClassic;
        }
        const auto &rule = identity_probe::rule_for(config.model);
        if (!rule.six_axis_hop_only()) {
            return O6Protocol::kClassic;
        }
        return rule.wire_protocol == TransportKind::kCanFd ? O6Protocol::kHopV004 : O6Protocol::kHopV004Can;
    }
    [[nodiscard]] inline RuntimeBehavior resolve_runtime_behavior(const HandDeviceConfig &config) noexcept {
        if (config.runtime_behavior != RuntimeBehavior::kAuto) {
            return config.runtime_behavior;
        }
        return RuntimeBehavior::kPython;
    }
    inline void resolve_defaults(HandDeviceConfig &config) {
        config.o6_protocol = resolve_o6_protocol(config);
        config.runtime_behavior = resolve_runtime_behavior(config);
    }
    inline bool uses_six_axis_objects(const HandDeviceConfig &config) {
        // The Python policy explicitly selects the byte position object for L6.
        // Keep the native L6 enum's existing halfword wire contract.
        if (config.l6_protocol == L6Protocol::kClassic && resolve_o6_protocol(config) == O6Protocol::kClassic) {
            return false;
        }
        return resolve_runtime_behavior(config) == RuntimeBehavior::kPython ||
               (config.model != Model::kUnknown && identity_probe::rule_for(config.model).six_axis_hop_only());
    }
    inline bool uses_object_device(const HandDeviceConfig &config) {
        return config.model == Model::kA30 || config.model == Model::kO30 ||
               config.l30_protocol == L30Protocol::kTorque || uses_six_axis_objects(config);
    }
    void validate_config(const HandDeviceConfig &config);
    [[nodiscard]] bool polling_supported(Model model, TelemetrySemantic semantic);
} // namespace linkerbot::hand::unified_detail
