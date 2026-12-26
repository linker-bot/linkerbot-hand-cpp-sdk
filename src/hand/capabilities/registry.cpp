#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/identity.hpp>

#include "profiles.hpp"

#include <stdexcept>

namespace linkerbot::hand {
    const DeviceCapabilities &declared_capabilities(Model model, HandSide side) {
        using namespace capabilities_detail;
        switch (model) {
        case Model::kL6:
            return l6_profile(side);
        case Model::kO6:
            return o6_profile(side);
        case Model::kL20Lite:
            return l20lite_profile(side);
        case Model::kL20:
            return l20_profile(side);
        case Model::kL30:
            return l30_profile(side);
        case Model::kA30:
            return a30_profile(side);
        case Model::kO30:
            return o30_profile(side);
        default:
            break;
        }
        // Keep the reference-returning API stable without a second per-model table.
        static const auto variants = [] {
            std::vector<DeviceCapabilities> result;
            for (const auto &rule : identity_probe::model_rules()) {
                if (!rule.six_axis_hop_only()) {
                    continue;
                }
                for (auto hand : {HandSide::kLeft, HandSide::kRight, HandSide::kUnknown}) {
                    HandDeviceConfig config{};
                    config.model = rule.model;
                    config.side = hand;
                    result.push_back(declared_capabilities(config));
                }
            }
            return result;
        }();
        for (const auto &profile : variants) {
            if (profile.model == model && profile.side == side) {
                return profile;
            }
        }
        throw std::invalid_argument("unknown hand model");
    }

} // namespace linkerbot::hand
