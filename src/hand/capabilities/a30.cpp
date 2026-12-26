#include "profile_helpers.hpp"
#include "profiles.hpp"
#include <linkerbot/hand/a30/protocol.hpp>

namespace linkerbot::hand::capabilities_detail {
    const DeviceCapabilities &a30_profile(HandSide side) {
        return select_profile(side, [](HandSide selected) {
            using C = CommandSemantic;
            using T = TelemetrySemantic;
            DeviceCapabilities profile;
            profile.model = Model::kA30;
            profile.side = selected;
            profile.transport = {TransportKind::kCanFd, {}, {}, false,
                                 "HOP, explicit request ID; response=request|0x400"};
            profile.transport.mtu = 64;
            profile.operations.read_device_info = true;
            std::array<JointMotionType, a30::kJointCount> motions{};
            motions.fill(JointMotionType::kFlexion);
            motions[0] = JointMotionType::kRoll;
            std::fill(motions.begin() + 1, motions.begin() + 6, JointMotionType::kRotation);
            profile.joints = u8_joints(a30::kJointNames, motions);
            for (auto &joint : profile.joints)
                joint.percent_mapping->confidence = Confidence::kDocumented;
            const auto names = channels(profile.joints);
            constexpr auto encoding = "u8_v36_object";
            for (const auto &channel : a30::kCommands) {
                if (channel.semantic == C::kAngles) {
                    profile.commands.push_back(angle_command(profile.joints, encoding, AckSupport::kRequired, true));
                    continue;
                }
                const auto unit = channel.semantic == C::kTemperatureLimits ? "degree_celsius" : "count";
                profile.commands.push_back(command(channel.semantic, names, u8_range(), encoding, unit, {},
                                                   Confidence::kDocumented, AckSupport::kRequired));
            }
            for (const auto &channel : a30::kTelemetry) {
                const auto semantic = channel.semantic;
                const bool celsius = semantic == T::kTemperatures || semantic == T::kTemperatureLimits;
                auto entry = telemetry(semantic, names, ReadMode::kQuery, encoding, {names.size()}, u8_range(),
                                       celsius ? "degree_celsius" : "count", {}, Confidence::kDocumented,
                                       !channel.object.configured);
                entry.freshness_ms = semantic == T::kAngles ? 1000.0 / 15.0 : 3000;
                profile.telemetry.push_back(std::move(entry));
            }
            profile.telemetry.push_back(telemetry(T::kForce, finger_channels(), ReadMode::kQuery,
                                                  "hop_tactile_descriptor", {5}, {}));
            return profile;
        });
    }
} // namespace linkerbot::hand::capabilities_detail
