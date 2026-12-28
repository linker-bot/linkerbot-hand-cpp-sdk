#include "../unified/detail/common.hpp"
#include "../unified/detail/modbus_profile.hpp"
#include "profile_helpers.hpp"
#include "profiles.hpp"
#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/identity.hpp>
#include <linkerbot/hand/l6/hop_protocol.hpp>
#include <linkerbot/hand/l6/joints.hpp>
#include <linkerbot/hand/o6/hop_protocol.hpp>
#include <linkerbot/hand/o6/joints.hpp>

namespace linkerbot::hand {
    namespace {
        DeviceCapabilities make_byte_hop_capabilities(const HandDeviceConfig &config) {
            const auto &rule = identity_probe::rule_for(config.model);
            const auto &legacy = rule.uses_l6_hop_profile() ? capabilities_detail::l6_profile(config.side)
                                                            : capabilities_detail::o6_profile(config.side);
            using namespace capabilities_detail;
            using C = CommandSemantic;
            using T = TelemetrySemantic;
            namespace hop = protocol::hop;
            const bool l6 = config.l6_protocol != L6Protocol::kClassic;
            const bool python = config.runtime_behavior == RuntimeBehavior::kPython;
            const bool can_fd =
                l6 ? config.l6_protocol == L6Protocol::kHopV004 : config.o6_protocol == O6Protocol::kHopV004;
            DeviceCapabilities result;
            result.model = config.model;
            result.side = config.side;
            const auto id = config.address.value_or(rule.default_hop_id.value_or(o6::hop::kDefaultRequestId));
            result.transport = {can_fd ? TransportKind::kCanFd : TransportKind::kCan, 1000000U, std::nullopt, false,
                                can_fd ? "Six-axis HOP standard CAN FD; response ID = request ID | 0x400; no BRS"
                                       : "Six-axis HOP standard CAN 2.0; response ID = request ID | 0x400"};
            result.transport.request_id = id;
            result.transport.response_id = o6::hop::response_id(id);
            result.transport.mtu = can_fd ? 64 : 8;
            result.joints = legacy.joints;
            for (auto &joint : result.joints) {
                joint.raw_angle_range = {0, 255, true, 1};
                if (!python) {
                    joint.percent_mapping = PercentMapping{0, 255, "raw_min", "raw_max", Confidence::kUnknown};
                } else if (joint.percent_mapping) {
                    joint.percent_mapping->confidence = Confidence::kApproximate;
                }
                joint.physical_angle_mapping.reset();
            }
            const auto names = channels(result.joints);
            result.commands = {
                angle_command(result.joints, "u8", AckSupport::kRequired, true),
                command(CommandSemantic::kSpeeds, names, u8_range(), "u8", "count", std::nullopt, Confidence::kUnknown,
                        AckSupport::kRequired),
                command(CommandSemantic::kAccelerations, names, u8_range(), "u8", "count", std::nullopt,
                        Confidence::kUnknown, AckSupport::kRequired),
                command(CommandSemantic::kCurrentLimits, names, u8_range(), "u8", "count", std::nullopt,
                        Confidence::kUnknown, AckSupport::kRequired),
                command(CommandSemantic::kStallDetectionTimes, names, u8_range(), "u8", "count", std::nullopt,
                        Confidence::kUnknown, AckSupport::kRequired),
                command(CommandSemantic::kStallThresholds, names, u8_range(), "u8", "count", std::nullopt,
                        Confidence::kUnknown, AckSupport::kRequired),
                command(CommandSemantic::kStallHoldCurrents, names, u8_range(), "u8", "count", std::nullopt,
                        Confidence::kUnknown, AckSupport::kRequired),
            };
            result.commands.front().unit_confidence = Confidence::kDocumented;
            result.telemetry = {
                angle_telemetry(result.joints, "u8"),
                telemetry(TelemetrySemantic::kConfiguredSpeeds, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count",
                          std::nullopt, Confidence::kUnknown, false),
                telemetry(TelemetrySemantic::kConfiguredAccelerations, names, ReadMode::kQuery, "u8", {6}, u8_range(),
                          "count", std::nullopt, Confidence::kUnknown, false),
                telemetry(TelemetrySemantic::kCurrentLimits, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count",
                          std::nullopt, Confidence::kUnknown, false),
                telemetry(TelemetrySemantic::kCurrents, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count"),
                telemetry(TelemetrySemantic::kTemperatures, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count"),
                telemetry(TelemetrySemantic::kStallDetectionTimes, names, ReadMode::kQuery, "u8", {6}, u8_range(),
                          "count", std::nullopt, Confidence::kUnknown, false),
                telemetry(TelemetrySemantic::kStallThresholds, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count",
                          std::nullopt, Confidence::kUnknown, false),
                telemetry(TelemetrySemantic::kStallHoldCurrents, names, ReadMode::kQuery, "u8", {6}, u8_range(),
                          "count", std::nullopt, Confidence::kUnknown, false),
                telemetry(TelemetrySemantic::kFaults, names, ReadMode::kQuery, "u8_bitmask", {6}, u8_range()),
                telemetry(TelemetrySemantic::kForce, finger_channels(), ReadMode::kQuery, "hop_tactile_descriptor", {5},
                          std::nullopt, std::nullopt, "shape and units are supplied by sensor metadata",
                          Confidence::kDocumented),
            };
            if (python || rule.hop_only()) {
                for (const auto &item : hop::kSixWrites) {
                    if (result.command(item.semantic) ||
                        (!l6 && (item.semantic == C::kPositionKp || item.semantic == C::kPositionKd ||
                                 item.semantic == C::kTorques))) {
                        continue;
                    }
                    const auto encoding = hop::six_width(item.mi) == 2 ? "u16_le_hop_object" : "u8";
                    result.commands.push_back(command(item.semantic, names, u8_range(), encoding, std::nullopt,
                                                      std::nullopt, Confidence::kUnknown, AckSupport::kRequired));
                }
                for (const auto &item : hop::kSixReads) {
                    if (result.telemetry_channel(item.semantic) ||
                        (!l6 && (item.semantic == T::kPositionKp || item.semantic == T::kPositionKd))) {
                        continue;
                    }
                    const auto encoding = hop::six_width(item.mi) == 2 ? "u16_le_hop_object" : "u8";
                    result.telemetry.push_back(telemetry(item.semantic, names, ReadMode::kQuery, encoding, {6},
                                                         u8_range(), std::nullopt, std::nullopt, Confidence::kUnknown,
                                                         !item.configured));
                }
            }
            result.telemetry.front().unit_confidence = Confidence::kDocumented;
            for (auto &channel : result.telemetry) {
                channel.source = TelemetrySource::kDevice;
                const auto *old = legacy.telemetry_channel(channel.semantic);
                if (old) {
                    channel.freshness_ms = old->freshness_ms;
                }
            }
            result.operations.read_device_info = true;
            // O6B shares the data objects. Persistent communication settings
            // and flash save are not part of its verified protocol contract.
            const bool configuration = config.model != Model::kO6B;
            result.operations.save_parameters = configuration;
            result.operations.read_can_configuration = configuration;
            result.operations.write_can_configuration = configuration;
            if (configuration) {
                result.operations.acknowledged_operations = {DeviceOperation::kSaveParameters};
            }
            return result;
        }
    } // namespace

    DeviceCapabilities declared_capabilities(const HandDeviceConfig &config) {
        if (config.rs485) {
            return unified_detail::modbus_capabilities(config);
        }
        if (config.o6_protocol == O6Protocol::kAuto || config.runtime_behavior == RuntimeBehavior::kAuto) {
            auto resolved = config;
            unified_detail::resolve_defaults(resolved);
            return declared_capabilities(resolved);
        }
        if (config.l6_protocol != L6Protocol::kClassic && config.l6_protocol != L6Protocol::kHopV004 &&
            config.l6_protocol != L6Protocol::kHopV004Can) {
            throw ValidationError("unknown L6 protocol");
        }
        if (config.o6_protocol != O6Protocol::kClassic && config.o6_protocol != O6Protocol::kHopV004 &&
            config.o6_protocol != O6Protocol::kHopV004Can) {
            throw ValidationError("unknown O6 protocol");
        }
        const bool python = config.runtime_behavior == RuntimeBehavior::kPython;
        if (config.model != Model::kUnknown && config.o6_protocol == O6Protocol::kClassic &&
            identity_probe::rule_for(config.model).six_axis_hop_only()) {
            throw ValidationError(std::string(model_spelling(config.model)) +
                                  " requires HOP over Classic CAN or CAN FD");
        }
        if (config.l6_protocol != L6Protocol::kClassic &&
            (config.model == Model::kUnknown ||
             !(python ? identity_probe::rule_for(config.model).uses_l6_hop_profile() : config.model == Model::kL6))) {
            throw ValidationError("L6 HOP protocol is only valid for L6");
        }
        if (config.o6_protocol != O6Protocol::kClassic &&
            (config.model == Model::kUnknown ||
             identity_probe::rule_for(config.model).hop_family != identity_probe::HopFamily::kSixAxis)) {
            throw ValidationError("O6-style HOP protocol requires a compatible six-axis model");
        }
        if (config.o30_classic_can && config.model != Model::kO30) {
            throw ValidationError("O30 Classic CAN is only valid for O30");
        }
        if (config.a30_classic_can && config.model != Model::kA30) {
            throw ValidationError("A30 classic CAN is only valid for A30");
        }
        if (config.l30_protocol != L30Protocol::kLegacy &&
            (config.l30_protocol != L30Protocol::kTorque || config.model != Model::kL30)) {
            throw ValidationError("invalid L30 protocol selection");
        }
        if (config.o6_protocol != O6Protocol::kClassic ||
            (config.l6_protocol != L6Protocol::kClassic && config.runtime_behavior == RuntimeBehavior::kPython)) {
            return make_byte_hop_capabilities(config);
        }
        if (config.model == Model::kA30) {
            if (!config.address || *config.address > 0x3feU ||
                (config.side != HandSide::kLeft && config.side != HandSide::kRight)) {
                throw ValidationError("A30 requires an explicit side and HOP request ID within 0..0x3FE");
            }
            auto result = capabilities_detail::a30_profile(config.side);
            result.transport.request_id = config.address;
            result.transport.response_id = *config.address | 0x400U;
            if (config.a30_classic_can) {
                result.transport.kind = TransportKind::kCan;
                result.transport.mtu = 8;
            }
            return result;
        }
        if (config.l30_protocol == L30Protocol::kTorque) {
            auto result = capabilities_detail::torque_profile(config.side);
            if (config.address && (*config.address < 1 || *config.address > 31)) {
                throw ValidationError("L30 node ID must be within 1..31");
            }
            result.transport.node_id = static_cast<uint8_t>(config.address.value_or(1));
            return result;
        }
        if (config.l6_protocol == L6Protocol::kClassic) {
            auto result = declared_capabilities(config.model, config.side);
            if (python && result.operations.save_parameters_confirmed) {
                result.operations.acknowledged_operations.push_back(DeviceOperation::kSaveParameters);
            }
            if (config.model == Model::kO30) {
                if (config.side != HandSide::kLeft && config.side != HandSide::kRight) {
                    throw ValidationError("O30 requires an explicit side");
                }
                const auto request_id = config.address.value_or(config.side == HandSide::kLeft ? 2U : 1U);
                if (request_id > 0x3FE) {
                    throw ValidationError("O30 V25 request ID must be 0..0x3FE");
                }
                result.transport.request_id = request_id;
                result.transport.response_id = request_id | 0x400U;
                if (config.o30_classic_can) {
                    result.transport.kind = TransportKind::kCan;
                    result.transport.mtu = 8;
                    result.transport.addressing_note = "O30 V25 HOP Classic CAN; 5-byte object ranges";
                }
            }
            if (config.model == Model::kL20Lite && config.runtime_behavior == RuntimeBehavior::kPython) {
                auto fields = result.force_fields();
                for (auto &field : fields) {
                    if (field.name == "fns") {
                        field.query_channel = TelemetrySemantic::kForceFns;
                    }
                    if (field.name == "fts") {
                        field.query_channel = TelemetrySemantic::kForceFts;
                    }
                    if (field.name == "fds") {
                        field.query_channel = TelemetrySemantic::kForceFds;
                    }
                    if (field.name == "px") {
                        field.query_channel = TelemetrySemantic::kForcePx;
                    }
                    field.shared_fields = {field.name};
                }
                result.observed_force_fields = std::move(fields);
            }
            return result;
        }
        if (config.model != Model::kL6 || config.l6_protocol == L6Protocol::kClassic) {
            throw ValidationError("L6 HOP protocol is only valid for L6");
        }
        // Validate the enum even when no device I/O takes place.
        (void)declared_capabilities(config.model, config.side);
        using namespace capabilities_detail;
        DeviceCapabilities result;
        result.model = Model::kL6;
        result.side = config.side;
        const auto id = config.address.value_or(l6::hop::kDefaultRequestId);
        result.transport = {TransportKind::kCanFd, 1000000U, std::nullopt, false,
                            "L6 HOP 0.0.4 standard CAN FD; response ID = request ID | 0x400; no BRS"};
        result.transport.request_id = id;
        result.transport.response_id = l6::hop::response_id(id);
        result.transport.mtu = 64;
        if (config.l6_protocol == L6Protocol::kHopV004Can) {
            result.transport.kind = TransportKind::kCan;
            result.transport.mtu = 8;
            result.transport.addressing_note = "L6 HOP 0.0.4 Classic CAN; response ID = request ID | 0x400";
        }
        const auto &legacy = declared_capabilities(Model::kL6, config.side);
        result.joints = legacy.joints;
        for (auto &joint : result.joints) {
            joint.raw_angle_range = {0, 65535, true, 1};
            joint.percent_mapping = PercentMapping{0, 65535, "raw_min", "raw_max", Confidence::kUnknown};
            joint.physical_angle_mapping.reset();
        }
        const auto names = channels(l6::kJointNames);
        result.commands = {angle_command(result.joints, "u16_le_hop_object", AckSupport::kRequired, true),
                           command(CommandSemantic::kSpeeds, names, u8_range(), "u8", "count", std::nullopt,
                                   Confidence::kUnknown, AckSupport::kRequired),
                           command(CommandSemantic::kCurrentLimits, names, u8_range(), "u8", "count", std::nullopt,
                                   Confidence::kUnknown, AckSupport::kRequired)};
        result.commands.front().unit_confidence = Confidence::kDocumented;
        result.telemetry = {
            angle_telemetry(result.joints, "u16_le_hop_object"),
            telemetry(TelemetrySemantic::kConfiguredSpeeds, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count",
                      std::nullopt, Confidence::kUnknown, false),
            telemetry(TelemetrySemantic::kCurrentLimits, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count",
                      std::nullopt, Confidence::kUnknown, false),
            telemetry(TelemetrySemantic::kCurrents, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count"),
            telemetry(TelemetrySemantic::kTemperatures, names, ReadMode::kQuery, "u8", {6}, u8_range(), "count"),
            telemetry(TelemetrySemantic::kFaults, names, ReadMode::kQuery, "u8_bitmask", {6}, u8_range()),
            telemetry(TelemetrySemantic::kForce, finger_channels(), ReadMode::kQuery, "hop_tactile_descriptor", {5},
                      std::nullopt, std::nullopt, "shape and units are supplied by sensor metadata",
                      Confidence::kDocumented)};
        result.telemetry.front().unit_confidence = Confidence::kDocumented;
        for (auto &channel : result.telemetry) {
            channel.source = TelemetrySource::kDevice;
            const auto *old = legacy.telemetry_channel(channel.semantic);
            if (old) {
                channel.freshness_ms = old->freshness_ms;
            }
        }
        result.operations.read_device_info = true;
        result.operations.save_parameters = true;
        result.operations.read_can_configuration = true;
        result.operations.write_can_configuration = true;
        result.operations.acknowledged_operations = {DeviceOperation::kSaveParameters};
        return result;
    }
}
