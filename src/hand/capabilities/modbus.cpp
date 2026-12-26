#include "../unified/detail/modbus_profile.hpp"
#include "profile_helpers.hpp"

namespace linkerbot::hand::unified_detail {
    DeviceCapabilities modbus_capabilities(const HandDeviceConfig &config) {
        using namespace capabilities_detail;
        if (!identity_probe::rule_for(config.model).modbus) {
            throw ValidationError("the configured hand model does not support Modbus RTU");
        }
        const auto &serial = serial_config(config);
        const auto unit = config.address.value_or(1);
        if (!serial.baudrate || unit == 0 || unit > 247) {
            throw ValidationError("Modbus RTU requires positive baudrate and a unit ID within 1..247");
        }
        const auto &profile = modbus::profile(model_spelling(config.model));
        if (const auto size = serial.matrix_size) {
            (void)modbus::matrix_plan(profile, 1, size);
        }
        DeviceCapabilities caps;
        caps.model = config.model;
        caps.side = config.side;
        caps.joints = declared_capabilities(config.model, config.side).joints;
        auto &transport = caps.transport;
        transport.kind = TransportKind::kRs485;
        transport.nominal_bitrate = serial.baudrate;
        transport.request_id = transport.response_id = unit;
        transport.node_id = static_cast<uint8_t>(unit);
        transport.addressing_note = "Modbus RTU unicast, unit ID 1..247";
        transport.mtu = 256;
        transport.id_mask = 0xff;
        caps.operations.read_device_info = true;
        caps.operations.clear_faults = profile.clear_faults_address.has_value();
        if (caps.operations.clear_faults) {
            caps.operations.acknowledged_operations.push_back(DeviceOperation::kClearFaults);
        }
        for (auto &joint : caps.joints) {
            joint.physical_angle_mapping.reset();
            joint.raw_angle_range = u8_range();
            if (config.model == Model::kL20) {
                joint.percent_mapping =
                    PercentMapping{0, 255, "protocol_minimum", "protocol_maximum", Confidence::kDocumented};
            } else if (joint.percent_mapping) {
                joint.percent_mapping->confidence = Confidence::kDocumented;
            }
        }
        auto names = channels(caps.joints);
        for (const auto &[name, semantic] : kModbusCommands) {
            if (!profile.writes.count(name)) {
                continue;
            }
            if (semantic == CommandSemantic::kAngles) {
                caps.commands.push_back(angle_command(caps.joints, "uint16_be_u8_range", AckSupport::kRequired, false));
            } else {
                auto note = semantic == CommandSemantic::kStallDetectionTimes ? "raw 0 disables stall protection"
                                                                              : "raw Modbus counts";
                caps.commands.push_back(command(semantic, names, u8_range(), "uint16_be_u8_range", "count", note,
                                                Confidence::kUnknown, AckSupport::kRequired));
            }
        }
        for (const auto &[name, semantic] : kModbusReads) {
            const auto it = profile.reads.find(name);
            if (it == profile.reads.end()) {
                continue;
            }
            const bool scalar = std::string_view(name).substr(0, 6) == "force_";
            auto range = std::optional<NumericRange>{u8_range()};
            if (semantic == TelemetrySemantic::kFaults && !profile.fault_max) {
                range = std::nullopt;
            }
            if (semantic == TelemetrySemantic::kTemperatures && config.model != Model::kL20) {
                range = NumericRange{0, config.model == Model::kL6 ? 88.0 : 70.0, true, 1};
            }
            const auto fields = scalar ? finger_channels() : names;
            auto channel = telemetry(semantic, fields, ReadMode::kQuery, "uint16_be", {fields.size()}, range,
                                     std::nullopt, "raw Modbus registers", Confidence::kUnknown, it->second.first == 4);
            channel.freshness_ms = scalar ? 500 : 200;
            if (scalar) {
                channel.force_fields = {std::string_view(name).substr(6)};
            }
            caps.telemetry.push_back(std::move(channel));
        }
        auto force = telemetry(TelemetrySemantic::kForce, finger_channels(), ReadMode::kQuery, "uint16_be", {5},
                               std::nullopt, std::nullopt, "device-reported matrix geometry", Confidence::kUnknown);
        force.freshness_ms = 500;
        force.projection = "tactile_matrix";
        force.force_fields = {"fn"};
        caps.telemetry.push_back(std::move(force));
        return caps;
    }
} // namespace linkerbot::hand::unified_detail
