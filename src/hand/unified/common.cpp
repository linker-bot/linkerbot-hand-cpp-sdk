#include "detail/common.hpp"

#include <cmath>
#include <limits>

#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/identity.hpp>
#include <linkerbot/hand/l30/l30.hpp>

namespace linkerbot::hand {
    HandDeviceConfig endpoint_config(std::string_view model, HandSide side, std::string_view protocol,
                                     std::string channel, TransportKind wire, std::optional<uint32_t> address) {
        HandDeviceConfig config;
        for (auto candidate : supported_models()) {
            if (model_spelling(candidate) == model) {
                config.model = candidate;
                break;
            }
        }
        if (config.model == Model::kUnknown) {
            throw ValidationError("unknown hand model " + std::string(model));
        }
        const auto &rule = identity_probe::rule_for(config.model);
        config.side = side;
        config.interface_name = std::move(channel);
        config.address = address;
        if (protocol.empty()) {
            protocol = rule.hop_only() ? "hop" : "legacy";
        }
        if (protocol == "hop" && rule.supports_hop() && wire != TransportKind::kRs485) {
            using Family = identity_probe::HopFamily;
            const bool fd = wire == TransportKind::kCanFd;
            switch (rule.hop_family) {
            case Family::kSixAxisL6:
                config.l6_protocol = fd ? L6Protocol::kHopV004 : L6Protocol::kHopV004Can;
                break;
            case Family::kSixAxis:
                config.o6_protocol = fd ? O6Protocol::kHopV004 : O6Protocol::kHopV004Can;
                break;
            case Family::kA30:
                if (!address) {
                    throw ValidationError("A30 requires an explicit hop_request_id");
                }
                config.a30_classic_can = !fd;
                break;
            case Family::kO30:
                config.o30_classic_can = !fd;
                break;
            case Family::kNone:
                throw ValidationError("missing HOP protocol family");
            }
        } else if (protocol == "modbus_rtu" && rule.modbus && wire == TransportKind::kRs485) {
            config.rs485.emplace();
        } else if (protocol == "l30_z" && rule.supports_torque_variant() && wire == TransportKind::kCanFd) {
            config.l30_protocol = L30Protocol::kTorque;
        } else if (protocol != "legacy" || rule.hop_only() || wire != rule.wire_protocol) {
            throw ValidationError(std::string(model) + " does not support the requested transport and protocol");
        }
        return config;
    }
} // namespace linkerbot::hand

namespace linkerbot::hand::unified_detail {
    namespace {
        constexpr uint32_t kLeftClassicCanId = 0x28;
        constexpr uint32_t kRightClassicCanId = 0x27;

        [[nodiscard]] bool is_classic_model(Model model) noexcept {
            return model == Model::kL6 || model == Model::kO6 || model == Model::kL20Lite || model == Model::kL20;
        }
    } // namespace

    [[nodiscard]] const char *model_name(Model model) noexcept { return model_spelling(model); }

    [[nodiscard]] uint32_t classic_address(HandSide side) {
        switch (side) {
        case HandSide::kLeft:
            return kLeftClassicCanId;
        case HandSide::kRight:
            return kRightClassicCanId;
        case HandSide::kUnknown:
            break;
        }
        throw ValidationError("classic CAN hand models require side Left or Right");
    }

    void validate_config(const HandDeviceConfig &config) {
        if (config.model == Model::kUnknown) {
            throw ValidationError("HandDevice model must not be Unknown");
        }
        if (config.interface_name.empty()) {
            throw ValidationError("HandDevice interface_name must not be empty");
        }
        if (config.polling_interval.count() <= 0) {
            throw ValidationError("HandDevice polling_interval must be positive");
        }
        const long double interval_ticks =
            static_cast<long double>(HealthClock::period::den) / HealthClock::period::num / config.command_rate_hz;
        if (!std::isfinite(config.command_rate_hz) || config.command_rate_hz <= 0 ||
            interval_ticks >= static_cast<long double>(std::numeric_limits<HealthClock::rep>::max())) {
            throw ValidationError("HandDevice command_rate_hz must have a representable positive interval");
        }
        if (config.discrete_queue_capacity == 0) {
            throw ValidationError("HandDevice discrete_queue_capacity must be positive");
        }
        if (config.command_timeout.count() <= 0) {
            throw ValidationError("HandDevice command_timeout must be positive");
        }
        if (config.identity_timeout.count() <= 0) {
            throw ValidationError("HandDevice identity_timeout must be positive");
        }
        if (config.transaction_timeout.count() <= 0) {
            throw ValidationError("HandDevice transaction_timeout must be positive");
        }
        if (config.shutdown_timeout.count() <= 0) {
            throw ValidationError("HandDevice shutdown_timeout must be positive");
        }
        if (config.runtime_behavior != RuntimeBehavior::kNative &&
            config.runtime_behavior != RuntimeBehavior::kPython) {
            throw ValidationError("unknown runtime behavior");
        }
        const auto maximum_duration =
            std::chrono::duration_cast<std::chrono::milliseconds>(HealthClock::duration::max());
        if ((config.response_timeout && *config.response_timeout > maximum_duration) ||
            (config.runtime_behavior == RuntimeBehavior::kPython && config.identity_timeout > maximum_duration) ||
            config.recovery_timeout > maximum_duration || config.recovery_quiet > maximum_duration) {
            throw ValidationError("runtime durations must fit the monotonic clock");
        }
        if (config.auto_reconnect && (config.reconnect_initial_delay.count() <= 0 ||
                                      config.reconnect_initial_delay > config.reconnect_max_delay ||
                                      config.reconnect_max_delay > maximum_duration)) {
            throw ValidationError("invalid reconnect interval");
        }
        if (config.recovery_timeout.count() <= 0 || config.recovery_quiet.count() < 0) {
            throw ValidationError("recovery_timeout must be positive and recovery_quiet nonnegative");
        }
        if (config.response_timeout && config.response_timeout->count() <= 0) {
            throw ValidationError("response_timeout must be positive when specified");
        }
        if (config.route_queue_capacity &&
            (config.runtime_behavior != RuntimeBehavior::kPython || config.route_queue_capacity.value_or(0) == 0)) {
            throw ValidationError("route_queue_capacity requires Python policy and a positive value");
        }
        if (config.read_waiter_capacity == 0) {
            throw ValidationError("read_waiter_capacity must be positive");
        }
        if (config.recovery_attempts == 0) {
            throw ValidationError("HandDevice recovery_attempts must be positive");
        }
        if (config.recovery_backoff.count() < 0) {
            throw ValidationError("HandDevice recovery_backoff must not be negative");
        }

        // Also validates that enum values are known without performing I/O.
        const auto profile = declared_capabilities(config);
        if (config.hop_brs && (profile.transport.kind != TransportKind::kCanFd || !uses_object_device(config) ||
                               config.model == Model::kL30)) {
            throw ValidationError("HOP BRS requires a HOP CAN FD endpoint");
        }

        if (config.rs485) {
            (void)classic_address(config.side);
            if (config.host_address || config.auto_start_periodic_reports || config.angle_mapping_path ||
                config.l6_protocol != L6Protocol::kClassic || resolve_o6_protocol(config) != O6Protocol::kClassic) {
                throw ValidationError("RS485 cannot use CAN protocol options or angle mapping files");
            }
            return;
        }

        if (config.l6_protocol != L6Protocol::kClassic) {
            (void)classic_address(config.side); // L6 still requires an explicit side.
            if (config.host_address || config.auto_start_periodic_reports || config.angle_mapping_path) {
                throw ValidationError("L6 HOP does not support host_address, periodic reports or 8-bit angle mappings");
            }
            return;
        }

        if (resolve_o6_protocol(config) != O6Protocol::kClassic) {
            (void)classic_address(config.side); // O6 HOP still requires an explicit side.
            if (config.host_address || config.auto_start_periodic_reports || config.angle_mapping_path) {
                throw ValidationError("O6 HOP does not support host_address, periodic reports or angle mappings");
            }
            return;
        }

        if (is_classic_model(config.model)) {
            const auto expected = classic_address(config.side);
            if (config.address && *config.address != expected) {
                throw ValidationError("classic CAN address does not match the configured side");
            }
            if (config.host_address) {
                throw ValidationError("host_address is only valid for L30");
            }
            if (config.auto_start_periodic_reports) {
                throw ValidationError("auto_start_periodic_reports is only valid for L30");
            }
            return;
        }

        if (config.angle_mapping_path) {
            throw ValidationError("angle_mapping_path is only valid for classic CAN models");
        }

        if (config.model == Model::kL30) {
            const auto node_id = config.address.value_or(l30::kDefaultNodeId);
            const auto host_id = config.host_address.value_or(l30::kDefaultHostId);
            if (config.l30_protocol == L30Protocol::kTorque && (host_id != 0 || config.auto_start_periodic_reports)) {
                throw ValidationError("L30 torque control requires host ID 0 and cannot enable automatic reporting");
            }
            if (node_id < 1 || node_id > 31 || host_id > 31) {
                throw ValidationError("L30 address must be 1..31 and host_address must be 0..31");
            }
            return;
        }

        if (config.host_address) {
            throw ValidationError("host_address is only valid for L30");
        }
        if (config.auto_start_periodic_reports) {
            throw ValidationError("auto_start_periodic_reports is only valid for L30");
        }
    }

    [[nodiscard]] bool polling_supported(Model model, TelemetrySemantic semantic) {
        switch (semantic) {
        case TelemetrySemantic::kAngles:
        case TelemetrySemantic::kCurrents:
        case TelemetrySemantic::kTemperatures:
        case TelemetrySemantic::kFaults:
        case TelemetrySemantic::kForce:
            return true;
        case TelemetrySemantic::kForceFns:
        case TelemetrySemantic::kForceFts:
        case TelemetrySemantic::kForceFds:
        case TelemetrySemantic::kForcePx:
            return model == Model::kL20Lite;
        case TelemetrySemantic::kCurrentLimits:
        case TelemetrySemantic::kTorques:
            return model == Model::kL6 || model == Model::kO30 || model == Model::kA30;
        case TelemetrySemantic::kMeasuredSpeeds:
            return model == Model::kL20Lite || model == Model::kL20 || model == Model::kL30 || model == Model::kO30 ||
                   model == Model::kA30;
        case TelemetrySemantic::kVoltages:
            return model == Model::kO30 || model == Model::kA30;
        default:
            return false;
        }
    }
} // namespace linkerbot::hand::unified_detail
