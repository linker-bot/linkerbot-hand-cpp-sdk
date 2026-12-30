#include <cmath>
#include <linkerbot/hand/api/descriptions.hpp>
#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/identity.hpp>

#include <algorithm>
#include <initializer_list>

namespace linkerbot::hand {
    namespace {
        using C = CommandSemantic;
        using T = TelemetrySemantic;
        using Note = std::optional<std::string_view>;
        using Family = identity_probe::HopFamily;
        constexpr std::string_view kSixScale = "HOP v0.0.4 provisional raw 0..255; physical scale unverified; "
                                               "six public joints occupy logical positions 10,5,11,12,13,14";

        struct CommandNote {
            C semantic;
            Note note;
        };
        struct ChannelNote {
            T semantic;
            double hz, duration_s, stale_s;
            Note note;
        };

        template <class E> bool is_one(E value, std::initializer_list<E> choices) {
            return std::find(choices.begin(), choices.end(), value) != choices.end();
        }

        // Preserve the SDK channel order and units without creating capabilities.
        // Missing firmware channels remain missing. New channels retain their own
        // metadata and appear after the established ones.
        template <class Items, class Info, class Apply>
        void describe(Items &items, std::initializer_list<Info> details, Apply apply) {
            auto next = items.begin();
            for (const auto &detail : details) {
                auto found =
                    std::find_if(next, items.end(), [&](const auto &x) { return x.semantic == detail.semantic; });
                if (found == items.end()) {
                    continue;
                }
                std::rotate(next, found, found + 1);
                next->raw_scale_note = detail.note;
                apply(*next++, detail);
            }
        }
        void commands(DeviceCapabilities &p, std::initializer_list<CommandNote> items) {
            describe(p.commands, items, [](auto &, const auto &) {});
        }
        void telemetry(DeviceCapabilities &p, std::initializer_list<ChannelNote> items) {
            describe(p.telemetry, items, [](auto &t, const auto &info) {
                t.recommended_hz = info.hz;
                t.estimated_transaction_s = info.duration_s;
                t.freshness_ms = info.stale_s * 1000;
            });
        }

        const std::vector<std::string_view> kClassicFields{
            "serial_number",  "pcb_version", "firmware_version", "mechanical_version", "product_code",
            "sensor_variant", "side"};
        const std::vector<std::string_view> kL6RtuFields{
            "serial_number",      "pcb_version",  "firmware_version",    "reported_side",
            "degrees_of_freedom", "hand_version", "serial_number_parts", "identification_method"};
        const std::vector<std::string_view> kHopFields{
            "serial_number",      "pcb_version",          "adapter_board_version", "control_board_version",
            "bootloader_version", "firmware_version",     "mechanical_version",    "product_code",
            "protocol_name",      "protocol_version",     "power_supply_range",    "microcontroller_uid",
            "build_time",         "supported_interfaces", "reported_side"};
        const std::vector<std::string_view> kO6RtuFields{
            "serial_number",      "pcb_version",  "firmware_version",    "mechanical_version",   "reported_side",
            "degrees_of_freedom", "hand_version", "serial_number_parts", "identification_method"};
        const std::vector<std::string_view> kL20RtuFields{"pcb_version", "firmware_version", "mechanical_version",
                                                          "identification_method"};
        const std::vector<std::string_view> kL30Fields{"serial_number",      "pcb_version",  "firmware_version",
                                                       "mechanical_version", "product_code", "sensor_variant"};
        const std::vector<std::string_view> kL30TorqueFields{"product_code", "reported_side", "pcb_version",
                                                             "firmware_version", "mechanical_version"};
        void l6_can(DeviceCapabilities &p) {
            p.identity_fields = kClassicFields;
            p.transport.addressing_note = "Classic CAN endpoint IDs are selected by the protocol profile.";
            p.stall_confidence = Confidence::kConflicting;
            p.operations.write_stall_protection = true;
            p.operations.read_stall_protection = true;
            p.fault_profile = "L6";
            commands(
                p,
                {
                    {C::kAngles, std::nullopt},
                    {C::kTorques,
                     "0 selects position mode per joint; 1..255 selects torque-mode output. Documented output range "
                     "0..2000 has no stated unit or conversion formula; measured physical torque is unverified. "
                     "V2.4.5 queries track the output/mode setting; write replies may contain the previous value. "
                     "Position-to-torque settling: 20 ms; torque-to-position: 150 ms. Independent of 0x02 current "
                     "limits and 0x36 measured current"},
                    {C::kPositionKp,
                     "position mode only; actual Kp = raw * 10; default raw 50 (Kp 500). SDK writes 0..200 to respect "
                     "the stated Kp range 0..2000, despite the conflicting generic byte range 0..255"},
                    {C::kPositionKd,
                     "position mode only; default 21; protocol recommends at most 40 (not a hard limit); no further "
                     "scale or physical unit stated. Overview permits 0..255 whereas per-byte text says 1..255"},
                    {C::kTorqueKd,
                     "torque mode only; default 1; no further scale or physical unit stated. Overview permits 0..255 "
                     "whereas per-byte text says 1..255"},
                    {C::kSpeeds,
                     "step-mode speed configuration; larger values command faster motion; not measured RPM"},
                    {C::kCurrentLimits, "1400/255 mA/count; maximum motor-current setting"},
                    {C::kStallDetectionTimes, "10 ms/count; writing raw 0 is documented as having no effect"},
                    {C::kStallThresholds,
                     "1400/255 protocol-units/count; the protocol does not state the physical unit"},
                    {C::kStallHoldCurrents,
                     "1400/255 protocol-units/count; the protocol labels this field stall torque but gives no "
                     "physical unit"},
                    {C::kLimitCompensations,
                     "per-joint limit compensation; physical scale and direction are not documented"},
                });
            telemetry(
                p,
                {
                    {T::kTorques, 1, 0.005, 3,
                     "0 selects position mode per joint; 1..255 selects torque-mode output. Documented output range "
                     "0..2000 has no stated unit or conversion formula; measured physical torque is unverified. "
                     "V2.4.5 queries track the output/mode setting; write replies may contain the previous value. "
                     "Position-to-torque settling: 20 ms; torque-to-position: 150 ms. Independent of 0x02 current "
                     "limits and 0x36 measured current"},
                    {T::kPositionKp, 1, 0.005, 3,
                     "position mode only; actual Kp = raw * 10; default raw 50 (Kp 500). SDK writes 0..200 to respect "
                     "the stated Kp range 0..2000, despite the conflicting generic byte range 0..255"},
                    {T::kPositionKd, 1, 0.005, 3,
                     "position mode only; default 21; protocol recommends at most 40 (not a hard limit); no further "
                     "scale or physical unit stated. Overview permits 0..255 whereas per-byte text says 1..255"},
                    {T::kTorqueKd, 1, 0.005, 3,
                     "torque mode only; default 1; no further scale or physical unit stated. Overview permits 0..255 "
                     "whereas per-byte text says 1..255"},
                    {T::kAngles, 60, 0.005, 0.03333333333333333, std::nullopt},
                    {T::kConfiguredSpeeds, 0, 0, 1,
                     "step-mode speed configuration; larger values command faster motion; not measured RPM"},
                    {T::kCurrentLimits, 30, 0.005, 0.1, "1400/255 mA/count; maximum motor-current setting"},
                    {T::kForce, 5, 0.055, 0.5, "raw tactile ADC count; physical calibration unknown"},
                    {T::kTemperatures, 1, 0.005, 3, "1 degree Celsius/count"},
                    {T::kCurrents, 10, 0.005, 0.3, "1400/255 mA/count; absolute current magnitude, sign unavailable"},
                    {T::kFaults, 5, 0.005, 0.5,
                     "bit6 MCU over-temperature; bit5 motor over-temperature; bit4 overload-2; bit3 overload-1; bit2 "
                     "phase-A over-current; bit1 phase-C over-current; bit0 phase-B over-current; bit7 reserved"},
                    {T::kStallDetectionTimes, 1, 0.005, 3,
                     "10 ms/count; writing raw 0 is documented as having no effect"},
                    {T::kStallThresholds, 1, 0.005, 3,
                     "1400/255 protocol-units/count; the protocol does not state the physical unit"},
                    {T::kStallHoldCurrents, 1, 0.005, 3,
                     "1400/255 protocol-units/count; the protocol labels this field stall torque but gives no "
                     "physical unit; exposed as hold current, with physical current scale unverified"},
                    {T::kLimitCompensations, 1, 0.005, 3,
                     "per-joint limit compensation; physical scale and direction are not documented"},
                });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_matrix";
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void l6_rtu(DeviceCapabilities &p) {
            constexpr std::string_view hold_current = "Stall hold current in raw counts (legacy stall_hold_torques "
                                                      "name); physical current scale unverified";
            p.fault_profile = "L6";
            p.identity_fields = kL6RtuFields;
            p.transport.addressing_note =
                "Modbus RTU 115200 8N1; default right slave 39, left 40; explicit ID required";
            p.operations.write_stall_protection = true;
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, "RS485 raw counts; no physical conversion is specified"},
                            {C::kTorques, "Raw torque target; units and mode switching are unspecified for RS485"},
                            {C::kStallThresholds, "RS485 raw counts; no physical conversion is specified"},
                            {C::kStallHoldTorques, hold_current},
                            {C::kStallDetectionTimes,
                             "Larger values wait longer; raw 0 DISABLES stall protection; time unit unknown"},
                        });
            for (auto &x : p.commands) {
                if (x.semantic == C::kAngles) {
                    x.unit_confidence = Confidence::kDocumented;
                }
            }
            telemetry(
                p, {
                       {T::kAngles, 20, 0.012, 0.2, "RS485 raw counts; no physical conversion is specified"},
                       {T::kMeasuredSpeeds, 5, 0.012, 0.4, "RS485 raw counts; no physical conversion is specified"},
                       {T::kConfiguredSpeeds, 1, 0.012, 2.0, "RS485 raw counts; no physical conversion is specified"},
                       {T::kConfiguredAngles, 1, 0.012, 2.0, "RS485 raw counts; no physical conversion is specified"},
                       {T::kConfiguredTorques, 1, 0.012, 2.0, "RS485 raw counts; no physical conversion is specified"},
                       {T::kTorques, 1, 0.012, 2.0, "RS485 raw counts; no physical conversion is specified"},
                       {T::kTemperatures, 1, 0.012, 2.0, "RS485 raw counts; no physical conversion is specified"},
                       {T::kCurrents, 5, 0.012, 0.4, "RS485 raw counts; no physical conversion is specified"},
                       {T::kFaults, 5, 0.012, 0.4, "Raw RS485 error codes; bit meanings are undocumented"},
                       {T::kStallThresholds, 1, 0.012, 2.0, "RS485 raw counts; no physical conversion is specified"},
                       {T::kStallDetectionTimes, 1, 0.012, 2.0,
                        "Raw time setting; 0 disables stall protection; no time unit specified"},
                       {T::kStallHoldTorques, 1, 0.012, 2.0, hold_current},
                       {T::kForce, 5, 0.15, 0.5, "Raw tactile counts; no force calibration specified"},
                   });
            for (auto &x : p.telemetry) {
                if (is_one(x.semantic, {T::kAngles, T::kMeasuredSpeeds, T::kConfiguredSpeeds, T::kConfiguredAngles,
                                        T::kConfiguredTorques, T::kTorques, T::kCurrents, T::kStallThresholds,
                                        T::kStallDetectionTimes, T::kStallHoldTorques})) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                }
                if (x.semantic == T::kTemperatures) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_range = NumericRange{0, 88, true, std::nullopt};
                    x.raw_unit = "count";
                }
                if (x.semantic == T::kForce) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_range = NumericRange{0, 255, true, 1};
                    x.raw_unit = "count";
                    x.projection = "tactile_matrix";
                    x.max_matrix_cells = 72;
                }
            }
        }

        void six_hop(DeviceCapabilities &p) {
            p.identity_fields = kHopFields;
            p.transport.addressing_note =
                "HOP CAN FD standard request ID defaults to 1 for both sides; response=request|0x400; side comes "
                "from identity; BRS defaults off";
            p.operations.write_stall_protection = true;
            p.operations.read_stall_protection = true;
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, kSixScale},
                            {C::kAccelerations, kSixScale},
                            {C::kTorqueLimits, kSixScale},
                            {C::kCurrentLimits, kSixScale},
                            {C::kMotionTimes, kSixScale},
                            {C::kStallDetectionTimes, kSixScale},
                            {C::kStallThresholds, kSixScale},
                            {C::kStallHoldCurrents, kSixScale},
                            {C::kPositionKp, kSixScale},
                            {C::kPositionKd, kSixScale},
                            {C::kTorques, "HOP MI 0x06 output/limit; raw 0 does not select position mode"},
                        });
            for (auto &x : p.commands) {
                if (x.semantic == C::kAngles) {
                    x.raw_encoding = "u8_hop_v36";
                    x.unit_confidence = Confidence::kMeasured;
                }
                if (is_one(x.semantic,
                           {C::kSpeeds, C::kAccelerations, C::kTorqueLimits, C::kCurrentLimits, C::kTorques})) {
                    x.raw_encoding = "u8_hop_v36";
                }
                if (x.semantic == C::kMotionTimes) {
                    x.raw_encoding = "u8_hop_v36";
                    x.raw_unit = "count";
                }
                if (is_one(x.semantic, {C::kStallDetectionTimes, C::kStallThresholds, C::kStallHoldCurrents})) {
                    x.raw_encoding = "u8_hop_v36";
                    x.raw_unit = std::nullopt;
                }
                if (x.semantic == C::kPositionKp || x.semantic == C::kPositionKd) {
                    x.raw_encoding = "u16_le_hop_v36";
                }
            }
            telemetry(
                p, {
                       {T::kAngles, 30, 0.004, 0.06666666666666667, std::nullopt},
                       {T::kMeasuredSpeeds, 30, 0.004, 0.1, kSixScale},
                       {T::kConfiguredSpeeds, 30, 0.004, 0.1, kSixScale},
                       {T::kConfiguredAccelerations, 10, 0.004, 0.3, kSixScale},
                       {T::kTorqueLimits, 30, 0.004, 0.1, kSixScale},
                       {T::kTemperatures, 1, 0.004, 3, kSixScale},
                       {T::kForce, 10, 0.2, 0.3,
                        "runtime metadata supplies sensor type, unit, shape, descriptor, and exact raw byte stream; no "
                        "physical conversion"},
                       {T::kCurrents, 10, 0.004, 0.3, kSixScale},
                       {T::kCurrentLimits, 30, 0.004, 0.1, kSixScale},
                       {T::kTorques, 10, 0.004, 0.3, kSixScale},
                       {T::kFaults, 5, 0.004, 0.5, kSixScale},
                       {T::kVoltages, 1, 0.004, 3, kSixScale},
                       {T::kMotionTimes, 10, 0.004, 0.3, kSixScale},
                       {T::kStallDetectionTimes, 1, 0.004, 3, kSixScale},
                       {T::kStallThresholds, 1, 0.004, 3, kSixScale},
                       {T::kStallHoldCurrents, 1, 0.004, 3, kSixScale},
                       {T::kPositionKp, 1, 0.004, 3, kSixScale},
                       {T::kPositionKd, 1, 0.004, 3, kSixScale},
                   });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kAngles) {
                    x.raw_encoding = "u8_hop_v36";
                    x.unit_confidence = Confidence::kMeasured;
                }
                if (is_one(x.semantic,
                           {T::kMeasuredSpeeds, T::kTorqueLimits, T::kTorques, T::kVoltages, T::kMotionTimes})) {
                    x.raw_encoding = "u8_hop_v36";
                }
                if (is_one(x.semantic,
                           {T::kConfiguredSpeeds, T::kConfiguredAccelerations, T::kTemperatures, T::kCurrents,
                            T::kCurrentLimits, T::kStallDetectionTimes, T::kStallThresholds, T::kStallHoldCurrents})) {
                    x.raw_encoding = "u8_hop_v36";
                    x.raw_unit = std::nullopt;
                }
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_descriptor";
                }
                if (x.semantic == T::kFaults) {
                    x.raw_encoding = "u8_hop_v36";
                    x.decoded_statuses = true;
                }
                if (x.semantic == T::kPositionKp || x.semantic == T::kPositionKd) {
                    x.raw_encoding = "u16_le_hop_v36";
                }
            }
        }

        void o6_can(DeviceCapabilities &p) {
            p.identity_fields = kClassicFields;
            p.transport.addressing_note = "Classic CAN endpoint IDs are selected by the protocol profile.";
            p.stall_confidence = Confidence::kConflicting;
            p.operations.write_stall_protection = true;
            p.operations.read_stall_protection = true;
            p.fault_profile = "O6";
            commands(
                p,
                {
                    {C::kAngles, std::nullopt},
                    {C::kSpeeds,
                     "the title states 0.732 rpm/count, while the formula states raw * 180 / 255 rpm; the physical "
                     "scale is unresolved"},
                    {C::kAccelerations,
                     "the title states 8.7 degree_per_second_squared/count, while the formula states raw * 254 / 255; "
                     "raw 0 is a special maximum-acceleration encoding and raw 1..254 increases"},
                    {C::kCurrentLimits,
                     "the title states 6.5 mA/count, while the formula states raw * 1000 / 255 mA; writes set and "
                     "echo the current limit, while standalone 0x02 queries report measured current"},
                    {C::kStallDetectionTimes, "10 ms/count"},
                    {C::kStallThresholds, "1000/255 mA/count; lock/stall trigger threshold"},
                    {C::kStallHoldCurrents,
                     "1000/255 mA/count according to the formula; the protocol calls this field lock/stall torque; "
                     "exposed as hold current, with the conflicting legacy label and unverified scale recorded"},
                });
            telemetry(
                p,
                {
                    {T::kAngles, 60, 0.005, 0.03333333333333333, std::nullopt},
                    {T::kConfiguredSpeeds, 30, 0.005, 0.1,
                     "configuration response, not measured joint speed; the title states 0.732 rpm/count while the "
                     "formula states raw * 180 / 255 rpm"},
                    {T::kConfiguredAccelerations, 10, 0.005, 0.3,
                     "configuration response, not measured acceleration; raw 0 is a special maximum encoding and the "
                     "documented physical scales conflict"},
                    {T::kCurrents, 30, 0.005, 0.1,
                     "measured current from 0x02, not the current-limit setting; 6.5 mA/count in the title conflicts "
                     "with the raw * 1000 / 255 mA formula"},
                    {T::kCurrentLimits, 0, 0, 3,
                     "current-limit write-response cache, not an active limit query or measured current; 6.5 mA/count "
                     "in the title conflicts with the raw * 1000 / 255 mA formula"},
                    {T::kForce, 30, 0.012, 0.1,
                     "raw tactile normal-force sensor count; physical calibration is unknown; SDK assembles the "
                     "five-finger 10 by 4 layout, and firmware that does not answer the query is downgraded at "
                     "runtime"},
                    {T::kTemperatures, 1, 0.005, 3, "protocol byte is expressed as 1 degree Celsius/count"},
                    {T::kFaults, 5, 0.005, 0.5,
                     "bit5 load overload; bit3 over-current; bit2 over-temperature; bit1 magnetic-encoder fault; bit0 "
                     "over/under-voltage; bits 7, 6, and 4 reserved"},
                    {T::kStallDetectionTimes, 1, 0.005, 3, "10 ms/count"},
                    {T::kStallThresholds, 1, 0.005, 3, "1000/255 mA/count; lock/stall trigger threshold"},
                    {T::kStallHoldCurrents, 1, 0.005, 3,
                     "1000/255 mA/count according to the formula; the protocol calls this field lock/stall torque; "
                     "exposed as hold current, with the conflicting legacy label and unverified scale recorded"},
                });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_matrix";
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void o6_rtu(DeviceCapabilities &p) {
            p.fault_profile = "O6";
            p.identity_fields = kO6RtuFields;
            p.transport.addressing_note = "Modbus RTU 115200 8N1; right slave 39, left 40; FC04/FC16";
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kTorques, "RS485 raw counts; no physical conversion or mode switching is specified"},
                            {C::kSpeeds, "RS485 raw counts; no physical conversion or mode switching is specified"},
                        });
            for (auto &x : p.commands) {
                if (x.semantic == C::kAngles) {
                    x.unit_confidence = Confidence::kDocumented;
                }
            }
            telemetry(p, {
                             {T::kAngles, 20, 0.012, 0.2,
                              "RS485 raw counts; no physical conversion or mode switching is specified"},
                             {T::kTorques, 1, 0.012, 2.0,
                              "RS485 raw counts; no physical conversion or mode switching is specified"},
                             {T::kMeasuredSpeeds, 5, 0.012, 0.4,
                              "RS485 raw counts; no physical conversion or mode switching is specified"},
                             {T::kTemperatures, 1, 0.012, 2.0,
                              "RS485 raw counts; no physical conversion or mode switching is specified"},
                             {T::kFaults, 5, 0.012, 0.4, "Raw RS485 error codes; bit meanings are undocumented"},
                             {T::kForce, 2, 0.2, 1,
                              "Raw tactile counts; geometry is queried per finger; no force calibration"},
                         });
            for (auto &x : p.telemetry) {
                if (is_one(x.semantic, {T::kAngles, T::kTorques, T::kMeasuredSpeeds})) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                }
                if (x.semantic == T::kTemperatures) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_range = NumericRange{0, 70, true, std::nullopt};
                    x.raw_unit = "count";
                }
                if (x.semantic == T::kForce) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_range = NumericRange{0, 255, true, 1};
                    x.raw_unit = "count";
                    x.projection = "tactile_matrix";
                    x.max_matrix_cells = 225;
                }
            }
        }

        void lite_can(DeviceCapabilities &p) {
            p.identity_fields = kClassicFields;
            p.transport.addressing_note = "Classic CAN endpoint IDs are selected by the protocol profile.";
            p.operations.write_stall_protection = true;
            p.fault_profile = "L20Lite";
            commands(
                p,
                {
                    {C::kStallThresholds, "raw stall protection threshold; physical scale unverified"},
                    {C::kStallDetectionTimes, "10 ms/count"},
                    {C::kStallHoldCurrents,
                     "raw current maintained after stall (legacy protocol label: output torque); physical current "
                     "scale unverified"},
                    {C::kAngles, std::nullopt},
                    {C::kSpeeds, "raw speed setting; physical scale is unverified"},
                    {C::kAccelerations,
                     "0x87/0x88: raw acceleration setting; physical scale unverified; only complete write echoes are "
                     "available, no active query"},
                    {C::kCurrentLimits, "raw current limit; physical scale is unverified"},
                });
            for (auto &x : p.commands) {
                if (x.semantic == C::kStallHoldCurrents) {
                    x.unit_confidence = Confidence::kUnknown;
                }
            }
            telemetry(
                p,
                {
                    {T::kStallThresholds, 0, 0, 3, "raw stall protection threshold; physical scale unverified"},
                    {T::kStallDetectionTimes, 0, 0, 3, "10 ms/count"},
                    {T::kStallHoldCurrents, 0, 0, 3,
                     "raw current maintained after stall (legacy protocol label: output torque); physical current "
                     "scale unverified"},
                    {T::kConfiguredSpeeds, 0, 0, 3,
                     "0x05/0x06 speed setting: latest complete write echo, not a live measurement; no active "
                     "configuration query; physical scale unverified"},
                    {T::kCurrentLimits, 0, 0, 3,
                     "0x02/0x03 current limit: latest complete write echo, not a live measurement; no active "
                     "configuration query; physical scale unverified"},
                    {T::kConfiguredAccelerations, 0, 0, 3,
                     "0x87/0x88: raw acceleration setting; physical scale unverified; only complete write echoes are "
                     "available, no active query"},
                    {T::kAngles, 60, 0.006, 0.03333333333333333, std::nullopt},
                    {T::kMeasuredSpeeds, 30, 0.006, 0.1, "real-time speed; physical scale is unverified"},
                    {T::kCurrents, 30, 0.006, 0.1,
                     "a bare query returns real-time current, not the limit setting; physical scale is unverified"},
                    {T::kForce, 30, 0.02, 0.1,
                     "raw tactile sensor count; physical calibration unknown; scalar force object units do not apply "
                     "to this matrix"},
                    {T::kForceFns, 30, 0.002, 0.1,
                     "0x20: five fingertip normal-force scalars; documented span 0..20 N, raw-to-N scale unverified. "
                     "Not a sum of B1..B5 matrices."},
                    {T::kForceFts, 30, 0.002, 0.1,
                     "0x21: five fingertip tangential-force scalars; documented span 0..20 N, raw-to-N scale "
                     "unverified. No per-point Ft object."},
                    {T::kForceFds, 30, 0.002, 0.1,
                     "0x22: direction codes 0..127; 255 means undefined, 128..254 reserved. Text says 0..359 degrees "
                     "but formula 2.834645669291339/code implies 0..360; no conversion. Top=0, right=90, bottom=180, "
                     "left=270 degrees."},
                    {T::kForcePx, 30, 0.002, 0.1,
                     "0x23: five raw proximity values; no verified distance scale or boolean threshold."},
                    {T::kTemperatures, 1, 0.006, 3, "1 degree Celsius/count"},
                    {T::kFaults, 5, 0.006, 0.5,
                     "bit5 load overload; bit3 overcurrent; bit2 overtemperature; bit1 magnetic encoder; bit0 "
                     "over/undervoltage; bits7/6/4 undefined"},
                });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kStallHoldCurrents) {
                    x.unit_confidence = Confidence::kUnknown;
                }
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_matrix";
                }
                if (x.semantic == T::kForceFns) {
                    x.force_fields = {"fns"};
                }
                if (x.semantic == T::kForceFts) {
                    x.force_fields = {"fts"};
                }
                if (x.semantic == T::kForceFds) {
                    x.force_fields = {"fds"};
                }
                if (x.semantic == T::kForcePx) {
                    x.force_fields = {"px"};
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void l20_can(DeviceCapabilities &p) {
            p.identity_fields = kClassicFields;
            p.transport.addressing_note = "Classic CAN endpoint IDs are selected by the protocol profile.";
            p.fault_profile = "L20";
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, "per-axis physical ranges are not runtime conversions"},
                            {C::kCurrentLimits, "raw current limit; per-axis physical scale is unverified"},
                        });
            telemetry(
                p,
                {
                    {T::kAngles, 60, 0.008, 0.03333333333333333, std::nullopt},
                    {T::kMeasuredSpeeds, 30, 0.008, 0.1, "real-time speed; per-axis physical scale is unverified"},
                    {T::kCurrents, 30, 0.008, 0.1,
                     "a bare query returns real-time current, not the limit setting; per-axis physical scale is "
                     "unverified"},
                    {T::kForce, 30, 0.02, 0.1,
                     "raw tactile sensor count; physical calibration unknown; not newtons or pressure"},
                    {T::kTemperatures, 1, 0.008, 3, "1 degree Celsius/count"},
                    {T::kFaults, 5, 0.008, 0.5,
                     "bit7 motor communication; bit6 soft rotor lock while grasping (self-clears after release); bit5 "
                     "overtemperature; bit4 motor self-test; bit3 motor voltage; bit2 stall; bit1 overcurrent; bit0 "
                     "rotor lock"},
                });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kForce) {
                    x.raw_encoding = "descriptor";
                    x.shape = {5};
                    x.raw_range = std::nullopt;
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void l20_rtu(DeviceCapabilities &p) {
            p.identity_fields = kL20RtuFields;
            p.transport.addressing_note = "Modbus RTU, 8N1; explicit port and slave ID 1..247";
            p.fault_profile = "L20Modbus";
            commands(p,
                     {
                         {C::kAngles,
                          "0..100% normalizes protocol counts 0..255; physical direction and radians are unverified"},
                         {C::kSpeeds, "per-axis physical ranges are not runtime conversions"},
                         {C::kCurrentLimits, "raw current limit; per-axis physical scale is unverified"},
                         {C::kTorques, "Raw Modbus setting; physical units and persistence are unverified"},
                         {C::kTemperatureLimits, "Raw Modbus setting; physical units and persistence are unverified"},
                     });
            for (auto &x : p.commands) {
                if (x.semantic == C::kAngles) {
                    x.unit_confidence = Confidence::kDocumented;
                }
            }
            telemetry(
                p,
                {
                    {T::kAngles, 20, 0.012, 0.2, "Modbus raw counts; physical units are unverified"},
                    {T::kMeasuredSpeeds, 20, 0.012, 0.2, "Modbus raw counts; physical units are unverified"},
                    {T::kCurrents, 20, 0.012, 0.2, "Modbus raw counts; physical units are unverified"},
                    {T::kForce, 5, 0.15, 0.5, "Modbus raw counts; physical units are unverified"},
                    {T::kTemperatures, 1, 0.012, 3, "Modbus raw counts; physical units are unverified"},
                    {T::kFaults, 5, 0.012, 0.5, "Modbus raw counts; physical units are unverified"},
                    {T::kConfiguredSpeeds, 20, 0.012, 0.2, "Modbus raw counts; physical units are unverified"},
                    {T::kTorques, 1, 0.012, 3, "Modbus raw counts; physical units are unverified"},
                    {T::kConfiguredAngles, 1, 0.012, 3, "Modbus raw counts; physical units are unverified"},
                    {T::kConfiguredTorques, 1, 0.012, 3, "Modbus raw counts; physical units are unverified"},
                    {T::kCurrentLimits, 1, 0.012, 3, "Modbus raw counts; physical units are unverified"},
                    {T::kTemperatureLimits, 1, 0.012, 3, "Modbus raw counts; physical units are unverified"},
                    {T::kForceFns, 5, 0.012, 0.5,
                     "One raw sensor scalar per finger; not computed from the matrix; physical units are unverified"},
                    {T::kForceFts, 5, 0.012, 0.5,
                     "One raw sensor scalar per finger; not computed from the matrix; physical units are unverified"},
                    {T::kForceFds, 5, 0.012, 0.5,
                     "One raw sensor scalar per finger; not computed from the matrix; physical units are unverified"},
                    {T::kForcePx, 5, 0.012, 0.5,
                     "One raw sensor scalar per finger; not computed from the matrix; physical units are unverified"},
                });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kAngles) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_range = std::nullopt;
                    x.raw_unit = "count";
                }
                if (is_one(x.semantic,
                           {T::kMeasuredSpeeds, T::kCurrents, T::kTemperatures, T::kConfiguredSpeeds, T::kTorques,
                            T::kConfiguredAngles, T::kConfiguredTorques, T::kCurrentLimits, T::kTemperatureLimits})) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                }
                if (x.semantic == T::kForce) {
                    x.raw_unit = "count";
                    x.projection = "tactile_matrix";
                    x.force_fields = {"fn"};
                    x.max_matrix_cells = 96;
                }
                if (x.semantic == T::kFaults) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.decoded_statuses = true;
                }
                if (x.semantic == T::kForceFns) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                    x.force_fields = {"fns"};
                }
                if (x.semantic == T::kForceFts) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                    x.force_fields = {"fts"};
                }
                if (x.semantic == T::kForceFds) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                    x.force_fields = {"fds"};
                }
                if (x.semantic == T::kForcePx) {
                    x.raw_encoding = "uint16_be_u8_range";
                    x.raw_unit = "count";
                    x.force_fields = {"px"};
                }
            }
        }

        void l30_fd(DeviceCapabilities &p) {
            p.identity_fields = kL30Fields;
            p.transport.addressing_note = "CAN FD endpoint IDs and BRS are selected by the protocol profile.";
            p.fault_profile = "L30";
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, "0.732 rpm/count is documented but awaits hardware confirmation"},
                            {C::kCurrentLimits, "6.5 mA/count is documented but not converted by the SDK"},
                        });
            telemetry(p, {
                             {T::kAngles, 60, 0.004, 0.03333333333333333, std::nullopt},
                             {T::kConfiguredSpeeds, 0, 0, 1,
                              "0.732 rpm/count is documented but awaits hardware confirmation"},
                             {T::kMeasuredSpeeds, 30, 0.004, 0.1,
                              "0.732 rpm/count is documented but awaits hardware confirmation"},
                             {T::kCurrents, 10, 0.004, 0.3, "6.5 mA/count is documented but not converted by the SDK"},
                             {T::kCurrentLimits, 0, 0, 1, "6.5 mA/count is documented but not converted by the SDK"},
                             {T::kForce, 30, 0.02, 0.1, std::nullopt},
                             {T::kTemperatures, 1, 0.004, 3, std::nullopt},
                             {T::kFaults, 5, 0.004, 0.5, std::nullopt},
                         });
            for (auto &x : p.telemetry) {
                if (is_one(x.semantic, {T::kAngles, T::kMeasuredSpeeds, T::kCurrents, T::kTemperatures})) {
                    x.read_mode = ReadMode::kQuery;
                }
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_matrix";
                }
                if (x.semantic == T::kFaults) {
                    x.read_mode = ReadMode::kQuery;
                    x.decoded_statuses = true;
                }
            }
        }

        void l30_torque(DeviceCapabilities &p) {
            p.identity_fields = kL30TorqueFields;
            p.transport.addressing_note = "CAN FD endpoint IDs and BRS are selected by the protocol profile.";
            p.fault_profile = "L30";
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, "V6: 0.732 rpm/count; the SDK reports raw counts"},
                            {C::kTorques, "V6: 6.5 mA/count; the SDK reports raw counts"},
                        });
            telemetry(p, {
                             {T::kAngles, 60, 0.004, 0.03333333333333333, std::nullopt},
                             {T::kMeasuredSpeeds, 30, 0.004, 0.1, "V6: 0.732 rpm/count; the SDK reports raw counts"},
                             {T::kCurrents, 10, 0.004, 0.3, "V6: 6.5 mA/count; the SDK reports raw counts"},
                             {T::kForce, 30, 0.02, 0.1, std::nullopt},
                             {T::kTemperatures, 1, 0.004, 3, std::nullopt},
                             {T::kFaults, 5, 0.004, 0.5, std::nullopt},
                             {T::kConfiguredSpeeds, 0, 0, 1, "V6: 0.732 rpm/count; the SDK reports raw counts"},
                             {T::kConfiguredTorques, 0, 0, 1, "V6: 6.5 mA/count; the SDK reports raw counts"},
                         });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_matrix";
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void o30_hop(DeviceCapabilities &p) {
            p.identity_fields = kHopFields;
            p.transport.addressing_note =
                "HOP default standard-frame CAN ID pair: right hand request 0x001 / response 0x401, left hand "
                "request 0x002 / response 0x402. CAN FD BRS disabled; nominal bitrate 1 Mbit/s; any interface "
                "data bitrate.";
            p.operations.write_stall_protection = true;
            p.operations.read_stall_protection = true;
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, std::nullopt},
                            {C::kCurrentLimits, std::nullopt},
                            {C::kStallDetectionTimes, std::nullopt},
                            {C::kStallThresholds, std::nullopt},
                            {C::kStallHoldCurrents, std::nullopt},
                        });
            telemetry(
                p, {
                       {T::kAngles, 30, 0.004, 0.06666666666666667, std::nullopt},
                       {T::kMeasuredSpeeds, 30, 0.004, 0.1, std::nullopt},
                       {T::kConfiguredSpeeds, 30, 0.004, 0.1, std::nullopt},
                       {T::kTemperatures, 1, 0.004, 3, std::nullopt},
                       {T::kForce, 10, 0.2, 0.3,
                        "runtime metadata supplies sensor type, unit, shape, descriptor, and exact raw byte stream; no "
                        "physical conversion"},
                       {T::kCurrents, 10, 0.004, 0.3, std::nullopt},
                       {T::kCurrentLimits, 30, 0.004, 0.1, std::nullopt},
                       {T::kFaults, 5, 0.004, 0.5, std::nullopt},
                       {T::kStallDetectionTimes, 1, 0.004, 3, std::nullopt},
                       {T::kStallThresholds, 1, 0.004, 3, std::nullopt},
                       {T::kStallHoldCurrents, 1, 0.004, 3, std::nullopt},
                   });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kForce) {
                    x.projection = "tactile_descriptor";
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void a30_hop(DeviceCapabilities &p) {
            p.identity_fields = kHopFields;
            p.transport.addressing_note =
                "A30 preview requires explicit HOP standard request ID; response=request|0x400. CAN FD or "
                "classic CAN; BRS defaults off. Bitrates must match the device; the preview specifies no "
                "defaults.";
            p.operations.write_stall_protection = true;
            p.operations.read_stall_protection = true;
            p.fault_profile = "A30";
            commands(p, {
                            {C::kAngles, std::nullopt},
                            {C::kSpeeds, std::nullopt},
                            {C::kAccelerations, std::nullopt},
                            {C::kTorqueLimits, std::nullopt},
                            {C::kCurrentLimits, std::nullopt},
                            {C::kMotionTimes, std::nullopt},
                            {C::kStallDetectionTimes, std::nullopt},
                            {C::kStallThresholds, std::nullopt},
                            {C::kStallHoldCurrents, std::nullopt},
                            {C::kVoltageLimits, std::nullopt},
                            {C::kTemperatureLimits, std::nullopt},
                        });
            for (auto &x : p.commands) {
                if (x.semantic == C::kAngles) {
                    x.unit_confidence = Confidence::kDocumented;
                }
            }
            telemetry(
                p, {
                       {T::kAngles, 30, 0.004, 0.06666666666666667, std::nullopt},
                       {T::kMeasuredSpeeds, 30, 0.004, 0.1, std::nullopt},
                       {T::kConfiguredSpeeds, 30, 0.004, 0.1, std::nullopt},
                       {T::kConfiguredAccelerations, 10, 0.004, 0.3, std::nullopt},
                       {T::kTorqueLimits, 30, 0.004, 0.1, std::nullopt},
                       {T::kTemperatures, 1, 0.004, 3, std::nullopt},
                       {T::kForce, 10, 0.2, 0.3,
                        "runtime metadata supplies sensor type, unit, shape, descriptor, and exact raw byte stream; no "
                        "physical conversion"},
                       {T::kCurrents, 10, 0.004, 0.3, std::nullopt},
                       {T::kCurrentLimits, 30, 0.004, 0.1, std::nullopt},
                       {T::kTorques, 10, 0.004, 0.3, std::nullopt},
                       {T::kFaults, 5, 0.004, 0.5, std::nullopt},
                       {T::kVoltages, 1, 0.004, 3, std::nullopt},
                       {T::kMotionTimes, 10, 0.004, 0.3, std::nullopt},
                       {T::kStallDetectionTimes, 1, 0.004, 3, std::nullopt},
                       {T::kStallThresholds, 1, 0.004, 3, std::nullopt},
                       {T::kStallHoldCurrents, 1, 0.004, 3, std::nullopt},
                       {T::kConfiguredAngles, 1, 0.004, 3, std::nullopt},
                       {T::kVoltageLimits, 1, 0.004, 3, std::nullopt},
                       {T::kTemperatureLimits, 1, 0.004, 3, std::nullopt},
                   });
            for (auto &x : p.telemetry) {
                if (x.semantic == T::kAngles) {
                    x.raw_range = std::nullopt;
                }
                if (x.semantic == T::kForce) {
                    x.raw_encoding = "o30_tactile_descriptor";
                    x.unit_confidence = Confidence::kDocumented;
                    x.projection = "tactile_descriptor";
                }
                if (x.semantic == T::kFaults) {
                    x.decoded_statuses = true;
                }
            }
        }

        void labels(DeviceCapabilities &p, bool torque) {
            using Motion = JointMotionType;
            if (torque || p.model == Model::kA30) {
                return;
            }
            for (auto &j : p.joints) {
                if (!j.percent_mapping) {
                    continue;
                }
                auto &m = *j.percent_mapping;
                const auto set = [&](std::string_view zero, std::string_view hundred) {
                    m.zero_label = zero;
                    m.hundred_label = hundred;
                };
                if (m.zero_label == "away_from_index") {
                    set("away_from_index_finger", "toward_index_finger");
                }
                if (m.zero_label != "raw_min" || m.hundred_label != "raw_max") {
                    continue;
                }
                switch (j.motion_type) {
                case Motion::kFlexion:
                    set("flexed", "extended");
                    break;
                case Motion::kRoll:
                    set("perpendicular_to_palm", "parallel_to_palm");
                    break;
                case Motion::kWrist:
                    set("forward", "backward");
                    break;
                case Motion::kRotation:
                    if (p.model == Model::kL30) {
                        set("away_from_palm", "toward_palm");
                    } else {
                        set("toward_index_finger", "away_from_index_finger");
                    }
                    break;
                case Motion::kAbduction:
                    if (p.transport.kind == TransportKind::kRs485) {
                        set("toward_palm", "away_from_palm");
                    } else if (p.model == Model::kL20Lite) {
                        set("toward_middle_finger", "away_from_middle_finger");
                    } else if (p.model == Model::kL20) {
                        set("toward_little_finger", "toward_thumb");
                    } else if (p.model == Model::kL30) {
                        if (j.name == "thumb_abd") {
                            set("away_from_thumb_web", "toward_thumb_web");
                        } else {
                            set("toward_little_finger", "toward_index_finger");
                        }
                    } else {
                        set("toward_thumb_web", "away_from_thumb_web");
                    }
                    break;
                default:
                    break;
                }
            }
            for (auto &item : p.commands) {
                if (item.semantic != C::kAngles) {
                    continue;
                }
                item.percent_mappings.clear();
                for (const auto &j : p.joints) {
                    item.percent_mappings.push_back(j.percent_mapping);
                }
            }
        }
    } // namespace

    DeviceCapabilities describe_capabilities(DeviceCapabilities p) {
        const auto &rule = identity_probe::rule_for(p.model);
        const bool torque = rule.supports_torque_variant() && p.command(C::kTorques);
        const bool hop = rule.supports_hop() && p.transport.kind != TransportKind::kRs485 &&
                         (rule.hop_only() || p.transport.kind == TransportKind::kCanFd ||
                          (p.transport.response_id && *p.transport.response_id >= 0x400));
        labels(p, torque);
        if (hop) {
            switch (rule.hop_family) {
            case Family::kSixAxis:
            case Family::kSixAxisL6:
                six_hop(p);
                break;
            case Family::kO30:
                o30_hop(p);
                break;
            case Family::kA30:
                a30_hop(p);
                break;
            case Family::kNone:
                break;
            }
            if (p.transport.kind == TransportKind::kCan) {
                p.transport.addressing_note =
                    rule.hop_family == Family::kA30
                        ? "HOP explicit standard request ID required; response=request|0x400. Classic CAN; "
                          "at most five payload bytes per frame; BRS unavailable."
                        : "HOP configurable standard request ID; response=request|0x400. "
                          "L6/O6 default to request ID 1 for both sides. O30 defaults to right 1, left 2. "
                          "Classic CAN, default 1 Mbit/s; at most five payload bytes per frame; BRS unavailable.";
                if (rule.hop_family == Family::kSixAxis || rule.hop_family == Family::kSixAxisL6) {
                    for (auto &t : p.telemetry) {
                        if (t.semantic != T::kForce) {
                            t.estimated_transaction_s =
                                is_one(t.semantic, {T::kPositionKp, T::kPositionKd}) ? .016 : .008;
                        }
                    }
                }
            }
            if (p.model == Model::kO6B) {
                p.transport.addressing_note = "O6B HOP: match the current CAN mode and standard request ID; "
                                              "response=request|0x400. Device CAN reconfiguration is unavailable.";
            }
        } else if (p.transport.kind == TransportKind::kRs485) {
            if (p.model == Model::kL20) {
                l20_rtu(p);
            } else if (p.model == Model::kL6) {
                l6_rtu(p);
            } else if (p.model == Model::kO6) {
                o6_rtu(p);
            }
        } else if (rule.supports_torque_variant()) {
            if (torque) {
                l30_torque(p);
            } else {
                l30_fd(p);
            }
        } else if (p.model == Model::kL6) {
            l6_can(p);
        } else if (p.model == Model::kO6) {
            o6_can(p);
        } else if (p.model == Model::kL20Lite) {
            lite_can(p);
        } else if (p.model == Model::kL20) {
            l20_can(p);
        }
        return p;
    }
    DeviceCapabilities inspect_endpoint(std::string_view model, HandSide side, std::string_view protocol,
                                        TransportKind wire) {
        // An offline profile is a declaration, never a usable endpoint.
        if (protocol == "hop" && model == model_spelling(Model::kA30)) {
            auto profile = declared_capabilities(Model::kA30, side);
            profile.transport.kind = wire;
            profile.transport.mtu = wire == TransportKind::kCan ? 8 : 64;
            return describe_capabilities(std::move(profile));
        }
        return describe_capabilities(declared_capabilities(endpoint_config(model, side, protocol, "metadata", wire)));
    }

    std::optional<CommandCapability> stall_field(const DeviceCapabilities &p, CommandSemantic field) {
        const auto *item = p.command(field);
        if (!p.operations.write_stall_protection || !item || !p.command(C::kStallHoldCurrents)) {
            return {};
        }
        auto value = *item;
        const auto &force = p.telemetry_channel(T::kForce);
        if (force && force->projection == "tactile_descriptor") {
            value.raw_unit.reset();
            value.raw_scale_note = "only installed public channels are represented";
            value.unit_confidence = Confidence::kUnknown;
        } else if (p.model == Model::kL6) {
            if (field == C::kStallDetectionTimes) {
                value.raw_ranges.front().minimum = 0;
            }
            if (field == C::kStallHoldCurrents) {
                value.raw_scale_note = "1400/255 protocol-units/count; the protocol labels this field stall torque "
                                       "but gives no physical unit; exposed as hold current, with physical current "
                                       "scale unverified";
            }
        }
        return value;
    }

    double wrist_feedback(std::string_view protocol, double raw, double lower, double upper) {
        if (protocol == "l30_z") {
            // Each endpoint supplies its own tolerance. Never alter cached
            // feedback or apply read tolerance to command validation.
            if (raw > upper && raw <= upper + std::floor(std::abs(upper) / 10)) {
                return upper;
            }
            if (raw < lower && raw >= lower - std::floor(std::abs(lower) / 10)) {
                return lower;
            }
        }
        return raw;
    }

    std::optional<std::vector<std::vector<int>>> tactile_layout(std::string_view model, std::string_view sensor,
                                                                unsigned rows, unsigned columns, unsigned maximum_rows,
                                                                unsigned maximum_columns, bool rectangular,
                                                                const std::map<std::string, unsigned> &counts) {
        unsigned points = 0;
        for (auto field : {"fn", "ft", "fd", "px", "xyz", "x", "y", "z"}) {
            const auto it = counts.find(field);
            if (it == counts.end() || it->second <= 1) {
                continue;
            }
            if (points && points != it->second) {
                return {};
            }
            points = it->second;
        }
        if (sensor == "TSSP_YC" && points == 19) {
            return std::vector<std::vector<int>>{{0, 0, 1, 0, 1, 0, 0},
                                                 {0, 1, 0, 1, 0, 1, 0},
                                                 {0, 0, 1, 0, 1, 0, 0},
                                                 {1, 1, 1, 0, 1, 1, 1},
                                                 {1, 1, 1, 0, 1, 1, 1}};
        }
        const uint64_t size = uint64_t(rows) * columns;
        const auto fn = counts.find("fn");
        // O6 and O6B HWK pads can report a complete Fn grid with rectangle_fill unset.
        const bool full = (model == "O6" || model == "O6B") && sensor == "TSSP_HWK" && rows == maximum_rows &&
                          columns == maximum_columns && fn != counts.end() && fn->second == size;
        if (!size || !(rectangular || full)) {
            return {};
        }
        if (size == 1) {
            if (points ||
                std::none_of(counts.begin(), counts.end(), [](const auto &entry) { return entry.second == 1; })) {
                return {};
            }
        } else if (size != points) {
            return {};
        }
        return std::vector<std::vector<int>>(rows, std::vector<int>(columns, 1));
    }
} // namespace linkerbot::hand
