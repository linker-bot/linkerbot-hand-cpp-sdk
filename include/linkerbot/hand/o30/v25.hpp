#pragma once
#include <array>
#include <cmath>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/o30/transaction.hpp>
#include <linkerbot/hand/protocol/hop_objects.hpp>
namespace linkerbot::hand::o30::v25 {
    inline constexpr auto &kSlots = kJointSlots;
    inline constexpr uint8_t kWireSize = static_cast<uint8_t>(kSlotCount);
    inline constexpr uint8_t kMiMotionTime = 0x08;
    inline std::vector<uint8_t> encode(const std::vector<double> &values) {
        if (values.size() != kSlots.size()) {
            throw ValidationError("O30 V25 requires twenty values");
        }
        std::vector<uint8_t> wire(kWireSize);
        for (size_t i = 0; i < values.size(); ++i) {
            if (!std::isfinite(values[i]) || std::trunc(values[i]) != values[i] || values[i] < 0 || values[i] > 255) {
                throw ValidationError("O30 V25 values must be integer bytes");
            }
            wire[kSlots[i]] = static_cast<uint8_t>(values[i]);
        }
        return wire;
    }
    inline std::vector<double> decode(const std::vector<uint8_t> &wire) {
        if (wire.size() != kWireSize) {
            throw ProtocolError("O30 V25 response must contain 25 bytes");
        }
        std::vector<double> values;
        values.reserve(kSlots.size());
        for (const auto slot : kSlots) {
            values.push_back(wire[slot]);
        }
        return values;
    }
    struct Object {
        uint8_t mi;
        bool rts = false;
    };
    inline constexpr std::pair<const char *, CommandSemantic> kCommands[]{
        {"angles", CommandSemantic::kAngles},
        {"speeds", CommandSemantic::kSpeeds},
        {"current_limits", CommandSemantic::kCurrentLimits},
        {"stall_detection_times", CommandSemantic::kStallDetectionTimes},
        {"stall_thresholds", CommandSemantic::kStallThresholds},
        {"stall_hold_currents", CommandSemantic::kStallHoldCurrents},
    };
    inline Object object(CommandSemantic semantic) {
        switch (semantic) {
        case CommandSemantic::kAngles:
            return {protocol::kMiPosition};
        case CommandSemantic::kSpeeds:
            return {protocol::kMiSpeed};
        case CommandSemantic::kCurrentLimits:
            return {protocol::kMiCurrent, true};
        case CommandSemantic::kStallDetectionTimes:
            return {protocol::kMiStallTime};
        case CommandSemantic::kStallThresholds:
            return {protocol::kMiStallThreshold};
        case CommandSemantic::kStallHoldCurrents:
            return {protocol::kMiStallHoldCurrent};
        }
        throw UnsupportedOperationError("unsupported O30 V25 command");
    }

    inline constexpr std::pair<const char *, TelemetrySemantic> kTelemetry[]{
        {"angles", TelemetrySemantic::kAngles},
        {"measured_speeds", TelemetrySemantic::kMeasuredSpeeds},
        {"configured_speeds", TelemetrySemantic::kConfiguredSpeeds},
        {"currents", TelemetrySemantic::kCurrents},
        {"current_limits", TelemetrySemantic::kCurrentLimits},
        {"temperatures", TelemetrySemantic::kTemperatures},
        {"faults", TelemetrySemantic::kFaults},
        {"stall_detection_times", TelemetrySemantic::kStallDetectionTimes},
        {"stall_thresholds", TelemetrySemantic::kStallThresholds},
        {"stall_hold_currents", TelemetrySemantic::kStallHoldCurrents},
    };
    inline Object object(TelemetrySemantic semantic) {
        switch (semantic) {
        case TelemetrySemantic::kAngles:
            return {protocol::kMiPosition};
        case TelemetrySemantic::kMeasuredSpeeds:
            return {protocol::kMiSpeed};
        case TelemetrySemantic::kConfiguredSpeeds:
            return {protocol::kMiSpeed, true};
        case TelemetrySemantic::kCurrents:
            return {protocol::kMiCurrent};
        case TelemetrySemantic::kCurrentLimits:
            return {protocol::kMiCurrent, true};
        case TelemetrySemantic::kTemperatures:
            return {protocol::kMiTemperature};
        case TelemetrySemantic::kFaults:
            return {protocol::kMiFaultV004};
        case TelemetrySemantic::kStallDetectionTimes:
            return {protocol::kMiStallTime, true};
        case TelemetrySemantic::kStallThresholds:
            return {protocol::kMiStallThreshold, true};
        case TelemetrySemantic::kStallHoldCurrents:
            return {protocol::kMiStallHoldCurrent, true};
        }
        throw UnsupportedOperationError("unsupported O30 V25 telemetry");
    }

    inline std::string domain(Object object) {
        return "v25/" + std::to_string(object.mi) + (object.rts ? "/set" : "/actual");
    }
    inline hand::protocol::TransactionPlan range_transaction(uint32_t id, Object object, uint8_t si, uint8_t size,
                                                             const std::vector<uint8_t> &payload, bool fd) {
        auto plan = fd ? protocol::transaction(id, object.mi, si, size, payload, object.rts)
                       : o6::hop::transaction(id, object.mi, si, size, payload, object.rts,
                                              payload.empty() ? "" : "v25.write", false);
        plan.domain = domain(object);
        plan.late_guard = std::chrono::milliseconds{10};
        plan.poison_on_timeout = false;
        plan.consume = [response_id = protocol::expected_response_id(id), fd,
                        range = hand::protocol::hop::ObjectRange(object.mi, si, size, object.rts)](
                           const can::Message &message) mutable {
            using Progress = hand::protocol::Progress;
            if (message.id != response_id || message.is_fd != fd || message.is_extended) {
                return Progress::unmatched();
            }
            if (message.dlc > (fd ? can::kMaxDataLen : 8)) {
                throw ProtocolError("invalid V25 frame length");
            }
            const auto frame = protocol::parse_frame(message.data.data(), message.dlc);
            if (frame.mi == protocol::kMiCommError) {
                if (frame.payload.size() != 1) {
                    throw ProtocolError("V25 communication error must contain one byte");
                }
                if (frame.payload.front() == 0) {
                    return Progress::unmatched();
                }
                throw protocol::ProtocolError("HOP communication error " + protocol::hex_byte(frame.payload.front()),
                                              frame.payload.front());
            }
            try {
                if (!range.offer_fragment(frame.mi, frame.rts, frame.si, frame.payload)) {
                    return Progress::unmatched();
                }
                return range.complete() ? Progress::complete(range.data()) : Progress::pending();
            } catch (const std::invalid_argument &error) {
                throw ProtocolError(error.what());
            }
        };
        return plan;
    }
    inline hand::protocol::TransactionPlan transaction(uint32_t id, Object object,
                                                       const std::vector<uint8_t> &payload = {}) {
        if (id > 0x3FE) {
            throw ValidationError("O30 V25 request ID must be 0..0x3FE");
        }
        if (!payload.empty() && payload.size() != kWireSize) {
            throw ValidationError("O30 V25 writes require 25 bytes");
        }
        return range_transaction(id, object, 0, kWireSize, payload, true);
    }
}
