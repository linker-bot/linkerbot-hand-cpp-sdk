#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

#include <linkerbot/hand/api/readings.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/errors.hpp>

namespace linkerbot::hand {
    // Multiple public fields may share one physical read. Preserve the
    // caller's units (fractional Hz in the SDK, milliseconds for C++ plans).
    template <typename Channel, typename Rate, typename Faster>
    void merge_force_query(std::map<Channel, Rate> &queries, Channel channel, Rate rate, Faster faster) {
        auto [it, added] = queries.try_emplace(channel, rate);
        if (!added && faster(rate, it->second)) {
            it->second = rate;
        }
    }

    // name, physical channel, supported (unknown until discovery), firmware
    // rejection, part of automatic force polling, explicit Hz.
    using ForceRateRequest = std::tuple<std::string, std::string, std::optional<bool>, bool, bool, double>;
    struct ForceRates {
        std::map<std::string, double> fields;
        std::map<std::string, double> queries;
        std::string unsupported;
        bool firmware = false;
    };

    inline ForceRates resolve_force_rates(double automatic, const std::vector<ForceRateRequest> &fields, bool strict) {
        ForceRates result;
        bool available = false, firmware = false;
        for (const auto &[name, query, supported, rejected, selected, explicit_rate] : fields) {
            const bool allowed = supported.value_or(true);
            available |= selected && allowed;
            firmware |= selected && rejected;
            const auto hz = selected && allowed && automatic > explicit_rate ? automatic : explicit_rate;
            result.fields.emplace(name, hz);
            if (hz <= 0) {
                continue;
            }
            if (!allowed) {
                if (strict) {
                    result.unsupported = "force_" + name;
                    result.firmware = rejected;
                    return result;
                }
            } else if (!query.empty()) {
                merge_force_query(result.queries, query, hz, std::greater<>{});
            }
        }
        if (strict && automatic > 0 && !available) {
            result.unsupported = "force";
            result.firmware = firmware;
        }
        return result;
    }

    // Use the same conversion for direct C++ callers and the Python SDK.
    inline std::chrono::microseconds polling_interval_from_hz(double hz) {
        using namespace std::chrono;
        if (!std::isfinite(hz) || hz <= 0) {
            throw PollingPlanError("polling Hz must be finite and positive");
        }
        const auto seconds = duration<double>(1.0 / hz);
        if (seconds >= steady_clock::duration::max()) {
            throw PollingPlanError("polling Hz is not representable");
        }
        return std::max(microseconds{1}, ceil<microseconds>(seconds));
    }

    struct ForceFieldPolling {
        std::string field;
        std::chrono::microseconds interval{100000};
    };

    struct PollingChannel {
        TelemetrySemantic semantic = TelemetrySemantic::kAngles;
        std::chrono::microseconds interval{100000};
        // Used for angles by the explicit Python runtime policy only.
        AngleFeedbackPolicy angle_feedback = AngleFeedbackPolicy::kAdaptive;
        // Python-only field selection on kForce. Nonempty selections
        // use their own intervals, resolved into shared queries at the fastest
        // requested interval. Empty retains the existing query-channel API.
        std::vector<ForceFieldPolling> force_fields;
    };

    using PollingPlan = std::vector<PollingChannel>;

    using HandEventPayload =
        std::variant<AngleSample, MeasuredSpeedSample, ConfiguredSpeedSample, ConfiguredAccelerationSample,
                     CurrentSample, CurrentLimitSample, TorqueSample, TemperatureSample, ForceSample,
                     NormalForceResultantSample, FaultSample, VoltageSample, StallDetectionTimeSample,
                     StallThresholdSample, StallHoldCurrentSample, PositionKpSample, PositionKdSample, TorqueKdSample,
                     TorqueLimitSample, MotionTimeSample, LimitCompensationSample, ConfiguredAngleSample,
                     VoltageLimitSample, TemperatureLimitSample, ConfiguredTorqueSample, StallHoldTorqueSample>;

    struct HandEvent {
        TelemetrySemantic semantic = TelemetrySemantic::kAngles;
        HandEventPayload sample;
    };
} // namespace linkerbot::hand
