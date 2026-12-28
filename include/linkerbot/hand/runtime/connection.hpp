#pragma once

#include <cstdint>
#include <vector>

#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/errors.hpp>

namespace linkerbot::hand::runtime {
    // Caller selects HOP after profile negotiation; e.g. an L6 Classic and
    // an L6 HOP do not expose the same startup safety registers.
    [[nodiscard]] inline std::vector<TelemetrySemantic> baseline_semantics(Model model, bool hop = false,
                                                                           bool thresholds = true) {
        using Semantic = TelemetrySemantic;
        if (model == Model::kO30 || model == Model::kO6B || (hop && model != Model::kUnknown)) {
            std::vector<Semantic> result{Semantic::kAngles, Semantic::kFaults, Semantic::kStallDetectionTimes};
            if (thresholds && model != Model::kO30) {
                result.push_back(Semantic::kStallThresholds);
            }
            result.push_back(Semantic::kStallHoldCurrents);
            return result;
        }
        switch (model) {
        case Model::kL6:
            return {Semantic::kAngles, Semantic::kFaults, Semantic::kCurrentLimits};
        case Model::kO6:
        case Model::kL20Lite:
        case Model::kL20:
        case Model::kA30:
            return {Semantic::kAngles, Semantic::kFaults, Semantic::kCurrents};
        case Model::kL30:
            return {Semantic::kAngles, Semantic::kFaults};
        case Model::kO30:
        case Model::kO6B:
        case Model::kUnknown:
            break;
        }
        throw ValidationError("cannot build an initialization baseline for an unknown model",
                              {"open", model_spelling(model)});
    }

    // The route owner serializes transitions together with snapshot publication.
    // Draining keeps the current generation readable while blocking new work.
    class ConnectionAdmission {
        enum class Phase { kInactive, kReady, kDraining, kClosing };
        Phase phase_ = Phase::kInactive;
        uint64_t generation_ = 0;

    public:
        bool closing() const noexcept { return phase_ == Phase::kClosing; }
        bool ready() const noexcept { return phase_ == Phase::kReady || phase_ == Phase::kDraining; }
        bool admitting() const noexcept { return phase_ == Phase::kReady; }
        uint64_t generation() const noexcept { return generation_; }
        bool active(uint64_t generation) const noexcept { return ready() && generation_ == generation; }

        void begin_open() noexcept {
            if (closing()) {
                phase_ = Phase::kInactive;
            }
        }
        void begin_close() noexcept { phase_ = Phase::kClosing; }
        void stop_admission() noexcept {
            if (admitting()) {
                phase_ = Phase::kDraining;
            }
        }
        void invalidate() noexcept {
            if (!closing()) {
                phase_ = Phase::kInactive;
            }
        }
        uint64_t next_generation() const noexcept { return generation_ + 1; }
        bool commit() noexcept {
            if (closing()) {
                return false;
            }
            ++generation_;
            phase_ = Phase::kReady;
            return true;
        }
    };
} // namespace linkerbot::hand::runtime
