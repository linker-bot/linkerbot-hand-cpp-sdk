#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

namespace linkerbot::hand::runtime {
    // A startup stage includes the endpoint's mandatory quiet intervals.
    inline double stage_budget(double response, size_t frames, double interval, double before, double after,
                               double late_guard) {
        return response + static_cast<double>(frames ? frames - 1 : 0) * interval + before + after + late_guard;
    }

    inline constexpr size_t kStageHistoryCapacity = 64;
    inline double stage_estimate(double previous, double duration) { return previous * 0.75 + duration * 0.25; }

    // Explicit and automatic recovery may share one attempt. Preparing a
    // channel consumes the same monotonic budget as rebuilding its baseline.
    // No device operation is initiated here; the route owner holds its lock.
    struct RecoveryWindow {
        explicit RecoveryWindow(double initial, bool automatic = true)
            : initial(initial), delay(initial), automatic(automatic) {}
        const double initial;
        double delay;
        const bool automatic;
        std::optional<double> deadline, due;
        bool running = false;

        double begin(double now, double timeout, bool prepare) {
            if (!deadline || prepare) {
                deadline = now + timeout;
            }
            running = true;
            due.reset();
            return *deadline;
        }

        void prepared(double now, bool success) {
            running = false;
            if (success) {
                due = now;
            } else {
                deadline.reset();
                due.reset();
            }
        }

        void schedule(double now) { due = now + delay; }

        bool disconnected(double now, bool identity_mismatch) {
            if (!automatic || identity_mismatch) {
                due.reset();
                return false;
            }
            if (!running) {
                schedule(now);
            }
            return true;
        }

        std::optional<double> next_attempt() const { return automatic && !running ? due : std::nullopt; }

        bool ready(double now) const {
            auto next = next_attempt();
            return next && now >= *next;
        }

        void finish(double now, bool success, bool retryable, double maximum) {
            running = false;
            deadline.reset();
            due.reset();
            if (success) {
                delay = initial;
            } else if (automatic && retryable) {
                delay = std::min(maximum, std::max(initial, delay * 2));
                schedule(now);
            }
        }

        static std::optional<double> retry_quiet(size_t attempt, const size_t limit, double retry_delay,
                                                 double response_timeout, double late_guard) {
            if (attempt >= limit) {
                return std::nullopt;
            }
            return std::max({retry_delay, response_timeout, late_guard});
        }
    };

    // Caller owns synchronization and the clock. Native devices use steady_clock;
    // injected transports can also supply monotonic seconds and a wake event.
    template <class Time> struct DispatchFence {
        Time not_before{};
        using Duration = decltype(std::declval<Time>() - std::declval<Time>());

        void reserve(Time until) { not_before = std::max(not_before, until); }

        // No value means the caller budget expired, zero means dispatch now.
        std::optional<Duration> wait(Time now, const Time earliest, std::optional<Time> deadline,
                                     bool settle = true) const {
            if (deadline && now >= *deadline) {
                return std::nullopt;
            }
            auto ready = settle ? std::max(not_before, earliest) : earliest;
            if (deadline) {
                ready = std::min(ready, *deadline);
            }
            return ready > now ? ready - now : Duration{};
        }
    };

    template <class Time> struct ResponseWindow {
        std::optional<Time> claimed_at;
        std::optional<uint64_t> claimed_order;
        Time deadline;

        static bool after_claim(Time received, std::optional<uint64_t> order, std::optional<Time> claim,
                                std::optional<uint64_t> claim_order) {
            if (order && claim_order) {
                return *order > *claim_order;
            }
            return claim && received >= *claim;
        }

        // An actor waking late must drain timestamped replies already queued
        // within the window. Empty means timeout; false means pre-claim report.
        std::optional<bool> admit(Time now, std::optional<Time> received, std::optional<uint64_t> order) const {
            if (received.value_or(now) >= deadline) {
                return std::nullopt;
            }
            return !received || after_claim(*received, order, claimed_at, claimed_order);
        }
    };
} // namespace linkerbot::hand::runtime
