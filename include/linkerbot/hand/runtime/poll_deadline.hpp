#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <type_traits>

namespace linkerbot::hand::runtime {
    // Count logical angle transactions, not frames. A queued or newly
    // dispatched command narrows a boundary to one command/query pair.
    inline constexpr unsigned kMaxInterstageAngleTransactions = 4;
    inline constexpr unsigned kMaxAngleReservationsPerRead = 2;

    template <class Dispatch, class Feedback, class Wait>
    bool interstage_angles(bool queued, bool allow_handoff, Dispatch dispatch, Feedback feedback, Wait wait) {
        constexpr unsigned pair_limit = 2;
        unsigned limit = queued ? pair_limit : kMaxInterstageAngleTransactions;
        unsigned dispatched = 0;
        bool handoff = false, reserved = false;
        while (dispatched < limit) {
            // No value: idle. Otherwise true for a command, false for a read.
            const std::optional<bool> command = dispatch();
            if (command) {
                ++dispatched;
                handoff = allow_handoff && *command && feedback();
                if (*command) {
                    limit = pair_limit;
                }
                continue;
            }
            if (dispatched && !handoff) {
                break;
            }
            // An ACK can wake a single-flight producer just after this check.
            // Count the one short wait even if that producer never submits.
            reserved |= handoff;
            if (!wait(handoff ? 0.00015 : 0.0)) {
                break;
            }
            handoff = false;
        }
        return reserved;
    }

    // Only reserve a query if an uninterrupted stage would skip a whole
    // period. Looking ahead must not move the actual automatic poll tick.
    inline std::optional<double> angle_poll_delay(double next, const double period, double now, const double duration) {
        const double delay = next - now;
        if (delay > 0 && duration >= delay + period) {
            return delay;
        }
        return std::nullopt;
    }

    // The native SDK uses steady_clock; Python callers can inject a virtual
    // clock in seconds. Both skip missed ticks instead of building a backlog.
    template <class Time, class Interval> uint64_t advance_poll(Time &deadline, Interval interval, Time now) {
        if (interval <= Interval{}) {
            throw std::invalid_argument("poll period must be positive");
        }
        uint64_t periods = 1;
        if (now > deadline) {
            auto elapsed = (now - deadline) / interval;
            if constexpr (std::is_floating_point_v<decltype(elapsed)>) {
                if (!std::isfinite(elapsed) || elapsed >= 0x1p64) {
                    throw std::overflow_error("invalid elapsed period count");
                }
            }
            periods += static_cast<uint64_t>(elapsed);
        }
        deadline += interval * periods;
        return periods;
    }

    // One channel, under the owning scheduler's lock. The actor supplies
    // monotonic seconds; no extra worker or wall-clock dependency.
    struct PollState {
        double rate, period, next, started, installed;
        uint64_t reads = 0, commands = 0, feedback = 0, missed = 0, timeouts = 0;
        unsigned failures = 0;
        bool paused = false;
        const bool feedback_only;

        PollState(double hz, const double now, bool command_only)
            : rate(hz), period(0), next(now), started(now), installed(now), feedback_only(command_only) {
            set_rate(hz);
            if (feedback_only) {
                next += period;
            }
        }
        void set_rate(double hz) {
            if (!std::isfinite(hz) || hz <= 0) {
                throw std::invalid_argument("invalid polling rate");
            }
            rate = hz;
            period = 1. / rate;
        }
        void reset() {
            paused = false;
            failures = 0;
        }
        void rearm(double now) {
            reset();
            next = now + period;
            installed = now;
        }
        bool advance(double now) {
            const auto count = advance_poll(next, period, now);
            missed += feedback_only ? count : count - 1;
            return !feedback_only;
        }
        uint64_t missed_before(double now) const {
            // An arrival on the deadline still satisfies that deadline.
            const auto ulp = std::nextafter(now, std::numeric_limits<double>::infinity()) - now;
            const auto periods = std::ceil(std::max(0., now - next - std::max(1e-12, ulp)) / period);
            if (periods >= 0x1p64) {
                throw std::overflow_error("invalid elapsed feedback periods");
            }
            return static_cast<uint64_t>(periods);
        }
        void complete(double now, bool polled) {
            ++reads;
            if (paused) {
                next = now + period;
            }
            reset();
            if (!feedback_only) {
                ++feedback;
                if (!polled) {
                    next = std::max(next, now + period);
                }
            }
        }
        bool command(double now, bool query_only) {
            ++commands;
            reset();
            if (query_only) {
                return false;
            }
            if (feedback_only) {
                missed += missed_before(now);
            }
            ++feedback;
            next = std::max(next, now + period);
            return true;
        }
        bool timeout(bool allow_pause) {
            ++timeouts;
            if (!allow_pause || paused || ++failures < 3) {
                return false;
            }
            paused = true;
            return true;
        }
    };

    template <class Time, class Order> struct DuePoll {
        Time limit, best{};
        Order order{};
        bool selected = false;

        bool consider(Time when, Order rank) {
            if (when > limit || (selected && (when > best || (when == best && rank >= order)))) {
                return false;
            }
            best = when;
            order = rank;
            selected = true;
            return true;
        }
    };
}
