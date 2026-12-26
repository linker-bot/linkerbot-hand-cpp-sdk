#pragma once

#include "../../detail/checked_optional.hpp"
#include "../../detail/failure_kind.hpp"
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <linkerbot/hand/errors.hpp>
#include <linkerbot/transport/cancellation.hpp>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <thread>

namespace linkerbot::hand::unified_detail {
    // Coordinates device intents, not CAN sends. The Session remains the only
    // physical sender. Each caller owns its wait budget; leaving a wait never
    // cancels a transaction shared with another caller or a poller.
    template <typename Value> class ReadCoordinator {
    public:
        using Clock = std::chrono::steady_clock;
        explicit ReadCoordinator(size_t capacity)
            : capacity_(checked_capacity(capacity)),
              closed_error_(std::make_exception_ptr(ClosedError("read generation ended"))), worker_([this] { run(); }) {
        }
        ~ReadCoordinator() {
            invalidate();
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                stopping_ = true;
            }
            changed_.notify_all();
            worker_.join();
        }
        ReadCoordinator(const ReadCoordinator &) = delete;
        ReadCoordinator &operator=(const ReadCoordinator &) = delete;

        using Prepare = std::function<std::shared_ptr<void>(const std::function<bool()> &)>;
        using Execute = std::function<Value(const std::shared_ptr<void> &)>;
        Value read(unsigned key, Clock::time_point deadline, std::function<Value()> execute, bool polling = false) {
            return read_prepared(
                key, deadline, [execute = std::move(execute)](const std::shared_ptr<void> &) { return execute(); }, {},
                polling);
        }
        Value read_prepared(unsigned key, Clock::time_point deadline, Execute execute, Prepare prepare,
                            bool polling = false, transport::CancellationToken poll_cancel = {},
                            std::function<bool()> poll_demand = {}) {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!accepting_) {
                throw ClosedError("read generation ended");
            }
            if (Clock::now() >= deadline) {
                throw TimeoutError("active read deadline expired");
            }
            if (!polling && waiters_ == capacity_) {
                throw QueueFullError("active read waiter capacity is full");
            }
            if (polling && (poll_cancel.cancelled() || (poll_demand && !poll_demand()))) {
                throw ClosedError("poll demand ended before admission");
            }
            auto found = entries_.find(key);
            std::shared_ptr<Entry> entry;
            if (found == entries_.end()) {
                entry = std::make_shared<Entry>();
                entry->execute = std::move(execute);
                entry->prepare = std::move(prepare);
                entry->generation = generation_;
                // Install the queue first so allocation failure cannot leave an
                // entry that no worker can ever claim.
                queue_.push_back({key, entry});
                try {
                    entries_.emplace(key, entry);
                } catch (...) {
                    queue_.pop_back();
                    throw;
                }
            } else {
                entry = found->second;
            }
            const auto generation = generation_;
            if (!polling) {
                ++waiters_;
                ++entry->waiters;
                entry->last_waiter_deadline = std::max(entry->last_waiter_deadline, deadline);
            } else {
                entry->requested_by_poll = true;
                entry->poll_cancel = std::move(poll_cancel);
                entry->poll_demand = std::move(poll_demand);
            }
            changed_.notify_all();
            bool completed = true;
            if (deadline == Clock::time_point::max()) {
                changed_.wait(lock, [&] { return entry->done || (polling && !entry->requested_by_poll); });
            } else {
                completed = changed_.wait_until(lock, deadline,
                                                [&] { return entry->done || (polling && !entry->requested_by_poll); });
            }
            if (!polling) {
                if (generation == generation_) {
                    --waiters_;
                }
                --entry->waiters;
            }
            if (!entry->done && !entry->claimed && !demand_locked(*entry)) {
                if (const auto it = entries_.find(key); it != entries_.end() && it->second == entry) {
                    entries_.erase(it);
                }
                for (auto it = queue_.begin(); it != queue_.end(); ++it) {
                    if (it->second == entry) {
                        queue_.erase(it);
                        break;
                    }
                }
            }
            if (polling && !entry->done && !entry->requested_by_poll) {
                throw ClosedError("poll demand stopped");
            }
            if (!completed || entry->completed_at >= deadline) {
                throw TimeoutError("active read did not complete before its deadline");
            }
            if (entry->error) {
                rethrow_error(entry->error);
            }
            if (!entry->value) {
                throw InternalError("read completed without a value");
            }
            return ::linkerbot::hand::detail::checked_value(entry->value, "read completed without a value");
        }
        // Only the coordinator worker may service queued reads reentrantly, while
        // retaining its outer device lease. No extra worker or send queue exists.
        void request_poll(unsigned key, Execute execute, std::function<bool()> demand, Prepare prepare = {}) {
            const std::lock_guard<std::mutex> lock(mutex_);
            if (!accepting_ || !demand()) {
                return;
            }
            auto found = entries_.find(key);
            if (found == entries_.end()) {
                auto entry = std::make_shared<Entry>();
                entry->execute = std::move(execute);
                entry->prepare = std::move(prepare);
                entry->generation = generation_;
                queue_.push_back({key, entry});
                try {
                    found = entries_.emplace(key, entry).first;
                } catch (...) {
                    queue_.pop_back();
                    throw;
                }
            }
            found->second->requested_by_poll = true;
            found->second->poll_demand = std::move(demand);
            found->second->poll_cancel = {};
            changed_.notify_all();
        }
        bool has_pending_poll(unsigned key) {
            const std::lock_guard<std::mutex> lock(mutex_);
            const auto found = entries_.find(key);
            return found != entries_.end() && !found->second->claimed && found->second->requested_by_poll &&
                   !found->second->poll_cancel.cancelled() &&
                   (!found->second->poll_demand || found->second->poll_demand());
        }
        void cancel_pending_poll(unsigned key) {
            const std::lock_guard<std::mutex> lock(mutex_);
            const auto found = entries_.find(key);
            if (found != entries_.end() && !found->second->claimed) {
                // Active readers remain attached even when feedback satisfies a poll.
                found->second->requested_by_poll = false;
                changed_.notify_all();
            }
        }
        bool has_pending(unsigned key) {
            const std::lock_guard<std::mutex> lock(mutex_);
            const auto found = entries_.find(key);
            return found != entries_.end() && !found->second->claimed && demand_locked(*found->second);
        }
        bool serve_pending(unsigned key, const std::shared_ptr<void> &lane) {
            std::unique_lock<std::mutex> lock(mutex_);
            const auto found = entries_.find(key);
            if (found == entries_.end() || found->second->claimed || !demand_locked(*found->second)) {
                return false;
            }
            auto entry = found->second;
            entry->claimed = true;
            const auto previous_poll = current_poll_;
            const auto previous_active_poll = active_poll_;
            current_poll_ = entry->requested_by_poll && !entry->poll_cancel.cancelled() &&
                            (!entry->poll_demand || entry->poll_demand());
            active_poll_ = active_poll_ || current_poll_;
            for (auto it = queue_.begin(); it != queue_.end(); ++it) {
                if (it->second == entry) {
                    queue_.erase(it);
                    break;
                }
            }
            lock.unlock();
            std::optional<Value> value;
            std::exception_ptr error;
            try {
                value.emplace(entry->execute(lane));
            } catch (...) {
                error = std::current_exception();
            }
            lock.lock();
            if (!entry->done) {
                try {
                    entry->value = std::move(value);
                    entry->error = error;
                } catch (...) {
                    entry->error = std::current_exception();
                }
                entry->completed_at = Clock::now();
                entry->done = true;
            }
            if (const auto it = entries_.find(key); it != entries_.end() && it->second == entry) {
                entries_.erase(it);
            }
            current_poll_ = previous_poll;
            active_poll_ = previous_active_poll;
            changed_.notify_all();
            lock.unlock();
            ::linkerbot::hand::detail::rethrow_nested_connection_failure(error);
            return true;
        }
        // Must precede runtime cancellation/draining. No late result can complete
        // a waiter from an invalidated generation.
        void invalidate() {
            const auto error = closed_error_;
            const std::lock_guard<std::mutex> lock(mutex_);
            accepting_ = false;
            ++generation_;
            waiters_ = 0;
            for (auto &[key, entry] : entries_) {
                (void)key;
                entry->error = error;
                entry->completed_at = Clock::now();
                entry->done = true;
            }
            entries_.clear();
            queue_.clear();
            changed_.notify_all();
        }
        // Stop poll observers without cancelling shared transactions or active readers.
        void cancel_polls() {
            const std::lock_guard<std::mutex> lock(mutex_);
            for (auto &[key, entry] : entries_) {
                (void)key;
                entry->requested_by_poll = false;
            }
            changed_.notify_all();
        }
        bool wait_polls_idle(Clock::time_point deadline) {
            std::unique_lock<std::mutex> lock(mutex_);
            return changed_.wait_until(lock, deadline, [&] { return !active_poll_; });
        }
        bool claimed_by_poll() {
            const std::lock_guard<std::mutex> lock(mutex_);
            return current_poll_;
        }
        size_t waiter_count() {
            const std::lock_guard<std::mutex> lock(mutex_);
            return waiters_;
        }
        void drain() {
            std::unique_lock<std::mutex> lock(mutex_);
            changed_.wait(lock, [&] { return !active_; });
        }
        void activate() {
            const std::lock_guard<std::mutex> lock(mutex_);
            if (active_ || !entries_.empty()) {
                throw LifecycleError("cannot activate undrained reads");
            }
            accepting_ = true;
        }

    private:
        [[noreturn]] static void rethrow_error(const std::exception_ptr &error) {
            // Public error normalization enriches context. Each reader needs
            // its own exception object, including across invalidated generations.
            try {
                std::rethrow_exception(error);
            }
#define LINKERBOT_COPY_READ_ERROR(Type)                                                                                \
    catch (const Type &failure) {                                                                                      \
        throw Type(failure);                                                                                           \
    }
            LINKERBOT_COPY_READ_ERROR(ResponseTimeoutError)
            LINKERBOT_COPY_READ_ERROR(IdentityProtocolError)
            LINKERBOT_COPY_READ_ERROR(ProtocolError)
            LINKERBOT_COPY_READ_ERROR(ClosedError)
            LINKERBOT_COPY_READ_ERROR(TimeoutError)
            LINKERBOT_COPY_READ_ERROR(TransportError)
            LINKERBOT_COPY_READ_ERROR(DeviceNotReadyError)
            LINKERBOT_COPY_READ_ERROR(IdentityMismatchError)
            LINKERBOT_COPY_READ_ERROR(UnsupportedOperationError)
            LINKERBOT_COPY_READ_ERROR(UnsupportedFirmwareError)
            LINKERBOT_COPY_READ_ERROR(ValidationError)
            LINKERBOT_COPY_READ_ERROR(QueueFullError)
            LINKERBOT_COPY_READ_ERROR(DeviceFaultError)
            LINKERBOT_COPY_READ_ERROR(InternalError)
            LINKERBOT_COPY_READ_ERROR(HandError)
#undef LINKERBOT_COPY_READ_ERROR
        }
        static size_t checked_capacity(size_t capacity) {
            if (capacity == 0) {
                throw ValidationError("read waiter capacity must be positive");
            }
            return capacity;
        }
        struct Entry {
            Execute execute;
            Prepare prepare;
            transport::CancellationToken poll_cancel;
            std::function<bool()> poll_demand;
            bool requested_by_poll = false;
            uint64_t generation = 0;
            std::optional<Value> value;
            std::exception_ptr error;
            Clock::time_point completed_at{};
            bool done = false;
            bool claimed = false;
            size_t waiters = 0;
            Clock::time_point last_waiter_deadline = Clock::time_point::min();
        };
        bool demand_locked(const Entry &entry) const {
            return accepting_ && !entry.done && entry.generation == generation_ &&
                   (entry.claimed || (entry.waiters != 0 && Clock::now() < entry.last_waiter_deadline) ||
                    (entry.requested_by_poll && !entry.poll_cancel.cancelled() &&
                     (!entry.poll_demand || entry.poll_demand())));
        }
        bool demand_or_retire_locked(unsigned key, const std::shared_ptr<Entry> &entry) {
            if (demand_locked(*entry)) {
                return true;
            }
            // The worker has already dequeued this entry. Remove its lookup
            // before reporting rejection, so new readers cannot join it while
            // the gate unwinds and publishes the rejected poll's error.
            if (const auto it = entries_.find(key); it != entries_.end() && it->second == entry) {
                entries_.erase(it);
            }
            return false;
        }
        void run() {
            std::unique_lock<std::mutex> lock(mutex_);
            while (!stopping_) {
                changed_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
                if (stopping_) {
                    break;
                }
                auto queued = std::move(queue_.front());
                const auto key = queued.first;
                auto entry = std::move(queued.second);
                queue_.pop_front();
                active_ = true;
                lock.unlock();
                std::optional<Value> value;
                std::exception_ptr error;
                std::shared_ptr<void> lease;
                try {
                    const auto demand = [this, key, entry] {
                        const std::lock_guard<std::mutex> guard(mutex_);
                        return demand_or_retire_locked(key, entry);
                    };
                    if (entry->prepare) {
                        lease = entry->prepare(demand);
                    }
                    {
                        const std::lock_guard<std::mutex> guard(mutex_);
                        if (!demand_or_retire_locked(key, entry)) {
                            throw ClosedError("unclaimed read no longer has a reader or poll demand");
                        }
                        active_poll_ = entry->requested_by_poll && !entry->poll_cancel.cancelled() &&
                                       (!entry->poll_demand || entry->poll_demand());
                        current_poll_ = active_poll_;
                        entry->claimed = true;
                    }
                    value.emplace(entry->execute(lease));
                } catch (...) {
                    error = std::current_exception();
                }
                // Gate validity checks acquire mutex_. Release the gate outside
                // it so completion cannot invert that lock order.
                lease.reset();
                lock.lock();
                if (!entry->done) {
                    try {
                        entry->value = std::move(value);
                        entry->error = error;
                    } catch (...) {
                        entry->error = std::current_exception();
                    }
                    entry->completed_at = Clock::now();
                    entry->done = true;
                }
                if (const auto it = entries_.find(key); it != entries_.end() && it->second == entry) {
                    entries_.erase(it);
                }
                active_ = false;
                active_poll_ = false;
                current_poll_ = false;
                changed_.notify_all();
            }
        }
        const size_t capacity_;
        const std::exception_ptr closed_error_;
        std::mutex mutex_;
        std::condition_variable changed_;
        std::map<unsigned, std::shared_ptr<Entry>> entries_;
        std::deque<std::pair<unsigned, std::shared_ptr<Entry>>> queue_;
        size_t waiters_ = 0;
        uint64_t generation_ = 0;
        bool accepting_ = true;
        bool active_ = false;
        bool active_poll_ = false;
        bool current_poll_ = false;
        bool stopping_ = false;
        std::thread worker_;
    };
}
