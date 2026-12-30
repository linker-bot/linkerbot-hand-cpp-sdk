#include "../detail/checked_optional.hpp"
#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/runtime/transaction_window.hpp>

#include "detail/backend.hpp"
#include "detail/cached_snapshot.hpp"
#include "detail/command_scheduler.hpp"
#include "detail/common.hpp"
#include "detail/connection_initializer.hpp"
#include "detail/event_stream.hpp"
#include "detail/force.hpp"
#include "detail/freshness.hpp"
#include "detail/python_health.hpp"
#include "detail/python_polling.hpp"
#include "detail/runtime_access.hpp"
#include <linkerbot/transport/session.hpp>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <future>
#include <map>
#include <mutex>
#include <set>
#include <shared_mutex>
#include <string>
#include <thread>
#include <utility>
#include <variant>

#include <linkerbot/hand/conversion.hpp>
#include <linkerbot/hand/errors.hpp>

namespace linkerbot::hand {
    namespace {
        // Deferred destruction owns every resource until uninterruptible driver
        // calls return. No thread is detached and no worker borrows a dead facade.
        // Process teardown also drains this queue; it requires bounded drivers.
        class CleanupQueue {
        public:
            CleanupQueue() : worker_([this] { run(); }) {}
            ~CleanupQueue() {
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    changed_.wait(lock, [this] { return lifecycles_ == 0; });
                    stopping_ = true;
                }
                changed_.notify_all();
                worker_.join();
            }
            void add(std::function<void()> cleanup) {
                {
                    const std::lock_guard<std::mutex> lock(mutex_);
                    jobs_.push_back(std::move(cleanup));
                }
                changed_.notify_one();
            }
            void retain_lifecycle() {
                const std::lock_guard<std::mutex> lock(mutex_);
                ++lifecycles_;
            }
            void release_lifecycle() {
                {
                    const std::lock_guard<std::mutex> lock(mutex_);
                    --lifecycles_;
                }
                changed_.notify_all();
            }
            static CleanupQueue &instance() {
                static CleanupQueue queue;
                return queue;
            }

        private:
            void run() {
                std::unique_lock<std::mutex> lock(mutex_);
                for (;;) {
                    changed_.wait(lock, [this] { return stopping_ || !jobs_.empty(); });
                    if (jobs_.empty()) {
                        return;
                    }
                    auto job = std::move(jobs_.front());
                    jobs_.pop_front();
                    lock.unlock();
                    job();
                    lock.lock();
                }
            }
            std::mutex mutex_;
            std::condition_variable changed_;
            std::deque<std::function<void()>> jobs_;
            bool stopping_ = false;
            size_t lifecycles_ = 0;
            std::thread worker_;
        };
    }

    class HandDevice::Impl {
    public:
        enum class State : uint8_t {
            kClosed,
            kOpening,
            kReady,
            kClosing,
            kRecovering,
            kFaulted,
        };

        Impl(HandDeviceConfig config, TransportFactory transport_factory,
             std::shared_ptr<transport::Session> shared_session = {},
             std::optional<DeviceIdentity> expected_identity = {},
             std::shared_ptr<transport::DeviceSession> attached_device = {}, RebindSession rebind = {})
            : config_(std::move(config)), transport_factory_(std::move(transport_factory)),
              shared_session_(std::move(shared_session)), attached_device_(std::move(attached_device)),
              rebind_(std::move(rebind)), expected_identity_(std::move(expected_identity)) {
            unified_detail::resolve_defaults(config_);
            if (config_.rs485 && (transport_factory_ || shared_session_)) {
                throw ValidationError("RS485 requires a serial port or RTU session; CAN transports cannot be used");
            }
            unified_detail::validate_config(config_);
            declared_capabilities_ = declared_capabilities(config_);
            cached_snapshot_ = unified_detail::initial_cached_snapshot(declared_capabilities_);
            if (config_.runtime_behavior == RuntimeBehavior::kPython) {
                python_health_ = std::make_shared<unified_detail::PythonHealthMetrics>();
            }
            scheduler_ = std::make_unique<unified_detail::CommandScheduler>(
                config_.command_rate_hz, config_.discrete_queue_capacity, unified_detail::CommandScheduler::Now{},
                config_.runtime_behavior == RuntimeBehavior::kPython);
        }

        template <typename... Args> static std::shared_ptr<Impl> create(Args &&...args) {
            auto &cleanup = CleanupQueue::instance();
            return std::shared_ptr<Impl>(new Impl(std::forward<Args>(args)...), [&cleanup](Impl *owned) {
                bool defer = owned->state_.load(std::memory_order_acquire) != State::kClosed ||
                             (owned->lifecycle_worker_.joinable() &&
                              owned->lifecycle_worker_.get_id() == std::this_thread::get_id());
                try {
                    owned->assert_external_lifecycle();
                } catch (...) {
                    defer = true;
                }
                if (defer) {
                    cleanup.add([owned] { delete owned; });
                } else {
                    delete owned;
                }
            });
        }

        ~Impl() {
            stop_reconnect();
            // Always called by the external cleanup owner, including when the
            // last reference was released by a lifecycle worker or callback.
            if (lifecycle_worker_.joinable()) {
                lifecycle_worker_.join();
            }
            invalidate_commands("destruction");
            stop_stream();
            if (backend_) {
                try {
                    backend_->cancel_commands();
                    backend_->close();
                } catch (...) {
                    scheduler_.reset();
                    return;
                }
            }
            scheduler_.reset();
        }

        void stop_reconnect() {
            if (!reconnect_worker_.joinable()) {
                return;
            }
            {
                const std::lock_guard lock(mutex_);
                reconnect_stop_ = true;
            }
            reconnect_cv_.notify_all();
            reconnect_worker_.join();
        }

        void watch_connection(std::weak_ptr<Impl> weak) {
            using namespace std::chrono;
            const auto seconds = [](auto value) { return duration<double>(value).count(); };
            const auto now = [&] { return seconds(runtime::Clock::now().time_since_epoch()); };
            runtime::RecoveryWindow attempts(seconds(config_.reconnect_initial_delay));
            const auto tick = std::min(config_.reconnect_initial_delay, milliseconds{50});
            std::unique_lock lock(mutex_);
            while (!reconnect_stop_) {
                if (!attempts.due && reconnect_cv_.wait_for(lock, tick, [&] { return reconnect_stop_; })) {
                    break;
                }
                if (reconnect_blocked_ || !backend_ || (state_ != State::kReady && state_ != State::kFaulted)) {
                    attempts.finish(now(), true, false, 0);
                    continue;
                }
                auto backend = backend_;
                const auto generation = generation_.load();
                const bool faulted = state_ == State::kFaulted;
                lock.unlock();
                bool lost;
                try {
                    lost = faulted || backend->disconnected();
                } catch (...) {
                    // A failed status probe is not proof that the physical
                    // channel needs resetting. Leave manual recovery available.
                    lock.lock();
                    reconnect_blocked_ = true;
                    continue;
                }
                lock.lock();
                if (!lost || generation != generation_ || reconnect_stop_) {
                    attempts.finish(now(), true, false, 0);
                    continue;
                }
                if (!attempts.due) {
                    attempts.disconnected(now(), false);
                }
                const auto remaining = duration<double>(attempts.due.value_or(now()) - now());
                if (reconnect_cv_.wait_for(lock, remaining,
                                           [&] { return reconnect_stop_ || generation_ != generation; }) ||
                    reconnect_blocked_) {
                    attempts.finish(now(), true, false, 0);
                    continue;
                }
                lock.unlock();
                auto owner = weak.lock();
                if (!owner) {
                    return;
                }
                attempts.begin(now(), seconds(config_.recovery_timeout), false);
                try {
                    const auto deadline = runtime::deadline_after(config_.recovery_timeout);
                    lifecycle(
                        owner, "recover", [owner, deadline] { owner->recover_backend(deadline); }, deadline,
                        generation);
                    attempts.finish(now(), true, false, 0);
                } catch (const HandError &error) {
                    const auto code = error.code();
                    const bool transient = code == ErrorCode::kTransport || code == ErrorCode::kTimeout ||
                                           code == ErrorCode::kClosed || code == ErrorCode::kDeviceNotReady ||
                                           code == ErrorCode::kQueueFull;
                    if (!transient) {
                        const std::lock_guard guard(mutex_);
                        if (generation_ <= generation + 1) {
                            reconnect_blocked_ = true;
                        }
                    }
                    attempts.finish(now(), false, transient, seconds(config_.reconnect_max_delay));
                } catch (...) {
                    // Never reset a shared channel in a loop on an internal error.
                    const std::lock_guard guard(mutex_);
                    reconnect_blocked_ = true;
                    attempts.finish(now(), false, false, 0);
                }
                owner.reset();
                lock.lock();
            }
        }

        void close_backend();
        void recover_backend(runtime::Deadline preparation_deadline = runtime::Deadline::max());
        [[nodiscard]] HandSnapshot snapshot(bool include_feedback = true);

        void retain_snapshot() noexcept {
            try {
                if (open_.load(std::memory_order_acquire)) {
                    (void)snapshot();
                }
            } catch (...) {
                // A concurrent transition or allocation failure must not prevent
                // admission shutdown. Existing evidence is still invalidated.
                const std::lock_guard<std::mutex> lock(mutex_);
                invalidate_cache_locked();
            }
        }

        void invalidate_cache_locked() {
            if (cache_valid_) {
                unified_detail::invalidate_cached_snapshot(cached_snapshot_,
                                                           config_.runtime_behavior == RuntimeBehavior::kPython);
                cached_snapshot_.captured_at = std::chrono::steady_clock::now();
                cached_snapshot_.snapshot_sequence = ++cache_revision_;
                cache_valid_ = false;
            }
        }

        void request_close(bool capture_cache = true) {
            if (capture_cache) {
                retain_snapshot();
            }
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                if (state_ == State::kClosed && !backend_) {
                    return;
                }
                reconnect_stop_ = true;
                reconnect_cv_.notify_all();
                if (rtu_recovery_cancel_) {
                    rtu_recovery_cancel_->cancel();
                }
                invalidate_commands("close");
                ++generation_;
                state_.store(State::kClosing, std::memory_order_release);
                open_.store(false, std::memory_order_release);
            }
            snapshot_cv_.notify_all();
        }

        [[noreturn]] void shutdown_expired(const char *operation) {
            ErrorContext context;
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                context = {operation, unified_detail::model_name(config_.model), {}, generation_};
                if (state_ != State::kClosed) {
                    if (rtu_recovery_cancel_) {
                        rtu_recovery_cancel_->cancel();
                    }
                    invalidate_commands(operation);
                    ++generation_;
                    state_.store(State::kFaulted, std::memory_order_release);
                    open_.store(false, std::memory_order_release);
                }
            }
            snapshot_cv_.notify_all();
            throw TimeoutError("lifecycle shutdown budget expired; resources retained until driver/callback returns",
                               context);
        }

        void lifecycle(const std::shared_ptr<Impl> &owner, const char *operation, const std::function<void()> &action,
                       runtime::Deadline deadline, std::optional<uint64_t> retry_generation = {},
                       std::unique_lock<std::timed_mutex> lock = {}) {
            const bool independent =
                config_.runtime_behavior == RuntimeBehavior::kPython && std::string_view(operation) == "recover";
            const auto expired = [&](bool started = false) {
                if (independent) {
                    throw TimeoutError(started ? "caller recovery wait expired; recovery continues"
                                               : "caller recovery wait expired before recovery was admitted");
                }
                shutdown_expired(operation);
            };
            if (!lock.owns_lock()) {
                lock = std::unique_lock<std::timed_mutex>(lifecycle_mutex_, std::defer_lock);
            }
            if (retry_generation) {
                // A close holds this lock until its worker has joined the
                // monitor. Never wait behind it or repeat a manual recovery.
                if (!lock.try_lock() || generation_ != *retry_generation) {
                    return;
                }
            } else if (!lock.owns_lock() && !lock.try_lock_until(deadline)) {
                expired();
            }
            if (lifecycle_result_.valid()) {
                if (independent && lifecycle_is_recovery_ &&
                    lifecycle_result_.wait_for(std::chrono::milliseconds{0}) != std::future_status::ready) {
                    const auto shared = lifecycle_result_;
                    lock.unlock();
                    if (shared.wait_until(deadline) != std::future_status::ready) {
                        expired(true);
                    }
                    shared.get();
                    return;
                }
                if (lifecycle_result_.wait_until(deadline) != std::future_status::ready) {
                    expired();
                }
                lifecycle_worker_.join();
                // A subsequent close cleans up even when the previous recovery
                // failed. The original caller already received that failure.
                lifecycle_result_ = {};
            }
            if (std::string_view(operation) == "close") {
                const std::lock_guard<std::mutex> state(mutex_);
                if (state_ == State::kClosed && !backend_) {
                    return;
                }
            }
            if (independent && runtime::Clock::now() >= deadline) {
                expired();
            }
            lifecycle_is_recovery_ = std::string_view(operation) == "recover";
            auto result = std::make_shared<std::promise<void>>();
            lifecycle_result_ = result->get_future().share();
            auto &cleanup = CleanupQueue::instance();
            cleanup.retain_lifecycle();
            try {
                lifecycle_worker_ = std::thread([retained = owner, work = action, result, &cleanup]() mutable {
                    try {
                        work();
                        result->set_value();
                    } catch (...) {
                        result->set_exception(std::current_exception());
                    }
                    // Queue any last-owner deletion before allowing process
                    // teardown to stop the cleanup executor.
                    work = {};
                    retained.reset();
                    cleanup.release_lifecycle();
                });
            } catch (...) {
                cleanup.release_lifecycle();
                lifecycle_result_ = {};
                throw;
            }
            if (independent) {
                const auto shared = lifecycle_result_;
                lock.unlock();
                if (shared.wait_until(deadline) != std::future_status::ready) {
                    expired(true);
                }
                shared.get();
                return;
            }
            if (lifecycle_result_.wait_until(deadline) != std::future_status::ready) {
                expired();
            }
            lifecycle_worker_.join();
            auto completed = std::move(lifecycle_result_);
            lifecycle_result_ = {};
            completed.get();
        }

        [[nodiscard]] std::unique_ptr<unified_detail::DeviceBackend> create_backend() {
            RebindSession rebind;
            if (rebind_) {
                rebind = [this](const auto &old, uint64_t generation, runtime::Deadline deadline) {
                    auto next = rebind_(old, generation, std::min(deadline, rebind_deadline_));
                    if (next && next->channel_session() == shared_session_) {
                        attached_device_ = next;
                    }
                    return next;
                };
            }
            unified_detail::RuntimeAccess::AttachedSessionScope scope(attached_device_, rebind);
            if (python_health_) {
                auto backend = unified_detail::make_backend_with_python_health(config_, transport_factory_,
                                                                               shared_session_, python_health_);
                backend->set_angle_dispatch(
                    [this] { return scheduler_->pending_angle_at(); },
                    [this](const std::shared_ptr<void> &lane) { return scheduler_->run_angle(lane); });
                return backend;
            }
            return unified_detail::make_backend(config_, transport_factory_, shared_session_);
        }

        void ensure_ready(const char *operation) const {
            if (!open_.load(std::memory_order_acquire)) {
                throw DeviceNotReadyError(std::string("HandDevice must be ready before ") + operation,
                                          {operation, unified_detail::model_name(config_.model)});
            }
        }

        [[nodiscard]] unified_detail::DeviceBackend &require_ready(const char *operation) const {
            ensure_ready(operation);
            if (!backend_ || state_.load(std::memory_order_acquire) != State::kReady || !identity_ ||
                !verified_capabilities_) {
                throw DeviceNotReadyError(std::string("HandDevice must be ready before ") + operation,
                                          {operation, unified_detail::model_name(config_.model)});
            }
            return *backend_;
        }

        struct IoContext {
            std::shared_ptr<unified_detail::DeviceBackend> backend;
            uint64_t generation;
        };

        struct ExecutionContext : IoContext {
            DeviceCapabilities capabilities;
        };

        [[nodiscard]] IoContext capture_io(const char *operation) const {
            const std::lock_guard<std::mutex> lock(mutex_);
            static_cast<void>(require_ready(operation));
            return {backend_, generation_};
        }

        [[nodiscard]] ExecutionContext capture(const char *operation,
                                               std::optional<uint64_t> expected_generation = {}) const {
            const std::lock_guard<std::mutex> lock(mutex_);
            static_cast<void>(require_ready(operation));
            if (expected_generation && *expected_generation != cache_generation_) {
                throw DeviceNotReadyError("command belongs to a previous hand connection");
            }
            return {{backend_, generation_}, capabilities_unlocked()};
        }

        // Call with mutex_ held. A context owns its backend even after close
        // releases it; the epoch also rejects contexts from close/reopen.
        void check_context(const IoContext &context, const char *operation) const {
            if (context.generation != generation_ || context.backend != backend_ ||
                state_.load(std::memory_order_acquire) != State::kReady) {
                throw DeviceNotReadyError("HandDevice execution context is no longer ready",
                                          {operation, unified_detail::model_name(config_.model)});
            }
        }

        [[nodiscard]] std::shared_lock<std::shared_timed_mutex>
        begin_io(const IoContext &context, const char *operation,
                 runtime::Deadline deadline = runtime::Deadline::max()) {
            std::shared_lock<std::shared_timed_mutex> lease(io_mutex_, std::defer_lock);
            if (deadline == runtime::Deadline::max()) {
                lease.lock();
            } else if (!lease.try_lock_until(deadline)) {
                throw TimeoutError(std::string(operation) + " waiting for I/O admission");
            }
            const std::lock_guard<std::mutex> lock(mutex_);
            check_context(context, operation);
            return lease;
        }

        void finish_io(const IoContext &context, const char *operation) const {
            const std::lock_guard<std::mutex> lock(mutex_);
            check_context(context, operation);
        }

        template <typename Action>
        [[nodiscard]] decltype(std::declval<Action &>()()) complete_io(const IoContext &context, const char *operation,
                                                                       Action action) const {
            auto result = [&] {
                try {
                    return action();
                } catch (...) {
                    // Native cancellation may complete exceptionally. Still
                    // fence completion against the current facade generation.
                    finish_io(context, operation);
                    throw;
                }
            }();
            finish_io(context, operation);
            return result;
        }

        // Reject runtime callback/poller lifecycle reentry before waiting for
        // facade lifecycle or I/O leases (those callers may be joined below).
        void assert_external_lifecycle() const {
            std::shared_ptr<unified_detail::DeviceBackend> selected;
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                selected = backend_;
            }
            if (selected) {
                selected->assert_external_lifecycle();
            }
        }

        [[nodiscard]] DeviceCapabilities capabilities_unlocked() const {
            if (state_.load(std::memory_order_acquire) == State::kReady && verified_capabilities_) {
                return backend_ ? backend_->observed_capabilities(*verified_capabilities_) : *verified_capabilities_;
            }
            return declared_capabilities_;
        }

        void observe_force_capabilities(const ForceSample &sample) {
            if (!verified_capabilities_ || sample.sensor_info.size() != 5) {
                return;
            }
            auto fields = declared_capabilities_.force_fields();
            const auto *channel = verified_capabilities_->telemetry_channel(TelemetrySemantic::kForce);
            if (!channel) {
                return;
            }
            std::vector<std::string_view> shared;
            for (const auto &field : fields) {
                if (sample.field(field.name)) {
                    shared.push_back(field.name);
                }
            }
            for (auto &field : fields) {
                const auto *reading = sample.field(field.name);
                field.supported = reading != nullptr;
                field.shared_fields = shared;
                field.sensor_names.clear();
                if (reading) {
                    for (size_t i = 0; i < reading->sensor_names.size(); ++i) {
                        if (reading->has_sensor_value(i)) {
                            field.sensor_names.push_back(channel->channels.at(i));
                        }
                    }
                }
            }
            verified_capabilities_->observed_force_fields = std::move(fields);
        }

        static void project_health(HandHealth &health, State state) {
            switch (state) {
            case State::kClosed:
                health.lifecycle_state = LifecycleState::kClosed;
                health.connection_state = ConnectionState::kClosed;
                health.identity_verified = false;
                health.polling_active = false;
                break;
            case State::kOpening:
                health.lifecycle_state = LifecycleState::kOpening;
                health.connection_state = ConnectionState::kConnecting;
                health.identity_verified = false;
                health.polling_active = false;
                break;
            case State::kReady:
                health.lifecycle_state = LifecycleState::kOpen;
                health.connection_state = ConnectionState::kConnected;
                health.identity_verified = true;
                break;
            case State::kClosing:
                health.lifecycle_state = LifecycleState::kClosing;
                health.connection_state = ConnectionState::kClosed;
                health.identity_verified = false;
                health.polling_active = false;
                break;
            case State::kRecovering:
                health.lifecycle_state = LifecycleState::kRecovering;
                health.connection_state = ConnectionState::kReconnecting;
                health.identity_verified = false;
                break;
            case State::kFaulted:
                health.lifecycle_state = LifecycleState::kFaulted;
                health.connection_state = ConnectionState::kFaulted;
                health.identity_verified = false;
                health.polling_active = false;
                break;
            }
        }

        void project_public_health(HandHealth &health, State state) const {
            // A failed physical route can precede the next recovery attempt.
            // Do not mask it as connected while the facade is still open.
            if (state == State::kReady && health.connection_state == ConnectionState::kFaulted) {
                state = State::kFaulted;
            }
            project_health(health, state);
            if (config_.runtime_behavior == RuntimeBehavior::kPython) {
                if (health.channels.empty()) {
                    const auto caps = unified_detail::python_force_capabilities(
                        python_health_capabilities_.value_or(declared_capabilities_));
                    for (const auto &capability : caps.telemetry) {
                        ChannelMetrics channel;
                        channel.channel = unified_detail::python_health_channel(capability.semantic);
                        channel.supported = std::find(caps.firmware_unsupported_telemetry.begin(),
                                                      caps.firmware_unsupported_telemetry.end(),
                                                      capability.semantic) == caps.firmware_unsupported_telemetry.end();
                        health.channels.push_back(std::move(channel));
                    }
                    for (const auto &field : caps.force_fields()) {
                        health.force_fields.push_back(
                            {std::string(field.name), 0, 0, 0, field.query_channel, field.supported});
                    }
                }
                python_health_->project(health);
                health.connection_generation = cache_generation_;
                for (auto &channel : health.channels) {
                    channel.data_age.generation = cache_generation_;
                }
                if (health.recent_error) {
                    ::linkerbot::hand::detail::checked_value(health.recent_error, "missing recent error")
                        .context.generation = cache_generation_;
                }
            }
        }

        [[nodiscard]] CommandHandle submit_raw(CommandSemantic semantic, const std::vector<double> &values,
                                               const char *operation,
                                               std::optional<std::chrono::milliseconds> timeout = {},
                                               std::optional<uint64_t> expected_generation = {}, bool force = false) {
            const auto context = capture(operation, expected_generation);
            if (force) {
                constexpr auto op = DeviceOperation::kForceSetAngles;
                if (semantic != CommandSemantic::kAngles || !context.capabilities.supports(op)) {
                    throw UnsupportedOperationError("force_set_angles requires O30 with verified HOP 0.0.4");
                }
                unified_detail::CommandRequest request;
                request.operation = op;
                request.raw_values = validate_raw_angles(values, context.capabilities);
                request.timeout = config_.command_timeout;
                request.ack_expectation = AckExpectation::kRequired;
                return enqueue(context, std::move(request), "force_set_angles");
            }
            const auto &capabilities = context.capabilities;
            const auto *command = capabilities.command(semantic);
            if (!command) {
                throw UnsupportedOperationError(std::string("configured hand model does not support ") + operation,
                                                {operation, unified_detail::model_name(config_.model)});
            }
            const auto expectation =
                command->ack_support == AckSupport::kRequired ? AckExpectation::kRequired : AckExpectation::kNone;
            auto raw = validate_command_values(values, *command);
            const auto budget = timeout.value_or(config_.command_timeout);
            if (budget.count() <= 0) {
                throw ValidationError("command timeout must be positive");
            }
            return enqueue(context, {semantic, std::move(raw), budget, expectation}, operation);
        }

        [[nodiscard]] CommandHandle enqueue(const ExecutionContext &admission, unified_detail::CommandRequest request,
                                            const char *operation) {
            // Validation needs the profile, but queued callbacks only need to
            // retain the backend and fence I/O against its original generation.
            const IoContext &context = admission;
            const auto *capability = admission.capabilities.command(request.semantic);
            const auto family = request.operation ? CommandFamily::kDiscreteOperation
                                                  : unified_detail::command_family(request.semantic);
            const auto support = request.operation
                                     ? (request.ack_expectation == AckExpectation::kRequired ? AckSupport::kRequired
                                                                                             : AckSupport::kUnsupported)
                                     : capability->ack_support;
            request.generation_valid = [this, epoch = context.generation] {
                return epoch == generation_.load(std::memory_order_acquire) &&
                       state_.load(std::memory_order_acquire) == State::kReady;
            };
            if (config_.runtime_behavior == RuntimeBehavior::kPython) {
                request.prepare_execution = [this, context, operation, valid = request.generation_valid](
                                                runtime::CancellationToken cancellation) {
                    struct Prepared {
                        std::shared_lock<std::shared_timed_mutex> io;
                        std::shared_ptr<void> lane;
                    };
                    auto prepared = std::make_shared<Prepared>(Prepared{begin_io(context, operation), {}});
                    prepared->lane = context.backend->prepare_command(cancellation, valid);
                    return std::shared_ptr<void>(std::move(prepared));
                };
            }
            auto execute = [this, context, operation](const unified_detail::CommandRequest &accepted) {
                try {
                    std::optional<std::shared_lock<std::shared_timed_mutex>> lease;
                    if (!accepted.execution_lease) {
                        lease.emplace(begin_io(context, operation));
                    }
                    return complete_io(context, operation, [&] { return context.backend->submit(accepted); });
                } catch (...) {
                    const std::lock_guard<std::mutex> lock(mutex_);
                    if (context.generation != generation_ || context.backend != backend_) {
                        throw ClosedError("accepted command generation ended",
                                          {operation, unified_detail::model_name(config_.model),
                                           unified_detail::command_family_name(
                                               accepted.operation ? CommandFamily::kDiscreteOperation
                                                                  : unified_detail::command_family(accepted.semantic)),
                                           context.generation});
                    }
                    throw;
                }
            };
            const std::lock_guard<std::mutex> lock(mutex_);
            check_context(context, operation);
            auto handle = scheduler_->accept(std::move(request), support,
                                             {operation, unified_detail::model_name(config_.model),
                                              unified_detail::command_family_name(family), context.generation,
                                              admission.capabilities.transport.request_id},
                                             std::move(execute));
            if (a30_mapping_unverified_) {
                scheduler_->invalidate(std::make_exception_ptr(
                    UnsupportedOperationError("A30 joint mapping has not been verified as disabled")));
            }
            return handle;
        }

        // Called under mutex_ at the same point that closes admission and
        // invalidates a generation. Executing work is fenced by its I/O context.
        void invalidate_commands(const char *operation) {
            invalidate_cache_locked();
            if (backend_) {
                backend_->stop_admission();
            }
            scheduler_->invalidate(std::make_exception_ptr(
                ClosedError("pending command generation ended",
                            {operation, unified_detail::model_name(config_.model), {}, generation_})));
        }

        bool fault_identity_refresh(uint64_t generation, const HandError &error) {
            {
                const std::lock_guard<std::mutex> lock(mutex_);
                if (generation != generation_ || state_ != State::kReady) {
                    return false;
                }
                invalidate_commands("refresh_device_info");
                ++generation_;
                state_.store(State::kFaulted, std::memory_order_release);
                open_.store(false, std::memory_order_release);
                identity_.reset();
                verified_capabilities_.reset();
                reconnect_blocked_ = error.code() == ErrorCode::kIdentityMismatch;
                if (reconnect_blocked_ || !config_.auto_reconnect) {
                    polling_plan_.reset();
                }
                refresh_error_ = ErrorInfo{error.code(), error.what(),
                                           error.code() == ErrorCode::kIdentityMismatch ? "IdentityMismatchError"
                                           : error.code() == ErrorCode::kTransport      ? "TransportError"
                                                                                        : "DeviceNotReadyError",
                                           error.context()};
            }
            snapshot_cv_.notify_all();
            stream_cv_.notify_all();
            return true;
        }

        [[nodiscard]] unified_detail::TelemetrySample
        read_raw(TelemetrySemantic semantic, std::chrono::milliseconds timeout, const char *operation) {
            const auto deadline = runtime::deadline_after(timeout);
            const auto context = capture(operation);
            const auto &capabilities = context.capabilities;
            if (std::find(capabilities.firmware_unsupported_telemetry.begin(),
                          capabilities.firmware_unsupported_telemetry.end(),
                          semantic) != capabilities.firmware_unsupported_telemetry.end()) {
                throw UnsupportedFirmwareError("optional telemetry is disabled for this generation");
            }
            if (!capabilities.supports(semantic)) {
                throw UnsupportedOperationError(std::string("configured hand model does not support ") + operation,
                                                {operation, unified_detail::model_name(config_.model)});
            }
            auto lease = begin_io(context, operation, deadline);
            auto sample = complete_io(context, operation,
                                      [&] { return context.backend->read(semantic, runtime::remaining(deadline)); });
            auto generation = context.backend->connection_generation();
            finish_io(context, operation);
            if (config_.runtime_behavior == RuntimeBehavior::kPython) {
                const std::lock_guard<std::mutex> lock(mutex_);
                check_context(context, operation);
                generation = cache_generation_;
            }
            std::visit([generation](auto &value) { value.meta.connection_generation = generation; }, sample);
            return sample;
        }

        [[nodiscard]] CommandHandle enqueue_operation(const ExecutionContext &context, DeviceOperation operation,
                                                      std::chrono::milliseconds timeout, const char *name) {
            if (operation == DeviceOperation::kForceSetAngles) {
                throw ValidationError("force_set_angles requires a target vector");
            }
            if (config_.runtime_behavior == RuntimeBehavior::kPython && operation == DeviceOperation::kSaveParameters &&
                context.capabilities.supports(DeviceOperation::kSaveParametersConfirmed)) {
                operation = DeviceOperation::kSaveParametersConfirmed;
            }
            if (operation == DeviceOperation::kReadDeviceInfo || !context.capabilities.supports(operation)) {
                throw UnsupportedOperationError("operation is unsupported; use get_device_info for identity reads");
            }
            if (timeout.count() <= 0) {
                throw ValidationError("operation timeout must be positive");
            }
            unified_detail::CommandRequest request;
            request.operation = operation;
            request.timeout = timeout;
            request.ack_expectation = context.capabilities.operations.acknowledged(operation)
                                          ? AckExpectation::kRequired
                                          : AckExpectation::kNone;
            return enqueue(context, std::move(request), name);
        }

        [[nodiscard]] CommandHandle operate(DeviceOperation operation, const char *name) {
            const auto context = capture(name);
            const auto &capabilities = context.capabilities;
            if (!capabilities.supports(operation)) {
                throw UnsupportedOperationError(std::string("configured hand model does not support ") + name,
                                                {name, unified_detail::model_name(config_.model)});
            }
            // The L30 torque protocol mandates a 200 ms delay after the disable ACK.
            auto budget = config_.command_timeout;
            if (config_.l30_protocol == L30Protocol::kTorque && operation == DeviceOperation::kEnable) {
                budget += std::chrono::milliseconds{200};
            }
            if (config_.runtime_behavior == RuntimeBehavior::kPython ||
                (config_.model == Model::kO30 && operation == DeviceOperation::kClearFaults)) {
                return enqueue_operation(context, operation, budget, name);
            }
            auto lease = begin_io(context, name);
            return complete_io(context, name, [&] { return context.backend->operate(operation, budget); });
        }

        // Native identity is attached by the facade, not projected by the
        // backend. A refresh must not erase the source sequence used to
        // reject in-flight snapshots from before a newer publication.
        bool identity_changed_locked() const {
            return config_.runtime_behavior != RuntimeBehavior::kPython && identity_ &&
                   (!cached_snapshot_.device_info || cached_snapshot_.device_info->timestamp != identity_->timestamp);
        }

        bool cache_unchanged(uint64_t generation, uint64_t revision) const {
            std::shared_ptr<unified_detail::DeviceBackend> backend;
            uint64_t physical_generation;
            std::optional<uint64_t> source;
            const auto matches = [&] {
                return state_ == State::kReady && cache_valid_ && cache_generation_ == generation &&
                       cache_revision_ == revision && cached_source_sequence_ == source && !identity_changed_locked();
            };
            {
                const std::lock_guard lock(mutex_);
                if (state_ == State::kClosed) {
                    return !cache_valid_ && cached_snapshot_.connection_generation == generation &&
                           cached_snapshot_.snapshot_sequence == revision;
                }
                source = cached_source_sequence_;
                if (!source || !matches()) {
                    return false;
                }
                backend = backend_;
                physical_generation = cache_physical_generation_;
            }
            // A physical fault can invalidate the cache even without a publication.
            if (!backend->cache_unchanged(*source, physical_generation)) {
                return false;
            }
            const std::lock_guard lock(mutex_);
            return backend_ == backend && matches();
        }

        void run_stream(const std::shared_ptr<EventQueue<HandEvent>> &queue) {
            std::map<TelemetrySemantic, std::chrono::steady_clock::time_point> last_seen;
            uint64_t generation = 0, revision = 0;
            while (!stream_stop_.load(std::memory_order_acquire)) {
                try {
                    // Streams and explicit snapshots must expose the same
                    // generation, sequence and freshness metadata for all fields.
                    if (!cache_unchanged(generation, revision)) {
                        auto snapshot = this->snapshot();
                        generation = snapshot.connection_generation;
                        revision = snapshot.snapshot_sequence;
                        unified_detail::publish_snapshot_events(snapshot, queue, last_seen);
                    }
                } catch (...) {
                    break;
                }
                std::unique_lock<std::mutex> lock(stream_mutex_);
                stream_cv_.wait_for(lock, std::chrono::milliseconds{2},
                                    [this] { return stream_stop_.load(std::memory_order_acquire); });
            }
            queue->close();
        }

        void stop_stream() {
            std::thread stopping;
            std::shared_ptr<EventQueue<HandEvent>> queue;
            {
                const std::lock_guard<std::mutex> lock(stream_mutex_);
                stream_stop_.store(true, std::memory_order_release);
                queue = event_queue_;
                if (stream_thread_.joinable()) {
                    stopping = std::move(stream_thread_);
                }
            }
            if (queue) {
                queue->close();
            }
            stream_cv_.notify_all();
            if (stopping.joinable()) {
                stopping.join();
            }
        }

        HandDeviceConfig config_;
        DeviceCapabilities declared_capabilities_;
        TransportFactory transport_factory_;
        std::shared_ptr<transport::Session> shared_session_;
        bool a30_mapping_unverified_ = false; // Protected by mutex_.
        std::shared_ptr<transport::DeviceSession> attached_device_;
        RebindSession rebind_;
        runtime::Deadline rebind_deadline_ = runtime::Deadline::max();
        mutable std::mutex mutex_;
        // Lock order: lifecycle_mutex_ -> io_mutex_ -> mutex_. Never wait for
        // lifecycle/I/O/stream joins while holding mutex_. Runtime calls that
        // send/wait/join and backend cache reads run outside mutex_. Facade
        // cache metadata is published under it after epoch validation. Event
        // publication and consumer callbacks run without it.
        std::timed_mutex lifecycle_mutex_;
        std::thread lifecycle_worker_;
        std::condition_variable reconnect_cv_;
        std::thread reconnect_worker_;
        bool reconnect_stop_ = true;
        bool reconnect_blocked_ = false;
        std::shared_future<void> lifecycle_result_;
        std::shared_timed_mutex io_mutex_;
        std::shared_ptr<unified_detail::DeviceBackend> backend_;
        std::shared_ptr<unified_detail::PythonHealthMetrics> python_health_;
        std::optional<DeviceCapabilities> python_health_capabilities_;
        std::atomic<uint64_t> generation_{0};
        std::optional<transport::CancellationSource> rtu_recovery_cancel_; // Protected by mutex_.
        // Object-level constraint. Unlike identity_, this survives close(),
        // failed open() and failed recovery attempts.
        std::optional<DeviceIdentity> expected_identity_;
        std::optional<DeviceIdentity> identity_;
        std::optional<ErrorInfo> refresh_error_;
        std::optional<DeviceCapabilities> verified_capabilities_;
        std::optional<PollingPlan> polling_plan_;
        HandSnapshot cached_snapshot_;
        uint64_t cache_generation_ = 0;
        uint64_t cache_physical_generation_ = 0;
        uint64_t cache_revision_ = 0;
        std::optional<uint64_t> cached_source_sequence_;
        uint64_t snapshot_sequence_ = 0;
        mutable std::mutex snapshot_wait_mutex_;
        mutable std::condition_variable snapshot_cv_;
        std::mutex stream_mutex_;
        std::condition_variable stream_cv_;
        std::shared_ptr<EventQueue<HandEvent>> event_queue_;
        std::thread stream_thread_;
        bool lifecycle_is_recovery_ = false;
        std::atomic<State> state_{State::kClosed};
        bool cache_valid_ = false;
        std::atomic<bool> open_{false};
        std::atomic<bool> stream_stop_{true};
        // Executor borrows this Impl; retained lifecycle/cleanup ownership joins
        // it before any facade state or backend can be destroyed.
        std::unique_ptr<unified_detail::CommandScheduler> scheduler_;
    };

    HandDevice::HandDevice(HandDeviceConfig config)
        : impl_(Impl::create(std::move(config), TransportFactory{}, nullptr)) {}

    HandDevice::HandDevice(HandDeviceConfig config, TransportFactory transport_factory)
        : impl_(Impl::create(std::move(config), std::move(transport_factory), nullptr)) {
        if (!impl_->transport_factory_) {
            throw ValidationError("HandDevice transport factory must not be empty");
        }
    }

    HandDevice::HandDevice(HandDeviceConfig config, TransportFactory transport_factory,
                           DeviceIdentity expected_identity)
        : impl_(Impl::create(std::move(config), std::move(transport_factory), nullptr, std::move(expected_identity))) {
        if (!impl_->transport_factory_ && !impl_->config_.rs485) {
            throw ValidationError("HandDevice transport factory must not be empty");
        }
    }

    HandDevice::HandDevice(HandDeviceConfig config, std::shared_ptr<transport::Session> shared_session)
        : impl_(Impl::create(std::move(config), TransportFactory{}, std::move(shared_session))) {
        if (!impl_->shared_session_) {
            throw ValidationError("HandDevice shared session must not be null");
        }
    }

    HandDevice::HandDevice(HandDeviceConfig config, std::shared_ptr<transport::DeviceSession> device,
                           RebindSession rebind, std::optional<DeviceIdentity> expected_identity) {
        if (!device) {
            throw ValidationError("HandDevice attached session must not be null");
        }
        auto session = device->channel_session();
        impl_ = Impl::create(std::move(config), TransportFactory{}, std::move(session), std::move(expected_identity),
                             std::move(device), std::move(rebind));
    }

    HandDevice::~HandDevice() {
        try {
            close();
        } catch (...) // destructor must not throw; cleanup retains the whole Impl
        {
            impl_->request_close(false);
        }
    }

    void HandDevice::open() {
        impl_->assert_external_lifecycle();
        const std::lock_guard<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_);
        std::optional<DeviceIdentity> expected;
        uint64_t opening_generation;
        {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->state_.load(std::memory_order_acquire) == Impl::State::kReady) {
                return;
            }
            if (impl_->state_.load(std::memory_order_acquire) != Impl::State::kClosed) {
                throw LifecycleError("HandDevice cannot open in its current lifecycle state",
                                     {"open", unified_detail::model_name(impl_->config_.model)});
            }
            opening_generation = ++impl_->generation_;
            impl_->python_health_capabilities_.reset();
            impl_->refresh_error_.reset();
            impl_->state_.store(Impl::State::kOpening, std::memory_order_release);
            impl_->identity_.reset();
            impl_->verified_capabilities_.reset();
            impl_->snapshot_sequence_ = 0;
            expected = impl_->expected_identity_;
        }
        std::shared_ptr<unified_detail::DeviceBackend> next;
        try {
            next = impl_->create_backend();
            auto initialized = unified_detail::initialize_connection(
                *next, impl_->config_, declared_capabilities(impl_->config_), expected ? &*expected : nullptr);
            const auto physical_generation = next->health().session.generation;
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->generation_ != opening_generation) {
                throw ClosedError("open interrupted by lifecycle shutdown");
            }
            impl_->backend_ = next;
            if (!impl_->expected_identity_) {
                impl_->expected_identity_ = initialized.identity;
            }
            impl_->identity_ = std::move(initialized.identity);
            impl_->verified_capabilities_ = std::move(initialized.capabilities);
            // Start the optional monitor while the state is still Opening.
            // It takes mutex_ before inspecting state, so a thread creation
            // failure cannot expose a ready generation or leak its station.
            impl_->reconnect_blocked_ = impl_->reconnect_stop_ = false;
            if (impl_->config_.auto_reconnect) {
                impl_->reconnect_worker_ = std::thread(&Impl::watch_connection, impl_.get(), std::weak_ptr{impl_});
            }
            // Advance the readable generation only after initialization state is installed.
            ++impl_->cache_generation_;
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython && impl_->identity_) {
                ::linkerbot::hand::detail::checked_value(impl_->identity_, "missing initialized identity")
                    .meta.connection_generation = impl_->cache_generation_;
            }
            impl_->cache_physical_generation_ = physical_generation;
            impl_->cached_source_sequence_.reset();
            impl_->a30_mapping_unverified_ = false;
            impl_->state_.store(Impl::State::kReady, std::memory_order_release);
            impl_->open_.store(true, std::memory_order_release);
        } catch (...) {
            const auto original = std::current_exception();
            impl_->stop_reconnect();
            const auto finish_failure = [&] {
                {
                    const std::lock_guard<std::mutex> lock(impl_->mutex_);
                    // next retains the last reference until after mutex_ is released.
                    impl_->backend_.reset();
                    impl_->identity_.reset();
                    impl_->verified_capabilities_.reset();
                    if (!expected) {
                        impl_->expected_identity_.reset();
                    }
                    impl_->state_.store(Impl::State::kClosed, std::memory_order_release);
                    if (impl_->python_health_ && impl_->cache_generation_ == 0) {
                        impl_->python_health_->clear();
                    }
                    impl_->open_.store(false, std::memory_order_release);
                }
                impl_->snapshot_cv_.notify_all();
                std::rethrow_exception(original);
            };
            if (next) {
                try {
                    next->close();
                } catch (...) {
                    finish_failure();
                }
            }
            finish_failure();
        }
    }

    void HandDevice::close() { close_until(runtime::deadline_after(impl_->config_.shutdown_timeout)); }

    void HandDevice::close_until(std::chrono::steady_clock::time_point deadline) {
        impl_->assert_external_lifecycle();
        impl_->request_close();
        impl_->lifecycle(impl_, "close", [owner = impl_] { owner->close_backend(); }, deadline);
    }

    void HandDevice::Impl::close_backend() {
        stop_reconnect();
        auto *impl_ = this;
        std::shared_ptr<unified_detail::DeviceBackend> closing;
        {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->state_.load(std::memory_order_acquire) == Impl::State::kClosed && !impl_->backend_) {
                return;
            }
            impl_->invalidate_commands("close");
            if (impl_->python_health_) {
                impl_->python_health_capabilities_ = impl_->capabilities_unlocked();
            }
            ++impl_->generation_;
            impl_->state_.store(Impl::State::kClosing, std::memory_order_release);
            closing = impl_->backend_;
            impl_->open_.store(false, std::memory_order_release);
            impl_->identity_.reset();
            impl_->verified_capabilities_.reset();
            impl_->polling_plan_.reset();
            impl_->snapshot_sequence_ = 0;
        }
        impl_->snapshot_cv_.notify_all();
        impl_->stop_stream();
        std::exception_ptr error;
        // Close first to cancel native waiters, then drain facade leases. Taking
        // the exclusive lease first would leave close waiting for an ACK.
        try {
            if (closing) {
                closing->close();
            }
        } catch (...) {
            error = std::current_exception();
        }
        {
            const std::unique_lock<std::shared_timed_mutex> drain(impl_->io_mutex_);
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (!error) {
                impl_->backend_.reset();
                impl_->state_.store(Impl::State::kClosed, std::memory_order_release);
            } else {
                impl_->state_.store(Impl::State::kFaulted, std::memory_order_release);
            }
        }
        impl_->snapshot_cv_.notify_all();
        if (error) {
            std::rethrow_exception(error);
        }
    }

    bool HandDevice::is_open() const noexcept { return impl_->open_.load(std::memory_order_acquire); }

    DeviceCapabilities HandDevice::get_capabilities() const {
        if (!impl_->open_.load(std::memory_order_acquire)) {
            return impl_->declared_capabilities_;
        }
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        return impl_->capabilities_unlocked();
    }

    HandHealth HandDevice::get_health() const {
        std::shared_ptr<unified_detail::DeviceBackend> selected;
        uint64_t generation;
        {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            const auto state = impl_->state_.load(std::memory_order_acquire);
            if (!impl_->backend_ || (state != Impl::State::kReady && state != Impl::State::kFaulted)) {
                HandHealth health;
                impl_->project_public_health(health, state);
                health.command_families = impl_->scheduler_->metrics();
                return health;
            }
            selected = impl_->backend_;
            generation = impl_->generation_;
        }
        auto health = selected->health(); // Cache only, without the facade lock.
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        if (generation != impl_->generation_ || selected != impl_->backend_) {
            health = HandHealth{};
        }
        impl_->project_public_health(health, impl_->state_.load(std::memory_order_acquire));
        if (impl_->state_.load(std::memory_order_acquire) == Impl::State::kFaulted && impl_->refresh_error_) {
            health.recent_error = impl_->refresh_error_;
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython && health.recent_error) {
                ::linkerbot::hand::detail::checked_value(health.recent_error, "missing refresh error")
                    .context.generation = impl_->cache_generation_;
            }
        }
        // Unified setter counters own logical acceptance/completion. Native
        // transaction/session counters remain available without being added a
        // second time to these family totals.
        health.command_families = impl_->scheduler_->metrics();
        return health;
    }

    DeviceIdentity HandDevice::verify_identity(std::chrono::milliseconds timeout) {
        const auto deadline = runtime::deadline_after(timeout);
        impl_->assert_external_lifecycle();
        impl_->ensure_ready("verify_identity");
        std::unique_lock<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_, std::defer_lock);
        if (!lifecycle.try_lock_until(deadline)) {
            throw TimeoutError("identity verification waiting for lifecycle admission");
        }
        impl_->retain_snapshot();
        const auto context = impl_->capture("verify_identity");
        std::optional<PollingPlan> restore;
        {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            impl_->check_context(context, "verify_identity");
            if (impl_->config_.rs485) {
                restore = impl_->polling_plan_;
            }
            impl_->invalidate_commands("verify_identity");
            ++impl_->generation_;
            impl_->state_.store(Impl::State::kOpening, std::memory_order_release);
            impl_->open_.store(false, std::memory_order_release);
            impl_->identity_.reset();
            impl_->verified_capabilities_.reset();
        }
        context.backend->cancel_commands();
        std::unique_lock<std::shared_timed_mutex> drain(impl_->io_mutex_, std::defer_lock);
        try {
            if (!drain.try_lock_until(deadline)) {
                throw TimeoutError("identity verification waiting for active I/O");
            }
            // The RTU poller runs outside the facade's I/O barrier. Join it
            // before replacing the cancelled token, and restart only after a match.
            if (impl_->config_.rs485) {
                context.backend->stop_polling();
            }
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
                context.backend->drain_sends(deadline);
            }
            if (impl_->config_.rs485) {
                const std::lock_guard<std::mutex> lock(impl_->mutex_);
                if (impl_->generation_ != context.generation + 1) {
                    throw ClosedError("identity verification interrupted by shutdown");
                }
                context.backend->resume_admission();
            } else {
                context.backend->resume_admission();
            }
            auto identity = context.backend->verify_identity(impl_->config_.side, runtime::remaining(deadline));
            unified_detail::validate_connection_identity(
                identity, impl_->config_,
                impl_->expected_identity_
                    ? &::linkerbot::hand::detail::checked_value(impl_->expected_identity_,
                                                                "missing runtime state: impl_->expected_identity_")
                    : nullptr,
                "verify_identity");
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->generation_ != context.generation + 1) {
                throw ClosedError("identity verification interrupted by shutdown");
            }
            if (restore) {
                context.backend->start_polling(*restore);
            }
            impl_->verified_capabilities_ = unified_detail::capabilities_for_identity(identity, &impl_->config_);
            impl_->identity_ = identity;
            impl_->a30_mapping_unverified_ = false;
            impl_->state_.store(Impl::State::kReady, std::memory_order_release);
            impl_->open_.store(true, std::memory_order_release);
            return identity;
        } catch (...) {
            const auto original = std::current_exception();
            const bool mismatch = [&] {
                try {
                    std::rethrow_exception(original);
                } catch (const IdentityMismatchError &) {
                    return true;
                } catch (...) {
                    return false;
                }
            }();
            const auto invalidate_identity = [&] {
                {
                    const std::lock_guard<std::mutex> lock(impl_->mutex_);
                    if (impl_->generation_ == context.generation + 1) {
                        impl_->reconnect_blocked_ = mismatch;
                        if (mismatch || !impl_->config_.auto_reconnect) {
                            impl_->polling_plan_.reset();
                        }
                        impl_->state_.store(Impl::State::kFaulted, std::memory_order_release);
                    }
                }
                impl_->snapshot_cv_.notify_all();
                impl_->stream_cv_.notify_all();
            };
            try {
                context.backend->stop_polling();
            } catch (...) {
                invalidate_identity();
                std::rethrow_exception(original);
            }
            invalidate_identity();
            std::rethrow_exception(original);
        }
    }

    DeviceIdentity HandDevice::get_device_info(std::chrono::milliseconds timeout) { return verify_identity(timeout); }

    HopCanConfiguration HandDevice::get_can_configuration(std::chrono::milliseconds timeout) {
        constexpr const char *operation = "get_can_configuration";
        const auto deadline = runtime::deadline_after(timeout);
        const auto context = impl_->capture(operation);
        if (!context.capabilities.operations.read_can_configuration) {
            throw UnsupportedOperationError("configured hand model does not support get_can_configuration",
                                            {operation, unified_detail::model_name(impl_->config_.model)});
        }
        auto lease = impl_->begin_io(context, operation, deadline);
        return impl_->complete_io(context, operation,
                                  [&] { return context.backend->read_can_configuration(deadline); });
    }

    std::vector<o30::SensorInfo> HandDevice::get_sensor_info(std::chrono::milliseconds timeout) {
        constexpr const char *operation = "get_sensor_info";
        const auto deadline = runtime::deadline_after(timeout);
        const auto context = impl_->capture(operation);
        auto lease = impl_->begin_io(context, operation, deadline);
        return impl_->complete_io(context, operation, [&] {
            const auto *force = context.capabilities.telemetry_channel(TelemetrySemantic::kForce);
            if (force &&
                (force->raw_encoding == "o30_tactile_descriptor" || force->raw_encoding == "hop_tactile_descriptor" ||
                 force->projection == "tactile_descriptor")) {
                return context.backend->read_sensor_info(runtime::remaining(deadline));
            }
            if (!force) {
                return std::vector<o30::SensorInfo>{};
            }
            const auto current = context.backend->filtered_snapshot(
                context.capabilities.model, context.capabilities.side, context.capabilities, false);
            std::vector<o30::SensorInfo> sensors(force->channels.size());
            for (size_t i = 0; i < sensors.size(); ++i) {
                auto &sensor = sensors[i];
                sensor.selected = static_cast<uint8_t>(i + 1);
                sensor.type = "UNKNOWN";
                if (current.force && i < current.force->matrix_shapes.size()) {
                    sensor.rows = static_cast<uint8_t>(current.force->matrix_shapes[i][0]);
                    sensor.columns = static_cast<uint8_t>(current.force->matrix_shapes[i][1]);
                } else if (force->shape.size() == 3) {
                    sensor.rows = static_cast<uint8_t>(force->shape[1]);
                    sensor.columns = static_cast<uint8_t>(force->shape[2]);
                }
                sensor.maximum_rows = sensor.rows;
                sensor.maximum_columns = sensor.columns;
                if (force->raw_unit) {
                    sensor.unit = *force->raw_unit;
                }
            }
            return sensors;
        });
    }

    template <class Apply>
    void HandDevice::configure_can(const char *operation, std::chrono::milliseconds timeout, Apply apply,
                                   std::optional<uint64_t> expected_generation) {
        if (timeout.count() <= 0) {
            throw ValidationError("CAN configuration timeout must be positive");
        }
        const auto deadline = runtime::deadline_after(timeout);
        impl_->assert_external_lifecycle();
        const auto context = impl_->capture(operation, expected_generation);
        if (!context.capabilities.operations.write_can_configuration) {
            throw UnsupportedOperationError("configured hand does not support CAN configuration writes");
        }
        std::exception_ptr error;
        {
            std::unique_lock<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_, std::defer_lock);
            if (!lifecycle.try_lock_until(deadline)) {
                throw TimeoutError("CAN configuration waiting for lifecycle admission");
            }
            {
                const std::lock_guard<std::mutex> lock(impl_->mutex_);
                impl_->check_context(context, operation);
                if (impl_->polling_plan_) {
                    throw LifecycleError("stop polling before changing CAN ID, BRS or bitrates");
                }
            }
            // Block old-format I/O until readback confirms the wire is unchanged
            // or the old generation is fenced. Do not consume another full budget.
            std::unique_lock<std::shared_timed_mutex> io(impl_->io_mutex_, std::defer_lock);
            if (!io.try_lock_until(deadline)) {
                throw TimeoutError("CAN configuration waiting for active I/O");
            }
            impl_->finish_io(context, operation);
            bool attempted = false;
            try {
                if (!apply(*context.backend, deadline, attempted)) {
                    return;
                }
            } catch (...) {
                if (!attempted) {
                    throw; // Admission, validation and reads cannot change the wire.
                }
                error = std::current_exception();
            }
            // A write with unconfirmed readback may also have switched the wire.
            impl_->request_close();
            io.unlock();
            // A close/open pair must not slip between fencing the old wire and
            // retiring its backend. The close worker needs I/O, not lifecycle.
            impl_->lifecycle(
                impl_, "close", [owner = impl_] { owner->close_backend(); },
                runtime::deadline_after(impl_->config_.shutdown_timeout), {}, std::move(lifecycle));
        }
        if (error) {
            std::rethrow_exception(error);
        }
    }

    void HandDevice::write_can_configuration(uint8_t si, const std::vector<uint8_t> &payload,
                                             std::chrono::milliseconds timeout) {
        write_can_configuration(si, payload, timeout, std::nullopt);
    }

    void HandDevice::write_can_configuration(uint8_t si, const std::vector<uint8_t> &payload,
                                             std::chrono::milliseconds timeout,
                                             std::optional<uint64_t> expected_generation) {
        const bool legacy = impl_->config_.l6_protocol != L6Protocol::kClassic;
        (void)detail::hop_can_write_rts(si, payload.data(), payload.size(), legacy);
        configure_can(
            "write_can_configuration", timeout,
            [&](auto &backend, auto deadline, bool &attempted) {
                backend.write_can_configuration(si, payload, deadline, attempted);
                return true;
            },
            expected_generation);
    }

    HopCanModeSwitchResult HandDevice::set_can_interface_mode(HopCanInterfaceMode mode, bool save_to_flash,
                                                              std::chrono::milliseconds timeout) {
        if (!is_hop_can_interface_mode(mode)) {
            throw ValidationError("CAN interface mode must be classic CAN 2.0 (1) or CAN FD (2)");
        }
        HopCanModeSwitchResult result;
        configure_can("set_can_interface_mode", timeout, [&](auto &backend, auto deadline, bool &attempted) {
            result = backend.set_can_interface_mode(mode, save_to_flash, deadline, attempted);
            return result.active_format_changed;
        });
        return result;
    }

    DeviceIdentity HandDevice::refresh_device_info(std::chrono::milliseconds timeout) {
        if (timeout.count() <= 0) {
            throw ValidationError("refresh_device_info timeout must be positive");
        }
        impl_->assert_external_lifecycle();
        const bool checking_mapping = impl_->config_.model == Model::kA30;
        std::unique_lock<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_, std::defer_lock);
        const auto deadline = runtime::deadline_after(timeout);
        // A Python-policy recover releases lifecycle_mutex_ while its worker
        // runs. Drain that worker before acquiring a context, and keep the lock
        // through fault cleanup so it cannot cancel a newly recovered endpoint.
        if (!lifecycle.try_lock_until(deadline) ||
            (impl_->lifecycle_result_.valid() &&
             impl_->lifecycle_result_.wait_until(deadline) != std::future_status::ready)) {
            throw TimeoutError("identity refresh waiting for lifecycle operation");
        }
        impl_->retain_snapshot();
        const auto context = impl_->capture("refresh_device_info");
        if (checking_mapping) {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            impl_->check_context(context, "refresh_device_info");
            impl_->a30_mapping_unverified_ = true;
            impl_->scheduler_->invalidate(
                std::make_exception_ptr(UnsupportedOperationError("A30 joint mapping is being checked")));
        }
        try {
            auto lease = impl_->begin_io(context, "refresh_device_info", deadline);
            auto identity = [&] {
                try {
                    return context.backend->refresh_identity(
                        impl_->config_.side, runtime::remaining(deadline),
                        [weak = std::weak_ptr{impl_},
                         generation = context.generation](const IdentityMismatchError &error) {
                            const auto owner = weak.lock();
                            return owner && owner->fault_identity_refresh(generation, error);
                        });
                } catch (const IdentityMismatchError &) {
                    // The worker can already have faulted this generation.
                    // Preserve its original diagnostic for an active caller.
                    throw;
                } catch (...) {
                    impl_->finish_io(context, "refresh_device_info");
                    throw;
                }
            }();
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            impl_->check_context(context, "refresh_device_info");
            unified_detail::validate_connection_identity(
                identity, impl_->config_,
                impl_->expected_identity_
                    ? &::linkerbot::hand::detail::checked_value(impl_->expected_identity_, "missing expected identity")
                    : nullptr,
                "refresh_device_info");
            // Identity refresh leaves this generation's capability observations
            // and polling decisions intact, matching the Python read path.
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
                identity.meta.connection_generation = impl_->cache_generation_;
            }
            impl_->identity_ = identity;
            if (checking_mapping) {
                impl_->a30_mapping_unverified_ = false;
            }
            return identity;
        } catch (const HandError &error) {
            if (checking_mapping && error.code() == ErrorCode::kTimeout && context.backend->a30_mapping_verified()) {
                const std::lock_guard<std::mutex> lock(impl_->mutex_);
                if (context.generation == impl_->generation_ && context.backend == impl_->backend_ &&
                    impl_->state_.load(std::memory_order_acquire) == Impl::State::kReady) {
                    impl_->a30_mapping_unverified_ = false;
                }
            }
            if (error.code() != ErrorCode::kIdentityMismatch && error.code() != ErrorCode::kTransport &&
                error.code() != ErrorCode::kDeviceNotReady) {
                throw;
            }
            if (impl_->fault_identity_refresh(context.generation, error)) {
                context.backend->cancel_commands();
                const auto primary = std::current_exception();
                try {
                    context.backend->stop_polling();
                } catch (...) {
                    impl_->snapshot_cv_.notify_all();
                    impl_->stream_cv_.notify_all();
                    std::rethrow_exception(primary);
                }
                impl_->snapshot_cv_.notify_all();
                impl_->stream_cv_.notify_all();
            }
            throw;
        }
    }

    std::optional<DeviceIdentity> HandDevice::get_identity() const {
        if (impl_->state_.load(std::memory_order_acquire) != Impl::State::kReady) {
            return std::nullopt;
        }
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        if (impl_->state_.load(std::memory_order_acquire) != Impl::State::kReady) {
            return std::nullopt;
        }
        auto result = impl_->identity_;
        if (result && result->meta.valid) {
            unified_detail::complete_freshness(result->meta, nullptr, runtime::Clock::now());
        }
        return result;
    }

    uint64_t HandDevice::verified_generation() const {
        const std::lock_guard lock(impl_->mutex_);
        return impl_->state_ == Impl::State::kReady && impl_->verified_capabilities_ ? impl_->cache_generation_ : 0;
    }

    std::optional<DeviceCapabilities> HandDevice::get_verified_capabilities() const {
        if (impl_->state_.load(std::memory_order_acquire) != Impl::State::kReady) {
            return std::nullopt;
        }
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        if (impl_->state_.load(std::memory_order_acquire) != Impl::State::kReady) {
            return std::nullopt;
        }
        return impl_->verified_capabilities_ ? std::optional<DeviceCapabilities>{impl_->capabilities_unlocked()}
                                             : std::nullopt;
    }

    CommandHandle HandDevice::set_angles(const std::vector<int32_t> &values) {
        return impl_->submit_raw(CommandSemantic::kAngles, {values.begin(), values.end()}, "set_angles");
    }

    CommandHandle HandDevice::submit_if_current(uint64_t generation, CommandSemantic semantic,
                                                const std::vector<double> &values, bool force_angles) {
        const auto budget =
            semantic == CommandSemantic::kTorques ? std::chrono::milliseconds{300} : impl_->config_.command_timeout;
        return impl_->submit_raw(semantic, values, "submit", budget, generation, force_angles);
    }

    CommandHandle HandDevice::set_percent_angles(const std::vector<float> &values) {
        const auto context = impl_->capture("set_percent_angles");
        const auto &capabilities = context.capabilities;
        const auto *command = capabilities.command(CommandSemantic::kAngles);
        if (!command) {
            throw UnsupportedOperationError(
                "configured hand model does not support angle commands",
                {"set_percent_angles", unified_detail::model_name(impl_->config_.model), "angles"});
        }
        std::vector<double> percent(values.begin(), values.end());
        auto raw = percent_to_raw_angles(percent, capabilities);
        const auto expectation =
            command->ack_support == AckSupport::kRequired ? AckExpectation::kRequired : AckExpectation::kNone;
        return impl_->enqueue(context,
                              {CommandSemantic::kAngles, std::move(raw), impl_->config_.command_timeout, expectation},
                              "set_percent_angles");
    }

#define LINKERBOT_HAND_DEFINE_SETTER(Method, Semantic)                                                                 \
    CommandHandle HandDevice::Method(const std::vector<double> &values) {                                              \
        return impl_->submit_raw(CommandSemantic::Semantic, values, #Method);                                          \
    }

    CommandHandle HandDevice::set_torques(const std::vector<double> &values, std::chrono::milliseconds timeout) {
        return impl_->submit_raw(CommandSemantic::kTorques, values, "set_torques", timeout);
    }
    LINKERBOT_HAND_DEFINE_SETTER(set_torques_limits, kTorqueLimits)
    LINKERBOT_HAND_DEFINE_SETTER(set_speeds, kSpeeds)
    LINKERBOT_HAND_DEFINE_SETTER(set_accelerations, kAccelerations)
    LINKERBOT_HAND_DEFINE_SETTER(set_position_kp, kPositionKp)
    LINKERBOT_HAND_DEFINE_SETTER(set_position_kd, kPositionKd)
    LINKERBOT_HAND_DEFINE_SETTER(set_torque_kd, kTorqueKd)
    LINKERBOT_HAND_DEFINE_SETTER(set_torque_limits, kTorqueLimits)
    LINKERBOT_HAND_DEFINE_SETTER(set_motion_times, kMotionTimes)
    LINKERBOT_HAND_DEFINE_SETTER(set_limit_compensations, kLimitCompensations)
    LINKERBOT_HAND_DEFINE_SETTER(set_voltage_limits, kVoltageLimits)
    LINKERBOT_HAND_DEFINE_SETTER(set_temperature_limits, kTemperatureLimits)
    LINKERBOT_HAND_DEFINE_SETTER(set_current_limits, kCurrentLimits)
    LINKERBOT_HAND_DEFINE_SETTER(set_stall_detection_times, kStallDetectionTimes)
    LINKERBOT_HAND_DEFINE_SETTER(set_stall_thresholds, kStallThresholds)
    LINKERBOT_HAND_DEFINE_SETTER(set_stall_hold_currents, kStallHoldCurrents)
    LINKERBOT_HAND_DEFINE_SETTER(set_stall_hold_torques, kStallHoldTorques)

#undef LINKERBOT_HAND_DEFINE_SETTER

#define LINKERBOT_HAND_DEFINE_OPERATION(Method, Operation)                                                             \
    CommandHandle HandDevice::Method() { return impl_->operate(DeviceOperation::Operation, #Method); }

    LINKERBOT_HAND_DEFINE_OPERATION(clear_faults, kClearFaults)
    LINKERBOT_HAND_DEFINE_OPERATION(enable, kEnable)
    LINKERBOT_HAND_DEFINE_OPERATION(disable, kDisable)
    CommandHandle HandDevice::save_parameters() {
        if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
            return impl_->enqueue_operation(impl_->capture("save_parameters"), DeviceOperation::kSaveParameters,
                                            impl_->config_.response_timeout.value_or(std::chrono::milliseconds{200}),
                                            "save_parameters");
        }
        return impl_->operate(DeviceOperation::kSaveParameters, "save_parameters");
    }
    CommandHandle HandDevice::submit_operation(DeviceOperation operation, std::chrono::milliseconds timeout) {
        return impl_->enqueue_operation(impl_->capture("submit_operation"), operation, timeout, "submit_operation");
    }

    CommandHandle HandDevice::submit_operation_if_current(uint64_t generation, DeviceOperation operation) {
        auto timeout = std::chrono::milliseconds{100};
        if (operation == DeviceOperation::kSaveParameters) {
            timeout = impl_->config_.response_timeout.value_or(std::chrono::milliseconds{200});
        } else if (operation == DeviceOperation::kCalibrate) {
            timeout = std::chrono::milliseconds{300};
        }
        return impl_->enqueue_operation(impl_->capture("submit_operation", generation), operation, timeout,
                                        "submit_operation");
    }

    CommandHandle HandDevice::force_set_angles(const std::vector<int32_t> &values) {
        return impl_->submit_raw(CommandSemantic::kAngles, {values.begin(), values.end()}, "force_set_angles", {}, {},
                                 true);
    }

    CommandHandle HandDevice::save_parameters_confirmed(std::chrono::milliseconds timeout) {
        return impl_->enqueue_operation(impl_->capture("save_parameters_confirmed"),
                                        DeviceOperation::kSaveParametersConfirmed, timeout,
                                        "save_parameters_confirmed");
    }
    CommandHandle HandDevice::calibrate(std::chrono::milliseconds timeout) {
        return impl_->enqueue_operation(impl_->capture("calibrate"), DeviceOperation::kCalibrate, timeout, "calibrate");
    }

#undef LINKERBOT_HAND_DEFINE_OPERATION

    AngleSample HandDevice::get_angles(std::chrono::milliseconds timeout) {
        return std::get<AngleSample>(impl_->read_raw(TelemetrySemantic::kAngles, timeout, "get_angles"));
    }

#define LINKERBOT_HAND_DEFINE_GETTER(Method, Semantic, Sample)                                                         \
    Sample HandDevice::Method(std::chrono::milliseconds timeout) {                                                     \
        return std::get<Sample>(impl_->read_raw(TelemetrySemantic::Semantic, timeout, #Method));                       \
    }

    LINKERBOT_HAND_DEFINE_GETTER(get_torques_limits, kTorqueLimits, TorqueLimitSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_speeds, kMeasuredSpeeds, MeasuredSpeedSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_configured_speeds, kConfiguredSpeeds, ConfiguredSpeedSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_configured_accelerations, kConfiguredAccelerations, ConfiguredAccelerationSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_position_kp, kPositionKp, PositionKpSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_position_kd, kPositionKd, PositionKdSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_torque_kd, kTorqueKd, TorqueKdSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_torque_limits, kTorqueLimits, TorqueLimitSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_motion_times, kMotionTimes, MotionTimeSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_limit_compensations, kLimitCompensations, LimitCompensationSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_configured_angles, kConfiguredAngles, ConfiguredAngleSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_voltage_limits, kVoltageLimits, VoltageLimitSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_temperature_limits, kTemperatureLimits, TemperatureLimitSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_configured_torques, kConfiguredTorques, ConfiguredTorqueSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_currents, kCurrents, CurrentSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_current_limits, kCurrentLimits, CurrentLimitSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_torques, kTorques, TorqueSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_temperatures, kTemperatures, TemperatureSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_faults, kFaults, FaultSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_voltages, kVoltages, VoltageSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_stall_detection_times, kStallDetectionTimes, StallDetectionTimeSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_stall_thresholds, kStallThresholds, StallThresholdSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_stall_hold_currents, kStallHoldCurrents, StallHoldCurrentSample)
    LINKERBOT_HAND_DEFINE_GETTER(get_stall_hold_torques, kStallHoldTorques, StallHoldTorqueSample)

#undef LINKERBOT_HAND_DEFINE_GETTER

    ForceSample HandDevice::get_force(std::chrono::milliseconds timeout) {
        return get_force(std::vector<std::string>{}, timeout);
    }

    ForceSample HandDevice::get_force(const std::vector<std::string> &fields, std::chrono::milliseconds timeout) {
        const auto deadline = runtime::deadline_after(timeout);
        for (const auto &field : fields) {
            unified_detail::validate_force_field(field);
        }
        const auto context = impl_->capture("get_force");
        const auto &capabilities = context.capabilities;
        const auto *force = capabilities.telemetry_channel(TelemetrySemantic::kForce);
        const bool descriptor =
            force && (force->projection == "tactile_descriptor" || force->raw_encoding == "o30_tactile_descriptor" ||
                      force->raw_encoding == "hop_tactile_descriptor");
        std::vector<std::string> selection = fields;
        if (fields.empty()) {
            if (descriptor) {
                selection.assign(kForceFields.begin(), kForceFields.end());
            } else {
                selection = {"fn", "fns"};
            }
        }
        std::vector<std::string> requested;
        for (const auto &name : selection) {
            if (std::find(requested.begin(), requested.end(), name) == requested.end()) {
                requested.push_back(name);
            }
        }
        auto lease = impl_->begin_io(context, "get_force", deadline);
        auto &selected = *context.backend;
        std::vector<TelemetrySemantic> queries;
        for (const auto &name : requested) {
            const auto field = capabilities.force_field(name);
            if (field.supported == false) {
                if (!fields.empty() && field.firmware_unsupported) {
                    throw UnsupportedFirmwareError("firmware does not support requested force field " + name);
                }
                if (!fields.empty()) {
                    throw UnsupportedOperationError("configured hand model does not support force field " + name);
                }
                continue;
            }
            if (field.query_channel &&
                std::find(queries.begin(), queries.end(), *field.query_channel) == queries.end()) {
                queries.push_back(*field.query_channel);
            }
        }
        if (queries.empty()) {
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython &&
                std::any_of(requested.begin(), requested.end(),
                            [&](const auto &name) { return capabilities.force_field(name).firmware_unsupported; })) {
                throw UnsupportedFirmwareError("firmware does not support requested force fields");
            }
            throw UnsupportedOperationError("configured hand model does not support requested force fields");
        }
        const auto physical_generation = selected.health().connection_generation;
        auto generation = physical_generation;
        if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            impl_->check_context(context, "get_force");
            generation = impl_->cache_generation_;
        }
        ForceSample result;
        for (const auto query : queries) {
            const bool optional_scalar = fields.empty() && capabilities.model == Model::kL20Lite &&
                                         query == TelemetrySemantic::kForceFns && result.field("fn");
            ForceSample sample;
            try {
                auto remaining = runtime::remaining(deadline);
                if (optional_scalar) {
                    remaining = std::min(remaining, impl_->config_.transaction_timeout);
                }
                sample = std::get<ForceSample>(
                    impl_->complete_io(context, "get_force", [&] { return selected.read(query, remaining); }));
            } catch (const TimeoutError &) {
                if (optional_scalar) {
                    continue;
                }
                throw;
            } catch (const UnsupportedOperationError &) {
                if (optional_scalar) {
                    continue;
                }
                throw;
            } catch (const UnsupportedFirmwareError &) {
                if (optional_scalar) {
                    continue;
                }
                throw;
            } catch (const DeviceNotReadyError &) {
                // The native runtime can quarantine this scalar route after a
                // missed reply. Do not bypass quarantine or hide a lost device.
                impl_->finish_io(context, "get_force");
                if (optional_scalar && !selected.disconnected()) {
                    continue;
                }
                throw;
            }
            sample.meta.connection_generation = generation;
            if (sample.meta.sequence == 0 && sample.meta.valid) {
                const std::lock_guard<std::mutex> lock(impl_->mutex_);
                impl_->check_context(context, "get_force");
                sample.meta.sequence = ++impl_->snapshot_sequence_;
            }
            unified_detail::complete_force_meta(sample, generation, capabilities);
            unified_detail::merge_force_samples(result, sample);
        }
        if (selected.health().connection_generation != physical_generation) {
            throw DeviceNotReadyError("force queries crossed a connection generation");
        }
        {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            impl_->check_context(context, "get_force");
            impl_->observe_force_capabilities(result);
        }
        for (const auto &name : requested) {
            if (!fields.empty() && !result.field(name)) {
                throw UnsupportedOperationError("device sensors do not expose force field " + name);
            }
        }
        if (fields.empty() && std::none_of(requested.begin(), requested.end(),
                                           [&](const auto &name) { return result.field(name) != nullptr; })) {
            throw UnsupportedOperationError("device sensors do not expose any default force fields");
        }
        // A wire response may carry more than was requested. Observe the complete
        // response above, then expose only the same ordered fields as Python.
        std::vector<ForceFieldSample> selected_fields;
        for (const auto name : kForceFields) {
            if (std::find(requested.begin(), requested.end(), name) == requested.end()) {
                continue;
            }
            const auto found = std::find_if(result.fields.begin(), result.fields.end(),
                                            [name](const auto &field) { return field.name == name; });
            if (found != result.fields.end() && found->meta.valid) {
                selected_fields.push_back(std::move(*found));
            }
        }
        result.fields = std::move(selected_fields);
        if (result.fields.empty()) {
            throw UnsupportedOperationError("no requested force fields are available");
        }
        unified_detail::complete_force_meta(result, generation, capabilities);
        return result;
    }

    NormalForceResultantSample HandDevice::get_normal_force_resultant(std::chrono::milliseconds timeout) {
        return unified_detail::normal_force_resultant(get_force({"fns"}, timeout));
    }

    HandSnapshot HandDevice::get_snapshot() const { return impl_->snapshot(); }

    HandSnapshot HandDevice::Impl::snapshot(bool include_feedback) {
        const auto context = capture("get_snapshot");
        const auto &capabilities = context.capabilities;
        auto result = config_.runtime_behavior == RuntimeBehavior::kPython
                          ? context.backend->filtered_snapshot(capabilities.model, capabilities.side, capabilities,
                                                               include_feedback)
                          : context.backend->snapshot(capabilities.model, capabilities.side, capabilities);
        const auto health = context.backend->health();
        const auto generation = health.connection_generation;
        const std::lock_guard<std::mutex> lock(mutex_);
        check_context(context, "get_snapshot");

        const bool python = config_.runtime_behavior == RuntimeBehavior::kPython;
        if (!python) {
            result.device_info = identity_;
        }
        result.connection_generation =
            config_.runtime_behavior == RuntimeBehavior::kPython ? cache_generation_ : generation;
        if (result.device_info && config_.runtime_behavior == RuntimeBehavior::kPython) {
            result.device_info->meta.connection_generation = result.connection_generation;
        }

        const auto now = std::chrono::steady_clock::now();
        const auto complete_meta = [&](auto &sample, TelemetrySemantic semantic) {
            if (!sample) {
                return;
            }
            auto &meta = sample->meta;
            if (meta.sequence == 0 && config_.runtime_behavior != RuntimeBehavior::kPython) {
                meta.sequence = result.snapshot_sequence;
            }
            meta.connection_generation = result.connection_generation;
            unified_detail::complete_freshness(meta, capabilities.telemetry_channel(semantic), now);
        };
        complete_meta(result.position_kp, TelemetrySemantic::kPositionKp);
        complete_meta(result.position_kd, TelemetrySemantic::kPositionKd);
        complete_meta(result.torque_kd, TelemetrySemantic::kTorqueKd);
        complete_meta(result.torque_limits, TelemetrySemantic::kTorqueLimits);
        complete_meta(result.motion_times, TelemetrySemantic::kMotionTimes);
        complete_meta(result.limit_compensations, TelemetrySemantic::kLimitCompensations);
        complete_meta(result.configured_angles, TelemetrySemantic::kConfiguredAngles);
        complete_meta(result.voltage_limits, TelemetrySemantic::kVoltageLimits);
        complete_meta(result.temperature_limits, TelemetrySemantic::kTemperatureLimits);
        complete_meta(result.configured_torques, TelemetrySemantic::kConfiguredTorques);
        complete_meta(result.angles, TelemetrySemantic::kAngles);
        complete_meta(result.measured_speeds, TelemetrySemantic::kMeasuredSpeeds);
        complete_meta(result.configured_speeds, TelemetrySemantic::kConfiguredSpeeds);
        complete_meta(result.configured_accelerations, TelemetrySemantic::kConfiguredAccelerations);
        complete_meta(result.currents, TelemetrySemantic::kCurrents);
        complete_meta(result.current_limits, TelemetrySemantic::kCurrentLimits);
        complete_meta(result.torques, TelemetrySemantic::kTorques);
        complete_meta(result.temperatures, TelemetrySemantic::kTemperatures);
        complete_meta(result.force, TelemetrySemantic::kForce);
        if (result.force) {
            unified_detail::complete_force_meta(*result.force, result.connection_generation, capabilities);
            observe_force_capabilities(*result.force);
        }
        complete_meta(result.faults, TelemetrySemantic::kFaults);
        complete_meta(result.voltages, TelemetrySemantic::kVoltages);
        complete_meta(result.stall_detection_times, TelemetrySemantic::kStallDetectionTimes);
        complete_meta(result.stall_thresholds, TelemetrySemantic::kStallThresholds);
        complete_meta(result.stall_hold_currents, TelemetrySemantic::kStallHoldCurrents);
        complete_meta(result.stall_hold_torques, TelemetrySemantic::kStallHoldTorques);
        if (!health.connected() || !health.session.open || !health.transport.connected() ||
            health.session.generation != cache_physical_generation_) {
            // A failed native receiver may already have cleared its projections.
            // Preserve the last retained evidence and invalidate it only once.
            invalidate_cache_locked();
            return result;
        }
        // A filtered wait can deliberately observe an older, non-command view.
        // A concurrent reader can also have published a newer snapshot first.
        if (!include_feedback || (cache_valid_ && cached_snapshot_.connection_generation == cache_generation_ &&
                                  cached_source_sequence_ && result.snapshot_sequence < *cached_source_sequence_)) {
            return result;
        }
        const bool changed = cached_source_sequence_ != result.snapshot_sequence || identity_changed_locked();
        if (changed) {
            snapshot_cv_.notify_all();
        }
        auto retained = result;
        unified_detail::shape_cached_samples(retained, capabilities);
        unified_detail::set_cached_generation(retained, cache_generation_);
        if (python) {
            // Invalidating on close must advance the published revision, not
            // the number of calls that happened to project a changed view.
            cache_revision_ = result.snapshot_sequence;
        } else if (!cache_valid_ || changed) {
            ++cache_revision_;
        }
        retained.snapshot_sequence = cache_revision_;
        cached_snapshot_ = std::move(retained);
        cached_source_sequence_ = result.snapshot_sequence;
        cache_valid_ = true;
        return result;
    }

    HandSnapshot HandDevice::get_cached_snapshot() const {
        const auto retained = [this] {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->state_.load(std::memory_order_acquire) != Impl::State::kReady) {
                impl_->invalidate_cache_locked();
            }
            return impl_->cached_snapshot_;
        };
        try {
            // This only projects native caches, never a device transaction.
            if (impl_->open_.load(std::memory_order_acquire)) {
                (void)impl_->snapshot();
            }
        } catch (const DeviceNotReadyError &) {
            // A concurrent transition owns invalidation under the same mutex.
            return retained();
        }
        return retained();
    }

    std::optional<HandSnapshot> HandDevice::cached_snapshot_if_changed(uint64_t generation, uint64_t revision) const {
        if (impl_->cache_unchanged(generation, revision)) {
            return std::nullopt;
        }
        auto latest = get_cached_snapshot();
        if (latest.connection_generation == generation && latest.snapshot_sequence == revision) {
            return std::nullopt;
        }
        return latest;
    }

    HandSnapshot HandDevice::wait_for_snapshot(const HandSnapshot &previous, std::chrono::milliseconds timeout) const {
        if (timeout.count() <= 0) {
            throw ValidationError("wait_for_snapshot timeout must be positive",
                                  {"wait_for_snapshot", unified_detail::model_name(impl_->config_.model)});
        }

        if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
            return wait_for_cached_snapshot(previous, timeout, true);
        }
        const auto changed = [&previous](const HandSnapshot &current) {
            return current.connection_generation != previous.connection_generation ||
                   current.snapshot_sequence != previous.snapshot_sequence;
        };
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        auto current = get_snapshot();
        while (!changed(current)) {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline) {
                return current;
            }

            std::unique_lock<std::mutex> wait_lock(impl_->snapshot_wait_mutex_);
            impl_->snapshot_cv_.wait_until(wait_lock, std::min(deadline, now + std::chrono::milliseconds{2}));
            wait_lock.unlock();
            current = get_snapshot();
        }
        return current;
    }

    HandSnapshot HandDevice::wait_for_cached_snapshot(const HandSnapshot &previous, std::chrono::milliseconds timeout,
                                                      bool wake_on_command_feedback) const {
        if (timeout.count() <= 0) {
            throw ValidationError("snapshot wait timeout must be positive");
        }
        if (impl_->config_.runtime_behavior != RuntimeBehavior::kPython) {
            if (!wake_on_command_feedback) {
                throw UnsupportedOperationError("filtered waits require the Python runtime policy");
            }
            return wait_for_snapshot(previous, timeout);
        }
        const auto deadline = runtime::deadline_after(timeout);
        const auto changed = [&previous, wake_on_command_feedback](const HandSnapshot &value) {
            return value.connection_generation != previous.connection_generation ||
                   (wake_on_command_feedback ? value.snapshot_sequence != previous.snapshot_sequence
                                             : value.snapshot_sequence > previous.snapshot_sequence);
        };
        // Filtered waits retain command feedback even when it cannot wake the waiter.
        if (!wake_on_command_feedback || !impl_->open_.load(std::memory_order_acquire)) {
            auto retained = get_cached_snapshot();
            if (!impl_->open_.load(std::memory_order_acquire)) {
                return retained;
            }
        }
        try {
            const auto context = impl_->capture_io("wait_for_snapshot");
            // The publication wait rechecks its sequence under the backend lock.
            if (!wake_on_command_feedback ||
                !impl_->cache_unchanged(previous.connection_generation, previous.snapshot_sequence)) {
                auto current = impl_->snapshot(wake_on_command_feedback);
                if (changed(current)) {
                    return current;
                }
            }
            context.backend->wait_publication(previous.snapshot_sequence, deadline, wake_on_command_feedback,
                                              [owner = impl_, epoch = context.generation] {
                                                  return owner->generation_.load(std::memory_order_acquire) == epoch &&
                                                         owner->open_.load(std::memory_order_acquire);
                                              });
            if (!impl_->open_.load(std::memory_order_acquire)) {
                return get_cached_snapshot();
            }
            auto current = impl_->snapshot(wake_on_command_feedback);
            // A timeout returns the latest cache, including retained command feedback.
            return changed(current) ? current : get_cached_snapshot();
        } catch (const DeviceNotReadyError &) {
            return get_cached_snapshot();
        }
    }

    void HandDevice::start_polling() {
        if (impl_->config_.runtime_behavior == RuntimeBehavior::kNative) {
            start_polling({PollingChannel{TelemetrySemantic::kAngles, impl_->config_.polling_interval}});
            return;
        }
        start_polling({});
    }

    void HandDevice::start_polling(const PollingPlan &requested) {
        if (requested.empty() && (impl_->config_.runtime_behavior == RuntimeBehavior::kPython ||
                                  impl_->config_.empty_polling_plan_disables)) {
            stop_polling();
            return;
        }
        impl_->assert_external_lifecycle();
        impl_->ensure_ready("start_polling");
        const std::lock_guard<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_);
        const auto context = impl_->capture("start_polling");
        const auto &capabilities = context.capabilities;
        auto plan = requested;
        if (plan.empty()) {
            plan.push_back({TelemetrySemantic::kAngles, impl_->config_.polling_interval});
        }

        auto queries = plan;
        if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
            queries = unified_detail::resolve_python_polling(plan, capabilities).queries;
        } else if (std::any_of(plan.begin(), plan.end(),
                               [](const auto &channel) { return !channel.force_fields.empty(); })) {
            throw PollingPlanError("force field intervals require the Python policy");
        }
        std::set<TelemetrySemantic> unique;
        for (const auto &channel : queries) {
            if (channel.angle_feedback != AngleFeedbackPolicy::kQueryOnly &&
                channel.angle_feedback != AngleFeedbackPolicy::kCommandFeedbackOnly &&
                channel.angle_feedback != AngleFeedbackPolicy::kAdaptive) {
                throw PollingPlanError("unknown angle feedback policy");
            }
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython &&
                channel.semantic == TelemetrySemantic::kAngles &&
                channel.angle_feedback == AngleFeedbackPolicy::kCommandFeedbackOnly) {
                const auto *command = capabilities.command(CommandSemantic::kAngles);
                if (!command || !command->returns_current_state) {
                    throw PollingPlanError("angle command does not return verified current state");
                }
            }
            if (channel.interval.count() <= 0) {
                throw PollingPlanError("polling intervals must be positive",
                                       {"start_polling", unified_detail::model_name(impl_->config_.model)});
            }
            if (!unique.insert(channel.semantic).second) {
                throw PollingPlanError("polling semantics must be unique",
                                       {"start_polling", unified_detail::model_name(impl_->config_.model)});
            }
            if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython &&
                std::find(capabilities.firmware_unsupported_telemetry.begin(),
                          capabilities.firmware_unsupported_telemetry.end(),
                          channel.semantic) != capabilities.firmware_unsupported_telemetry.end()) {
                throw PollingPlanError("firmware does not support requested polling channel");
            }
            if (!capabilities.supports(channel.semantic) ||
                (!impl_->config_.rs485 && impl_->config_.l6_protocol == L6Protocol::kClassic &&
                 impl_->config_.o6_protocol == O6Protocol::kClassic &&
                 !unified_detail::polling_supported(impl_->config_.model, channel.semantic))) {
                throw UnsupportedOperationError("configured telemetry is not supported for unified polling",
                                                {"start_polling", unified_detail::model_name(impl_->config_.model)});
            }
        }
        auto lease = impl_->begin_io(context, "start_polling");
        context.backend->start_polling(plan);
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        impl_->check_context(context, "start_polling");
        impl_->polling_plan_ = std::move(plan);
    }

    void HandDevice::stop_polling() {
        impl_->assert_external_lifecycle();
        impl_->ensure_ready("stop_polling");
        const std::lock_guard<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_);
        const auto context = impl_->capture("stop_polling");
        auto lease = impl_->begin_io(context, "stop_polling");
        if (impl_->config_.runtime_behavior == RuntimeBehavior::kPython) {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            impl_->check_context(context, "stop_polling");
            impl_->polling_plan_.reset();
        }
        context.backend->stop_polling();
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        impl_->check_context(context, "stop_polling");
        impl_->polling_plan_.reset();
    }

    void HandDevice::recover() {
        recover_for(impl_->config_.runtime_behavior == RuntimeBehavior::kPython ? impl_->config_.recovery_timeout
                                                                                : impl_->config_.shutdown_timeout);
    }

    void HandDevice::recover_for(std::chrono::milliseconds timeout) {
        if (timeout.count() <= 0) {
            throw ValidationError("recovery caller timeout must be positive");
        }
        impl_->assert_external_lifecycle();
        if (impl_->config_.runtime_behavior != RuntimeBehavior::kPython) {
            impl_->ensure_ready("recover");
        }
        const auto preparation_deadline = runtime::deadline_after(timeout);
        impl_->lifecycle(
            impl_, "recover", [owner = impl_, preparation_deadline] { owner->recover_backend(preparation_deadline); },
            preparation_deadline);
    }

    void HandDevice::Impl::recover_backend(runtime::Deadline caller_preparation_deadline) {
        auto *impl_ = this;
        impl_->retain_snapshot();
        const auto context = [&] {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->config_.runtime_behavior != RuntimeBehavior::kPython && !impl_->config_.auto_reconnect) {
                static_cast<void>(impl_->require_ready("recover"));
            } else if (!impl_->backend_ || !impl_->expected_identity_ ||
                       (impl_->state_ != Impl::State::kReady && impl_->state_ != Impl::State::kFaulted)) {
                throw DeviceNotReadyError("recover requires an initialized Ready or Faulted device");
            }
            return ExecutionContext{{impl_->backend_, impl_->generation_}, impl_->declared_capabilities_};
        }();
        auto &selected = *context.backend;
        // Check physical reset restrictions before ending the hand generation
        // or waiting for an outstanding write on a co-owned channel.
        if (impl_->shared_session_) {
            try {
                impl_->shared_session_->check_recovery_allowed();
            } catch (...) {
                rethrow_as_hand_error(std::current_exception(),
                                      {"recover", unified_detail::model_name(impl_->config_.model)},
                                      ErrorCode::kTransport);
            }
        }
        std::optional<PollingPlan> restore;
        runtime::CancellationToken rtu_recovery_token;
        DeviceIdentity expected_identity;
        {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (context.generation != impl_->generation_ || context.backend != impl_->backend_) {
                throw ClosedError("recovery generation ended before preparation");
            }
            restore = impl_->polling_plan_;
            expected_identity = ::linkerbot::hand::detail::checked_value(
                impl_->expected_identity_, "missing runtime state: impl_->expected_identity_");
            if (impl_->config_.rs485) {
                rtu_recovery_token = impl_->rtu_recovery_cancel_.emplace().token();
            }
            impl_->invalidate_commands("recover");
            ++impl_->generation_;
            impl_->state_.store(Impl::State::kRecovering, std::memory_order_release);
            impl_->open_.store(false, std::memory_order_release);
            impl_->identity_.reset();
            impl_->verified_capabilities_.reset();
            impl_->snapshot_sequence_ = 0;
        }
        impl_->snapshot_cv_.notify_all();
        impl_->stop_stream();
        context.backend->cancel_commands();
        // Drain composite facade operations before native recovery clears its
        // caches. A captured old request must pass its epoch check after taking
        // a lease, so it cannot start sending in the recovered runtime.
        const bool python = impl_->config_.runtime_behavior == RuntimeBehavior::kPython;
        const auto recovery_deadline = runtime::deadline_after(impl_->config_.recovery_timeout);
        const auto execution_deadline = python && !impl_->config_.rs485
                                            ? recovery_deadline
                                            : std::min(caller_preparation_deadline, recovery_deadline);
        const auto preparation_deadline = std::min({execution_deadline, caller_preparation_deadline,
                                                    runtime::deadline_after(impl_->config_.shutdown_timeout)});
        std::unique_lock<std::shared_timed_mutex> drain(impl_->io_mutex_, std::defer_lock);
        if (python) {
            while (!drain.try_lock()) {
                if (runtime::Clock::now() >= preparation_deadline) {
                    const std::lock_guard<std::mutex> lock(impl_->mutex_);
                    if (impl_->generation_ == context.generation + 1) {
                        impl_->state_.store(Impl::State::kFaulted, std::memory_order_release);
                    }
                    throw TimeoutError("recovery preparation did not drain before its deadline");
                }
                std::this_thread::sleep_for(std::chrono::milliseconds{1});
            }
        } else {
            drain.lock();
        }
        const auto recovery_generation = context.generation + 1;
        const auto previous_generation = selected.health().connection_generation;
        const auto declared = declared_capabilities(impl_->config_);

        if (python || impl_->config_.rs485) {
            selected.set_execution_deadline(execution_deadline);
        }
        struct ResetDeadline {
            unified_detail::DeviceBackend &backend;
            ~ResetDeadline() { backend.set_execution_deadline(runtime::Deadline::max()); }
        } reset_deadline{selected};
        impl_->rebind_deadline_ = std::min(execution_deadline, caller_preparation_deadline);
        auto retry_quiet = impl_->config_.recovery_quiet;
        std::exception_ptr last_error;
        for (uint32_t attempt = 0; attempt < impl_->config_.recovery_attempts; ++attempt) {
            try {
                if (python && attempt != 0) {
                    selected.wait_quiet(
                        retry_quiet, execution_deadline, [&] { return impl_->generation_ != recovery_generation; },
                        rtu_recovery_token);
                } else if (attempt != 0 && impl_->config_.recovery_backoff.count() > 0) {
                    const auto until =
                        std::min(runtime::deadline_after(impl_->config_.recovery_backoff), execution_deadline);
                    std::unique_lock lock(impl_->mutex_);
                    if (impl_->reconnect_cv_.wait_until(lock, until, [&] {
                            return impl_->reconnect_stop_ || impl_->generation_ != recovery_generation;
                        })) {
                        throw ClosedError("recovery was cancelled during backoff");
                    }
                }
                if (!python && runtime::Clock::now() >= execution_deadline) {
                    last_error = std::make_exception_ptr(TimeoutError("recovery execution deadline expired"));
                    break;
                }
                if (impl_->generation_.load(std::memory_order_acquire) != recovery_generation) {
                    throw ClosedError("recovery generation ended before attempt");
                }
                if (python && attempt == 0) {
                    selected.drain_sends(preparation_deadline);
                    if (runtime::Clock::now() >= preparation_deadline) {
                        throw TimeoutError("recovery preparation deadline expired");
                    }
                }
                if (!python || attempt == 0) {
                    selected.recover(execution_deadline, rtu_recovery_token);
                }
                if (impl_->generation_.load(std::memory_order_acquire) != recovery_generation) {
                    throw ClosedError("recovery generation ended during reconnect");
                }
                if (selected.health().connection_generation <= previous_generation) {
                    throw ProtocolError("backend recovery did not advance the connection generation",
                                        {"recover", unified_detail::model_name(impl_->config_.model)});
                }
                auto initialized = unified_detail::initialize_connection(selected, impl_->config_, declared,
                                                                         &expected_identity, "recover");
                if (impl_->generation_.load(std::memory_order_acquire) != recovery_generation) {
                    throw ClosedError("recovery generation ended before baseline publication");
                }
                if (python) {
                    // Restored polling belongs to Ready, not to the recovery budget.
                    selected.set_execution_deadline(runtime::Deadline::max());
                }
                if (restore) {
                    selected.start_polling(*restore);
                }
                const auto physical_generation = selected.health().session.generation;
                const std::lock_guard<std::mutex> lock(impl_->mutex_);
                if (impl_->generation_ != recovery_generation) {
                    throw ClosedError("recovery generation ended before Ready");
                }
                if (python && runtime::Clock::now() >= execution_deadline) {
                    throw TimeoutError("recovery execution deadline expired before Ready");
                }
                impl_->identity_ = std::move(initialized.identity);
                impl_->verified_capabilities_ = std::move(initialized.capabilities);
                // Advance the readable generation only after initialization state is installed.
                ++impl_->cache_generation_;
                if (python && impl_->identity_) {
                    ::linkerbot::hand::detail::checked_value(impl_->identity_, "missing initialized identity")
                        .meta.connection_generation = impl_->cache_generation_;
                }
                impl_->cache_physical_generation_ = physical_generation;
                impl_->cached_source_sequence_.reset();
                impl_->a30_mapping_unverified_ = false;
                impl_->reconnect_blocked_ = false;
                impl_->refresh_error_.reset();
                impl_->state_.store(Impl::State::kReady, std::memory_order_release);
                impl_->open_.store(true, std::memory_order_release);
                impl_->snapshot_cv_.notify_all();
                return;
            } catch (const ClosedError &) {
                last_error = std::current_exception();
                break;
            } catch (const IdentityMismatchError &error) {
                last_error = std::current_exception();
                const std::lock_guard lock(impl_->mutex_);
                impl_->reconnect_blocked_ = true;
                impl_->refresh_error_ = ErrorInfo{error.code(), error.what(), "IdentityMismatchError", error.context()};
                break;
            } catch (const ResponseTimeoutError &error) {
                last_error = std::current_exception();
                retry_quiet = std::max({impl_->config_.recovery_quiet,
                                        std::chrono::ceil<std::chrono::milliseconds>(error.response_window()),
                                        error.late_guard()});
            } catch (...) {
                last_error = std::current_exception();
                if (python) {
                    break;
                }
            }
            try {
                selected.stop_polling();
            } catch (...) {
                continue;
            }
        }
        const auto finish_recovery_failure = [&] {
            const std::lock_guard<std::mutex> lock(impl_->mutex_);
            if (impl_->generation_ == recovery_generation) {
                impl_->identity_.reset();
                impl_->verified_capabilities_.reset();
                if (impl_->reconnect_blocked_ || (!python && !impl_->config_.auto_reconnect)) {
                    impl_->polling_plan_.reset();
                }
                impl_->snapshot_sequence_ = 0;
                impl_->state_.store(Impl::State::kFaulted, std::memory_order_release);
            }
            impl_->snapshot_cv_.notify_all();
            impl_->stream_cv_.notify_all();
            std::rethrow_exception(last_error);
        };
        try {
            selected.stop_polling();
        } catch (...) {
            finish_recovery_failure();
        }
        finish_recovery_failure();
    }

    std::shared_ptr<EventQueue<HandEvent>> HandDevice::stream_handle(size_t max_size) {
        impl_->assert_external_lifecycle();
        impl_->ensure_ready("stream_handle");
        const std::lock_guard<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_);
        impl_->stop_stream();
        const std::lock_guard<std::mutex> lock(impl_->mutex_);
        static_cast<void>(impl_->require_ready("stream_handle"));
        auto queue = std::make_shared<EventQueue<HandEvent>>(max_size);
        {
            const std::lock_guard<std::mutex> stream_lock(impl_->stream_mutex_);
            impl_->event_queue_ = queue;
            impl_->stream_stop_.store(false, std::memory_order_release);
            impl_->stream_thread_ = std::thread([impl = impl_.get(), queue] { impl->run_stream(queue); });
        }
        return queue;
    }

    void HandDevice::stop_stream() {
        impl_->assert_external_lifecycle();
        const std::lock_guard<std::timed_mutex> lifecycle(impl_->lifecycle_mutex_);
        impl_->stop_stream();
    }

} // namespace linkerbot::hand
