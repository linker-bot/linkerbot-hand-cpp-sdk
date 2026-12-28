#include "detail/backend.hpp"

#ifdef LINKERBOT_HAND_HAS_RTU
#include "detail/cached_snapshot.hpp"
#include "detail/command_handle_access.hpp"
#include "detail/command_scheduler.hpp"
#include "detail/execution_gate.hpp"
#include "detail/force.hpp"
#include "detail/freshness.hpp"
#include "detail/modbus_profile.hpp"
#include "detail/modbus_session.hpp"
#include "detail/model_adapters.hpp"
#include "detail/python_state.hpp"
#include <atomic>
#include <cctype>
#include <condition_variable>
#include <linkerbot/hand/conversion.hpp>
#include <linkerbot/hand/modbus_device.hpp>
#include <linkerbot/hand/protocol/modbus_discovery.hpp>
#include <linkerbot/modbus/dispatcher.hpp>
#include <map>
#include <set>
#include <thread>
#include <unordered_map>
#endif

namespace linkerbot::hand::unified_detail {
#ifdef LINKERBOT_HAND_HAS_RTU
    namespace {
        using namespace std::chrono_literals;
        using Session = linkerbot::modbus::RtuSession;
        using T = TelemetrySemantic;
        using C = CommandSemantic;
        using runtime::Clock;
        using runtime::Deadline;

        template <typename Run> auto rtu_io(Run run) {
            try {
                return run();
            } catch (const linkerbot::serial::TimeoutError &error) {
                throw TimeoutError(error.what());
            } catch (const linkerbot::modbus::ExceptionResponse &error) {
                throw DeviceFaultError(error.what());
            } catch (const linkerbot::modbus::ProtocolError &error) {
                throw ProtocolError(error.what());
            } catch (const linkerbot::modbus::FaultedError &error) {
                throw TransportError(error.what());
            } catch (const linkerbot::serial::IOError &error) {
                throw TransportError(error.what());
            } catch (const linkerbot::serial::ClosedError &error) {
                throw ClosedError(error.what());
            } catch (const linkerbot::transport::CancelledError &error) {
                throw ClosedError(error.what());
            } catch (const std::invalid_argument &error) {
                throw ProtocolError(error.what());
            }
        }

    } // namespace

    std::shared_ptr<Session> session_for(const HandDeviceConfig &config) {
        const auto &serial = serial_config(config);
        if (serial.session) {
            return serial.session;
        }
        // Share one physical FIFO and serial port across different units.
        auto guard = serial.late_response_guard;
        if (!guard && config.runtime_behavior == RuntimeBehavior::kPython) {
            guard = 200ms;
        }
        linkerbot::modbus::RtuConfig options;
        options.serial.port = config.interface_name;
        options.serial.baud_rate = serial.baudrate;
        options.serial.data_bits = serial.data_bits;
        using linkerbot::serial::Parity;
        using linkerbot::serial::StopBits;
        if (serial.parity != 'N' && serial.parity != 'E' && serial.parity != 'O') {
            throw ValidationError("unsupported serial parity");
        }
        if (serial.stop_bits != 1 && serial.stop_bits != 2) {
            throw ValidationError("unsupported serial stop bits");
        }
        options.serial.parity = serial.parity == 'N'   ? Parity::kNone
                                : serial.parity == 'E' ? Parity::kEven
                                                       : Parity::kOdd;
        options.serial.stop_bits = serial.stop_bits == 1 ? StopBits::kOne : StopBits::kTwo;
        if (serial.rts_high_during_send) {
            options.serial.rs485 = linkerbot::serial::Rs485Mode::kKernel;
            options.serial.rts_high_during_send = *serial.rts_high_during_send;
        }
        options.inter_frame = serial.inter_frame;
        options.late_response_guard = guard;
        // Match the transport's explicit default before RtuSession rounds it
        // to whole microseconds (e.g. 35 / 9600 seconds on an 8N1 line).
        const auto gap = serial.inter_frame.value_or(rtu_io([&] {
            using namespace std::chrono;
            return ceil<nanoseconds>(duration<double>(linkerbot::modbus::RtuSchedule(options.serial).inter_frame_s()));
        }));
        auto settings = std::make_tuple(serial.baudrate, serial.data_bits, serial.parity, serial.stop_bits,
                                        serial.rts_high_during_send, gap, guard);
        struct Entry {
            decltype(settings) line;
            std::weak_ptr<Session> session;
        };
        static std::mutex mutex;
        static std::map<std::string, Entry> lines;
        std::error_code error;
        const auto path = std::filesystem::canonical(config.interface_name, error);
        auto key = error ? config.interface_name : path.string();
#ifdef _WIN32
        if (key.rfind("\\\\.\\", 0) == 0) {
            key.erase(0, 4);
        }
        std::transform(key.begin(), key.end(), key.begin(),
                       [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
#endif
        const std::lock_guard lock(mutex);
        for (auto it = lines.begin(); it != lines.end();) {
            it = it->second.session.expired() ? lines.erase(it) : std::next(it);
        }
        if (const auto found = lines.find(key); found != lines.end()) {
            if (auto existing = found->second.session.lock()) {
                if (found->second.line != settings) {
                    throw ValidationError("RS485 line already has different serial settings");
                }
                return existing;
            }
        }
        auto session = rtu_io([&] { return Session::create(options); });
        lines.insert_or_assign(key, Entry{settings, session});
        return session;
    }

    namespace {
        std::shared_ptr<void> claim_station(const std::shared_ptr<Session> &session, uint8_t unit) {
            struct Stations {
                std::mutex mutex;
                std::unordered_map<const Session *, std::set<uint8_t>> active;
            };
            struct Lease {
                std::shared_ptr<Stations> registry;
                std::shared_ptr<Session> session;
                uint8_t unit;
                bool held = false;
                ~Lease() {
                    if (!held) {
                        return;
                    }
                    std::lock_guard lock(registry->mutex);
                    auto it = registry->active.find(session.get());
                    it->second.erase(unit);
                    if (it->second.empty()) {
                        registry->active.erase(it);
                    }
                }
            };
            static auto registry = std::make_shared<Stations>();
            auto lease = std::make_shared<Lease>(Lease{registry, session, unit});
            {
                const std::lock_guard lock(registry->mutex);
                if (!registry->active[session.get()].insert(unit).second) {
                    throw DeviceNotReadyError("RS485 unit is already open in this session");
                }
                lease->held = true;
            }
            return lease;
        }

        template <typename Sample> Sample raw_sample(const modbus::Words &values) {
            Sample result;
            result.raw.assign(values.begin(), values.end());
            return result;
        }

        class ModbusBackend final : public DeviceBackend {
        public:
            explicit ModbusBackend(const HandDeviceConfig &config)
                : config_(config), caps_(declared_capabilities(config)), state_(config), session_(session_for(config)),
                  unit_(static_cast<uint8_t>(config.address.value_or(1))), station_(claim_station(session_, unit_)),
                  registers_(session_, unit_, model_spelling(config.model),
                             config.side == HandSide::kLeft ? IdentitySide::kLeft : IdentitySide::kRight) {}

            ~ModbusBackend() override { close(); }
            void set_python_health(const std::shared_ptr<PythonHealthMetrics> &health) override {
                state_.set_health(health);
            }
            void set_python_capabilities(const DeviceCapabilities &caps) override { state_.configure(caps); }
            void finish_initialization() override { state_.initialized(); }

            DeviceIdentity initialize_identity(HandSide side, std::chrono::milliseconds timeout) override {
                const auto &serial = serial_config(config_);
                const auto admission = std::chrono::ceil<std::chrono::milliseconds>(
                    serial.acquire_timeout.value_or(config_.runtime_behavior == RuntimeBehavior::kPython ? 1s : 0s));
                return read_identity(side, timeout, bounded(admission + timeout));
            }

            DeviceIdentity verify_identity(HandSide side, std::chrono::milliseconds timeout) override {
                // Active reads include the gate and bus wait in the caller's budget.
                return read_identity(side, timeout, bounded(timeout));
            }

            DeviceIdentity read_identity(HandSide side, std::chrono::milliseconds timeout, Deadline deadline) {
                const auto &serial = serial_config(config_);
                const auto token = cancellation();
                auto lease = gate_->acquire(false, deadline, token);
                auto reading = rtu_response(timeout, [&] {
                    return registers_.identify({deadline, token, timeout, serial.acquire_timeout, serial.send_timeout});
                });
                auto identity = modbus::device_identity(config_.model, unit_, reading, side);
                identity.meta = metadata(T::kAngles);
                identity.meta.sequence = state_.publish("python/identity", publication(identity, identity.meta));
                return identity;
            }

            CommandHandle submit(const CommandRequest &request) override {
                const auto &serial = serial_config(config_);
                static std::atomic<uint64_t> direct_id{1};
                const auto family =
                    request.operation ? CommandFamily::kDiscreteOperation : command_family(request.semantic);
                auto handle = request.completion ? *request.completion
                                                 : CommandHandle(direct_id++, family, AckSupport::kRequired);
                const auto window = response_window();
                const auto admission = std::chrono::ceil<std::chrono::milliseconds>(
                    serial.acquire_timeout.value_or(config_.runtime_behavior == RuntimeBehavior::kPython ? 1s : 0s));
                const auto deadline = std::min(request.deadline.value_or(Deadline::max()), bounded(admission + window));
                const auto token = request.completion ? request.cancellation : cancellation();
                const auto lease = request.execution_lease
                                       ? request.execution_lease
                                       : gate_->acquire(true, deadline, token, request.generation_valid);
                token.throw_if_cancelled();
                if (request.generation_valid && !request.generation_valid()) {
                    throw ClosedError("RS485 command generation ended");
                }
                const auto started = Clock::now();
                auto result = rtu_io([&] {
                    if (request.operation) {
                        if (*request.operation != DeviceOperation::kClearFaults) {
                            throw UnsupportedOperationError("operation is unavailable on this Modbus hand");
                        }
                        return registers_.clear_faults(
                            {deadline, token, window, serial.acquire_timeout, serial.send_timeout});
                    }
                    const auto entry =
                        std::find_if(std::begin(kModbusCommands), std::end(kModbusCommands),
                                     [&](const auto &entry) { return entry.second == request.semantic; });
                    if (entry == std::end(kModbusCommands)) {
                        throw UnsupportedOperationError("command is unavailable on this Modbus hand");
                    }
                    return registers_.write(entry->first, {request.raw_values.begin(), request.raw_values.end()},
                                            {deadline, token, window, serial.acquire_timeout, serial.send_timeout});
                });
                if (result.request_dispatched) {
                    if (request.dispatched) {
                        request.dispatched(1, result.completed_at);
                    } else {
                        command_detail::CommandHandleAccess::mark_dispatched(handle, 1, result.completed_at);
                    }
                }
                rtu_response(window, [&] { result.rethrow_if_error(); });
                if (request.acknowledged) {
                    request.acknowledged();
                } else {
                    command_detail::CommandHandleAccess::mark_acknowledged(handle);
                }
                state_.health_metrics().completed(started, result.completed_at);
                return handle;
            }

            CommandHandle operate(DeviceOperation operation, std::chrono::milliseconds timeout) override {
                CommandRequest request;
                request.operation = operation;
                request.timeout = timeout;
                return submit(request);
            }

            TelemetrySample read(T semantic, std::chrono::milliseconds timeout) override {
                return read_value(semantic, bounded(timeout), false, state_.poll_revision());
            }

            TelemetrySample initialize_read(T semantic, std::chrono::milliseconds) override {
                return read(semantic, response_window());
            }

            HandSnapshot snapshot(Model model, HandSide side, const DeviceCapabilities &caps) const override {
                return filtered_snapshot(model, side, caps, true);
            }

            HandSnapshot filtered_snapshot(Model, HandSide, const DeviceCapabilities &caps,
                                           bool include_feedback) const override {
                HandSnapshot result;
                result.model = caps.model;
                result.side = caps.side;
                result.captured_at = Clock::now();
                const auto view = state_.view(include_feedback);
                visit_snapshot_samples(result, [&](auto &target, T semantic) {
                    if (const auto value = view.samples.find(state_.domain(semantic)); value != view.samples.end()) {
                        using Sample = typename std::decay_t<decltype(target)>::value_type;
                        if (auto sample =
                                std::get_if<Sample>(&std::any_cast<const TelemetrySample &>(value->second.value))) {
                            target = *sample;
                        }
                    }
                });
                for (const auto semantic : {T::kForceFns, T::kForceFts, T::kForceFds, T::kForcePx}) {
                    if (const auto value = view.samples.find(state_.domain(semantic)); value != view.samples.end()) {
                        if (!result.force) {
                            result.force.emplace();
                        }
                        merge_force_samples(*result.force, std::get<ForceSample>(std::any_cast<const TelemetrySample &>(
                                                               value->second.value)));
                    }
                }
                state_.project(result, view, caps);
                // Project received values before shaping unread cache entries with invalid zeros.
                project_joints(result, caps);
                shape_cached_samples(result, caps);
                set_cached_generation(result, connection_generation());
                return result;
            }

            HandHealth health() const override {
                const auto line = session_->health();
                HandHealth value;
                value.connection_generation = line.generation + logical_recoveries_.load();
                value.session.open = line.open;
                value.session.generation = line.generation;
                value.transport.generation = line.generation;
                value.reconnect_count = line.recoveries;
                if (line.recovering) {
                    value.connection_state = ConnectionState::kReconnecting;
                    value.transport.state = can::TransportState::kStarting;
                } else if (line.faulted) {
                    value.connection_state = ConnectionState::kFaulted;
                    value.transport.state = can::TransportState::kFaulted;
                } else if (line.open) {
                    value.connection_state = ConnectionState::kConnected;
                    value.transport.state = can::TransportState::kOpen;
                }
                state_.project_health(value);
                return value;
            }
            uint64_t connection_generation() const override {
                return session_->health().generation + logical_recoveries_.load();
            }
            bool cache_unchanged(uint64_t revision, uint64_t physical_generation) const override {
                const auto line = session_->health();
                return line.open && !line.recovering && !line.faulted && line.generation == physical_generation &&
                       state_.unchanged(revision);
            }
            void wait_publication(uint64_t sequence, Deadline deadline, bool feedback,
                                  const std::function<bool()> &valid) const override {
                state_.wait(sequence, deadline, feedback, valid);
            }

            void start_polling(const PollingPlan &plan) override {
                const std::lock_guard lifecycle(poll_lifecycle_mutex_);
                if (!state_.replace(plan)) {
                    return;
                }
                std::lock_guard lock(poll_mutex_);
                ++poll_revision_;
                if (!poll_.joinable() && state_.next_poll()) {
                    polling_ = true;
                    poll_ = std::thread([this] { run_polls(); });
                }
                changed_.notify_one();
            }
            void stop_polling() override {
                const std::lock_guard lifecycle(poll_lifecycle_mutex_);
                {
                    std::lock_guard lock(poll_mutex_);
                    polling_ = false;
                    changed_.notify_one();
                }
                if (poll_.joinable()) {
                    poll_.join();
                }
                state_.stop_polling();
            }
            void stop_admission() override { cancel_commands(); }
            void cancel_commands() override {
                std::atomic_load(&cancellation_)->cancel();
                state_.stop();
            }
            void resume_admission() override {
                std::atomic_store(&cancellation_, std::make_shared<transport::CancellationSource>());
                state_.resume();
            }
            void close() override {
                cancel_commands();
                stop_polling();
            }
            void recover(Deadline deadline, runtime::CancellationToken cancellation) override {
                stop_polling();
                const auto old = session_->health();
                if (old.faulted || !old.open) {
                    recover_line(old.generation, deadline, cancellation);
                }
                ++logical_recoveries_;
                std::atomic_store(&cancellation_, std::make_shared<transport::CancellationSource>());
                state_.reset();
            }
            void set_execution_deadline(Deadline deadline) override { limit_ = deadline; }
            void drain_sends(Deadline deadline) override { const auto lease = gate_->acquire(true, deadline); }
            std::shared_ptr<void> prepare_command(runtime::CancellationToken token,
                                                  const std::function<bool()> &valid) override {
                return gate_->acquire(true, limit_.load(), token, valid);
            }
            void wait_quiet(std::chrono::milliseconds quiet, Deadline deadline, const std::function<bool()> &cancelled,
                            runtime::CancellationToken cancellation) override {
                const auto until = Clock::now() + quiet;
                while (Clock::now() < until) {
                    if (cancelled && cancelled()) {
                        throw ClosedError("RS485 recovery was cancelled");
                    }
                    if (Clock::now() >= deadline) {
                        throw TimeoutError("RS485 recovery quiet window expired");
                    }
                    std::this_thread::sleep_until(std::min({until, deadline, Clock::now() + 5ms}));
                }
                const auto line = session_->health();
                if (line.faulted && Clock::now() < deadline && (!cancelled || !cancelled())) {
                    recover_line(line.generation, deadline, cancellation);
                }
            }
            bool disconnected() const override {
                const auto line = session_->health();
                return line.faulted || !line.open;
            }
            void assert_external_lifecycle() const override {}

        private:
            void recover_line(uint64_t generation, Deadline deadline, runtime::CancellationToken cancellation) {
                rtu_io([&] {
#ifdef LINKERBOT_RTU_HAS_RECOVER_UNTIL
                    return session_->recover_until(generation, deadline, cancellation);
#else
                    // Preserve the supported older standalone Transport build.
                    cancellation.throw_if_cancelled();
                    if (Clock::now() >= deadline)
                        throw TimeoutError("RS485 recovery deadline expired");
                    return session_->recover(generation);
#endif
                });
            }

            Deadline bounded(std::chrono::milliseconds timeout) const {
                return std::min(runtime::deadline_after(timeout), limit_.load());
            }
            std::chrono::milliseconds response_window() const { return config_.response_timeout.value_or(200ms); }
            template <typename Run> auto rtu_response(std::chrono::milliseconds window, Run run) -> decltype(run()) {
                try {
                    return rtu_io([&] {
                        try {
                            return run();
                        } catch (const linkerbot::modbus::ResponseTimeout &error) {
                            throw ResponseTimeoutError(error.what(), {}, window, config_.recovery_quiet);
                        }
                    });
                } catch (const ResponseTimeoutError &) {
                    throw;
                } catch (const TimeoutError &error) {
                    if (session_->health().faulted) {
                        throw ResponseTimeoutError(error.what(), {}, window, config_.recovery_quiet);
                    }
                    throw;
                }
            }
            runtime::CancellationToken cancellation() const { return std::atomic_load(&cancellation_)->token(); }
            SampleMeta metadata(T semantic) {
                runtime::Sample sample;
                sample.received_at = Clock::now();
                sample.device_generation = connection_generation();
                sample.valid = true;
                return object_metadata(sample, caps_, semantic);
            }
            template <typename Value> static runtime::Sample publication(Value value, const SampleMeta &meta) {
                return {std::move(value),
                        true,
                        detail::checked_value(meta.collected_at, "missing Modbus collection time"),
                        meta.connection_generation,
                        meta.connection_generation,
                        meta.sequence,
                        protocol::Origin::response};
            }
            TelemetrySample read_value(T semantic, Deadline deadline, bool polling, uint64_t plan) {
                const auto started = Clock::now();
                const auto token = cancellation();
                try {
                    auto sample = rtu_response(std::min(response_window(), runtime::remaining(deadline)),
                                               [&] { return acquire(semantic, deadline, token); });
                    auto meta = metadata(semantic);
                    std::visit([&](auto &value) { value.meta = meta; }, sample);
                    if (auto angles = std::get_if<AngleSample>(&sample)) {
                        angles->meta.within_declared_range = raw_angles_within_declared_range(angles->raw, caps_);
                    }
                    if (auto force = std::get_if<ForceSample>(&sample)) {
                        for (auto &field : force->fields) {
                            field.meta = meta;
                        }
                    }
                    const auto sequence = state_.publish(state_.domain(semantic), publication(sample, meta));
                    std::visit([&](auto &value) { value.meta.sequence = sequence; }, sample);
                    if (auto force = std::get_if<ForceSample>(&sample)) {
                        for (auto &field : force->fields) {
                            field.meta.sequence = sequence;
                        }
                    }
                    state_.health_metrics().completed(
                        started, detail::checked_value(meta.collected_at, "missing Modbus collection time"));
                    if (state_.read_succeeded(semantic, polling, plan)) {
                        std::lock_guard lock(poll_mutex_);
                        ++poll_revision_;
                        changed_.notify_all();
                    }
                    return sample;
                } catch (const HandError &error) {
                    state_.read_failed(semantic, true, error, polling, plan);
                    throw;
                }
            }
            TelemetrySample acquire(T semantic, Deadline deadline, runtime::CancellationToken token) {
                const auto &serial = serial_config(config_);
                if (!caps_.supports(semantic)) {
                    throw UnsupportedOperationError("unsupported Modbus telemetry");
                }
                if (semantic == T::kForce) {
                    auto matrices = registers_.read_tactile(
                        {deadline, token, {}, serial.acquire_timeout, serial.send_timeout}, serial.matrix_size,
                        [&] { return gate_->acquire(false, deadline, token); }, response_window());
                    ForceSample sample;
                    ForceFieldSample field;
                    field.name = "fn";
                    const auto *channel = caps_.telemetry_channel(T::kForce);
                    const auto &fingers = channel->channels;
                    field.sensor_names.assign(fingers.begin(), fingers.end());
                    field.units.assign(fingers.size(), channel->raw_unit
                                                           ? std::optional<std::string>{*channel->raw_unit}
                                                           : std::nullopt);
                    field.encodings.assign(fingers.size(), std::string(channel->raw_encoding));
                    if (channel->raw_scale_note) {
                        field.scale_note = std::string(*channel->raw_scale_note);
                    }
                    for (size_t i = 0; i < matrices.size(); ++i) {
                        sample.matrix_shapes.push_back({matrices[i].size(), matrices[i].front().size()});
                        std::vector<ForceValue> flattened;
                        for (const auto &row : matrices[i]) {
                            for (const auto value : row) {
                                flattened.emplace_back(static_cast<int64_t>(value));
                            }
                        }
                        field.raw.emplace_back(std::move(flattened));
                    }
                    sample.fields.push_back(std::move(field));
                    return sample;
                }
                const auto entry = std::find_if(std::begin(kModbusReads), std::end(kModbusReads),
                                                [&](const auto &entry) { return entry.second == semantic; });
                if (entry == std::end(kModbusReads)) {
                    throw UnsupportedOperationError("unsupported Modbus telemetry");
                }
                const auto lease = gate_->acquire(false, deadline, token);
                const auto values = registers_.read(
                    entry->first, {deadline, token, response_window(), serial.acquire_timeout, serial.send_timeout});
                switch (semantic) {
                case T::kAngles: {
                    auto value = raw_sample<AngleSample>(values);
                    value.percent = raw_angles_to_percent(value.raw, caps_);
                    value.physical_rad = raw_angles_to_physical_rad(value.raw, caps_);
                    return value;
                }
                case T::kFaults: {
                    FaultSample value;
                    value.raw_registers = values;
                    for (const auto word : values) {
                        const auto raw = static_cast<uint8_t>(word);
                        value.raw.push_back(raw);
                        value.statuses.push_back(decode_fault_status(raw, config_.model == Model::kL20 ? 0xff : 0));
                    }
                    return value;
                }
                case T::kMeasuredSpeeds:
                    return raw_sample<MeasuredSpeedSample>(values);
                case T::kConfiguredSpeeds:
                    return raw_sample<ConfiguredSpeedSample>(values);
                case T::kConfiguredAngles:
                    return raw_sample<ConfiguredAngleSample>(values);
                case T::kConfiguredTorques:
                    return raw_sample<ConfiguredTorqueSample>(values);
                case T::kTorques:
                    return raw_sample<TorqueSample>(values);
                case T::kCurrents:
                    return raw_sample<CurrentSample>(values);
                case T::kCurrentLimits:
                    return raw_sample<CurrentLimitSample>(values);
                case T::kTemperatures:
                    return raw_sample<TemperatureSample>(values);
                case T::kTemperatureLimits:
                    return raw_sample<TemperatureLimitSample>(values);
                case T::kStallThresholds:
                    return raw_sample<StallThresholdSample>(values);
                case T::kStallDetectionTimes:
                    return raw_sample<StallDetectionTimeSample>(values);
                case T::kStallHoldTorques:
                    return raw_sample<StallHoldTorqueSample>(values);
                case T::kForceFns:
                case T::kForceFts:
                case T::kForceFds:
                case T::kForcePx: {
                    ForceSample sample;
                    ForceFieldSample field;
                    field.name = entry->first + 6;
                    field.query_channel = semantic;
                    const auto *channel = caps_.telemetry_channel(semantic);
                    const auto &fingers = channel->channels;
                    field.sensor_names.assign(fingers.begin(), fingers.end());
                    field.units.assign(fingers.size(), channel->raw_unit
                                                           ? std::optional<std::string>{*channel->raw_unit}
                                                           : std::nullopt);
                    field.encodings.assign(fingers.size(), std::string(channel->raw_encoding));
                    if (channel->raw_scale_note) {
                        field.scale_note = std::string(*channel->raw_scale_note);
                    }
                    for (const auto value : values) {
                        field.raw.emplace_back(std::vector<ForceValue>{ForceValue{static_cast<int64_t>(value)}});
                    }
                    sample.fields.push_back(std::move(field));
                    return sample;
                }
                default:
                    throw UnsupportedOperationError("unsupported Modbus telemetry");
                }
            }
            void run_polls() {
                std::unique_lock lock(poll_mutex_);
                while (polling_) {
                    const auto next = state_.next_poll();
                    const auto revision = poll_revision_;
                    const auto changed = [&] { return !polling_ || revision != poll_revision_; };
                    if (!next) {
                        changed_.wait(lock, changed);
                        continue;
                    }
                    if (changed_.wait_until(lock, *next, changed)) {
                        continue;
                    }
                    const auto ticket = state_.take_poll();
                    lock.unlock();
                    if (ticket && state_.poll_needed(*ticket)) {
                        try {
                            auto budget = response_window();
                            if (ticket->semantic == T::kForce) {
                                budget *= registers_.tactile_max_exchanges(serial_config(config_).matrix_size);
                            }
                            budget += 1s;
                            (void)read_value(ticket->semantic, bounded(budget), true, ticket->plan);
                        } catch (const std::exception &) {
                            if (session_->health().faulted || cancellation().cancelled()) {
                                return;
                            }
                        }
                    }
                    lock.lock();
                }
            }

            HandDeviceConfig config_;
            DeviceCapabilities caps_;
            PythonState state_;
            std::shared_ptr<Session> session_;
            uint8_t unit_;
            std::shared_ptr<void> station_;
            modbus::RegisterDevice registers_;
            std::shared_ptr<ExecutionGate> gate_ = std::make_shared<ExecutionGate>();
            std::shared_ptr<transport::CancellationSource> cancellation_ =
                std::make_shared<transport::CancellationSource>();
            std::atomic<Deadline> limit_{Deadline::max()};
            std::atomic<uint64_t> logical_recoveries_{0};
            // Only controllers own/join poll_. The worker never takes this
            // lifecycle lock and can reacquire poll_mutex_ while being joined.
            std::mutex poll_lifecycle_mutex_;
            std::mutex poll_mutex_;
            std::condition_variable changed_;
            uint64_t poll_revision_ = 0;
            bool polling_ = false;
            std::thread poll_;
        };
    } // namespace
#endif

    std::unique_ptr<DeviceBackend> make_modbus_backend(const HandDeviceConfig &config) {
#ifdef LINKERBOT_HAND_HAS_RTU
        return std::make_unique<ModbusBackend>(config);
#else
        (void)config;
        throw UnsupportedOperationError("Hand C++ was built without Modbus RTU");
#endif
    }
} // namespace linkerbot::hand::unified_detail
