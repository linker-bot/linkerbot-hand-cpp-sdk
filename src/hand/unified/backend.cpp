#include "detail/backend.hpp"
#include "../detail/checked_optional.hpp"
#include "../detail/hop_can_mode.hpp"
#include "../discovery/l30_peer.hpp"
#include "detail/cached_snapshot.hpp"
#include "detail/common.hpp"
#include "detail/connection_initializer.hpp"
#include "detail/force.hpp"
#include "detail/python_stage_scheduling.hpp"
#include "detail/python_state.hpp"
#include "detail/python_transactions.hpp"
#include "detail/read_coordinator.hpp"
#include <linkerbot/hand/o30/v25.hpp>

#include "detail/command_handle_access.hpp"
#include "detail/command_scheduler.hpp"
#include "detail/dispatch_guard.hpp"
#include "detail/execution_gate.hpp"
#include "detail/freshness.hpp"
#include "detail/model_adapters.hpp"
#include "detail/object_device.hpp"
#include "detail/runtime_access.hpp"

#include <algorithm>
#include <atomic>
#include <exception>
#include <limits>
#include <memory>
#include <mutex>
#include <type_traits>
#include <utility>

#include <linkerbot/hand/conversion.hpp>
#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/l6/torque.hpp>
#include <linkerbot/hand/protocol/hop_objects.hpp>
#include <linkerbot/transport/session.hpp>
#ifdef __linux__
#include <linkerbot/can/socketcan_transport.hpp>
#endif

namespace linkerbot::hand::unified_detail {
    namespace {
        [[nodiscard]] uint64_t next_command_id() {
            static std::atomic<uint64_t> next{1};
            return next.fetch_add(1, std::memory_order_relaxed);
        }

        template <typename Device> void recover_device(Device &device) { device.recover(); }

        void recover_device(l30::L30 &device) { device.runtime()->recover(); }

        template <typename Device, size_t JointCount> class ModelBackend;

        template <typename Device, size_t JointCount> class ModelBackend final : public DeviceBackend {
        public:
            explicit ModelBackend(std::unique_ptr<Device> device, std::shared_ptr<transport::Session> owned_session,
                                  const HandDeviceConfig &config)
                : config_(config), capabilities_(declared_capabilities(config)), device_(std::move(device)),
                  owned_session_(std::move(owned_session)), execution_gate_(std::make_shared<ExecutionGate>()),
                  dispatch_guard_(std::make_shared<DispatchGuard>()) {
                if (config_.runtime_behavior == RuntimeBehavior::kPython) {
                    RuntimeAccess::resume_endpoint(*device_->runtime());
                    python_ = std::make_shared<PythonState>(config_);
                    RuntimeAccess::set_publication_handler(
                        *device_->runtime(),
                        [state = python_](const std::string &domain, const runtime::Sample &sample) {
                            state->publish(domain, sample);
                        });
                    reads_ = std::make_unique<ReadCoordinator<ReadValue>>(config_.read_waiter_capacity);
                    return;
                }
                RuntimeAccess::set_polling_gate(*device_->runtime(), [gate = execution_gate_, guard = dispatch_guard_](
                                                                         runtime::CancellationToken token) {
                    auto lease = gate->acquire(false, runtime::Deadline::max(), token);
                    guard->wait(runtime::Deadline::max(), token);
                    return lease;
                });
            }

            void set_angle_dispatch(AngleReady ready, RunAngle run) override {
                angle_ready_ = std::move(ready);
                run_angle_ = std::move(run);
            }

            ~ModelBackend() override {
                if (python_) {
                    python_->stop();
                    RuntimeAccess::set_publication_handler(*device_->runtime(), {});
                }
                reads_closing_.store(true, std::memory_order_release);
                ++read_epoch_;
                if (reads_) {
                    reads_->invalidate();
                    device_->runtime()->cancel_all();
                    reads_.reset();
                }
            }

            [[nodiscard]] CommandHandle submit(const CommandRequest &request) override {
                const auto *capability = capabilities_.command(request.semantic);
                if (request.operation ? !capabilities_.supports(*request.operation) : !capability) {
                    throw UnsupportedOperationError("command or operation is not supported by this device");
                }
                if (request.timeout.count() <= 0) {
                    throw ValidationError("command timeout must be positive");
                }
                if (!request.operation) {
                    static_cast<void>(validate_command_values(request.raw_values, *capability));
                }

                auto handle =
                    request.completion
                        ? *request.completion
                        : CommandHandle{
                              next_command_id(),
                              request.operation ? CommandFamily::kDiscreteOperation : command_family(request.semantic),
                              request.operation
                                  ? (request.ack_expectation == AckExpectation::kRequired ? AckSupport::kRequired
                                                                                          : AckSupport::kUnsupported)
                                  : capability->ack_support,
                              request.ack_expectation};
                const auto deadline = request.deadline ? *request.deadline : runtime::deadline_after(request.timeout);
                auto lease = request.execution_lease ? request.execution_lease
                                                     : execution_gate_->acquire(true, deadline, request.cancellation,
                                                                                request.generation_valid);
                if (request.generation_valid && !request.generation_valid()) {
                    throw ClosedError("command generation ended before execution");
                }
                dispatch_guard_->wait(deadline, request.cancellation, request.generation_valid);
                std::chrono::milliseconds settle{0};
                if constexpr (std::is_same_v<Device, l6::L6>) {
                    if (!request.operation && request.semantic == CommandSemantic::kTorques) {
                        const auto delays = l6::Torque::settling_delays(request.raw_values);
                        dispatch_guard_->reserve(runtime::Clock::now() + delays.first);
                        dispatch_guard_->wait(deadline, request.cancellation, request.generation_valid);
                        settle = delays.second;
                    }
                }
                struct Progress {
                    std::mutex mutex;
                    uint64_t sent = 0;
                    bool active = true;
                    std::optional<runtime::Deadline> publish_before_dispatch;
                };
                // L30 writes these targets without an ACK. Its managers publish
                // the local configuration after the send completes.
                const bool has_command_cache = std::is_same_v<Device, l30::L30> && !request.operation &&
                                               (request.semantic == CommandSemantic::kSpeeds ||
                                                request.semantic == CommandSemantic::kCurrentLimits);
                auto dispatch = [handle, callback = request.dispatched](uint64_t frames, runtime::Deadline at) mutable {
                    if (callback) {
                        callback(frames, at);
                    } else {
                        command_detail::CommandHandleAccess::mark_dispatched(handle, frames, at);
                    }
                };
                auto progress = std::make_shared<Progress>();
                auto observe = [progress, handle, request, deadline, dispatch, has_command_cache,
                                guard = dispatch_guard_,
                                settle](const transport::SendResult &sent, bool final_send) mutable {
                    const std::lock_guard<std::mutex> lock(progress->mutex);
                    command_detail::CommandHandleAccess::record_send_result(handle, sent);
                    if (settle.count() > 0) {
                        if (sent.outcome == transport::SendOutcome::dispatched && !sent.error && sent.completed_at) {
                            guard->finish_send(*sent.completed_at + settle);
                        } else {
                            guard->finish_send();
                        }
                    }
                    if (!progress->active || handle.done()) {
                        return;
                    }
                    progress->sent += sent.sent_frames;
                    command_detail::CommandHandleAccess::record_sent(handle, progress->sent);
                    if (!final_send || sent.outcome != transport::SendOutcome::dispatched || sent.error ||
                        !sent.completed_at || *sent.completed_at >= deadline || runtime::Clock::now() >= deadline ||
                        (request.generation_valid && !request.generation_valid() &&
                         !(request.delivery && request.delivery->preserved()))) {
                        return;
                    }
                    if (has_command_cache) {
                        progress->publish_before_dispatch = *sent.completed_at;
                    } else {
                        dispatch(progress->sent, *sent.completed_at);
                    }
                };
                // An object write on Classic CAN dispatches on the last range.
                auto final_send = [this, operation = request.operation](const runtime::TransactionPlan &plan) {
                    if constexpr (std::is_same_v<Device, ObjectDevice>) {
                        if (plan.frames.empty()) {
                            return false;
                        }
                        const auto &data = plan.frames.back().data;
                        if (config_.model == Model::kO30) {
                            if (operation == DeviceOperation::kSaveParameters) {
                                return true;
                            }
                            if (operation == DeviceOperation::kForceSetAngles &&
                                data[0] != o30::protocol::kMiPosition) {
                                return false;
                            }
                            return data[1] + data[2] == o30::v25::kWireSize;
                        }
                        if (config_.model == Model::kA30) {
                            return data[1] + data[2] == a30::kWireSize;
                        }
                        if (uses_six_axis_objects(config_) && !operation) {
                            namespace hop = protocol::hop;
                            const auto last_slot =
                                *std::max_element(o6::hop::kJointSlots.begin(), o6::hop::kJointSlots.end());
                            return data[1] + data[2] == (last_slot + 1) * hop::six_width(hop::mi_of(data[0]));
                        }
                        return operation != DeviceOperation::kEnable || data[2] == 1;
                    }
                    if constexpr (std::is_same_v<Device, l30::L30>) {
                        if (operation == DeviceOperation::kCalibrate) {
                            return !plan.frames.empty() &&
                                   ((plan.frames.back().id >> 21U) & 0xFU) == l30::protocol::kParentConfig &&
                                   ((plan.frames.back().id >> 13U) & 0xFFU) == l30::protocol::kSubCalibrate;
                        }
                    }
                    return true;
                };
                auto deactivate = [&] {
                    const std::lock_guard<std::mutex> lock(progress->mutex);
                    progress->active = false;
                };
                auto bounded = request;
                bounded.timeout = runtime::remaining(deadline);
                CommandOutcome outcome;
                RuntimeAccess::AdmitSend admit_send;
                if (config_.runtime_behavior == RuntimeBehavior::kPython && request.delivery) {
                    admit_send = [delivery = request.delivery](const RuntimeAccess::Submission &submit, bool final) {
                        return delivery->admit(submit, final);
                    };
                }
                try {
                    with_windows([&] {
                        RuntimeAccess::execute_command(
                            *device_->runtime(), deadline, request.ack_expectation == AckExpectation::kNone,
                            std::move(observe), std::move(final_send), request.cancellation,
                            [&] {
                                if (request.operation) {
                                    if constexpr (std::is_same_v<Device, ObjectDevice>) {
                                        outcome = device_->operate(*request.operation, deadline, bounded.raw_values);
                                    } else {
                                        outcome = operate_device(*device_, *request.operation, bounded.timeout);
                                    }
                                    return;
                                }
                                outcome = submit_command(*device_, bounded);
                            },
                            [handle]() mutable { command_detail::CommandHandleAccess::reserve_send_result(handle); },
                            [guard = dispatch_guard_, settle] {
                                if (settle.count() > 0) {
                                    guard->begin_send();
                                }
                            },
                            [delivery = request.delivery](const transport::SendReceipt &receipt, bool final) {
                                if (delivery) {
                                    delivery->accepted(receipt, final);
                                }
                            },
                            std::move(admit_send));
                        if (python_ && !request.operation && request.semantic == CommandSemantic::kAngles) {
                            RuntimeAccess::wait_command_feedback(*device_->runtime(), request.generation_valid);
                        }
                    });
                } catch (...) {
                    if (request.delivery && request.ack_expectation == AckExpectation::kNone) {
                        if (const auto receipt = request.delivery->retained()) {
                            receipt->wait();
                            RuntimeAccess::flush_sends(*device_->runtime());
                            if (const auto error = receipt->result().error) {
                                deactivate();
                                rethrow_as_hand_error(error, {}, ErrorCode::kTransport);
                            }
                        }
                    }
                    deactivate();
                    throw;
                }
                if (has_command_cache) {
                    const std::lock_guard<std::mutex> lock(progress->mutex);
                    if (const auto stamp = progress->publish_before_dispatch) {
                        dispatch(progress->sent, *stamp);
                    }
                }
                deactivate();
                if (request.ack_expectation == AckExpectation::kRequired) {
                    if (request.generation_valid && !request.generation_valid()) {
                        throw ClosedError("command generation ended before acknowledgement");
                    }
                    if (runtime::Clock::now() >= deadline) {
                        throw TimeoutError("command acknowledgement deadline expired");
                    }
                    if (!outcome.acknowledged || handle.stage() != CommandStage::kDispatched) {
                        throw LifecycleError("command completed without its send receipt or required ACK");
                    }
                    if (request.acknowledged) {
                        request.acknowledged();
                    } else {
                        command_detail::CommandHandleAccess::mark_acknowledged(handle);
                    }
                } else if (handle.stage() != CommandStage::kDispatched) {
                    throw TimeoutError("command send did not complete before deadline");
                }
                return handle;
            }

            [[nodiscard]] TelemetrySample read(TelemetrySemantic semantic, std::chrono::milliseconds timeout) override {
                return coordinated_read(semantic, timeout, false);
            }
            [[nodiscard]] TelemetrySample coordinated_read(TelemetrySemantic semantic,
                                                           std::chrono::milliseconds timeout, bool polling,
                                                           runtime::CancellationToken poll_cancel = {},
                                                           std::function<bool()> poll_demand = {}) {
                if (!capabilities_.supports(semantic)) {
                    throw UnsupportedOperationError("telemetry semantic is not supported by this device");
                }
                if (reads_) {
                    if (python_->disabled(semantic)) {
                        throw UnsupportedFirmwareError("optional telemetry is disabled for this generation");
                    }
                    const auto *channel = capabilities_.telemetry_channel(semantic);
                    if (channel && (channel->read_mode == ReadMode::kCommandCache ||
                                    channel->read_mode == ReadMode::kCommandResponse)) {
                        try {
                            (void)read_telemetry(*device_, semantic, timeout);
                            auto cached =
                                telemetry_sample(snapshot(config_.model, config_.side, capabilities_), semantic);
                            if (!std::visit([](const auto &value) { return value.meta.valid; }, cached)) {
                                throw UnsupportedOperationError(
                                    "no configuration response is cached for this generation");
                            }
                            return cached;
                        } catch (const DeviceNotReadyError &) {
                            throw UnsupportedOperationError("no configuration response is cached for this generation");
                        }
                    }
                    uint64_t baseline = 0;
                    try {
                        const auto previous =
                            telemetry_sample(snapshot(Model::kUnknown, HandSide::kUnknown, capabilities_), semantic);
                        baseline = std::visit(
                            [semantic](const auto &reading) {
                                if constexpr (std::is_same_v<std::decay_t<decltype(reading)>, ForceSample>) {
                                    for (const auto &field : reading.fields) {
                                        if (field.query_channel == semantic) {
                                            return field.meta.sequence;
                                        }
                                    }
                                    return uint64_t{0};
                                } else {
                                    return reading.meta.sequence;
                                }
                            },
                            previous);
                    } catch (const DeviceNotReadyError &) {
                        baseline = 0;
                    }
                    const auto deadline = runtime::deadline_after(timeout);
                    const auto valid = read_generation();
                    while (true) {
                        auto value = reads_->read_prepared(
                            static_cast<unsigned>(semantic), deadline,
                            [this, semantic, valid](const std::shared_ptr<void> &lane) {
                                ReadValue result;
                                auto capture = std::make_shared<std::atomic<uint64_t>>(0);
                                const auto before = RuntimeAccess::error_revision(*device_->runtime());
                                with_python_read_windows(
                                    [&] {
                                        result = python_read(semantic, reads_->claimed_by_poll(), valid, lane, capture,
                                                             before);
                                    },
                                    valid, capture);
                                return result;
                            },
                            [this, valid](const std::function<bool()> &demand) {
                                return execution_gate_->acquire(false, runtime::Deadline::max(), {},
                                                                [valid, demand] { return valid() && demand(); });
                            },
                            polling, poll_cancel, poll_demand);
                        auto sample = std::get<TelemetrySample>(std::move(value));
                        const bool fresh = std::visit(
                            [&](const auto &reading) { return reading.meta.valid && reading.meta.sequence > baseline; },
                            sample);
                        if (fresh) {
                            return sample;
                        }
                        // A caller joining after cache publication needs the next
                        // transaction. Frames buffered before delivery can still
                        // serve callers admitted before that publication.
                    }
                }
                return read_direct(semantic, timeout);
            }

            [[nodiscard]] TelemetrySample read_direct(TelemetrySemantic semantic, std::chrono::milliseconds timeout,
                                                      const std::function<bool()> &valid = {},
                                                      const std::shared_ptr<void> &prepared = {}) {
                if (!capabilities_.supports(semantic)) {
                    throw UnsupportedOperationError("telemetry semantic is not supported by this device");
                }
                const auto deadline = config_.runtime_behavior == RuntimeBehavior::kPython
                                          ? runtime::Deadline::max()
                                          : runtime::deadline_after(timeout);
                auto lease = prepared ? prepared : execution_gate_->acquire(false, deadline, {}, valid);
                dispatch_guard_->wait(deadline, {}, valid);
                if constexpr (std::is_same_v<Device, l20lite::L20lite>) {
                    if (python_ &&
                        (semantic == TelemetrySemantic::kForceFns || semantic == TelemetrySemantic::kForceFts ||
                         semantic == TelemetrySemantic::kForceFds || semantic == TelemetrySemantic::kForcePx)) {
                        read_python_scalar(*device_->runtime(), config_, semantic);
                        return telemetry_sample(snapshot(config_.model, config_.side, capabilities_), semantic);
                    }
                }
                return read_telemetry(*device_, semantic, runtime::remaining(deadline));
            }

            [[nodiscard]] CommandHandle operate(DeviceOperation operation, std::chrono::milliseconds timeout) override {
                if (timeout.count() <= 0) {
                    throw ValidationError("operation timeout must be positive");
                }
                if (!capabilities_.supports(operation)) {
                    throw UnsupportedOperationError("device operation is not supported by this device");
                }
                if (operation == DeviceOperation::kReadDeviceInfo) {
                    throw UnsupportedOperationError("read-device-info returns identity; use verify_identity");
                }
                const auto acknowledged = capabilities_.operations.acknowledged(operation);
                CommandHandle handle{next_command_id(), CommandFamily::kDiscreteOperation,
                                     acknowledged ? AckSupport::kRequired : AckSupport::kUnsupported,
                                     acknowledged ? AckExpectation::kRequired : AckExpectation::kNone};
                const auto deadline = config_.runtime_behavior == RuntimeBehavior::kPython
                                          ? runtime::Deadline::max()
                                          : runtime::deadline_after(timeout);
                auto lease = execution_gate_->acquire(false, deadline);
                dispatch_guard_->wait(deadline, {});
                CommandOutcome outcome;
                with_windows([&] { outcome = operate_device(*device_, operation, runtime::remaining(deadline)); });
                command_detail::CommandHandleAccess::mark_dispatched(handle, outcome.sent_frames);
                if (acknowledged) {
                    if (!outcome.acknowledged) {
                        throw LifecycleError("operation completed without its required ACK");
                    }
                    command_detail::CommandHandleAccess::mark_acknowledged(handle);
                }
                return handle;
            }

            std::vector<o30::SensorInfo> read_sensor_info(std::chrono::milliseconds timeout) override {
                if constexpr (std::is_same_v<Device, ObjectDevice>) {
                    const auto deadline = runtime::deadline_after(timeout);
                    auto lease = execution_gate_->acquire(false, deadline);
                    dispatch_guard_->wait(deadline, {});
                    return device_->sensor_info(deadline);
                }
                if constexpr (std::is_same_v<Device, l20::L20>) {
                    const auto deadline = runtime::deadline_after(timeout);
                    auto lease = execution_gate_->acquire(false, deadline);
                    dispatch_guard_->wait(deadline, {});
                    std::vector<o30::SensorInfo> result;
                    with_windows([&] {
                        result = l20::protocol::sensor_info(
                            device_->force_sensor.tactile_profile(runtime::remaining(deadline)));
                    });
                    return result;
                }
                return DeviceBackend::read_sensor_info(timeout);
            }

            uint32_t configuration_id() const {
                return detail::checked_value(capabilities_.transport.request_id, "missing HOP request ID");
            }

            void write_can_configuration(uint8_t si, const std::vector<uint8_t> &payload, runtime::Deadline deadline,
                                         bool &attempted) override {
                const bool rts = detail::hop_can_write_rts(si, payload.data(), payload.size(),
                                                           config_.l6_protocol != L6Protocol::kClassic);
                const bool fd = capabilities_.transport.kind == TransportKind::kCanFd;
                auto lease = execution_gate_->acquire(true, deadline);
                dispatch_guard_->wait(deadline, {});
                auto &runtime = *device_->runtime();
                auto operation = runtime.operation(deadline);
                auto plan = protocol::hop::range_transaction(configuration_id(), detail::kHopCanMi, si,
                                                             static_cast<uint8_t>(payload.size()), payload, rts, fd);
                plan.consume = {}; // A new address/bitrate may make an old-route reply impossible.
                for (auto &frame : plan.frames) {
                    frame.is_brs = fd && config_.hop_brs;
                }
                (void)runtime::remaining(deadline);
                attempted = true;
                (void)runtime.execute(std::move(plan), deadline);
            }

            [[nodiscard]] HopCanConfiguration read_can_configuration(runtime::Deadline deadline) override {
                auto lease = execution_gate_->acquire(false, deadline);
                dispatch_guard_->wait(deadline, {});
                auto &runtime = *device_->runtime();
                const auto op = runtime.operation(deadline);
                return detail::read_hop_can_configuration(
                    capabilities_.transport.kind == TransportKind::kCanFd,
                    detail::hop_can_exchange(runtime, configuration_id(), config_.hop_brs), deadline);
            }

            [[nodiscard]] HopCanModeSwitchResult set_can_interface_mode(HopCanInterfaceMode mode, bool save_to_flash,
                                                                        runtime::Deadline deadline,
                                                                        bool &attempted) override {
                auto lease = execution_gate_->acquire(true, deadline);
                dispatch_guard_->wait(deadline, {});
                auto &runtime = *device_->runtime();
                const auto op = runtime.operation(deadline);
                return detail::set_hop_can_interface_mode(
                    capabilities_.transport.kind == TransportKind::kCanFd, mode, save_to_flash,
                    detail::hop_can_exchange(runtime, configuration_id(), config_.hop_brs, &attempted), deadline);
            }

            [[nodiscard]] HandSnapshot snapshot(Model model, HandSide side,
                                                const DeviceCapabilities &capabilities) const override {
                if (python_) {
                    return filtered_snapshot(model, side, capabilities, true);
                }
                const auto &runtime = *device_->runtime();
                const auto revision = RuntimeAccess::sample_revision(runtime);
                auto result = native_snapshot(model, side, capabilities);
                if (RuntimeAccess::sample_revision(runtime) != revision) {
                    // A publication crossed the per-channel reads. Pin one
                    // consistent view only on contention; never spin on reports.
                    const auto current = RuntimeAccess::with_current_snapshot_view(
                        runtime, [&] { result = native_snapshot(model, side, capabilities); });
                    result.snapshot_sequence = current;
                } else {
                    result.snapshot_sequence = revision;
                }
                return result;
            }
            [[nodiscard]] HandSnapshot native_snapshot(Model model, HandSide side,
                                                       const DeviceCapabilities &capabilities) const {
                auto result = unified_snapshot(device_->get_snapshot(), model, side, capabilities);
                return result;
            }

            DeviceCapabilities observed_capabilities(DeviceCapabilities caps) const override {
                return python_ ? python_->capabilities(std::move(caps)) : caps;
            }
            HandSnapshot filtered_snapshot(Model model, HandSide side, const DeviceCapabilities &caps,
                                           bool include_feedback) const override {
                if (!python_) {
                    return native_snapshot(model, side, caps);
                }
                const auto view = python_->view(include_feedback);
                HandSnapshot result;
                RuntimeAccess::with_snapshot_view(*device_->runtime(), view.samples,
                                                  [&] { result = native_snapshot(model, side, caps); });
                python_->project(result, view, caps);
                return result;
            }
            bool cache_unchanged(uint64_t revision, uint64_t physical_generation) const override {
                const auto &runtime = *device_->runtime();
                const auto session_ready = [&](uint64_t expected_generation) {
                    const auto session = runtime.session();
                    const auto health = session->health();
                    return health.open && health.generation == expected_generation &&
                           runtime.runtime_health().state == runtime::DeviceState::ready &&
                           session->transport_health().connected();
                };
                return (python_ ? python_->unchanged(revision) : RuntimeAccess::sample_revision(runtime) == revision) &&
                       session_ready(physical_generation);
            }
            void wait_publication(uint64_t sequence, runtime::Deadline deadline, bool include_feedback,
                                  const std::function<bool()> &generation_valid) const override {
                if (python_) {
                    python_->wait(sequence, deadline, include_feedback, generation_valid);
                }
            }
            void set_python_health(const std::shared_ptr<PythonHealthMetrics> &metrics) override {
                if (python_) {
                    python_->set_health(metrics);
                }
            }
            void set_python_capabilities(const DeviceCapabilities &caps) override {
                if (python_) {
                    python_->configure(caps);
                }
            }
            void finish_initialization() override {
                if (python_) {
                    RuntimeAccess::initialized_health(*device_->runtime());
                    python_->initialized();
                }
            }

            [[nodiscard]] uint64_t connection_generation() const override {
                return device_->runtime()->runtime_health().device_generation;
            }

            [[nodiscard]] bool a30_mapping_verified() const override {
                if constexpr (std::is_same_v<Device, ObjectDevice>) {
                    return device_->a30_mapping_verified();
                }
                return false;
            }

            [[nodiscard]] HandHealth health() const override {
                auto health = device_->health();
                if (python_) {
                    // PythonState replaces channel metrics from its publication metadata.
                    python_->project_health(health);
                    return health;
                }
                auto current = snapshot(Model::kUnknown, HandSide::kUnknown, capabilities_);
                const auto now = HealthClock::now();
                const auto &capabilities = capabilities_;
                const auto update = [&](auto &sample, TelemetrySemantic semantic, const char *name) {
                    if (!sample) {
                        return;
                    }
                    complete_freshness(sample->meta, capabilities.telemetry_channel(semantic), now);
                    const auto channel = std::find_if(health.channels.begin(), health.channels.end(),
                                                      [name](const auto &metrics) { return metrics.channel == name; });
                    if (channel == health.channels.end()) {
                        return;
                    }
                    channel->data_age.valid = sample->meta.valid;
                    channel->data_age.stale = sample->meta.stale;
                    channel->data_age.generation = health.connection_generation;
                    channel->data_age.age = sample->meta.age;
                    channel->feedback_samples = std::max<uint64_t>(channel->feedback_samples, 1);
                };
                update(current.angles, TelemetrySemantic::kAngles, "angles");
                if (config_.model == Model::kO30) {
                    update(current.measured_speeds, TelemetrySemantic::kMeasuredSpeeds, "speeds");
                    update(current.configured_speeds, TelemetrySemantic::kConfiguredSpeeds, "configured_speeds");
                } else {
                    update(current.configured_speeds, TelemetrySemantic::kConfiguredSpeeds, "speeds");
                }
                return health;
            }

            [[nodiscard]] DeviceIdentity verify_identity(HandSide side, std::chrono::milliseconds timeout) override {
                return refresh_identity(side, timeout, {});
            }

            [[nodiscard]] DeviceIdentity refresh_identity(HandSide side, std::chrono::milliseconds timeout,
                                                          IdentityMismatchObserver on_mismatch) override {
                if (reads_) {
                    const auto valid = read_generation();
                    auto value = reads_->read_prepared(
                        std::numeric_limits<unsigned>::max(), runtime::deadline_after(timeout),
                        [this, side, valid, on_mismatch = std::move(on_mismatch)](const std::shared_ptr<void> &lane) {
                            ReadValue result;
                            try {
                                with_windows(
                                    [&] { result = identity_direct(side, config_.identity_timeout, valid, lane); },
                                    valid, true);
                            } catch (const IdentityMismatchError &error) {
                                // A timed out waiter no longer owns the error.
                                // Fault the same endpoint before releasing its lane,
                                // leaving this coordinator entry free to report the
                                // original mismatch to any caller still waiting.
                                if (on_mismatch && on_mismatch(error)) {
                                    ++read_epoch_;
                                    python_->stop_polling();
                                    RuntimeAccess::fault_endpoint(*device_->runtime(), std::current_exception());
                                }
                                throw;
                            }
                            return result;
                        },
                        [this, valid](const std::function<bool()> &demand) {
                            return execution_gate_->acquire(false, runtime::Deadline::max(), {},
                                                            [valid, demand] { return valid() && demand(); });
                        });
                    return std::get<DeviceIdentity>(std::move(value));
                }
                return identity_direct(side, timeout);
            }

            [[nodiscard]] DeviceIdentity identity_direct(HandSide side, std::chrono::milliseconds timeout,
                                                         const std::function<bool()> &valid = {},
                                                         const std::shared_ptr<void> &prepared = {}) {
                const auto deadline = config_.runtime_behavior == RuntimeBehavior::kPython
                                          ? runtime::Deadline::max()
                                          : runtime::deadline_after(timeout);
                auto lease = prepared ? prepared : execution_gate_->acquire(false, deadline, {}, valid);
                dispatch_guard_->wait(deadline, {}, valid);
                auto identity = read_identity(*device_, side, runtime::remaining(deadline));
                if constexpr (std::is_same_v<Device, l20::L20>) {
                    const auto firmware = identity.version_triplets.find("firmware");
                    std::optional<std::array<unsigned, 3>> version;
                    if (firmware != identity.version_triplets.end() && firmware->second.size() == 3) {
                        const auto &v = firmware->second;
                        version = std::array<unsigned, 3>{v[0], v[1], v[2]};
                    }
                    device_->force_sensor.set_firmware_version(version);
                }
                if (python_) {
                    const auto view = python_->view();
                    const auto previous = view.samples.find("python/identity");
                    std::optional<DeviceIdentity> expected;
                    if (previous != view.samples.end()) {
                        expected = std::any_cast<DeviceIdentity>(previous->second.value);
                    }
                    RuntimeAccess::logical_response_completed(*device_->runtime());
                    validate_connection_identity(identity, config_, expected ? &*expected : nullptr,
                                                 "refresh_device_info");
                    auto provenance = device_->runtime()->response_provenance();
                    identity.meta.valid = true;
                    identity.meta.stale = false;
                    identity.meta.origin = TelemetryValueOrigin::kDeviceConfigured;
                    identity.meta.delivery = TelemetryDelivery::kQueryResponse;
                    identity.meta.collected_at = identity.timestamp;
                    identity.meta.age = runtime::Clock::now() - identity.timestamp;
                    identity.meta.connection_generation = provenance.device_generation;
                    identity.meta.sequence = 1;
                    provenance.received_at = identity.timestamp;
                    device_->runtime()->publish("python/identity", identity, provenance);
                    identity = std::any_cast<DeviceIdentity>(python_->view().samples.at("python/identity").value);
                }
                return identity;
            }

            TelemetrySample initialize_read(TelemetrySemantic semantic, std::chrono::milliseconds timeout) override {
                TelemetrySample result;
                with_windows([&] { result = read_direct(semantic, timeout); });
                return result;
            }
            DeviceIdentity initialize_identity(HandSide side, std::chrono::milliseconds timeout) override {
                DeviceIdentity result;
                with_windows([&] { result = identity_direct(side, timeout); }, {}, true);
                verify_l30_peer(
                    *device_->runtime(), config_,
                    runtime::Deadline{runtime::Clock::duration{execution_deadline_.load(std::memory_order_acquire)}});
                return result;
            }
            void start_polling(const PollingPlan &plan) override {
                if (reads_) {
                    if (!python_->replace(plan)) {
                        return;
                    }
                    runtime::DeviceRuntime::PollTask task;
                    task.name = "python-feedback";
                    task.period = std::chrono::milliseconds{1};
                    task.next = [state = python_] { return state->next_poll(); };
                    task.run = [this](runtime::CancellationToken token) {
                        std::optional<PythonState::PollTicket> ticket;
                        {
                            // Transfer a due sampling intent atomically with respect
                            // to tactile boundary dispatch. Never wait for I/O here.
                            const std::lock_guard<std::mutex> lock(poll_dispatch_mutex_);
                            ticket = python_->take_poll();
                            if (!ticket || token.cancelled()) {
                                return;
                            }
                            const auto valid = read_generation();
                            reads_->request_poll(
                                static_cast<unsigned>(ticket->semantic), scheduled_read(ticket->semantic, valid),
                                [state = python_, selected = *ticket] { return state->poll_needed(selected); },
                                prepare_read(valid));
                        }
                        try {
                            (void)coordinated_read(
                                ticket->semantic, config_.transaction_timeout, true, token,
                                [state = python_, ticket = *ticket] { return state->poll_needed(ticket); });
                        } catch (const TimeoutError &) {
                            return;
                        } catch (const ClosedError &) {
                            return;
                        } catch (const ProtocolError &) {
                            return;
                        } catch (const UnsupportedFirmwareError &) {
                            return;
                        } catch (const UnsupportedOperationError &) {
                            if (config_.model != Model::kA30) {
                                throw;
                            }
                            // A failed identity refresh leaves the A30 map
                            // unverified until the user retries that read.
                            return;
                        }
                    };
                    device_->runtime()->start_polling({std::move(task)});
                    return;
                }
                start_device_polling(*device_, plan);
            }

            bool disconnected() const override { return device_->runtime()->wait_for_fault(runtime::Clock::now()); }
            void assert_external_lifecycle() const override { device_->runtime()->assert_external_lifecycle(); }
            void stop_admission() override {
                if (python_) {
                    python_->stop();
                }
                if (reads_) {
                    RuntimeAccess::stop_endpoint(*device_->runtime());
                }
            }
            void resume_admission() override {
                if (reads_) {
                    reads_->drain();
                    RuntimeAccess::resume_endpoint(*device_->runtime());
                    python_->resume();
                    reads_->activate();
                }
            }
            void cancel_commands() override {
                if (python_) {
                    python_->stop();
                }
                ++read_epoch_;
                if (reads_) {
                    reads_->invalidate();
                }
                device_->runtime()->cancel_all();
            }
            void stop_polling() override {
                if (python_) {
                    python_->stop_polling();
                }
                if (reads_) {
                    const auto deadline = runtime::deadline_after(config_.shutdown_timeout);
                    reads_->cancel_polls();
                    device_->stop_polling();
                    if (!reads_->wait_polls_idle(deadline)) {
                        throw TimeoutError("polling transaction did not stop before shutdown deadline");
                    }
                } else {
                    device_->stop_polling();
                }
            }
            void wait_quiet(std::chrono::milliseconds quiet, runtime::Deadline deadline,
                            const std::function<bool()> &cancelled, runtime::CancellationToken) override {
                RuntimeAccess::wait_endpoint_quiet(*device_->runtime(), quiet, deadline, cancelled);
            }
            std::shared_ptr<void> prepare_command(runtime::CancellationToken cancellation,
                                                  const std::function<bool()> &valid) override {
                return execution_gate_->acquire(true, runtime::Deadline::max(), cancellation, valid);
            }
            void drain_sends(runtime::Deadline deadline) override {
                RuntimeAccess::drain_sends(*device_->runtime(), deadline);
            }
            void set_execution_deadline(runtime::Deadline deadline) override {
                execution_deadline_.store(deadline.time_since_epoch().count(), std::memory_order_release);
            }
            void recover(runtime::Deadline, runtime::CancellationToken) override {
                ++read_epoch_;
                if (reads_) {
                    reads_->invalidate();
                    device_->runtime()->cancel_all();
                    reads_->drain();
                }
                recover_device(*device_);
                if (python_) {
                    python_->reset();
                }
                if (reads_) {
                    reads_->activate();
                }
            }
            void close() override {
                if (python_) {
                    python_->stop();
                }
                reads_closing_.store(true, std::memory_order_release);
                ++read_epoch_;
                if (reads_) {
                    reads_->invalidate();
                    device_->runtime()->cancel_all();
                    reads_->drain();
                }
                std::exception_ptr error;
                try {
                    device_->stop();
                } catch (...) {
                    error = std::current_exception();
                }
                if (owned_session_) {
                    try {
                        owned_session_->close();
                    } catch (...) {
                        if (!error) {
                            error = std::current_exception();
                        }
                    }
                }
                if (error) {
                    std::rethrow_exception(error);
                }
            }

        private:
            using ReadValue = std::variant<TelemetrySample, DeviceIdentity>;
            typename ReadCoordinator<ReadValue>::Prepare prepare_read(const std::function<bool()> &valid) {
                return [this, valid](const std::function<bool()> &demand) {
                    return execution_gate_->acquire(false, runtime::Deadline::max(), {},
                                                    [valid, demand] { return valid() && demand(); });
                };
            }
            typename ReadCoordinator<ReadValue>::Execute scheduled_read(TelemetrySemantic semantic,
                                                                        const std::function<bool()> &valid) {
                return [this, semantic, valid](const std::shared_ptr<void> &lane) -> ReadValue {
                    ReadValue result;
                    auto capture = std::make_shared<std::atomic<uint64_t>>(0);
                    const auto before = RuntimeAccess::error_revision(*device_->runtime());
                    with_python_read_windows(
                        [&] {
                            result = python_read(semantic, reads_->claimed_by_poll(), valid, lane, capture, before);
                        },
                        valid, capture);
                    return result;
                };
            }
            void service_angle_boundary(const std::function<bool()> &valid, const std::shared_ptr<void> &lane) {
                const auto key = static_cast<unsigned>(TelemetrySemantic::kAngles);
                const auto next_stage = python_next_tactile_stage(config_.model);
                unsigned dispatched = 0;
                while (dispatched < kMaxInterstageAngleTransactions) {
                    if (!valid() || device_->runtime()->runtime_health().state != runtime::DeviceState::ready) {
                        throw ClosedError("read generation ended at tactile boundary");
                    }
                    const auto deadline = runtime::Deadline{
                        runtime::Clock::duration{execution_deadline_.load(std::memory_order_acquire)}};
                    const auto now = runtime::Clock::now();
                    if (!python_stage_has_budget(now, deadline, next_stage)) {
                        return;
                    }
                    const auto command_at = angle_ready_ ? angle_ready_() : std::nullopt;
                    const bool command_ready = command_at && *command_at <= now;
                    bool feedback_first = false;
                    {
                        const std::lock_guard<std::mutex> lock(poll_dispatch_mutex_);
                        feedback_first =
                            command_ready && python_->angle_command_fulfills_due(reads_->has_pending_poll(key));
                        if (feedback_first) {
                            reads_->cancel_pending_poll(key);
                        } else if (const auto ticket = python_->take_poll(TelemetrySemantic::kAngles)) {
                            reads_->request_poll(
                                key, scheduled_read(TelemetrySemantic::kAngles, valid),
                                [state = python_, ticket = *ticket] { return state->poll_needed(ticket); },
                                prepare_read(valid));
                        }
                    }
                    if (feedback_first && run_angle_(lane)) {
                        prefer_angle_read_ = true;
                        ++dispatched;
                        continue;
                    }
                    const bool read_ready = reads_->has_pending(key);
                    if (read_ready && (!command_ready || prefer_angle_read_) && reads_->serve_pending(key, lane)) {
                        prefer_angle_read_ = false;
                        ++dispatched;
                        continue;
                    }
                    if (command_ready && run_angle_(lane)) {
                        prefer_angle_read_ = true;
                        ++dispatched;
                        continue;
                    }
                    if (read_ready && reads_->serve_pending(key, lane)) {
                        prefer_angle_read_ = false;
                        ++dispatched;
                        continue;
                    }
                    // Wait only for an already queued target due before the next
                    // stage would finish. The horizon never moves with wakeups.
                    const auto horizon = std::min(deadline, now + next_stage);
                    if (!command_at || *command_at > horizon) {
                        return;
                    }
                    device_->runtime()->wait_until(*command_at);
                }
                if (!valid() || device_->runtime()->runtime_health().state != runtime::DeviceState::ready) {
                    throw ClosedError("read generation ended during angle work");
                }
            }
            TelemetrySample python_read(TelemetrySemantic semantic, bool polling, const std::function<bool()> &valid,
                                        const std::shared_ptr<void> &lane, const RuntimeAccess::ErrorCapture &capture,
                                        uint64_t before) {
                if (python_->disabled(semantic)) {
                    throw UnsupportedFirmwareError("optional telemetry is disabled for this generation");
                }
                const auto sent = device_->runtime()->runtime_health().sent_frames;
                const auto poll_revision = python_->poll_revision();
                try {
                    if (semantic == TelemetrySemantic::kForce && config_.model != Model::kL30) {
                        bool first_o30_stage = true;
                        RuntimeAccess::with_stage_boundaries(
                            [&] {
                                if (config_.model == Model::kO30 && first_o30_stage) {
                                    first_o30_stage = false;
                                    return;
                                }
                                try {
                                    service_angle_boundary(valid, lane);
                                } catch (const TransportError &) {
                                    RuntimeAccess::fault_endpoint(*device_->runtime(), std::current_exception());
                                    throw;
                                }
                            },
                            *device_->runtime(),
                            [&] { (void)read_direct(semantic, config_.transaction_timeout, valid, lane); });
                    } else {
                        (void)read_direct(semantic, config_.transaction_timeout, valid, lane);
                    }
                    auto result = telemetry_sample(snapshot(config_.model, config_.side, capabilities_), semantic);
                    if (auto *force = std::get_if<ForceSample>(&result)) {
                        force->fields.erase(
                            std::remove_if(force->fields.begin(), force->fields.end(),
                                           [semantic](const auto &field) { return field.query_channel != semantic; }),
                            force->fields.end());
                        if (semantic != TelemetrySemantic::kForce) {
                            force->sensor_info.clear();
                            force->matrix_shapes.clear();
                            if (!force->fields.empty()) {
                                force->meta = force->fields.front().meta;
                            }
                        }
                    }
                    if (const auto *force = std::get_if<ForceSample>(&result)) {
                        python_->observe_force(*force);
                    }
                    if (python_->read_succeeded(semantic, polling, poll_revision)) {
                        device_->runtime()->wake_polling();
                    }
                    return result;
                } catch (const HandError &error) {
                    try {
                        python_->read_failed(semantic, device_->runtime()->runtime_health().sent_frames > sent, error,
                                             polling, poll_revision);
                    } catch (const UnsupportedFirmwareError &downgraded) {
                        RuntimeAccess::promote_error(*device_->runtime(), capture->load(std::memory_order_acquire),
                                                     downgraded, before);
                        throw;
                    }
                    throw;
                }
            }
            std::function<bool()> read_generation() {
                const auto epoch = read_epoch_.load(std::memory_order_acquire);
                return [this, epoch] {
                    return !reads_closing_.load(std::memory_order_acquire) &&
                           read_epoch_.load(std::memory_order_acquire) == epoch;
                };
            }
            void with_python_read_windows(const std::function<void()> &execute, const std::function<bool()> &valid,
                                          const RuntimeAccess::ErrorCapture &error_capture) {
                execute_python_transactions(
                    *device_->runtime(), config_, execute,
                    runtime::Deadline{runtime::Clock::duration{execution_deadline_.load(std::memory_order_acquire)}},
                    valid, false, python_->health_metrics(), error_capture);
            }
            void with_windows(const std::function<void()> &execute, const std::function<bool()> &valid = {},
                              bool identity = false) {
                if (config_.runtime_behavior != RuntimeBehavior::kPython) {
                    execute();
                    return;
                }
                // Keep policy-owned callbacks out of native exception unwinding.
                // The out-of-line scope owns those objects only on the Python path.
                execute_python_transactions(
                    *device_->runtime(), config_, execute,
                    runtime::Deadline{runtime::Clock::duration{execution_deadline_.load(std::memory_order_acquire)}},
                    valid, identity, python_->health_metrics());
            }
            std::mutex poll_dispatch_mutex_;
            AngleReady angle_ready_;
            RunAngle run_angle_;
            bool prefer_angle_read_ = false;
            HandDeviceConfig config_;
            DeviceCapabilities capabilities_;
            std::unique_ptr<Device> device_;
            std::shared_ptr<transport::Session> owned_session_;
            std::shared_ptr<ExecutionGate> execution_gate_;
            std::shared_ptr<DispatchGuard> dispatch_guard_;
            std::unique_ptr<ReadCoordinator<ReadValue>> reads_;
            std::shared_ptr<PythonState> python_;
            std::atomic<uint64_t> read_epoch_{0};
            std::atomic<bool> reads_closing_{false};
            std::atomic<runtime::Clock::duration::rep> execution_deadline_{
                runtime::Deadline::max().time_since_epoch().count()};
        };

        template <typename Device, size_t JointCount>
        [[nodiscard]] std::unique_ptr<DeviceBackend> backend(std::unique_ptr<Device> device,
                                                             std::shared_ptr<transport::Session> owned_session,
                                                             const HandDeviceConfig &config) {
            return std::make_unique<ModelBackend<Device, JointCount>>(std::move(device), std::move(owned_session),
                                                                      config);
        }

        template <typename Side> [[nodiscard]] Side concrete_side(HandSide side) {
            return side == HandSide::kLeft ? Side::kLeft : Side::kRight;
        }
        std::unique_ptr<DeviceBackend> make_model_backend(const std::shared_ptr<transport::Session> &session,
                                                          const HandDeviceConfig &config,
                                                          std::shared_ptr<transport::Session> owned_session) {
            const bool injected = static_cast<bool>(session);
            if (uses_object_device(config)) {
                return backend<ObjectDevice, 0>(std::make_unique<ObjectDevice>(session, config),
                                                std::move(owned_session), config);
            }
            switch (config.model) {
            case Model::kL6: {
                const auto side = concrete_side<l6::Side>(config.side);
                if (config.l6_protocol != L6Protocol::kClassic) {
                    auto hand =
                        std::make_unique<l6::HopL6>(side, session, config.address.value_or(l6::hop::kDefaultRequestId),
                                                    config.l6_protocol == L6Protocol::kHopV004);
                    return backend<l6::HopL6, l6::kJointCount>(std::move(hand), std::move(owned_session), config);
                }
                auto hand =
                    injected ? std::make_unique<l6::L6>(side, session, config.interface_name, config.angle_mapping_path)
                             : std::make_unique<l6::L6>(side, config.interface_name, config.angle_mapping_path);
                return backend<l6::L6, l6::kJointCount>(std::move(hand), std::move(owned_session), config);
            }
            case Model::kO6: {
                const auto side = concrete_side<o6::Side>(config.side);
                if (config.o6_protocol != O6Protocol::kClassic) {
                    const bool can_fd = config.o6_protocol == O6Protocol::kHopV004;
                    auto hand = std::make_unique<o6::HopO6>(
                        side, session, config.address.value_or(o6::hop::kDefaultRequestId), can_fd);
                    return backend<o6::HopO6, o6::kJointCount>(std::move(hand), std::move(owned_session), config);
                }
                auto hand =
                    injected ? std::make_unique<o6::O6>(side, session, config.interface_name, config.angle_mapping_path)
                             : std::make_unique<o6::O6>(side, config.interface_name, config.angle_mapping_path);
                return backend<o6::O6, o6::kJointCount>(std::move(hand), std::move(owned_session), config);
            }
            case Model::kL20Lite: {
                const auto side = concrete_side<l20lite::Side>(config.side);
                auto hand = injected ? std::make_unique<l20lite::L20lite>(side, session, config.interface_name,
                                                                          config.angle_mapping_path)
                                     : std::make_unique<l20lite::L20lite>(side, config.interface_name,
                                                                          config.angle_mapping_path);
                return backend<l20lite::L20lite, l20lite::kJointCount>(std::move(hand), std::move(owned_session),
                                                                       config);
            }
            case Model::kL20: {
                const auto side = concrete_side<l20::Side>(config.side);
                auto hand =
                    injected
                        ? std::make_unique<l20::L20>(side, session, config.interface_name, config.angle_mapping_path)
                        : std::make_unique<l20::L20>(side, config.interface_name, config.angle_mapping_path);
                return backend<l20::L20, l20::kJointCount>(std::move(hand), std::move(owned_session), config);
            }
            case Model::kL30: {
                const auto node_id = static_cast<uint8_t>(config.address.value_or(l30::kDefaultNodeId));
                const auto host_id = static_cast<uint8_t>(config.host_address.value_or(l30::kDefaultHostId));
                auto hand =
                    injected ? std::make_unique<l30::L30>(session, node_id, host_id, config.auto_start_periodic_reports)
                             : std::make_unique<l30::L30>(config.interface_name, node_id, host_id,
                                                          config.auto_start_periodic_reports);
                return backend<l30::L30, l30::kJointCount>(std::move(hand), std::move(owned_session), config);
            }
            default: // HOP-only models were handled by uses_object_device above.
                break;
            }
            throw ValidationError("HandDevice model must not be Unknown");
        }

        std::unique_ptr<DeviceBackend> make_python_model_backend(const std::shared_ptr<transport::Session> &session,
                                                                 const HandDeviceConfig &config,
                                                                 std::shared_ptr<transport::Session> owned_session) {
            const RuntimeAccess::InboxScope inbox_scope(config.route_queue_capacity.value_or(256));
            return make_model_backend(session, config, std::move(owned_session));
        }
    } // namespace

    std::unique_ptr<DeviceBackend> make_backend(const HandDeviceConfig &config,
                                                const HandDevice::TransportFactory &transport_factory,
                                                const std::shared_ptr<transport::Session> &shared_session) {
        if (config.rs485) {
            return make_modbus_backend(config);
        }
        auto session = shared_session;
        std::shared_ptr<transport::Session> owned_session;
        if (transport_factory) {
            owned_session = transport::Session::create(transport_factory);
            session = owned_session;
        }
#ifdef __linux__
        else if (!session) {
            // The configuration-only facade also needs a recreatable transport.
            // Owning a single socket without a factory makes recover() fail.
            const auto interface_name = config.interface_name;
            const auto fd = declared_capabilities(config).transport.kind == TransportKind::kCanFd;
            owned_session = transport::Session::create(
                [interface_name, fd] { return std::make_unique<can::SocketCANTransport>(interface_name, fd); });
            session = owned_session;
        }
#endif
#if !defined(__linux__)
        if (!session) {
            throw UnsupportedOperationError(
                "HandDevice(config) has no default adapter Transport on this platform; "
                "pass make_pcan_transport_factory(), make_minicanfd_transport_factory() or a Session");
        }
#endif
        if (session && config.runtime_behavior == RuntimeBehavior::kPython) {
            RuntimeAccess::retire_closed_profiles(session);
        }
        if (config.runtime_behavior == RuntimeBehavior::kPython) {
            return make_python_model_backend(session, config, std::move(owned_session));
        }
        return make_model_backend(session, config, std::move(owned_session));
    }
} // namespace linkerbot::hand::unified_detail
