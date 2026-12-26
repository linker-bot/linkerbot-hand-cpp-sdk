#include "detail/python_state.hpp"
#include "detail/cached_snapshot.hpp"
#include "detail/common.hpp"
#include "detail/force.hpp"
#include "detail/freshness.hpp"
#include "detail/python_transactions.hpp"
#include <algorithm>
#include <linkerbot/hand/l6/protocol_backend.hpp>
#include <linkerbot/hand/runtime/poll_deadline.hpp>

namespace linkerbot::hand::unified_detail {
    namespace {
        using S = TelemetrySemantic;
        bool force_scalar(S semantic) {
            return semantic == S::kForceFns || semantic == S::kForceFts || semantic == S::kForceFds ||
                   semantic == S::kForcePx;
        }
        bool same_plan(const PollingPlan &left, const PollingPlan &right) {
            if (left.size() != right.size()) {
                return false;
            }
            return std::all_of(left.begin(), left.end(), [&](const auto &entry) {
                return std::any_of(right.begin(), right.end(), [&](const auto &other) {
                    return entry.semantic == other.semantic && entry.interval == other.interval &&
                           entry.angle_feedback == other.angle_feedback &&
                           entry.force_fields.size() == other.force_fields.size() &&
                           std::all_of(entry.force_fields.begin(), entry.force_fields.end(), [&](const auto &field) {
                               return std::any_of(
                                   other.force_fields.begin(), other.force_fields.end(), [&](const auto &value) {
                                       return field.field == value.field && field.interval == value.interval;
                                   });
                           });
                });
            });
        }

    }
    PythonState::PythonState(const HandDeviceConfig &config, Now now)
        : now_(now ? std::move(now) : Now{runtime::Clock::now}), config_(config),
          base_capabilities_(declared_capabilities(config)) {
        const auto caps = declared_capabilities(config);
        for (const auto &channel : caps.telemetry) {
            domains_.emplace(domain(channel.semantic), channel.semantic);
        }
    }
    void PythonState::configure(const DeviceCapabilities &caps) {
        const std::lock_guard<std::mutex> lock(mutex_);
        base_capabilities_ = caps;
    }
    void PythonState::set_health(const std::shared_ptr<PythonHealthMetrics> &metrics) {
        if (!metrics) {
            throw ValidationError("Python health metrics must not be empty");
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        health_ = metrics;
    }
    void PythonState::observe_force(const ForceSample &sample) {
        if (sample.sensor_info.size() != 5) {
            return;
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        for (const auto name : kForceFields) {
            observed_force_[std::string(name)] = sample.field(name) != nullptr;
        }
        if (!plan_) {
            return;
        }
        const auto resolved =
            resolve_python_polling(plan_.value_or(PollingPlan{}), capabilities_locked(base_capabilities_), false);
        for (auto &[semantic, state] : polls_) {
            if (semantic < S::kForce || semantic > S::kForcePx || !state.enabled) {
                continue;
            }
            bool needed = false;
            for (const auto &query : resolved.queries) {
                if (query.semantic == semantic) {
                    state.channel.interval = query.interval;
                    needed = true;
                    break;
                }
            }
            state.enabled = needed;
        }
    }
    std::string PythonState::domain(S semantic) const {
        if (config_.rs485) {
            return "rtu/" + std::to_string(static_cast<unsigned>(semantic));
        }
        if (uses_object_device(config_)) {
            return "object/" + std::to_string(static_cast<unsigned>(semantic));
        }
        if (config_.model == Model::kL20Lite && force_scalar(semantic)) {
            return "python/" + std::string(python_polling_domain(semantic));
        }
        if (config_.model == Model::kL6) {
            switch (semantic) {
            case S::kStallDetectionTimes:
                return l6::protocol::stall_domain(l6::kStallTimeOpcode);
            case S::kStallThresholds:
                return l6::protocol::stall_domain(l6::kStallThresholdOpcode);
            case S::kStallHoldCurrents:
                return l6::protocol::stall_domain(l6::kStallTorqueOpcode);
            default:
                break;
            }
        }
        std::string result = python_polling_domain(semantic);
        if (semantic == S::kConfiguredSpeeds) {
            result = config_.model == Model::kL20Lite || config_.model == Model::kL30 ? "configured_speed" : "speed";
        } else if (semantic == S::kForce) {
            result = config_.model == Model::kL6 ? "tactile" : "force_sensor_all";
        }
        if (config_.model == Model::kL30) {
            result = "l30." + (semantic == S::kForce ? std::string("force_sensor") : result);
        }
        return result;
    }
    void PythonState::visible_locked(bool command_feedback) {
        ++current_.sequence;
        if (!command_feedback) {
            non_command_ = current_;
        }
        changed_.notify_all();
    }
    uint64_t PythonState::publish(const std::string &name, const runtime::Sample &sample) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (stopped_) {
            return 0;
        }
        const auto found = domains_.find(name);
        const bool identity = name == "python/identity";
        if (!sample.valid) {
            // Internal optional-feedback timeout notification. Keep the last
            // successful acquisition and count only the active angle policy.
            if (found != domains_.end() && found->second == S::kAngles) {
                if (auto poll = polls_.find(S::kAngles); poll != polls_.end() && poll->second.enabled) {
                    ++poll->second.timeouts;
                }
            }
            return 0;
        }
        if (found == domains_.end() && !identity) {
            return 0;
        }
        if (found != domains_.end() && found->second == S::kAngles &&
            sample.origin == protocol::Origin::command_feedback) {
            const auto *command = base_capabilities_.command(CommandSemantic::kAngles);
            if (!command || !command->returns_current_state) {
                return 0; // A target echo is not a measurement or sampling evidence.
            }
        }
        // Keep only complete, declared channels. Partial assembler domains and
        // externally published names cannot grow the retained view.
        current_.samples[name] = sample;
        uint64_t sequence = 0;
        if (identity) {
            auto value = std::any_cast<DeviceIdentity>(sample.value);
            sequence = ++identity_sequence_;
            value.meta.sequence = sequence;
            current_.samples[name].value = std::move(value);
        }
        const bool command = sample.origin == protocol::Origin::command_feedback;
        if (found != domains_.end()) {
            const auto semantic = found->second;
            auto &meta = current_.metadata[semantic];
            sequence = ++sequences_[semantic];
            meta.sequence = sequence;
            meta.collected_at = sample.received_at;
            meta.connection_generation = sample.device_generation;
            meta.valid = true;
            meta.stale = false;
            meta.delivery = command                                     ? TelemetryDelivery::kCommandResponse
                            : sample.origin == protocol::Origin::report ? TelemetryDelivery::kPeriodicReport
                                                                        : TelemetryDelivery::kQueryResponse;
            if (auto poll = polls_.find(semantic); command && semantic == S::kAngles && poll != polls_.end()) {
                auto &state = poll->second;
                state.consecutive_failures = 0;
                if (state.paused) {
                    state.paused = false;
                    state.enabled = true;
                    state.next = now_() + state.channel.interval;
                }
                if (state.enabled) {
                    ++state.commands;
                    if (state.channel.angle_feedback != AngleFeedbackPolicy::kQueryOnly) {
                        ++state.feedback;
                        state.next = std::max(state.next, now_() + state.channel.interval);
                    }
                }
            }
        }
        visible_locked(command);
        return sequence;
    }
    PythonState::View PythonState::view(bool include_feedback) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return include_feedback ? current_ : non_command_;
    }
    void PythonState::wait(uint64_t sequence, runtime::Deadline deadline, bool include_feedback,
                           const std::function<bool()> &generation_valid) const {
        std::unique_lock<std::mutex> lock(mutex_);
        changed_.wait_until(lock, deadline, [&] {
            return stopped_ || (generation_valid && !generation_valid()) ||
                   (include_feedback ? current_.sequence != sequence : non_command_.sequence > sequence);
        });
    }
    void PythonState::stop() {
        const std::lock_guard<std::mutex> lock(mutex_);
        stopped_ = true;
        changed_.notify_all();
    }
    void PythonState::reset() {
        const std::lock_guard<std::mutex> lock(mutex_);
        current_ = {};
        non_command_ = {};
        base_capabilities_ = declared_capabilities(config_);
        sequences_.clear();
        verified_.clear();
        failures_.clear();
        disabled_.clear();
        polls_.clear();
        field_intervals_.clear();
        observed_force_.clear();
        ++plan_sequence_;
        plan_.reset();
        identity_sequence_ = 0;
        stopped_ = false;
        ready_ = false;
        changed_.notify_all();
    }
    void PythonState::resume() {
        const std::lock_guard<std::mutex> lock(mutex_);
        stopped_ = false;
    }
    void PythonState::initialized() {
        const std::lock_guard<std::mutex> lock(mutex_);
        ready_ = true;
    }
    bool PythonState::optional(S semantic) const {
        if (semantic == S::kForce) {
            return config_.model != Model::kL30;
        }
        if (config_.model == Model::kL6 || config_.l6_protocol != L6Protocol::kClassic) {
            return semantic == S::kTorques || semantic == S::kPositionKp || semantic == S::kPositionKd ||
                   semantic == S::kTorqueKd || semantic == S::kTemperatures || semantic == S::kCurrents ||
                   semantic == S::kLimitCompensations || semantic == S::kStallDetectionTimes ||
                   semantic == S::kStallThresholds || semantic == S::kStallHoldCurrents;
        }
        if (config_.model == Model::kO6 || config_.o6_protocol != O6Protocol::kClassic) {
            return semantic == S::kConfiguredSpeeds || semantic == S::kConfiguredAccelerations ||
                   semantic == S::kTemperatures || semantic == S::kStallDetectionTimes ||
                   semantic == S::kStallThresholds || semantic == S::kStallHoldCurrents;
        }
        if (config_.model == Model::kL20Lite || config_.model == Model::kL20) {
            return semantic == S::kMeasuredSpeeds || semantic == S::kTemperatures ||
                   (config_.model == Model::kL20Lite && force_scalar(semantic));
        }
        return false;
    }
    bool PythonState::disabled(S semantic) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return disabled_.count(semantic) != 0;
    }
    void PythonState::disable_locked(S semantic) {
        disabled_.insert(semantic);
        failures_.erase(semantic);
        if (auto poll = polls_.find(semantic); poll != polls_.end()) {
            poll->second.enabled = false;
        }
        visible_locked(false);
    }
    uint64_t PythonState::poll_revision() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return plan_sequence_;
    }
    bool PythonState::read_succeeded(S semantic, bool polling, std::optional<uint64_t> revision) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (optional(semantic)) {
            failures_.erase(semantic);
            verified_.insert(semantic);
        }
        if (revision && *revision != plan_sequence_) {
            return false; // Completion from an earlier plan cannot enter the new window.
        }
        bool rearmed = false;
        if (auto poll = polls_.find(semantic); poll != polls_.end()) {
            auto &state = poll->second;
            state.consecutive_failures = 0;
            if (state.paused && !polling) {
                state.paused = false;
                state.enabled = true;
                rearmed = true;
            }
            ++state.reads;
            if (!(semantic == S::kAngles &&
                  poll->second.channel.angle_feedback == AngleFeedbackPolicy::kCommandFeedbackOnly)) {
                ++poll->second.feedback;
                if (!polling) {
                    poll->second.next = std::max(poll->second.next, now_() + poll->second.channel.interval);
                }
            }
        }
        return rearmed;
    }
    void PythonState::read_failed(S semantic, bool sent, const HandError &error, bool polling,
                                  std::optional<uint64_t> revision) {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (polling && error.code() != ErrorCode::kUnsupportedOperation && (!revision || *revision == plan_sequence_)) {
            if (auto poll = polls_.find(semantic); poll != polls_.end()) {
                auto &state = poll->second;
                ++state.timeouts;
                if (state.enabled && ++state.consecutive_failures >= 3) {
                    state.paused = true;
                    state.enabled = false;
                }
            }
        }
        if (!ready_ || !sent || !optional(semantic) || verified_.count(semantic) || disabled_.count(semantic)) {
            return;
        }
        const auto status = error.context().native_status.value_or(0);
        const bool absent_hop_sensors =
            semantic == S::kForce && uses_object_device(config_) && error.code() == ErrorCode::kUnsupportedOperation;
        const bool unsupported_o30_request = config_.model == Model::kO30 && semantic == S::kForce &&
                                             error.code() == ErrorCode::kProtocol && (status & 0x03) &&
                                             !(status & ~0x23);
        if (absent_hop_sensors || unsupported_o30_request || error.code() == ErrorCode::kUnsupportedFirmware ||
            ((error.code() == ErrorCode::kTimeout || error.code() == ErrorCode::kProtocol) &&
             ++failures_[semantic] >= 3)) {
            disable_locked(semantic);
            auto context = error.context();
            if (context.channel.empty()) {
                context.channel = domain(semantic);
            }
            throw UnsupportedFirmwareError("firmware does not support this optional query", std::move(context),
                                           std::current_exception());
        }
    }
    DeviceCapabilities PythonState::capabilities(DeviceCapabilities caps) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        return capabilities_locked(std::move(caps));
    }
    DeviceCapabilities PythonState::capabilities_locked(DeviceCapabilities caps) const {
        caps = python_force_capabilities(std::move(caps));
        caps.firmware_unsupported_telemetry.assign(disabled_.begin(), disabled_.end());
        auto fields = caps.force_fields();
        for (auto &field : fields) {
            if (const auto found = observed_force_.find(std::string(field.name)); found != observed_force_.end()) {
                field.supported = found->second;
            }
            if (field.query_channel && disabled_.count(*field.query_channel)) {
                field.supported = false;
                field.firmware_unsupported = true;
            }
        }
        caps.observed_force_fields = std::move(fields);
        return caps;
    }
    bool PythonState::replace(const PollingPlan &plan) {
        const std::lock_guard<std::mutex> lock(mutex_);
        auto resolved = resolve_python_polling(plan, capabilities_locked(base_capabilities_));
        if (plan_ && same_plan(*plan_, plan) &&
            std::none_of(polls_.begin(), polls_.end(), [](const auto &item) { return item.second.paused; })) {
            return false;
        }
        auto retained = plan;
        std::map<S, Poll> next;
        const auto now = now_();
        for (const auto &channel : resolved.queries) {
            next.emplace(channel.semantic,
                         Poll{channel,
                              now + (channel.semantic == S::kAngles &&
                                             channel.angle_feedback == AngleFeedbackPolicy::kCommandFeedbackOnly
                                         ? channel.interval
                                         : std::chrono::microseconds{0}),
                              now});
        }
        plan_ = std::move(retained);
        ++plan_sequence_;
        polls_ = std::move(next);
        field_intervals_ = std::move(resolved.fields);
        return true;
    }
    void PythonState::stop_polling() {
        const std::lock_guard<std::mutex> lock(mutex_);
        plan_.reset();
        ++plan_sequence_;
        polls_.clear();
        field_intervals_.clear();
    }
    std::optional<runtime::Deadline> PythonState::next_poll() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::optional<runtime::Deadline> result;
        for (const auto &[semantic, state] : polls_) {
            (void)semantic;
            if (state.enabled && (!result || state.next < *result)) {
                result = state.next;
            } else if (state.paused && !result) {
                // Keep the worker asleep until an explicit read or feedback rearms it.
                result = runtime::Deadline::max();
            }
        }
        return result;
    }
    bool PythonState::angle_command_fulfills_due(bool pending_poll) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto found = polls_.find(S::kAngles);
        const auto *command = base_capabilities_.command(CommandSemantic::kAngles);
        return command && command->returns_current_state && !stopped_ && found != polls_.end() &&
               found->second.enabled && found->second.channel.angle_feedback != AngleFeedbackPolicy::kQueryOnly &&
               (pending_poll || found->second.next <= now_());
    }
    std::optional<PythonState::PollTicket> PythonState::take_poll(std::optional<S> only) {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto now = now_();
        auto selected = polls_.end();
        runtime::DuePoll<runtime::Deadline, S> due{now};
        for (auto it = polls_.begin(); it != polls_.end(); ++it) {
            if ((!only || it->first == *only) && it->second.enabled && due.consider(it->second.next, it->first)) {
                selected = it;
            }
        }
        if (selected == polls_.end()) {
            return std::nullopt;
        }
        auto &state = selected->second;
        const auto periods = runtime::advance_poll(state.next, state.channel.interval, now);
        const bool command_only =
            selected->first == S::kAngles && state.channel.angle_feedback == AngleFeedbackPolicy::kCommandFeedbackOnly;
        state.missed += command_only ? periods : periods - 1;
        return command_only ? std::nullopt
                            : std::optional<PollTicket>{{selected->first, state.feedback, plan_sequence_}};
    }
    bool PythonState::poll_needed(const PollTicket &ticket) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto found = polls_.find(ticket.semantic);
        return !stopped_ && ticket.plan == plan_sequence_ && found != polls_.end() && found->second.enabled &&
               found->second.feedback == ticket.feedback;
    }
    void PythonState::project_health(HandHealth &health) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto now = now_();
        const auto caps = capabilities_locked(base_capabilities_);
        health.channels.clear();
        health.force_fields.clear();
        health.polling_active = !stopped_ && std::any_of(polls_.begin(), polls_.end(),
                                                         [](const auto &item) { return item.second.enabled; });
        for (const auto &capability : caps.telemetry) {
            const auto semantic = capability.semantic;
            ChannelMetrics channel;
            channel.channel = python_health_channel(semantic);
            channel.supported = disabled_.count(semantic) == 0;
            if (const auto found = current_.metadata.find(semantic); found != current_.metadata.end()) {
                auto meta = found->second;
                if (stopped_) {
                    meta = SampleMeta::unavailable(meta.connection_generation);
                }
                complete_freshness(meta, &capability, now);
                channel.data_age = {meta.valid, meta.stale, meta.age, meta.sequence, meta.connection_generation};
            }
            if (!stopped_) {
                if (const auto found = polls_.find(semantic); found != polls_.end()) {
                    const auto &state = found->second;
                    channel.polling_active = state.enabled;
                    channel.polling_paused = state.paused;
                    channel.requested_hz = (state.enabled || state.paused)
                                               ? 1'000'000.0 / static_cast<double>(state.channel.interval.count())
                                               : 0;
                    const auto seconds = std::chrono::duration<double>(now - state.started).count();
                    channel.achieved_hz = seconds > 0 ? static_cast<double>(state.feedback) / seconds : 0;
                    channel.completed_reads = state.reads;
                    channel.feedback_samples = state.feedback;
                    channel.command_feedback_samples = state.commands;
                    channel.missed_deadlines = state.missed;
                    channel.timeouts = state.timeouts;
                    if (semantic == S::kAngles) {
                        channel.feedback_policy = state.channel.angle_feedback;
                    }
                }
            }
            health.channels.push_back(std::move(channel));
        }
        for (const auto &field : caps.force_fields()) {
            ForceFieldMetrics metrics;
            metrics.field = field.name;
            metrics.supported = field.supported;
            metrics.query_channel = field.query_channel;
            if (!stopped_) {
                if (const auto found = field_intervals_.find(metrics.field); found != field_intervals_.end()) {
                    metrics.requested_hz = 1'000'000.0 / static_cast<double>(found->second.count());
                }
                if (field.query_channel) {
                    const auto found = polls_.find(field.query_channel.value_or(S::kForce));
                    if (found != polls_.end() && found->second.enabled) {
                        const auto &state = found->second;
                        metrics.query_hz = 1'000'000.0 / static_cast<double>(state.channel.interval.count());
                        const auto elapsed = std::chrono::duration<double>(now - state.started).count();
                        if (elapsed > 0 && field.supported.value_or(false)) {
                            metrics.achieved_hz = static_cast<double>(state.feedback) / elapsed;
                        }
                    }
                }
            }
            health.force_fields.push_back(std::move(metrics));
        }
        health_->project(health);
    }
    void PythonState::project(HandSnapshot &snapshot, const View &view, const DeviceCapabilities &caps) const {
        snapshot.snapshot_sequence = view.sequence;
        visit_snapshot_samples(snapshot, [&](auto &sample, S semantic) {
            if (!sample) {
                return;
            }
            const auto found = view.metadata.find(semantic);
            if (found != view.metadata.end()) {
                const auto origin = sample->meta.origin;
                const auto range = sample->meta.within_declared_range;
                sample->meta = found->second;
                sample->meta.origin = origin;
                sample->meta.within_declared_range = range;
                complete_freshness(sample->meta, caps.telemetry_channel(semantic), now_());
            }
        });
        if (const auto identity = view.samples.find("python/identity"); identity != view.samples.end()) {
            snapshot.device_info = std::any_cast<DeviceIdentity>(identity->second.value);
            // Identity owns its logical sequence, independently of native queries.
            snapshot.device_info->meta.connection_generation = identity->second.device_generation;
            complete_freshness(snapshot.device_info->meta, nullptr, now_());
        }
        std::vector<std::pair<S, runtime::Sample>> scalars;
        for (const auto semantic : {S::kForceFns, S::kForceFts, S::kForceFds, S::kForcePx}) {
            if (config_.model != Model::kL20Lite) {
                break;
            }
            const auto scalar = view.samples.find(domain(semantic));
            if (scalar != view.samples.end() && scalar->second.value.type() == typeid(ForceSample)) {
                scalars.emplace_back(semantic, scalar->second);
            }
        }
        std::sort(scalars.begin(), scalars.end(), [](const auto &left, const auto &right) {
            return left.second.received_at < right.second.received_at;
        });
        for (const auto &[semantic, scalar] : scalars) {
            auto sample = std::any_cast<ForceSample>(scalar.value);
            if (const auto meta = view.metadata.find(semantic); meta != view.metadata.end()) {
                sample.meta = meta->second;
                sample.meta.origin = TelemetryValueOrigin::kDeviceMeasured;
                for (auto &field : sample.fields) {
                    field.meta = sample.meta;
                }
            }
            if (!snapshot.force) {
                snapshot.force = sample;
            } else {
                merge_force_samples(*snapshot.force, sample);
            }
        }

        if (!snapshot.force && caps.telemetry_channel(S::kForce)) {
            snapshot.force.emplace();
        }
        if (snapshot.force) {
            for (auto &field : snapshot.force->fields) {
                const auto meta = view.metadata.find(field.query_channel);
                if (meta != view.metadata.end()) {
                    const auto origin = field.meta.origin;
                    field.meta = meta->second;
                    field.meta.origin =
                        origin == TelemetryValueOrigin::kNone ? TelemetryValueOrigin::kDeviceMeasured : origin;
                }
            }
            for (const auto &field : caps.force_fields()) {
                if (field.supported == false && !snapshot.force->field(field.name) &&
                    std::find(snapshot.force->unsupported_fields.begin(), snapshot.force->unsupported_fields.end(),
                              field.name) == snapshot.force->unsupported_fields.end()) {
                    snapshot.force->unsupported_fields.emplace_back(field.name);
                }
            }
            complete_force_meta(*snapshot.force, snapshot.force->meta.connection_generation, caps);
            complete_freshness(snapshot.force->meta, caps.telemetry_channel(S::kForce), now_());
        }
    }
}

namespace linkerbot::hand::unified_detail {
    void read_python_scalar(runtime::DeviceRuntime &device, const HandDeviceConfig &config,
                            TelemetrySemantic semantic) {
        const auto caps = declared_capabilities(config);
        const auto field = semantic == TelemetrySemantic::kForceFns   ? "fns"
                           : semantic == TelemetrySemantic::kForceFts ? "fts"
                           : semantic == TelemetrySemantic::kForceFds ? "fds"
                                                                      : "px";
        const uint8_t opcode = semantic == TelemetrySemantic::kForceFns   ? 0x20
                               : semantic == TelemetrySemantic::kForceFts ? 0x21
                               : semantic == TelemetrySemantic::kForceFds ? 0x22
                                                                          : 0x23;
        const auto id = caps.transport.request_id.value_or(config.side == HandSide::kLeft ? 0x28U : 0x27U);
        runtime::TransactionPlan plan;
        plan.domain = "python/" + std::string(python_polling_domain(semantic));
        plan.keys = {plan.domain};
        can::Message request{};
        request.id = id;
        request.dlc = 1;
        request.data[0] = opcode;
        request.format = can::FrameFormat::kClassic;
        plan.frames = {request};
        plan.consume = [id, opcode, semantic, field,
                        names = caps.force_field(field).sensor_names](const can::Message &message) {
            if (message.id != id || message.is_fd || message.is_extended || message.is_brs || message.dlc == 0 ||
                message.data[0] != opcode) {
                return protocol::Progress::unmatched();
            }
            if (message.dlc != 6) {
                throw ProtocolError("force scalar response must contain five values");
            }
            ForceSample result;
            ForceFieldSample sample;
            sample.name = field;
            sample.query_channel = semantic;
            for (size_t i = 0; i < 5; ++i) {
                const auto value = message.data[i + 1];
                sample.sensor_names.emplace_back(names.at(i));
                sample.raw.push_back(std::vector<ForceValue>{ForceValue{static_cast<int64_t>(value)}});
                sample.units.push_back(std::nullopt);
                sample.encodings.emplace_back("u8");
                sample.valid_values.push_back(
                    std::vector<bool>{semantic != TelemetrySemantic::kForceFds || value <= 127});
            }
            if (std::all_of(sample.valid_values.begin(), sample.valid_values.end(),
                            [](const auto &mask) { return mask && mask->front(); })) {
                sample.valid_values.clear();
            }
            result.fields.push_back(std::move(sample));
            return protocol::Progress::complete(std::move(result));
        };
        (void)device.execute(std::move(plan), runtime::Deadline::max());
    }
}
