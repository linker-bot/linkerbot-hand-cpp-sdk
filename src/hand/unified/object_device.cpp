#include "detail/object_device.hpp"
#include "../detail/hop_tactile.hpp"
#include "detail/cached_snapshot.hpp"
#include "detail/common.hpp"
#include "detail/connection_initializer.hpp"
#include "detail/force.hpp"
#include "detail/freshness.hpp"
#include "detail/python_polling.hpp"
#include "detail/runtime_access.hpp"
#include <linkerbot/hand/conversion.hpp>
#include <linkerbot/hand/o30/v25.hpp>
#include <linkerbot/hand/protocol/hop_identity.hpp>

#include <algorithm>

namespace linkerbot::hand::unified_detail {
    namespace {
        namespace z = l30_z::protocol;
        namespace hop = protocol::hop;
        using T = TelemetrySemantic;
        using C = CommandSemantic;
        using namespace std::chrono_literals;

        std::string domain(T semantic) { return "object/" + std::to_string(static_cast<unsigned>(semantic)); }

        uint8_t read_code(T semantic) {
            switch (semantic) {
            case T::kAngles:
                return z::kPosition;
            case T::kMeasuredSpeeds:
                return z::kSpeed;
            case T::kCurrents:
                return z::kCurrent;
            case T::kTemperatures:
                return z::kTemperature;
            case T::kFaults:
                return z::kFault;
            default:
                throw UnsupportedOperationError("unsupported L30 query");
            }
        }

    }

    ObjectDevice::ObjectDevice(std::shared_ptr<transport::Session> session, const HandDeviceConfig &config)
        : caps_(declared_capabilities(config)),
          address_(caps_.transport.request_id.value_or(config.address.value_or(1))),
          six_axis_(uses_six_axis_objects(config)), legacy_hop_ack_(config.l6_protocol != L6Protocol::kClassic),
          brs_(config.hop_brs), batch_tactile_(config.model == Model::kO30 && config.o30_tactile_batch_reads) {
        std::vector<transport::RouteKey> routes;
        if (torque()) {
            auto route = [&](uint8_t command, bool write = false) {
                routes.push_back({z::request_id(address_, command, write) | z::kResponseBit, true});
            };
            for (auto command : {z::kAddress, z::kVersion, z::kProduct, z::kPosition, z::kSpeed, z::kTemperature,
                                 z::kFault, z::kCurrent}) {
                route(command);
            }
            for (auto command : z::kFingers) {
                route(command);
            }
            for (auto command : {z::kPosition, z::kTorque, z::kSpeed, z::kEnable}) {
                route(command, true);
            }
        } else {
            routes.push_back({o6::hop::response_id(address_), false});
        }
        const auto endpoint = torque() ? "l30/torque/"
                              : six()  ? (legacy_hop_ack_ ? "l6/hop/" : "o6/hop/")
                              : v25()  ? "o30/"
                                       : "a30/hop/";
        core_ = runtime::DeviceRuntime::acquire(session, endpoint + std::to_string(address_), routes);
    }

    ObjectDevice::~ObjectDevice() {
        try {
            core_->close();
        } catch (...) {
            core_->quiesce_for_destruction();
        }
    }

    HandHealth ObjectDevice::health() const {
        auto result = core_->health();
        if (v25()) {
            for (const auto &field : caps_.telemetry) {
                const auto key = domain(field.semantic);
                const auto channel = std::find_if(result.channels.begin(), result.channels.end(),
                                                  [&](const auto &metric) { return metric.channel == key; });
                if (channel != result.channels.end()) {
                    channel->channel = python_health_channel(field.semantic);
                }
            }
        }
        return result;
    }

    ObjectDevice::Bytes ObjectDevice::exchange(uint8_t command, runtime::Deadline deadline, const Bytes &values) {
        const auto counter = counters_.next(command, !values.empty());
        return core_->query<Bytes>(z::transaction(address_, command, counter, values), deadline);
    }

    ObjectDevice::Bytes ObjectDevice::transfer(uint8_t mi, const size_t offset, size_t length, bool configured,
                                               runtime::Deadline deadline, const Bytes &values, bool batch_fd) {
        const bool fd = caps_.transport.kind == TransportKind::kCanFd;
        const auto capacity = fd && batch_fd && values.empty() ? size_t{255} : o6::hop::max_payload_bytes(fd);
        if (!values.empty() && values.size() < length) {
            throw ValidationError("short HOP object write");
        }
        Bytes result;
        result.reserve(length);
        while (result.size() < length) {
            const auto start = result.size();
            const auto count = std::min(capacity, length - start);
            Bytes write;
            if (!values.empty()) {
                const auto *first = values.data() + start;
                write.assign(first, first + count);
            }
            auto plan = v25()
                            ? o30::v25::range_transaction(address_, {mi, configured}, offset + start, count, write, fd)
                            : hop::range_transaction(address_, mi, offset + start, count, write, configured, fd);
            for (auto &frame : plan.frames) {
                frame.is_brs = fd && brs_;
            }
            const auto part = core_->query<Bytes>(std::move(plan), deadline);
            if (part.size() != count) {
                throw ProtocolError("short HOP object range");
            }
            result.insert(result.end(), part.begin(), part.end());
        }
        return result;
    }

    template <typename S>
    std::vector<double> ObjectDevice::transfer_six(const hop::SixObject<S> &object, runtime::Deadline deadline,
                                                   const Bytes &values) {
        const bool fd = caps_.transport.kind == TransportKind::kCanFd;
        const auto width = hop::six_width(object.mi);
        Bytes received(10 * width);
        for (const auto &[start, count] : hop::six_spans(width, fd)) {
            const auto slice = (start - 5) * width;
            Bytes payload;
            if (!values.empty()) {
                payload.assign(values.begin() + slice, values.begin() + slice + count * width);
            }
            auto part = transfer(object.mi, start * width, count * width, object.configured, deadline, payload);
            std::copy(part.begin(), part.end(), received.begin() + slice);
        }
        const auto raw = hop::decode_six(received, width);
        return {raw.begin(), raw.end()};
    }

    bool ObjectDevice::a30_mapping_verified() const {
        const auto generation = mapping_generation_.load();
        return generation != 0 && generation == core_->runtime_health().device_generation;
    }

    DeviceIdentity ObjectDevice::identify(runtime::Deadline deadline) {
        auto operation = core_->operation(deadline);
        DeviceIdentity result;
        result.model = caps_.model;
        result.side = caps_.side;
        result.address = address_;
        if (torque()) {
            z::IdentityReader reader(address_);
            try {
                for (auto command : reader.commands) {
                    reader.offer(command, exchange(command, deadline));
                }
            } catch (const std::invalid_argument &error) {
                throw IdentityProtocolError(error.what());
            }
            result = reader.device_identity();
        } else {
            o30_fault_write_verified_ = false;
            const bool a30 = !v25() && !six();
            const auto generation = core_->runtime_health().device_generation;
            hop::IdentityReader reader(model_spelling(caps_.model));
            const auto invalidate_changed_mapping = [&] {
                if (!a30 || !mapping_identity_) {
                    return;
                }
                const auto &expected = mapping_identity_->hop_fields;
                for (const auto &[key, field] : reader.fields()) {
                    const auto prior = expected.find(key);
                    if (prior == expected.end() || prior->second.second != field.second) {
                        mapping_generation_ = 0;
                        return;
                    }
                }
            };
            try {
                while (!reader.done()) {
                    const auto field = reader.request();
                    reader.offer(transfer(o6::hop::kMiProductInfo, field.si, field.length, false, deadline));
                }
                const auto expected = caps_.side == HandSide::kLeft ? IdentitySide::kLeft : IdentitySide::kRight;
                if (reader.reported_side() && reader.reported_side() != expected) {
                    throw IdentityMismatchError("HOP reported side does not match configuration");
                }
                result = reader.device_identity();
                result.side = caps_.side;
                result.address = address_;
                if (a30) {
                    invalidate_changed_mapping();
                    const auto mapping = transfer(0, a30::kMapping, 1, true, deadline);
                    a30::check_mapping(mapping);
                    // The identity operation may outlive its public waiter.
                    // Never authorize writes to a replacement before the caller
                    // has a chance to observe an identity mismatch.
                    if (mapping_identity_ && physical_identity_changed(*mapping_identity_, result)) {
                        throw IdentityMismatchError("connected physical device identity changed");
                    }
                    mapping_identity_ = result;
                    mapping_generation_ = generation;
                }
            } catch (const TimeoutError &) {
                // Missing evidence is not a change. Even a partial new identity
                // can prove a change before a subsequent read stops responding.
                invalidate_changed_mapping();
                throw;
            } catch (const std::invalid_argument &error) {
                if (a30) {
                    mapping_generation_ = 0;
                }
                throw IdentityProtocolError(error.what());
            } catch (...) {
                if (a30) {
                    mapping_generation_ = 0;
                }
                throw;
            }
            o30_fault_write_verified_ = v25() && result.protocol_version == "0.0.4";
        }
        result.timestamp = core_->response_provenance().received_at;
        return result;
    }

    std::vector<o30::SensorInfo> ObjectDevice::sensor_info(runtime::Deadline deadline) {
        if (torque()) {
            throw UnsupportedOperationError("L30 torque has fixed sensor geometry");
        }
        auto operation = core_->operation(deadline);
        try {
            hand::detail::discover_hop_sensors(
                *core_, sensor_cache_, caps_.transport.kind == TransportKind::kCanFd,
                [&](const hop::SensorRequest &request) {
                    return request.write
                               ? transfer(request.mi, request.si, request.length, false, deadline, {request.finger})
                               : transfer(request.mi, request.si, request.length, false, deadline);
                });
        } catch (const std::invalid_argument &error) {
            throw ProtocolError(error.what());
        }
        return {sensor_cache_.metadata.begin(), sensor_cache_.metadata.end()};
    }

    void ObjectDevice::write_can_configuration(uint8_t si, const Bytes &payload, runtime::Deadline deadline) {
        const bool rts = detail::hop_can_write_rts(si, payload.data(), payload.size(), legacy_hop_ack_);
        auto operation = core_->operation(deadline);
        const bool fd = caps_.transport.kind == TransportKind::kCanFd;
        auto plan = hop::range_transaction(address_, detail::kHopCanMi, si, static_cast<uint8_t>(payload.size()),
                                           payload, rts, fd);
        plan.consume = {}; // A changed address/bitrate may make an old-route reply impossible.
        for (auto &frame : plan.frames) {
            frame.is_brs = fd && brs_;
        }
        (void)core_->execute(std::move(plan), deadline);
    }

    ForceSample ObjectDevice::force(runtime::Deadline deadline) {
        if (!torque()) {
            const bool fd = caps_.transport.kind == TransportKind::kCanFd;
            auto round = hand::detail::read_hop_sensors(
                *core_, sensor_cache_, fd,
                [&, first = true](uint8_t index) mutable {
                    // A six-axis finger owns its selector through the final
                    // verification read. Yield only before the next selector.
                    if (v25() || (six() && !first)) {
                        RuntimeAccess::stage_boundary(*core_);
                    }
                    first = false;
                    return transfer(o6::hop::kMiSensorCommand, 0x6e, 1, false, deadline, {index});
                },
                [&](uint8_t mi, uint8_t si, size_t count) {
                    if (v25()) {
                        RuntimeAccess::stage_boundary(*core_);
                    }
                    return transfer(mi, si, count, false, deadline, {}, batch_tactile_);
                },
                batch_tactile_);
            return hop::descriptor_force_sample(round, {}, true);
        }
        l30::Snapshot source;
        auto &data = source.force_sensor.emplace();
        std::array<l30::FingerForceData *, 5> fingers{&data.thumb, &data.index, &data.middle, &data.ring, &data.pinky};
        for (size_t i = 0; i < fingers.size(); ++i) {
            const auto bytes = exchange(z::kFingers[i], deadline);
            std::array<uint8_t, l30::protocol::kTactileDataLength> raw{};
            if (bytes.size() != raw.size()) {
                throw ProtocolError("invalid L30 tactile length");
            }
            std::copy(bytes.begin(), bytes.end(), raw.begin());
            data.timestamp = core_->response_provenance().received_at;
            *fingers[i] = l30::FingerForceData::from_payload(l30::kAllFingers[i], raw, data.timestamp);
        }
        auto snapshot = unified_snapshot(source, caps_.model, caps_.side, caps_);
        if (!snapshot.force) {
            throw InternalError("missing L30 tactile sample");
        }
        return std::move(*snapshot.force);
    }

    void ObjectDevice::publish(T semantic, std::vector<double> values, bool command) {
        auto provenance = core_->response_provenance();
        if (command) {
            provenance.origin = protocol::Origin::command_feedback;
        }
        core_->publish(domain(semantic), std::move(values), std::move(provenance));
    }

    void ObjectDevice::project(HandSnapshot &snapshot, T semantic, const runtime::Sample &source) const {
        visit_snapshot_samples(snapshot, [&](auto &target, T channel) {
            if (semantic != channel) {
                return;
            }
            using Sample = typename std::decay_t<decltype(target)>::value_type;
            auto &sample = target.emplace();
            const auto meta = object_metadata(source, caps_, semantic);
            if constexpr (std::is_same_v<Sample, ForceSample>) {
                sample = std::any_cast<const ForceSample &>(source.value);
                sample.meta = meta;
                for (auto &field : sample.fields) {
                    field.meta = meta;
                }
            } else {
                const auto &raw = std::any_cast<const std::vector<double> &>(source.value);
                sample.meta = meta;
                sample.raw.assign(raw.begin(), raw.end());
                if constexpr (std::is_same_v<Sample, FaultSample>) {
                    for (auto byte : sample.raw) {
                        sample.statuses.push_back(decode_fault_status(byte, torque()           ? 0xff
                                                                            : (v25() || six()) ? 0xcf
                                                                                               : 0xef));
                    }
                } else if constexpr (std::is_same_v<Sample, AngleSample>) {
                    sample.percent = raw_angles_to_percent(raw, caps_);
                    sample.physical_rad = raw_angles_to_physical_rad(raw, caps_);
                    sample.meta.within_declared_range = raw_angles_within_declared_range(raw, caps_);
                } else if (torque() && (semantic == T::kConfiguredSpeeds || semantic == T::kConfiguredTorques)) {
                    sample.meta.origin = TelemetryValueOrigin::kCommandCache;
                    sample.meta.delivery = TelemetryDelivery::kCommandCache;
                }
            }
        });
    }

    HandSnapshot ObjectDevice::get_snapshot() const {
        HandSnapshot snapshot;
        snapshot.model = caps_.model;
        snapshot.side = caps_.side;
        snapshot.captured_at = runtime::Clock::now();
        snapshot.connection_generation = core_->runtime_health().device_generation;
        for (const auto &channel : caps_.telemetry) {
            if (const auto sample = core_->snapshot(domain(channel.semantic)); sample && sample->valid) {
                project(snapshot, channel.semantic, *sample);
            }
        }
        project_joints(snapshot, caps_);
        return snapshot;
    }

    TelemetrySample ObjectDevice::read(T semantic, runtime::Deadline deadline) {
        auto operation = core_->operation(deadline);
        if (semantic == T::kForce) {
            auto value = force(deadline);
            core_->publish(domain(semantic), std::move(value), core_->response_provenance());
        } else if (six()) {
            if (!caps_.telemetry_channel(semantic)) {
                throw UnsupportedOperationError("unsupported six-axis HOP telemetry");
            }
            publish(semantic, transfer_six(hop::six_object(hop::kSixReads, semantic), deadline));
        } else if (v25()) {
            const auto object = o30::v25::object(semantic);
            publish(semantic, o30::v25::decode(transfer(object.mi, 0, o30::v25::kWireSize, object.rts, deadline)));
        } else if (!torque()) {
            if (!a30_mapping_verified()) {
                throw UnsupportedOperationError("A30 joint mapping has not been verified as disabled");
            }
            const auto object = a30::object(semantic);
            const auto bytes = transfer(object.mi, 0, a30::kWireSize, object.configured, deadline);
            const auto raw = hop::decode_v36(bytes, a30::kSlots);
            publish(semantic, {raw.begin(), raw.end()});
        } else if (semantic != T::kConfiguredSpeeds && semantic != T::kConfiguredTorques) {
            const auto bytes = exchange(read_code(semantic), deadline);
            if (semantic == T::kFaults || semantic == T::kTemperatures) {
                if (bytes.size() != l30::kJointCount) {
                    throw ProtocolError("invalid L30 byte vector");
                }
                publish(semantic, {bytes.begin(), bytes.end()});
            } else {
                if (bytes.size() != l30::protocol::kVectorPayloadBytes) {
                    throw ProtocolError("invalid L30 vector");
                }
                const auto raw = z::decode_i16(bytes);
                publish(semantic, {raw.begin(), raw.end()});
            }
        }
        HandSnapshot snapshot;
        if (auto sample = core_->snapshot(domain(semantic)); sample && sample->valid) {
            project(snapshot, semantic, *sample);
        }
        return telemetry_sample(snapshot, semantic);
    }

    CommandOutcome ObjectDevice::write(const CommandRequest &request) {
        const auto deadline = runtime::deadline_after(request.timeout);
        auto operation = core_->operation(deadline, request.cancellation);
        if (torque()) {
            uint8_t command;
            switch (request.semantic) {
            case C::kAngles:
                command = z::kPosition;
                break;
            case C::kSpeeds:
                command = z::kSpeed;
                break;
            case C::kTorques:
                command = z::kTorque;
                break;
            default:
                throw UnsupportedOperationError("unsupported L30 command");
            }
            std::array<int16_t, l30::kJointCount> raw{};
            if (request.raw_values.size() != raw.size()) {
                throw ValidationError("L30 requires 17 joint values");
            }
            std::copy(request.raw_values.begin(), request.raw_values.end(), raw.begin());
            const auto encoded = l30::protocol::encode_i16_vector(raw);
            exchange(command, deadline, {encoded.begin() + 2, encoded.end()});
            if (command != z::kPosition) {
                publish(command == z::kSpeed ? T::kConfiguredSpeeds : T::kConfiguredTorques, request.raw_values, true);
            }
            return {1, true};
        }
        if (six()) {
            if (!caps_.command(request.semantic)) {
                throw UnsupportedOperationError("unsupported six-axis HOP command");
            }
            std::array<uint16_t, 6> raw{};
            if (request.raw_values.size() != raw.size()) {
                throw ValidationError("HOP requires six joint values");
            }
            std::copy(request.raw_values.begin(), request.raw_values.end(), raw.begin());
            const auto &object = hop::six_object(hop::kSixWrites, request.semantic);
            const auto width = hop::six_width(object.mi);
            const auto feedback = transfer_six(object, deadline, hop::encode_six(raw, width));
            if (request.semantic == C::kAngles) {
                publish(T::kAngles, feedback, true);
            }
            return {hop::six_spans(width, caps_.transport.kind == TransportKind::kCanFd).size(), true};
        }
        if (v25()) {
            const auto object = o30::v25::object(request.semantic);
            const auto bytes = o30::v25::encode(request.raw_values);
            const auto feedback = transfer(object.mi, 0, bytes.size(), object.rts, deadline, bytes);
            if (request.semantic == C::kAngles) {
                publish(T::kAngles, o30::v25::decode(feedback), true);
            }
            const auto capacity = o6::hop::max_payload_bytes(caps_.transport.kind == TransportKind::kCanFd);
            return {(bytes.size() + capacity - 1) / capacity, true};
        }
        if (!a30_mapping_verified()) {
            throw UnsupportedOperationError("A30 joint mapping has not been verified as disabled");
        }
        const auto object = a30::object(request.semantic);
        const auto raw = hop::encode_v36(a30::kSlots, {request.raw_values.begin(), request.raw_values.end()});
        const auto feedback = transfer(object.mi, 0, raw.size(), object.configured, deadline, raw);
        if (request.semantic == C::kAngles) {
            const auto joints = hop::decode_v36(feedback, a30::kSlots);
            publish(T::kAngles, {joints.begin(), joints.end()}, true);
        }
        const auto capacity = o6::hop::max_payload_bytes(caps_.transport.kind == TransportKind::kCanFd);
        return {(raw.size() + capacity - 1) / capacity, true};
    }

    CommandOutcome ObjectDevice::operate(DeviceOperation action, runtime::Deadline deadline,
                                         const std::vector<double> &raw) {
        if ((six() || v25()) && action == DeviceOperation::kSaveParameters) {
            auto operation = core_->operation(deadline);
            const auto response = transfer(detail::kHopCanMi, detail::kHopCanSaveSi, 1, legacy_hop_ack_, deadline, {1});
            detail::check_hop_save_response(response.data(), response.size(), legacy_hop_ack_);
            return {1, true};
        }
        if (v25() && (action == DeviceOperation::kClearFaults || action == DeviceOperation::kForceSetAngles)) {
            auto operation = core_->operation(deadline);
            if (!o30_fault_write_verified_) {
                throw UnsupportedOperationError("O30 fault writes require verified HOP 0.0.4");
            }
            // Validate and encode the full target before clearing any fault.
            const auto target = action == DeviceOperation::kForceSetAngles ? o30::v25::encode(raw) : Bytes{};
            const auto clear = o30::v25::encode(std::vector<double>(o30::kJointCount, 1));
            const auto capacity = o6::hop::max_payload_bytes(caps_.transport.kind == TransportKind::kCanFd);
            const auto frames = (clear.size() + capacity - 1) / capacity;
            (void)transfer(o30::protocol::kMiFaultV004, 0, clear.size(), false, deadline, clear);
            if (target.empty()) {
                return {frames, true};
            }
            const auto feedback = transfer(o30::protocol::kMiPosition, 0, target.size(), false, deadline, target);
            publish(T::kAngles, o30::v25::decode(feedback), true);
            return {2 * frames, true};
        }
        if (!torque() || (action != DeviceOperation::kEnable && action != DeviceOperation::kDisable)) {
            throw UnsupportedOperationError("unsupported device operation");
        }
        auto operation = core_->operation(deadline);
        const auto steps = z::enable_sequence(action == DeviceOperation::kEnable);
        if (steps.back().after_ack.count() && runtime::Clock::now() + steps.back().after_ack >= deadline) {
            throw TimeoutError("L30 enable needs a 200 ms disable interval");
        }
        for (const auto &step : steps) {
            if (step.after_ack.count()) {
                const auto ready = runtime::Clock::now() + step.after_ack;
                if (ready >= deadline) {
                    throw TimeoutError("L30 enable deadline expired after disable");
                }
                core_->wait_until(ready);
            }
            exchange(z::kEnable, deadline, z::enable_payload(step.enabled));
        }
        return {steps.size(), true};
    }

    CommandOutcome submit_command(ObjectDevice &device, const CommandRequest &request) { return device.write(request); }
    TelemetrySample read_telemetry(ObjectDevice &device, T semantic, std::chrono::milliseconds timeout) {
        return device.read(semantic, runtime::deadline_after(timeout));
    }
    CommandOutcome operate_device(ObjectDevice &device, DeviceOperation operation, std::chrono::milliseconds timeout) {
        return device.operate(operation, runtime::deadline_after(timeout));
    }
    DeviceIdentity read_identity(ObjectDevice &device, HandSide, std::chrono::milliseconds timeout) {
        return device.identify(runtime::deadline_after(timeout));
    }
    void start_device_polling(ObjectDevice &device, const PollingPlan &plan) {
        std::vector<runtime::DeviceRuntime::PollTask> tasks;
        for (const auto &channel : plan) {
            auto &task = tasks.emplace_back();
            task.name = domain(channel.semantic);
            task.period = channel.interval;
            task.isolate_failure = device.is_o30();
            task.run = [&device, semantic = channel.semantic](runtime::CancellationToken) {
                device.read(semantic, runtime::deadline_after(100ms));
            };
        }
        device.runtime()->start_polling(std::move(tasks));
    }
} // namespace linkerbot::hand::unified_detail
