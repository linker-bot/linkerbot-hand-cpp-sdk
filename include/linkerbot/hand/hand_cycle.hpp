#pragma once

#include <linkerbot/hand/l20/protocol_backend.hpp>
#include <linkerbot/hand/l30_z/protocol.hpp>
#include <linkerbot/hand/l6/protocol_backend.hpp>
#include <linkerbot/hand/protocol/hop_sensors.hpp>
#include <linkerbot/transport/transaction_cycle.hpp>

namespace linkerbot::hand::cycle {
    using transport::cycle::Decoded;
    using transport::cycle::duration;
    using transport::cycle::Duration;
    using transport::cycle::Plan;
    using transport::cycle::Progress;
    using transport::cycle::TransactionCycle;

    using transport::cycle::EncodedReply;
    using transport::cycle::Match;
    using transport::cycle::Stage;

    struct Hop {
        uint32_t id;
        uint8_t control, start, length;
        std::string echo;
        bool deliver_range = false;
        std::array<std::optional<uint8_t>, 256> data{};
        unsigned count = 0;
        std::string assembled() const {
            // One object range, not a CAN frame: EDL can be as large as 255.
            std::string bytes{char(control), char(start), char(length)};
            bytes.reserve(3U + length);
            for (unsigned i = 0; i < length; ++i) {
                bytes.push_back(static_cast<char>(data[i].value()));
            }
            return bytes;
        }
        Progress accept(const can::Message &m) {
            if (m.id != id || m.is_extended) {
                return Progress::unrelated;
            }
            const auto &p = m.data;
            if (m.dlc < 3 || m.dlc > p.size() || p[2] > m.dlc - 3) {
                return Progress::invalid;
            }
            if ((p[0] & 0x7f) == 0x4f && (control & 0x7f) != 0x4f) {
                return p[2] == 1 && !p[3] ? Progress::unrelated : Progress::invalid;
            }
            if (p[0] != control) {
                return Progress::unrelated;
            }
            if (!p[2]) {
                return Progress::invalid;
            }
            const int pos = int(p[1]) - start, end = pos + p[2];
            if (pos >= length || end <= 0) {
                return Progress::unrelated;
            }
            if (pos < 0 || end > length) {
                return Progress::invalid;
            }
            // Do not bypass transport validation for illegal lengths/flags.
            if (deliver_range &&
                ((!m.is_fd && (m.is_brs || m.dlc > 8)) ||
                 (m.dlc > 8 && can::vendor_dlc_to_length(can::vendor_length_to_dlc(m.dlc)) != m.dlc))) {
                deliver_range = false;
            }
            for (int i = pos; i < end; ++i) {
                const uint8_t value = p[3 + i - pos];
                if ((!echo.empty() && uint8_t(echo[i]) != value) || (data[i] && *data[i] != value)) {
                    return Progress::invalid;
                }
                if (!data[i]) {
                    data[i] = value;
                    ++count;
                }
            }
            return count == length ? Progress::complete : Progress::partial;
        }
    };

    struct Matrix {
        uint32_t id;
        bool extended;
        uint8_t opcode, rows, columns;
        std::optional<bool> resultant;
        std::array<std::optional<std::string>, 17> received{};
        int count = 0;

        Progress accept(const can::Message &m) {
            if (m.id != id || m.is_extended != extended || m.dlc == 0 || m.data[0] != opcode) {
                return Progress::unrelated;
            }
            if (m.dlc < 2) {
                return Progress::invalid;
            }
            auto row = m.data[1];
            if (row == 0xff) {
                if (!resultant) {
                    return Progress::invalid;
                }
                if (!*resultant) {
                    return Progress::unrelated;
                }
                if (m.dlc != 4) {
                    return Progress::invalid;
                }
                row = rows;
            } else {
                if (row >= rows && !(row & 15)) {
                    row >>= 4;
                }
                if (row >= rows || m.dlc != 2 + columns) {
                    return Progress::invalid;
                }
            }
            auto &saved = received[row];
            std::string data(reinterpret_cast<const char *>(m.data.data() + 2), m.dlc - 2);
            if (saved) {
                return *saved == data ? Progress::partial : Progress::invalid;
            }
            saved = std::move(data);
            return ++count == rows + resultant.value_or(false) ? Progress::complete : Progress::partial;
        }
    };

    // L30-Z read requests share a rolling nibble with explicit queries.
    // Allocate in wire order, including across a pause and route handoff.
    struct FrameCounter {
        std::atomic<unsigned> value;
        explicit FrameCounter(unsigned start) : value(start) {}
        unsigned next() { return value.fetch_add(1, std::memory_order_relaxed) & 15; }
    };
    inline void match_hop(Stage &stage, Hop codec) {
        if (!codec.length || codec.start + codec.length > 256 ||
            (!codec.echo.empty() && codec.echo.size() != codec.length)) {
            throw std::invalid_argument("invalid HOP range");
        }
        stage.consume = [codec = std::move(codec)](const can::Message &msg, Decoded *,
                                                   std::optional<EncodedReply> &result) mutable {
            const auto progress = codec.accept(msg);
            if (progress == Progress::complete && codec.deliver_range) {
                result.emplace(codec.id, codec.assembled());
            }
            return progress;
        };
    }

    inline void match_matrix(Stage &stage, Matrix codec) {
        if (!codec.rows || codec.rows > 16 || !codec.columns || codec.columns > 6) {
            throw std::invalid_argument("invalid tactile matrix");
        }
        stage.timed_boundary = true;
        stage.consume = [codec = std::move(codec)](const can::Message &msg, Decoded *,
                                                   std::optional<EncodedReply> &) mutable { return codec.accept(msg); };
    }

    inline void match_l30_ack(Stage &stage, uint32_t request, std::optional<uint8_t> z_counter) {
        namespace p = l30::protocol;
        namespace z = l30_z::protocol;
        if (stage.batch.frames.size() != 1 || stage.batch.frames.front().id != request) {
            throw std::invalid_argument("L30 ACK does not belong to the request");
        }
        if (z_counter) {
            if (!(request & z::kWriteBit)) {
                throw std::invalid_argument("not an L30 torque write");
            }
            const auto &frame = stage.batch.frames.front();
            if (frame.dlc <= 2 || *z_counter != frame.data[1]) {
                throw std::invalid_argument("invalid L30 torque write counter");
            }
            const auto id = request | z::kResponseBit;
            stage.consume = [request, id, ctrl = *z_counter](const can::Message &msg, Decoded *,
                                                             std::optional<EncodedReply> &) {
                if (!p::valid_frame(msg, id)) {
                    return Progress::unrelated;
                }
                try {
                    const auto reply =
                        z::decode_response({msg.data.begin(), msg.data.begin() + msg.dlc}, request, ctrl, false);
                    if (!reply) {
                        return Progress::unrelated;
                    }
                    z::check_write_ack(*reply);
                    return Progress::complete;
                } catch (const HandError &) {
                    return Progress::invalid;
                } catch (const std::invalid_argument &) {
                    return Progress::invalid;
                }
            };
        } else {
            if (p::parse_can_id(request).access != p::kAccessWrite) {
                throw std::invalid_argument("not an L30 write");
            }
            const auto id = p::expected_response_id(request);
            stage.consume = [id](const can::Message &msg, Decoded *, std::optional<EncodedReply> &) {
                if (!p::valid_frame(msg, id)) {
                    return Progress::unrelated;
                }
                try {
                    p::check_response_status(msg.data.data(), msg.dlc);
                    return Progress::complete;
                } catch (const HandError &) {
                    return Progress::invalid;
                }
            };
        }
    }

    inline bool torque_tactile(uint32_t request) {
        namespace z = l30_z::protocol;
        const auto code = static_cast<uint8_t>(request >> 12);
        return !(request & z::kWriteBit) && code >= z::kFingers.front() && code <= z::kFingers.back();
    }

    inline void match_l30_tactile(Stage &stage, uint32_t request, bool torque) {
        namespace p = l30::protocol;
        namespace z = l30_z::protocol;
        if (stage.batch.frames.size() != 1 || stage.batch.frames.front().id != request) {
            throw std::invalid_argument("L30 tactile matcher does not belong to the request");
        }
        protocol::TransactionPlan tx;
        if (torque) {
            if (!torque_tactile(request)) {
                throw std::invalid_argument("invalid L30 torque tactile request");
            }
            tx = z::transaction(static_cast<uint8_t>((request >> 20) & 31), static_cast<uint8_t>(request >> 12), 0);
        } else {
            const auto fields = p::parse_can_id(request);
            if (fields.access != p::kAccessRead || fields.parent != p::kParentTactile) {
                throw std::invalid_argument("invalid L30 tactile request");
            }
            tx = p::tactile_plan(fields.dst_id, fields.src_id, fields.subcmd);
        }
        stage.consume = [consume = std::move(tx.consume)](const can::Message &msg, Decoded *,
                                                          std::optional<EncodedReply> &) {
            try {
                using Kind = protocol::ProgressKind;
                switch (consume(msg).kind) {
                case Kind::unmatched:
                    return Progress::unrelated;
                case Kind::pending:
                    return Progress::partial;
                case Kind::complete:
                    return Progress::complete;
                case Kind::failed:
                    return Progress::invalid;
                }
            } catch (const HandError &) {
                return Progress::invalid;
            }
            return Progress::invalid;
        };
    }

    inline void stamp_counter(Stage &stage, std::shared_ptr<FrameCounter> counter) {
        for (const auto &frame : stage.batch.frames) {
            if (frame.dlc < 2) {
                throw std::invalid_argument("missing counter byte");
            }
        }
        stage.prepare = [counter = std::move(counter)](transport::MessageBatch &batch) {
            for (auto &frame : batch.frames) {
                frame.data[1] = (frame.data[1] & 0x0f) | (counter->next() << 4);
            }
        };
    }

    inline Hop hop_reply(uint32_t response_id, const std::string &request, bool selector) {
        constexpr auto header = protocol::hop::kHeaderBytes;
        if (request.size() < header) {
            throw std::invalid_argument("short HOP request");
        }
        const auto start = static_cast<uint8_t>(request[1]);
        const auto size = static_cast<uint8_t>(request[2]);
        if (!size || size + start > 256 || (selector && request.size() < header + size)) {
            throw std::invalid_argument("invalid HOP range or selector");
        }
        return {response_id, static_cast<uint8_t>(request[0]), start, size,
                selector ? request.substr(header, size) : std::string{}};
    }

    inline Matrix tactile_reply(uint32_t id, bool extended, uint8_t opcode, const std::string &request,
                                std::optional<bool> resultant) {
        if (request.size() < 2) {
            throw std::invalid_argument("short tactile request");
        }
        const auto shape = static_cast<uint8_t>(request[1]);
        return {id, extended, opcode, static_cast<uint8_t>(shape >> 4), static_cast<uint8_t>(shape & 15), resultant};
    }

    inline Match opcode_reply(uint32_t id, bool extended, uint8_t opcode) {
        return {id, extended, std::string(1, char(0xff)), std::string(1, char(opcode))};
    }

    inline std::vector<Match> l30_reply(uint32_t request, uint8_t node) {
        namespace p = l30::protocol;
        auto address = p::parse_can_id(request);
        if (address.dst_id != node || address.access != p::kAccessRead) {
            throw std::invalid_argument("L30 read route disagrees with request");
        }
        return {{address.response().to_int(), true, {}, {}}};
    }

    inline std::vector<Match> torque_reply(uint32_t request, const std::string &payload) {
        namespace z = l30_z::protocol;
        const auto id = request | z::kResponseBit;
        if (request & z::kWriteBit) {
            if (payload.size() < 2) {
                throw std::invalid_argument("short L30 write");
            }
            return {{id, true, {0, char(0xf0)}, {0, char(payload[1] & 0xf0)}}};
        }
        return {{id, true, {}, {}}};
    }

    // Copying a poll job copies each SDK consumer's transaction-local assembly.
    // Only our existing DeviceSession owns the transport and the receive route.
    inline Plan l6_plan(uint32_t id, bool tactile, const std::optional<std::array<uint8_t, 6>> &raw, double timeout,
                        double guard) {
        if (id != l6::kLeftArbitrationId && id != l6::kRightArbitrationId) {
            throw std::invalid_argument("invalid L6 endpoint");
        }
        const auto wait = duration(timeout);
        if (wait == Duration::zero()) {
            throw std::invalid_argument("missing L6 reply timeout");
        }
        const auto late = std::chrono::ceil<std::chrono::milliseconds>(duration(guard));
        Plan plan;
        auto append = [&](protocol::TransactionPlan tx) {
            auto &stage = plan.emplace_back();
            stage.batch.frames = std::move(tx.frames);
            stage.batch.gap = tx.gap;
            stage.decoded_result = true;
            stage.consume = [consume = std::move(tx.consume)](const can::Message &m, Decoded *decoded,
                                                              std::optional<EncodedReply> &) mutable {
                auto &result = *decoded;
                auto part = consume(m);
                if (part.kind == protocol::ProgressKind::unmatched) {
                    return Progress::unrelated;
                }
                result.received = true;
                if (part.kind == protocol::ProgressKind::failed || part.protocol_errors) {
                    return Progress::invalid;
                }
                if (part.kind != protocol::ProgressKind::complete) {
                    return Progress::partial;
                }
                if (auto *angle = std::any_cast<l6::AngleData>(&part.value)) {
                    result.feedback = part.origin == protocol::Origin::command_feedback;
                    result.raw.assign(reinterpret_cast<const char *>(angle->device_raw.data()),
                                      angle->device_raw.size());
                } else {
                    const auto &finger = std::any_cast<const l6::ForceSensorData &>(part.value);
                    for (const auto &row : finger.values) {
                        result.raw.append(reinterpret_cast<const char *>(row.data()), row.size());
                    }
                }
                return Progress::complete;
            };
            stage.timeout = wait;
            stage.guard = tx.late_guard;
        };
        if (tactile) {
            for (auto opcode : {l6::kThumbForceOpcode, l6::kIndexForceOpcode, l6::kMiddleForceOpcode,
                                l6::kRingForceOpcode, l6::kPinkyForceOpcode}) {
                append(l6::protocol::read_force(id, opcode, late));
                plan.back().yield_after = opcode != l6::kPinkyForceOpcode;
            }
        } else {
            append(l6::protocol::angle(id, raw, true, late));
        }
        return plan;
    }

    inline Plan l20_probe_plan(uint32_t id, double timeout, double guard) {
        using l20::protocol::TactileProfile;
        if (id != l6::kLeftArbitrationId && id != l6::kRightArbitrationId) {
            throw std::invalid_argument("invalid L20 endpoint");
        }
        const auto wait = duration(timeout);
        const auto late = duration(guard);
        // A copied poll plan gets fresh Matrix assemblers. Only this worker
        // writes the profile, and no finger can run until this round's probe succeeds.
        const auto profile = std::make_shared<TactileProfile>();
        auto probe = can::Message{};
        probe.id = id;
        probe.dlc = 1;
        probe.data[0] = TactileProfile::kProbe;
        Plan plan(1);
        auto &stage = plan.front();
        stage.batch.frames = {probe};
        stage.timeout = wait;
        stage.guard = late;
        stage.consume = [id, profile](const can::Message &m, Decoded *, std::optional<EncodedReply> &) {
            if (m.id != id || m.is_extended || m.is_fd || m.dlc > m.data.size()) {
                return Progress::unrelated;
            }
            try {
                auto info = TactileProfile::decode({reinterpret_cast<const char *>(m.data.data()), m.dlc});
                if (!info) {
                    return Progress::unrelated;
                }
                *profile = *info;
                return info->available() ? Progress::complete : Progress::invalid;
            } catch (const std::invalid_argument &) {
                return Progress::invalid;
            }
        };
        const auto frames = TactileProfile{}.requests(id); // All known matrix types share this shape.
        for (const auto &request : frames) {
            auto &finger = plan.emplace_back();
            finger.batch.frames = {request};
            finger.timeout = wait;
            finger.guard = late;
            const auto shape = request.data[1];
            finger.timed_boundary = true;
            finger.yield_after = &request != &frames.back();
            finger.consume = [profile, matrix = Matrix{id, false, request.data[0], static_cast<uint8_t>(shape >> 4),
                                                       static_cast<uint8_t>(shape & 15), std::nullopt}](
                                 const can::Message &m, Decoded *, std::optional<EncodedReply> &) mutable {
                matrix.resultant = profile->resultant();
                return matrix.accept(m);
            };
        }
        return plan;
    }

    struct HopPollAddress {
        uint32_t id;
        bool fd, brs, batch;
        Duration timeout, guard;
    };

    inline Plan hop_sensor_request(const HopPollAddress &address, const protocol::hop::SensorRequest &request) {
        namespace h = protocol::hop;
        const auto response = o6::hop::response_id(address.id);
        const auto selector = request.mi == o6::hop::kMiSensorCommand && request.si == 0x6e && request.length == 1;
        const auto write = request.write ? h::Bytes{request.finger} : h::Bytes{};
        Plan result;
        auto add = [&](uint8_t start, uint8_t size) {
            auto frame = o6::hop::build_message(address.id, request.mi, start, size, write, false, address.fd);
            frame.is_brs = address.brs;
            auto &stage = result.emplace_back();
            stage.batch.frames.push_back(frame);
            stage.timeout = address.timeout;
            stage.guard = address.guard;
            match_hop(stage, Hop{response, frame.data[0], start, size,
                                 selector ? std::string(1, char(request.finger)) : std::string{}, true});
        };
        if (address.fd || request.write) {
            add(request.si, request.length);
        } else {
            h::ObjectRange range(request.mi, request.si, request.length, false);
            for (const auto &header : range.classic_reads()) {
                add(header[1], header[2]);
            }
        }
        return result;
    }

    inline Plan hop_sensor_discovery(const HopPollAddress &address, protocol::hop::SensorDiscovery reader) {
        namespace h = protocol::hop;
        const auto request = reader.request();
        auto plan = hop_sensor_request(address, request);
        if (reader.repeated_type()) {
            // Old O30 can send a repeat of the NO_SENSOR type instead of an
            // ACK. Retain the fragments for the SDK's error classification.
            auto &part = plan.back();
            part.consume = [consume = std::move(part.consume), reader, id = o6::hop::response_id(address.id)](
                               const can::Message &m, Decoded *decoded, std::optional<EncodedReply> &range) mutable {
                if (m.id == id && !m.is_extended && m.dlc <= m.data.size()) {
                    try {
                        if (reader.offer_repeated_type(m.data.data(), m.dlc)) {
                            return Progress::partial;
                        }
                    } catch (const std::invalid_argument &) {
                        return Progress::invalid;
                    } catch (const HandError &) {
                        return Progress::invalid;
                    }
                }
                return consume(m, decoded, range);
            };
        }
        plan.back().yield_after = true;
        plan.back().following = [address, reader = std::move(reader), request,
                                 count = plan.size()](const std::vector<EncodedReply> &ranges) mutable {
            if (ranges.size() < count) {
                throw ProtocolError("HOP discovery failed to assemble a response");
            }
            h::ObjectRange range(request.mi, request.si, request.length, false);
            for (auto part = ranges.end() - static_cast<std::ptrdiff_t>(count); part != ranges.end(); ++part) {
                const auto &bytes = part->second;
                if (!range.offer(reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size())) {
                    throw ProtocolError("unexpected range in HOP sensor discovery");
                }
            }
            if (!range.complete()) {
                throw ProtocolError("incomplete HOP sensor discovery");
            }
            reader.offer(range.data());
            if (!reader.done()) {
                return hop_sensor_discovery(address, std::move(reader));
            }

            h::SensorRound::Sensors sensors;
            const auto &metadata = reader.metadata();
            for (size_t i = 0; i < metadata.size(); ++i) {
                if (metadata[i].flags & 1) {
                    throw ProtocolError("HOP sensor is in validity-mask mode, not measurement mode");
                }
                sensors[i] = {metadata[i].type, metadata[i].total_length};
            }
            h::SensorRound round(sensors, address.fd && address.batch);
            if (round.requests().empty()) {
                throw UnsupportedOperationError("HOP reports no available fingertip sensors");
            }
            Plan data;
            for (const auto &item : round.requests()) {
                auto parts = hop_sensor_request(address, item);
                parts.back().yield_after = &item != &round.requests().back();
                data.insert(data.end(), std::make_move_iterator(parts.begin()), std::make_move_iterator(parts.end()));
            }
            return data;
        };
        return plan;
    }

    class HandCycle : public TransactionCycle {
        void read_plan(const std::string &key, std::optional<double> period, Plan plan, bool adaptive = false) {
            if (period) {
                set_poll(key, *period, std::move(plan), adaptive);
            } else {
                query(key, std::move(plan));
            }
        }

    public:
        using TransactionCycle::TransactionCycle;
        void set_l6_poll(const std::string &key, std::optional<double> period, uint32_t id, double timeout,
                         double guard, bool adaptive) {
            if (key != "angles" && key != "force") {
                throw std::invalid_argument("invalid L6 poll key");
            }
            read_plan(key, period, l6_plan(id, key == "force", {}, timeout, guard), adaptive && key == "angles");
        }
        void set_hop_sensor_poll(std::optional<double> period, uint32_t id, bool fd, bool brs, bool legacy, bool batch,
                                 double timeout, double guard) {
            if (brs && !fd) {
                throw std::invalid_argument("Classic CAN cannot enable BRS");
            }
            read_plan("force", period,
                      hop_sensor_discovery({id, fd, brs, batch, duration(timeout), duration(guard)},
                                           protocol::hop::SensorDiscovery(fd, legacy)),
                      false);
        }
        void set_l20_probe_poll(std::optional<double> period, uint32_t id, double timeout, double guard) {
            read_plan("force", period, l20_probe_plan(id, timeout, guard));
        }
        bool l6_command(uint64_t token, uint32_t id, const std::array<uint8_t, 6> &raw, double timeout, double guard,
                        bool fulfills_angle) {
            return command(token, l6_plan(id, false, raw, timeout, guard), fulfills_angle, 0);
        }
    };
} // namespace linkerbot::hand::cycle
