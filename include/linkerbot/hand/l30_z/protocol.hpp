#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/identity.hpp>
#include <linkerbot/hand/l30/protocol_backend.hpp>
#include <linkerbot/hand/protocol/hop.hpp>

namespace linkerbot::hand::l30_z::protocol {
    using Bytes = std::vector<uint8_t>;
    inline constexpr uint32_t kWriteBit = 1U << 25;
    inline constexpr uint32_t kResponseBit = 1U << 26;

    inline uint32_t request_id(uint8_t node, uint8_t command, bool write) {
        if (node == 0 || node > 31) {
            throw std::invalid_argument("L30-Z node_id must be within 1..31");
        }
        return (uint32_t{node} << 20U) | (uint32_t{command} << 12U) | (write ? kWriteBit : 0);
    }

    inline Bytes request_payload(const Bytes &payload, uint8_t counter) {
        if (payload.size() > 62 || counter > 15) {
            throw std::invalid_argument("invalid L30-Z request");
        }
        Bytes data{static_cast<uint8_t>(payload.size()), static_cast<uint8_t>(counter << 4U)};
        data.insert(data.end(), payload.begin(), payload.end());
        return data;
    }

    struct Response {
        uint8_t control;
        uint8_t status;
        Bytes payload;
    };

    // Z responses count status as part of BYTE0, unlike L30. Reads may
    // advance their counter independently. Writes require an exact ACK.
    inline std::optional<Response> decode_response(const Bytes &data, uint32_t request, uint8_t control,
                                                   bool fragmented) {
        if ((request & kWriteBit) && data.size() >= 2 && (data[1] >> 4U) != (control >> 4U)) {
            return std::nullopt;
        }
        if (data.size() < 3 || data[0] == 0 || data[0] > data.size() - 2) {
            throw std::invalid_argument("L30-Z response length must include status and fit the frame");
        }
        const uint8_t part = data[1] & 0x0FU;
        const bool valid = fragmented ? (part == 4 || part == 5 || part == 8 || part == 9) : part == 0;
        if (!data[2] && !valid) {
            throw std::invalid_argument("invalid L30-Z transaction control");
        }
        return Response{data[1], data[2], {data.begin() + 3, data.begin() + 2 + data[0]}};
    }

    inline void check_response_status(const Response &reply) {
        if (reply.status) {
            throw DeviceFaultError("L30 device status " + std::to_string(reply.status));
        }
    }

    inline void check_write_ack(const Response &reply) {
        check_response_status(reply);
        if (!reply.payload.empty()) {
            throw ProtocolError("L30 write ACK must contain only status");
        }
    }

    inline std::array<int16_t, l30::kJointCount> decode_i16(const Bytes &data) {
        if (data.size() != l30::protocol::kVectorPayloadBytes) {
            throw std::invalid_argument("invalid L30-Z vector length");
        }
        std::array<int16_t, l30::kJointCount> out{};
        for (size_t i = 0; i < out.size(); ++i) {
            out[i] = static_cast<int16_t>((uint16_t{data[i * 2]} << 8U) | data[i * 2 + 1]);
        }
        return out;
    }

    inline Bytes enable_payload(bool enabled) { return Bytes(l30::kJointCount, enabled ? 1 : 0); }

    class Tactile {
    public:
        std::optional<Bytes> offer(const Bytes &payload, uint8_t control) {
            const uint8_t part = control & 0x0FU;
            const bool first = part == 4 || part == 8;
            if (!first && part != 5 && part != 9) {
                throw std::invalid_argument("invalid L30-Z tactile control");
            }
            if (payload.size() != (first ? l30::protocol::kTactileFirstLength : l30::protocol::kTactileSecondLength)) {
                throw std::invalid_argument("invalid L30-Z tactile fragment length");
            }
            if (first) {
                if (!head_.empty() && (control != control_ || payload != head_)) {
                    throw std::invalid_argument("conflicting duplicate L30-Z tactile fragment");
                }
                control_ = control;
                head_ = payload;
                return std::nullopt;
            }
            // Both nibbles must advance, including on counter wrap.
            if (head_.empty() || control != static_cast<uint8_t>(control_ + 0x11U)) {
                throw std::invalid_argument("nonconsecutive L30-Z tactile fragments");
            }
            auto raw = head_;
            raw.insert(raw.end(), payload.begin(), payload.end());
            return raw;
        }

    private:
        uint8_t control_ = 0;
        Bytes head_;
    };

    // Reads share one rolling counter. A new write consumes a slot from
    // its own ACK route only; replacing a queued write keeps its old counter.
    class Counters {
    public:
        uint8_t next(uint8_t command, bool write) {
            auto &value = write ? writes_[command] : reads_;
            return value++ & 15;
        }

    private:
        uint8_t reads_ = 0;
        std::array<uint8_t, 256> writes_{};
    };

    inline constexpr uint8_t kPosition = 0x01, kTorque = 0x02, kSpeed = 0x05, kEnable = 0x08;
    inline constexpr uint8_t kTemperature = 0x33, kFault = 0x35, kCurrent = 0x36;
    inline constexpr uint8_t kProduct = 0xc0, kVersion = 0xc1, kAddress = 0xc3;
    inline constexpr std::array<uint8_t, 5> kFingers{0xb1, 0xb2, 0xb3, 0xb4, 0xb5};

    inline hand::protocol::TransactionPlan transaction(uint8_t node, const uint8_t command, uint8_t counter,
                                                       const Bytes &payload = {}) {
        const bool write = !payload.empty();
        const auto id = request_id(node, command, write);
        const auto data = request_payload(payload, counter);
        can::Message frame{};
        frame.id = id;
        frame.is_extended = true;
        frame.is_fd = true;
        frame.dlc = hand::protocol::hop::canfd_wire_bytes(data.size());
        std::copy(data.begin(), data.end(), frame.data.begin());
        hand::protocol::TransactionPlan plan;
        plan.domain = l30::protocol::response_key(id | kResponseBit);
        plan.keys = {plan.domain};
        plan.frames = {frame};
        plan.publish_after_send = true;
        plan.late_guard = std::chrono::milliseconds{10};
        plan.poison_on_timeout = false;
        if (write) {
            plan.command_family = "l30.write";
        }
        const bool tactile = !write && command >= kFingers.front() && command <= kFingers.back();
        plan.consume = [id, ctrl = data[1], write, tactile, parts = Tactile{}](const can::Message &msg) mutable {
            using hand::protocol::Progress;
            if (!l30::protocol::valid_frame(msg, id | kResponseBit)) {
                return Progress::unmatched();
            }
            try {
                const auto reply = decode_response({msg.data.begin(), msg.data.begin() + msg.dlc}, id, ctrl, tactile);
                if (!reply) {
                    return Progress::unmatched();
                }
                if (write) {
                    check_write_ack(*reply);
                } else {
                    check_response_status(*reply);
                }
                if (!tactile) {
                    return Progress::complete(reply->payload);
                }
                auto complete = parts.offer(reply->payload, reply->control);
                return complete ? Progress::complete(std::move(*complete)) : Progress::pending();
            } catch (const std::invalid_argument &error) {
                throw ProtocolError(error.what());
            }
        };
        return plan;
    }

    inline std::string factory_code(const Bytes &payload) {
        std::string code(payload.begin(), payload.end());
        while (!code.empty() && !code.back()) {
            code.pop_back();
        }
        if (std::any_of(code.begin(), code.end(), [](unsigned char c) { return c > 127; })) {
            throw std::invalid_argument("L30 factory code is not ASCII");
        }
        if (code.find_first_not_of(' ') == std::string::npos ||
            std::any_of(code.begin(), code.end(), [](unsigned char c) { return c < 32 || c > 126; })) {
            throw std::invalid_argument("L30 factory code is empty or malformed");
        }
        return code;
    }

    inline std::array<Bytes, 3> versions(const Bytes &data) {
        if (data.size() != 9) {
            throw std::invalid_argument("L30-Z requires PCB, firmware and mechanical versions");
        }
        return {Bytes(data.begin(), data.begin() + 3), Bytes(data.begin() + 3, data.begin() + 6),
                Bytes(data.begin() + 6, data.end())};
    }

    // Every stage must succeed before its successor can be interpreted.
    class IdentityReader {
    public:
        static constexpr std::array<uint8_t, 3> commands{kAddress, kVersion, kProduct};
        explicit IdentityReader(uint8_t node) : node_(node) {}

        bool offer(uint8_t command, const Bytes &data) {
            if (index_ >= commands.size() || commands[index_] != command) {
                throw std::invalid_argument("out-of-order L30 identity response");
            }
            if (command == kAddress) {
                if (data.size() != 2 || data[1] > 1) {
                    throw std::invalid_argument("invalid L30 address/side response");
                }
                if (data.front() != node_) {
                    throw IdentityMismatchError("L30 address disagrees with response ID");
                }
            } else if (command == kVersion) {
                versions_ = versions(data);
            } else {
                code_ = factory_code(data);
            }
            wire_.insert(wire_.end(), data.begin(), data.end());
            return ++index_ == commands.size();
        }

        const auto &triplets() const { return versions_; }
        const auto &code() const { return code_; }
        const auto &wire() const { return wire_; }
        bool right() const { return wire_.at(1) != 0; }

        [[nodiscard]] DeviceIdentity device_identity() const {
            if (index_ != commands.size()) {
                throw IdentityProtocolError("incomplete L30 identity");
            }
            const auto version = [](const auto &triplet) {
                return "V" + std::to_string(triplet[0]) + "." + std::to_string(triplet[1]) + "." +
                       std::to_string(triplet[2]);
            };
            DeviceIdentity identity;
            identity.model = Model::kL30;
            identity.side = right() ? HandSide::kRight : HandSide::kLeft;
            identity.address = node_;
            identity.hardware_version = version(versions_[0]);
            identity.firmware_version = version(versions_[1]);
            identity.mechanical_version = version(versions_[2]);
            identity.product_code = code_;
            identity.reported_side = identity.side;
            identity.raw_identity = wire_;
            identity.version_triplets = {
                {"hardware", versions_[0]}, {"firmware", versions_[1]}, {"mechanical", versions_[2]}};
            identity.timestamp = std::chrono::steady_clock::now();
            return identity;
        }

    private:
        uint8_t node_;
        size_t index_ = 0;
        Bytes wire_;
        std::array<Bytes, 3> versions_;
        std::string code_;
    };

    struct EnableStep {
        bool enabled;
        std::chrono::milliseconds after_ack;
    };

    // This controller only re-enables on a 0 -> 1 edge. The delay starts
    // after the first ACK; callers must abort the sequence on any failure.
    inline std::vector<EnableStep> enable_sequence(bool enable) {
        using namespace std::chrono_literals;
        if (enable) {
            return {{false, 0ms}, {true, 200ms}};
        }
        return {{false, 0ms}};
    }
} // namespace linkerbot::hand::l30_z::protocol
