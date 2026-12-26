#pragma once
#include <linkerbot/hand/protocol/hop_objects.hpp>
#include <linkerbot/hand/protocol/transaction.hpp>

namespace linkerbot::hand::l6::hop {
    inline constexpr uint32_t kDefaultRequestId = 1;
    inline constexpr std::array<uint8_t, 6> kJointSlots{10, 5, 11, 12, 13, 14};
    inline constexpr uint8_t kFaultMask = 0xcf;
    // MI 0x4F history entries are bitmasks, unrelated to O30 immediate errors.
    enum class CommunicationError : uint8_t {
        kNone = 0,
        kMainIndexMissing = 0x01,
        kSubIndexMissing = 0x02,
        kNotWritable = 0x04,
        kLengthMismatch = 0x08,
        kPermissionDenied = 0x10,
        kZeroPaddedResponse = 0x20
    };
    inline uint32_t response_id(uint32_t id) {
        if (id > 0x3fe) {
            throw ValidationError("L6 HOP request ID must be 0..0x3FE");
        }
        return id | 0x400;
    }
    // One bounded register range. 0x4F is history, never an implicit negative ACK.
    inline hand::protocol::TransactionPlan transaction(uint32_t id, uint8_t mi, uint8_t si, uint8_t length,
                                                       const std::vector<uint8_t> &payload = {}, bool rts = false,
                                                       std::string family = {}, bool can_fd = true) {
        return o6::hop::transaction(id, mi, si, length, payload, rts, std::move(family), can_fd);
    }
    inline std::array<uint16_t, 6> project_positions(const std::vector<uint8_t> &data) {
        if (data.size() != 20) {
            throw ProtocolError("L6 HOP position range must contain 20 bytes");
        }
        std::array<uint16_t, 6> result{};
        for (size_t i = 0; i < result.size(); ++i) {
            result[i] = hand::protocol::hop::read_u16_le(data.data() + 2 * static_cast<size_t>(kJointSlots[i] - 5));
        }
        return result;
    }
    inline std::array<uint8_t, 6> project_bytes(const std::vector<uint8_t> &data) {
        if (data.size() != 10) {
            throw ProtocolError("L6 HOP joint range must contain 10 bytes");
        }
        std::array<uint8_t, 6> result{};
        for (size_t i = 0; i < result.size(); ++i) {
            result[i] = data[kJointSlots[i] - 5];
        }
        return result;
    }
    // A single receipt and all replies (in any order) for the mounted ranges.
    inline hand::protocol::TransactionPlan write_joints(uint32_t id, uint8_t mi, const std::vector<uint8_t> &canonical,
                                                        bool halfword, bool rts, std::string family,
                                                        bool can_fd = true) {
        if (!halfword) {
            return o6::hop::write_joints(id, mi, canonical, rts, std::move(family), can_fd);
        }
        if (canonical.size() != 12) {
            throw ValidationError("L6 HOP requires six joint values");
        }
        std::vector<uint8_t> slots(20);
        for (size_t i = 0; i < kJointSlots.size(); ++i) {
            std::copy_n(canonical.data() + 2 * i, 2, slots.data() + 2 * static_cast<size_t>(kJointSlots[i] - 5));
        }

        // FD can carry all five roots, classic CAN only two at a time.
        auto spans =
            can_fd ? std::vector<hand::protocol::hop::Span>{{5, 1}, {10, 5}} : hand::protocol::hop::six_spans(2, false);
        hand::protocol::TransactionPlan plan;
        plan.keys = {"hop"};
        plan.domain = "hop/write";
        plan.command_family = std::move(family);
        plan.publish_after_send = true;
        std::vector<decltype(plan.consume)> checks;
        for (const auto &[start, count] : spans) {
            const auto first = slots.data() + 2 * (start - 5);
            auto part = transaction(id, mi, start * 2, count * 2, {first, first + count * 2}, rts, {}, can_fd);
            plan.frames.push_back(part.frames.front());
            checks.push_back(std::move(part.consume));
        }
        plan.consume = [checks = std::move(checks), spans = std::move(spans), received = 0U,
                        result = std::vector<uint8_t>(20)](const can::Message &msg) mutable {
            using hand::protocol::Progress;
            for (size_t i = 0; i < checks.size(); ++i) {
                auto part = checks[i](msg);
                if (part.kind != hand::protocol::ProgressKind::complete) {
                    continue;
                }
                const auto &bytes = std::any_cast<const std::vector<uint8_t> &>(part.value);
                const auto out = result.data() + (spans[i].first - 5) * 2;
                if ((received & (1U << i)) && !std::equal(bytes.begin(), bytes.end(), out)) {
                    throw ProtocolError("conflicting L6 HOP write replies");
                }
                std::copy(bytes.begin(), bytes.end(), out);
                received |= 1U << i;
                if (received != (1U << checks.size()) - 1) {
                    return Progress::pending();
                }
                return Progress::complete(result, hand::protocol::Origin::command_feedback);
            }
            return Progress::unmatched();
        };
        return plan;
    }
}
