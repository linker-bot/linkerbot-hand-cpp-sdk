#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/o6/hop_protocol.hpp>

namespace linkerbot::hand::protocol::hop {
    using Bytes = std::vector<uint8_t>;

    // Validate envelope lengths before matching. Empty fragments or a range
    // crossing SI=255 only fail the transaction when MI/RTS match.
    inline HopFrame decode_fragment(const uint8_t *data, size_t size) {
        if (data == nullptr || size < kHeaderBytes) {
            throw std::invalid_argument("HOP response is shorter than its header");
        }
        if (size - kHeaderBytes < data[2]) {
            throw std::invalid_argument("HOP response declares " + std::to_string(data[2]) +
                                        " payload bytes but contains " + std::to_string(size - kHeaderBytes));
        }
        if (data[2] && data[1] + data[2] <= 256 && size <= kMaxHopFrame) {
            return parse_frame(data, size);
        }
        return {
            mi_of(data[0]), rts_of(data[0]), data[1], data[2], {data + kHeaderBytes, data + kHeaderBytes + data[2]}};
    }

    // Unlike O30's terminal-short-frame policy, classic CAN and split FD
    // objects may deliver arbitrary subranges out of order. Match exact byte
    // coverage and ignore wholly unrelated ranges from the same object.
    class ObjectRange {
    public:
        ObjectRange(uint8_t mi, uint8_t start, size_t size, bool rts)
            : mi_(mi), start_(start), rts_(rts), remaining_(size) {
            if (size == 0 || size > 256U - start) {
                throw std::invalid_argument("invalid HOP object range");
            }
            data_.resize(size);
            seen_.resize(size);
        }

        // On classic CAN, gate each five-byte subrange on the previous ACK.
        // Use the same coverage bitmap as FD reassembly, never two decoders.
        using Header = std::array<uint8_t, kHeaderBytes>;
        std::vector<Header> classic_reads() const {
            std::vector<Header> result;
            for (size_t i = 0; i < data_.size(); i += o6::hop::kMaxCan20Payload) {
                const auto count = std::min(o6::hop::kMaxCan20Payload, data_.size() - i);
                result.push_back({ctrl_byte(mi_, rts_), static_cast<uint8_t>(start_ + i), static_cast<uint8_t>(count)});
            }
            return result;
        }

        std::vector<Bytes> classic_writes(const Bytes &payload) const {
            if (payload.size() != data_.size()) {
                throw std::invalid_argument("HOP write length disagrees with expected feedback");
            }
            std::vector<Bytes> frames;
            for (const auto &header : classic_reads()) {
                auto &frame = frames.emplace_back(header.begin(), header.end());
                const auto first = payload.begin() + (header[1] - start_);
                frame.insert(frame.end(), first, first + header[2]);
            }
            return frames;
        }

        bool stage_complete(size_t stage) const {
            const auto first = stage_offset(stage);
            const auto stop = std::min(first + o6::hop::kMaxCan20Payload, data_.size());
            return std::all_of(seen_.begin() + first, seen_.begin() + stop, [](uint8_t b) { return b != 0; });
        }

        Bytes assembled() const {
            if (!complete() || data_.size() > 255) {
                throw std::invalid_argument("serialized HOP read omitted object bytes");
            }
            Bytes result{ctrl_byte(mi_, rts_), start_, static_cast<uint8_t>(data_.size())};
            result.insert(result.end(), data_.begin(), data_.end());
            return result;
        }

        bool offer(const uint8_t *data, size_t size, std::optional<size_t> stage = {}) {
            const auto frame = decode_fragment(data, size);
            return offer_fragment(frame.mi, frame.rts, frame.si, frame.payload, stage);
        }

        // O30 V25 uses its own strict envelope and error policy; coverage
        // and duplicate detection are identical once the frame is parsed.
        bool offer_fragment(uint8_t mi, bool rts, uint8_t si, const Bytes &fragment, std::optional<size_t> stage = {}) {
            if (mi != mi_ || rts != rts_) {
                return false;
            }
            if (fragment.empty()) {
                throw std::invalid_argument("HOP response fragment is empty");
            }
            const size_t begin = stage ? start_ + stage_offset(*stage) : start_;
            const auto end =
                stage ? std::min(begin + o6::hop::kMaxCan20Payload, start_ + data_.size()) : start_ + data_.size();
            if (si >= end || si + fragment.size() <= begin) {
                return false;
            }
            if (si < begin || si + fragment.size() > end) {
                throw std::invalid_argument("HOP response fragment overlaps requested range but exceeds it");
            }
            const size_t offset = si - start_;
            for (size_t i = 0; i < fragment.size(); ++i) {
                if (seen_[offset + i] && data_[offset + i] != fragment[i]) {
                    throw std::invalid_argument("HOP duplicate fragment conflicts");
                }
            }
            for (size_t i = 0; i < fragment.size(); ++i) {
                if (!seen_[offset + i]) {
                    data_[offset + i] = fragment[i];
                    seen_[offset + i] = 1;
                    --remaining_;
                }
            }
            return true;
        }

        // MI 0x4F carries communication history, not motor faults. Only an
        // explicitly absent optional object can disable a feature.
        bool offer_response(const uint8_t *data, size_t size, bool optional, std::optional<size_t> stage = {}) {
            if (!data || !size || mi_of(data[0]) != 0x4f || mi_ == 0x4f) {
                return offer(data, size, stage);
            }
            const auto frame = decode_fragment(data, size);
            if (frame.payload.size() != 1) {
                throw std::invalid_argument("HOP error response must contain one byte");
            }
            const uint8_t code = frame.payload.front();
            if (!code) {
                return false;
            }
            const auto hex = [](uint8_t value) {
                constexpr auto digits = "0123456789ABCDEF";
                return std::string("0x") + digits[value >> 4] + digits[value & 15];
            };
            constexpr std::array<const char *, 6> flags{
                "main index does not exist", "sub-index does not exist", "register is not writable",
                "data length mismatch",      "permission denied",        "returned data contains zero padding"};
            std::string description;
            const auto append = [&](const std::string &part) {
                if (!description.empty()) {
                    description += "; ";
                }
                description += part;
            };
            for (size_t i = 0; i < flags.size(); ++i) {
                if (code & (1U << i)) {
                    append(flags[i]);
                }
            }
            if (code & 0xc0) {
                append("unknown flags " + hex(code & 0xc0));
            }
            if (optional && (code & 3) && !(code & ~0x23)) {
                throw UnsupportedOperationError("HOP object " + hex(mi_) + "/" + hex(start_) +
                                                " is unavailable (error " + hex(code) + "): " + description);
            }
            throw std::invalid_argument("HOP communication error " + hex(code) + " at history slot " + hex(frame.si) +
                                        ": " + description);
        }

        // Native cycles deliver one compact, validated range per successful
        // stage. Classic and FD share the same byte coverage rules.
        const Bytes &collect(const std::vector<std::string> &ranges, size_t &next) {
            while (!complete()) {
                if (next == ranges.size()) {
                    throw std::invalid_argument("incomplete HOP object ranges");
                }
                const auto &bytes = ranges[next++];
                if (!offer(reinterpret_cast<const uint8_t *>(bytes.data()), bytes.size())) {
                    throw std::invalid_argument("unexpected HOP object range");
                }
            }
            return data_;
        }

        bool exact(const uint8_t *data, size_t size) const {
            return data && size == kHeaderBytes + data_.size() && data[0] == ctrl_byte(mi_, rts_) &&
                   data[1] == start_ && data[2] == data_.size();
        }

        [[nodiscard]] bool complete() const { return remaining_ == 0; }
        [[nodiscard]] const Bytes &data() const { return data_; }

    private:
        size_t stage_offset(size_t stage) const {
            if (stage > (data_.size() - 1) / o6::hop::kMaxCan20Payload) {
                throw std::invalid_argument("invalid classic HOP stage index");
            }
            return stage * o6::hop::kMaxCan20Payload;
        }
        uint8_t mi_, start_;
        bool rts_;
        size_t remaining_;
        Bytes data_, seen_;
    };

    inline hand::protocol::TransactionPlan range_transaction(uint32_t id, uint8_t mi, uint8_t offset, uint8_t length,
                                                             const std::vector<uint8_t> &values, bool configured,
                                                             bool can_fd) {
        auto plan =
            o6::hop::transaction(id, mi, offset, length, values, configured, values.empty() ? "" : "hop.write", can_fd);
        plan.late_guard = std::chrono::milliseconds{10};
        plan.poison_on_timeout = false;
        plan.consume = [reply = o6::hop::response_id(id), can_fd,
                        range = ObjectRange(mi, offset, length, configured)](const can::Message &msg) mutable {
            using hand::protocol::Progress;
            if (msg.id != reply || msg.is_extended || msg.is_fd != can_fd) {
                return Progress::unmatched();
            }
            if (msg.dlc > (can_fd ? 64 : 8)) {
                throw ProtocolError("invalid HOP response size");
            }
            try {
                if (!range.offer(msg.data.data(), msg.dlc)) {
                    return Progress::unmatched();
                }
                if (!range.complete()) {
                    return Progress::pending();
                }
                return Progress::complete(range.data());
            } catch (const std::invalid_argument &error) {
                throw ProtocolError(error.what());
            }
        };
        return plan;
    }

    // The byte-position six-axis profile uses MI 0x01 byte positions on
    // both O6 and L6. Only the two gain objects use little-endian words.
    // Classic frames must never split a word.
    // Both six-axis variants use the same object map. Only position
    // commands return a measured sample; the other writes select readback.
    template <typename Semantic> struct SixObject {
        const char *name;
        Semantic semantic;
        uint8_t mi;
        bool configured;
    };
    inline constexpr SixObject<TelemetrySemantic> kSixReads[]{
        {"angles", TelemetrySemantic::kAngles, o6::hop::kMiPosition, false},
        {"measured_speeds", TelemetrySemantic::kMeasuredSpeeds, o6::hop::kMiSpeed, false},
        {"configured_speeds", TelemetrySemantic::kConfiguredSpeeds, o6::hop::kMiSpeed, true},
        {"configured_accelerations", TelemetrySemantic::kConfiguredAccelerations, o6::hop::kMiAcceleration, true},
        {"currents", TelemetrySemantic::kCurrents, o6::hop::kMiCurrent, false},
        {"current_limits", TelemetrySemantic::kCurrentLimits, o6::hop::kMiCurrent, true},
        {"voltages", TelemetrySemantic::kVoltages, 0x05, false},
        {"torques", TelemetrySemantic::kTorques, 0x06, false},
        {"torques_limits", TelemetrySemantic::kTorqueLimits, 0x06, true},
        {"temperatures", TelemetrySemantic::kTemperatures, o6::hop::kMiTemperature, false},
        {"motion_times", TelemetrySemantic::kMotionTimes, 0x08, true},
        {"stall_detection_times", TelemetrySemantic::kStallDetectionTimes, o6::hop::kMiStallTime, true},
        {"stall_thresholds", TelemetrySemantic::kStallThresholds, o6::hop::kMiStallThreshold, true},
        {"stall_hold_currents", TelemetrySemantic::kStallHoldCurrents, o6::hop::kMiStallHoldCurrent, true},
        {"faults", TelemetrySemantic::kFaults, o6::hop::kMiFault, false},
        {"position_kp", TelemetrySemantic::kPositionKp, 0x21, true},
        {"position_kd", TelemetrySemantic::kPositionKd, 0x23, true},
    };
    inline constexpr SixObject<CommandSemantic> kSixWrites[]{
        {"angles", CommandSemantic::kAngles, o6::hop::kMiPosition, false},
        {"speeds", CommandSemantic::kSpeeds, o6::hop::kMiSpeed, true},
        {"accelerations", CommandSemantic::kAccelerations, o6::hop::kMiAcceleration, true},
        {"current_limits", CommandSemantic::kCurrentLimits, o6::hop::kMiCurrent, true},
        {"torques", CommandSemantic::kTorques, 0x06, false},
        {"torques_limits", CommandSemantic::kTorqueLimits, 0x06, true},
        {"motion_times", CommandSemantic::kMotionTimes, 0x08, true},
        {"stall_detection_times", CommandSemantic::kStallDetectionTimes, o6::hop::kMiStallTime, true},
        {"stall_thresholds", CommandSemantic::kStallThresholds, o6::hop::kMiStallThreshold, true},
        {"stall_hold_currents", CommandSemantic::kStallHoldCurrents, o6::hop::kMiStallHoldCurrent, true},
        {"position_kp", CommandSemantic::kPositionKp, 0x21, true},
        {"position_kd", CommandSemantic::kPositionKd, 0x23, true},
    };
    inline constexpr size_t six_width(uint8_t mi) { return mi == 0x21 || mi == 0x23 ? 2 : 1; }

    template <typename Semantic, size_t Size>
    const SixObject<Semantic> &six_object(const SixObject<Semantic> (&objects)[Size], Semantic semantic) {
        for (const auto &object : objects) {
            if (object.semantic == semantic) {
                return object;
            }
        }
        throw UnsupportedOperationError("unsupported six-axis HOP object");
    }

    using Span = std::pair<size_t, size_t>;
    inline std::vector<Span> six_spans(size_t width, bool can_fd) {
        if (width != 1 && width != 2) {
            throw std::invalid_argument("invalid HOP six-axis width");
        }
        if (can_fd) {
            return {{5, 10}};
        }
        std::vector<Span> out{{5, 1}};
        const auto step = o6::hop::kMaxCan20Payload / width;
        for (size_t start = 10; start < 15; start += step) {
            out.emplace_back(start, std::min(step, 15 - start));
        }
        return out;
    }

    inline Bytes encode_six(const std::array<uint16_t, 6> &values, size_t width) {
        if (width != 1 && width != 2) {
            throw std::invalid_argument("invalid HOP six-axis width");
        }
        std::array<uint16_t, 10> slots{};
        for (size_t i = 0; i < values.size(); ++i) {
            slots[o6::hop::kJointSlots[i] - 5] = values[i];
        }
        Bytes out;
        out.reserve(slots.size() * width);
        for (auto value : slots) {
            if (width == 2) {
                append_u16_le(out, value);
            } else if (value <= 255) {
                out.push_back(static_cast<uint8_t>(value));
            } else {
                throw std::invalid_argument("HOP byte value exceeds 255");
            }
        }
        return out;
    }

    inline std::array<uint16_t, 6> decode_six(const Bytes &data, size_t width) {
        std::array<uint16_t, 6> out{};
        if (width == 1) {
            auto projected = o6::hop::project_bytes(data);
            std::copy(projected.begin(), projected.end(), out.begin());
        } else {
            if (width != 2 || data.size() != 20) {
                throw std::invalid_argument("invalid HOP six-axis object length");
            }
            for (size_t i = 0; i < out.size(); ++i) {
                out[i] = read_u16_le(data.data() + 2 * (o6::hop::kJointSlots[i] - 5));
            }
        }
        return out;
    }

    inline std::array<uint16_t, 6> collect_six(uint8_t mi, bool rts, bool can_fd,
                                               const std::vector<std::string> &ranges) {
        const auto width = six_width(mi);
        Bytes values(10 * width);
        size_t next = 0;
        for (const auto &[start, count] : six_spans(width, can_fd)) {
            ObjectRange range(mi, static_cast<uint8_t>(start * width), count * width, rts);
            const auto &payload = range.collect(ranges, next);
            std::copy(payload.begin(), payload.end(), values.begin() + (start - 5) * width);
        }
        if (next != ranges.size()) {
            throw std::invalid_argument("unexpected trailing HOP six-axis ranges");
        }
        return decode_six(values, width);
    }

    // A30 physical slots are chosen by the verified profile.
    inline Bytes encode_v36(const Bytes &slots, const Bytes &values) {
        if (values.size() != slots.size()) {
            throw std::invalid_argument("HOP V36 joint count mismatch");
        }
        Bytes data(36);
        std::array<bool, 36> seen{};
        for (size_t i = 0; i < slots.size(); ++i) {
            if (slots[i] >= data.size() || seen[slots[i]]) {
                throw std::invalid_argument("invalid HOP V36 physical slot");
            }
            seen[slots[i]] = true;
            data[slots[i]] = values[i];
        }
        return data;
    }

    inline Bytes decode_v36(const Bytes &data, const Bytes &slots) {
        if (data.size() != 36) {
            throw std::invalid_argument("invalid HOP V36 object length");
        }
        Bytes out;
        out.reserve(slots.size());
        for (auto slot : slots) {
            out.push_back(data.at(slot));
        }
        return out;
    }

    inline Bytes join_fields(size_t length, const std::vector<std::pair<size_t, std::string>> &fields) {
        if (length > 256) {
            throw std::invalid_argument("HOP identity object too large");
        }
        Bytes data(length);
        for (const auto &[start, field] : fields) {
            if (start > length || field.size() > length - start) {
                throw std::invalid_argument("invalid HOP identity field");
            }
            std::copy(field.begin(), field.end(), data.begin() + static_cast<std::ptrdiff_t>(start));
        }
        return data;
    }

    inline std::vector<std::array<size_t, 3>> sensor_chunks(size_t length, size_t limit) {
        if (!length || length > 765 || !limit || limit > 255) {
            throw std::invalid_argument("invalid HOP sensor range");
        }
        std::vector<std::array<size_t, 3>> chunks;
        for (size_t offset = 0; offset < length;) {
            const size_t si = offset % 255;
            const size_t count = std::min({limit, length - offset, 255 - si});
            chunks.push_back({o6::hop::kMiSensorData1 + offset / 255, si, count});
            offset += count;
        }
        return chunks;
    }
} // namespace linkerbot::hand::protocol::hop

namespace linkerbot::hand::detail {
    // UTF-8 fixed-width strings, terminated by NUL. Reject malformed encodings,
    // including overlong sequences, surrogate codepoints and values above U+10FFFF.
    inline std::string text(const std::vector<uint8_t> &data, size_t offset, size_t size) {
        if (offset + size > data.size()) {
            throw ProtocolError("short HOP text field");
        }
        std::string result;
        for (size_t i = offset; i < offset + size && data[i];) {
            uint32_t cp = data[i];
            const size_t width = cp < 0x80                  ? 1
                                 : cp >= 0xc2 && cp <= 0xdf ? 2
                                 : cp >= 0xe0 && cp <= 0xef ? 3
                                 : cp >= 0xf0 && cp <= 0xf4 ? 4
                                                            : 0;
            if (!width || i + width > offset + size) {
                throw ProtocolError("invalid HOP UTF-8 text");
            }
            cp &= width == 1 ? 0x7f : (1U << (7 - width)) - 1;
            for (size_t j = 1; j < width; ++j) {
                if ((data[i + j] & 0xc0) != 0x80) {
                    throw ProtocolError("invalid HOP UTF-8 continuation");
                }
                cp = (cp << 6) | (data[i + j] & 0x3f);
            }
            if ((width == 2 && cp < 0x80) || (width == 3 && cp < 0x800) || (width == 4 && cp < 0x10000) ||
                cp > 0x10ffff || (cp >= 0xd800 && cp <= 0xdfff)) {
                throw ProtocolError("invalid HOP UTF-8 codepoint");
            }
            result.append(reinterpret_cast<const char *>(data.data() + i), width);
            i += width;
        }
        const auto first = result.find_first_not_of(" \t\r\n");
        return first == std::string::npos ? std::string{}
                                          : result.substr(first, result.find_last_not_of(" \t\r\n") - first + 1);
    }
} // namespace linkerbot::hand::detail
