#pragma once

#include <cctype>
#include <linkerbot/hand/protocol/hop_descriptor.hpp>
#include <linkerbot/hand/protocol/hop_objects.hpp>

namespace linkerbot::hand::protocol::hop {
    // MI 0x31 selection is a write, never an implicit transport operation.
    // These plans only return requests; a verified session owns all I/O.
    struct SensorRequest {
        const char *name;
        uint8_t finger, mi, si, length;
        bool write = false;
        unsigned chunk = 0;

        static SensorRequest select(const char *name, uint8_t finger) {
            return {name, finger, o6::hop::kMiSensorCommand, 0x6e, 1, true};
        }

        void verify(const Bytes &data) const {
            if (data.size() != length) {
                throw std::invalid_argument("short HOP sensor response");
            }
            if (mi == o6::hop::kMiSensorCommand && si == 0x6e && length == 1 && data.front() != finger) {
                throw std::invalid_argument(write ? "HOP tactile configuration response did not echo value"
                                                  : "HOP sensor identity changed during read");
            }
        }
    };

    class SensorDiscovery {
        enum class Phase { presence, select, prefix, descriptor, total, controls, done };

    public:
        SensorDiscovery(bool can_fd, bool legacy) : phase_(can_fd ? Phase::select : Phase::presence), legacy_(legacy) {}

        bool done() const { return phase_ == Phase::done; }
        bool last() const { return phase_ == Phase::controls && finger_ == info_.size(); }
        bool repeated_type() const { return phase_ == Phase::select && finger_ == 1 && legacy_ && absent_; }
        // Legacy O30 may repeat the entire type instead of echoing the
        // selector. Only a complete NO_SENSOR record proves unavailability.
        bool offer_repeated_type(const uint8_t *data, size_t size) {
            if (!repeated_type() || !data || !size || mi_of(data[0]) != o6::hop::kMiSensorCommand) {
                return false;
            }
            if (!repeat_) {
                repeat_.emplace(o6::hop::kMiSensorCommand, 0, 32, false);
            }
            if (!repeat_->offer(data, size)) {
                return false;
            }
            if (!repeat_->complete()) {
                return true;
            }
            if (field(repeat_->data(), 0, 32, "sensor type") == "NO_SENSOR") {
                throw UnsupportedOperationError("O30 repeats NO_SENSOR instead of tactile selector ACK");
            }
            throw std::invalid_argument("unexpected sensor type during selection");
        }
        const auto &metadata() const {
            if (!done()) {
                throw std::logic_error("incomplete HOP sensor metadata");
            }
            return info_;
        }

        SensorRequest request() const {
            constexpr auto mi = o6::hop::kMiSensorCommand;
            switch (phase_) {
            case Phase::presence:
                return {"sensor_presence", 0, mi, 0, 32};
            case Phase::select:
                return SensorRequest::select("select_metadata", finger_);
            case Phase::prefix:
                return {"metadata_prefix", finger_, mi, 0, 44};
            case Phase::descriptor:
                return {"descriptor", finger_, mi, 44, descriptor_length_};
            case Phase::total:
                return {"total_length", finger_, mi, 108, 2};
            case Phase::controls:
                return {"controls", finger_, mi, 110, 5};
            default:
                throw std::logic_error("HOP sensor discovery already complete");
            }
        }

        void offer(const Bytes &data) {
            request().verify(data);
            auto &info = info_[finger_ - 1];
            switch (phase_) {
            case Phase::presence:
                absent_ = hand::detail::text(data, 0, data.size()) == "NO_SENSOR";
                phase_ = Phase::select;
                break;
            case Phase::select:
                phase_ = Phase::prefix;
                break;
            case Phase::prefix:
                descriptor_length_ = data[43];
                if (descriptor_length_ > 64) {
                    throw std::invalid_argument("HOP tactile descriptor length " + std::to_string(descriptor_length_) +
                                                " exceeds 64");
                }
                info.type = field(data, 0, 32, "sensor type");
                info.unit = field(data, 32, 8, "data unit");
                info.data_range = data[40];
                info.maximum_rows = data[41];
                info.maximum_columns = data[42];
                phase_ = descriptor_length_ ? Phase::descriptor : Phase::total;
                break;
            case Phase::descriptor:
                info.descriptor.assign(data.begin(), data.end());
                phase_ = Phase::total;
                break;
            case Phase::total:
                info.total_length = read_u16_le(data.data());
                phase_ = Phase::controls;
                break;
            case Phase::controls:
                validate(info, data);
                if (last()) {
                    phase_ = Phase::done;
                } else {
                    ++finger_;
                    phase_ = Phase::select;
                }
                break;
            case Phase::done:
                break;
            }
        }

    private:
        static std::string field(const Bytes &data, size_t start, size_t size, const std::string &label) {
            try {
                return hand::detail::text(data, start, size);
            } catch (const ProtocolError &) {
                throw std::invalid_argument("HOP tactile " + label + " is not UTF-8");
            }
        }

        void validate(o30::SensorInfo &info, const Bytes &controls) const {
            if (info.type.empty()) {
                throw std::invalid_argument("HOP tactile sensor type is empty");
            }
            if (controls[0] != finger_) {
                throw std::invalid_argument("HOP selected sensor changed from " + std::to_string(finger_) + " to " +
                                            std::to_string(controls[0]));
            }
            if (controls[3] > 1) {
                throw std::invalid_argument("HOP tactile valid data position mode must be zero or one");
            }
            if (controls[4] > 1) {
                throw std::invalid_argument("HOP tactile rectangle fill must be zero or one");
            }
            if (controls[1] > info.maximum_rows || controls[2] > info.maximum_columns) {
                throw std::invalid_argument("HOP sensor dimensions exceed maximum size");
            }
            info.selected = finger_;
            info.rows = controls[1];
            info.columns = controls[2];
            info.flags = static_cast<uint16_t>(controls[3] | uint16_t(controls[4]) << 8);
            const auto &desc = info.descriptor;
            if (desc.empty()) {
                if (info.total_length) {
                    throw std::invalid_argument("HOP tactile sensor reports data without a descriptor");
                }
                if (info.type != "NO_SENSOR") {
                    throw std::invalid_argument("HOP installed tactile sensor has no descriptor");
                }
                return;
            }
            if (std::any_of(desc.begin(), desc.end(), [](unsigned char c) { return c > 127; })) {
                throw std::invalid_argument("HOP tactile descriptor is not ASCII");
            }
            if (desc.find('\0') != std::string::npos || std::isspace(desc.front()) || std::isspace(desc.back())) {
                throw std::invalid_argument("HOP tactile descriptor contains invalid padding");
            }
            if (info.type == "NO_SENSOR") {
                throw std::invalid_argument("HOP NO_SENSOR metadata contains a descriptor");
            }
            const TactileLayout layout(desc);
            const auto &last = layout.fields().back();
            const size_t length = last.offset + last.length;
            if (length != info.total_length) {
                throw std::invalid_argument("HOP tactile descriptor defines " + std::to_string(length) +
                                            " bytes but device reports " + std::to_string(info.total_length));
            }
            if (length > 765) {
                throw std::invalid_argument("HOP tactile data exceeds three 255-byte pages");
            }
        }
        std::optional<ObjectRange> repeat_;
        Phase phase_;
        bool legacy_, absent_ = false;
        uint8_t finger_ = 1, descriptor_length_ = 0;
        std::array<o30::SensorInfo, 5> info_{};
    };

    // Access is serialized by the owner's DeviceRuntime::Operation.
    struct SensorCache {
        std::optional<std::pair<uint64_t, uint64_t>> generation;
        std::array<o30::SensorInfo, 5> metadata{};
    };

    // Cached metadata makes the entire round deterministic, so HandCycle
    // can freeze the requests up front without waiting for Python at edges.
    class SensorRound {
    public:
        using Sensors = std::array<std::pair<std::string, uint16_t>, 5>;
        SensorRound(const Sensors &sensors, bool batch_fd) {
            for (uint8_t i = 0; i < sensors.size(); ++i) {
                const auto &[type, size] = sensors[i];
                if (!size) {
                    continue;
                }
                const bool batch =
                    batch_fd && ((type == "TSSP_YC" && size == 241) || (type == "TSSP_HWK" && size == 78) ||
                                 (type == "HUAWEIKE" && size == 74));
                const auto finger = static_cast<uint8_t>(i + 1);
                requests_.push_back(SensorRequest::select("select_data", finger));
                unsigned index = 0;
                for (auto [mi, si, length] : sensor_chunks(size, batch ? 255 : kMaxHopPayload)) {
                    requests_.push_back({"data", finger, static_cast<uint8_t>(mi), static_cast<uint8_t>(si),
                                         static_cast<uint8_t>(length), false, index++});
                }
                // Selector ACK proves the start, not the end of a banked read.
                requests_.push_back({"verify_data", finger, o6::hop::kMiSensorCommand, 0x6e, 1});
                data_[i].reserve(size);
            }
        }

        const auto &requests() const { return requests_; }
        bool offer(size_t index, const Bytes &bytes) {
            if (index != received_ || index >= requests_.size()) {
                throw std::invalid_argument("out-of-order HOP sensor reply");
            }
            append(data_, requests_[index], bytes);
            return ++received_ == requests_.size();
        }
        // The transport has already checked the route, frame coverage and
        // per-stage ACKs. Consume its compact ranges in one pass, without
        // rebuilding a Python transaction and collector for every CAN frame.
        auto collect(const std::vector<std::string> &ranges) const {
            std::array<Bytes, 5> data;
            size_t next = 0;
            for (const auto &request : requests_) {
                ObjectRange range(request.mi, request.si, request.length, false);
                append(data, request, range.collect(ranges, next));
            }
            if (next != ranges.size()) {
                throw std::invalid_argument("unexpected trailing HOP sensor ranges");
            }
            return data;
        }

        const auto &payloads() const {
            if (!received_ || received_ != requests_.size()) {
                throw std::logic_error("incomplete HOP sensor round");
            }
            return data_;
        }

    private:
        static void append(std::array<Bytes, 5> &data, const SensorRequest &request, const Bytes &bytes) {
            request.verify(bytes);
            if (request.mi != o6::hop::kMiSensorCommand) {
                auto &buffer = data[request.finger - 1];
                buffer.insert(buffer.end(), bytes.begin(), bytes.end());
            }
        }
        size_t received_ = 0;
        std::vector<SensorRequest> requests_;
        std::array<Bytes, 5> data_;
    };
} // namespace linkerbot::hand::protocol::hop
