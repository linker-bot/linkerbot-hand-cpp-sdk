#pragma once

#include <linkerbot/hand/identity.hpp>
#include <linkerbot/hand/protocol/hop_objects.hpp>
#include <map>
#include <regex>

namespace linkerbot::hand::protocol::hop {
    inline bool compact_board_layout(const std::string &second_board, const std::string &version) {
        static const std::regex board("[VMvm]?[0-9]+(\\.[0-9]+){1,2}");
        static const std::regex date("^[0-9]{4}-[0-9]{2}");
        return std::regex_match(second_board, board) || std::regex_search(version, date);
    }

    // Read exactly one model-validated product record. Probes overlap fields
    // on deployed devices, so retain them instead of asking for the bytes twice.
    class IdentityReader {
    public:
        struct Field {
            const char *name;
            uint8_t si, length;
            bool required = false;
        };
        explicit IdentityReader(std::string model) : model_(std::move(model)) {}
        Field request() const {
            if (done()) {
                throw std::logic_error("HOP identity already complete");
            }
            if (index_ < common_.size()) {
                return common_[index_];
            }
            return (compact_ ? compact_tail_ : full_tail_).at(index_ - common_.size());
        }
        bool done() const { return index_ == common_.size() + full_tail_.size(); }
        bool last() const { return index_ + 1 == common_.size() + full_tail_.size(); }
        const auto &fields() const { return fields_; }
        const auto &wire() const { return wire_; }
        const auto &reported_side() const { return side_; }
        const std::string &product_code() const { return fields_.at("product_model").second; }

        DeviceIdentity device_identity() const {
            DeviceIdentity identity;
            identity.model = identity_probe::hop_model_from_product_code(model_);
            if (side_) {
                identity.side = *side_ == IdentitySide::kLeft ? HandSide::kLeft : HandSide::kRight;
                identity.reported_side = identity.side;
            }
            identity.hop_fields = fields_;
            identity.raw_identity.assign(wire_.begin(), wire_.end());
            identity.product_code = product_code();
            const auto set_field = [&](std::optional<std::string> &target, const char *key) {
                const auto &value = fields_.at(key).second;
                if (!value.empty()) {
                    target = value;
                }
            };
            set_field(identity.device_uid, "device_uid");
            identity.serial_number = identity.device_uid;
            set_field(identity.firmware_version, "application_version");
            set_field(identity.protocol_name, "protocol_name");
            set_field(identity.protocol_version, "protocol_version");
            set_field(identity.hardware_version, "control_board_version");
            set_field(identity.mechanical_version, "mechanical_version");
            return identity;
        }

        // The HOP range parser has already consumed the CTRL/SI/EDL header.
        void offer(const Bytes &data) {
            const auto field = request();
            if (data.size() != field.length) {
                throw std::invalid_argument("unexpected HOP identity field length");
            }
            std::copy(data.begin(), data.end(), wire_.begin() + field.si);
            const std::string key = field.name;
            if (key == "version_layout_probe") {
                const auto version = text(field);
                // A documented board name may split a UTF-8 codepoint at byte
                // eight. Probe those bytes as an ASCII version, never as text.
                const auto first = wire_.begin() + 0x71;
                const auto end = std::find(first, first + 8, uint8_t{0});
                compact_ = model_ == "O30" && compact_board_layout(std::string(first, end), version);
                if (compact_) {
                    save({"interface_board_version", 0x69, 8});
                    save({"adapter_board_version", 0x71, 8});
                } else {
                    save({"interface_board_version", 0x69, 16});
                    save({"bootloader_version", 0x99, 8});
                }
            } else if (key == "board_layout_probe") {
                (void)text(field);
            } else if (key == "build_time" && compact_) {
                save({"build_time", 0x99, 32});
            } else {
                save(field);
            }
            ++index_;
            if (done() && compact_) {
                wire_.resize(225);
            }
        }

    private:
        std::string text(const Field &field) const {
            std::string value;
            try {
                value = hand::detail::text(wire_, field.si, field.length);
            } catch (const ProtocolError &) {
                throw std::invalid_argument(std::string("HOP ") + field.name + " is not UTF-8");
            }
            if (field.required && value.empty()) {
                throw std::invalid_argument(std::string("HOP ") + field.name + " is empty");
            }
            return value;
        }

        void save(const Field &field) {
            const std::string key = field.name;
            const auto value = text(field);
            if (key == "product_model") {
                const auto detected = identity_probe::hop_model_from_product_code(value);
                if (detected == Model::kUnknown || model_spelling(detected) != model_) {
                    throw IdentityMismatchError("expected " + model_ + " product model, got '" + value + "'");
                }
                const auto parts = identity_detail::split_product(value);
                if (parts.size() >= 4) {
                    const auto label = identity_detail::upper(parts[3]);
                    if (label == "L" || label == "R") {
                        side_ = identity_detail::parse_side(label);
                    }
                }
            } else if (key == "protocol_name" && identity_detail::upper(value) != "HOP") {
                throw UnsupportedOperationError("HOP protocol '" + value + "' is unsupported");
            } else if (key == "reported_side" && !value.empty()) {
                std::optional<IdentitySide> reported;
                try {
                    reported = identity_detail::parse_side(value);
                } catch (const IdentityProtocolError &) {
                    throw std::invalid_argument("HOP reported side '" + value + "' is invalid");
                }
                if (side_ && reported != side_) {
                    throw IdentityMismatchError("HOP product model and reported side disagree");
                }
                side_ = reported;
            }
            const auto start = wire_.begin() + field.si;
            fields_[key] = {Bytes(start, start + field.length), value};
        }

        static constexpr std::array<Field, 8> common_{{{"product_model", 0, 16, true},
                                                       {"power_supply_range", 0x10, 16, false},
                                                       {"microcontroller_uid", 0x20, 25, false},
                                                       {"device_uid", 0x39, 32, true},
                                                       {"protocol_name", 0x59, 8, true},
                                                       {"protocol_version", 0x61, 8, true},
                                                       {"board_layout_probe", 0x69, 16, true},
                                                       {"version_layout_probe", 0x99, 8, false}}};
        static constexpr std::array<Field, 7> compact_tail_{{{"control_board_version", 0x79, 8, false},
                                                             {"bootloader_version", 0x81, 8, false},
                                                             {"application_version", 0x89, 8, true},
                                                             {"mechanical_version", 0x91, 8, false},
                                                             {"build_time", 0xa1, 24, false},
                                                             {"supported_interfaces", 0xb9, 32, false},
                                                             {"reported_side", 0xd9, 8, false}}};
        static constexpr std::array<Field, 7> full_tail_{{{"adapter_board_version", 0x79, 16, false},
                                                          {"control_board_version", 0x89, 16, false},
                                                          {"application_version", 0xa1, 8, true},
                                                          {"mechanical_version", 0xa9, 8, false},
                                                          {"build_time", 0xb1, 32, false},
                                                          {"supported_interfaces", 0xd1, 32, false},
                                                          {"reported_side", 0xf1, 8, false}}};

        const std::string model_;
        bool compact_ = false;
        size_t index_ = 0;
        Bytes wire_ = Bytes(249);
        std::optional<IdentitySide> side_;
        std::map<std::string, std::pair<Bytes, std::string>> fields_;
    };
} // namespace linkerbot::hand::protocol::hop
