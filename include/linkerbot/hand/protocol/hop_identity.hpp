#pragma once

#include <linkerbot/hand/identity.hpp>
#include <linkerbot/hand/protocol/hop_objects.hpp>
#include <map>
#include <regex>

namespace linkerbot::hand::protocol::hop {
    inline bool missing_uid(const std::string &uid) { return uid.empty() || identity_detail::upper(uid) == "NONE"; }

    inline void merge_side(std::optional<IdentitySide> &side, std::optional<IdentitySide> evidence) {
        if (evidence) {
            if (side && side != evidence) {
                throw IdentityMismatchError("HOP product model, device UID or reported side disagree");
            }
            side = evidence;
        }
    }

    // Only O6B may refine a different (shared O6) short identifier.
    inline void merge_uid(Model &model, std::optional<IdentitySide> &side, const identity_probe::HopProduct &uid) {
        if (uid.model == Model::kUnknown) {
            return;
        }
        if (uid.model != model && !(model == Model::kO6 && uid.model == Model::kO6B)) {
            throw IdentityMismatchError("HOP product model and device UID models disagree");
        }
        merge_side(side, uid.side);
        model = uid.model;
    }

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
        IdentityReader() = default; // Discovery: resolve the model from the same identity exchange.
        explicit IdentityReader(std::string model) : expected_(std::move(model)) {}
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
        Model model() const { return model_; }
        const std::string &product_code() const {
            return fields_.at(product_code_in_uid_ ? "device_uid" : "product_model").second;
        }

        DeviceIdentity device_identity() const {
            DeviceIdentity identity;
            identity.model = model_;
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
                compact_ = model_ == Model::kO30 && compact_board_layout(std::string(first, end), version);
                if (compact_) {
                    save({"interface_board_version", 0x69, 8});
                    save({"adapter_board_version", 0x71, 8});
                } else {
                    save({"interface_board_version", 0x69, 16});
                    save({"bootloader_version", 0x99, 8});
                }
            } else if (key == "build_time" && compact_) {
                save({"build_time", 0x99, 32});
            } else if (key != "board_layout_probe") {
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

        void accept_product(std::string_view value, bool uid) {
            identity_probe::HopProduct product;
            try {
                product = identity_probe::parse_hop_product(value, uid);
            } catch (const IdentityProtocolError &error) {
                throw std::invalid_argument(error.what());
            }
            if (!uid) {
                if (product.model == Model::kUnknown) {
                    if (expected_) {
                        throw IdentityMismatchError("expected " + *expected_ + " product model, got '" +
                                                    std::string(value) + "'");
                    }
                    throw IdentityMismatchError("HOP product response has no supported model");
                }
                model_ = product.model;
                side_ = product.side;
            } else {
                merge_uid(model_, side_, product);
                product_code_in_uid_ = product.model == Model::kO6B;
            }
            if (expected_ && *expected_ != model_spelling(model_) &&
                !(!uid && *expected_ == "O6B" && model_ == Model::kO6)) {
                throw IdentityMismatchError("expected " + *expected_ + " but HOP identity is " +
                                            model_spelling(model_));
            }
        }

        void save(const Field &field) {
            const std::string key = field.name;
            auto value = text(field);
            if (key == "product_model" || key == "device_uid") {
                // Keep the original placeholder in wire_ and the raw field only.
                if (key == "device_uid" && missing_uid(value)) {
                    value.clear();
                }
                accept_product(value, key == "device_uid");
            } else if (key == "protocol_name" && identity_detail::upper(value) != "HOP") {
                throw UnsupportedOperationError("HOP protocol '" + value + "' is unsupported");
            } else if (key == "reported_side" && !value.empty()) {
                std::optional<IdentitySide> reported;
                try {
                    reported = identity_detail::parse_side(value);
                } catch (const IdentityProtocolError &) {
                    throw std::invalid_argument("HOP reported side '" + value + "' is invalid");
                }
                merge_side(side_, reported);
            }
            if (key == "reported_side" && model_ == Model::kO6B && !side_) {
                throw std::invalid_argument("O6B HOP identity does not report a valid side");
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
                                                       {"board_layout_probe", 0x69, 16, false},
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

        std::optional<std::string> expected_;
        Model model_ = Model::kUnknown;
        bool product_code_in_uid_ = false;
        bool compact_ = false;
        size_t index_ = 0;
        Bytes wire_ = Bytes(249);
        std::optional<IdentitySide> side_;
        std::map<std::string, std::pair<Bytes, std::string>> fields_;
    };
} // namespace linkerbot::hand::protocol::hop
