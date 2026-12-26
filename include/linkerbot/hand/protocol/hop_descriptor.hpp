#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <linkerbot/hand/protocol/tactile.hpp>

namespace linkerbot::hand::protocol::hop {
    // Metadata and wire layout for HOP 0.0.4. Identical semantics may occur
    // more than once; preserve descriptor order, byte offsets and Rsv values.
    class TactileLayout {
    public:
        struct Field {
            std::string semantic, encoding;
            size_t count, offset, length;
        };

        explicit TactileLayout(const std::string &text) {
            size_t start = 0;
            for (;;) {
                const auto end = text.find(';', start);
                append(text.substr(start, end - start));
                if (end == std::string::npos) {
                    break;
                }
                start = end + 1;
            }
        }

        [[nodiscard]] const std::vector<Field> &fields() const { return fields_; }

        [[nodiscard]] std::vector<o30::SensorField> decode(std::vector<uint8_t> payload) const {
            if (payload.size() != length_) {
                throw std::invalid_argument("HOP tactile length mismatch");
            }
            o30::SensorReading reading{};
            reading.info.descriptor = numeric_layout_;
            reading.payload = std::move(payload);
            auto decoded = hop::decode_tactile_fields(reading, true);
            for (size_t i = 0; i < decoded.size(); ++i) {
                decoded[i].semantic = fields_.at(i).semantic;
            }
            return decoded;
        }

    private:
        void append(const std::string &token) {
            auto first = token.find('_'), last = token.rfind('_');
            if (first == last || token.find('_', first + 1) != last) {
                throw std::invalid_argument("HOP tactile descriptor field '" + token + "' is malformed");
            }
            auto name = token.substr(0, first);
            if (name == "FNS" || name == "FTS" || name == "FDS") {
                name[1] = name[1] == 'N' ? 'n' : name[1] == 'T' ? 't' : 'd';
            }
            constexpr std::array<std::string_view, 16> names{"Fn", "Ft", "Fd", "Px",  "FnS", "FtS", "FdS", "Rsv",
                                                             "x",  "y",  "z",  "xyz", "xS",  "yS",  "zS",  "T"};
            if (std::find(names.begin(), names.end(), name) == names.end()) {
                throw std::invalid_argument("HOP tactile descriptor semantic '" + name + "' is unsupported");
            }
            const auto type = token.substr(first + 1, last - first - 1);
            size_t width = 0;
            if (type == "I8" || type == "U8") {
                width = 1;
            } else if (type == "I16" || type == "U16") {
                width = 2;
            } else if (type == "I32" || type == "U32" || type == "F32") {
                width = 4;
            } else {
                throw std::invalid_argument("HOP tactile descriptor data type '" + type + "' is unsupported");
            }
            if (name == "xyz") {
                width *= 3;
            }
            const auto count_text = token.substr(last + 1);
            size_t count = 0;
            auto end = count_text.data() + count_text.size();
            const auto parsed = std::from_chars(count_text.data(), end, count);
            if (parsed.ec != std::errc{} || parsed.ptr != end || count_text.front() == '0' ||
                count > (std::numeric_limits<size_t>::max() - length_) / width) {
                throw std::invalid_argument("HOP tactile descriptor count '" + count_text + "' is invalid");
            }
            fields_.push_back({name, type, count, length_, count * width});
            length_ += count * width;

            // The SDK's numeric decoder handles triples and scalars. Its
            // higher-level policy drops Rsv and predates xS/yS/zS/T, so
            // request a scalar numeric view for those fields only. The
            // original descriptor is always retained and never sent back.
            if (!numeric_layout_.empty()) {
                numeric_layout_ += ';';
            }
            const bool scalar = name == "Rsv" || name == "xS" || name == "yS" || name == "zS" || name == "T";
            numeric_layout_ += (scalar ? "Px" : name) + token.substr(first);
        }

        size_t length_ = 0;
        std::vector<Field> fields_;
        std::string numeric_layout_;
    };
} // namespace linkerbot::hand::protocol::hop
