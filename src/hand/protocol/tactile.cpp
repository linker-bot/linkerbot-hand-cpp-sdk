#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/protocol/hop_descriptor.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>

namespace linkerbot::hand::protocol::hop {
    using o30::SensorField;
    using o30::SensorReading;
    std::vector<SensorField> decode_tactile_fields(const SensorReading &reading, bool extended_semantics) {
        using hand::ProtocolError;
        const auto &text = reading.info.descriptor;
        std::vector<SensorField> fields;
        size_t start = 0, offset = 0;
        while (start < text.size()) {
            const auto end = text.find(';', start);
            const auto token = text.substr(start, end == std::string::npos ? end : end - start);
            const auto a = token.find('_'), b = token.find('_', a + 1);
            if (a == std::string::npos || b == std::string::npos) {
                throw ProtocolError("malformed tactile descriptor");
            }
            SensorField field;
            field.semantic = token.substr(0, a);
            if (extended_semantics) {
                if (field.semantic == "FNS") {
                    field.semantic = "FnS";
                }
                if (field.semantic == "FTS") {
                    field.semantic = "FtS";
                }
                if (field.semantic == "FDS") {
                    field.semantic = "FdS";
                }
            }
            constexpr std::array<std::string_view, 11> semantics{"Fn",  "Ft", "Fd", "Px", "FnS", "FtS",
                                                                 "FdS", "x",  "y",  "z",  "xyz"};
            if (std::find(semantics.begin(), semantics.end(), field.semantic) == semantics.end() &&
                !(extended_semantics && field.semantic == "Rsv")) {
                throw ProtocolError("unknown tactile descriptor semantic");
            }
            field.encoding = token.substr(a + 1, b - a - 1);
            field.offset = offset;
            const auto count_text = token.substr(b + 1);
            if (count_text.empty() || count_text.front() == '0') {
                throw ProtocolError("invalid tactile descriptor count");
            }
            size_t count = 0;
            for (const char digit : count_text) {
                if (digit < '0' || digit > '9' || count > 767) {
                    throw ProtocolError("invalid tactile descriptor count");
                }
                count = count * 10 + static_cast<size_t>(digit - '0');
            }
            field.count = count;
            const auto &type = field.encoding;
            const size_t width = type == "U8" || type == "I8"                      ? 1
                                 : type == "U16" || type == "I16"                  ? 2
                                 : type == "U32" || type == "I32" || type == "F32" ? 4
                                                                                   : 0;
            const size_t values = count * (field.semantic == "xyz" ? 3 : 1);
            if (!width || values > 767 || offset + values * width > reading.payload.size()) {
                throw ProtocolError("tactile descriptor exceeds payload");
            }
            field.values.reserve(values);
            for (size_t i = 0; i < values; ++i) {
                uint32_t bits = 0;
                for (size_t j = 0; j < width; ++j) {
                    bits |= uint32_t{reading.payload[offset++]} << (8 * j);
                }
                double value = bits;
                if (type.front() == 'I' && (bits & (uint32_t{1} << (width * 8 - 1)))) {
                    value = static_cast<double>(bits) - std::ldexp(1.0, static_cast<int>(width * 8));
                }
                if (type == "F32" && field.semantic != "Rsv") {
                    float number;
                    std::memcpy(&number, &bits, sizeof(number));
                    value = number;
                }
                if (!std::isfinite(value)) {
                    throw ProtocolError("non-finite tactile value");
                }
                if (field.semantic != "Rsv") {
                    field.values.push_back(value);
                }
            }
            fields.push_back(std::move(field));
            if (end == std::string::npos) {
                break;
            }
            start = end + 1;
            if (start == text.size()) {
                throw ProtocolError("empty tactile descriptor field");
            }
        }
        if (offset != reading.payload.size()) {
            throw ProtocolError("tactile descriptor length does not match payload");
        }
        return fields;
    }
    constexpr std::array<const char *, 5> kSensors{"thumb", "index", "middle", "ring", "pinky"};
    ForceSample descriptor_force_sample(const o30::SensorData &data, SampleMeta meta, bool extended_semantics) {
        ForceSample result;
        result.meta = meta;
        std::vector<std::vector<SensorField>> decoded;
        std::array<bool, kForceFields.size()> present{};
        // Adjacent fingers often share a layout, but never a measurement.
        std::optional<TactileLayout> layout;
        std::string descriptor;
        const auto decode = [&](const o30::SensorReading &reading) {
            const auto &info = reading.info;
            if (info.selected < 1 || info.selected > 5) {
                throw hand::ProtocolError("invalid tactile sensor identity");
            }
            result.sensor_info.push_back(info);
            auto &fields = decoded.emplace_back();
            if (info.type != "NO_SENSOR" && info.total_length != 0) {
                // Legacy metadata has no verified field layout. Never guess.
                if (info.descriptor.empty()) {
                    throw UnsupportedOperationError("O30 tactile field decoding requires HOP 0.0.4 descriptors");
                }
                if (extended_semantics) {
                    try {
                        if (!layout || descriptor != info.descriptor) {
                            descriptor = info.descriptor;
                            layout.emplace(descriptor);
                        }
                        fields = layout->decode(reading.payload);
                    } catch (const std::invalid_argument &error) {
                        throw ProtocolError(error.what());
                    }
                } else {
                    fields = decode_tactile_fields(reading, false);
                }
                for (auto &quantity : fields) {
                    for (auto &c : quantity.semantic) {
                        if (c >= 'A' && c <= 'Z') {
                            c += 'a' - 'A';
                        }
                    }
                    const auto it = std::find(kForceFields.begin(), kForceFields.end(), quantity.semantic);
                    if (it != kForceFields.end() && !quantity.values.empty()) {
                        present[it - kForceFields.begin()] = true;
                    }
                }
            }
        };
        if (data.sensors.empty()) {
            decode({data.info, data.payload, data.timestamp});
        } else {
            for (const auto &reading : data.sensors) {
                decode(reading);
            }
        }
        for (size_t index = 0; index < kForceFields.size(); ++index) {
            const auto name = kForceFields[index];
            if (!present[index]) {
                result.unsupported_fields.emplace_back(name);
                continue;
            }
            ForceFieldSample field;
            field.name = name;
            field.meta = meta;
            for (size_t i = 0; i < decoded.size(); ++i) {
                const auto &sensor = result.sensor_info[i];
                field.sensor_names.emplace_back(kSensors[sensor.selected - 1]);
                std::vector<ForceScalar> values;
                std::string encoding;
                for (const auto &quantity : decoded[i]) {
                    if (quantity.semantic != name) {
                        continue;
                    }
                    const bool integer_encoding = !quantity.encoding.empty() && (quantity.encoding.front() == 'U' ||
                                                                                 quantity.encoding.front() == 'I');
                    values.reserve(values.size() + quantity.values.size());
                    for (const auto value : quantity.values) {
                        values.emplace_back(integer_encoding ? ForceScalar{static_cast<int64_t>(value)}
                                                             : ForceScalar{value});
                    }
                    if (!encoding.empty()) {
                        encoding += ';';
                    }
                    encoding += quantity.encoding;
                }
                const bool found = !values.empty();
                if (name == "xyz") {
                    if (!found) {
                        field.raw.emplace_back(std::nullopt);
                    } else {
                        if (values.size() % 3 != 0) {
                            throw ProtocolError("incomplete xyz tactile point");
                        }
                        std::vector<ForceValue> points;
                        points.reserve(values.size() / 3);
                        for (size_t j = 0; j < values.size(); j += 3) {
                            points.emplace_back(std::array<ForceScalar, 3>{values[j], values[j + 1], values[j + 2]});
                        }
                        field.raw.emplace_back(std::move(points));
                    }
                } else {
                    if (found) {
                        std::vector<ForceValue> scalars;
                        scalars.reserve(values.size());
                        for (const auto &value : values) {
                            std::visit([&](const auto number) { scalars.emplace_back(number); }, value);
                        }
                        field.raw.emplace_back(std::move(scalars));
                    } else {
                        field.raw.emplace_back(std::nullopt);
                    }
                }
                field.encodings.push_back(found ? std::optional<std::string>{encoding} : std::nullopt);
                const bool force = name == "fn" || name == "fns" || name == "ft" || name == "fts" || name == "xyz" ||
                                   name == "xs" || name == "ys" || name == "zs" || name == "x" || name == "y" ||
                                   name == "z";
                if (found && name == "t") {
                    field.units.emplace_back("degC");
                } else {
                    field.units.push_back(found && force && !sensor.unit.empty()
                                              ? std::optional<std::string>{sensor.unit}
                                              : std::nullopt);
                }
            }
            result.fields.push_back(std::move(field));
        }
        return result;
    }

}
