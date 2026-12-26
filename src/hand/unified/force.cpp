#include "detail/force.hpp"
#include "detail/freshness.hpp"
#include <linkerbot/hand/protocol/tactile.hpp>

#include <algorithm>

#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/o30/protocol.hpp>

namespace linkerbot::hand {
    std::vector<ForceFieldCapability> DeviceCapabilities::force_fields() const {
        if (!observed_force_fields.empty()) {
            return observed_force_fields;
        }
        std::vector<ForceFieldCapability> result;
        for (const auto name : kForceFields) {
            ForceFieldCapability field;
            field.name = name;
            const auto semantic = name == "fn"    ? TelemetrySemantic::kForce
                                  : name == "fns" ? TelemetrySemantic::kForceFns
                                  : name == "ft"  ? TelemetrySemantic::kForceFt
                                  : name == "fts" ? TelemetrySemantic::kForceFts
                                  : name == "fd"  ? TelemetrySemantic::kForceFd
                                  : name == "fds" ? TelemetrySemantic::kForceFds
                                  : name == "px"  ? TelemetrySemantic::kForcePx
                                                  : TelemetrySemantic::kForce;
            const auto *channel =
                name == "fn" || semantic != TelemetrySemantic::kForce ? telemetry_channel(semantic) : nullptr;
            const auto *native = telemetry_channel(TelemetrySemantic::kForce);
            if (native &&
                (native->projection == "tactile_descriptor" || native->raw_encoding == "o30_tactile_descriptor" ||
                 native->raw_encoding == "hop_tactile_descriptor") &&
                (native->force_fields.empty() || std::find(native->force_fields.begin(), native->force_fields.end(),
                                                           name) != native->force_fields.end())) {
                field.supported = std::nullopt;
                field.query_channel = TelemetrySemantic::kForce;
                if (native->force_fields.empty()) {
                    field.shared_fields.assign(kForceFields.begin(), kForceFields.end());
                } else {
                    field.shared_fields = native->force_fields;
                }
                channel = native;
            } else if (channel) {
                field.supported = true;
                field.query_channel = semantic;
                field.shared_fields = {name};
                // The current L20Lite backend receives all four scalar fields
                // in one native transaction; don't repeat that read per field.
                if (model == Model::kL20Lite && name != "fn") {
                    field.query_channel = TelemetrySemantic::kForceFns;
                    field.shared_fields = {"fns", "fts", "fds", "px"};
                }
            }
            if (channel) {
                field.sensor_names = channel->channels;
                field.raw_unit = channel->raw_unit;
                field.raw_encoding = channel->raw_encoding;
                field.raw_scale_note = channel->raw_scale_note;
            }
            result.push_back(std::move(field));
        }
        return result;
    }

    ForceFieldCapability DeviceCapabilities::force_field(std::string_view name) const {
        unified_detail::validate_force_field(name);
        for (auto &field : force_fields()) {
            if (field.name == name) {
                auto result = std::move(field);
                return result;
            }
        }
        throw ValidationError("unknown force field");
    }

    std::vector<std::string> ForceSample::requested_fields() const {
        std::vector<std::string> result;
        result.reserve(fields.size());
        for (const auto &value : fields) {
            result.push_back(value.name);
        }
        return result;
    }

    const ForceFieldSample *ForceSample::field(std::string_view name) const {
        unified_detail::validate_force_field(name);
        for (const auto &value : fields) {
            if (value.name == name) {
                return &value;
            }
        }
        return nullptr;
    }

    std::string_view ForceSample::status(std::string_view name) const {
        if (const auto *value = field(name)) {
            return value->meta.valid ? "available" : "invalidated";
        }
        return std::find(unsupported_fields.begin(), unsupported_fields.end(), name) != unsupported_fields.end()
                   ? "unsupported"
                   : "not_read";
    }
}

namespace linkerbot::hand::unified_detail {
    namespace {
        constexpr const char *kSensors[]{"thumb", "index", "middle", "ring", "pinky"};
    }

    void validate_force_field(std::string_view name) {
        if (std::find(kForceFields.begin(), kForceFields.end(), name) == kForceFields.end()) {
            throw ValidationError("unsupported tactile field; use a lowercase public field name");
        }
    }

    void merge_force_samples(ForceSample &target, const ForceSample &source) {
        if (target.fields.empty()) {
            target = source;
            return;
        }
        if (!target.meta.collected_at ||
            (source.meta.collected_at && *source.meta.collected_at > *target.meta.collected_at)) {
            target.meta = source.meta;
        }
        if (!source.sensor_info.empty()) {
            target.sensor_info = source.sensor_info;
        }
        if (!source.matrix_shapes.empty()) {
            target.matrix_shapes = source.matrix_shapes;
        }
        // A complete query can report fewer quantities than before. Replace its
        // old fields while leaving other independently timed queries intact.
        const auto refreshed = [&](TelemetrySemantic query) {
            return (query == TelemetrySemantic::kForce && !source.sensor_info.empty()) ||
                   std::any_of(source.fields.begin(), source.fields.end(),
                               [query](const auto &field) { return field.query_channel == query; });
        };
        target.fields.erase(std::remove_if(target.fields.begin(), target.fields.end(),
                                           [&](const auto &field) { return refreshed(field.query_channel); }),
                            target.fields.end());
        for (const auto &field : source.fields) {
            auto found = std::find_if(target.fields.begin(), target.fields.end(),
                                      [&](const auto &old) { return old.name == field.name; });
            if (found == target.fields.end()) {
                target.fields.push_back(field);
            } else {
                *found = field;
            }
        }
        for (const auto &name : source.unsupported_fields) {
            if (std::find(target.unsupported_fields.begin(), target.unsupported_fields.end(), name) ==
                target.unsupported_fields.end()) {
                target.unsupported_fields.push_back(name);
            }
        }
        target.unsupported_fields.erase(std::remove_if(target.unsupported_fields.begin(),
                                                       target.unsupported_fields.end(),
                                                       [&](const auto &name) { return target.field(name); }),
                                        target.unsupported_fields.end());
    }

    ForceSample tip_force_sample(const l20lite::TipForceData &data, SampleMeta meta,
                                 const DeviceCapabilities &capabilities) {
        ForceSample result;
        result.meta = meta;
        const auto fingers = data.tip_force.to_array();
        for (const auto name : {"fns", "fts", "fds", "px"}) {
            ForceFieldSample field;
            field.name = name;
            field.meta = meta;
            field.query_channel = TelemetrySemantic::kForceFns;
            const auto capability = capabilities.force_field(name);
            if (capability.raw_scale_note) {
                field.scale_note = std::string{*capability.raw_scale_note};
            }
            for (size_t i = 0; i < fingers.size(); ++i) {
                const auto &finger = fingers[i];
                const uint8_t raw = field.name == "fns"   ? finger.normal
                                    : field.name == "fts" ? finger.tangential
                                    : field.name == "fds" ? finger.direction_raw
                                                          : finger.proximity;
                field.sensor_names.emplace_back(kSensors[i]);
                field.raw.push_back(std::vector<ForceValue>{ForceValue{static_cast<int64_t>(raw)}});
                field.valid_values.push_back(std::vector<bool>{field.name != "fds" || raw <= 127});
                field.units.push_back(capability.raw_unit ? std::optional<std::string>{*capability.raw_unit}
                                                          : std::nullopt);
                field.encodings.emplace_back("u8");
            }
            if (std::all_of(field.valid_values.begin(), field.valid_values.end(),
                            [](const auto &mask) { return mask && mask->front(); })) {
                field.valid_values.clear();
            }
            result.fields.push_back(std::move(field));
        }
        for (const auto &field : capabilities.force_fields()) {
            if (field.supported == false) {
                result.unsupported_fields.emplace_back(field.name);
            }
        }
        return result;
    }

    ForceSample descriptor_force_sample(const o30::SensorData &data, SampleMeta meta) {
        try {
            return hand::protocol::hop::descriptor_force_sample(data, std::move(meta));
        } catch (const hand::ProtocolError &error) {
            throw o30::protocol::ProtocolError(error.what());
        }
    }

    NormalForceResultantSample normal_force_resultant(const ForceSample &sample) {
        const auto *field = sample.field("fns");
        if (!field || !field->meta.valid || field->raw.size() != std::size(kSensors) ||
            field->sensor_names.size() != std::size(kSensors) ||
            !std::equal(field->sensor_names.begin(), field->sensor_names.end(), std::begin(kSensors))) {
            throw UnsupportedOperationError("force sample has no complete fingertip fns field");
        }
        NormalForceResultantSample result;
        result.meta = field->meta;
        result.sensor_names = field->sensor_names;
        result.units = field->units;
        for (const auto &finger : field->raw) {
            if (!finger || finger->size() != 1) {
                throw UnsupportedOperationError("normal force resultant requires one fns value per finger");
            }
            result.raw.push_back(std::visit(
                [](const auto &value) -> double {
                    using Value = std::decay_t<decltype(value)>;
                    if constexpr (std::is_same_v<Value, int64_t> || std::is_same_v<Value, double>) {
                        return static_cast<double>(value);
                    } else {
                        throw UnsupportedOperationError("normal force resultant cannot contain xyz points");
                    }
                },
                finger->front()));
        }
        return result;
    }

    void complete_force_meta(ForceSample &sample, uint64_t generation, const DeviceCapabilities &capabilities) {
        const auto now = std::chrono::steady_clock::now();
        for (auto &field : sample.fields) {
            field.meta.connection_generation = generation;
            if (field.meta.sequence == 0) {
                field.meta.sequence = sample.meta.sequence;
            }
            complete_freshness(field.meta, capabilities.telemetry_channel(field.query_channel), now);
        }
    }
}
