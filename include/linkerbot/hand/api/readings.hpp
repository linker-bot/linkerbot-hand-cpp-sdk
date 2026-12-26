#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/fault_status.hpp>
#include <linkerbot/hand/o30/sensor.hpp>

namespace linkerbot::hand {
    enum class TelemetryValueOrigin : uint8_t {
        kNone,
        kUnknown,
        kDeviceMeasured,
        kDeviceConfigured,
        kCommandCache,
        kDerived
    };

    enum class TelemetryDelivery : uint8_t {
        kUnknown,
        kQueryResponse,
        kPeriodicReport,
        kQueryOrReport,
        kCommandResponse,
        kCommandCache
    };

    struct SampleMeta {
        uint64_t sequence = 0;
        std::optional<std::chrono::steady_clock::time_point> collected_at;
        std::optional<std::chrono::steady_clock::duration> age;
        bool valid = false;
        bool stale = true;
        uint64_t connection_generation = 0;
        TelemetryValueOrigin origin = TelemetryValueOrigin::kNone;
        TelemetryDelivery delivery = TelemetryDelivery::kUnknown;
        bool within_declared_range = true;

        [[nodiscard]] static SampleMeta unavailable(uint64_t connection_generation = 0) noexcept {
            SampleMeta result;
            result.connection_generation = connection_generation;
            return result;
        }
    };

    struct AngleSample {
        std::vector<double> raw;
        std::vector<std::optional<double>> percent;
        std::vector<std::optional<double>> physical_rad;
        SampleMeta meta;
    };

    struct RawVectorSample {
        std::vector<double> raw;
        SampleMeta meta;
    };

#define LINKERBOT_HAND_RAW_VECTOR_SAMPLE(Name)                                                                         \
    struct Name : RawVectorSample {}

    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(MeasuredSpeedSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(ConfiguredSpeedSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(ConfiguredAccelerationSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(CurrentSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(CurrentLimitSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(TorqueSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(TemperatureSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(VoltageSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(StallDetectionTimeSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(StallThresholdSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(PositionKpSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(PositionKdSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(TorqueKdSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(TorqueLimitSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(MotionTimeSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(LimitCompensationSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(ConfiguredAngleSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(VoltageLimitSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(TemperatureLimitSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(ConfiguredTorqueSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(StallHoldCurrentSample);
    LINKERBOT_HAND_RAW_VECTOR_SAMPLE(StallHoldTorqueSample);

#undef LINKERBOT_HAND_RAW_VECTOR_SAMPLE

    struct FaultSample {
        std::vector<uint8_t> raw;
        std::vector<FaultStatus> statuses;
        SampleMeta meta;
        // Modbus fault registers can retain more than the CAN fault byte.
        std::vector<uint16_t> raw_registers;
    };

    using ForceScalar = std::variant<int64_t, double>;
    using ForceValue = std::variant<int64_t, double, std::array<ForceScalar, 3>>;

    struct ForceFieldSample {
        std::string name;
        std::vector<std::string> sensor_names;
        // One value vector per finger; xyz entries are (x, y, z) triples.
        // nullopt means the sensor did not provide this field.
        std::vector<std::optional<std::vector<ForceValue>>> raw;
        [[nodiscard]] bool has_sensor_value(size_t slot) const {
            return slot < raw.size() && raw[slot].has_value();
        }
        std::vector<std::optional<std::string>> units;
        std::vector<std::optional<std::string>> encodings;
        std::vector<std::optional<std::vector<bool>>> valid_values;
        SampleMeta meta;
        TelemetrySemantic query_channel = TelemetrySemantic::kForce;
        std::optional<std::string> scale_note;
    };

    struct ForceSample {
        std::vector<std::string> unsupported_fields;
        SampleMeta meta;
        // Layout evidence carries no duplicate sample values. Descriptor metadata
        // comes from the same complete read; RTU can report variable matrix sizes.
        std::vector<o30::SensorInfo> sensor_info;
        std::vector<std::array<size_t, 2>> matrix_shapes;
        std::vector<ForceFieldSample> fields;
        [[nodiscard]] std::vector<std::string> requested_fields() const;
        [[nodiscard]] const ForceFieldSample *field(std::string_view name) const;
        [[nodiscard]] std::string_view status(std::string_view name) const;
    };

    struct NormalForceResultantSample {
        std::vector<double> raw;
        SampleMeta meta;
        std::vector<std::string> sensor_names;
        std::vector<std::optional<std::string>> units;
    };
} // namespace linkerbot::hand
