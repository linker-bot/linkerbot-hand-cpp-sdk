#pragma once

#include <chrono>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <linkerbot/hand/api/readings.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/errors.hpp>

namespace linkerbot::hand {
    enum class IdentitySide { kLeft, kRight };

    // Protocol families and factory prefixes share one registry with discovery.
    namespace identity_probe {
        enum class HopFamily { kNone, kSixAxis, kO30, kA30, kSixAxisL6 };

        struct ModelRule {
            Model model = Model::kUnknown;
            TransportKind wire_protocol = TransportKind::kCan;
            std::vector<std::string_view> factory_prefixes;
            std::vector<std::string_view> hop_prefixes{};
            bool modbus = false;
            HopFamily hop_family = HopFamily::kNone;
            std::optional<uint32_t> default_hop_id{};

            [[nodiscard]] bool supports_torque_variant() const noexcept { return model == Model::kL30; }
            [[nodiscard]] bool requires_side() const noexcept { return model != Model::kL30; }
            [[nodiscard]] bool hop_only() const noexcept { return factory_prefixes.empty() && !hop_prefixes.empty(); }
            [[nodiscard]] bool supports_hop() const noexcept { return !hop_prefixes.empty(); }
            [[nodiscard]] bool uses_l6_hop_profile() const noexcept { return hop_family == HopFamily::kSixAxisL6; }
            [[nodiscard]] bool six_axis_hop_only() const noexcept {
                return hop_only() && hop_family == HopFamily::kSixAxis;
            }
        };

        [[nodiscard]] const std::vector<ModelRule> &model_rules();
        [[nodiscard]] const ModelRule &rule_for(Model model);
        [[nodiscard]] Model classic_model_from_product_code(std::string_view code);
        [[nodiscard]] Model hop_model_from_product_code(std::string_view code);
        struct HopProduct {
            Model model = Model::kUnknown;
            std::optional<IdentitySide> side;
            std::string serial;
        };
        [[nodiscard]] HopProduct parse_hop_product(std::string_view value, bool device_uid);
    } // namespace identity_probe

    struct FactoryIdentity {
        std::string product_code;
        std::string model;
        std::string serial_number;
        IdentitySide side;
        std::string product_version{};
        std::optional<std::string> sensor_variant{};
        std::optional<std::string> sensor_revision{};
        std::optional<std::string> factory_code{};
    };

    namespace identity_probe {
        struct ClassicProduct {
            Model model = Model::kUnknown;
            HandSide side = HandSide::kUnknown;
            std::string product;
            std::string_view code;
            std::string message;
        };
        // Classify the product object before sending follow-up identity requests.
        [[nodiscard]] ClassicProduct classify_classic_product(std::string_view product, uint32_t address);
    }

    // Normalized identity reported by a device and accepted by the SDK's
    // model/side/address validation. When a protocol reports no physical side,
    // an explicitly supplied side may resolve it; optional device identifiers
    // stay empty when the protocol does not report them.
    struct DeviceIdentity {
        Model model = Model::kUnknown;
        HandSide side = HandSide::kUnknown;
        std::optional<uint32_t> address;
        std::optional<std::string> product_code;
        std::optional<std::string> serial_number;
        std::optional<std::string> device_uid;
        std::optional<std::string> firmware_version;
        std::optional<std::string> protocol_name;
        std::optional<std::string> protocol_version;
        std::optional<std::string> hardware_version;
        std::optional<std::string> mechanical_version;
        std::chrono::steady_clock::time_point timestamp;
        // Populated by the explicit Python runtime policy; timestamp is monotonic.
        SampleMeta meta;
        // Preserve original HOP fields for language adapters and diagnostics.
        std::map<std::string, std::pair<std::vector<uint8_t>, std::string>> hop_fields;
        std::vector<uint8_t> raw_identity;
        std::optional<HandSide> reported_side;
        std::optional<std::string> sensor_variant;
        std::map<std::string, std::vector<uint8_t>> version_triplets;
    };

    // Python classic_can.parse_factory_identity contract. No protocol I/O.
    [[nodiscard]] FactoryIdentity parse_factory_identity(std::string_view product_code,
                                                         std::initializer_list<std::string_view> expected_models,
                                                         IdentitySide expected_side);
    [[nodiscard]] FactoryIdentity parse_factory_identity(std::string_view product_code,
                                                         const std::vector<std::string_view> &expected_models,
                                                         IdentitySide expected_side);

    namespace identity_detail {
        std::string upper(std::string value);
        std::vector<std::string> split_product(std::string_view value);
        std::vector<std::string> split_hop_product(std::string_view value);
        std::optional<IdentitySide> parse_side(std::string_view value);
    }
}
