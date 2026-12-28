#include <linkerbot/hand/identity.hpp>

#include <algorithm>

namespace linkerbot::hand {
    namespace {
        constexpr std::string_view kWhitespace = " \t\r\n\v\f";

        std::string trim(std::string_view value) {
            const auto zero = value.find('\0');
            value = value.substr(0, zero);
            for (const auto c : value) {
                if (static_cast<unsigned char>(c) > 0x7F) {
                    throw IdentityProtocolError("identity is not ASCII");
                }
            }
            const auto first = value.find_first_not_of(kWhitespace);
            if (first == std::string_view::npos) {
                return {};
            }
            return std::string(value.substr(first, value.find_last_not_of(kWhitespace) - first + 1));
        }
    }

    namespace identity_detail {
        std::string upper(std::string value) {
            for (auto &c : value) {
                if (c >= 'a' && c <= 'z') {
                    c = static_cast<char>(c - 'a' + 'A');
                }
            }
            return value;
        }

        std::vector<std::string> split_product(std::string_view value) {
            const auto text = trim(value);
            std::vector<std::string> parts;
            size_t start = 0;
            for (;;) {
                const auto end = text.find('-', start);
                parts.push_back(trim(std::string_view(text).substr(start, end - start)));
                if (end == std::string::npos) {
                    return parts;
                }
                start = end + 1;
            }
        }

        std::vector<std::string> split_hop_product(std::string_view value) {
            auto parts = split_product(value);
            // HOP may separate the version with a space ("LHO6B 01.4-00P6-R")
            // or append a variant to the model ("A30_Ind.-01.4-001-R").
            const std::string_view head = parts.front();
            const auto space = head.find_first_of(kWhitespace);
            if (space != std::string_view::npos) {
                const std::string version(head.substr(head.find_first_not_of(kWhitespace, space)));
                parts.front().resize(space);
                parts.insert(parts.begin() + 1, version);
            }
            const auto suffix = parts.front().find('_');
            if (suffix != std::string::npos) {
                parts.front().resize(suffix);
            }
            return parts;
        }

        std::optional<IdentitySide> parse_side(std::string_view value) {
            const auto side = upper(trim(value));
            if (side.empty()) {
                return {};
            }
            if (side == "L" || side == "LEFT") {
                return IdentitySide::kLeft;
            }
            if (side == "R" || side == "RIGHT") {
                return IdentitySide::kRight;
            }
            throw IdentityProtocolError("identity has unknown side: " + side);
        }
    }

    namespace {
        template <typename ExpectedModels>
        FactoryIdentity parse_factory_identity_impl(std::string_view product_code,
                                                    const ExpectedModels &expected_models, IdentitySide expected_side) {
            const auto parts = identity_detail::split_product(product_code);
            if (parts.size() < 4 ||
                std::any_of(parts.begin(), parts.begin() + 4, [](const auto &s) { return s.empty(); })) {
                throw IdentityProtocolError("factory product code is incomplete");
            }
            const auto model = identity_detail::upper(parts[0]);
            if (std::none_of(expected_models.begin(), expected_models.end(),
                             [&](auto expected) { return model == identity_detail::upper(std::string(expected)); })) {
                std::string message = "expected factory model ";
                bool first = true;
                for (auto expected : expected_models) {
                    if (!first) {
                        message += " or ";
                    }
                    first = false;
                    message += expected;
                }
                throw IdentityMismatchError(message + ", got " + parts[0]);
            }
            const auto label = identity_detail::upper(parts[3]);
            if (label != "L" && label != "R") {
                throw IdentityProtocolError("factory product code has an unknown side");
            }
            const auto side = label == "L" ? IdentitySide::kLeft : IdentitySide::kRight;
            if (side != expected_side) {
                throw IdentityMismatchError("factory product code side does not match the configured endpoint");
            }
            const auto field = [&](size_t index, bool uppercase) -> std::optional<std::string> {
                if (index >= parts.size() || parts[index].empty()) {
                    return std::nullopt;
                }
                return uppercase ? identity_detail::upper(parts[index]) : parts[index];
            };
            return {trim(product_code), parts[0],       parts[2],        side,
                    parts[1],           field(4, true), field(5, false), field(6, true)};
        }
    }

    FactoryIdentity parse_factory_identity(std::string_view product_code,
                                           std::initializer_list<std::string_view> expected_models,
                                           IdentitySide expected_side) {
        return parse_factory_identity_impl(product_code, expected_models, expected_side);
    }

    FactoryIdentity parse_factory_identity(std::string_view product_code,
                                           const std::vector<std::string_view> &expected_models,
                                           IdentitySide expected_side) {
        return parse_factory_identity_impl(product_code, expected_models, expected_side);
    }
}
