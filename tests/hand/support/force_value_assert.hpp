#pragma once

#include <cmath>
#include <initializer_list>
#include <optional>
#include <type_traits>
#include <vector>

#include <linkerbot/hand/api/readings.hpp>

namespace linkerbot::hand::force_test_support {
    inline double force_component(const ForceScalar &value) {
        return std::visit([](const auto number) { return static_cast<double>(number); }, value);
    }

    inline std::optional<double> force_scalar(const ForceValue &value) {
        return std::visit(
            [](const auto &number) -> std::optional<double> {
                using Value = std::decay_t<decltype(number)>;
                if constexpr (std::is_same_v<Value, int64_t> || std::is_same_v<Value, double>) {
                    return static_cast<double>(number);
                } else {
                    return std::nullopt;
                }
            },
            value);
    }

    inline bool force_values_equal(const std::optional<std::vector<ForceValue>> &actual,
                                   const std::vector<double> &expected) {
        if (!actual || actual->size() != expected.size()) {
            return false;
        }
        for (size_t index = 0; index < expected.size(); ++index) {
            const auto value = force_scalar(actual->at(index));
            if (!value || *value != expected[index]) {
                return false;
            }
        }
        return true;
    }

    inline bool force_values_equal(const std::optional<std::vector<ForceValue>> &actual,
                                   std::initializer_list<double> expected) {
        return force_values_equal(actual, std::vector<double>(expected));
    }

    inline bool force_points_equal(const std::optional<std::vector<ForceValue>> &actual,
                                   const std::vector<std::array<double, 3>> &expected) {
        if (!actual || actual->size() != expected.size()) {
            return false;
        }
        for (size_t index = 0; index < expected.size(); ++index) {
            const auto *point = std::get_if<std::array<ForceScalar, 3>>(&actual->at(index));
            if (!point) {
                return false;
            }
            for (size_t axis = 0; axis < 3; ++axis) {
                if (force_component(point->at(axis)) != expected[index][axis]) {
                    return false;
                }
            }
        }
        return true;
    }
} // namespace linkerbot::hand::force_test_support
