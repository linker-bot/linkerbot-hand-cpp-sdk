#pragma once

#include <linkerbot/hand/protocol/modbus_registers.hpp>
#include <tuple>

namespace linkerbot::hand::modbus {
    inline std::vector<uint8_t> default_units() {
        std::vector<uint8_t> units{1, 39, 40};
        for (unsigned unit = 2; unit <= 247; ++unit) {
            if (unit != 39 && unit != 40) {
                units.push_back(static_cast<uint8_t>(unit));
            }
        }
        return units;
    }

    struct IdentityProbe {
        Model model;
        RegisterRequest request;
    };

    inline const std::vector<IdentityProbe> &identity_probes() {
        static const auto probes = [] {
            std::vector<IdentityProbe> result;
            for (const auto &rule : identity_probe::model_rules()) {
                if (rule.modbus) {
                    result.push_back({rule.model, identity_request(profile(model_spelling(rule.model)))});
                }
            }
            std::sort(result.begin(), result.end(), [](const auto &a, const auto &b) {
                return std::tie(a.request.address, a.request.count, a.model) <
                       std::tie(b.request.address, b.request.count, b.model);
            });
            return result;
        }();
        return probes;
    }

    // An empty read represents a silent unit or a valid Modbus exception.
    // Finish all competing profiles before publishing an identity.
    struct DiscoveryMatch {
        Model model;
        RegisterIdentity identity;
    };

    inline DeviceIdentity device_identity(Model model, uint8_t unit, const RegisterIdentity &value,
                                          HandSide fallback = HandSide::kUnknown) {
        DeviceIdentity result;
        result.model = model;
        result.side = value.side ? (*value.side == IdentitySide::kLeft ? HandSide::kLeft : HandSide::kRight) : fallback;
        result.address = unit;
        result.raw_identity.assign(value.raw.begin(), value.raw.end());
        result.serial_number = value.serial;
        result.product_code = value.product;
        if (!value.pcb.text.empty()) {
            result.hardware_version = value.pcb.text;
        }
        if (!value.firmware.text.empty()) {
            result.firmware_version = value.firmware.text;
        }
        if (!value.mechanical.text.empty()) {
            result.mechanical_version = value.mechanical.text;
        }
        std::string fingerprint;
        for (const auto &block : value.fingerprint) {
            for (const auto word : block) {
                constexpr char hex[] = "0123456789abcdef";
                for (const auto shift : {12, 8, 4, 0}) {
                    fingerprint += hex[(word >> shift) & 15];
                }
            }
        }
        if (!fingerprint.empty()) {
            result.device_uid = std::move(fingerprint);
        }
        result.timestamp = std::chrono::steady_clock::now();
        return result;
    }

    template <typename Read, typename Continue, typename Emit>
    void discover(const std::vector<uint8_t> &units, Read read, Continue keep_going, Emit emit) {
        std::array<bool, 248> used{};
        for (const auto unit : units) {
            if (unit == 0 || unit >= used.size() || used[unit]) {
                throw std::invalid_argument("RS485 unit IDs must be unique and within 1..247");
            }
            used[unit] = true;
        }
        for (const auto unit : units) {
            std::vector<DiscoveryMatch> matches;
            for (const auto &[model, request] : identity_probes()) {
                if (!keep_going()) {
                    return;
                }
                if (auto registers = read(unit, request)) {
                    if (auto identity = decode_identity(model_spelling(model), *registers)) {
                        matches.push_back({model, std::move(*identity)});
                    }
                }
            }
            if (!keep_going()) {
                return;
            }
            if (!matches.empty()) {
                emit(unit, std::move(matches));
            }
        }
    }
} // namespace linkerbot::hand::modbus
