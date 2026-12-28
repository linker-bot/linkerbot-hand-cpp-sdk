#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <string_view>
#include <vector>

#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/identity.hpp>
#include <linkerbot/hand/o30/version.hpp>
#include <linkerbot/hand/protocol/transaction.hpp>
#include <linkerbot/hand/runtime/device_runtime.hpp>

namespace linkerbot::hand::identity_probe {
    [[nodiscard]] std::optional<IdentitySide> verified_o30_side(const o30::ProductInfo &info);
    [[nodiscard]] DeviceIdentity six_axis_hop_identity(const std::vector<uint8_t> &blob, Model model, HandSide side,
                                                       uint32_t address);

    struct Target {
        Model model = Model::kUnknown;
        HandSide expected_side = HandSide::kUnknown;
        uint32_t request_id = 0;
        uint8_t host_id = 0;
    };

    // The first-stage classic discovery request. It accepts both indexed and
    // byte-offset C0 fragment markers and never constructs a model Manager.
    [[nodiscard]] protocol::TransactionPlan classic_product_plan(uint32_t arbitration_id);

    // Executes identity-only protocol transactions on an already-routed
    // runtime. It starts no polling and performs no writes or device commands.
    [[nodiscard]] DeviceIdentity probe(const std::shared_ptr<runtime::DeviceRuntime> &runtime, const Target &target,
                                       std::chrono::milliseconds timeout);
} // namespace linkerbot::hand::identity_probe
