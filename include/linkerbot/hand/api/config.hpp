#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <linkerbot/hand/capabilities.hpp>

namespace linkerbot::modbus {
    class RtuSession;
}

namespace linkerbot::hand {
    // Auto uses the shared SDK policy. kNative keeps the original L6 HOP halfword layout.
    enum class RuntimeBehavior : uint8_t { kNative, kPython, kAuto };

    enum class L30Protocol : uint8_t { kLegacy, kTorque };
    enum class L6Protocol : uint8_t { kClassic, kHopV004, kHopV004Can };
    enum class O6Protocol : uint8_t { kClassic, kHopV004, kHopV004Can, kAuto };

    struct HandRS485Config {
        uint32_t baudrate = 115200;
        std::optional<std::pair<unsigned, unsigned>> matrix_size;
        // Optional injection for an already-open shared bus.
        std::shared_ptr<linkerbot::modbus::RtuSession> session;
        uint8_t data_bits = 8;
        char parity = 'N';
        uint8_t stop_bits = 1;
        // nullopt lets the adapter drive TX/RX. Otherwise use kernel RTS.
        std::optional<bool> rts_high_during_send;
        std::optional<std::chrono::nanoseconds> inter_frame, late_response_guard, acquire_timeout, send_timeout;
    };
    // Runtime-only policies that may be supplied independently of a physical
    // endpoint. Discovery owns model, side, interface and address selection;
    // callers own these execution policies.
    struct HandRuntimeConfig {
        // L30 can optionally enable device-side reports while opening. The
        // unified facade leaves them disabled by default and uses host polling.
        bool auto_start_periodic_reports = false;

        std::chrono::milliseconds polling_interval{100};
        std::optional<std::filesystem::path> angle_mapping_path;

        std::chrono::milliseconds command_timeout{100};
        std::chrono::milliseconds identity_timeout{200};
        std::chrono::milliseconds transaction_timeout{100};
        std::chrono::milliseconds shutdown_timeout{2000};

        // Maximum setter batch start rate; FIFO capacity counts pending items
        // only. Four latest slots and one executing setter are additional.
        double command_rate_hz = 250.0;
        size_t discrete_queue_capacity = 16;

        uint32_t recovery_attempts = 3;
        std::chrono::milliseconds recovery_backoff{200};
        bool empty_polling_plan_disables = false;
        RuntimeBehavior runtime_behavior = RuntimeBehavior::kAuto;
        size_t read_waiter_capacity = 256;
        // Python profile only: nullopt uses the protocol's response window.
        std::optional<std::chrono::milliseconds> response_timeout;
        std::chrono::milliseconds recovery_timeout{5000};
        std::chrono::milliseconds recovery_quiet{200};
        // Python policy only: nullopt selects 256 routed receive frames per device.
        // Native constructors retain their existing 512-frame default.
        std::optional<size_t> route_queue_capacity;
        bool o30_tactile_batch_reads = true;
        bool auto_reconnect = false;
        std::chrono::milliseconds reconnect_initial_delay{100}, reconnect_max_delay{2000};
    };

    // Fully resolved input consumed by HandDevice. Direct construction fills
    // both endpoint and runtime fields; discovery combines its confirmed
    // endpoint with a caller-provided HandRuntimeConfig.
    struct HandDeviceConfig {
        Model model = Model::kUnknown;
        HandSide side = HandSide::kUnknown;
        std::string interface_name = "can0";

        // Classic CAN models derive their fixed arbitration ID from side. If
        // supplied there, address must match that derived ID. For L30 this is
        // the node ID; for O30 it is the HOP request ID.
        std::optional<uint32_t> address;

        // L30 host ID. It is rejected for every other model.
        std::optional<uint32_t> host_address;

        // L30 can optionally enable device-side reports while opening. The
        // unified facade leaves them disabled by default and uses host polling.
        bool auto_start_periodic_reports = false;

        std::chrono::milliseconds polling_interval{100};
        std::optional<std::filesystem::path> angle_mapping_path;

        // Native policy: total setter budget from admission, including queueing,
        // sending and any required ACK. The Python policy uses response_timeout
        // or protocol windows instead. Handle wait timeouts remain independent.
        std::chrono::milliseconds command_timeout{100};

        // Response budget per identity exchange with the SDK policy; total
        // identity budget with the legacy native policy.
        std::chrono::milliseconds identity_timeout{200};

        // Bounds each active baseline telemetry read performed before the
        // device becomes ready after open() or recover().
        std::chrono::milliseconds transaction_timeout{100};

        // Total wait budget for close(). The legacy native policy also uses
        // this for recover(); the SDK policy uses recovery_timeout.
        std::chrono::milliseconds shutdown_timeout{2000};

        // recover() makes at most this many complete backend recovery,
        // identity and baseline attempts. Identity mismatches are terminal.
        // Negative backoff values are rejected; retries are never unbounded.
        // Maximum setter batch start rate; FIFO capacity counts pending items
        // only. Four latest slots and one executing setter are additional.
        double command_rate_hz = 250.0;
        size_t discrete_queue_capacity = 16;

        uint32_t recovery_attempts = 3;
        std::chrono::milliseconds recovery_backoff{200};
        // For HOP, the SDK policy uses MI 0x01 bytes. Explicit kNative
        // preserves MI 0x20 halfwords for firmware that uses that object.
        L6Protocol l6_protocol = L6Protocol::kClassic;
        // Auto selects legacy CAN for O6 and HOP CAN FD for O6B; discovery
        // records the observed wire mode. Explicit legacy is invalid for O6B.
        O6Protocol o6_protocol = O6Protocol::kAuto;
        bool empty_polling_plan_disables = false;
        RuntimeBehavior runtime_behavior = RuntimeBehavior::kAuto;
        size_t read_waiter_capacity = 256;
        // Python profile only: nullopt uses the protocol's response window.
        std::optional<std::chrono::milliseconds> response_timeout;
        std::chrono::milliseconds recovery_timeout{5000};
        std::chrono::milliseconds recovery_quiet{200};
        // Python policy only: nullopt selects 256 routed receive frames per device.
        // Native constructors retain their existing 512-frame default.
        std::optional<size_t> route_queue_capacity;
        // Explicit selection: the two revisions have incompatible frames.
        L30Protocol l30_protocol = L30Protocol::kLegacy;
        bool a30_classic_can = false;
        bool o30_classic_can = false;
        // Host-side FD framing only. Does not change the device configuration.
        bool hop_brs = false;
        // Read known O30 FD sensor pages in one request with fragmented replies.
        bool o30_tactile_batch_reads = true;
        bool auto_reconnect = false;
        std::chrono::milliseconds reconnect_initial_delay{100}, reconnect_max_delay{2000};
        // RS485 uses interface_name as the serial port and address as the
        // Modbus unit (default 1). Unset retains CAN auto selection.
        std::optional<HandRS485Config> rs485;
    };

    // Shared configuration for discovery and direct connections; no I/O.
    [[nodiscard]] HandDeviceConfig endpoint_config(std::string_view model, HandSide side, std::string_view protocol,
                                                   std::string channel, TransportKind wire,
                                                   std::optional<uint32_t> address = {});
} // namespace linkerbot::hand
