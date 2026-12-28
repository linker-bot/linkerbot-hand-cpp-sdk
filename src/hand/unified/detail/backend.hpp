#pragma once

#include "command_delivery.hpp"
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <variant>
#include <vector>

#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/runtime/device_runtime.hpp>

namespace linkerbot::hand::unified_detail {
    class PythonHealthMetrics;
    struct CommandRequest {
        CommandSemantic semantic = CommandSemantic::kAngles;
        std::vector<double> raw_values;
        std::chrono::milliseconds timeout{100};
        AckExpectation ack_expectation = AckExpectation::kNone;
        std::function<bool()> generation_valid;
        std::optional<std::chrono::steady_clock::time_point> deadline;
        std::optional<CommandHandle> completion;
        std::function<void(uint64_t, std::chrono::steady_clock::time_point)> dispatched;
        std::function<void()> acknowledged;
        runtime::CancellationToken cancellation;
        std::optional<DeviceOperation> operation;
        std::shared_ptr<CommandDelivery> delivery;
        std::function<std::shared_ptr<void>(runtime::CancellationToken)> prepare_execution;
        std::shared_ptr<void> execution_lease;
    };

    using TelemetrySample = HandEventPayload;

    class DeviceBackend {
    public:
        virtual ~DeviceBackend() = default;
        using AngleReady = std::function<std::optional<runtime::Deadline>()>;
        using RunAngle = std::function<bool(const std::shared_ptr<void> &)>;
        virtual void set_angle_dispatch(AngleReady, RunAngle) {}
        virtual void stop_admission() {}
        virtual void resume_admission() {}
        virtual DeviceCapabilities observed_capabilities(DeviceCapabilities value) const { return value; }
        virtual HandSnapshot filtered_snapshot(Model model, HandSide side, const DeviceCapabilities &caps,
                                               bool include_feedback) const {
            (void)include_feedback;
            return snapshot(model, side, caps);
        }
        virtual bool cache_unchanged(uint64_t, uint64_t) const { return false; }
        virtual void wait_publication(uint64_t sequence, runtime::Deadline deadline, bool include_feedback,
                                      const std::function<bool()> &generation_valid = {}) const {
            (void)sequence;
            (void)deadline;
            (void)include_feedback;
            (void)generation_valid;
        }
        virtual void finish_initialization() {}
        virtual std::vector<o30::SensorInfo> read_sensor_info(std::chrono::milliseconds) {
            throw UnsupportedOperationError("separate sensor metadata is not supported by this protocol");
        }
        virtual void write_can_configuration(uint8_t, const std::vector<uint8_t> &, runtime::Deadline, bool &) {
            throw UnsupportedOperationError("direct CAN configuration writes are unsupported");
        }
        virtual void set_python_health(const std::shared_ptr<PythonHealthMetrics> &) {}
        virtual void set_python_capabilities(const DeviceCapabilities &) {}

        [[nodiscard]] virtual CommandHandle submit(const CommandRequest &request) = 0;
        [[nodiscard]] virtual TelemetrySample read(TelemetrySemantic semantic, std::chrono::milliseconds timeout) = 0;
        [[nodiscard]] virtual CommandHandle operate(DeviceOperation operation, std::chrono::milliseconds timeout) = 0;
        [[nodiscard]] virtual HandSnapshot snapshot(Model model, HandSide side,
                                                    const DeviceCapabilities &capabilities) const = 0;
        [[nodiscard]] virtual HandHealth health() const = 0;
        // Monitoring must not construct full telemetry/latency reports.
        [[nodiscard]] virtual bool disconnected() const = 0;
        [[nodiscard]] virtual bool a30_mapping_verified() const { return false; }
        // Read completion needs only the epoch, not a full diagnostic snapshot.
        [[nodiscard]] virtual uint64_t connection_generation() const { return health().connection_generation; }
        [[nodiscard]] virtual DeviceIdentity verify_identity(HandSide side, std::chrono::milliseconds timeout) = 0;
        using IdentityMismatchObserver = std::function<bool(const IdentityMismatchError &)>;
        [[nodiscard]] virtual DeviceIdentity refresh_identity(HandSide side, std::chrono::milliseconds timeout,
                                                              IdentityMismatchObserver) {
            return verify_identity(side, timeout);
        }
        virtual TelemetrySample initialize_read(TelemetrySemantic semantic, std::chrono::milliseconds timeout) {
            return read(semantic, timeout);
        }
        virtual DeviceIdentity initialize_identity(HandSide side, std::chrono::milliseconds timeout) {
            return verify_identity(side, timeout);
        }
        virtual void start_polling(const PollingPlan &plan) = 0;
        virtual void stop_polling() = 0;
        virtual void recover(runtime::Deadline deadline, runtime::CancellationToken cancellation) = 0;
        virtual void set_execution_deadline(runtime::Deadline deadline) = 0;
        virtual void drain_sends(runtime::Deadline deadline) = 0;
        virtual std::shared_ptr<void> prepare_command(runtime::CancellationToken cancellation,
                                                      const std::function<bool()> &valid) = 0;
        virtual void wait_quiet(std::chrono::milliseconds quiet, runtime::Deadline deadline,
                                const std::function<bool()> &cancelled, runtime::CancellationToken cancellation) = 0;
        virtual void close() = 0;
        virtual void cancel_commands() = 0;
        virtual void assert_external_lifecycle() const = 0;
        [[nodiscard]] virtual HopCanConfiguration read_can_configuration(runtime::Deadline) {
            throw UnsupportedOperationError("CAN configuration is not supported by this device");
        }
        [[nodiscard]] virtual HopCanModeSwitchResult set_can_interface_mode(HopCanInterfaceMode, bool,
                                                                            runtime::Deadline, bool &) {
            throw UnsupportedOperationError("CAN configuration is not supported by this device");
        }
    };

    [[nodiscard]] std::unique_ptr<DeviceBackend>
    make_backend(const HandDeviceConfig &config, const HandDevice::TransportFactory &transport_factory,
                 const std::shared_ptr<transport::Session> &shared_session);
    [[nodiscard]] std::unique_ptr<DeviceBackend> make_modbus_backend(const HandDeviceConfig &config);
    std::unique_ptr<DeviceBackend> make_backend_with_python_health(const HandDeviceConfig &,
                                                                   const HandDevice::TransportFactory &,
                                                                   const std::shared_ptr<transport::Session> &,
                                                                   const std::shared_ptr<PythonHealthMetrics> &);
} // namespace linkerbot::hand::unified_detail
