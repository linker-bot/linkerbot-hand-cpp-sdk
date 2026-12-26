#pragma once

#include <atomic>

#include "model_adapters.hpp"
#include <linkerbot/hand/a30/protocol.hpp>
#include <linkerbot/hand/l30_z/protocol.hpp>
#include <linkerbot/hand/protocol/hop_sensors.hpp>

namespace linkerbot::hand::unified_detail {
    // HandDevice owns lifecycle, scheduling and delivery. These wire
    // profiles need no additional managers, dispatcher, queue or worker.
    class ObjectDevice {
    public:
        ObjectDevice(std::shared_ptr<transport::Session> session, const HandDeviceConfig &config);
        ~ObjectDevice();
        const std::shared_ptr<runtime::DeviceRuntime> &runtime() const { return core_; }
        HandHealth health() const;
        bool is_o30() const { return v25(); }
        bool a30_mapping_verified() const;
        void recover() { core_->recover(); }
        void stop_polling() { core_->stop_polling(); }
        void stop() { core_->close(); }
        HandSnapshot get_snapshot() const;
        DeviceIdentity identify(runtime::Deadline deadline);
        std::vector<o30::SensorInfo> sensor_info(runtime::Deadline deadline);
        void write_can_configuration(uint8_t si, const std::vector<uint8_t> &, runtime::Deadline deadline);
        TelemetrySample read(TelemetrySemantic semantic, runtime::Deadline deadline);
        CommandOutcome write(const CommandRequest &request);
        CommandOutcome operate(DeviceOperation operation, runtime::Deadline deadline,
                               const std::vector<double> &raw = {});

    private:
        using Bytes = std::vector<uint8_t>;
        bool six() const { return six_axis_; }
        template <typename S>
        std::vector<double> transfer_six(const protocol::hop::SixObject<S> &object, runtime::Deadline deadline,
                                         const Bytes &values = {});
        bool v25() const { return caps_.model == Model::kO30; }
        bool torque() const { return caps_.model == Model::kL30; }
        Bytes exchange(uint8_t command, runtime::Deadline deadline, const Bytes &values = {});
        Bytes transfer(uint8_t mi, size_t offset, size_t length, bool configured, runtime::Deadline deadline,
                       const Bytes &values = {}, bool batch_fd = false);
        ForceSample force(runtime::Deadline deadline);
        void publish(TelemetrySemantic semantic, std::vector<double> values, bool command = false);
        void project(HandSnapshot &snapshot, TelemetrySemantic semantic, const runtime::Sample &sample) const;
        const DeviceCapabilities caps_;
        const uint32_t address_;
        const bool six_axis_, legacy_hop_ack_, brs_, batch_tactile_;
        std::shared_ptr<runtime::DeviceRuntime> core_;
        l30_z::protocol::Counters counters_;
        protocol::hop::SensorCache sensor_cache_;
        bool o30_fault_write_verified_ = false; // Protected by the same Operation as identity and writes.
        std::atomic<uint64_t> mapping_generation_{0};
        // Only used under a DeviceRuntime::Operation.
        std::optional<DeviceIdentity> mapping_identity_;
    };

    CommandOutcome submit_command(ObjectDevice &, const CommandRequest &);
    TelemetrySample read_telemetry(ObjectDevice &, TelemetrySemantic, std::chrono::milliseconds);
    CommandOutcome operate_device(ObjectDevice &, DeviceOperation, std::chrono::milliseconds);
    DeviceIdentity read_identity(ObjectDevice &, HandSide, std::chrono::milliseconds);
    void start_device_polling(ObjectDevice &, const PollingPlan &);
} // namespace linkerbot::hand::unified_detail
