#pragma once

#include <linkerbot/hand/protocol/hop_sensors.hpp>
#include <linkerbot/hand/runtime/device_runtime.hpp>

namespace linkerbot::hand::detail {
    inline auto hop_sensor_generation(runtime::DeviceRuntime &runtime) {
        const auto health = runtime.runtime_health();
        return std::make_pair(health.physical_generation, health.device_generation);
    }

    template <typename Exchange>
    void discover_hop_sensors(runtime::DeviceRuntime &runtime, protocol::hop::SensorCache &cache, bool can_fd,
                              Exchange exchange) {
        const auto current = hop_sensor_generation(runtime);
        if (cache.generation == current) {
            return;
        }
        cache.generation.reset();
        protocol::hop::SensorDiscovery reader(can_fd, false);
        while (!reader.done()) {
            reader.offer(exchange(reader.request()));
        }
        if (hop_sensor_generation(runtime) != current) {
            throw ProtocolError("HOP connection changed during sensor discovery");
        }
        cache.metadata = reader.metadata();
        cache.generation = current;
    }

    // The caller holds one device operation until all five measurements are complete.
    template <typename Select, typename Read>
    o30::SensorData read_hop_sensors(runtime::DeviceRuntime &runtime, protocol::hop::SensorCache &cache, bool can_fd,
                                     Select select, Read read) {
        namespace hop = hand::protocol::hop;
        const auto current = hop_sensor_generation(runtime);
        const auto exchange = [&](const hop::SensorRequest &request) {
            return request.write ? select(request.finger) : read(request.mi, request.si, request.length);
        };

        try {
            discover_hop_sensors(runtime, cache, can_fd, exchange);
            hop::SensorRound::Sensors sensors;
            for (size_t i = 0; i < sensors.size(); ++i) {
                const auto &info = cache.metadata[i];
                if (info.flags & 1) {
                    throw ProtocolError("HOP sensor is in validity-mask mode, not measurement mode");
                }
                sensors[i] = {info.type, info.total_length};
            }
            hop::SensorRound reader(sensors, can_fd);
            if (reader.requests().empty()) {
                throw UnsupportedOperationError("HOP reports no available fingertip sensors");
            }
            o30::SensorData round;
            round.sensors.resize(sensors.size());
            size_t index = 0;
            // Keep verified metadata when no measurement can start. Once a
            // measurement touches the selector, invalidate it until completion.
            cache.generation.reset();
            for (const auto &request : reader.requests()) {
                reader.offer(index++, exchange(request));
                auto &reading = round.sensors[request.finger - 1];
                reading.timestamp = runtime.response_provenance().received_at;
                round.timestamp = reading.timestamp;
            }
            if (hop_sensor_generation(runtime) != current) {
                throw ProtocolError("HOP connection changed during sensor read");
            }
            for (size_t i = 0; i < sensors.size(); ++i) {
                auto &reading = round.sensors[i];
                reading.info = cache.metadata[i];
                reading.info.timestamp = reading.timestamp;
                reading.payload = reader.payloads()[i];
            }
            cache.generation = current;
            return round;
        } catch (const std::invalid_argument &error) {
            throw ProtocolError(error.what());
        }
    }

    // The low-level L6 and O6 backends share the sensor protocol, including
    // the selector ACK, even though their joint layouts differ.
    template <typename Read>
    o30::SensorData read_six_axis_sensors(runtime::DeviceRuntime &runtime, protocol::hop::SensorCache &cache,
                                          uint32_t id, bool can_fd, runtime::Deadline deadline, Read read) {
        using protocol::hop::Bytes;
        return read_hop_sensors(
            runtime, cache, can_fd,
            [&](uint8_t index) {
                return runtime.query<Bytes>(o6::hop::transaction(id, o6::hop::kMiSensorCommand, 0x6e, 1, {index}, false,
                                                                 "sensor_selection", can_fd),
                                            deadline);
            },
            [&](uint8_t mi, uint8_t si, uint8_t length) {
                if (can_fd && mi != o6::hop::kMiSensorCommand) {
                    return runtime.query<Bytes>(protocol::hop::range_transaction(id, mi, si, length, {}, false, true),
                                                deadline);
                }
                return read(mi, si, length);
            });
    }
} // namespace linkerbot::hand::detail
