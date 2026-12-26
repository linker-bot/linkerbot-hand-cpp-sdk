#pragma once

#include <linkerbot/hand/api/readings.hpp>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/runtime/device_runtime.hpp>

namespace linkerbot::hand::unified_detail {
    inline void complete_freshness(SampleMeta &meta, const TelemetryCapability *channel,
                                   std::chrono::steady_clock::time_point now) {
        meta.age.reset();
        if (meta.collected_at && now >= *meta.collected_at) {
            meta.age = now - *meta.collected_at;
        }
        meta.stale = !meta.valid || (meta.age && channel && channel->freshness_ms &&
                                     *meta.age > std::chrono::duration<double, std::milli>{*channel->freshness_ms});
    }
    inline SampleMeta object_metadata(const runtime::Sample &sample, const DeviceCapabilities &capabilities,
                                      TelemetrySemantic semantic) {
        SampleMeta result;
        result.valid = sample.valid;
        result.sequence = sample.sequence;
        result.connection_generation = sample.device_generation;
        result.collected_at = sample.received_at;
        result.delivery = sample.origin == protocol::Origin::command_feedback ? TelemetryDelivery::kCommandResponse
                                                                              : TelemetryDelivery::kQueryResponse;
        const auto *channel = capabilities.telemetry_channel(semantic);
        result.origin = channel && !channel->device_measured ? TelemetryValueOrigin::kDeviceConfigured
                                                             : TelemetryValueOrigin::kDeviceMeasured;
        complete_freshness(result, channel, runtime::Clock::now());
        return result;
    }
}
