#pragma once

#include <chrono>
#include <linkerbot/hand/api/config.hpp>
#include <linkerbot/hand/runtime/device_runtime.hpp>

namespace linkerbot::hand::unified_detail {
    void verify_l30_peer(runtime::DeviceRuntime &device, const HandDeviceConfig &config,
                         runtime::Deadline execution_deadline);
}
