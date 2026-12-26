#pragma once

#include <linkerbot/hand/api/config.hpp>

namespace linkerbot::hand::unified_detail {
    // Discovery and direct access must arbitrate the same physical RS485 line.
    [[nodiscard]] std::shared_ptr<linkerbot::modbus::RtuSession> session_for(const HandDeviceConfig &config);
} // namespace linkerbot::hand::unified_detail
