#pragma once

#include <array>
#include <chrono>
#include <cstdint>

#include <linkerbot/hand/o30/joints.hpp>

namespace linkerbot::hand::o30 {

    // MI 0x00 length/enable fields, independent of the joint vector layout.
    struct JointMapping {
        uint8_t length = 0;
        uint8_t enabled = 0;
        std::chrono::steady_clock::time_point timestamp;
    };

} // namespace linkerbot::hand::o30
