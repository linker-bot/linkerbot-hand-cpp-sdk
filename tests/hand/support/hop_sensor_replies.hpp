#pragma once

#include <algorithm>
#include <cstddef>
#include <linkerbot/can/transport.hpp>
#include <vector>

namespace test_support {
    // Both six-axis fixtures use the same sensor pages. A long FD read has
    // one request but a separate SI and EDL on every response fragment.
    template <class Firmware>
    std::vector<linkerbot::can::Message> hop_sensor_replies(Firmware &firmware,
                                                            const linkerbot::can::Message &request) {
        const size_t si = request.data[1], length = request.data[2];
        if (request.dlc != 3 || !length || si + length > 255 || (!request.is_fd && length > 5)) {
            return {};
        }
        const auto &data = firmware.sensors.at(firmware.selected - 1).data;
        const size_t start = (request.data[0] - 0x32) * 255 + si;
        if (start + length > data.size()) {
            return {};
        }
        std::vector<linkerbot::can::Message> replies;
        for (size_t offset = 0; offset < length; offset += 61) {
            auto header = request;
            header.data[1] = static_cast<uint8_t>(si + offset);
            const auto first = data.begin() + static_cast<std::ptrdiff_t>(start + offset);
            const auto count = std::min<size_t>(61, length - offset);
            replies.push_back(firmware.response(header, {first, first + static_cast<std::ptrdiff_t>(count)}));
        }
        return replies;
    }
}
