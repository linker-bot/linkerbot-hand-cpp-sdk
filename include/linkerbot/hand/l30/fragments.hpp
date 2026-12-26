#pragma once

#include <array>
#include <optional>
#include <vector>

#include <linkerbot/hand/l30/protocol.hpp>

namespace linkerbot::hand::l30::protocol {
    // Native transactions may receive either fragment first. Do not retain
    // DLC padding, or count a duplicate as the second part.
    class TactileFragments {
    public:
        std::optional<std::array<uint8_t, kTactileDataLength>> offer(std::vector<uint8_t> frame) {
            if (frame.size() < kResponseDataOffset ||
                (frame[1] != kTactileFirstTransaction && frame[1] != kTactileSecondTransaction)) {
                throw std::invalid_argument("invalid L30 tactile header");
            }
            const auto sequence = frame[1] - kTactileFirstTransaction;
            const auto length = sequence == 0 ? kTactileFirstLength : kTactileSecondLength;
            if (frame[0] != length || frame[2] != kStatusOk || frame.size() < kResponseDataOffset + length) {
                throw std::invalid_argument("invalid L30 tactile fragment");
            }
            frame.resize(kResponseDataOffset + length);
            auto &part = parts_[sequence];
            if (!part.empty() && part != frame) {
                throw std::invalid_argument("L30 tactile fragment conflicts with a duplicate");
            }
            part.swap(frame);
            if (parts_[0].empty() || parts_[1].empty()) {
                return std::nullopt;
            }
            return assemble_tactile_payload(parts_[0], parts_[1]);
        }

    private:
        std::array<std::vector<uint8_t>, 2> parts_;
    };
} // namespace linkerbot::hand::l30::protocol
