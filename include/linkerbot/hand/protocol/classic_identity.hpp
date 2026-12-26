#pragma once
#include <algorithm>
#include <array>
#include <linkerbot/hand/l6/frame.hpp>
#include <optional>
#include <stdexcept>
#include <string>

namespace linkerbot::hand::protocol::classic {
    struct SerialConflict : std::invalid_argument {
        using std::invalid_argument::invalid_argument;
    };

    // Collect one C0/C1/C2/C4 reply set. The caller owns routing and the
    // dispatch/response window; no state is shared between transactions.
    class IdentityCollector {
    public:
        using Version = std::array<uint8_t, 3>;
        static constexpr std::array<uint8_t, 3> opcodes{l6::kPcbVersionOpcode, l6::kFirmwareVersionOpcode,
                                                        l6::kMechanicalVersionOpcode};

        IdentityCollector(bool l6_pcb, bool short_code) : l6_pcb_(l6_pcb), short_code_(short_code) {}

        std::array<std::string, 4> requests() const { return {"\xc0", l6_pcb_ ? "\xc1\x01" : "\xc1", "\xc2", "\xc4"}; }
        bool offer(const uint8_t *data, size_t size) {
            if (!size) {
                return false;
            }
            if (*data == l6::kSerialOpcode) {
                serial(data, size);
                return true;
            }
            const auto found = std::find(opcodes.begin(), opcodes.end(), *data);
            if (found == opcodes.end()) {
                return false;
            }
            const bool pcb = *data == l6::kPcbVersionOpcode && l6_pcb_;
            if (pcb && (size != 5 || data[1] != 1)) {
                throw std::invalid_argument("L6 PCB version response has an invalid format");
            }
            if (!pcb && size != 4) {
                throw std::invalid_argument("version response must contain four bytes");
            }
            const Version value{data[size - 3], data[size - 2], data[size - 1]};
            auto &old = versions_[found - opcodes.begin()];
            if (old && *old != value) {
                throw std::invalid_argument("version response conflicts with a duplicate");
            }
            old = value;
            return true;
        }

        const auto &version(uint8_t opcode) const {
            const auto found = std::find(opcodes.begin(), opcodes.end(), opcode);
            if (found != opcodes.end()) {
                const auto &value = versions_[found - opcodes.begin()];
                if (value) {
                    return *value;
                }
            }
            throw std::invalid_argument("version response is missing");
        }
        bool complete() const {
            return product_ &&
                   std::all_of(versions_.begin(), versions_.end(), [](const auto &v) { return v.has_value(); });
        }
        bool product_complete() const { return product_.has_value(); }
        const std::string &product() const {
            if (!product_) {
                throw std::invalid_argument("serial response is incomplete");
            }
            return *product_;
        }

    private:
        void serial(const uint8_t *data, size_t size) {
            if (size < 3 || size > 8) {
                throw std::invalid_argument("serial response must include marker and 1..6 bytes");
            }
            const auto marker = data[1];
            const size_t slot = marker < 4 ? marker : marker <= 18 && marker % 6 == 0 ? marker / 6 : 4;
            if (slot == 4) {
                throw std::invalid_argument("serial fragment marker is outside the supported range; factory codes "
                                            "longer than 24 bytes are not supported");
            }
            const std::string payload(data + 2, data + size);
            if (fragments[slot] && *fragments[slot] != payload) {
                throw SerialConflict("serial fragment conflicts with a duplicate");
            }
            fragments[slot] = payload;
            if (payload.size() < 6 || payload.find('\0') != std::string::npos) {
                terminal = terminal ? std::min(*terminal, slot) : slot;
            }
            bool complete =
                std::all_of(fragments.begin(), fragments.end(), [](const auto &part) { return part.has_value(); });
            if (!complete && terminal) {
                complete = true;
                for (size_t i = 0; i < fragments.size(); ++i) {
                    if (fragments[i].has_value() != (i <= *terminal)) {
                        complete = false;
                    }
                }
            }
            std::string code;
            for (const auto &fragment : fragments) {
                if (fragment) {
                    code += *fragment;
                }
            }
            while (!code.empty() && code.back() == '\0') {
                code.pop_back();
            }
            if (!complete && fragments[0] && fragments[1] && fragments[2] && !fragments[3]) {
                const auto fields = static_cast<size_t>(std::count(code.begin(), code.end(), '-')) + 1;
                bool nonempty =
                    !code.empty() && code.front() != '-' && code.back() != '-' && code.find("--") == std::string::npos;
                if (l6_pcb_) {
                    size_t begin = 0;
                    while (nonempty && begin < code.size()) {
                        const auto end = code.find('-', begin);
                        const auto field = code.substr(begin, end == std::string::npos ? end : end - begin);
                        nonempty = field.find_first_not_of(" \t\r\n") != std::string::npos;
                        begin = end == std::string::npos ? code.size() : end + 1;
                    }
                    complete = (fields == 6 || fields == 7) && nonempty;
                } else if (short_code_) {
                    complete = code.size() == 18 && fields == 7 && nonempty && code[code.size() - 2] == '-';
                }
            }
            if (complete) {
                product_ = std::move(code);
            } else {
                product_.reset();
            }
        }
        bool l6_pcb_, short_code_;
        std::array<std::optional<Version>, 3> versions_{};
        std::array<std::optional<std::string>, 4> fragments{};
        std::optional<size_t> terminal;
        std::optional<std::string> product_;
    };
}
