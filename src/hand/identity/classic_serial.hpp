#pragma once
#include <algorithm>
#include <array>
#include <linkerbot/hand/capabilities.hpp>
#include <linkerbot/hand/protocol/classic_identity.hpp>
#include <linkerbot/hand/protocol/transaction.hpp>
#include <optional>
#include <string>

namespace linkerbot::hand::identity_probe {
    inline std::function<protocol::Progress(const can::Message &)> classic_serial(uint32_t id, Model model) {
        return [id, reader = protocol::classic::IdentityCollector(model == Model::kL6, model == Model::kL20Lite)](
                   const can::Message &message) mutable {
            if (message.id != id || message.is_extended || message.is_fd || message.is_brs || message.dlc == 0 ||
                message.data[0] != l6::kSerialOpcode) {
                return protocol::Progress::unmatched();
            }
            try {
                reader.offer(message.data.data(), message.dlc);
            } catch (const std::invalid_argument &error) {
                throw ProtocolError(error.what());
            }
            if (!reader.product_complete()) {
                return protocol::Progress::pending();
            }
            auto code = reader.product();
            if (code.empty() ||
                std::any_of(code.begin(), code.end(), [](unsigned char value) { return value > 127; })) {
                throw ProtocolError("factory product code must be nonempty ASCII");
            }
            // Progress owns the moved string through std::any; the analyzer
            // does not model the type-erased owner's eventual destruction.
            // NOLINTNEXTLINE(clang-analyzer-cplusplus.NewDeleteLeaks)
            return protocol::Progress::complete(std::move(code));
        };
    }
}
