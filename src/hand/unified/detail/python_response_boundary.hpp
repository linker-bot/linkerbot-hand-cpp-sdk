#pragma once

#include <linkerbot/hand/runtime/transaction_window.hpp>
#include <linkerbot/transport/session.hpp>

namespace linkerbot::hand::unified_detail {
    inline bool python_response_after_claim(const transport::RoutedMessage &input, const transport::SendResult &send) {
        return runtime::ResponseWindow<transport::Deadline>::after_claim(
            input.received_at, input.received_order ? std::optional{input.received_order} : std::nullopt,
            send.claimed_at, send.claimed_order);
    }
}
