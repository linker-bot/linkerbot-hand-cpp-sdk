#include "linkerbot/hand/l30/control_manager.hpp"
#include <linkerbot/hand/errors.hpp>
#include <stdexcept>

namespace linkerbot::hand::l30 {

    namespace {
        void send_control_write(Client &client, const protocol::ControlStep &step,
                                std::chrono::milliseconds timeout_ms) {
            if (timeout_ms.count() <= 0) {
                throw ValidationError("timeout_ms must be positive");
            }
            const auto response =
                client.request_ack(step.parent, step.subcommand, step.payload, step.wire_bytes, timeout_ms);
            protocol::check_response_status(response.data(), response.size());
        }
    } // namespace

    ControlManager::ControlManager(Client &client) : client_(&client) {}

    void ControlManager::enable(std::chrono::milliseconds timeout_ms) {
        const auto call = client_->enter();
        send_control_write(*client_, protocol::control_sequence("enable").front(), timeout_ms);
    }

    void ControlManager::disable(std::chrono::milliseconds timeout_ms) {
        const auto call = client_->enter();
        send_control_write(*client_, protocol::control_sequence("disable").front(), timeout_ms);
    }

    void ControlManager::calibrate(std::chrono::milliseconds timeout_ms) {
        auto operation = client_->operation(timeout_ms);
        for (const auto &step : protocol::control_sequence("calibrate")) {
            send_control_write(*client_, step, operation.remaining());
        }
    }
} // namespace linkerbot::hand::l30
