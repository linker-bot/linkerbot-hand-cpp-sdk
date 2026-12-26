#pragma once

#include <linkerbot/hand/protocol/modbus_registers.hpp>
#include <linkerbot/modbus/rtu.hpp>

#include <functional>
#include <mutex>

namespace linkerbot::hand::modbus {
    // One endpoint per (RTU session, unit ID). Link linkerbot::modbus in
    // addition to linkerbot::cpp-sdk. The caller owns the shared line, its
    // deadline policy and recovery. Construction performs no I/O.
    class RegisterDevice {
        using Options = linkerbot::modbus::TransactionOptions;
        using Result = linkerbot::modbus::TransactionResult;

    public:
        RegisterDevice(std::shared_ptr<linkerbot::modbus::RtuSession> session, uint8_t unit, std::string model,
                       IdentitySide side)
            : client_(std::move(session), unit), model_(std::move(model)), side_(side), profile_(profile(model_)) {}

        [[nodiscard]] RegisterIdentity identify(Options options) {
            // An opaque factory UID remains unverified (no reported side).
            auto identity = decode_identity(model_, read_block(identity_request(profile_), options), side_);
            if (!identity) {
                throw std::bad_optional_access{};
            }
            return std::move(*identity);
        }

        [[nodiscard]] Words read(const std::string &name, Options options) {
            return decode_read(profile_, name, read_block(read_request(profile_, name), options));
        }

        // As in Transport, inspect the receipt or call rethrow_if_error().
        // An acknowledgement alone is never published as feedback.
        [[nodiscard]] Result write(const std::string &name, const Words &values, Options options) {
            return write_block(command_request(profile_, name, values), options);
        }

        [[nodiscard]] Result clear_faults(Options options) {
            return write_block(clear_faults_request(profile_), options);
        }

        [[nodiscard]] unsigned tactile_max_exchanges(std::optional<Shape> size = {}) const {
            return MatrixRound(profile_, size).max_exchanges();
        }

        // Explicitly writes each finger selector and, only if provided, the
        // requested output size. All stages share one absolute deadline.
        [[nodiscard]] std::vector<MatrixRound::Matrix>
        read_tactile(Options options, std::optional<Shape> size = {},
                     const std::function<std::shared_ptr<void>()> &acquire = {},
                     std::optional<std::chrono::milliseconds> window = {}) {
            const auto stage = [&] {
                auto bounded = options;
                if (window) {
                    bounded.response_timeout = window;
                }
                return bounded;
            };
            std::unique_lock lock(selector_, std::try_to_lock);
            if (!lock) {
                throw DeviceNotReadyError("another Modbus tactile round owns this selector");
            }
            MatrixRound round(profile_, size);
            while (!round.done()) {
                const auto finger = round.sensor();
                const auto lease = acquire ? acquire() : std::shared_ptr<void>{};
                do {
                    const auto &stages = round.requests();
                    for (size_t i = 0; i + 1 < stages.size(); ++i) {
                        write_block(stages[i], stage()).rethrow_if_error();
                    }
                    round.offer(read_block(stages.back(), stage()));
                } while (!round.done() && round.sensor() == finger);
            }
            return std::move(round).take_matrices();
        }

    private:
        Words read_block(const RegisterRequest &request, Options options) {
            if (request.function == 3) {
                return client_.read_holding_registers(request.address, request.count, options);
            }
            return client_.read_input_registers(request.address, request.count, options);
        }

        Result write_block(RegisterRequest request, Options options) {
            if (request.function == 6) {
                return client_.write_single_register(request.address, request.values.at(0), options);
            }
            return client_.write_multiple_registers(request.address, std::move(request.values), options);
        }

        linkerbot::modbus::Client client_;
        const std::string model_;
        const IdentitySide side_;
        const RegisterProfile &profile_;
        std::mutex selector_;
    };
} // namespace linkerbot::hand::modbus
