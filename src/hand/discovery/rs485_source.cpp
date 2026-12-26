#include <algorithm>
#include <linkerbot/hand/discovery.hpp>

#ifdef LINKERBOT_HAND_HAS_RTU
#include "../unified/detail/modbus_session.hpp"
#include <linkerbot/hand/protocol/modbus_discovery.hpp>
#include <linkerbot/modbus/rtu.hpp>
#include <set>
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#endif

namespace linkerbot::hand {
#ifdef LINKERBOT_HAND_HAS_RTU
    namespace {
        using Clock = std::chrono::steady_clock;

        std::vector<std::string> serial_ports() {
            std::vector<std::string> ports;
#ifdef _WIN32
            std::vector<char> names(32768);
            const auto count = QueryDosDeviceA(nullptr, names.data(), static_cast<DWORD>(names.size()));
            for (size_t i = 0; count && i < count && names[i];) {
                std::string value(names.data() + i);
                i += value.size() + 1;
                if (value.size() > 3 && value.compare(0, 3, "COM") == 0 &&
                    value.find_first_not_of("0123456789", 3) == std::string::npos) {
                    ports.emplace_back(std::move(value));
                }
            }
#elif defined(__linux__)
            std::error_code error;
            for (const auto &entry : std::filesystem::directory_iterator("/sys/class/tty", error)) {
                const auto name = entry.path().filename().string();
                if ((name.rfind("ttyUSB", 0) == 0 || name.rfind("ttyACM", 0) == 0 || name.rfind("ttyS", 0) == 0 ||
                     name.rfind("ttyAMA", 0) == 0) &&
                    std::filesystem::exists(entry.path() / "device/driver", error)) {
                    ports.push_back("/dev/" + name);
                }
            }
#endif
            std::sort(ports.begin(), ports.end());
            return ports;
        }

    } // namespace
#endif

    DiscoveryReport RS485DiscoverySource::scan(const DiscoveryConfig &config) {
        if (!config.backends.empty() &&
            std::find(config.backends.begin(), config.backends.end(), "rs485") == config.backends.end()) {
            return {};
        }
#ifdef LINKERBOT_HAND_HAS_RTU
        const auto started = Clock::now();
        const auto deadline = started + config.total_timeout;
        const auto units = config.rs485.slave_ids.empty() ? modbus::default_units() : config.rs485.slave_ids;
        const auto ports = config.rs485.ports.empty() ? serial_ports() : config.rs485.ports;
        auto serial = config.rs485.line.value_or(HandRS485Config{});
        serial.baudrate = config.rs485.baudrate;
        serial.matrix_size.reset();
        if (!serial.late_response_guard) {
            serial.late_response_guard = std::chrono::milliseconds(200);
        }
        std::set<std::string> seen;
        std::vector<DiscoveryChannel> channels;
        std::vector<DiscoveryCandidate> candidates;
        std::vector<DiscoveryFailure> failures;
        for (const auto &port : ports) {
            const auto name = "rs485:" + port;
            if (!config.channels.empty() &&
                std::none_of(config.channels.begin(), config.channels.end(),
                             [&](const auto &value) { return value == port || value == name; })) {
                continue;
            }
            std::error_code error;
            const auto physical = std::filesystem::canonical(port, error);
            if (!seen.insert(error ? port : physical.string()).second) {
                continue;
            }
            channels.emplace_back("rs485", name, port, TransportKind::kRs485, config.rs485.baudrate, std::nullopt,
                                  false, false);
        }
        for (const auto &channel : channels) {
            if (Clock::now() >= deadline) {
                break;
            }
            const auto &name = channel.name();
            const auto &port = channel.native_name();
            try {
                // A scan is a read-only client of the same FIFO as an open hand.
                // A silent station is expected: quarantine late replies before the next query.
                HandDeviceConfig settings;
                settings.interface_name = port;
                settings.rs485 = serial;
                const auto line = unified_detail::session_for(settings);
                linkerbot::modbus::TransactionOptions limits;
                limits.deadline = deadline;
                limits.acquire_timeout = serial.acquire_timeout.value_or(std::chrono::seconds(1));
                limits.send_timeout = config.send_timeout;
                if (serial.send_timeout) {
                    limits.send_timeout = std::min(*limits.send_timeout, *serial.send_timeout);
                }
                limits.response_timeout = config.response_timeout;
                const DiscoveryTransportSpec recipe(name, port, serial);
                modbus::discover(
                    units,
                    [&](auto unit, const auto &request) -> std::optional<modbus::Words> {
                        linkerbot::modbus::Client client(line, unit);
                        try {
                            return request.function == 4
                                       ? client.read_input_registers(request.address, request.count, limits)
                                       : client.read_holding_registers(request.address, request.count, limits);
                        } catch (const linkerbot::modbus::ResponseTimeout &) {
                            return std::nullopt;
                        } catch (const linkerbot::modbus::ExceptionResponse &) {
                            return std::nullopt;
                        } catch (const linkerbot::serial::TimeoutError &) {
                            if (Clock::now() >= deadline) {
                                return std::nullopt;
                            }
                            throw;
                        }
                    },
                    [&] { return Clock::now() < deadline; },
                    [&](auto unit, const auto &matches) {
                        const DiscoveryAddress address("modbus_rtu", unit, unit, false, unit);
                        if (matches.size() != 1) {
                            std::string names;
                            for (const auto &match : matches) {
                                if (!names.empty()) {
                                    names += ", ";
                                }
                                names += model_spelling(match.model);
                            }
                            candidates.emplace_back(
                                channel, TransportKind::kRs485, address, DiscoveryStatus::kPartial, DeviceIdentity{},
                                recipe, std::nullopt,
                                std::vector<DiscoveryProblem>{
                                    {"ambiguous_modbus_profile",
                                     "endpoint matches multiple Modbus identity layouts: " + names}});
                            return;
                        }
                        const auto &match = matches.front();
                        const auto identity = modbus::device_identity(match.model, unit, match.identity);
                        HandDeviceConfig device;
                        device.model = identity.model;
                        device.side = identity.side;
                        device.address = unit;
                        device.rs485 = serial;
                        candidates.emplace_back(channel, TransportKind::kRs485, address, DiscoveryStatus::kVerified,
                                                identity, recipe, declared_capabilities(device));
                    });
            } catch (const std::exception &error) {
                failures.emplace_back("probe_modbus_identity", "transport_error", error.what(), name, "rs485",
                                      "probe_modbus_identity", port);
            }
        }
        if (Clock::now() >= deadline) {
            failures.emplace_back("scan", "timeout", "RS485 discovery total time budget exhausted");
        }
        return {std::move(channels), std::move(candidates), std::move(failures), Clock::now() - started};
#else
        return {{},
                {},
                {DiscoveryFailure{
                    "enumerate", "unsupported_protocol", "Hand C++ was built without Modbus RTU", {}, "rs485"}},
                {}};
#endif
    }
} // namespace linkerbot::hand
