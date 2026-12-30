#include <cstdint>
#include <iostream>
#include <linkerbot/hand/discovery.hpp>
#include <stdexcept>
#include <variant>

using namespace linkerbot::hand;
using namespace std::chrono_literals;

void require(bool passed, const char *message) {
    if (!passed) {
        throw std::runtime_error(message);
    }
}

template <class Expected, class Operation> void require_throws(Operation operation, const char *message) {
    try {
        operation();
    } catch (const Expected &) {
        return;
    }
    throw std::runtime_error(message);
}

int main(int argc, char **argv) try {
    require(argc == 2, "supply a virtual serial port");
    DiscoveryConfig config;
    config.backends = {"rs485"};
    config.rs485.ports = {argv[1]};
    config.rs485.slave_ids = {1, 247};
    config.rs485.line.emplace().inter_frame = 3ms;
    config.rs485.line->late_response_guard = 100ms;
    config.response_timeout = 40ms;
    config.total_timeout = 4s;
    const auto report = discover_hands(config);
    for (const auto &f : report.failures()) {
        std::cerr << f.operation() << ": " << f.message() << '\n';
    }
    require(report.verified_candidates().size() == 1, "expected one verified virtual hand");
    const auto &candidate = report.candidates().front();
    require(candidate.model() == Model::kL6 && candidate.address().request_id() == 247, "wrong model/address");
    const auto line = candidate.make_config().rs485;
    require(line && line->inter_frame == 3ms && line->late_response_guard == 100ms,
            "candidate lost discovery line settings");
    auto hand = candidate.create_hand_device();
    hand->open();
    require(hand->get_device_info(300ms).model == Model::kL6, "explicit device info failed");
    const auto baseline = hand->get_cached_snapshot();
    require(baseline.device_info && baseline.device_info->meta.valid, "identity missing from RS485 cache");
    require(baseline.angles && baseline.angles->meta.valid &&
                baseline.angles->raw == std::vector<double>{12, 34, 56, 78, 90, 120},
            "position missing from RS485 cache");
    require(hand->get_angles(300ms).raw == std::vector<double>{12, 34, 56, 78, 90, 120}, "wrong baseline");
    require(hand->get_faults(300ms).raw_registers[0] == 0x100, "lost upper Modbus fault bits");
    require(!baseline.joints.front().configured_speed_raw, "unread speed must not become zero");
    const auto speeds = hand->get_configured_speeds(300ms);
    require(speeds.raw.front() == 42 && hand->get_cached_snapshot().joints.front().configured_speed_raw == 42,
            "configured speed missing from RS485 joint state");
    const auto torques = hand->get_stall_hold_torques(300ms);
    const auto cached_torques = hand->get_cached_snapshot().stall_hold_torques;
    require(torques.raw.back() == 85 && cached_torques && cached_torques->raw == torques.raw,
            "stall hold current missing from RS485 snapshot");
    require(cached_torques && cached_torques->meta.sequence == torques.meta.sequence && torques.meta.sequence > 0,
            "active and cached RS485 sequences must identify the same sample");
    auto duplicate = candidate.create_hand_device();
    require_throws<DeviceNotReadyError>([&] { duplicate->open(); }, "same station should not open twice");
    const auto handle = hand->set_angles({20, 31, 42, 53, 64, 75});
    require(handle.wait_for(500ms) && handle.stage() == CommandStage::kAcknowledged, "missing Modbus write ACK");
    require(hand->get_angles(300ms).raw == std::vector<double>{20, 31, 42, 53, 64, 75}, "write not read back");
    const auto force = hand->get_force(2s);
    const auto *fn = force.field("fn");
    require(fn && fn->raw.size() == 5, "missing force matrices");
    const auto &last = fn->raw.back();
    require(last && !last->empty() && std::get<int64_t>(last->front()) == 5, "bad force matrix selection");
    const auto cached_force = hand->get_cached_snapshot().force;
    require(cached_force && cached_force->field("fn") &&
                cached_force->field("fn")->meta.sequence == fn->meta.sequence && fn->meta.sequence > 0,
            "active and cached RS485 force field sequences differ");
    require(force.field("fn") && hand->get_capabilities().force_field("fns").supported == false,
            "unexpected force field support for L6");
    require_throws<UnsupportedOperationError>([&] { (void)hand->get_force({"fns"}, 300ms); },
                                              "explicit FnS should be unsupported");
    const auto sensors = hand->get_sensor_info(300ms);
    require(sensors.size() == 5 && sensors.front().type == "UNKNOWN" && sensors.front().rows > 0,
            "RS485 should report the geometry observed during the read");
    hand->start_polling();
    require(!hand->get_health().polling_active, "default empty plan should be idle");
    hand->start_polling({{TelemetrySemantic::kAngles, 30ms}});
    const auto cached = hand->get_cached_snapshot();
    const auto advanced = hand->wait_for_cached_snapshot(cached, 500ms);
    require(advanced.snapshot_sequence > cached.snapshot_sequence, "explicit poll did not update cache");
    require(hand->verify_identity(300ms).model == Model::kL6, "explicit verification failed during polling");
    require(hand->get_health().polling_active, "identity verification did not restore polling");
    const auto verified = hand->get_cached_snapshot();
    const auto polled = hand->wait_for_cached_snapshot(verified, 500ms);
    require(polled.angles && verified.angles && polled.angles->meta.sequence > verified.angles->meta.sequence,
            "polling did not resume after identity verification");
    hand->stop_polling();
    const auto missing = hand->set_angles({98, 31, 42, 53, 64, 75});
    require(missing.wait_for(1s) && missing.stage() != CommandStage::kAcknowledged && missing.sent_frames() == 1,
            "a sent write without an ACK must retain send evidence and fail");
    require(missing.error() != nullptr, "missing write timeout");
    require_throws<ResponseTimeoutError>([&] { std::rethrow_exception(missing.error()); },
                                         "expected a response timeout");
    const auto previous = hand->get_health().connection_generation;
    hand->recover();
    require(hand->get_health().connection_generation > previous, "no logical recovery generation advance");
    require(hand->get_angles(300ms).raw.front() == 98, "recovery failed position read");
    hand->close();
    const auto closed = hand->get_cached_snapshot();
    require(!closed.angles || !closed.angles->meta.valid, "RS485 cache remained valid after close");
    auto again = candidate.create_hand_device();
    again->open();
    again->close();
    std::cout << "PASS: silent unit, unit 247, identity, duplicate ownership, write ACK, positions, fault words, "
              << "tactile, polling, recovery, close/reopen\n";
    return 0;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
