#include "hand/support/force_value_assert.hpp"
#include "hand/support/optional_value.hpp"
#include "hop_fixture.hpp"
#include <algorithm>
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <future>
#include <initializer_list>
#include <iterator>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/discovery.hpp>
#include <linkerbot/hand/protocol/tactile.hpp>
#include <optional>
#include <thread>

using namespace linkerbot::hand;
using namespace std::chrono_literals;
using o6_hop_test::config;
using o6_hop_test::Firmware;

TEST_CASE("O6 HOP explicit capabilities preserve classic default", "[comm][o6-hop]") {
    auto cfg = config(0x123, true);
    const auto fd_profile = declared_capabilities(cfg);
    REQUIRE(fd_profile.validate());
    REQUIRE(fd_profile.transport.kind == TransportKind::kCanFd);
    REQUIRE(fd_profile.transport.mtu == 64);
    REQUIRE(fd_profile.transport.request_id == 0x123);
    REQUIRE(fd_profile.transport.response_id == 0x523);
    REQUIRE(fd_profile.joints[0].raw_angle_range.maximum == 255);
    REQUIRE(fd_profile.supports(CommandSemantic::kAccelerations));
    REQUIRE(fd_profile.supports(CommandSemantic::kStallDetectionTimes));
    REQUIRE(fd_profile.supports(CommandSemantic::kStallThresholds));
    REQUIRE(fd_profile.supports(CommandSemantic::kStallHoldCurrents));
    REQUIRE(fd_profile.supports(TelemetrySemantic::kConfiguredAccelerations));
    REQUIRE(fd_profile.supports(TelemetrySemantic::kStallDetectionTimes));
    REQUIRE(fd_profile.supports(TelemetrySemantic::kStallThresholds));
    REQUIRE(fd_profile.supports(TelemetrySemantic::kStallHoldCurrents));
    REQUIRE(fd_profile.force_field("fn").supported == std::nullopt);
    REQUIRE_FALSE(fd_profile.supports(DeviceOperation::kClearFaults));
    REQUIRE_FALSE(fd_profile.supports(DeviceOperation::kEnable));

    const auto can_profile = declared_capabilities(config(0x045, false));
    REQUIRE(can_profile.validate());
    REQUIRE(can_profile.transport.kind == TransportKind::kCan);
    REQUIRE(can_profile.transport.mtu == 8);
    REQUIRE(can_profile.transport.request_id == 0x045);
    REQUIRE(can_profile.transport.response_id == 0x445);

    REQUIRE(declared_capabilities(Model::kO6, HandSide::kRight).transport.kind == TransportKind::kCan);
    REQUIRE(declared_capabilities(Model::kO6, HandSide::kRight).transport.request_id == 0x27);

    cfg = config();
    cfg.model = Model::kL6;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.l6_protocol = L6Protocol::kHopV004;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.address = 0x3ff;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.angle_mapping_path = "old.json";
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.host_address = 1;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.side = HandSide::kUnknown;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
}

TEST_CASE("Default six-axis HOP selects the same byte layout as Python", "[comm][six-hop-parity]") {
    using linkerbot::can::FakeTransport;
    for (const bool l6 : {false, true}) {
        for (const bool fd : {false, true}) {
            CAPTURE(l6, fd);
            auto firmware = std::make_shared<Firmware>(fd);
            auto cfg = config(0x123, fd);
            if (l6) {
                cfg.model = Model::kL6;
                cfg.l6_protocol = fd ? L6Protocol::kHopV004 : L6Protocol::kHopV004Can;
                cfg.o6_protocol = O6Protocol::kClassic;
                Firmware::put(firmware->info, 0, "LHL6", 16);
                Firmware::put(firmware->info, 0x39, "LHL6-03-632-R-B-1-D", 32);
                CHECK(declared_capabilities(cfg).joints.front().raw_angle_range.maximum == 65535);
            }
            cfg.runtime_behavior = RuntimeBehavior::kAuto;
            cfg.identity_timeout = 2s;
            cfg.command_timeout = 1s;
            cfg.transaction_timeout = 1s;
            auto caps = declared_capabilities(cfg);
            REQUIRE(caps.validate());
            CHECK(caps.joints.front().raw_angle_range.maximum == 255);
            FakeTransport *wire = nullptr;
            HandDevice device(cfg, [&] {
                auto t = firmware->transport(0x123);
                wire = t.get();
                return t;
            });
            device.open();
            auto snapshot = device.get_snapshot();
            REQUIRE(snapshot.angles);
            CHECK(test_support::require_value(snapshot.angles).raw == std::vector<double>{10, 51, 255, 0, 128, 200});
            CHECK(snapshot.stall_detection_times);
            CHECK(snapshot.stall_thresholds);
            CHECK(snapshot.stall_hold_currents);

            const auto check_ack = [](CommandHandle h) {
                REQUIRE(h.wait_for(2s));
                if (h.error()) {
                    std::rethrow_exception(h.error());
                }
                REQUIRE(h.stage() == CommandStage::kAcknowledged);
            };
            wire->clear_sent();
            check_ack(device.set_angles({91, 11, 32, 45, 55, 65}));
            auto sent = wire->sent();
            REQUIRE(sent.size() == (fd ? 1 : 2));
            CHECK(sent[0].id == 0x123);
            CHECK(sent[0].is_fd == fd);
            CHECK(sent[0].data[0] == 0x01);
            CHECK(sent[0].data[1] == 5);
            CHECK(sent[0].data[2] == (fd ? 10 : 1));
            CHECK(sent[0].data[3] == 11);
            if (fd) {
                CHECK(sent[0].data[8] == 91);
            } else {
                CHECK(sent[1].data[1] == 10);
                CHECK(sent[1].data[2] == 5);
                CHECK(sent[1].data[3] == 91);
            }
            CHECK(test_support::require_value(device.get_snapshot().angles).meta.delivery ==
                  TelemetryDelivery::kCommandResponse);
            CHECK(test_support::require_value(device.get_snapshot().angles).raw.front() == 91);
            CHECK_THROWS_AS(device.set_angles({256, 0, 0, 0, 0, 0}), ValidationError);

            const std::vector<double> target{12, 34, 56, 78, 90, 123};
            check_ack(device.set_speeds(target));
            check_ack(device.set_current_limits(target));
            check_ack(device.set_accelerations(target));
            check_ack(device.set_stall_thresholds(target));
            check_ack(device.set_torques_limits(target));
            CHECK(device.get_configured_speeds(1s).raw.at(1) == 34);
            CHECK(device.get_current_limits(1s).raw.at(2) == 56);
            CHECK(device.get_configured_accelerations(1s).raw.at(3) == 78);
            CHECK(device.get_stall_thresholds(1s).raw.at(4) == 90);
            CHECK(device.get_torques_limits(1s).raw.at(5) == 123);
            if (l6) {
                wire->clear_sent();
                check_ack(device.set_position_kp(target));
                sent = wire->sent();
                REQUIRE(sent.size() == (fd ? 1 : 4));
                for (size_t i = 0; i < sent.size(); ++i) {
                    CHECK(sent[i].data[0] == 0xa1);
                    CHECK(sent[i].data[1] == (fd ? 10 : std::array{10, 20, 24, 28}[i]));
                    CHECK(sent[i].data[2] == (fd ? 20 : std::array{2, 4, 4, 2}[i]));
                    if (!fd) {
                        CHECK(sent[i].dlc <= 8);
                    }
                }
                CHECK(device.get_position_kp(1s).raw.at(1) == 34);
                check_ack(device.set_position_kd(target));
                CHECK(device.get_position_kd(1s).raw.at(2) == 56);
                check_ack(device.set_torques(target));
            } else {
                CHECK_THROWS_AS(device.set_position_kp(target), UnsupportedOperationError);
                CHECK_THROWS_AS(device.set_torques(target), UnsupportedOperationError);
            }
            CHECK(device.get_can_configuration(1s).request_id == 0x123);
            auto force = device.get_force(3s);
            REQUIRE(force.meta.valid);
            REQUIRE(force.field("fns"));
            CHECK(linkerbot::hand::force_test_support::force_values_equal(force.field("fns")->raw[0], {42}));
            device.close();
        }
    }
}

TEST_CASE("Six-axis HOP never publishes incomplete or conflicting position feedback", "[comm][six-hop-parity]") {
    using linkerbot::can::FakeTransport;
    using linkerbot::can::Message;
    auto cfg = config();
    cfg.runtime_behavior = RuntimeBehavior::kPython;
    cfg.response_timeout = 20ms;
    for (const bool conflict : {false, true}) {
        CAPTURE(conflict);
        auto firmware = std::make_shared<Firmware>(true);
        HandDevice device(cfg, [&] {
            auto wire = firmware->transport();
            wire->on_request(1, [firmware, conflict](const Message &message) {
                if (message.data[0] != 0x01 || message.dlc <= 3) {
                    return firmware->handle(message);
                }
                auto tail = message;
                tail.data[1] = 10;
                auto part = firmware->response(tail, {1, 2, 3, 4, 5});
                if (!conflict) {
                    return std::vector{part};
                }
                auto other = part;
                other.data[3] = 3;
                return std::vector{part, other};
            });
            return wire;
        });
        device.open();
        const auto before = test_support::require_value(device.get_snapshot().angles);
        auto handle = device.set_angles({99, 11, 32, 45, 55, 65});
        REQUIRE(handle.wait_for(2s));
        REQUIRE(handle.stage() == CommandStage::kFailed);
        auto after = test_support::require_value(device.get_snapshot().angles);
        CHECK(after.raw == before.raw);
        CHECK(after.meta.sequence == before.meta.sequence);
        device.close();
    }
}

TEST_CASE("O6 HOP unified open reads and writes all O6 channels over CAN FD", "[comm][o6-hop]") {
    auto firmware = std::make_shared<Firmware>(true);
    auto cfg = config(0x123, true);
    HandDevice device(cfg, [firmware] { return firmware->transport(0x123); });
    REQUIRE(device.get_capabilities().transport.kind == TransportKind::kCanFd);
    device.open();

    const auto identity = test_support::require_value(device.get_identity());
    REQUIRE(identity.model == Model::kO6);
    REQUIRE(identity.side == HandSide::kRight);
    REQUIRE(identity.protocol_name == "HOP");
    REQUIRE(identity.protocol_version == "1.0.0");
    REQUIRE(identity.firmware_version == "1.0.3");
    REQUIRE(identity.serial_number == "632");

    REQUIRE(device.get_angles().raw == std::vector<double>{10, 51, 255, 0, 128, 200});
    REQUIRE(device.get_angles().percent[2] == 100.0);
    REQUIRE(device.get_faults().statuses[0].known_bits == 0x80);
    REQUIRE(device.get_faults().statuses[0].reserved_bits == 0x30);
    REQUIRE(device.get_currents().raw[0] == 1);
    REQUIRE(device.get_current_limits().raw[5] == 6);
    REQUIRE(device.get_configured_speeds().meta.origin == TelemetryValueOrigin::kDeviceConfigured);
    REQUIRE(device.get_configured_accelerations().meta.origin == TelemetryValueOrigin::kDeviceConfigured);
    REQUIRE(device.get_temperatures().raw[0] == 1);
    REQUIRE(device.get_stall_detection_times().raw == std::vector<double>{1, 2, 3, 4, 5, 6});
    REQUIRE(device.get_stall_thresholds().raw == std::vector<double>{1, 2, 3, 4, 5, 6});
    REQUIRE(device.get_stall_hold_currents().raw == std::vector<double>{1, 2, 3, 4, 5, 6});
    REQUIRE_THROWS_AS(device.clear_faults(), UnsupportedOperationError);
    REQUIRE_THROWS_AS(device.enable(), UnsupportedOperationError);

    const auto before_sequence = device.get_angles().meta.sequence;
    auto set_pos = device.set_angles({255, 10, 20, 128, 1, 0});
    REQUIRE(set_pos.wait_for(1s));
    REQUIRE(set_pos.stage() == CommandStage::kAcknowledged);
    REQUIRE(set_pos.sent_frames() == 2);
    REQUIRE(test_support::require_value(device.get_snapshot().angles).meta.sequence > before_sequence);
    REQUIRE(device.get_angles().raw == std::vector<double>{255, 10, 20, 128, 1, 0});

    auto percent = device.set_percent_angles({0, 100, 50, 20, 80, 0});
    REQUIRE(percent.wait_for(1s));
    REQUIRE(percent.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_angles().raw == std::vector<double>{0, 255, 128, 51, 204, 0});

    auto speed = device.set_speeds({10, 20, 30, 40, 50, 255});
    REQUIRE(speed.wait_for(1s));
    REQUIRE(speed.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_configured_speeds().raw == std::vector<double>{10, 20, 30, 40, 50, 255});

    auto accel = device.set_accelerations({5, 15, 25, 35, 45, 255});
    REQUIRE(accel.wait_for(1s));
    REQUIRE(accel.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_configured_accelerations().raw == std::vector<double>{5, 15, 25, 35, 45, 255});

    auto current = device.set_current_limits({255, 2, 3, 4, 5, 6});
    REQUIRE(current.wait_for(1s));
    REQUIRE(current.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_current_limits().raw[0] == 255);

    auto stall_time = device.set_stall_detection_times({11, 12, 13, 14, 15, 16});
    REQUIRE(stall_time.wait_for(1s));
    REQUIRE(stall_time.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_stall_detection_times().raw == std::vector<double>{11, 12, 13, 14, 15, 16});

    auto stall_threshold = device.set_stall_thresholds({21, 22, 23, 24, 25, 26});
    REQUIRE(stall_threshold.wait_for(1s));
    REQUIRE(stall_threshold.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_stall_thresholds().raw == std::vector<double>{21, 22, 23, 24, 25, 26});

    auto stall_hold = device.set_stall_hold_currents({31, 32, 33, 34, 35, 36});
    REQUIRE(stall_hold.wait_for(1s));
    REQUIRE(stall_hold.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_stall_hold_currents().raw == std::vector<double>{31, 32, 33, 34, 35, 36});

    const auto snapshot = device.get_snapshot();
    REQUIRE(snapshot.joints.size() == 6);
    REQUIRE(snapshot.joints[0].configured_acceleration_raw == 5);
    REQUIRE(snapshot.joints[0].stall_detection_time_raw == 11);
    REQUIRE(snapshot.joints[0].stall_threshold_raw == 21);
    REQUIRE(snapshot.joints[0].stall_hold_current_raw == 31);

    auto saved = device.save_parameters();
    REQUIRE(saved.wait_for(1s));
    REQUIRE(saved.stage() == CommandStage::kAcknowledged);

    device.close();
    REQUIRE(device.get_capabilities().transport.kind == TransportKind::kCanFd);
}

TEST_CASE("O6 HOP supports Classic CAN 2.0 with 5-byte chunking through HandDevice", "[comm][o6-hop]") {
    auto firmware = std::make_shared<Firmware>(false);
    Firmware::put(firmware->info, 0, "O6", 16);
    Firmware::put(firmware->info, 0x39, "LHO6XXXXXXXXXXXX", 32);
    auto transport = firmware->transport(0x021);
    auto *fake = transport.get();
    auto session = linkerbot::transport::Session::own(std::move(transport));

    auto cfg = config(0x021, false);
    cfg.identity_timeout = 2s;
    cfg.transaction_timeout = 1s;
    cfg.command_timeout = 1s;
    HandDevice device(cfg, session);
    REQUIRE(device.get_capabilities().transport.kind == TransportKind::kCan);
    device.open();

    const auto identity = test_support::require_value(device.get_identity());
    REQUIRE(identity.model == Model::kO6);
    REQUIRE(identity.device_uid == "LHO6XXXXXXXXXXXX");
    REQUIRE(identity.product_code == "O6");

    auto set_pos = device.set_angles({100, 110, 120, 130, 140, 150});
    REQUIRE(set_pos.wait_for(1s));
    REQUIRE(set_pos.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_angles().raw == std::vector<double>{100, 110, 120, 130, 140, 150});

    const auto force = device.get_force(5s);
    REQUIRE(force.meta.valid);
    REQUIRE(force.sensor_info.size() == 5);
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(force.field("fns")->raw[0], {42}));
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(force.field("fn")->raw[0], {1, 2, 3, 4}));

    const auto sent = fake->sent();
    REQUIRE_FALSE(sent.empty());
    for (const auto &req : sent) {
        REQUIRE_FALSE(req.is_fd);
        REQUIRE_FALSE(req.is_extended);
        REQUIRE(req.dlc <= 8);
        REQUIRE(req.data[2] <= 5);
    }

    device.close();
    session->close();
}

TEST_CASE("O6 HOP angle command waits for both mounted replies and isolates partial failure", "[comm][o6-hop]") {
    auto firmware = std::make_shared<Firmware>(true);
    auto transport = firmware->transport();
    auto *fake = transport.get();
    auto session = linkerbot::transport::Session::own(std::move(transport));
    HandDevice device(config(), session);
    device.open();
    const auto before = device.get_snapshot().angles;
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        firmware->hold_tail = true;
    }
    auto handle = device.set_angles({5, 6, 7, 8, 9, 10});
    REQUIRE_FALSE(handle.wait_for(20ms));
    REQUIRE(handle.stage() == CommandStage::kDispatched);
    REQUIRE(test_support::require_value(device.get_snapshot().angles).raw == test_support::require_value(before).raw);
    std::optional<linkerbot::can::Message> held;
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        held = firmware->held;
    }
    REQUIRE(held);
    fake->inject(test_support::require_value(held));
    REQUIRE(handle.wait_for(1s));
    REQUIRE(handle.stage() == CommandStage::kAcknowledged);
    REQUIRE(test_support::require_value(device.get_snapshot().angles).raw == std::vector<double>{5, 6, 7, 8, 9, 10});

    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        firmware->hold_tail = false;
        firmware->short_tail = true;
    }
    auto failed = device.set_angles({1, 2, 3, 4, 5, 6});
    REQUIRE(failed.wait_for(1s));
    REQUIRE(failed.stage() == CommandStage::kFailed);
    REQUIRE(failed.error());
    REQUIRE(test_support::require_value(device.get_snapshot().angles).raw == std::vector<double>{5, 6, 7, 8, 9, 10});

    device.close();
    session->close();
}

TEST_CASE("O6 HOP identity rejects wrong model side and protocol", "[comm][o6-hop]") {
    for (int scenario = 0; scenario < 3; ++scenario) {
        auto firmware = std::make_shared<Firmware>(true);
        if (scenario == 0) {
            Firmware::put(firmware->info, 0, "L6", 16);
        }
        if (scenario == 1) {
            Firmware::put(firmware->info, 0xf1, "LEFT", 8);
        }
        if (scenario == 2) {
            Firmware::put(firmware->info, 0x59, "OTHER", 8);
        }
        HandDevice device(config(), [firmware] { return firmware->transport(); });
        REQUIRE_THROWS(device.open());
        REQUIRE_FALSE(device.is_open());
        device.close();
    }
}

TEST_CASE("O6B uses native six-axis HOP for both CAN modes", "[comm][o6b]") {
    const auto policy = GENERATE(RuntimeBehavior::kAuto, RuntimeBehavior::kNative);
    const std::string product = "LHO6B 01.4-00P6-R-B-3-A";
    for (const bool fd : {false, true}) {
        CAPTURE(fd, policy);
        auto firmware = std::make_shared<Firmware>(fd);
        // Cover both the distinct short model and the shared O6 short model.
        Firmware::put(firmware->info, 0, fd ? "LHO6B" : "O6", 16);
        Firmware::put(firmware->info, 0x39, product, 32);
        Firmware::put(firmware->info, 0xf1, "", 8);
        auto cfg = config(0x123, fd);
        cfg.runtime_behavior = policy;
        cfg.model = Model::kO6B;
        if (fd) {
            cfg.o6_protocol = O6Protocol::kAuto;
        }
        cfg.identity_timeout = 2s;
        cfg.command_timeout = 1s;
        auto transport = firmware->transport(0x123);
        auto *wire = transport.get();
        auto session = linkerbot::transport::Session::own(std::move(transport));
        HandDevice device(cfg, session);
        device.open();
        const auto identity = test_support::require_value(device.get_identity());
        CHECK(identity.model == Model::kO6B);
        CHECK(identity.side == HandSide::kRight);
        CHECK(identity.device_uid == product);
        CHECK(identity.product_code == product);
        CHECK(identity.serial_number == product);
        const auto requests = wire->sent();
        CHECK(std::any_of(requests.begin(), requests.end(), [fd](const auto &frame) {
            return frame.dlc == 3 && frame.data[0] == 0x41 && frame.data[1] == 0x39 &&
                   frame.data[2] == (fd ? 0x20 : 0x05);
        }));
        CHECK(device.get_angles(1s).raw == std::vector<double>{10, 51, 255, 0, 128, 200});
        CHECK(device.get_speeds(1s).raw.size() == 6);
        CHECK(device.get_voltages(1s).raw.size() == 6);
        CHECK(device.get_torques(1s).raw.size() == 6);
        const std::vector<double> values{4, 9, 12, 16, 22, 30};
        const auto torque_limit = device.set_torque_limits(values);
        REQUIRE(torque_limit.wait_for(1s));
        CHECK(torque_limit.stage() == CommandStage::kAcknowledged);
        CHECK(device.get_torque_limits(1s).raw == values);
        const auto motion_time = device.set_motion_times(values);
        REQUIRE(motion_time.wait_for(1s));
        CHECK(motion_time.stage() == CommandStage::kAcknowledged);
        CHECK(device.get_motion_times(1s).raw == values);
        wire->clear_sent();
        CHECK_THROWS_AS(device.get_can_configuration(), UnsupportedOperationError);
        CHECK_THROWS_AS(device.write_can_configuration(6, {1}, 1s), UnsupportedOperationError);
        CHECK_THROWS_AS(device.set_can_interface_mode(HopCanInterfaceMode::kCan20, true), UnsupportedOperationError);
        CHECK_THROWS_AS(device.save_parameters(), UnsupportedOperationError);
        CHECK_THROWS_AS(device.save_parameters_confirmed(), UnsupportedOperationError);
        CHECK(wire->sent().empty());
        const std::vector<double> target{100, 110, 120, 130, 140, 150};
        const auto command = device.set_angles({100, 110, 120, 130, 140, 150});
        REQUIRE(command.wait_for(1s));
        CHECK(command.stage() == CommandStage::kAcknowledged);
        const auto sent = wire->sent();
        REQUIRE(sent.size() == (fd ? 1 : 2));
        const std::vector<uint8_t> first(sent[0].data.begin(), sent[0].data.begin() + (fd ? 13 : 4));
        if (fd) {
            CHECK(first == std::vector<uint8_t>{1, 5, 10, 110, 0, 0, 0, 0, 100, 120, 130, 140, 150});
        } else {
            CHECK(first == std::vector<uint8_t>{1, 5, 1, 110});
            const std::vector<uint8_t> second(sent[1].data.begin(), sent[1].data.begin() + 8);
            CHECK(second == std::vector<uint8_t>{1, 10, 5, 100, 120, 130, 140, 150});
        }
        CHECK(device.get_angles(1s).raw == target);
        const auto tactile = device.get_force(3s);
        REQUIRE(tactile.meta.valid);
        REQUIRE(tactile.field("fns"));
        REQUIRE(tactile.field("fn"));
        // The device reports 42, not the sum of the four matrix points.
        CHECK(linkerbot::hand::force_test_support::force_values_equal(tactile.field("fns")->raw[0], {42}));
        CHECK(linkerbot::hand::force_test_support::force_values_equal(tactile.field("fn")->raw[0], {1, 2, 3, 4}));
        device.close();
        session->close();
    }
}

TEST_CASE("A second O6 or O6B owner cannot close an active HOP endpoint", "[comm][o6b]") {
    const auto policy = GENERATE(RuntimeBehavior::kAuto, RuntimeBehavior::kNative);
    auto firmware = std::make_shared<Firmware>();
    Firmware::put(firmware->info, 0x39, "LHO6B 01.4-00P6-R-B-3-A", 32);
    auto other = std::make_shared<Firmware>();
    auto transport = firmware->transport(0x28);
    auto *wire = transport.get();
    wire->on_request(0x27, [other](const auto &message) { return other->handle(message); });
    auto session = linkerbot::transport::Session::own(std::move(transport));
    auto cfg = config(0x28);
    cfg.runtime_behavior = policy;
    cfg.model = Model::kO6B;
    HandDevice owner(cfg, session);
    owner.open();
    HandDevice duplicate(cfg, session);
    cfg.model = Model::kO6;
    HandDevice wrong_model(cfg, session);
    wire->clear_sent();
    REQUIRE_THROWS_AS(duplicate.open(), DeviceNotReadyError);
    REQUIRE_THROWS_AS(wrong_model.open(), DeviceNotReadyError);
    REQUIRE(wire->sent().empty());
    cfg.address = 0x27;
    HandDevice neighbor(cfg, session);
    neighbor.open();
    REQUIRE(owner.get_angles(1s).meta.valid);
    owner.close();
    duplicate.open();
    REQUIRE(duplicate.get_angles(1s).meta.valid);
    duplicate.close();
    REQUIRE(neighbor.get_angles(1s).meta.valid);
    neighbor.close();
    session->close();
}

TEST_CASE("Factory UID must agree with the short HOP model", "[comm][o6b]") {
    const auto policy = GENERATE(RuntimeBehavior::kAuto, RuntimeBehavior::kNative);
    const auto model = GENERATE(Model::kL6, Model::kO6);
    auto firmware = std::make_shared<Firmware>();
    auto cfg = config();
    cfg.runtime_behavior = policy;
    cfg.model = model;
    if (model == Model::kL6) {
        cfg.l6_protocol = L6Protocol::kHopV004;
        cfg.o6_protocol = O6Protocol::kClassic;
        Firmware::put(firmware->info, 0, "L6", 16);
    }
    const auto uid = model == Model::kL6 ? "LHO6B 01.4-00P6-R-B-3-A" : "LHL6-03.3-632-R-B-1-D";
    Firmware::put(firmware->info, 0x39, uid, 32);
    HandDevice device(cfg, [firmware] { return firmware->transport(); });
    REQUIRE_THROWS_AS(device.open(), IdentityMismatchError);
    REQUIRE_FALSE(device.is_open());
}

TEST_CASE("O6B identity cannot be mistaken for O6 or an opposite-side hand", "[comm][o6b]") {
    auto firmware = std::make_shared<Firmware>();
    Firmware::put(firmware->info, 0, "O6", 16);
    Firmware::put(firmware->info, 0x39, "LHO6B 01.4-00P6-R-B-3-A", 32);
    const auto factory = [firmware] { return firmware->transport(); };
    HandDevice o6(config(), factory);
    REQUIRE_THROWS_AS(o6.open(), IdentityMismatchError);
    CHECK_FALSE(o6.is_open());
    auto cfg = config();
    cfg.model = Model::kO6B;
    cfg.side = HandSide::kLeft;
    HandDevice other_side(cfg, factory);
    REQUIRE_THROWS_AS(other_side.open(), IdentityMismatchError);
    CHECK_FALSE(other_side.is_open());
    cfg.side = HandSide::kRight;
    Firmware::put(firmware->info, 0x39, "LHO6B-truncated", 32);
    HandDevice incomplete(cfg, factory);
    REQUIRE_THROWS_AS(incomplete.open(), IdentityProtocolError);
    Firmware::put(firmware->info, 0x39, "LHO6B 01.4-00P6-LEFT-B-3-A", 32);
    HandDevice contradictory(cfg, factory);
    REQUIRE_THROWS_AS(contradictory.open(), IdentityMismatchError);
    Firmware::put(firmware->info, 0x39, "LHO6-03.3-632-R-B-1-D", 32);
    HandDevice not_o6b(cfg, factory);
    REQUIRE_THROWS_AS(not_o6b.open(), IdentityMismatchError);
    CHECK_FALSE(not_o6b.is_open());
    Firmware::put(firmware->info, 0, "LHO6B", 16);
    HandDevice conflicting_model(cfg, factory);
    REQUIRE_THROWS_AS(conflicting_model.open(), IdentityMismatchError);
    Firmware::put(firmware->info, 0x39, "LHO6B-01.4-0012-L-B-3-A", 32);
    HandDevice conflicting_side(cfg, factory);
    REQUIRE_THROWS_AS(conflicting_side.open(), IdentityMismatchError);
    Firmware::put(firmware->info, 0x39, "opaque-uid", 32);
    Firmware::put(firmware->info, 0xf1, "", 8);
    HandDevice missing_side(cfg, factory);
    REQUIRE_THROWS_AS(missing_side.open(), IdentityProtocolError);
    cfg.o6_protocol = O6Protocol::kClassic;
    CHECK_THROWS_AS(HandDevice(cfg, factory), ValidationError);
}

TEST_CASE("HOP broadcast discovers and opens O6 and O6B addresses", "[comm][discovery][o6-hop][o6b]") {
    const auto model = GENERATE(Model::kO6, Model::kO6B);
    const bool request_brs = GENERATE(false, true);
    for (const bool fd : {false, true}) {
        CAPTURE(model, fd, request_brs);
        const bool brs = fd && request_brs;
        const bool o6b = model == Model::kO6B;
        const uint32_t id = o6b ? 0x028 : 0x175;
        const auto kind = fd ? TransportKind::kCanFd : TransportKind::kCan;
        auto firmware = std::make_shared<Firmware>(fd);
        Firmware::put(firmware->info, 0, "O6", 16);
        if (o6b) {
            Firmware::put(firmware->info, 0x39, "LHO6B-01.4-0012-L-B-3-A", 32);
            Firmware::put(firmware->info, 0xf1, "LEFT", 8);
        }
        std::atomic<unsigned> broadcasts{0}, fallbacks{0}, wrong_brs{0};
        std::vector<TransportKind> opened;
        SocketCANDiscoverySource source{
            [=] {
                return std::vector<DiscoveryChannel>{
                    DiscoveryChannel{"socketcan", "fake0", kind, 1'000'000U, {}, true, fd}};
            },
            [&](const std::string &, TransportKind mode) -> std::unique_ptr<linkerbot::can::CANTransport> {
                opened.push_back(mode);
                auto transport = firmware->transport(id);
                const auto reply = [&](auto request) {
                    if (request.is_brs != brs) {
                        ++wrong_brs;
                    }
                    if (request.id == 0x7ff) {
                        ++broadcasts;
                    }
                    request.id = id;
                    return firmware->handle(request);
                };
                transport->on_request(id, reply);
                transport->on_request(0x7ff, reply);
                for (const uint32_t fallback : {0x027, 0x028, 0x001, 0x002}) {
                    if (fallback == id) {
                        continue;
                    }
                    transport->on_request(fallback, [&](const auto &request) {
                        if (request.data[0] == 0x41) {
                            ++fallbacks;
                        }
                        return std::vector<linkerbot::can::Message>{};
                    });
                }
                return transport;
            }};
        DiscoveryConfig cfg;
        cfg.hop_brs = request_brs;
        cfg.l30_node_ids = {1};
        cfg.response_timeout = 30ms;
        const auto report = discover_hands(cfg, source);
        for (const auto &failure : report.failures()) {
            UNSCOPED_INFO(failure.code() << ": " << failure.message());
        }
        REQUIRE(report.failures().empty());
        REQUIRE(report.candidates().size() == 1);
        const auto &found = report.candidates().front();
        REQUIRE(found.status() == DiscoveryStatus::kVerified);
        CHECK(found.model() == model);
        CHECK(found.side() == (o6b ? HandSide::kLeft : HandSide::kRight));
        CHECK(found.address().request_id() == id);
        CHECK(found.wire_protocol() == kind);
        CHECK(opened == std::vector<TransportKind>{kind});
        CHECK(broadcasts == 1);
        CHECK(fallbacks == 0);
        CHECK(firmware->position_writes == 0);
        auto endpoint = found.make_config();
        CHECK(endpoint.hop_brs == brs);
        endpoint.hop_brs = !brs;
        REQUIRE_THROWS_AS(found.create_bound_device(endpoint), ValidationError);
        auto device = found.create_hand_device();
        device->open();
        CHECK(device->get_angles(1s).raw == std::vector<double>{10, 51, 255, 0, 128, 200});
        device->close();
        if (!o6b && !brs) {
            HandRuntimeConfig runtime;
            runtime.runtime_behavior = RuntimeBehavior::kNative;
            auto native = found.create_hand_device(runtime);
            native->open();
            CHECK(test_support::require_value(native->get_identity()).serial_number == "632");
            native->close();
            Firmware::put(firmware->info, 0x39, "LHO6-03.3-633-R-B-1-D", 32);
            CHECK_THROWS_AS(native->open(), IdentityMismatchError);
            native->close();
        }
        CHECK(wrong_brs == 0);
    }
}

TEST_CASE("O6 HOP batches only FD sensor reads and requires the selection ACK", "[comm][o6-hop]") {
    const bool fd = GENERATE(false, true);
    auto firmware = std::make_shared<Firmware>(fd);
    firmware->sensors = {};
    firmware->sensors[0] = {"Fn_U8_72", std::vector<uint8_t>(72, 7), 8, 9};
    auto transport = firmware->transport();
    auto *wire = transport.get();
    o6::HopO6 hand(o6::Side::kRight, std::move(transport), 1, fd);
    REQUIRE(hand.force_sensor.get_blocking(2s).meta.valid);
    wire->clear_sent();
    const auto good = hand.force_sensor.get_blocking(2s);
    const auto sent = wire->sent();
    REQUIRE(sent.size() == (fd ? 2 : 16));
    REQUIRE(sent.front().dlc == 4);
    REQUIRE(sent.front().data[3] == 1);
    size_t received = 0;
    for (auto it = std::next(sent.begin()); it != sent.end(); ++it) {
        REQUIRE(it->data[0] == 0x32);
        REQUIRE(it->data[1] == received);
        REQUIRE(it->data[2] <= (fd ? 72 : 5));
        received += it->data[2];
    }
    REQUIRE(received == 72);

    wire->clear_sent();
    wire->on_request(1, [firmware](const auto &request) {
        auto replies = firmware->handle(request);
        if (request.data[0] == 0x31 && request.dlc == 4 && !replies.empty()) {
            replies.front().data[3] = 2;
        }
        return replies;
    });
    REQUIRE_THROWS_AS(hand.force_sensor.get_blocking(1s), ProtocolError);
    REQUIRE(wire->sent().size() == 1);
    REQUIRE(test_support::require_value(hand.force_sensor.get_snapshot()).meta.sequence == good.meta.sequence);
}

TEST_CASE("HOP long FD requests are restricted to sensor data reads", "[comm][o6-hop]") {
    using protocol::hop::range_transaction;
    REQUIRE_THROWS_AS(range_transaction(1, 0x31, 0, 72, {}, false, true), ValidationError);
    REQUIRE_THROWS_AS(range_transaction(1, 0x32, 0, 72, {}, true, true), ValidationError);
    REQUIRE_THROWS_AS(range_transaction(1, 0x32, 0, 72, std::vector<uint8_t>(72), false, true), ValidationError);
    REQUIRE_THROWS_AS(range_transaction(1, 0x32, 0, 6, {}, false, false), ValidationError);
}

TEST_CASE("O6B serves angles between complete HOP finger reads", "[comm][o6b][tactile-scheduling]") {
    const bool fd = GENERATE(false, true);
    auto cfg = config(0x28, fd);
    cfg.model = Model::kO6B;
    cfg.runtime_behavior = RuntimeBehavior::kAuto;
    cfg.command_timeout = 1s;
    cfg.response_timeout = 1s;
    auto firmware = std::make_shared<Firmware>(fd);
    Firmware::put(firmware->info, 0x39, "LHO6B 01.4-00P6-R-B-3-A", 32);
    auto transport = firmware->transport(0x28);
    auto *wire = transport.get();
    std::promise<void> selected, resume;
    auto session = linkerbot::transport::Session::own(std::move(transport));
    HandDevice device(cfg, session);
    device.open();
    REQUIRE(device.get_force(3s).meta.valid); // cache descriptors
    wire->clear_sent();
    wire->on_request(0x28, [&](const auto &request) {
        if (request.data[0] == 0x31 && request.data[1] == 0x6e && request.dlc == 4 && request.data[3] == 1) {
            selected.set_value();
            resume.get_future().wait_for(1s);
        }
        return firmware->handle(request);
    });
    auto tactile = std::async(std::launch::async, [&] { return device.get_force(3s); });
    const auto first = selected.get_future().wait_for(1s);
    auto command = device.set_angles({1, 2, 3, 4, 5, 6});
    resume.set_value();
    REQUIRE(first == std::future_status::ready);
    REQUIRE(command.wait_for(1s));
    REQUIRE(command.stage() == CommandStage::kAcknowledged);
    REQUIRE(tactile.get().meta.valid);
    const auto frames = wire->sent();
    const auto position = std::find_if(frames.begin(), frames.end(), [](const auto &m) { return m.data[0] == 1; });
    REQUIRE(position != frames.end());
    REQUIRE(position != frames.begin());
    const auto &last_read = *std::prev(position);
    CHECK(last_read.dlc == 3);
    CHECK(last_read.data[0] == 0x32);
    CHECK(last_read.data[1] == (fd ? 0 : 5));
    CHECK(last_read.data[2] == (fd ? 8 : 3));
    const auto next = std::find_if(position, frames.end(), [](const auto &m) { return m.data[0] == 0x31; });
    REQUIRE(next != frames.end());
    CHECK(next->dlc == 4);
    CHECK(next->data[3] == 2);
    device.close();
    session->close();
}

TEST_CASE("O6 HOP unified dynamic force capabilities polling stream and recover", "[comm][o6-hop]") {
    auto firmware = std::make_shared<Firmware>(true);
    HandDevice device(config(), [firmware] { return firmware->transport(); });
    device.open();

    const auto force = device.get_force({"fn", "fns", "fts", "fds"}, 2s);
    REQUIRE(force.field("fn"));
    REQUIRE(force.field("fns"));
    REQUIRE(force.field("fts"));
    REQUIRE(device.get_capabilities().force_field("fns").supported == true);

    auto handle = device.set_angles({7, 8, 9, 10, 11, 12});
    REQUIRE(handle.wait_for(1s));
    REQUIRE(handle.stage() == CommandStage::kAcknowledged);

    auto stream = device.stream_handle();
    device.start_polling({{TelemetrySemantic::kAngles, 10ms},
                          {TelemetrySemantic::kConfiguredAccelerations, 20ms},
                          {TelemetrySemantic::kStallThresholds, 20ms}});
    const auto previous = device.get_snapshot();
    const auto next = device.wait_for_snapshot(previous, 500ms);
    REQUIRE(test_support::require_value(next.angles).meta.valid);

    device.recover();
    REQUIRE(device.is_open());
    REQUIRE(test_support::require_value(device.get_identity()).device_uid.has_value());
    REQUIRE(device.get_angles().raw == std::vector<double>{7, 8, 9, 10, 11, 12});
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        REQUIRE(firmware->position_writes == 2);
    }

    device.stop_polling();
    device.stop_stream();
    device.close();
}

TEST_CASE("O6 HOP shares a bus without routing one hand to another", "[comm][o6-hop]") {
    auto right = std::make_shared<Firmware>(true);
    auto left = std::make_shared<Firmware>(true);
    Firmware::put(left->info, 0xf1, "LEFT", 8);
    Firmware::put(left->info, 0x39, "LHO6-03.3-633-L-B-1-D", 32);
    auto transport = right->transport(1);
    auto *fake = transport.get();
    fake->on_request(2, [left](const auto &request) { return left->handle(request); });
    auto session = linkerbot::transport::Session::own(std::move(transport));

    auto cfg_right = config(1, true);
    auto cfg_left = config(2, true);
    cfg_left.side = HandSide::kLeft;
    HandDevice hand_right(cfg_right, session);
    HandDevice hand_left(cfg_left, session);
    hand_right.open();
    hand_left.open();

    REQUIRE(hand_right.set_angles({1, 2, 3, 4, 5, 6}).wait_for(1s));
    REQUIRE(hand_left.set_angles({101, 102, 103, 104, 105, 106}).wait_for(1s));
    REQUIRE(hand_right.get_angles().raw == std::vector<double>{1, 2, 3, 4, 5, 6});
    REQUIRE(hand_left.get_angles().raw == std::vector<double>{101, 102, 103, 104, 105, 106});

    hand_right.close();
    REQUIRE(fake->close_calls() == 0);
    REQUIRE(hand_left.get_angles().raw[0] == 101);
    hand_left.close();
    session->close();
}

namespace {
    using linkerbot::can::FakeTransport;
    using linkerbot::can::Message;

    [[nodiscard]] size_t count_prefix(const std::vector<Message> &sent, std::initializer_list<uint8_t> prefix,
                                      std::optional<bool> fd = std::nullopt) {
        size_t count = 0;
        for (const auto &message : sent) {
            if (message.dlc < prefix.size()) {
                continue;
            }
            bool match = true;
            size_t index = 0;
            for (const auto byte : prefix) {
                if (message.data[index++] != byte) {
                    match = false;
                    break;
                }
            }
            if (match && (!fd || message.is_fd == *fd)) {
                ++count;
            }
        }
        return count;
    }

    [[nodiscard]] size_t count_config_writes(const std::vector<Message> &sent) {
        size_t count = 0;
        for (const auto &message : sent) {
            if (message.dlc >= 4 && message.data[0] == 0x35) {
                ++count;
            }
        }
        return count;
    }

    struct OpenedHop {
        std::vector<linkerbot::can::Message> sent; // survives automatic close on a wire change
        std::shared_ptr<Firmware> firmware;
        FakeTransport *transport = nullptr;
        std::unique_ptr<HandDevice> device;

        OpenedHop(bool can_fd, uint32_t id, RuntimeBehavior policy = RuntimeBehavior::kNative)
            : firmware(std::make_shared<Firmware>(can_fd)) {
            auto cfg = config(id, can_fd);
            cfg.runtime_behavior = policy;
            device = std::make_unique<HandDevice>(cfg, [this, id] {
                auto next = firmware->transport(id);
                transport = next.get();
                return next;
            });
            device->open();
            transport->clear_sent();
            transport->on_request(id, [this](const auto &frame) {
                sent.push_back(frame);
                return firmware->handle(frame);
            });
        }
    };

    void install_classic_o6(FakeTransport *transport) {
        const std::string code = "LHO6-1-123-L";
        transport->on_request(0x28, [code](const Message &request) {
            if (request.data[0] == 0xC0) {
                std::vector<Message> replies;
                for (int chunk = 0; chunk < 4; ++chunk) {
                    Message reply{};
                    reply.id = request.id;
                    reply.dlc = 8;
                    reply.data[0] = 0xC0;
                    reply.data[1] = static_cast<uint8_t>(chunk);
                    for (size_t index = 0; index < 6; ++index) {
                        const auto offset = static_cast<size_t>(chunk) * 6 + index;
                        reply.data[index + 2] = offset < code.size() ? static_cast<uint8_t>(code[offset]) : uint8_t{0};
                    }
                    replies.push_back(reply);
                }
                return replies;
            }
            if (request.data[0] == 0xC1 || request.data[0] == 0xC2 || request.data[0] == 0xC4) {
                Message reply{};
                reply.id = request.id;
                reply.dlc = 4;
                reply.data[0] = request.data[0];
                reply.data[1] = 1;
                reply.data[2] = 2;
                reply.data[3] = 3;
                return std::vector<Message>{reply};
            }
            Message reply{};
            reply.id = request.id;
            reply.dlc = 7;
            reply.data[0] = request.data[0];
            for (size_t index = 1; index < 7; ++index) {
                reply.data[index] = request.dlc > index ? request.data[index] : uint8_t{64};
            }
            return std::vector<Message>{reply};
        });
    }
} // namespace

TEST_CASE("O6 HOP reads and switches CAN interface mode", "[comm][o6-hop]") {
    const auto hop = declared_capabilities(config(0x123, true));
    REQUIRE(hop.operations.read_can_configuration);
    REQUIRE(hop.operations.write_can_configuration);
    REQUIRE(declared_capabilities(config(0x045, false)).operations.write_can_configuration);
    REQUIRE_FALSE(declared_capabilities(Model::kO6, HandSide::kRight).operations.read_can_configuration);
    REQUIRE_FALSE(declared_capabilities(Model::kO6, HandSide::kRight).operations.write_can_configuration);

    SECTION("a previous configuration preflight cannot change a reopened connection") {
        OpenedHop opened(true, 0x123);
        const auto previous = opened.device->verified_generation();
        opened.device->close();
        opened.device->open();
        REQUIRE(opened.device->verified_generation() != previous);
        opened.transport->clear_sent();
        REQUIRE_THROWS_AS(opened.device->write_can_configuration(6, {1}, 1s, previous), DeviceNotReadyError);
        for (auto op : {DeviceOperation::kSaveParameters, DeviceOperation::kCalibrate, DeviceOperation::kEnable,
                        DeviceOperation::kDisable, DeviceOperation::kClearFaults}) {
            REQUIRE_THROWS_AS(opened.device->submit_operation_if_current(previous, op), DeviceNotReadyError);
        }
        REQUIRE(opened.transport->sent().empty());
        REQUIRE(opened.device->is_open());
    }
    SECTION("delayed preflight shares one budget and leaves the unmodified wire open") {
        const auto policy = GENERATE(RuntimeBehavior::kAuto, RuntimeBehavior::kNative);
        OpenedHop opened(true, 0x123, policy);
        std::atomic<unsigned> writes{0};
        opened.transport->on_request(0x123, [&](const auto &frame) {
            if (frame.data[0] == 0x35) {
                ++writes;
            }
            std::this_thread::sleep_for(40ms);
            return opened.firmware->handle(frame);
        });
        REQUIRE_THROWS_AS(opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, true, 60ms), TimeoutError);
        REQUIRE(opened.device->is_open());
        opened.device->close();
        REQUIRE(writes.load() == 0);
    }
    SECTION("one direct BRS write retires the selected generation") {
        const auto policy = GENERATE(RuntimeBehavior::kAuto, RuntimeBehavior::kNative);
        OpenedHop opened(true, 0x123, policy);
        opened.device->write_can_configuration(7, {1}, 1s);
        REQUIRE_FALSE(opened.device->is_open());
        REQUIRE(count_prefix(opened.sent, {0x35, 7, 1, 1}, true) == 1);
    }
    SECTION("read budgets include admission while a mode check owns exclusive I/O") {
        std::promise<void> started, release;
        auto ready = started.get_future();
        auto resume = release.get_future().share();
        std::atomic<bool> first{true};
        OpenedHop opened(true, 0x123);
        opened.transport->on_request(0x123, [&](const auto &frame) {
            if (first.exchange(false)) {
                started.set_value();
                (void)resume.wait_for(1s);
            }
            return opened.firmware->handle(frame);
        });
        auto check = std::async(std::launch::async, [&] {
            return opened.device->set_can_interface_mode(HopCanInterfaceMode::kCanFd, false, 2s);
        });
        REQUIRE(ready.wait_for(1s) == std::future_status::ready);
        CHECK_THROWS_AS(opened.device->get_angles(10ms), TimeoutError);
        CHECK_THROWS_AS(opened.device->get_can_configuration(10ms), TimeoutError);
        CHECK_THROWS_AS(opened.device->get_sensor_info(10ms), TimeoutError);
        CHECK_THROWS_AS(opened.device->get_force(10ms), TimeoutError);
        CHECK_THROWS_AS(opened.device->get_device_info(10ms), TimeoutError);
        release.set_value();
        REQUIRE_FALSE(check.get().write_sent);
        REQUIRE(opened.transport->sent().size() == 2);
        REQUIRE(opened.device->get_angles(1s).raw.size() == 6);
    }
    SECTION("CAN FD read") {
        OpenedHop opened(true, 0x123);
        const auto configuration = opened.device->get_can_configuration();
        REQUIRE(configuration.request_id == 0x123);
        REQUIRE(configuration.response_id() == 0x523);
        REQUIRE(configuration.interface_mode == HopCanInterfaceMode::kCanFd);
        REQUIRE_FALSE(configuration.brs);
        REQUIRE(configuration.nominal_bitrate == 1000000);
        REQUIRE(configuration.data_bitrate == 5000000);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0xB5, 0x00, 0x02}, true) == 1);
        REQUIRE(count_prefix(sent, {0xB5, 0x06, 0x04}, true) == 1);
    }
    SECTION("CAN 2.0 read") {
        OpenedHop opened(false, 0x045);
        const auto configuration = opened.device->get_can_configuration();
        REQUIRE(configuration.request_id == 0x045);
        REQUIRE(configuration.interface_mode == HopCanInterfaceMode::kCan20);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0xB5, 0x00, 0x02}, false) == 1);
        REQUIRE(count_prefix(sent, {0xB5, 0x06, 0x04}, false) == 1);
        for (const auto &message : sent) {
            REQUIRE_FALSE(message.is_fd);
            REQUIRE(message.dlc <= 8);
        }
    }
    SECTION("mode write stays on CAN FD until reboot and accepts flash completion 0x01") {
        OpenedHop opened(true, 0x123);
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, true);
        REQUIRE(result.write_sent);
        REQUIRE(result.saved_to_flash);
        REQUIRE(result.active_wire_is_fd);
        REQUIRE_FALSE(result.active_format_changed);
        REQUIRE(result.before.interface_mode == HopCanInterfaceMode::kCanFd);
        REQUIRE(result.after.interface_mode == HopCanInterfaceMode::kCan20);
        REQUIRE(result.after.brs == result.before.brs);
        REQUIRE(result.after.nominal_bitrate == result.before.nominal_bitrate);
        REQUIRE(result.after.data_bitrate == result.before.data_bitrate);
        REQUIRE(opened.device->is_open());
        REQUIRE(opened.device->get_angles().raw.size() == 6);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0x35, 0x06, 0x01, 0x01}, true) == 1);
        REQUIRE(count_prefix(sent, {0x35, 0x1E, 0x01, 0x01}, true) == 1);
    }
    SECTION("stop polling before switching, even on a previously selected mode") {
        OpenedHop opened(true, 0x123);
        opened.device->start_polling();
        REQUIRE_THROWS_AS(opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20), LifecycleError);
        opened.device->stop_polling();
        REQUIRE(opened.device->is_open());
        REQUIRE(count_config_writes(opened.transport->sent()) == 0);
    }
    SECTION("firmware switches to classic CAN immediately and flash completion may be 0x00") {
        OpenedHop opened(true, 0x123);
        opened.firmware->switch_wire_immediately = true;
        opened.firmware->override_save_ack = true;
        opened.firmware->save_ack = 0x00;
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, true);
        REQUIRE(result.write_sent);
        REQUIRE(result.saved_to_flash);
        REQUIRE_FALSE(result.active_wire_is_fd);
        REQUIRE(result.active_format_changed);
        REQUIRE(result.after.interface_mode == HopCanInterfaceMode::kCan20);
        REQUIRE_FALSE(opened.device->is_open());
        REQUIRE_THROWS_AS(opened.device->get_angles(), linkerbot::hand::DeviceNotReadyError);
        const auto &sent = opened.sent;
        REQUIRE(count_prefix(sent, {0x35, 0x06, 0x01, 0x01}, true) == 1);
        REQUIRE(count_prefix(sent, {0x35, 0x1E, 0x01, 0x01}, false) == 1);
    }
    SECTION("classic host writes CAN FD mode once and keeps the current wire") {
        OpenedHop opened(false, 0x045);
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCanFd, true);
        REQUIRE(result.write_sent);
        REQUIRE(result.saved_to_flash);
        REQUIRE_FALSE(result.active_wire_is_fd);
        REQUIRE_FALSE(result.active_format_changed);
        REQUIRE(result.after.interface_mode == HopCanInterfaceMode::kCanFd);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0x35, 0x06, 0x01, 0x02}, false) == 1);
        REQUIRE(count_prefix(sent, {0x35, 0x1E, 0x01, 0x01}, false) == 1);
    }
    SECTION("an already selected mode is not written again") {
        OpenedHop opened(true, 0x123);
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCanFd, true);
        REQUIRE_FALSE(result.write_sent);
        REQUIRE(result.saved_to_flash);
        REQUIRE_FALSE(result.active_format_changed);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0x35, 0x06, 0x01}) == 0);
        REQUIRE(count_prefix(sent, {0x35, 0x1E, 0x01, 0x01}, true) == 1);
    }
    SECTION("classic CAN is rejected while BRS is enabled") {
        OpenedHop opened(true, 0x123);
        opened.firmware->registers[o6::hop::kMiConfig][7] = 1;
        REQUIRE_THROWS_AS(opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, true), ValidationError);
        REQUIRE(count_config_writes(opened.transport->sent()) == 0);
    }
    SECTION("an unconfirmed wire change closes the old facade without retrying the write") {
        OpenedHop opened(true, 0x123);
        opened.transport->on_request(0x123, [&](const auto &frame) {
            opened.sent.push_back(frame);
            auto reply = opened.firmware->handle(frame);
            if (frame.data[0] == 0x35 && frame.data[1] == 0x06) {
                opened.firmware->no_reply = true;
            }
            return reply;
        });
        REQUIRE_THROWS_AS(opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, false, 40ms),
                          TimeoutError);
        REQUIRE_FALSE(opened.device->is_open());
        REQUIRE(count_prefix(opened.sent, {0x35, 0x06, 0x01, 0x01}) == 1);
        REQUIRE_THROWS_AS(opened.device->get_angles(), DeviceNotReadyError);
    }
    SECTION("a missed mode ACK is verified once on the new wire format") {
        OpenedHop opened(true, 0x123);
        opened.firmware->switch_wire_immediately = true;
        opened.firmware->drop_mode_write_reply = true;
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, false, 100ms);
        REQUIRE(result.write_sent);
        REQUIRE_FALSE(result.saved_to_flash);
        REQUIRE(result.active_format_changed);
        REQUIRE_FALSE(result.active_wire_is_fd);
        REQUIRE_FALSE(opened.device->is_open());
        REQUIRE(count_prefix(opened.sent, {0x35, 0x06, 0x01, 0x01}) == 1);
    }
}

TEST_CASE("classic O6 rejects CAN configuration before any frame", "[comm][o6-hop]") {
    FakeTransport *transport = nullptr;
    HandDeviceConfig cfg;
    cfg.model = Model::kO6;
    cfg.side = HandSide::kLeft;
    cfg.interface_name = "fake0";
    HandDevice device(cfg, [&] {
        auto next = std::make_unique<FakeTransport>();
        transport = next.get();
        install_classic_o6(transport);
        return next;
    });
    device.open();
    transport->clear_sent();
    REQUIRE_THROWS_AS(device.get_can_configuration(), UnsupportedOperationError);
    REQUIRE(transport->sent().empty());
    REQUIRE_THROWS_AS(device.set_can_interface_mode(HopCanInterfaceMode::kCan20, true), UnsupportedOperationError);
    REQUIRE(transport->sent().empty());
    device.close();
}
