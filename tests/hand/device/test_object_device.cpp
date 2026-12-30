#include "hand/support/optional_value.hpp"
#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/hand/a30/protocol.hpp>
#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/l30_z/protocol.hpp>
#include <linkerbot/hand/l6/hop_protocol.hpp>
#include <linkerbot/hand/o30/v25.hpp>
#include <linkerbot/hand/protocol/fault_flags.hpp>
#include <linkerbot/hand/protocol/hop_sensors.hpp>
#include <linkerbot/hand/protocol/modbus_registers.hpp>
#include <utility>

using namespace linkerbot::hand;
using namespace std::chrono_literals;

namespace {
    using linkerbot::can::FakeTransport;
    using linkerbot::can::Message;
    namespace z = l30_z::protocol;
    namespace hop = linkerbot::hand::protocol::hop;

    std::vector<Message> object_reply(const Message &request, bool mapped, std::string model = "A30") {
        auto reply = request;
        reply.id |= 0x400;
        const auto mi = hop::mi_of(request.data[0]);
        const auto offset = request.data[1];
        const auto count = request.data[2];
        reply.dlc = request.is_fd ? hop::canfd_wire_bytes(3 + count) : 3 + count;
        if (mi == 0x41) {
            std::string identity(249, '\0');
            identity.replace(0, model.size(), model);
            identity.replace(0x39, 5, "12345");
            identity.replace(0x59, 3, "HOP");
            identity.replace(0x61, 5, "0.0.4");
            identity.replace(0x69, 5, "1.0.0");
            identity.replace(0xa1, 5, "1.2.3");
            identity.replace(0xf1, 4, "left");
            std::copy_n(identity.begin() + offset, count, reply.data.begin() + 3);
        } else if (mi == 0x35 && offset == 0) {
            reply.data[3] = 2;
            reply.data[4] = 0;
        } else if (mi == 0x35 && offset == 6) {
            reply.data[3] = 1;
            reply.data[4] = 0;
            reply.data[5] = reply.data[6] = 1;
        } else if (mi == 0) {
            reply.data[3] = mapped ? 1 : 0;
        } else if (mi == 1) {
            for (size_t i = 0; i < count; ++i) {
                reply.data[3 + i] = static_cast<uint8_t>(offset + i + (request.dlc > 3 ? 1 : 0));
            }
        }
        return {reply};
    }

    void require_ack(CommandHandle handle) {
        REQUIRE(handle.wait_for(2s));
        if (handle.error()) {
            std::rethrow_exception(handle.error());
        }
        REQUIRE(handle.stage() == CommandStage::kAcknowledged);
    }
}

TEST_CASE("A30 accepts only verified physical slots and publishes device feedback", "[comm][object-profile]") {
    for (bool classic : {false, true}) {
        for (auto behavior : {RuntimeBehavior::kNative, RuntimeBehavior::kPython}) {
            CAPTURE(classic, static_cast<int>(behavior));
            HandDeviceConfig config;
            config.model = Model::kA30;
            config.address = 2;
            config.side = HandSide::kLeft;
            config.interface_name = "fake0";
            config.runtime_behavior = behavior;
            config.a30_classic_can = classic;
            config.command_timeout = 1s;
            config.transaction_timeout = 1s;
            FakeTransport *wire = nullptr;
            HandDevice device(config, [&] {
                auto transport = std::make_unique<FakeTransport>();
                wire = transport.get();
                wire->on_request(2, [](const Message &request) { return object_reply(request, false); });
                return transport;
            });
            device.open();
            if (behavior == RuntimeBehavior::kPython) {
                const auto initial = device.get_snapshot();
                CHECK(initial.stall_detection_times);
                CHECK(initial.stall_thresholds);
                CHECK(initial.stall_hold_currents);
            }
            auto angles = device.get_angles(1s);
            REQUIRE(angles.raw.size() == 21);
            REQUIRE(angles.raw.at(1) == 5);
            wire->clear_sent();
            require_ack(device.set_angles(std::vector<int32_t>(21, 17)));
            auto sent = wire->sent();
            REQUIRE(sent.size() == (classic ? 8 : 1));
            REQUIRE(sent.front().data[3] == 17);
            REQUIRE(sent.front().data[4] == 0);
            auto snapshot = device.get_snapshot();
            REQUIRE(test_support::require_value(snapshot.angles).raw.at(1) == 6);
            REQUIRE(test_support::require_value(snapshot.angles).meta.delivery == TelemetryDelivery::kCommandResponse);
            REQUIRE(snapshot.joints.at(1).angle_raw == 6);
            REQUIRE(device.get_configured_angles(1s).raw.at(1) == 5);
            require_ack(device.set_voltage_limits(std::vector<double>(21, 10)));
            REQUIRE(wire->sent().back().data[0] == 0x85);
            REQUIRE(device.get_temperature_limits(1s).raw.size() == 21);
            device.close();
        }
    }
}

TEST_CASE("A30 rejects unsupported mapping before baseline I/O", "[comm][object-profile]") {
    HandDeviceConfig config;
    config.model = Model::kA30;
    config.side = HandSide::kLeft;
    config.address = 2;
    config.interface_name = "fake0";
    std::atomic<unsigned> accessed{0};
    HandDevice device(config, [&] {
        auto wire = std::make_unique<FakeTransport>();
        wire->on_request(2, [&](const Message &request) {
            const auto mi = hop::mi_of(request.data[0]);
            if (mi != 0x41 && mi != 0) {
                ++accessed;
            }
            return object_reply(request, true);
        });
        return wire;
    });
    REQUIRE_THROWS_AS(device.open(), UnsupportedOperationError);
    REQUIRE(accessed == 0);
}

TEST_CASE("L30 torque control keeps ACK counters independent and never echoes position", "[comm][object-profile]") {
    HandDeviceConfig config;
    config.model = Model::kL30;
    config.l30_protocol = L30Protocol::kTorque;
    config.interface_name = "fake0";
    config.address = 6;
    config.command_timeout = 1s;
    FakeTransport *wire = nullptr;
    HandDevice device(config, [&] {
        auto transport = std::make_unique<FakeTransport>();
        wire = transport.get();
        auto reply = [](const Message &request) {
            const auto command = static_cast<uint8_t>(request.id >> 12);
            const bool write = request.id & z::kWriteBit;
            z::Bytes body;
            if (!write) {
                if (command == z::kAddress) {
                    body = {6, 0};
                }
                if (command == z::kVersion) {
                    body = {1, 2, 3, 4, 5, 6, 7, 8, 9};
                }
                if (command == z::kProduct) {
                    body = {'X', 'Y', 'Z'};
                }
                if (command == z::kPosition) {
                    body.resize(34);
                }
                if (command == z::kFault) {
                    body.resize(17);
                }
            }
            Message response{};
            response.id = request.id | z::kResponseBit;
            response.is_fd = response.is_extended = true;
            response.dlc = hop::canfd_wire_bytes(body.size() + 3);
            response.data[0] = body.size() + 1;
            response.data[1] = request.data[1];
            std::copy(body.begin(), body.end(), response.data.begin() + 3);
            if (!write) {
                return std::vector<Message>{response};
            }
            auto stale = response;
            stale.data[1] ^= 0x10;
            stale.data[2] = 0xf0;
            return std::vector<Message>{stale, response};
        };
        for (auto command : {z::kAddress, z::kVersion, z::kProduct, z::kPosition, z::kFault}) {
            wire->on_request(z::request_id(6, command, false), reply);
        }
        for (auto command : {z::kPosition, z::kTorque, z::kEnable}) {
            wire->on_request(z::request_id(6, command, true), reply);
        }
        return transport;
    });
    device.open();
    wire->clear_sent();
    require_ack(device.set_torques(std::vector<double>(17, -43)));
    require_ack(device.set_angles(std::vector<int32_t>(17, 2)));
    require_ack(device.set_torques(std::vector<double>(17, 55)));
    const auto frames = wire->sent();
    REQUIRE(frames.size() == 3);
    REQUIRE(frames[0].data[1] == 0);
    REQUIRE(frames[0].data[2] == 0xff);
    REQUIRE(frames[0].data[3] == 0xd5);
    REQUIRE(frames[1].data[1] == 0);
    REQUIRE(frames[2].data[1] == 0x10);
    REQUIRE(test_support::require_value(device.get_snapshot().angles).raw.at(0) == 0);
    REQUIRE(device.get_configured_torques().raw.at(0) == 55);
    require_ack(device.enable());
    REQUIRE(wire->sent().at(3).data[2] == 0);
    REQUIRE(wire->sent().at(4).data[2] == 1);
    device.close();
}

TEST_CASE("Modbus only releases the selector after the last validated chunk", "[comm][object-profile]") {
    using namespace linkerbot::hand::modbus;
    MatrixRound round("O6");
    REQUIRE_THROWS_AS(round.matrices(), std::logic_error);
    REQUIRE(round.requests().at(0).address == 18);
    REQUIRE(round.requests().at(1).count == 2);
    REQUIRE_THROWS_AS(round.offer({2, 0xff}), std::invalid_argument);
    round.offer({1, 0xff});
    REQUIRE_FALSE(round.last_chunk());
    REQUIRE(round.requests().front().address == 47);
    REQUIRE(round.requests().front().count == 125);
    REQUIRE_THROWS_AS(round.offer(Words(125, 256)), std::invalid_argument);
    round.offer(Words(125, 3));
    REQUIRE(round.sensor() == 1);
    REQUIRE(round.last_chunk());
    REQUIRE(round.requests().front().address == 172);
    REQUIRE(round.requests().front().count == 100);
    round.offer(Words(100, 4));
    for (uint16_t i = 2; i <= 5; ++i) {
        REQUIRE(round.sensor() == i);
        REQUIRE_FALSE(round.done());
        round.offer({i, 0x11});
        round.offer({i});
    }
    REQUIRE(round.done());
    REQUIRE(round.requests().empty());
    REQUIRE(round.matrices().front().at(8).at(4) == 3);
    REQUIRE(round.matrices().front().at(8).at(5) == 4);
    REQUIRE(round.matrices().back().front().front() == 5);
    REQUIRE_THROWS_AS(round.offer({1}), std::invalid_argument);
    MatrixRound configurable("L20", Shape{4, 5});
    REQUIRE(configurable.requests().at(1).values.front() == 0x45);
    REQUIRE(configurable.requests().at(2).count == 22);
    REQUIRE_THROWS_AS(configurable.offer(Words(21)), std::invalid_argument);
}

TEST_CASE("HOP discoveries wait for the matching selector and all five fingers", "[comm][object-profile]") {
    hop::SensorDiscovery reader(true, false);
    REQUIRE(reader.request().write);
    REQUIRE_THROWS_AS(reader.offer({2}), std::invalid_argument);
    REQUIRE(reader.request().finger == 1);
    for (uint8_t finger = 1; finger <= 5; ++finger) {
        REQUIRE_THROWS_AS(reader.metadata(), std::logic_error);
        reader.offer({finger});
        hop::Bytes prefix(44, 0);
        std::copy_n("NO_SENSOR", 9, prefix.begin());
        reader.offer(prefix);
        REQUIRE(reader.request().si == 108);
        reader.offer({0, 0});
        REQUIRE(reader.last() == (finger == 5));
        reader.offer({finger, 0, 0, 0, 0});
    }
    REQUIRE(reader.done());
    REQUIRE(reader.metadata()[4].type == "NO_SENSOR");
}

TEST_CASE("HOP no-sensor metadata is reused until the connection recovers", "[comm][object-profile]") {
    HandDeviceConfig config;
    config.model = Model::kA30;
    config.address = 2;
    config.side = HandSide::kLeft;
    config.interface_name = "fake0";
    FakeTransport *wire = nullptr;
    HandDevice device(config, [&] {
        auto transport = std::make_unique<FakeTransport>();
        wire = transport.get();
        wire->on_request(2, [selected = uint8_t{0}](const Message &request) mutable {
            if (request.data[0] != 0x31) {
                return object_reply(request, false);
            }
            auto reply = request;
            reply.id |= 0x400;
            reply.dlc = hop::canfd_wire_bytes(3 + request.data[2]);
            if (request.data[1] == 0x6e && request.dlc > 3) {
                selected = request.data[3];
            }
            reply.data[3] = selected;
            if (request.data[1] == 0) {
                std::copy_n("NO_SENSOR", 9, reply.data.begin() + 3);
            } else if (request.data[1] == 108) {
                reply.data[3] = 0;
            }
            return std::vector<Message>{reply};
        });
        return transport;
    });
    device.open();
    wire->clear_sent();

    REQUIRE_THROWS_AS(device.get_force(1s), HandError);
    REQUIRE(wire->sent().size() == 20);
    const auto info = device.get_sensor_info(1s);
    REQUIRE(info.size() == 5);
    for (size_t i = 0; i < info.size(); ++i) {
        CHECK(info[i].selected == i + 1);
        CHECK(info[i].type == "NO_SENSOR");
    }
    REQUIRE(wire->sent().size() == 20);

    device.recover_for(2s);
    wire->clear_sent();
    REQUIRE(device.get_sensor_info(1s).size() == 5);
    REQUIRE(wire->sent().size() == 20);
    REQUIRE_THROWS_AS(device.get_force(1s), HandError);
    REQUIRE(wire->sent().size() == 20);
    device.close();
}

TEST_CASE("HOP page reads preserve order and do not expose incomplete rounds", "[comm][object-profile]") {
    hop::SensorRound::Sensors sensors{};
    sensors[1] = {"OTHER", 259};
    sensors[3] = {"TSSP_YC", 241};
    hop::SensorRound round(sensors, true);
    const auto &requests = round.requests();
    REQUIRE(requests.size() == 5);
    REQUIRE(requests.front().finger == 2);
    REQUIRE(requests[1].mi == 0x32);
    REQUIRE(requests[1].length == 255);
    REQUIRE(requests[2].mi == 0x33);
    REQUIRE(requests[2].si == 0);
    REQUIRE(requests[2].length == 4);
    REQUIRE(requests.back().finger == 4);
    REQUIRE(requests.back().length == 241);
    REQUIRE(requests.back().mi == 0x32);
    REQUIRE_THROWS_AS(round.offer(1, {}), std::invalid_argument);
    for (size_t index = 0; index < requests.size(); ++index) {
        REQUIRE_THROWS_AS(round.payloads(), std::logic_error);
        const auto &request = requests[index];
        if (request.write) {
            REQUIRE_THROWS_AS(round.offer(index, {1}), std::invalid_argument);
        } else {
            REQUIRE_THROWS_AS(round.offer(index, hop::Bytes(request.length - 1)), std::invalid_argument);
        }
        REQUIRE(round.offer(index, hop::Bytes(request.length, request.finger)) == (index + 1 == requests.size()));
    }
    REQUIRE(round.payloads()[0].empty());
    REQUIRE(round.payloads()[1] == hop::Bytes(259, 2));
    REQUIRE(round.payloads()[3] == hop::Bytes(241, 4));
}

TEST_CASE("HOP sensor reads respect page and frame boundaries regardless of vendor", "[comm][object-profile]") {
    hop::SensorRound::Sensors sensors{};
    sensors[0] = {"TSSP_JZG", 72};
    sensors[1] = {"UNKNOWN", 765};
    const hop::SensorRound fd(sensors, true);
    const auto &requests = fd.requests();
    REQUIRE(requests.size() == 6);
    REQUIRE(requests[1].length == 72);
    for (size_t i = 0; i < 3; ++i) {
        REQUIRE(requests[i + 3].mi == 0x32 + i);
        REQUIRE(requests[i + 3].si == 0);
        REQUIRE(requests[i + 3].length == 255);
    }
    sensors[1].second = 766;
    REQUIRE_THROWS_AS(hop::SensorRound(sensors, true), std::invalid_argument);
    sensors[1].second = 0;
    const hop::SensorRound classic(sensors, false);
    REQUIRE(classic.requests().size() == 16);
    REQUIRE(classic.requests().back().si == 70);
    REQUIRE(classic.requests().back().length == 2);
}

TEST_CASE("Classic HOP only accepts bytes from the requested stage", "[comm][object-profile]") {
    hop::ObjectRange range(1, 3, 7, true);
    const auto reads = range.classic_reads();
    REQUIRE(reads.size() == 2);
    REQUIRE(reads.back() == hop::ObjectRange::Header{0x81, 8, 2});
    const auto writes = range.classic_writes({6, 5, 4, 3, 2, 1, 0});
    REQUIRE(writes[0] == hop::Bytes{0x81, 3, 5, 6, 5, 4, 3, 2});
    REQUIRE(writes[1] == hop::Bytes{0x81, 8, 2, 1, 0});
    const hop::Bytes first{0x81, 3, 5, 0, 1, 2, 3, 4};
    const hop::Bytes second{0x81, 8, 2, 5, 6};
    REQUIRE_FALSE(range.offer(second.data(), second.size(), 0));
    REQUIRE(range.offer(first.data(), first.size(), 0));
    REQUIRE(range.stage_complete(0));
    REQUIRE_FALSE(range.stage_complete(1));
    REQUIRE_THROWS_AS(range.assembled(), std::invalid_argument);
    REQUIRE_FALSE(range.offer(first.data(), first.size(), 1));
    REQUIRE(range.offer(second.data(), second.size(), 1));
    REQUIRE(range.assembled() == hop::Bytes{0x81, 3, 7, 0, 1, 2, 3, 4, 5, 6});
}

TEST_CASE("RS485 identity uses the complete profile and only stable reconnect fields", "[object-profile][rs485]") {
    namespace mb = linkerbot::hand::modbus;
    mb::Words block{6, 4, 8, 3, 1, 'L', 3, 0, 0, 3, 1, 3, 0, 4, 1};
    const auto endpoint = test_support::require_value(mb::decode_identity("O6", block));
    CHECK(endpoint.pcb.text == "3.0.0");
    CHECK(endpoint.firmware.text == "3.1.3");
    CHECK(endpoint.mechanical.text == "0.4.1");
    CHECK(endpoint.method == "modbus_direction_register:35");
    CHECK_THROWS_AS(mb::decode_identity("O6", block, IdentitySide::kRight), IdentityMismatchError);
    block[11]++;
    CHECK(test_support::require_value(mb::decode_identity("O6", block)).fingerprint == endpoint.fingerprint);
    block[8]++;
    CHECK(test_support::require_value(mb::decode_identity("O6", block)).fingerprint != endpoint.fingerprint);
    block[5] = 0x14c; // A low-byte 'L' alone is insufficient.
    CHECK_FALSE(mb::decode_identity("O6", block));
    CHECK_THROWS_AS(mb::decode_identity("O6", block, IdentitySide::kLeft), std::invalid_argument);

    mb::Words uid(23);
    const std::string code = "LHL25-03-983-R-B-2-D";
    for (size_t i = 0; i < code.size(); ++i) {
        uid[12 + i / 2] |= static_cast<uint16_t>(code[i]) << (8 * (i % 2));
    }
    const auto factory = test_support::require_value(mb::decode_identity("L20", uid));
    CHECK(factory.side == IdentitySide::kRight);
    CHECK(factory.serial == "983");
    CHECK(factory.sensor == "B");
    CHECK(factory.pcb.text == "raw:00000000");
    uid[15] = 0;
    CHECK_FALSE(mb::decode_identity("L20", uid));
    const auto opaque = test_support::require_value(mb::decode_identity("L20", uid, IdentitySide::kRight));
    CHECK_FALSE(opaque.side);
    CHECK(opaque.fingerprint != factory.fingerprint);
}

TEST_CASE("RS485 register plans distinguish actuator, finger and fault slots", "[object-profile][rs485]") {
    namespace mb = linkerbot::hand::modbus;
    const auto &l20 = mb::profile("L20");
    const auto force = mb::read_request(l20, "force_fns");
    CHECK(force.function == 4);
    CHECK(force.address == 180);
    CHECK(force.count == 5);
    CHECK(mb::decode_read(l20, "force_fns", {5, 4, 3, 2, 1}).front() == 5);
    CHECK_THROWS_AS(mb::decode_read(l20, "force_fns", mb::Words(30)), std::invalid_argument);
    const auto clear = mb::clear_faults_request(l20);
    CHECK(clear.function == 16);
    CHECK(clear.address == 90);
    REQUIRE(clear.values.size() == 30);
    CHECK(std::count(clear.values.begin(), clear.values.end(), 1) == 16);
    CHECK(clear.values.at(5) == 1);
    CHECK(clear.values.at(4) == 0);
    auto words = clear.values;
    words.at(4) = 0xffff; // Ignore reserved slots.
    CHECK(mb::decode_read(l20, "faults", words) == mb::Words(16, 1));
    words.at(5) = 256;
    CHECK_THROWS_AS(mb::decode_read(l20, "faults", words), std::invalid_argument);
    CHECK_THROWS_AS(mb::command_request(l20, "angles", mb::Words(16, 256)), std::invalid_argument);
    for (const auto &model : {"L6", "O6"}) {
        const auto &p = mb::profile(model);
        CHECK(mb::decode_read(p, "faults", mb::Words(6, 0xffff)).front() == 0xffff);
        CHECK_THROWS_AS(mb::clear_faults_request(p), std::invalid_argument);
    }
    const auto &l6 = mb::profile("L6");
    CHECK(mb::read_request(l6, "configured_angles").function == 3);
    CHECK(mb::read_request(l6, "angles").function == 4);
    CHECK(mb::identity_request(l6).address == 154);
}

TEST_CASE("Classic CAN L6 acknowledges all mounted halfwords before publication", "[comm][object-profile]") {
    const std::vector<uint8_t> targets{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
    auto plan = l6::hop::write_joints(2, 0x20, targets, true, false, "angles", false);
    auto replies = plan.frames;
    REQUIRE(replies.size() == 4);
    for (auto &part : replies) {
        REQUIRE_FALSE(part.is_fd);
        REQUIRE(part.dlc <= 8);
        REQUIRE(part.data[2] % 2 == 0);
        part.id |= 0x400;
    }
    using Kind = linkerbot::hand::protocol::ProgressKind;
    CHECK(plan.consume(replies[2]).kind == Kind::pending);
    CHECK(plan.consume(replies[0]).kind == Kind::pending);
    CHECK(plan.consume(replies[2]).kind == Kind::pending);
    auto bad = replies[2];
    bad.data[3] ^= 1;
    REQUIRE_THROWS_AS(plan.consume(bad), ProtocolError);
    CHECK(plan.consume(replies[3]).kind == Kind::pending);
    auto ack = plan.consume(replies[1]);
    REQUIRE(ack.kind == Kind::complete);
    const auto result = l6::hop::project_positions(std::any_cast<std::vector<uint8_t>>(ack.value));
    CHECK(result == std::array<uint16_t, 6>{0x0201, 0x0403, 0x0605, 0x0807, 0x0a09, 0x0c0b});
}

TEST_CASE("V25 and L6 HOP use Classic CAN only on explicit selection", "[comm][object-profile]") {
    for (int profile : {0, 1, 2}) {
        const bool compact = profile != 0;
        CAPTURE(profile);
        HandDeviceConfig config;
        config.model = compact ? Model::kO30 : Model::kL6;
        config.side = HandSide::kLeft;
        config.interface_name = "fake0";
        config.command_timeout = 1s;
        config.transaction_timeout = 1s;
        config.runtime_behavior = profile == 2 ? RuntimeBehavior::kPython : RuntimeBehavior::kNative;
        if (compact) {
            config.o30_classic_can = true;
        } else {
            config.l6_protocol = L6Protocol::kHopV004Can;
            config.address = 2;
        }
        const auto caps = declared_capabilities(config);
        REQUIRE(caps.transport.mtu == 8);
        REQUIRE(caps.transport.kind == TransportKind::kCan);
        FakeTransport *wire = nullptr;
        HandDevice device(config, [&] {
            auto transport = std::make_unique<FakeTransport>();
            wire = transport.get();
            wire->on_request(
                2, [compact](const Message &request) { return object_reply(request, false, compact ? "O30" : "L6"); });
            return transport;
        });
        device.open();
        if (config.runtime_behavior == RuntimeBehavior::kPython) {
            const auto initial = device.get_snapshot();
            CHECK(initial.stall_detection_times);
            CHECK_FALSE(initial.stall_thresholds);
            CHECK(initial.stall_hold_currents);
        }
        const auto angles = device.get_angles(1s);
        REQUIRE(angles.raw.size() == (compact ? 20 : 6));
        CHECK(device.get_can_configuration().request_id == 2);
        const auto mode = device.set_can_interface_mode(HopCanInterfaceMode::kCan20, false);
        CHECK_FALSE(mode.write_sent);
        CHECK_FALSE(mode.active_wire_is_fd);
        if (compact) {
            CHECK(angles.raw.at(1) == 5);
        }
        wire->clear_sent();
        require_ack(device.set_angles(std::vector<int32_t>(angles.raw.size(), compact ? 17 : 1000)));
        const auto sent = wire->sent();
        REQUIRE(sent.size() == (compact ? 5 : 4));
        for (const auto &frame : sent) {
            CHECK_FALSE(frame.is_fd);
            CHECK(frame.id == 2);
            CHECK(frame.dlc <= 8);
        }
        const auto sample = test_support::require_value(device.get_snapshot().angles);
        CHECK(sample.raw.at(1) == (compact ? 6 : 1000));
        device.close();
    }
}

TEST_CASE("O30 V25 orders fault clear before angle writes and checks the firmware", "[comm][object-profile]") {
    const bool classic = GENERATE(false, true);
    const bool modern = GENERATE(false, true);
    CAPTURE(classic, modern);
    HandDeviceConfig config;
    config.model = Model::kO30;
    config.side = HandSide::kLeft;
    config.o30_classic_can = classic;
    config.command_timeout = 300ms;
    config.response_timeout = 100ms;
    FakeTransport *wire = nullptr;
    std::atomic<bool> fail_clear{false};
    HandDevice device(config, [&] {
        auto transport = std::make_unique<FakeTransport>();
        wire = transport.get();
        wire->on_request(2, [&](const Message &request) {
            auto response = object_reply(request, false, "O30");
            if (!modern && request.data[0] == 0x41 && request.data[1] == 0x61) {
                response.front().data[7] = '3';
            }
            if (request.dlc > 3 && request.data[0] == 0x0C && fail_clear) {
                return std::vector<Message>{};
            }
            if (request.dlc > 3 && request.data[0] == 0x35 && request.data[1] == 0x1E) {
                response.front().data[3] = 0; // Flash-save confirmation.
            }
            return response;
        });
        return transport;
    });
    device.open();
    wire->clear_sent();
    require_ack(device.save_parameters());
    REQUIRE(wire->sent().size() == 1);
    REQUIRE(wire->sent()[0].data[0] == 0x35);
    REQUIRE(wire->sent()[0].data[1] == 0x1E);
    REQUIRE(wire->sent()[0].data[3] == 1);
    wire->clear_sent();

    const auto values = std::vector<int32_t>(20, 17);
    if (!modern) {
        REQUIRE_FALSE(device.get_capabilities().operations.clear_faults);
        REQUIRE_FALSE(device.get_capabilities().operations.force_set_angles);
        REQUIRE_THROWS_AS(device.clear_faults(), UnsupportedOperationError);
        REQUIRE_THROWS_AS(device.force_set_angles(values), UnsupportedOperationError);
        REQUIRE(wire->sent().empty());
        return;
    }
    REQUIRE_THROWS_AS(device.force_set_angles(std::vector<int32_t>(20, 256)), ValidationError);
    REQUIRE(wire->sent().empty());
    const size_t ranges = classic ? 5U : 1U;
    auto verify_ranges = [&](const std::vector<Message> &sent, size_t start, std::pair<uint8_t, uint8_t> payload) {
        const auto [mi, target] = payload;
        std::vector<uint8_t> bytes;
        const auto width = classic ? 5U : 25U;
        for (size_t i = 0; i < ranges; ++i) {
            const auto &request = sent[start + i];
            CHECK(request.is_fd == !classic);
            CHECK_FALSE(request.is_brs);
            CHECK(request.data[0] == mi);
            CHECK(request.data[1] == i * width);
            CHECK(request.data[2] == width);
            bytes.insert(bytes.end(), request.data.begin() + 3, request.data.begin() + 3 + width);
        }
        REQUIRE(bytes.size() == 25);
        for (size_t i = 0; i < bytes.size(); ++i) {
            CHECK(bytes[i] == ((i >= 1 && i <= 4) || i == 15 ? 0 : target));
        }
    };

    require_ack(device.clear_faults());
    const auto clear = wire->sent();
    REQUIRE(clear.size() == ranges);
    verify_ranges(clear, 0, {0x0C, 1});
    wire->clear_sent();

    require_ack(device.force_set_angles(values));
    const auto sent = wire->sent();
    REQUIRE(sent.size() == 2 * ranges);
    verify_ranges(sent, 0, {0x0C, 1});
    verify_ranges(sent, ranges, {0x01, 17});
    CHECK(test_support::require_value(device.get_snapshot().angles).raw[1] == 6); // Response differs from target (17).
    wire->clear_sent();

    fail_clear = true;
    const auto failed = device.force_set_angles(values);
    REQUIRE(failed.wait_for(2s));
    CHECK(failed.stage() == CommandStage::kFailed);
    REQUIRE(wire->sent().size() == 1);
    CHECK(wire->sent()[0].data[0] == 0x0C);
}

TEST_CASE("Named hand faults retain protocol-specific meanings and ordering", "[object-profile][fault-flags]") {
    const auto lookup = [](std::string_view family) -> const FaultProfile & {
        const auto &profiles = fault_profiles();
        const auto it =
            std::find_if(profiles.begin(), profiles.end(), [&](const auto &profile) { return family == profile.name; });
        REQUIRE(it != profiles.end());
        return *it;
    };
    using Codes = std::vector<std::string_view>;
    CHECK(lookup("joint").codes(0x20) == Codes{"unknown_fault"});
    CHECK(lookup("A30").codes(0x20) == Codes{"actuator_reconnected"});
    CHECK(lookup("L6").codes(0x20) == Codes{"motor_over_temperature"});
    CHECK(lookup("servo").codes(0x38) == Codes{"over_current", "load_overload", "unknown_fault"});
    CHECK(lookup("L20 Modbus").codes(0xc2) == Codes{"over_current", "motor_communication_abnormal", "soft_rotor_lock"});
    CHECK(lookup("L20").codes(0).empty());
}
