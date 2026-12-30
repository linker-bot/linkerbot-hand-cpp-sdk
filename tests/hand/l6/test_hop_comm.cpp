#include "hand/support/force_value_assert.hpp"
#include "hand/support/optional_value.hpp"
#include "hop_fixture.hpp"
#include <catch2/catch_test_macros.hpp>
#include <future>
#include <initializer_list>
#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/hand/api/device.hpp>
#include <linkerbot/hand/protocol/tactile.hpp>
#include <optional>
#include <thread>
using namespace linkerbot::hand;
using namespace std::chrono_literals;
using l6_hop_test::config;
using l6_hop_test::Firmware;

TEST_CASE("L6 HOP explicit capabilities preserve classic default", "[comm][l6-hop]") {
    auto cfg = config(0x123);
    const auto profile = declared_capabilities(cfg);
    REQUIRE(profile.validate());
    REQUIRE(profile.transport.kind == TransportKind::kCanFd);
    REQUIRE(profile.transport.request_id == 0x123);
    REQUIRE(profile.transport.response_id == 0x523);
    REQUIRE(profile.joints[0].raw_angle_range.maximum == 65535);
    REQUIRE(profile.command(CommandSemantic::kAngles)->byte_order == ByteOrder::kLittleEndian);
    REQUIRE(profile.force_field("fn").supported == std::nullopt);
    REQUIRE(declared_capabilities(Model::kL6).joints[0].raw_angle_range.maximum == 255);
    REQUIRE_FALSE(profile.supports(DeviceOperation::kClearFaults));
    REQUIRE_FALSE(profile.supports(CommandSemantic::kStallThresholds));
    cfg.model = Model::kO6;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.address = 0x3ff;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.angle_mapping_path = "old.json";
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
    cfg = config();
    cfg.side = HandSide::kUnknown;
    REQUIRE_THROWS_AS(HandDevice(cfg), ValidationError);
}
TEST_CASE("L6 HOP unified open reads u16 values and preserves identity version", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    auto cfg = config(0x123);
    HandDevice device(cfg, [firmware] { return firmware->transport(0x123); });
    REQUIRE(device.get_capabilities().transport.kind == TransportKind::kCanFd);
    device.open();
    REQUIRE(test_support::require_value(device.get_identity()).model == Model::kL6);
    REQUIRE(test_support::require_value(device.get_identity()).protocol_version == "1.0.0");
    REQUIRE(test_support::require_value(device.get_identity()).serial_number == "632");
    REQUIRE(device.get_capabilities().joints[0].raw_angle_range.maximum == 65535);
    REQUIRE(device.get_angles().raw == std::vector<double>{256, 32768, 65535, 0, 1, 513});
    REQUIRE(device.get_angles().percent[2] == 100.0);
    REQUIRE(device.get_faults().statuses[0].known_bits == 0x80);
    REQUIRE(device.get_faults().statuses[0].reserved_bits == 0x30);
    REQUIRE(device.get_currents().raw[0] == 1);
    REQUIRE(device.get_current_limits().raw[5] == 6);
    REQUIRE(device.get_configured_speeds().meta.origin == TelemetryValueOrigin::kDeviceConfigured);
    REQUIRE(device.get_temperatures().raw[0] == 1);
    REQUIRE_THROWS_AS(device.set_stall_thresholds({1, 1, 1, 1, 1, 1}), UnsupportedOperationError);
    REQUIRE_THROWS_AS(device.clear_faults(), UnsupportedOperationError);
    const auto snapshot = device.get_snapshot();
    REQUIRE(snapshot.joints.size() == 6);
    REQUIRE(snapshot.joints[0].angle_raw == 256);
    const auto before_sequence = device.get_angles().meta.sequence;
    auto set = device.set_angles({65535, 256, 513, 32768, 1, 0});
    REQUIRE(set.wait_for(1s));
    REQUIRE(set.stage() == CommandStage::kAcknowledged);
    REQUIRE(set.sent_frames() == 2);
    REQUIRE(test_support::require_value(device.get_snapshot().angles).meta.sequence > before_sequence);
    REQUIRE(device.get_angles().raw == std::vector<double>{65535, 256, 513, 32768, 1, 0});
    auto percent = device.set_percent_angles({0, 100, 50, 25, 75, 0});
    REQUIRE(percent.wait_for(1s));
    REQUIRE(percent.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_angles().raw == std::vector<double>{0, 65535, 32768, 16384, 49151, 0});
    auto speed = device.set_speeds({1, 2, 3, 4, 5, 255});
    REQUIRE(speed.wait_for(1s));
    REQUIRE(speed.stage() == CommandStage::kAcknowledged);
    auto current = device.set_current_limits({255, 2, 3, 4, 5, 6});
    REQUIRE(current.wait_for(1s));
    REQUIRE(current.stage() == CommandStage::kAcknowledged);
    REQUIRE(device.get_current_limits().raw[0] == 255);
    auto saved = device.save_parameters();
    REQUIRE(saved.wait_for(1s));
    REQUIRE(saved.stage() == CommandStage::kAcknowledged);
    device.close();
    REQUIRE(device.get_capabilities().joints[0].raw_angle_range.maximum == 65535);
}
TEST_CASE("L6 HOP angle command waits for both mounted replies", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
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
    device.close();
    session->close();
}
TEST_CASE("L6 HOP failed partial response preserves last complete sample", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    HandDevice device(config(), [firmware] { return firmware->transport(); });
    device.open();
    const auto before = test_support::require_value(device.get_snapshot().angles).raw;
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        firmware->short_tail = true;
    }
    auto handle = device.set_angles({1, 2, 3, 4, 5, 6});
    REQUIRE(handle.wait_for(1s));
    REQUIRE(handle.stage() == CommandStage::kFailed);
    REQUIRE(handle.error());
    REQUIRE(test_support::require_value(device.get_snapshot().angles).raw == before);
    device.close();
}
TEST_CASE("L6 HOP identity rejects wrong model side and protocol", "[comm][l6-hop]") {
    for (int scenario = 0; scenario < 3; ++scenario) {
        auto firmware = std::make_shared<Firmware>();
        if (scenario == 0) {
            Firmware::put(firmware->info, 0, "O30", 16);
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
TEST_CASE("L6 HOP descriptor touch supports aliases reserved data and all banks", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    auto transport = firmware->transport();
    auto *fake = transport.get();
    l6::HopL6 hand(l6::Side::kRight, std::move(transport));
    const auto sample = hand.force_sensor.get_blocking(2s);
    REQUIRE(sample.meta.valid);
    REQUIRE(sample.sensor_info.size() == 5);
    REQUIRE(sample.sensor_info[0].rows == 2);
    REQUIRE(sample.sensor_info[0].columns == 2);
    REQUIRE(sample.sensor_info[2].total_length == 0);
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(sample.field("fns")->raw[0], {42}));
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(sample.field("fns")->raw[1], {9}));
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(sample.field("fts")->raw[1], {-2}));
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(sample.field("fds")->raw[1], {45}));
    REQUIRE(linkerbot::hand::force_test_support::force_values_equal(sample.field("fn")->raw[0], {1, 2, 3, 4}));
    REQUIRE(test_support::require_value(sample.field("fn")->raw[4]).size() == 260);
    REQUIRE(linkerbot::hand::force_test_support::force_points_equal(sample.field("xyz")->raw[3],
                                                                    std::vector<std::array<double, 3>>{{1, 2, 3}}));
    fake->clear_sent();
    REQUIRE(hand.force_sensor.get_blocking(2s).meta.valid);
    std::vector<std::array<uint8_t, 3>> reads;
    for (const auto &req : fake->sent()) {
        if (req.dlc == 3) {
            reads.push_back({req.data[0], req.data[1], req.data[2]});
        }
    }
    REQUIRE(reads == std::vector<std::array<uint8_t, 3>>{
                         {0x32, 0, 8}, {0x32, 0, 8}, {0x32, 0, 12}, {0x32, 0, 255}, {0x33, 0, 255}, {0x34, 0, 10}});
    const auto old = test_support::require_value(hand.force_sensor.get_snapshot()).field("fn")->raw;
    fake->on_request(1, [firmware](const auto &request) {
        auto replies = firmware->handle(request);
        if (request.data[0] == 0x33 && !replies.empty()) {
            replies.pop_back();
        }
        return replies;
    });
    REQUIRE_THROWS_AS(hand.force_sensor.get_blocking(200ms), TimeoutError);
    REQUIRE(test_support::require_value(hand.force_sensor.get_snapshot()).field("fn")->raw == old);
    hand.stop();
}
TEST_CASE("L6 HOP unified dynamic force capabilities and polling stream", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    HandDevice device(config(), [firmware] { return firmware->transport(); });
    device.open();
    const auto force = device.get_force({"fn", "fns", "fts", "fds"}, 2s);
    REQUIRE(force.field("fn"));
    REQUIRE(force.field("fns"));
    REQUIRE(force.field("fts"));
    REQUIRE(device.get_capabilities().force_field("fns").supported == true);
    auto stream = device.stream_handle();
    device.start_polling({{TelemetrySemantic::kAngles, 10ms}, {TelemetrySemantic::kConfiguredSpeeds, 20ms}});
    const auto previous = device.get_snapshot();
    const auto next = device.wait_for_snapshot(previous, 500ms);
    REQUIRE(test_support::require_value(next.angles).meta.valid);
    device.stop_polling();
    device.stop_stream();
    device.close();
}
TEST_CASE("L6 HOP close cancels commands and borrowed session survives", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    auto transport = firmware->transport();
    auto *fake = transport.get();
    auto session = linkerbot::transport::Session::own(std::move(transport));
    HandDevice device(config(), session);
    device.open();
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        firmware->hold_tail = true;
    }
    auto handle = device.set_angles({1, 2, 3, 4, 5, 6});
    (void)handle.wait_for(10ms);
    device.close();
    REQUIRE(handle.done());
    REQUIRE(handle.stage() == CommandStage::kFailed);
    REQUIRE(fake->close_calls() == 0);
    session->close();
}
TEST_CASE("L6 HOP recover verifies identity and never replays targets", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    HandDevice device(config(), [firmware] { return firmware->transport(); });
    device.open();
    auto handle = device.set_angles({7, 8, 9, 10, 11, 12});
    REQUIRE(handle.wait_for(1s));
    device.start_polling({{TelemetrySemantic::kAngles, 20ms}});
    device.recover();
    REQUIRE(device.is_open());
    REQUIRE(test_support::require_value(device.get_identity()).device_uid.has_value());
    REQUIRE(device.get_capabilities().joints[0].raw_angle_range.maximum == 65535);
    REQUIRE(device.get_angles().raw == std::vector<double>{7, 8, 9, 10, 11, 12});
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        REQUIRE(firmware->position_writes == 2);
    }
    device.stop_polling();
    device.close();
}
TEST_CASE("L6 HOP tactile malformed and nonfinite payloads fail", "[comm][l6-hop]") {
    for (int scenario = 0; scenario < 5; ++scenario) {
        auto firmware = std::make_shared<Firmware>();
        if (scenario == 0) {
            firmware->bad_selected = true;
        }
        if (scenario == 1) {
            firmware->invalid_mask = true;
        }
        if (scenario == 2) {
            firmware->sensors[0].descriptor = "Fn_BAD_4";
        }
        if (scenario == 3) {
            firmware->sensors[0] = {"Fn_F32_1", {0, 0, 128, 127}, 1, 1};
        }
        if (scenario == 4) {
            firmware->bad_length = true;
        }
        l6::HopL6 hand(l6::Side::kRight, firmware->transport());
        REQUIRE_THROWS_AS(hand.force_sensor.get_blocking(200ms), ProtocolError);
        REQUIRE_FALSE(hand.force_sensor.get_snapshot());
    }
}

TEST_CASE("L6 HOP timed out replies cannot complete a later request", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    auto transport = firmware->transport();
    auto *fake = transport.get();
    auto cfg = config();
    cfg.command_timeout = 40ms;
    auto session = linkerbot::transport::Session::own(std::move(transport));
    HandDevice device(cfg, session);
    device.open();
    const auto previous = test_support::require_value(device.get_snapshot().angles).raw;
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        firmware->hold_tail = true;
    }
    const auto handle = device.set_angles({1, 2, 3, 4, 5, 6});
    REQUIRE(handle.wait_for(1s));
    REQUIRE(handle.stage() == CommandStage::kFailed);
    REQUIRE(handle.error());
    std::optional<linkerbot::can::Message> late;
    {
        std::lock_guard<std::mutex> lock(firmware->mutex);
        late = firmware->held;
    }
    REQUIRE(late);
    fake->inject(test_support::require_value(late));
    REQUIRE_THROWS(device.get_angles(50ms));
    REQUIRE(test_support::require_value(device.get_snapshot().angles).raw == previous);
    device.close();
    session->close();
}

TEST_CASE("L6 HOP shares a bus without routing one hand to another", "[comm][l6-hop]") {
    auto right = std::make_shared<Firmware>();
    auto left = std::make_shared<Firmware>();
    Firmware::put(left->info, 0xf1, "LEFT", 8);
    Firmware::put(left->info, 0x39, "LHL6-03.3-633-L-B-1-D", 32);
    auto transport = right->transport(1);
    auto *fake = transport.get();
    fake->on_request(2, [left](const auto &request) { return left->handle(request); });
    auto session = linkerbot::transport::Session::own(std::move(transport));
    l6::HopL6 a(l6::Side::kRight, session, 1);
    l6::HopL6 b(l6::Side::kLeft, session, 2);
    a.angle.set_angles({1, 2, 3, 4, 5, 6});
    b.angle.set_angles({1000, 2000, 3000, 4000, 5000, 6000});
    REQUIRE(a.angle.get_blocking().raw == std::vector<double>{1, 2, 3, 4, 5, 6});
    REQUIRE(b.angle.get_blocking().raw == std::vector<double>{1000, 2000, 3000, 4000, 5000, 6000});
    a.stop();
    REQUIRE(fake->close_calls() == 0);
    REQUIRE(b.version.get_blocking().side == HandSide::kLeft);
    REQUIRE(b.angle.get_blocking().raw[0] == 1000);
    b.stop();
    session->close();
}

TEST_CASE("L6 HOP sensor composites serialize selection and suppress partial events", "[comm][l6-hop]") {
    auto firmware = std::make_shared<Firmware>();
    auto transport = firmware->transport();
    auto *fake = transport.get();
    l6::HopL6 hand(l6::Side::kRight, std::move(transport));
    auto stream = hand.stream_handle();
    auto first = std::async(std::launch::async, [&] { return hand.force_sensor.get_blocking(2s); });
    auto second = std::async(std::launch::async, [&] { return hand.force_sensor.get_blocking(2s); });
    REQUIRE(first.get().sensor_info.size() == 5);
    REQUIRE(second.get().sensor_info.size() == 5);
    const auto sent = fake->sent();
    std::vector<uint8_t> selections;
    for (const auto &req : sent) {
        if (req.data[0] == 0x31 && req.data[1] == 0x6e && req.dlc > 3) {
            selections.push_back(req.data[3]);
        }
    }
    // One discovery, then two uninterrupted rounds skipping the absent middle finger.
    REQUIRE(selections == std::vector<uint8_t>{1, 2, 3, 4, 5, 1, 2, 4, 5, 1, 2, 4, 5});
    hand.stop_stream();
    size_t events = 0;
    while (const auto event = stream->pop()) {
        REQUIRE(event->semantic == TelemetrySemantic::kForce);
        REQUIRE(std::get<ForceSample>(event->sample).sensor_info.size() == 5);
        ++events;
    }
    REQUIRE(events == 2);
}

TEST_CASE("L6 HOP no sensors UTF8 and aggregate deadline behavior", "[comm][l6-hop]") {
    SECTION("No sensor data never reads the data banks") {
        auto firmware = std::make_shared<Firmware>();
        firmware->sensors = {};
        auto transport = firmware->transport();
        auto *fake = transport.get();
        l6::HopL6 hand(l6::Side::kRight, std::move(transport));
        REQUIRE_THROWS_AS(hand.force_sensor.get_blocking(1s), UnsupportedOperationError);
        const auto sent = fake->sent();
        REQUIRE(std::none_of(sent.begin(), sent.end(),
                             [](const auto &req) { return req.data[0] >= 0x32 && req.data[0] <= 0x34; }));
        REQUIRE_FALSE(hand.force_sensor.get_snapshot());
    }
    SECTION("Valid UTF8 product info is preserved") {
        auto firmware = std::make_shared<Firmware>();
        Firmware::put(firmware->info, 0x89, "控制板V1", 16);
        l6::HopL6 hand(l6::Side::kRight, firmware->transport());
        REQUIRE(hand.version.get_blocking().hardware_version == "控制板V1");
    }
    SECTION("Malformed UTF8 is rejected") {
        auto firmware = std::make_shared<Firmware>();
        Firmware::put(firmware->info, 0x89, std::string("\xc0\x80"), 16);
        l6::HopL6 hand(l6::Side::kRight, firmware->transport());
        REQUIRE_THROWS_AS(hand.version.get_blocking(), ProtocolError);
    }
    SECTION("All metadata requests share the same total deadline") {
        auto firmware = std::make_shared<Firmware>();
        auto transport = firmware->transport();
        auto *fake = transport.get();
        fake->on_request(1, [firmware](const auto &request) {
            std::this_thread::sleep_for(8ms);
            return firmware->handle(request);
        });
        l6::HopL6 hand(l6::Side::kRight, std::move(transport));
        REQUIRE_THROWS_AS(hand.version.get_blocking(20ms), TimeoutError);
        REQUIRE(fake->sent().size() < 5);
    }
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

        explicit OpenedHop(uint32_t id) : firmware(std::make_shared<Firmware>()) {
            device = std::make_unique<HandDevice>(config(id), [this, id] {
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

    void install_classic_l6(FakeTransport *transport) {
        const std::string code = "LHL6-1-123-L";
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
                reply.dlc = request.data[0] == 0xC1 ? 5 : 4;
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

TEST_CASE("L6 HOP reads and switches CAN interface mode", "[comm][l6-hop]") {
    REQUIRE(declared_capabilities(config(0x123)).operations.read_can_configuration);
    REQUIRE(declared_capabilities(config(0x123)).operations.write_can_configuration);
    REQUIRE_FALSE(declared_capabilities(Model::kL6, HandSide::kLeft).operations.read_can_configuration);
    REQUIRE_FALSE(declared_capabilities(Model::kL6, HandSide::kLeft).operations.write_can_configuration);

    SECTION("native direct BRS uses the L6 write flag once") {
        OpenedHop opened(0x123);
        opened.device->write_can_configuration(7, {1}, 1s);
        REQUIRE_FALSE(opened.device->is_open());
        REQUIRE(count_prefix(opened.sent, {0xB5, 7, 1, 1}, true) == 1);
    }
    SECTION("CAN FD read") {
        OpenedHop opened(0x123);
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
    SECTION("mode write stays on CAN FD until reboot") {
        OpenedHop opened(0x123);
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, true);
        REQUIRE(result.write_sent);
        REQUIRE(result.saved_to_flash);
        REQUIRE(result.active_wire_is_fd);
        REQUIRE_FALSE(result.active_format_changed);
        REQUIRE(result.after.interface_mode == HopCanInterfaceMode::kCan20);
        REQUIRE_FALSE(result.after.brs);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0x35, 0x06, 0x01, 0x01}, true) == 1);
        REQUIRE(count_prefix(sent, {0x35, 0x1E, 0x01, 0x01}, true) == 1);
    }
    SECTION("firmware switches to classic CAN immediately") {
        OpenedHop opened(0x123);
        opened.firmware->switch_wire_immediately = true;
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
    SECTION("an already selected mode is not written again") {
        OpenedHop opened(0x123);
        const auto result = opened.device->set_can_interface_mode(HopCanInterfaceMode::kCanFd, true);
        REQUIRE_FALSE(result.write_sent);
        REQUIRE(result.saved_to_flash);
        REQUIRE(result.active_wire_is_fd);
        REQUIRE_FALSE(result.active_format_changed);
        const auto sent = opened.transport->sent();
        REQUIRE(count_prefix(sent, {0x35, 0x06, 0x01}) == 0);
        REQUIRE(count_prefix(sent, {0x35, 0x1E, 0x01, 0x01}, true) == 1);
    }
    SECTION("classic CAN is rejected while BRS is enabled") {
        OpenedHop opened(0x123);
        opened.firmware->registers[0x35][7] = 1;
        REQUIRE_THROWS_AS(opened.device->set_can_interface_mode(HopCanInterfaceMode::kCan20, true), ValidationError);
        REQUIRE(count_config_writes(opened.transport->sent()) == 0);
    }
}

TEST_CASE("classic L6 rejects CAN configuration before any frame", "[comm][l6-hop]") {
    FakeTransport *transport = nullptr;
    HandDeviceConfig cfg;
    cfg.model = Model::kL6;
    cfg.side = HandSide::kLeft;
    cfg.interface_name = "fake0";
    HandDevice device(cfg, [&] {
        auto next = std::make_unique<FakeTransport>();
        transport = next.get();
        install_classic_l6(transport);
        return next;
    });
    device.open();
    transport->clear_sent();
    REQUIRE_THROWS_AS(device.get_can_configuration(), UnsupportedOperationError);
    REQUIRE(transport->sent().empty());
    REQUIRE_THROWS_AS(device.set_can_interface_mode(HopCanInterfaceMode::kCanFd, true), UnsupportedOperationError);
    REQUIRE(transport->sent().empty());
    device.close();
}
