#include "hand/support/force_value_assert.hpp"
#include "hand/support/optional_value.hpp"
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <chrono>

#include <linkerbot/hand/api/events.hpp>
#include <linkerbot/hand/l20lite/events.hpp>
#include <linkerbot/hand/o30/events.hpp>
#include <linkerbot/hand/o6/events.hpp>

#include "../../../src/hand/unified/detail/event_stream.hpp"
#include "../../../src/hand/unified/detail/model_adapters.hpp"

using namespace linkerbot::hand;

TEST_CASE("RS485 stall hold current is available as a sample and a single event per reply",
          "[comm][device][snapshot][rs485]") {
    HandSnapshot snapshot;
    auto &torque = snapshot.stall_hold_torques.emplace();
    torque.meta.valid = true;
    torque.meta.collected_at = std::chrono::steady_clock::now();
    torque.raw = {80, 81, 82, 83, 84, 85};
    constexpr auto channel = TelemetrySemantic::kStallHoldTorques;
    auto events = std::make_shared<linkerbot::EventQueue<HandEvent>>(4);
    std::map<TelemetrySemantic, std::chrono::steady_clock::time_point> seen;
    unified_detail::publish_snapshot_events(snapshot, events, seen);
    unified_detail::publish_snapshot_events(snapshot, events, seen);
    events->close();
    const auto event = test_support::require_value(events->pop());
    REQUIRE(event.semantic == channel);
    REQUIRE(std::get<StallHoldTorqueSample>(event.sample).raw == torque.raw);
    REQUIRE_FALSE(events->pop());
    REQUIRE(std::get<StallHoldTorqueSample>(unified_detail::telemetry_sample(snapshot, channel)).raw == torque.raw);
}

TEST_CASE("L30 configured speed snapshots preserve command origin and freshness",
          "[comm][device][snapshot][configured-speed]") {
    const auto now = std::chrono::steady_clock::now();
    l30::Snapshot source{};
    source.timestamp = now;
    l30::SpeedData targets{};
    targets.speeds.fill(123);
    targets.timestamp = now - std::chrono::seconds{2};
    source.configured_speeds = targets;
    l30::SpeedData measured{};
    measured.speeds.fill(7);
    measured.timestamp = now;
    source.speed = measured;
    const auto snapshot =
        unified_detail::unified_snapshot(source, Model::kL30, HandSide::kUnknown, declared_capabilities(Model::kL30));
    REQUIRE(test_support::require_value(snapshot.configured_speeds).raw == std::vector<double>(17, 123));
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.valid);
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.stale);
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.origin == TelemetryValueOrigin::kCommandCache);
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.delivery == TelemetryDelivery::kCommandCache);
    REQUIRE(test_support::require_value(snapshot.measured_speeds).raw == std::vector<double>(17, 7));
    REQUIRE(snapshot.joints.front().configured_speed_raw == 123);
    source.configured_speeds->timestamp = now;
    REQUIRE_FALSE(test_support::require_value(unified_detail::unified_snapshot(source, Model::kL30, HandSide::kUnknown,
                                                                               declared_capabilities(Model::kL30))
                                                  .configured_speeds)
                      .meta.stale);
}

TEST_CASE("L6 configured speed snapshots retain raw evidence sequence and cache freshness",
          "[comm][device][snapshot][l6-controls]") {
    const auto now = std::chrono::steady_clock::now();
    l6::Snapshot source{};
    source.timestamp = now;
    l6::RawControlData control{};
    control.values.fill(255);
    control.sequence = 17;
    control.command_response = true;
    control.timestamp = now - std::chrono::seconds{2};
    source.configured_speeds = control;
    const auto snapshot = unified_detail::unified_snapshot(source, Model::kL6, HandSide::kLeft,
                                                           declared_capabilities(Model::kL6, HandSide::kLeft));
    REQUIRE(test_support::require_value(snapshot.configured_speeds).raw == std::vector<double>(6, 255));
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.sequence == 17);
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.valid);
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.stale);
    REQUIRE(test_support::require_value(snapshot.configured_speeds).meta.delivery ==
            TelemetryDelivery::kCommandResponse);
    REQUIRE(snapshot.joints[0].configured_speed_raw == 255);
}

TEST_CASE("unified snapshot projects classic motion and stall caches", "[comm][device][snapshot]") {
    const auto now = std::chrono::steady_clock::now();
    o6::Snapshot source{};
    source.timestamp = now;

    std::array<float, o6::kJointCount> speed{};
    speed.fill(50.0F);
    source.speed = o6::SpeedData{o6::Speed::from_array(speed), now};

    std::array<float, o6::kJointCount> acceleration{};
    acceleration.fill(100.0F);
    source.acceleration = o6::AccelerationData{o6::Acceleration::from_array(acceleration), now};

    std::array<float, o6::kJointCount> stall_time{};
    stall_time.fill(100.0F);
    source.stall_time = o6::StallTimeData{o6::StallTime::from_array(stall_time), now};

    std::array<float, o6::kJointCount> stall_limit{};
    stall_limit.fill(1000.0F);
    source.stall_threshold = o6::StallLimitData{o6::StallLimit::from_array(stall_limit), now};

    const auto snapshot = unified_detail::unified_snapshot(source, Model::kO6, HandSide::kLeft,
                                                           declared_capabilities(Model::kO6, HandSide::kLeft));

    REQUIRE(test_support::require_value(snapshot.configured_speeds).raw.front() == 127.0);
    REQUIRE(test_support::require_value(snapshot.configured_accelerations).raw.front() == 0.0);
    REQUIRE(test_support::require_value(snapshot.stall_detection_times).raw.front() == 10.0);
    REQUIRE(test_support::require_value(snapshot.stall_thresholds).raw.front() == 255.0);
    REQUIRE(snapshot.joints.front().configured_speed_raw == 127.0);
    REQUIRE(snapshot.joints.front().configured_acceleration_raw == 0.0);
    REQUIRE(snapshot.joints.front().stall_detection_time_raw == 10.0);
}

TEST_CASE("unified snapshot exposes normal force resultants", "[comm][device][snapshot]") {
    const auto now = std::chrono::steady_clock::now();
    l20lite::Snapshot source{};
    source.timestamp = now;
    std::array<l20lite::TipFinger, 5> fingers{};
    for (size_t index = 0; index < fingers.size(); ++index) {
        fingers[index].normal = static_cast<uint8_t>(index + 1);
    }
    source.tip_force = l20lite::TipForceData{l20lite::TipForce::from_array(fingers), now};

    const auto snapshot = unified_detail::unified_snapshot(source, Model::kL20Lite, HandSide::kLeft,
                                                           declared_capabilities(Model::kL20Lite, HandSide::kLeft));

    const auto force = test_support::require_value(snapshot.force);
    const auto *fns = force.field("fns");
    REQUIRE(fns != nullptr);
    REQUIRE(fns->raw.size() == 5);
    for (size_t i = 0; i < 5; ++i) {
        REQUIRE(linkerbot::hand::force_test_support::force_values_equal(fns->raw[i], {static_cast<double>(i + 1)}));
    }
}
