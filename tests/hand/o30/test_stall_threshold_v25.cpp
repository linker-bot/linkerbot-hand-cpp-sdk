#include "hand/support/optional_value.hpp"
#include <algorithm>
#include <any>
#include <catch2/catch_test_macros.hpp>
#include <linkerbot/hand/o30/v25.hpp>
#include <vector>

using namespace linkerbot::hand;

TEST_CASE("O30 threshold capabilities expose twenty raw channels", "[capabilities][o30][stall]") {
    for (const auto side : {HandSide::kLeft, HandSide::kRight}) {
        const auto &profile = declared_capabilities(Model::kO30, side);
        const auto *write = profile.command(CommandSemantic::kStallThresholds);
        const auto *read = profile.telemetry_channel(TelemetrySemantic::kStallThresholds);
        REQUIRE(write != nullptr);
        REQUIRE(read != nullptr);
        REQUIRE(write->channels.size() == 20);
        REQUIRE(write->ack_support == AckSupport::kRequired);
        REQUIRE(read->read_mode == ReadMode::kQuery);
        REQUIRE(read->device_queried);
        REQUIRE_FALSE(read->device_measured);
        REQUIRE(read->freshness_ms == 3000);
        const auto range = test_support::require_value(read->raw_range);
        REQUIRE(range.minimum == 0);
        REQUIRE(range.maximum == 255);
    }
}

TEST_CASE("O30 V25 threshold queries and writes use the correct view on both CAN formats", "[comm][o30][stall]") {
    const auto query = o30::v25::object(TelemetrySemantic::kStallThresholds);
    const auto command = o30::v25::object(CommandSemantic::kStallThresholds);
    const auto wire = o30::v25::encode(std::vector<double>(20, 255));
    for (const bool fd : {true, false}) {
        const uint8_t size = fd ? 25 : 5;
        for (uint8_t si = 0; si < 25; si += size) {
            const std::vector<uint8_t> payload(wire.begin() + si, wire.begin() + si + size);
            auto read = o30::v25::range_transaction(1, query, si, size, {}, fd);
            auto write = o30::v25::range_transaction(1, command, si, size, payload, fd);
            REQUIRE(read.frames.size() == 1);
            REQUIRE(write.frames.size() == 1);
            const auto &request = read.frames.front();
            REQUIRE(request.data[0] == 0x8A);
            REQUIRE(write.frames.front().data[0] == 0x0A);
            linkerbot::can::Message reply{};
            reply.id = 0x401;
            reply.is_fd = fd;
            reply.dlc = fd ? 32 : 8;
            std::copy_n(request.data.begin(), 3, reply.data.begin());
            std::copy_n(wire.begin() + request.data[1], request.data[2], reply.data.begin() + 3);
            auto wrong_view = reply;
            wrong_view.data[0] = 0x0A;
            REQUIRE(read.consume(wrong_view).kind == protocol::ProgressKind::unmatched);
            const auto result = read.consume(reply);
            REQUIRE(result.kind == protocol::ProgressKind::complete);
            REQUIRE(std::any_cast<std::vector<uint8_t>>(result.value) == payload);
        }
    }
}
