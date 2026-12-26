#include <catch2/catch_test_macros.hpp>
#include <linkerbot/hand/protocol/classic_vectors.hpp>
#include <linkerbot/hand/protocol/modbus_registers.hpp>

namespace classic = linkerbot::hand::protocol::classic;
namespace mb = linkerbot::hand::modbus;
using linkerbot::hand::protocol::ProgressKind;

TEST_CASE("Raw vectors preserve reserved slots, packet order and device byte extremes", "[protocol]") {
    for (uint8_t code : {0x41, 0x49, 0x51, 0x59, 0x61, 1, 2, 5, 0x33, 0x35, 0x87}) {
        classic::Bytes input(classic::finger_parts(code) ? 16 : 10);
        for (size_t i = 0; i < input.size(); ++i) {
            input[i] = 255 - i;
        }
        auto frames = classic::write_vector(0x28, code, input);
        auto read = classic::read_vector(0x28, code);
        if (input.size() == 16) {
            CHECK(frames[1].data[2] == 0);
            CHECK(frames[4].data[6] == 240);
        }
        auto duplicate = frames.back();
        REQUIRE(read.consume(duplicate).kind == ProgressKind::pending);
        for (size_t i = frames.size() - 1; i > 0; --i) {
            CHECK(read.consume(frames[i]).kind == ProgressKind::pending);
        }
        auto result = read.consume(frames.front());
        REQUIRE(result.kind == ProgressKind::complete);
        CHECK(std::any_cast<classic::Bytes>(result.value) == input);
    }
    CHECK_THROWS(classic::write_vector(0x28, 0x41, {1}));
}

TEST_CASE("RS485 selector scope and O6 maximum geometry", "[protocol]") {
    auto plan = mb::matrix_plan("O6", 5, {});
    REQUIRE(plan.size() == 2);
    CHECK(plan[0].function == 0x10);
    CHECK(plan[0].values == mb::Words{5});
    CHECK(plan[1].count == 2);
    auto size = mb::geometry({5, 0xff}, 5, 225);
    CHECK(mb::matrix_chunk("O6", size, 0).count == 125);
    auto tail = mb::matrix_chunk("O6", size, 125);
    CHECK(tail.address == 172);
    CHECK(tail.count == 100);
    CHECK_THROWS(mb::matrix_chunk("O6", size, 225));
    CHECK_THROWS(mb::geometry({2, 0xff}, 5, 225));
    auto fixed = mb::matrix_plan("L20", 1, mb::Shape{8, 12});
    REQUIRE(fixed.size() == 3);
    CHECK(fixed[1].values == mb::Words{0x8c});
    CHECK(fixed[2].count == 98);
}
