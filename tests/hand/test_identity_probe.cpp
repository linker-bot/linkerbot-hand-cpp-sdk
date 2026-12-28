#include <catch2/catch_test_macros.hpp>

#include <array>
#include <string>

#include "../../src/hand/identity/probe.hpp"

using namespace linkerbot::hand;

TEST_CASE("identity probe registry covers every supported hand model", "[identity][probe][contract]") {
    const auto &rules = identity_probe::model_rules();
    REQUIRE(rules.size() == supported_models().size());
    for (const auto model : supported_models()) {
        REQUIRE(identity_probe::rule_for(model).model == model);
    }

    REQUIRE_THROWS_AS(identity_probe::rule_for(Model::kUnknown), UnsupportedOperationError);
}

TEST_CASE("identity probe registry recognizes Python classic factory prefixes", "[identity][probe][contract]") {
    REQUIRE(identity_probe::classic_model_from_product_code("LHL6-1-1-L") == Model::kL6);
    REQUIRE(identity_probe::classic_model_from_product_code("lho6-1-1-r") == Model::kO6);
    REQUIRE(identity_probe::classic_model_from_product_code("LHT10-1-1-L") == Model::kL20Lite);
    for (const auto prefix : {"L20", "LHT20", "L25", "LHL25", "LHG20"}) {
        REQUIRE(identity_probe::classic_model_from_product_code(std::string(prefix) + "-1-1-L") == Model::kL20);
    }
    REQUIRE(identity_probe::classic_model_from_product_code("UNKNOWN-1-1-L") == Model::kUnknown);
}

TEST_CASE("classic discovery product probe is identity-only", "[identity][probe][contract]") {
    const auto plan = identity_probe::classic_product_plan(0x28U);
    REQUIRE(plan.frames.size() == 1);
    REQUIRE(plan.frames.front().id == 0x28U);
    REQUIRE(plan.frames.front().dlc == 1);
    REQUIRE(plan.frames.front().data[0] == 0xC0);
    REQUIRE_FALSE(plan.frames.front().is_extended);
    REQUIRE_FALSE(plan.frames.front().is_fd);
    REQUIRE(plan.command_family.empty());
}

TEST_CASE("Factory prefixes select the correct protocol family", "[comm][identity][probe]") {
    REQUIRE(identity_probe::hop_model_from_product_code("o30i-2") == Model::kO30);
    REQUIRE(identity_probe::hop_model_from_product_code("A30") == Model::kA30);
    REQUIRE(identity_probe::classic_model_from_product_code("A30") == Model::kUnknown);
    REQUIRE(identity_probe::hop_model_from_product_code("L25") == Model::kUnknown);
    REQUIRE(identity_probe::hop_model_from_product_code("LHO6B 01.4-00P6-R-B-3-A") == Model::kO6B);
    REQUIRE(identity_probe::hop_model_from_product_code("A9 LHO6B 01.4-00P6-R-B-3-A") == Model::kUnknown);
    REQUIRE(identity_probe::hop_model_from_product_code("OTHER LHO6B 01.4-00P6-R-B-3-A") == Model::kUnknown);
    REQUIRE(identity_probe::hop_model_from_product_code("A9 LHO6BX 01.4-00P6-R-B-3-A") == Model::kUnknown);
}

TEST_CASE("HOP accepts family boundaries without matching unrelated model names", "[comm][identity][probe]") {
    using identity_probe::hop_model_from_product_code;
    CHECK(hop_model_from_product_code("A30_Ind.") == Model::kA30);
    CHECK(hop_model_from_product_code("a30_V2") == Model::kA30);
    CHECK(hop_model_from_product_code("A30-01.2") == Model::kA30);
    CHECK(hop_model_from_product_code("LHL6_V2") == Model::kL6);
    CHECK(hop_model_from_product_code("O6 01.4") == Model::kO6);
    CHECK(hop_model_from_product_code("LHO6B_V2") == Model::kO6B);
    CHECK(hop_model_from_product_code("O30i_V2") == Model::kO30);
    for (const auto name : {"A300", "A30B", "A30Pro", "A30.1", "LHO6BX", "O30II", "L6B-1-002-R"}) {
        CAPTURE(name);
        CHECK(hop_model_from_product_code(name) == Model::kUnknown);
    }
    CHECK(identity_probe::classic_model_from_product_code("LHL6_V2") == Model::kUnknown);

    const auto model = identity_probe::parse_hop_product("A30 01.4-001-R", false);
    const auto uid = identity_probe::parse_hop_product("LHA30-01.4-001-R-B-3-A", true);
    const auto variant = identity_probe::parse_hop_product("A30_Ind.-01.4-001-R", true);
    for (const auto &product : {model, uid, variant}) {
        CHECK(product.model == Model::kA30);
        CHECK(product.side == IdentitySide::kRight);
        CHECK(product.serial == "001");
    }
}
