#include "hand/support/optional_value.hpp"
#include "hand/support/throw_as.hpp"
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <linkerbot/can/fake_transport.hpp>
#include <linkerbot/hand/discovery.hpp>
#include <linkerbot/hand/l30/protocol.hpp>
#include <linkerbot/hand/l30_z/protocol.hpp>
#include <linkerbot/transport/session.hpp>

#include "hand/l30/comm_helpers.hpp"
#include "hand/o30/comm_helpers.hpp"

using namespace linkerbot::hand;

namespace {
    using linkerbot::can::FakeTransport;
    using linkerbot::can::Message;

    struct TransportState {
        std::atomic<int> created{0};
        std::atomic<int> close_calls{0};
        std::mutex mutex;
        std::vector<Message> classic_sent;
        std::vector<Message> fd_sent;
        std::vector<std::shared_ptr<o30_comm::HopEndpoint>> hop_endpoints;
    };

    class TrackingFakeTransport final : public FakeTransport {
    public:
        TrackingFakeTransport(std::shared_ptr<TransportState> state, TransportKind kind)
            : state_(std::move(state)), kind_(kind) {
            ++state_->created;
        }

        ~TrackingFakeTransport() override {
            const auto messages = sent();
            std::lock_guard<std::mutex> lock(state_->mutex);
            auto &target = kind_ == TransportKind::kCan ? state_->classic_sent : state_->fd_sent;
            target.insert(target.end(), messages.begin(), messages.end());
        }

        void close() override {
            ++state_->close_calls;
            FakeTransport::close();
        }

    private:
        std::shared_ptr<TransportState> state_;
        TransportKind kind_;
    };

    [[nodiscard]] DiscoveryConfig discovery_config() {
        DiscoveryConfig config;
        config.response_timeout = std::chrono::milliseconds{30};
        config.send_timeout = std::chrono::milliseconds{100};
        config.inter_request_delay = std::chrono::milliseconds{0};
        config.total_timeout = std::chrono::seconds{2};
        config.l30_node_ids = {1};
        config.o30_request_ids = {1};
        return config;
    }

    void install_classic_identity(FakeTransport *transport, std::string code, bool offset_fragments = false,
                                  bool l6_pcb_reply = false, bool broadcast = false) {
        auto handler = [code = std::move(code), offset_fragments, l6_pcb_reply](const Message &request) {
            std::vector<Message> replies;
            if (request.dlc == 0) {
                return replies;
            }
            if (request.data[0] == 0xC0) {
                // A local identity request shares the reply ID and opcode.
                auto echo = request;
                echo.is_rx = false;
                replies.push_back(echo);
                const uint8_t chunk_count = offset_fragments && code.size() <= 18 ? 3 : 4;
                for (uint8_t chunk = 0; chunk < chunk_count; ++chunk) {
                    Message reply{};
                    reply.id = 0x28U;
                    reply.dlc = offset_fragments && chunk == 3 && code.size() < 24
                                    ? static_cast<uint8_t>(2 + code.size() - 18)
                                    : 8;
                    reply.data[0] = 0xC0;
                    reply.data[1] = offset_fragments ? static_cast<uint8_t>(chunk * 6) : chunk;
                    for (size_t index = 0; index < 6; ++index) {
                        const auto offset = static_cast<size_t>(chunk) * 6 + index;
                        reply.data[index + 2] = offset < code.size() ? static_cast<uint8_t>(code[offset]) : uint8_t{0};
                    }
                    replies.push_back(reply);
                }
                return replies;
            }

            Message reply{};
            reply.id = request.id;
            const bool extended_pcb = l6_pcb_reply && request.data[0] == 0xC1;
            reply.dlc = extended_pcb ? 5 : 4;
            reply.data[0] = request.data[0];
            const size_t first = extended_pcb ? 2 : 1;
            if (first == 2) {
                reply.data[1] = 1;
            }
            reply.data[first] = 1;
            reply.data[first + 1] = 2;
            reply.data[first + 2] = 3;
            replies.push_back(reply);
            return replies;
        };
        transport->on_request(0x28U, handler);
        if (broadcast) {
            transport->on_request(0xffU, std::move(handler));
        }
    }

    void install_l30(FakeTransport *transport, bool collision = false, uint8_t node = 1) {
        namespace protocol = linkerbot::hand::l30::protocol;
        const std::vector<uint8_t> info{0x13, 0x00, 0x00, 0x00, 0x7B, 1, 2, 3, 2, 3, 4, 3, 4, 5, node, 0, 'B', 'A'};
        const auto device_id =
            l30_comm::request_id(protocol::kParentConfig, protocol::kSubDeviceInfo, protocol::kAccessRead, node);
        auto handler = l30_comm::payload_handler(info);
        transport->on_request(device_id, [handler, collision](const Message &request) mutable {
            auto replies = handler(request);
            if (collision && !replies.empty()) {
                replies.push_back(replies.front());
            }
            return replies;
        });

        const std::string code = "LHT30-06-123-L-B-3-A";
        transport->on_request(
            l30_comm::request_id(protocol::kParentConfig, protocol::kSubProductCode, protocol::kAccessRead, node),
            l30_comm::payload_handler(std::vector<uint8_t>(code.begin(), code.end())));
    }

    void install_torque_l30(FakeTransport *transport, uint8_t node) {
        namespace torque = l30_z::protocol;
        const auto reply = [&](uint8_t command, const torque::Bytes &payload) {
            transport->on_request(torque::request_id(node, command, false), [payload](const Message &request) {
                Message frame{};
                frame.id = request.id | torque::kResponseBit;
                frame.is_extended = frame.is_fd = true;
                frame.dlc = linkerbot::hand::protocol::hop::canfd_wire_bytes(payload.size() + 3);
                frame.data[0] = static_cast<uint8_t>(payload.size() + 1);
                std::copy(payload.begin(), payload.end(), frame.data.begin() + 3);
                return std::vector{frame};
            });
        };
        reply(torque::kAddress, {node, 1});
        reply(torque::kVersion, {1, 2, 3, 4, 5, 6, 7, 8, 9});
        reply(torque::kProduct, {'L', '3', '0', '-', '0', '0', '1'});
    }

    [[nodiscard]] SocketCANDiscoverySource::TransportFactory
    full_factory(const std::shared_ptr<TransportState> &state) {
        return [state](const std::string &, TransportKind kind) {
            auto transport = std::make_unique<TrackingFakeTransport>(state, kind);
            if (kind == TransportKind::kCan) {
                install_classic_identity(transport.get(), "LHL6-1-123-L", false, true);
            } else {
                install_l30(transport.get());
                auto hop = std::make_shared<o30_comm::HopEndpoint>();
                hop->seed_defaults();
                hop->put_ascii(o30_comm::protocol::kMiProductInfo, 0xD9, 8, "left");
                o30_comm::attach_hop(transport.get(), hop);
                std::lock_guard<std::mutex> lock(state->mutex);
                state->hop_endpoints.push_back(std::move(hop));
            }
            return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
        };
    }

    [[nodiscard]] size_t model_count(const DiscoveryReport &report, Model model) {
        return static_cast<size_t>(
            std::count_if(report.candidates().begin(), report.candidates().end(),
                          [model](const DiscoveryCandidate &candidate) { return candidate.model() == model; }));
    }
} // namespace

TEST_CASE("Classic discovery accepts a broadcast reply and skips the silent fallback list", "[discovery][socketcan]") {
    const auto state = std::make_shared<TransportState>();
    SocketCANDiscoverySource source{
        [] { return std::vector{DiscoveryChannel{"fake-socketcan", "can0", TransportKind::kCan}}; },
        [state](const std::string &, TransportKind kind) {
            auto io = std::make_unique<TrackingFakeTransport>(state, kind);
            install_classic_identity(io.get(), "LHL6-1-123-L", false, true, true);
            return io;
        }};
    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.verified_candidates().size() == 1);
    REQUIRE(report.candidates().front().model() == Model::kL6);
    REQUIRE_FALSE(state->classic_sent.empty());
    CHECK(state->classic_sent.front().id == 0xff);
    CHECK(std::none_of(state->classic_sent.begin(), state->classic_sent.end(),
                       [](const auto &frame) { return frame.id == 0x27 || frame.id == 0x7ff; }));
}

TEST_CASE("Classic discovery reports legacy and HOP peers on one wire", "[discovery][socketcan]") {
    auto hop = std::make_shared<o30_comm::HopEndpoint>();
    hop->seed_defaults();
    hop->put_ascii(o30_comm::protocol::kMiProductInfo, 0xD9, 8, "right");
    hop->enforce_wire_format = true;
    hop->reply_is_fd = false;
    SocketCANDiscoverySource source{
        [] { return std::vector{DiscoveryChannel{"fake-socketcan", "can0", TransportKind::kCan}}; },
        [hop](const std::string &, TransportKind) {
            auto io = std::make_unique<FakeTransport>();
            install_classic_identity(io.get(), "LHL6-1-123-L", false, true, true);
            o30_comm::attach_hop(io.get(), hop);
            return io;
        }};
    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.verified_candidates().size() == 2);
    CHECK(model_count(report, Model::kL6) == 1);
    CHECK(model_count(report, Model::kO30) == 1);
    CHECK(hop->writes.empty());
}

TEST_CASE("L30 discovery verifies the torque variant and checks the shared write address", "[discovery][socketcan]") {
    bool overlap = false;
    SECTION("torque variant alone") {}
    SECTION("legacy peer lies outside the requested node filter") { overlap = true; }
    SocketCANDiscoverySource source{
        [] {
            return std::vector{DiscoveryChannel{"fake-socketcan", "can0", TransportKind::kCanFd, {}, {}, false, true}};
        },
        [overlap](const std::string &, TransportKind) {
            auto io = std::make_unique<FakeTransport>();
            if (overlap) {
                install_l30(io.get(), false, 16);
            }
            install_torque_l30(io.get(), 2);
            return io;
        }};
    auto config = discovery_config();
    config.l30_node_ids = {2};
    const auto report = discover_hands(config, source);
    REQUIRE(report.failures().empty());
    REQUIRE(report.candidates().size() == 1);
    const auto &candidate = report.candidates().front();
    if (overlap) {
        REQUIRE(candidate.status() == DiscoveryStatus::kPartial);
        CHECK(candidate.problems().front().code() == "address_collision");
    } else {
        REQUIRE(candidate.status() == DiscoveryStatus::kVerified);
        CHECK(candidate.side() == HandSide::kRight);
        CHECK(candidate.make_config().l30_protocol == L30Protocol::kTorque);
        CHECK(candidate.identity().firmware_version == "V4.5.6");
    }
}

TEST_CASE("L30 full address selection budgets slow requests without repeating or writing",
          "[discovery][socketcan][l30]") {
    using namespace std::chrono_literals;
    namespace legacy = l30::protocol;
    namespace torque = l30_z::protocol;
    auto io = std::make_unique<FakeTransport>();
    auto *wire = io.get();
    linkerbot::transport::SessionOptions options;
    SECTION("bounded batches discover legacy in the last batch") {
        options.max_batch_frames = 32;
        install_l30(wire, false, 31);
    }
    SECTION("zero means an unbounded batch and discovers torque") { install_torque_l30(wire, 31); }
    const bool expect_torque = options.max_batch_frames == 0;
    std::vector<uint32_t> expected;
    for (uint8_t node = 1; node <= 31; ++node) {
        const auto info =
            l30_comm::request_id(legacy::kParentConfig, legacy::kSubDeviceInfo, legacy::kAccessRead, node);
        const auto address = torque::request_id(node, torque::kAddress, false);
        expected.insert(expected.end(), {info, address});
        // Each write is quick, but the accumulated overhead exceeds one 100 ms send timeout.
        wire->on_request(expect_torque ? info : address, [](const Message &) {
            std::this_thread::sleep_for(8ms);
            return std::vector<Message>{};
        });
    }
    if (expect_torque) {
        expected.push_back(torque::request_id(31, torque::kVersion, false));
        expected.push_back(torque::request_id(31, torque::kProduct, false));
    } else {
        for (const auto sub : {legacy::kSubDeviceInfo, legacy::kSubProductCode}) {
            expected.push_back(l30_comm::request_id(legacy::kParentConfig, sub, legacy::kAccessRead, 31));
        }
    }
    auto session = linkerbot::transport::Session::own(std::move(io));
    session->configure(options);
    auto device = session->attach_device("l30");
    HandDeviceConfig settings;
    settings.model = Model::kL30;
    const auto identity = select_l30_endpoint(session, device, settings);
    CHECK(identity.address == 31);
    CHECK(settings.l30_protocol == (expect_torque ? L30Protocol::kTorque : L30Protocol::kLegacy));
    const auto sent = wire->sent();
    REQUIRE(sent.size() == expected.size());
    CHECK(std::equal(expected.begin(), expected.end(), sent.begin(), [](uint32_t id, const Message &frame) {
        return frame.is_extended && frame.is_fd && frame.id == id;
    }));
}

TEST_CASE("L30 discovery stops within the total budget when a gap cannot fit", "[discovery][socketcan][l30]") {
    using namespace std::chrono_literals;
    auto io = std::make_unique<FakeTransport>();
    auto *wire = io.get();
    auto session = linkerbot::transport::Session::own(std::move(io));
    auto device = session->attach_device("l30");
    auto config = discovery_config();
    config.total_timeout = 250ms;
    config.inter_request_delay = 500ms;
    const DiscoveryChannel channel{"existing", "fake", TransportKind::kCanFd};
    REQUIRE_THROWS_AS(discover_on_device(config, channel, device), linkerbot::can::TimeoutError);
    const auto sent = wire->sent();
    REQUIRE(sent.size() == 2);
    CHECK_FALSE(sent.front().is_extended); // Directed HOP probe.
    CHECK(sent.back().is_extended);        // Only the first L30 request fits.
}

TEST_CASE("L30 rechecks a conflicting write address on recovery", "[discovery][socketcan][comm]") {
    using namespace std::chrono_literals;
    namespace protocol = l30::protocol;
    namespace torque = l30_z::protocol;
    std::atomic<bool> peer_installed{false};
    HandDeviceConfig config;
    config.model = Model::kL30;
    config.side = HandSide::kLeft;
    config.address = 16;
    config.identity_timeout = 40ms;
    HandDevice device(config, [&] {
        auto io = std::make_unique<FakeTransport>();
        install_l30(io.get(), false, 16);
        io->on_request(l30_comm::query_id(protocol::kSubPosition, 16), l30_comm::i16_handler(l30_comm::filled_i16(50)));
        io->on_request(l30_comm::query_id(protocol::kSubFault, 16), l30_comm::u8_handler(l30_comm::filled_u8(0)));
        io->on_request(torque::request_id(2, torque::kAddress, false), [&](const Message &request) {
            if (!peer_installed.load()) {
                return std::vector<Message>{};
            }
            auto reply = request;
            reply.id |= torque::kResponseBit;
            // Any reply on the peer's exact identity route proves a conflict.
            return std::vector{reply};
        });
        return io;
    });
    device.open();
    peer_installed.store(true);
    REQUIRE_THROWS_AS(device.recover(), IdentityMismatchError);
    REQUIRE_FALSE(device.is_open());
}

TEST_CASE("SocketCAN discovery finds classic L30 and O30 identities", "[discovery][socketcan][comm]") {
    auto state = std::make_shared<TransportState>();
    SocketCANDiscoverySource source{
        [] {
            return std::vector<DiscoveryChannel>{
                DiscoveryChannel{"fake-socketcan", "vcan0", TransportKind::kCanFd, 1'000'000U, 5'000'000U, true, true}};
        },
        full_factory(state)};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.failures().empty());
    REQUIRE(report.candidates().size() == 3);
    REQUIRE(report.verified_candidates().size() == 3);
    REQUIRE(model_count(report, Model::kL6) == 1);
    REQUIRE(model_count(report, Model::kL30) == 1);
    REQUIRE(model_count(report, Model::kO30) == 1);
    REQUIRE(state->created == 2);
    REQUIRE(state->close_calls >= 2);

    for (const auto &candidate : report.candidates()) {
        REQUIRE(candidate.channel().name() == "vcan0");
        const auto config = candidate.make_config();
        REQUIRE(config.model == candidate.model());
        REQUIRE(config.side == candidate.side());
        REQUIRE(config.interface_name == "vcan0");
        if (candidate.model() == Model::kL30) {
            REQUIRE(candidate.address().node_id() == std::optional<uint8_t>{1});
            REQUIRE(config.address == 1);
        } else {
            REQUIRE(config.address == candidate.address().request_id());
        }
        auto hand = candidate.create_hand_device();
        REQUIRE(hand != nullptr);
        REQUIRE_FALSE(hand->is_open());
    }
    REQUIRE(state->created == 2);
}

TEST_CASE("SocketCAN discovery handles empty and failed enumeration", "[discovery][socketcan][comm][matrix]") {
    std::atomic<int> created{0};
    const auto factory = [&created](const std::string &, TransportKind) {
        ++created;
        return std::unique_ptr<linkerbot::can::CANTransport>(std::make_unique<FakeTransport>());
    };

    SocketCANDiscoverySource empty{[] { return std::vector<DiscoveryChannel>{}; }, factory};
    const auto empty_report = discover_hands(discovery_config(), empty);
    REQUIRE(created == 0);
    REQUIRE(empty_report.channels().empty());
    REQUIRE(empty_report.candidates().empty());
    REQUIRE(empty_report.failures().empty());

    SocketCANDiscoverySource failed{
        []() { return test_util::throw_as<std::vector<DiscoveryChannel>>(std::runtime_error("enumeration failed")); },
        factory};
    const auto failed_report = discover_hands(discovery_config(), failed);
    REQUIRE(created == 0);
    REQUIRE(failed_report.channels().empty());
    REQUIRE(failed_report.candidates().empty());
    REQUIRE(failed_report.failures().size() == 1);
    REQUIRE(failed_report.failures().front().operation() == "enumerate");
    REQUIRE(failed_report.failures().front().backend() == "socketcan");
}

TEST_CASE("SocketCAN opens the A30 preview identity only with an explicit side",
          "[discovery][socketcan][comm][partial][a30]") {
    auto hop = std::make_shared<o30_comm::HopEndpoint>();
    // MI 0x41 fields observed on A30 firmware 1.1.3. The board is a space, not a version.
    hop->put_ascii(0x41, 0x00, 16, "A30_Ind.");
    hop->put_ascii(0x41, 0x39, 32, "NONE");
    hop->put_ascii(0x41, 0x59, 8, "HOP");
    hop->put_ascii(0x41, 0x61, 8, "0.0.5");
    hop->put_ascii(0x41, 0x69, 16, " ");
    hop->put_ascii(0x41, 0xA1, 8, "1.1.3");
    hop->put_ascii(0x41, 0xF1, 8, "");
    hop->put(0, std::vector<uint8_t>(0x26, 0)); // Mapping disabled.
    for (uint8_t mi = 1; mi <= 0x0C; ++mi) {
        hop->put(mi, std::vector<uint8_t>(36, 0));
    }
    SocketCANDiscoverySource source{
        [] {
            return std::vector{DiscoveryChannel{"fake-socketcan", "can0", TransportKind::kCanFd, {}, {}, false, true}};
        },
        [hop](const std::string &, TransportKind) {
            auto io = std::make_unique<FakeTransport>();
            o30_comm::attach_hop(io.get(), hop);
            return io;
        }};
    const auto report = discover_hands(discovery_config(), source);
    const auto &candidate = report.require_one(true);
    REQUIRE(candidate.status() == DiscoveryStatus::kPartial);
    REQUIRE(candidate.problems().size() == 1);
    REQUIRE(candidate.problems().front().code() == "missing_side");
    REQUIRE(candidate.model() == Model::kA30);
    CHECK(candidate.side() == HandSide::kUnknown);
    CHECK_THROWS_AS(candidate.make_config(), IncompleteIdentityError);
    const auto &identity = candidate.identity();
    CHECK(identity.product_code == "A30_Ind.");
    CHECK(identity.firmware_version == "1.1.3");
    CHECK_FALSE(identity.device_uid);
    CHECK_FALSE(identity.serial_number);
    CHECK(identity.hop_fields.at("device_uid").second.empty());
    CHECK(identity.hop_fields.at("interface_board_version").second.empty());
    CHECK(identity.raw_identity == hop->objects.at({0x41, false}));

    auto hand = candidate.create_hand_device(HandRuntimeConfig{}, HandSide::kRight);
    hand->open();
    const auto opened = test_support::require_value(hand->get_identity());
    CHECK(opened.side == HandSide::kRight);
    CHECK_FALSE(opened.reported_side);
    CHECK_FALSE(opened.device_uid);
    CHECK(opened.raw_identity == identity.raw_identity);
    CHECK(hand->get_angles(std::chrono::seconds{1}).raw.size() == 21);
    hand->close();
    hop->put_ascii(0x41, 0x39, 32, "new-device-uid");
    CHECK_THROWS_AS(hand->open(), IdentityMismatchError);
    hand->close();
    CHECK(hop->writes.empty());
}

TEST_CASE("SocketCAN discovery preserves an O30 missing-side identity for explicit completion",
          "[discovery][socketcan][comm][partial]") {
    std::atomic<int> created{0};
    auto hop = std::make_shared<o30_comm::HopEndpoint>();
    hop->seed_defaults();
    SocketCANDiscoverySource source{[] {
                                        return std::vector<DiscoveryChannel>{
                                            DiscoveryChannel{"fake-socketcan", "canfd0", TransportKind::kCanFd,
                                                             1'000'000U, 5'000'000U, false, true}};
                                    },
                                    [&created, hop](const std::string &, TransportKind kind) {
                                        ++created;
                                        auto transport = std::make_unique<FakeTransport>();
                                        if (kind == TransportKind::kCanFd) {
                                            o30_comm::attach_hop(transport.get(), hop);
                                        }
                                        return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
                                    }};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.candidates().size() == 1);
    const auto &candidate = report.require_one(true);
    REQUIRE(candidate.status() == DiscoveryStatus::kPartial);
    REQUIRE(candidate.model() == Model::kO30);
    REQUIRE(candidate.side() == HandSide::kUnknown);
    REQUIRE(candidate.problems().size() == 1);
    REQUIRE(candidate.problems().front().code() == "missing_side");
    REQUIRE(candidate.identity().device_uid == std::optional<std::string>{"DEVICE-UID-O30"});

    const auto after_discovery = created.load();
    auto hand = candidate.create_hand_device(HandRuntimeConfig{}, HandSide::kLeft);
    REQUIRE(created.load() == after_discovery);

    hop->put_ascii(o30_comm::protocol::kMiProductInfo, 0x39, 0x20, "OTHER-UID-O30");
    REQUIRE_THROWS_AS(hand->open(), IdentityMismatchError);
    REQUIRE_FALSE(hand->is_open());

    hop->put_ascii(o30_comm::protocol::kMiProductInfo, 0x39, 0x20, "DEVICE-UID-O30");
    REQUIRE_NOTHROW(hand->open());
    REQUIRE(test_support::require_value(hand->get_identity()).side == HandSide::kLeft);
    REQUIRE(hand->get_capabilities().side == HandSide::kLeft);
    hand->close();

    // Side evidence returned during open cannot be overridden by the explicit
    // request used to complete the partial candidate.
    hop->put_ascii(o30_comm::protocol::kMiProductInfo, 0xD9, 8, "left");
    auto wrong = candidate.create_hand_device(HandRuntimeConfig{}, HandSide::kRight);
    REQUIRE_THROWS_AS(wrong->open(), IdentityMismatchError);
    REQUIRE_FALSE(wrong->is_open());
}

TEST_CASE("SocketCAN discovery verifies every classic hand model", "[discovery][socketcan][comm]") {
    struct Profile {
        Model model;
        const char *product_code;
        bool offset_fragments;
        bool l6_pcb_reply;
    };
    const std::vector<Profile> profiles{{Model::kL6, "LHL6-1-123-L", false, true},
                                        {Model::kO6, "LHO6-1-123-L", false, false},
                                        {Model::kL20Lite, "LHT10-1-123-L", true, false},
                                        {Model::kL20Lite, "LHT10-07-320-L-B-1-D", true, false},
                                        {Model::kL20, "LHT20-1-123-L", false, false}};

    for (const auto &profile : profiles) {
        INFO("model=" << static_cast<int>(profile.model));
        SocketCANDiscoverySource source{[] {
                                            return std::vector<DiscoveryChannel>{DiscoveryChannel{
                                                "fake-socketcan", "can0", TransportKind::kCan, {}, {}, true, false}};
                                        },
                                        [profile](const std::string &, TransportKind) {
                                            auto transport = std::make_unique<FakeTransport>();
                                            install_classic_identity(transport.get(), profile.product_code,
                                                                     profile.offset_fragments, profile.l6_pcb_reply);
                                            return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
                                        }};

        const auto report = discover_hands(discovery_config(), source);
        REQUIRE(report.failures().empty());
        REQUIRE(report.candidates().size() == 1);
        REQUIRE(report.candidates().front().status() == DiscoveryStatus::kVerified);
        REQUIRE(report.candidates().front().model() == profile.model);
        REQUIRE(report.candidates().front().identity().product_code == profile.product_code);
    }
}

TEST_CASE("SocketCAN discovery reports an L30 address collision", "[discovery][socketcan][comm]") {
    SocketCANDiscoverySource source{[] {
                                        return std::vector<DiscoveryChannel>{DiscoveryChannel{
                                            "fake-socketcan", "canfd0", TransportKind::kCanFd, {}, {}, false, true}};
                                    },
                                    [](const std::string &, TransportKind) {
                                        auto transport = std::make_unique<FakeTransport>();
                                        install_l30(transport.get(), true);
                                        return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
                                    }};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.candidates().size() == 1);
    const auto &candidate = report.candidates().front();
    REQUIRE(candidate.model() == Model::kL30);
    REQUIRE(candidate.status() == DiscoveryStatus::kPartial);
    REQUIRE(candidate.problems().size() == 1);
    REQUIRE(candidate.problems().front().code() == "address_collision");
}

TEST_CASE("SocketCAN discovery isolates a broken channel", "[discovery][socketcan][comm]") {
    SocketCANDiscoverySource source{
        [] {
            return std::vector<DiscoveryChannel>{
                DiscoveryChannel{"fake-socketcan", "broken0", TransportKind::kCan, {}, {}, true, false},
                DiscoveryChannel{"fake-socketcan", "can0", TransportKind::kCan, {}, {}, true, false}};
        },
        [](const std::string &name, TransportKind) {
            if (name == "broken0") {
                throw std::runtime_error("adapter is busy");
            }
            auto transport = std::make_unique<FakeTransport>();
            install_classic_identity(transport.get(), "LHL6-1-123-L", false, true);
            return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
        }};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.channels().size() == 2);
    REQUIRE(report.failures().size() == 1);
    REQUIRE(report.failures().front().channel() == std::optional<std::string>{"broken0"});
    REQUIRE(report.candidates().size() == 1);
    REQUIRE(report.candidates().front().model() == Model::kL6);
}

TEST_CASE("SocketCAN discovery honors channel filters and timeout silence", "[discovery][socketcan][comm]") {
    std::atomic<int> created{0};
    SocketCANDiscoverySource source{
        [] {
            return std::vector<DiscoveryChannel>{
                DiscoveryChannel{"fake-socketcan", "can0", TransportKind::kCan, {}, {}, true, false}};
        },
        [&created](const std::string &, TransportKind) {
            ++created;
            return std::unique_ptr<linkerbot::can::CANTransport>(std::make_unique<FakeTransport>());
        }};

    auto config = discovery_config();
    config.channels = {"missing0"};
    auto report = discover_hands(config, source);
    REQUIRE(report.candidates().empty());
    REQUIRE(report.failures().size() == 1);
    REQUIRE(report.failures().front().code() == "channel_not_found");
    REQUIRE(created == 0);

    config.channels = {"can0"};
    report = discover_hands(config, source);
    REQUIRE(report.candidates().empty());
    REQUIRE(report.failures().size() == 1);
    REQUIRE(report.failures().front().code() == "no_response");
    REQUIRE(report.failures().front().channel() == std::optional<std::string>{"can0"});
    REQUIRE(created == 1);
}

TEST_CASE("SocketCAN discovery reports channels with no compatible protocol", "[discovery][socketcan][comm]") {
    std::atomic<int> created{0};
    SocketCANDiscoverySource source{
        [] {
            return std::vector<DiscoveryChannel>{
                DiscoveryChannel{"fake-socketcan", "disabled0", TransportKind::kCan, {}, {}, false, false}};
        },
        [&created](const std::string &, TransportKind) {
            ++created;
            return std::unique_ptr<linkerbot::can::CANTransport>(std::make_unique<FakeTransport>());
        }};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(created == 0);
    REQUIRE(report.candidates().empty());
    REQUIRE(report.failures().size() == 1);
    REQUIRE(report.failures().front().code() == "unsupported_protocol");
    REQUIRE(report.failures().front().stage() == "select_protocol");
}

TEST_CASE("SocketCAN discovery opens the backend-native channel name", "[discovery][socketcan][comm]") {
    std::string opened_channel;
    SocketCANDiscoverySource source{
        [] {
            return std::vector<DiscoveryChannel>{
                DiscoveryChannel{"socketcan", "socketcan:can0", "can0", TransportKind::kCan, {}, {}, true, false}};
        },
        [&opened_channel](const std::string &channel, TransportKind) {
            opened_channel = channel;
            return std::unique_ptr<linkerbot::can::CANTransport>(std::make_unique<FakeTransport>());
        }};

    auto config = discovery_config();
    config.channels = {"can0"};
    const auto report = discover_hands(config, source);
    REQUIRE(report.channels().size() == 1);
    REQUIRE(report.channels().front().name() == "socketcan:can0");
    REQUIRE(report.channels().front().native_name() == "can0");
    REQUIRE(opened_channel == "can0");
}

TEST_CASE("SocketCAN discovery keeps an invalid L30 identity as partial", "[discovery][socketcan][comm]") {
    namespace protocol = linkerbot::hand::l30::protocol;
    SocketCANDiscoverySource source{[] {
                                        return std::vector<DiscoveryChannel>{DiscoveryChannel{
                                            "fake-socketcan", "canfd0", TransportKind::kCanFd, {}, {}, false, true}};
                                    },
                                    [](const std::string &, TransportKind) {
                                        auto transport = std::make_unique<FakeTransport>();
                                        const auto request_id = l30_comm::request_id(
                                            protocol::kParentConfig, protocol::kSubDeviceInfo, protocol::kAccessRead);
                                        transport->on_request(request_id, [](const Message &request) {
                                            Message malformed{};
                                            malformed.id = protocol::expected_response_id(request.id);
                                            malformed.is_extended = true;
                                            malformed.is_fd = true;
                                            malformed.dlc = 1;
                                            malformed.data[0] = 0xFF;
                                            return std::vector<Message>{malformed};
                                        });
                                        return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
                                    }};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.failures().empty());
    REQUIRE(report.candidates().size() == 1);
    const auto &candidate = report.candidates().front();
    REQUIRE(candidate.model() == Model::kL30);
    REQUIRE(candidate.status() == DiscoveryStatus::kPartial);
    REQUIRE(candidate.problems().size() == 1);
    REQUIRE(candidate.problems().front().code() == "protocol_error");
}

TEST_CASE("SocketCAN discovery reports temporary transport close failure", "[discovery][socketcan][comm]") {
    SocketCANDiscoverySource source{[] {
                                        return std::vector<DiscoveryChannel>{DiscoveryChannel{
                                            "fake-socketcan", "can0", TransportKind::kCan, {}, {}, true, false}};
                                    },
                                    [](const std::string &, TransportKind) {
                                        auto transport = std::make_unique<FakeTransport>();
                                        transport->fail_next_closes(1);
                                        return std::unique_ptr<linkerbot::can::CANTransport>(std::move(transport));
                                    }};

    const auto report = discover_hands(discovery_config(), source);
    REQUIRE(report.candidates().empty());
    REQUIRE(report.failures().size() == 1);
    REQUIRE(report.failures().front().operation() == "close_probe_session");
    REQUIRE(report.failures().front().channel() == std::optional<std::string>{"can0"});
}

TEST_CASE("SocketCAN discovery can exercise an opt-in Linux vcan channel", "[discovery][socketcan][comm][vcan]") {
#if defined(__linux__)
    const auto *channel = std::getenv("LINKERBOT_TEST_VCAN_INTERFACE");
    if (channel == nullptr || std::string{channel}.empty()) {
        SUCCEED("set LINKERBOT_TEST_VCAN_INTERFACE to run the vcan integration path");
        return;
    }

    auto config = discovery_config();
    config.channels = {channel};
    const auto report = discover_hands(config);
    REQUIRE(report.channels().size() == 1);
    REQUIRE(report.channels().front().provider() == "socketcan");
    REQUIRE(report.channels().front().name() == channel);
#else
    SUCCEED("SocketCAN vcan integration is Linux-only");
#endif
}
