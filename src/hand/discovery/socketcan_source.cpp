#include "l30_peer.hpp"
#include <linkerbot/hand/discovery.hpp>

#include "../identity/probe.hpp"
#include "../unified/detail/runtime_access.hpp"

#include <algorithm>
#include <any>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <exception>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <system_error>
#include <typeinfo>
#include <utility>
#include <vector>

#include <linkerbot/can/errors.hpp>
#include <linkerbot/can/transport.hpp>
#include <linkerbot/hand/l30/protocol_backend.hpp>
#include <linkerbot/hand/l30/version.hpp>
#include <linkerbot/hand/l30_z/protocol.hpp>
#include <linkerbot/hand/protocol/classic_identity.hpp>
#include <linkerbot/hand/protocol/hop_discovery.hpp>
#include <linkerbot/transport/session.hpp>

#if defined(__linux__)
// Include the libc interface declarations before Linux UAPI headers.
#include <net/if.h>

#include <linux/can.h>
#include <linux/if_arp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

#include <linkerbot/can/socketcan_transport.hpp>
#endif

namespace linkerbot::hand {
    namespace {
        namespace hop = protocol::hop;
        namespace torque_l30 = l30_z::protocol;
        using Clock = std::chrono::steady_clock;
        using RouteMessages = std::map<transport::RouteKey, std::vector<can::Message>>;

        class InboxGuard {
        public:
            explicit InboxGuard(std::shared_ptr<transport::RouteInbox> inbox) : inbox_(std::move(inbox)) {}

            ~InboxGuard() {
                if (inbox_) {
                    inbox_->close();
                }
            }

            [[nodiscard]] const std::shared_ptr<transport::RouteInbox> &get() const { return inbox_; }

        private:
            std::shared_ptr<transport::RouteInbox> inbox_;
        };

        [[nodiscard]] std::chrono::milliseconds remaining(Clock::time_point deadline,
                                                          std::chrono::milliseconds maximum) {
            const auto now = Clock::now();
            if (now >= deadline) {
                throw TimeoutError("discovery total time budget exhausted");
            }
            const auto budget = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
            return std::max(std::chrono::milliseconds{1}, std::min(maximum, budget));
        }

        [[nodiscard]] std::string error_code(const std::exception &error) {
            if (const auto *hand = dynamic_cast<const HandError *>(&error)) {
                return std::string(error_code_name(hand->code()));
            }
            if (const auto *can_error = dynamic_cast<const can::CANError *>(&error)) {
                return can::error_code_name(can_error->code());
            }
            return "internal";
        }

        void record_failure(std::vector<DiscoveryFailure> &failures, const std::string &backend, std::string operation,
                            const std::exception &error, std::optional<std::string> channel = {},
                            std::optional<std::string> native_channel = {}) {
            const auto stage = operation;
            std::optional<int> native_status;
            if (const auto *can_error = dynamic_cast<const can::CANError *>(&error)) {
                native_status = can_error->native_status();
            }
            failures.emplace_back(std::move(operation), error_code(error), error.what(), std::move(channel), backend,
                                  std::move(stage), std::move(native_channel), typeid(error).name(), native_status);
        }

        [[nodiscard]] DiscoveryProblem problem_from_error(const std::exception &error) {
            if (dynamic_cast<const IdentityMismatchError *>(&error)) {
                return {"identity_mismatch", error.what()};
            }
            if (dynamic_cast<const TimeoutError *>(&error) || dynamic_cast<const can::TimeoutError *>(&error)) {
                return {"identity_timeout", error.what()};
            }
            if (dynamic_cast<const ProtocolError *>(&error)) {
                return {"protocol_error", error.what()};
            }
            return {"identity_error", error.what()};
        }

        [[nodiscard]] DiscoveryTransportSpec transport_spec(const DiscoveryChannel &channel,
                                                            TransportKind wire_protocol,
                                                            const SocketCANDiscoverySource::TransportFactory &factory) {
            const auto name = channel.name();
            const auto native_name = channel.native_name();
            return DiscoveryTransportSpec{
                channel.provider(),
                name,
                wire_protocol,
                [factory, native_name, wire_protocol] { return factory(native_name, wire_protocol); },
                channel.nominal_bitrate(),
                wire_protocol == TransportKind::kCanFd ? channel.data_bitrate() : std::optional<uint32_t>{},
                native_name,
                channel.configuration_id()};
        }

        [[nodiscard]] Clock::time_point send_deadline(const DiscoveryConfig &config, Clock::time_point total_deadline,
                                                      size_t requests) {
            // Keep the batch atomic, but budget each request: driver time and scheduler
            // delays accumulate on top of the minimum gaps during a full L30 scan.
            const auto available = remaining(total_deadline, std::chrono::milliseconds::max());
            auto budget = std::min(config.send_timeout, available);
            for (size_t i = 1; i < requests; ++i) {
                budget += std::min(config.inter_request_delay, available - budget);
                budget += std::min(config.send_timeout, available - budget);
            }
            return std::min(total_deadline, Clock::now() + budget);
        }

        void exchange_frames(const std::shared_ptr<transport::Session> &session,
                             std::shared_ptr<transport::RouteInbox> inbox, std::vector<can::Message> frames,
                             const DiscoveryConfig &config, Clock::time_point total_deadline,
                             const hop::DiscoveryConsumer &consume,
                             const std::shared_ptr<transport::DeviceSession> &device = {}) {
            InboxGuard guard{std::move(inbox)};

            transport::MessageBatch batch;
            batch.frames = std::move(frames);
            batch.gap = std::chrono::duration_cast<std::chrono::microseconds>(config.inter_request_delay);
            transport::SendOptions options;
            options.deadline = send_deadline(config, total_deadline, batch.frames.size());
            options.endpoint = "discovery";
            options.family = "identity";
            const auto receipt = [&] {
                if (device) {
                    return device->submit(std::move(batch), options);
                }
                return session->submit(std::move(batch), options);
            }();
            const auto send_result = receipt.wait_until(options.deadline);
            if (send_result.outcome != transport::SendOutcome::dispatched) {
                if (send_result.error) {
                    std::rethrow_exception(send_result.error);
                }
                throw DiscoveryError("identity probe was not dispatched");
            }

            const auto response_deadline =
                std::min(total_deadline, Clock::now() + remaining(total_deadline, config.response_timeout));
            while (Clock::now() < response_deadline) {
                const auto routed = guard.get()->receive_until(response_deadline);
                if (!routed) {
                    break;
                }
                const bool after_claim =
                    send_result.claimed_order && routed->received_order != 0
                        ? routed->received_order > *send_result.claimed_order
                        : !send_result.claimed_at || routed->received_at >= *send_result.claimed_at;
                if (routed->message.is_rx.value_or(true) && after_claim && consume(routed->message)) {
                    break;
                }
            }
            if (guard.get()->health().overflow != 0) {
                throw DiscoveryError("discovery receive queue overflowed");
            }
        }

        [[nodiscard]] RouteMessages collect(const std::shared_ptr<transport::Session> &session,
                                            const std::vector<transport::RouteKey> &routes,
                                            std::vector<can::Message> frames, const DiscoveryConfig &config,
                                            Clock::time_point total_deadline,
                                            const std::shared_ptr<transport::DeviceSession> &device = {}) {
            RouteMessages grouped;
            auto inbox = device ? device->subscribe_routes(routes, config.route_queue_capacity)
                                : session->subscribe_routes(routes, config.route_queue_capacity);
            exchange_frames(
                session, std::move(inbox), std::move(frames), config, total_deadline,
                [&](const auto &reply) {
                    grouped[{reply.id, reply.is_extended}].push_back(reply);
                    return false;
                },
                device);
            return grouped;
        }

        [[nodiscard]] DeviceIdentity partial_identity(Model model, HandSide side, std::optional<uint32_t> address = {},
                                                      std::optional<std::string> product_code = {}) {
            DeviceIdentity identity;
            identity.model = model;
            identity.side = side;
            identity.address = address;
            identity.product_code = std::move(product_code);
            identity.timestamp = Clock::now();
            return identity;
        }

        void add_partial(std::vector<DiscoveryCandidate> &candidates, const DiscoveryChannel &channel,
                         TransportKind wire_protocol, DiscoveryAddress address, DeviceIdentity identity,
                         const SocketCANDiscoverySource::TransportFactory &factory, DiscoveryProblem problem,
                         bool hop_brs = false) {
            candidates.emplace_back(channel, wire_protocol, std::move(address), DiscoveryStatus::kPartial,
                                    std::move(identity), transport_spec(channel, wire_protocol, factory), std::nullopt,
                                    std::vector<DiscoveryProblem>{std::move(problem)}, hop_brs);
        }

        void add_verified(std::vector<DiscoveryCandidate> &candidates, const DiscoveryChannel &channel,
                          TransportKind wire_protocol, DiscoveryAddress address, DeviceIdentity identity,
                          const SocketCANDiscoverySource::TransportFactory &factory) {
            HandDeviceConfig device;
            device.model = identity.model;
            device.side = identity.side;
            if (address.scheme() == "l30_z_node_id") {
                device.l30_protocol = L30Protocol::kTorque;
                device.address = address.node_id();
            }
            candidates.emplace_back(channel, wire_protocol, std::move(address), DiscoveryStatus::kVerified, identity,
                                    transport_spec(channel, wire_protocol, factory), declared_capabilities(device));
        }

        [[nodiscard]] HandSide classic_side(uint32_t address) {
            if (address == 0x28U) {
                return HandSide::kLeft;
            }
            if (address == 0x27U) {
                return HandSide::kRight;
            }
            return HandSide::kUnknown;
        }

        [[nodiscard]] bool has_duplicate_classic_fragment(const std::vector<can::Message> &messages, uint32_t address) {
            std::set<uint8_t> markers;
            for (const auto &message : messages) {
                if (message.id != address || message.is_extended || message.is_fd || message.dlc != 8 ||
                    message.data[0] != 0xC0) {
                    continue;
                }
                if (!markers.insert(message.data[1]).second) {
                    return true;
                }
            }
            return false;
        }

        std::optional<std::string> assemble_classic_product(const std::vector<can::Message> &replies) {
            const auto first = std::find_if(replies.begin(), replies.end(),
                                            [](const auto &reply) { return reply.dlc >= 3 && reply.data[1] == 0; });
            std::string prefix;
            if (first != replies.end()) {
                prefix.assign(first->data.begin() + 2, first->data.begin() + first->dlc);
                std::transform(prefix.begin(), prefix.end(), prefix.begin(),
                               [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            }
            protocol::classic::IdentityCollector reader(false, prefix.rfind("LHT10", 0) == 0);
            for (const auto &reply : replies) {
                reader.offer(reply.data.data(), reply.dlc);
            }
            return reader.product_complete() ? std::optional<std::string>(reader.product()) : std::nullopt;
        }

        void probe_classic(const std::shared_ptr<transport::Session> &session, const DiscoveryChannel &channel,
                           const DiscoveryConfig &config, Clock::time_point total_deadline,
                           const SocketCANDiscoverySource::TransportFactory &factory,
                           std::vector<DiscoveryCandidate> &candidates,
                           const std::shared_ptr<transport::DeviceSession> &device = {}) {
            RouteMessages grouped;
            for (const auto address : {0xffU, 0x27U, 0x28U}) {
                if (Clock::now() >= total_deadline) {
                    break;
                }
                const auto plan = identity_probe::classic_product_plan(address);
                const auto routes =
                    address == 0xffU ? std::vector<transport::RouteKey>{{0xffU, false}, {0x27U, false}, {0x28U, false}}
                                     : std::vector<transport::RouteKey>{{address, false}};
                RouteMessages attempt;
                // The shared bus retains its normal route extractor. A bounded
                // observer also catches C0 replies from non-default addresses.
                auto inbox = !device            ? session->subscribe_routes(routes, config.route_queue_capacity)
                             : address == 0xffU ? device->observe_rules({{0, 0, false}}, config.route_queue_capacity)
                                                : device->subscribe_routes(routes, config.route_queue_capacity);
                exchange_frames(
                    session, std::move(inbox), plan.frames, config, total_deadline,
                    [&](const auto &reply) {
                        if (!reply.is_fd && !reply.is_extended && reply.dlc >= 2 && reply.dlc <= 8 &&
                            reply.data[0] == 0xc0) {
                            attempt[{reply.id, false}].push_back(reply);
                        }
                        return false;
                    },
                    device);
                bool decisive = false;
                for (auto &[key, replies] : attempt) {
                    try {
                        decisive |= has_duplicate_classic_fragment(replies, key.id) ||
                                    assemble_classic_product(replies).has_value();
                    } catch (const std::invalid_argument &) {
                        decisive = true;
                    }
                    grouped.insert_or_assign(key, std::move(replies));
                }
                if (decisive) {
                    break;
                }
            }

            const HandDevice::RebindSession unused_rebind;
            unified_detail::RuntimeAccess::AttachedSessionScope scope(device, unused_rebind);
            for (const auto &[route, replies] : grouped) {
                const auto address = route.id;
                const auto side = classic_side(address);
                const DiscoveryAddress discovery_address{"classic_can_id", address, address, false};
                if (has_duplicate_classic_fragment(replies, address)) {
                    add_partial(candidates, channel, TransportKind::kCan, discovery_address,
                                partial_identity(Model::kUnknown, side, address), factory,
                                {"address_collision", "multiple classic identity responses used the same CAN ID"});
                    continue;
                }

                std::optional<std::string> discovered_product_code;
                auto discovered_model = Model::kUnknown;
                try {
                    try {
                        discovered_product_code = assemble_classic_product(replies);
                    } catch (const std::invalid_argument &error) {
                        throw ProtocolError(error.what());
                    }
                    if (!discovered_product_code) {
                        add_partial(candidates, channel, TransportKind::kCan, discovery_address,
                                    partial_identity(Model::kUnknown, side, address), factory,
                                    {"product_code_incomplete", "classic product code has missing fragments"});
                        continue;
                    }

                    const auto product = identity_probe::classify_classic_product(*discovered_product_code, address);
                    discovered_model = product.model;
                    discovered_product_code = product.product;
                    if (product.code != "identity_pending") {
                        add_partial(candidates, channel, TransportKind::kCan, discovery_address,
                                    partial_identity(discovered_model, product.side, address, discovered_product_code),
                                    factory, {std::string(product.code), product.message});
                        continue;
                    }

                    const auto runtime =
                        runtime::DeviceRuntime::acquire(session, "discovery/classic/" + std::to_string(address),
                                                        {{address, false}}, config.route_queue_capacity);
                    auto identity = identity_probe::probe(runtime, {discovered_model, side, address, 0},
                                                          remaining(total_deadline, config.response_timeout * 4));
                    if (!identity.product_code || *identity.product_code != *discovered_product_code) {
                        throw IdentityMismatchError("classic product code changed during identity verification");
                    }
                    add_verified(candidates, channel, TransportKind::kCan, discovery_address, std::move(identity),
                                 factory);
                } catch (const std::exception &error) {
                    add_partial(candidates, channel, TransportKind::kCan, discovery_address,
                                partial_identity(discovered_model, side, address, discovered_product_code), factory,
                                problem_from_error(error));
                }
            }
        }

        [[nodiscard]] can::Message l30_request(uint8_t node_id, uint8_t subcommand) {
            return l30::protocol::request_frame(node_id, 0, l30::protocol::kParentConfig, subcommand,
                                                l30::protocol::kAccessRead, l30::protocol::empty_request_payload(),
                                                l30::protocol::kEmptyRequestBytes);
        }

        struct L30Probe {
            uint8_t node;
            bool torque;
            can::Message request;
            transport::RouteKey route;
        };

        L30Probe l30_probe(uint8_t node, bool torque) {
            auto request = torque ? torque_l30::transaction(node, torque_l30::kAddress, 0).frames.front()
                                  : l30_request(node, l30::protocol::kSubDeviceInfo);
            return {node,
                    torque,
                    request,
                    {torque ? request.id | torque_l30::kResponseBit : l30::protocol::expected_response_id(request.id),
                     true}};
        }

        DeviceIdentity identify_torque_l30(const std::shared_ptr<transport::Session> &session, const L30Probe &probe,
                                           const can::Message &first, const DiscoveryConfig &config,
                                           Clock::time_point deadline) {
            torque_l30::IdentityReader reader(probe.node);
            auto start = torque_l30::transaction(probe.node, torque_l30::kAddress, 0);
            auto initial = start.consume(first);
            if (initial.kind != protocol::ProgressKind::complete) {
                throw ProtocolError("invalid L30 torque address response");
            }
            try {
                reader.offer(torque_l30::kAddress, std::any_cast<torque_l30::Bytes>(initial.value));
                std::vector<transport::RouteKey> routes;
                for (const auto command : {torque_l30::kVersion, torque_l30::kProduct}) {
                    routes.push_back(
                        {torque_l30::request_id(probe.node, command, false) | torque_l30::kResponseBit, true});
                }
                auto runtime = runtime::DeviceRuntime::acquire(
                    session, "discovery/l30/torque/" + std::to_string(probe.node), routes, config.route_queue_capacity);
                uint8_t counter = 1;
                for (const auto command : {torque_l30::kVersion, torque_l30::kProduct}) {
                    reader.offer(command, runtime->query<torque_l30::Bytes>(
                                              torque_l30::transaction(probe.node, command, counter++),
                                              Clock::now() + remaining(deadline, config.response_timeout)));
                }
            } catch (const std::invalid_argument &error) {
                throw ProtocolError(error.what());
            }
            return reader.device_identity();
        }

        void probe_l30(const std::shared_ptr<transport::Session> &session, const DiscoveryChannel &channel,
                       const DiscoveryConfig &config, Clock::time_point total_deadline,
                       const SocketCANDiscoverySource::TransportFactory &factory,
                       std::vector<DiscoveryCandidate> &candidates,
                       const std::shared_ptr<transport::DeviceSession> &device = {}) {
            std::vector<transport::RouteKey> routes;
            std::vector<can::Message> requests;
            std::vector<L30Probe> probes;
            for (const auto node : config.l30_node_ids) {
                for (const bool torque : {false, true}) {
                    auto probe = l30_probe(node, torque);
                    routes.push_back(probe.route);
                    requests.push_back(probe.request);
                    probes.push_back(std::move(probe));
                }
            }
            RouteMessages grouped;
            const auto capacity = session->options().max_batch_frames;
            if (capacity != 0 && requests.size() > capacity) {
                for (size_t from = 0; from < requests.size(); from += capacity) {
                    const auto end = std::min(requests.size(), from + capacity);
                    auto replies =
                        collect(session, {routes.data() + from, routes.data() + end},
                                {requests.data() + from, requests.data() + end}, config, total_deadline, device);
                    for (auto &[route, frames] : replies) {
                        auto &target = grouped[route];
                        target.insert(target.end(), frames.begin(), frames.end());
                    }
                }
            } else {
                grouped = collect(session, routes, std::move(requests), config, total_deadline, device);
            }
            using Reply = std::pair<L30Probe, can::Message>;
            std::map<uint8_t, std::vector<Reply>> replies;
            const auto append = [&](const L30Probe &probe, const RouteMessages &messages) {
                if (const auto found = messages.find(probe.route); found != messages.end()) {
                    for (const auto &frame : found->second) {
                        replies[probe.node].emplace_back(probe, frame);
                    }
                }
            };
            for (const auto &probe : probes) {
                append(probe, grouped);
            }

            // These two controllers share a write ID. Check the peer by a
            // read-only identity request even when the caller filtered it out.
            const auto overlap = [&](uint8_t node, bool torque) {
                const auto found = replies.find(node);
                return found != replies.end() &&
                       std::any_of(found->second.begin(), found->second.end(),
                                   [&](const Reply &reply) { return reply.first.torque == torque; });
            };
            for (const auto &peer : {l30_probe(16, false), l30_probe(2, true)}) {
                if (std::find(config.l30_node_ids.begin(), config.l30_node_ids.end(), peer.node) ==
                        config.l30_node_ids.end() &&
                    overlap(peer.torque ? 16 : 2, !peer.torque) && Clock::now() < total_deadline) {
                    append(peer, collect(session, {peer.route}, {peer.request}, config, total_deadline, device));
                }
            }
            const HandDevice::RebindSession unused_rebind;
            unified_detail::RuntimeAccess::AttachedSessionScope scope(device, unused_rebind);
            const bool shared_write = overlap(16, false) && overlap(2, true);
            for (const auto &[node_id, matches] : replies) {
                if (std::find(config.l30_node_ids.begin(), config.l30_node_ids.end(), node_id) ==
                    config.l30_node_ids.end()) {
                    continue;
                }
                const auto &[probe, first_reply] = matches.front();
                const auto &route = probe.route;
                const DiscoveryAddress address{probe.torque ? "l30_z_node_id" : "l30_node_id",
                                               probe.request.id,
                                               route.id,
                                               true,
                                               node_id,
                                               uint8_t{0}};
                if (matches.size() != 1 || (shared_write && (probe.torque ? node_id == 2 : node_id == 16))) {
                    add_partial(candidates, channel, TransportKind::kCanFd, address,
                                partial_identity(Model::kL30, HandSide::kUnknown, node_id), factory,
                                {"address_collision", matches.size() != 1
                                                          ? "multiple L30 identity replies used the same node ID"
                                                          : "L30 nodes 16 and 2 share write ID 0x02205000"});
                    continue;
                }

                auto discovered_side = HandSide::kUnknown;
                try {
                    const auto &message = first_reply;
                    if (probe.torque) {
                        auto identity = identify_torque_l30(session, probe, message, config, total_deadline);
                        add_verified(candidates, channel, TransportKind::kCanFd, address, std::move(identity), factory);
                        continue;
                    }
                    if (!l30::protocol::valid_frame(message, route.id)) {
                        throw ProtocolError("invalid L30 DeviceInfo discovery response");
                    }
                    const std::vector<uint8_t> response(message.data.begin(), message.data.begin() + message.dlc);
                    const auto initial = l30::decode_device_info_response(response);
                    discovered_side = initial.hand_side == l30::HandSide::kLeft ? HandSide::kLeft : HandSide::kRight;

                    const auto product_request = l30_request(node_id, l30::protocol::kSubProductCode);
                    const auto product_route =
                        transport::RouteKey{l30::protocol::expected_response_id(product_request.id), true};
                    const auto runtime =
                        runtime::DeviceRuntime::acquire(session, "discovery/l30/" + std::to_string(node_id),
                                                        {route, product_route}, config.route_queue_capacity);
                    auto identity = identity_probe::probe(runtime, {Model::kL30, discovered_side, node_id, 0},
                                                          remaining(total_deadline, config.response_timeout * 2));
                    add_verified(candidates, channel, TransportKind::kCanFd, address, std::move(identity), factory);
                } catch (const std::exception &error) {
                    add_partial(candidates, channel, TransportKind::kCanFd, address,
                                partial_identity(Model::kL30, discovered_side, node_id), factory,
                                problem_from_error(error));
                }
            }
        }

        void probe_hop(const std::shared_ptr<transport::Session> &session, const DiscoveryChannel &channel,
                       TransportKind wire, const DiscoveryConfig &config, Clock::time_point total_deadline,
                       const SocketCANDiscoverySource::TransportFactory &factory,
                       std::vector<DiscoveryCandidate> &candidates,
                       const std::shared_ptr<transport::DeviceSession> &device = {},
                       const std::optional<std::vector<uint32_t>> &hop_ids = {}, bool hop_brs = false) {
            const bool brs = wire == TransportKind::kCanFd && (hop_brs || config.hop_brs);
            hop::discover(
                wire == TransportKind::kCanFd, brs,
                hop_ids ? *hop_ids : hop::discovery_id_override(config.o30_request_ids),
                [&](const can::Message &request, const transport::RouteRule &route,
                    const hop::DiscoveryConsumer &consume) {
                    auto inbox = device ? device->observe_rules({route}, config.route_queue_capacity)
                                        : session->subscribe_routes(hop::discovery_routes(request, route),
                                                                    config.route_queue_capacity);
                    exchange_frames(session, std::move(inbox), {request}, config, total_deadline, consume, device);
                },
                [&](hop::DiscoveryResult result) {
                    const DiscoveryAddress address{result.model == Model::kO30 ? "o30_hop_endpoint" : "hop_endpoint",
                                                   result.request_id, hop::expected_response_id(result.request_id),
                                                   false};
                    auto identity = result.identity ? result.identity->device_identity()
                                                    : partial_identity(result.model, HandSide::kUnknown);
                    identity.address = result.request_id;
                    identity.timestamp = Clock::now();
                    if (!result.problem_code.empty()) {
                        add_partial(candidates, channel, wire, address, std::move(identity), factory,
                                    {std::move(result.problem_code), std::move(result.problem_message)}, brs);
                        return;
                    }
                    auto endpoint = endpoint_config(model_spelling(identity.model), identity.side, "hop",
                                                    channel.name(), wire, result.request_id);
                    endpoint.hop_brs = brs;
                    candidates.emplace_back(channel, wire, address, DiscoveryStatus::kVerified, std::move(identity),
                                            transport_spec(channel, wire, factory), declared_capabilities(endpoint),
                                            std::vector<DiscoveryProblem>{}, brs);
                });
        }

        [[nodiscard]] std::vector<DiscoveryChannel> default_channels() {
#if defined(__linux__)
            const std::unique_ptr<struct if_nameindex, decltype(&::if_freenameindex)> links(::if_nameindex(),
                                                                                            &::if_freenameindex);
            if (!links) {
                throw can::TransportIOError("failed to enumerate network interfaces",
                                            std::error_code(errno, std::generic_category()));
            }
            struct Socket {
                int fd;
                ~Socket() {
                    if (fd >= 0) {
                        ::close(fd);
                    }
                }
            } socket{::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0)};
            if (socket.fd < 0) {
                throw can::TransportIOError("failed to open interface query socket",
                                            std::error_code(errno, std::generic_category()));
            }

            std::vector<DiscoveryChannel> channels;
            // Some CAN links have no address in getifaddrs(), even at the
            // packet layer. Identify the link itself in the socket namespace.
            for (const struct if_nameindex *link = links.get(); link->if_name; ++link) {
                ifreq request{};
                std::strncpy(request.ifr_name, link->if_name, sizeof(request.ifr_name) - 1);
                if (::ioctl(socket.fd, SIOCGIFHWADDR, &request) < 0 || request.ifr_hwaddr.sa_family != ARPHRD_CAN ||
                    ::ioctl(socket.fd, SIOCGIFFLAGS, &request) < 0 ||
                    (request.ifr_flags & (IFF_UP | IFF_RUNNING)) != (IFF_UP | IFF_RUNNING)) {
                    continue;
                }
                const bool supports_fd = ::ioctl(socket.fd, SIOCGIFMTU, &request) == 0 && request.ifr_mtu >= CANFD_MTU;
                const std::string name(link->if_name);
                channels.emplace_back("socketcan", name, name,
                                      supports_fd ? TransportKind::kCanFd : TransportKind::kCan, std::nullopt,
                                      std::nullopt, true, supports_fd);
            }
            std::sort(channels.begin(), channels.end(),
                      [](const auto &left, const auto &right) { return left.name() < right.name(); });
            return channels;
#else
            throw UnsupportedOperationError("SocketCAN discovery is only available on Linux");
#endif
        }

        [[nodiscard]] std::unique_ptr<can::CANTransport> default_transport(const std::string &channel,
                                                                           TransportKind wire_protocol) {
#if defined(__linux__)
            return std::make_unique<can::SocketCANTransport>(channel, wire_protocol == TransportKind::kCanFd);
#else
            (void)channel;
            (void)wire_protocol;
            throw UnsupportedOperationError("SocketCAN discovery is only available on Linux");
#endif
        }

        [[nodiscard]] std::vector<DiscoveryChannel> selected_channels(const std::vector<DiscoveryChannel> &available,
                                                                      const DiscoveryConfig &config,
                                                                      const std::string &backend,
                                                                      std::vector<DiscoveryFailure> &failures) {
            if (config.channels.empty()) {
                return available;
            }

            std::vector<DiscoveryChannel> selected;
            for (const auto &requested : config.channels) {
                const auto found =
                    std::find_if(available.begin(), available.end(), [&requested](const DiscoveryChannel &channel) {
                        return channel.name() == requested || channel.native_name() == requested;
                    });
                if (found != available.end()) {
                    selected.push_back(*found);
                } else {
                    failures.emplace_back("enumerate", "channel_not_found",
                                          "requested discovery channel was not found or is not available", requested,
                                          backend, "enumerate", requested, "DiscoveryError");
                }
            }
            return selected;
        }

        template <typename Probe>
        void scan_wire(const DiscoveryChannel &channel, TransportKind wire_protocol, const DiscoveryConfig &config,
                       Clock::time_point total_deadline, const std::string &backend,
                       const SocketCANDiscoverySource::TransportFactory &factory,
                       std::vector<DiscoveryCandidate> &candidates, std::vector<DiscoveryFailure> &failures,
                       Probe probe) {
            std::shared_ptr<transport::Session> session;
            try {
                const auto native_name = channel.native_name();
                session = transport::Session::create(
                    [factory, native_name, wire_protocol] { return factory(native_name, wire_protocol); });
                session->set_route_key_extractor([](const can::Message &message) {
                    if (!message.is_fd && !message.is_extended && message.dlc >= 2 && message.data[0] == 0xc0 &&
                        message.id != 0x27U && message.id != 0x28U) {
                        return transport::RouteKey{0xffU, false};
                    }
                    return hop::discovery_route(message);
                });
                if (Clock::now() >= total_deadline) {
                    throw TimeoutError("discovery total budget exhausted while opening transport");
                }
                probe(session, channel, config, total_deadline, factory, candidates);
            } catch (const std::exception &error) {
                record_failure(failures, backend, "probe_identity", error, channel.name(), channel.native_name());
            }

            if (session) {
                try {
                    session->close();
                } catch (const std::exception &error) {
                    record_failure(failures, backend, "close_probe_session", error, channel.name(),
                                   channel.native_name());
                }
            }
        }
    } // namespace

    void unified_detail::verify_l30_peer(runtime::DeviceRuntime &device, const HandDeviceConfig &config,
                                         runtime::Deadline execution_deadline) {
        if (config.model != Model::kL30) {
            return;
        }
        const auto node = config.address.value_or(1);
        const bool torque = config.l30_protocol == L30Protocol::kTorque;
        if ((torque && node != 2) || (!torque && node != 16)) {
            return;
        }
        const auto peer = l30_probe(torque ? 16 : 2, !torque);
        const auto session = device.session();
        const auto generation = session->health().generation;
        DiscoveryConfig probe;
        probe.send_timeout = config.identity_timeout;
        probe.response_timeout = config.identity_timeout;
        probe.route_queue_capacity = config.route_queue_capacity.value_or(256);
        const auto deadline = std::min(execution_deadline, Clock::now() + probe.send_timeout + probe.response_timeout);
        const auto replies =
            collect(session, {peer.route}, {peer.request}, probe, deadline, RuntimeAccess::attached_session(device));
        if (!replies.empty()) {
            throw IdentityMismatchError("L30 nodes 16 and 2 share write ID 0x02205000");
        }
        const auto health = session->health();
        if (!health.open || health.generation != generation || Clock::now() >= execution_deadline) {
            throw TransportError("L30 shared write address check was interrupted");
        }
    }

    DeviceIdentity select_l30_endpoint(const std::shared_ptr<transport::Session> &session,
                                       const std::shared_ptr<transport::DeviceSession> &device,
                                       HandDeviceConfig &settings) {
        if (!session || settings.model != Model::kL30) {
            throw ValidationError("L30 protocol selection requires a CAN session");
        }
        DiscoveryConfig probe;
        probe.response_timeout = settings.identity_timeout;
        probe.route_queue_capacity = settings.route_queue_capacity.value_or(256);
        if (settings.address) {
            if (*settings.address < 1 || *settings.address > 31) {
                throw ValidationError("L30 node ID must be within 1..31");
            }
            probe.l30_node_ids = {static_cast<uint8_t>(*settings.address)};
        }
        const DiscoveryChannel channel("existing", settings.interface_name, TransportKind::kCanFd);
        std::vector<DiscoveryCandidate> candidates;
        probe_l30(
            session, channel, probe, Clock::now() + probe.total_timeout,
            [](const std::string &, TransportKind) -> std::unique_ptr<can::CANTransport> {
                throw LifecycleError("this L30 identity probe uses the caller's session");
            },
            candidates, device);
        if (candidates.empty()) {
            throw TimeoutError("No L30 replied to an identity probe");
        }
        if (candidates.size() != 1) {
            throw IdentityMismatchError("Multiple L30 identity replies; select a unique endpoint via discovery");
        }
        const auto &candidate = candidates.front();
        if (candidate.status() != DiscoveryStatus::kVerified) {
            throw IdentityMismatchError("The responding L30 did not provide a unique verified identity");
        }
        if (settings.side != HandSide::kUnknown && settings.side != candidate.identity().side) {
            throw IdentityMismatchError("Detected L30 side differs from the configured side");
        }
        settings.address = candidate.address().node_id();
        settings.side = candidate.identity().side;
        settings.l30_protocol =
            candidate.address().scheme() == "l30_z_node_id" ? L30Protocol::kTorque : L30Protocol::kLegacy;
        return candidate.identity();
    }

    std::vector<DiscoveryCandidate> discover_on_device(const DiscoveryConfig &config, const DiscoveryChannel &channel,
                                                       const std::shared_ptr<transport::DeviceSession> &device,
                                                       const std::optional<std::vector<uint32_t>> &hop_ids,
                                                       bool hop_brs) {
        if (!device || channel.kind() == TransportKind::kRs485) {
            throw ValidationError("CAN discovery requires an open CAN device");
        }
        if (hop_ids) {
            auto directed = config;
            directed.o30_request_ids = *hop_ids;
            directed.validate();
        } else {
            config.validate();
        }
        const auto session = device->channel_session();
        const auto deadline = Clock::now() + config.total_timeout;
        const auto wire = channel.kind();
        const auto fd = wire == TransportKind::kCanFd;
        const auto factory = [](const std::string &, TransportKind) -> std::unique_ptr<can::CANTransport> {
            throw LifecycleError("attached discovery requires the original channel owner");
        };
        std::vector<DiscoveryCandidate> found;
        const auto verified = [&] {
            return std::any_of(found.begin(), found.end(),
                               [](const auto &candidate) { return candidate.status() == DiscoveryStatus::kVerified; });
        };
        const auto matches = [&](Model model) {
            const auto &line = declared_capabilities(model).transport;
            return (!channel.nominal_bitrate() || line.nominal_bitrate == channel.nominal_bitrate()) &&
                   (!channel.data_bitrate() || !line.data_bitrate || line.data_bitrate == channel.data_bitrate());
        };
        if (!fd && matches(Model::kL6)) {
            probe_classic(session, channel, config, deadline, factory, found, device);
        }
        // A verified legacy endpoint does not rule out a HOP peer on the
        // same classic wire. Both identity probes are read-only.
        if (Clock::now() < deadline) {
            probe_hop(session, channel, wire, config, deadline, factory, found, device, hop_ids, hop_brs);
        }
        if (fd && !verified() && (channel.provider() != "socketcan" || found.empty()) && Clock::now() < deadline &&
            matches(Model::kL30)) {
            probe_l30(session, channel, config, deadline, factory, found, device);
        }
        return found;
    }

    SocketCANDiscoverySource::SocketCANDiscoverySource()
        : SocketCANDiscoverySource("socketcan", default_channels, default_transport) {}

    SocketCANDiscoverySource::SocketCANDiscoverySource(ChannelEnumerator channel_enumerator,
                                                       TransportFactory transport_factory)
        : SocketCANDiscoverySource("socketcan", std::move(channel_enumerator), std::move(transport_factory)) {}

    SocketCANDiscoverySource::SocketCANDiscoverySource(std::string backend, ChannelEnumerator channel_enumerator,
                                                       TransportFactory transport_factory)
        : backend_(std::move(backend)), channel_enumerator_(std::move(channel_enumerator)),
          transport_factory_(std::move(transport_factory)) {
        if (backend_.empty()) {
            throw ValidationError("discovery backend name must not be empty");
        }
        if (!channel_enumerator_) {
            throw ValidationError("SocketCAN discovery requires a channel enumerator");
        }
        if (!transport_factory_) {
            throw ValidationError("SocketCAN discovery requires a transport factory");
        }
    }

    DiscoveryReport SocketCANDiscoverySource::scan(const DiscoveryConfig &config) {
        const auto started = Clock::now();
        const auto total_deadline = started + config.total_timeout;
        std::vector<DiscoveryFailure> failures;
        std::vector<DiscoveryChannel> available;
        try {
            available = channel_enumerator_();
        } catch (const std::exception &error) {
            record_failure(failures, backend_, "enumerate", error);
            return DiscoveryReport{{}, {}, std::move(failures), Clock::now() - started};
        }

        auto channels = selected_channels(available, config, backend_, failures);
        std::vector<DiscoveryCandidate> candidates;
        if (Clock::now() >= total_deadline) {
            failures.emplace_back("scan", "timeout", "discovery total time budget exhausted during channel enumeration",
                                  std::nullopt, backend_, "enumerate", std::nullopt, "TimeoutError");
            return DiscoveryReport{std::move(channels), {}, std::move(failures), Clock::now() - started};
        }
        for (const auto &channel : channels) {
            if (Clock::now() >= total_deadline) {
                failures.emplace_back("scan", "timeout", "discovery total time budget exhausted", channel.name(),
                                      backend_, "scan", channel.native_name(), "TimeoutError");
                break;
            }
            const auto candidates_before = candidates.size();
            const auto failures_before = failures.size();
            const bool supports_classic = channel.supports_classic();
            const bool supports_fd = channel.supports_fd().value_or(channel.kind() == TransportKind::kCanFd);
            if (!supports_classic && !supports_fd) {
                failures.emplace_back("select_protocol", "unsupported_protocol",
                                      "discovery channel supports neither Classic CAN nor CAN FD", channel.name(),
                                      backend_, "select_protocol", channel.native_name(), "DiscoveryError");
                continue;
            }
            const bool prefer_fd = supports_fd && channel.provider() == "socketcan";
            const auto scan_classic = [&] {
                scan_wire(channel, TransportKind::kCan, config, total_deadline, backend_, transport_factory_,
                          candidates, failures,
                          [](const auto &session, const auto &selected_channel, const auto &selected_config,
                             auto deadline, const auto &factory, auto &found) {
                              probe_classic(session, selected_channel, selected_config, deadline, factory, found);
                              if (Clock::now() < deadline) {
                                  probe_hop(session, selected_channel, TransportKind::kCan, selected_config, deadline,
                                            factory, found);
                              }
                          });
            };
            if (supports_classic && !prefer_fd) {
                scan_classic();
            }
            if (supports_fd && Clock::now() >= total_deadline) {
                failures.emplace_back("scan", "timeout", "discovery total time budget exhausted", channel.name(),
                                      backend_, "scan", channel.native_name(), "TimeoutError");
                break;
            }
            const auto fd_peer_seen = [&] {
                return std::any_of(candidates.begin() + static_cast<std::ptrdiff_t>(candidates_before),
                                   candidates.end(), [](const auto &c) {
                                       return c.wire_protocol() == TransportKind::kCanFd &&
                                              (c.status() == DiscoveryStatus::kVerified ||
                                               c.address().scheme() == "hop_endpoint" ||
                                               c.address().scheme() == "o30_hop_endpoint");
                                   });
            };
            if (supports_fd) {
                scan_wire(channel, TransportKind::kCanFd, config, total_deadline, backend_, transport_factory_,
                          candidates, failures,
                          [&](const auto &session, const auto &selected_channel, const auto &selected_config,
                              auto deadline, const auto &factory, auto &found) {
                              probe_hop(session, selected_channel, TransportKind::kCanFd, selected_config, deadline,
                                        factory, found);
                              if (Clock::now() < deadline && (!prefer_fd || !fd_peer_seen())) {
                                  probe_l30(session, selected_channel, selected_config, deadline, factory, found);
                              }
                          });
            }
            if (prefer_fd && supports_classic && Clock::now() < total_deadline && !fd_peer_seen()) {
                scan_classic();
            }
            if (candidates.size() == candidates_before && failures.size() == failures_before) {
                failures.emplace_back("probe_identity", "no_response", "no hand identity response was received",
                                      channel.name(), backend_, "probe_identity", channel.native_name(),
                                      "DiscoveryError");
            }
        }
        return DiscoveryReport{std::move(channels), std::move(candidates), std::move(failures), Clock::now() - started};
    }
} // namespace linkerbot::hand
