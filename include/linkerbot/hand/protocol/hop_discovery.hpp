#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <linkerbot/can/frame.hpp>
#include <linkerbot/hand/protocol/hop_identity.hpp>
#include <linkerbot/transport/session.hpp>

namespace linkerbot::hand::protocol::hop {
    struct DiscoveryResult {
        uint32_t request_id;
        Model model = Model::kUnknown;
        std::optional<IdentityReader> identity;
        std::string problem_code;
        std::string problem_message;
    };

    // The exchange subscribes before sending, drops pre-request frames and
    // waits within the caller's budget. The consumer returns true to finish
    // early; it is only invoked synchronously during this exchange.
    using DiscoveryConsumer = std::function<bool(const can::Message &)>;
    using DiscoveryExchange = std::function<void(const can::Message &, const transport::RouteRule &,
                                                 const DiscoveryConsumer &)>;
    using DiscoverySink = std::function<void(DiscoveryResult)>;

    // Empty directed_ids selects broadcast with the standard fallback list.
    // A caller that already supplied addresses retains a directed-only scan.
    void discover(bool can_fd, bool brs, const std::vector<uint32_t> &directed_ids,
                  const DiscoveryExchange &exchange, const DiscoverySink &emit);

    // Legacy Session discovery shares a socket with the classic and L30
    // probes; group only the HOP name replies, retaining each raw CAN ID.
    [[nodiscard]] transport::RouteKey discovery_route(const can::Message &message);
    [[nodiscard]] std::vector<transport::RouteKey> discovery_routes(const can::Message &request,
                                                                     const transport::RouteRule &response);
    inline constexpr std::array<uint32_t, 2> kLegacyDiscoveryIds{0x001, 0x002};
    [[nodiscard]] std::vector<uint32_t> discovery_id_override(const std::vector<uint32_t> &legacy_ids);
} // namespace linkerbot::hand::protocol::hop
