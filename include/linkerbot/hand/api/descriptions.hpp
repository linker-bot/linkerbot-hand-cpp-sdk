#pragma once

#include <linkerbot/hand/api/config.hpp>
#include <map>

namespace linkerbot::hand {
    // Offline inspection does not need a concrete request ID even for
    // endpoints where selecting an address is mandatory before opening.
    DeviceCapabilities inspect_endpoint(std::string_view model, HandSide side, std::string_view protocol,
                                        TransportKind wire);
    std::optional<CommandCapability> stall_field(const DeviceCapabilities &profile, CommandSemantic field);
    std::optional<std::vector<std::vector<int>>> tactile_layout(std::string_view model, std::string_view sensor,
                                                                unsigned rows, unsigned columns, unsigned maximum_rows,
                                                                unsigned maximum_columns, bool rectangular,
                                                                const std::map<std::string, unsigned> &counts);
    double wrist_feedback(std::string_view protocol, double raw, double lower, double upper);
} // namespace linkerbot::hand
