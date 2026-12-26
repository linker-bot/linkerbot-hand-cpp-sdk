#include <linkerbot/hand/protocol/hop_discovery.hpp>

namespace linkerbot::hand::protocol::hop {
    namespace {
        constexpr auto kProduct = o6::hop::kMiProductInfo;
        constexpr uint32_t kBroadcast = 0x7ff;
        constexpr uint32_t kLastReply = 0x7fe;
        constexpr uint8_t kProtocolName = 0x59;
        constexpr std::array<uint32_t, 4> kFallback{0x027, 0x028, 0x001, 0x002};

        can::Message read_request(uint32_t id, uint8_t start, uint8_t length, bool fd, bool brs) {
            // 0x7ff is valid only for this read, never as a device address.
            auto message = build_message(id == kBroadcast ? 0 : id, kProduct, start, length, {}, false);
            message.id = id;
            message.is_fd = fd;
            message.is_brs = fd && brs;
            return message;
        }

        bool matches_wire(const can::Message &reply, bool fd) {
            return !reply.is_extended && reply.is_fd == fd && reply.is_rx.value_or(true);
        }

        struct ReadResult {
            Bytes payload;
            std::string code;
            std::string error;
        };

        ReadResult read(uint32_t id, bool fd, bool brs, uint8_t start, uint8_t length, bool product,
                        const DiscoveryExchange &exchange) {
            ObjectRange range(kProduct, start, length, false);
            const transport::RouteRule route{expected_response_id(id), can::kStandardIdMask, false};
            const auto headers =
                fd ? std::vector<ObjectRange::Header>{{kProduct, start, length}} : range.classic_reads();
            unsigned first_fragments = 0;
            bool saw_product = false;
            std::string malformed;
            for (size_t index = 0; index < headers.size(); ++index) {
                const auto &header = headers[index];
                const auto stage = fd ? std::nullopt : std::optional<size_t>{index};
                const bool check_collision = product && index == 0;
                exchange(read_request(id, header[1], header[2], fd, brs), route, [&](const can::Message &reply) {
                    if (reply.id != route.value || !matches_wire(reply, fd)) {
                        return false;
                    }
                    const auto *data = reply.data.data();
                    if (product) {
                        if (!reply.dlc || data[0] != kProduct || (reply.dlc > 1 && data[1] >= length)) {
                            return false;
                        }
                        saw_product = true;
                        if (check_collision && reply.dlc >= kHeaderBytes && data[1] == start) {
                            ++first_fragments;
                        }
                    } else if (!reply.dlc || (data[0] != kProduct && mi_of(data[0]) != 0x4f)) {
                        return false;
                    }
                    try {
                        if (product) {
                            range.offer(data, reply.dlc, stage);
                        } else {
                            range.offer_response(data, reply.dlc, false, stage);
                        }
                    } catch (const std::invalid_argument &error) {
                        malformed = error.what();
                        return !check_collision;
                    }
                    return !check_collision && (fd ? range.complete() : range.stage_complete(index));
                });
                if (first_fragments > 1) {
                    return {{}, "address_collision", "multiple product responses used the same HOP endpoint"};
                }
                if (product && !saw_product) {
                    return {};
                }
                if (product && first_fragments == 0 && malformed.empty()) {
                    return {{}, "product_code_incomplete", "HOP product response is missing its first fragment"};
                }
                if (!malformed.empty()) {
                    return {{}, "protocol_error", std::move(malformed)};
                }
                if (!(fd ? range.complete() : range.stage_complete(index))) {
                    if (product) {
                        return {{}, "product_code_incomplete", "incomplete HOP product response"};
                    }
                    return {{}, "identity_timeout", "HOP product model responded but complete identity timed out"};
                }
            }
            return {range.data(), {}, {}};
        }

        std::optional<DiscoveryResult> identify(uint32_t id, bool fd, bool brs, const DiscoveryExchange &exchange,
                                                bool broadcast_seen) {
            DiscoveryResult result{id, Model::kUnknown, std::nullopt, {}, {}};
            auto product = read(id, fd, brs, 0, 16, true, exchange);
            if (!product.code.empty()) {
                result.problem_code = std::move(product.code);
                result.problem_message = std::move(product.error);
                return result;
            }
            if (product.payload.empty()) {
                if (!broadcast_seen) {
                    return std::nullopt;
                }
                result.problem_code = "identity_timeout";
                result.problem_message = "HOP broadcast responded but directed product query timed out";
                return result;
            }
            const auto end = std::find(product.payload.begin(), product.payload.end(), uint8_t{0});
            result.model = identity_probe::hop_model_from_product_code(std::string(product.payload.begin(), end));
            if (result.model == Model::kUnknown) {
                result.problem_code = "unsupported_product";
                result.problem_message = "HOP product response has no supported model";
                return result;
            }

            IdentityReader reader(model_spelling(result.model));
            const auto offer = [&](const Bytes &data) {
                try {
                    reader.offer(data);
                    return true;
                } catch (const IdentityMismatchError &error) {
                    result.problem_code = "identity_mismatch";
                    result.problem_message = error.what();
                } catch (const UnsupportedOperationError &error) {
                    result.problem_code = "unsupported_firmware";
                    result.problem_message = error.what();
                } catch (const std::invalid_argument &error) {
                    result.problem_code = "protocol_error";
                    result.problem_message = error.what();
                }
                return false;
            };
            if (!offer(product.payload)) {
                return result;
            }
            while (!reader.done()) {
                const auto field = reader.request();
                auto value = read(id, fd, brs, field.si, field.length, false, exchange);
                if (!value.code.empty()) {
                    result.problem_code = std::move(value.code);
                    result.problem_message = std::move(value.error);
                    return result;
                }
                if (!offer(value.payload)) {
                    return result;
                }
            }

            if (!reader.reported_side()) {
                result.problem_code = "missing_side";
                result.problem_message = "HOP identity does not provide a verified hand side";
            }
            result.identity.emplace(std::move(reader));
            return result;
        }
    } // namespace

    transport::RouteKey discovery_route(const can::Message &message) {
        if (!message.is_extended && message.id >= kResponseIdOffset && message.id <= kLastReply && message.dlc >= 2 &&
            message.data[0] == kProduct && message.data[1] == kProtocolName) {
            return {kBroadcast, false};
        }
        return {message.id, message.is_extended};
    }

    std::vector<transport::RouteKey> discovery_routes(const can::Message &request,
                                                      const transport::RouteRule &response) {
        if (request.id == kBroadcast) {
            return {{kBroadcast, false}};
        }
        // A directed name read can receive a split fragment or an error on
        // its ordinary endpoint as well as a grouped name reply.
        if (request.data[1] == kProtocolName) {
            return {{response.value, false}, {kBroadcast, false}};
        }
        return {{response.value, response.extended}};
    }

    std::vector<uint32_t> discovery_id_override(const std::vector<uint32_t> &legacy_ids) {
        if (std::equal(legacy_ids.begin(), legacy_ids.end(), kLegacyDiscoveryIds.begin(), kLegacyDiscoveryIds.end())) {
            return {};
        }
        return legacy_ids;
    }

    void discover(bool fd, bool brs, const std::vector<uint32_t> &directed_ids, const DiscoveryExchange &exchange,
                  const DiscoverySink &emit) {
        if (!directed_ids.empty()) {
            for (const auto id : directed_ids) {
                if (auto result = identify(id, fd, brs, exchange, false)) {
                    emit(std::move(*result));
                }
            }
            return;
        }

        struct Reply {
            unsigned count = 0;
            bool valid = false;
        };
        std::map<uint32_t, Reply> replies;
        const transport::RouteRule route{kResponseIdOffset, kResponseIdOffset, false};
        const uint8_t length = fd ? 8 : 3;
        exchange(read_request(kBroadcast, kProtocolName, length, fd, brs), route, [&](const can::Message &reply) {
            const auto *data = reply.data.data();
            if (!matches_wire(reply, fd) || reply.id < kResponseIdOffset || reply.id > kLastReply || reply.dlc < 2 ||
                data[0] != kProduct || data[1] != kProtocolName) {
                return false;
            }
            auto &response = replies[reply.id - kResponseIdOffset];
            ++response.count;
            try {
                const auto frame = decode_fragment(data, reply.dlc);
                response.valid = frame.edl == length &&
                                 identity_detail::upper(hand::detail::text(frame.payload, 0, length)) == "HOP";
            } catch (const std::invalid_argument &) {
                response.valid = false;
            } catch (const ProtocolError &) {
                response.valid = false;
            }
            return false;
        });

        if (replies.empty()) {
            for (const auto id : kFallback) {
                if (auto result = identify(id, fd, brs, exchange, false)) {
                    emit(std::move(*result));
                }
            }
            return;
        }
        for (const auto &[id, response] : replies) {
            if (response.count > 1) {
                emit({id, Model::kUnknown, {}, "address_collision", "multiple replies used the same HOP endpoint"});
            } else if (!response.valid) {
                emit({id, Model::kUnknown, {}, "protocol_error", "invalid HOP broadcast response"});
            } else if (auto result = identify(id, fd, brs, exchange, true)) {
                emit(std::move(*result));
            }
        }
    }
} // namespace linkerbot::hand::protocol::hop
