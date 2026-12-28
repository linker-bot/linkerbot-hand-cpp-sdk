#include "probe.hpp"
#include "../unified/detail/runtime_access.hpp"
#include "classic_serial.hpp"

#include <algorithm>
#include <any>
#include <array>
#include <optional>
#include <string>
#include <utility>

#include <linkerbot/hand/errors.hpp>
#include <linkerbot/hand/l20/protocol_backend.hpp>
#include <linkerbot/hand/l20lite/protocol_backend.hpp>
#include <linkerbot/hand/l30/protocol_backend.hpp>
#include <linkerbot/hand/l30/version.hpp>
#include <linkerbot/hand/l6/protocol_backend.hpp>
#include <linkerbot/hand/o30/protocol.hpp>
#include <linkerbot/hand/o30/transaction.hpp>
#include <linkerbot/hand/o30/version.hpp>
#include <linkerbot/hand/o6/protocol_backend.hpp>
#include <linkerbot/hand/protocol/hop_identity.hpp>

namespace linkerbot::hand::identity_probe {
    namespace {
        [[nodiscard]] std::optional<IdentitySide> identity_side(HandSide side) {
            switch (side) {
            case HandSide::kLeft:
                return IdentitySide::kLeft;
            case HandSide::kRight:
                return IdentitySide::kRight;
            case HandSide::kUnknown:
                return std::nullopt;
            }
            return std::nullopt;
        }

        [[nodiscard]] HandSide public_side(IdentitySide side) noexcept {
            return side == IdentitySide::kLeft ? HandSide::kLeft : HandSide::kRight;
        }

        void assign_if_present(std::optional<std::string> &target, const std::string &value) {
            if (!value.empty()) {
                target = value;
            }
        }

        template <class Version> struct ClassicVersions {
            const Version &pcb;
            const Version &firmware;
            const Version &mechanical;
        };
        template <class Version>
        ClassicVersions(const Version &, const Version &, const Version &) -> ClassicVersions<Version>;

        template <typename Version>
        [[nodiscard]] DeviceIdentity
        classic_identity(const Target &target, const ModelRule &rule, const std::string &product_code,
                         const ClassicVersions<Version> &versions, std::chrono::steady_clock::time_point timestamp) {
            const auto side = identity_side(target.expected_side);
            if (!side) {
                throw IdentityProtocolError("classic CAN identity requires a configured hand side");
            }

            const auto factory = parse_factory_identity(product_code, rule.factory_prefixes, *side);
            DeviceIdentity identity;
            identity.model = target.model;
            identity.side = public_side(factory.side);
            identity.address = target.request_id;
            identity.product_code = factory.product_code;
            identity.serial_number = factory.serial_number;
            identity.sensor_variant = factory.sensor_variant;
            identity.raw_identity.assign(product_code.begin(), product_code.end());
            identity.version_triplets = {
                {"hardware", {versions.pcb.major, versions.pcb.minor, versions.pcb.patch}},
                {"firmware", {versions.firmware.major, versions.firmware.minor, versions.firmware.patch}},
                {"mechanical", {versions.mechanical.major, versions.mechanical.minor, versions.mechanical.patch}}};
            identity.firmware_version = versions.firmware.to_string();
            identity.hardware_version = versions.pcb.to_string();
            identity.mechanical_version = versions.mechanical.to_string();
            identity.timestamp = timestamp;
            return identity;
        }

        template <typename Version, typename SerialPlan, typename PcbPlan, typename FirmwarePlan,
                  typename MechanicalPlan>
        [[nodiscard]] DeviceIdentity probe_classic(const std::shared_ptr<runtime::DeviceRuntime> &runtime,
                                                   const Target &target, const ModelRule &rule,
                                                   runtime::Deadline deadline, SerialPlan serial_plan, PcbPlan pcb_plan,
                                                   FirmwarePlan firmware_plan, MechanicalPlan mechanical_plan) {
            if (target.request_id != 0x27U && target.request_id != 0x28U) {
                throw IdentityProtocolError("unknown classic CAN identity endpoint");
            }

            auto operation = runtime->operation("identity.classic", deadline);
            if (unified_detail::RuntimeAccess::uses_response_windows(*runtime)) {
                std::array<protocol::TransactionPlan, 4> parts{
                    serial_plan(target.request_id), pcb_plan(target.request_id), firmware_plan(target.request_id),
                    mechanical_plan(target.request_id)};
                parts[0].consume = classic_serial(target.request_id, target.model);
                protocol::TransactionPlan batch;
                batch.domain = "version.identity";
                batch.gap = std::chrono::milliseconds{5};
                for (const auto &part : parts) {
                    batch.frames.insert(batch.frames.end(), part.frames.begin(), part.frames.end());
                    batch.keys.insert(batch.keys.end(), part.keys.begin(), part.keys.end());
                }
                batch.consume = [parts = std::move(parts),
                                 values = std::array<std::any, 4>{}](const can::Message &message) mutable {
                    bool matched = false;
                    for (size_t i = 0; i < parts.size(); ++i) {
                        auto progress = parts[i].consume(message);
                        if (progress.kind == protocol::ProgressKind::failed) {
                            return progress;
                        }
                        matched = matched || progress.kind != protocol::ProgressKind::unmatched;
                        if (i == 0 && progress.kind == protocol::ProgressKind::pending) {
                            values[0].reset();
                        }
                        if (progress.kind == protocol::ProgressKind::complete) {
                            if (values[i].has_value()) {
                                const bool conflict = i == 0 ? std::any_cast<std::string>(values[i]) !=
                                                                   std::any_cast<std::string>(progress.value)
                                                             : std::any_cast<Version>(values[i]).to_string() !=
                                                                   std::any_cast<Version>(progress.value).to_string();
                                if (conflict) {
                                    throw ProtocolError("identity response conflicts with a duplicate");
                                }
                            }
                            values[i] = std::move(progress.value);
                        }
                    }
                    if (std::all_of(values.begin(), values.end(),
                                    [](const auto &value) { return value.has_value(); })) {
                        // Progress owns the std::any payload; lifecycle regressions
                        // exercise destruction of the complete identity result.
                        // NOLINTNEXTLINE(clang-analyzer-cplusplus.NewDeleteLeaks)
                        return protocol::Progress::complete(values);
                    }
                    return matched ? protocol::Progress::pending() : protocol::Progress::unmatched();
                };
                const auto values = runtime->query<std::array<std::any, 4>>(std::move(batch), deadline);
                const auto pcb = std::any_cast<Version>(values[1]);
                const auto firmware = std::any_cast<Version>(values[2]);
                const auto mechanical = std::any_cast<Version>(values[3]);
                return classic_identity(target, rule, std::any_cast<std::string>(values[0]),
                                        ClassicVersions{pcb, firmware, mechanical},
                                        runtime->response_provenance().received_at);
            }
            auto serial = serial_plan(target.request_id);
            // L20Lite can send a fourth fragment, including a short final DLC.
            // Do not verify a truncated product code after only three frames.
            if (target.model == Model::kL20Lite) {
                serial.consume = classic_serial(target.request_id, target.model);
            }
            auto product_code = runtime->query<std::string>(std::move(serial), deadline);
            const auto pcb = runtime->query<Version>(pcb_plan(target.request_id), deadline);
            const auto firmware = runtime->query<Version>(firmware_plan(target.request_id), deadline);
            const auto mechanical = runtime->query<Version>(mechanical_plan(target.request_id), deadline);
            return classic_identity(target, rule, product_code, ClassicVersions{pcb, firmware, mechanical},
                                    runtime->response_provenance().received_at);
        }

        [[nodiscard]] protocol::TransactionPlan l30_plan(uint8_t node_id, uint8_t host_id, uint8_t subcommand) {
            return l30::protocol::request_plan(l30::protocol::request_frame(
                node_id, host_id, l30::protocol::kParentConfig, subcommand, l30::protocol::kAccessRead,
                l30::protocol::empty_request_payload(), l30::protocol::kEmptyRequestBytes));
        }

        [[nodiscard]] DeviceIdentity probe_l30(const std::shared_ptr<runtime::DeviceRuntime> &runtime,
                                               const Target &target, runtime::Deadline deadline) {
            if (target.request_id < l30::protocol::kNodeIdMin || target.request_id > l30::protocol::kNodeIdMax ||
                target.host_id > l30::protocol::kHostIdMax) {
                throw ValidationError("L30 identity target requires node ID 1..31 and host ID 0..31");
            }

            const auto node_id = static_cast<uint8_t>(target.request_id);
            auto operation = runtime->operation("identity.l30", deadline);
            const auto raw_info = runtime->query<std::vector<uint8_t>>(
                l30_plan(node_id, target.host_id, l30::protocol::kSubDeviceInfo), deadline);
            auto info = l30::decode_device_info_response(raw_info);
            const auto raw_code = runtime->query<std::vector<uint8_t>>(
                l30_plan(node_id, target.host_id, l30::protocol::kSubProductCode), deadline);
            const auto product_code = l30::protocol::decode_ascii_response(raw_code.data(), raw_code.size());
            l30::verify_device_info(info, node_id, identity_side(target.expected_side), product_code);

            DeviceIdentity identity;
            identity.model = Model::kL30;
            identity.side = info.hand_side == l30::HandSide::kLeft ? HandSide::kLeft : HandSide::kRight;
            identity.address = info.node_id;
            identity.product_code = product_code;
            identity.serial_number = std::to_string(info.serial_number);
            identity.reported_side = identity.side;
            identity.sensor_variant = std::string(1, info.sensor_type);
            auto payload = l30::protocol::decode_response_payload(raw_info.data(), raw_info.size(),
                                                                  l30::protocol::kDeviceInfoBytes);
            identity.raw_identity.insert(identity.raw_identity.end(), payload.begin(), payload.end());
            identity.raw_identity.insert(identity.raw_identity.end(), product_code.begin(), product_code.end());
            identity.version_triplets = {
                {"hardware", {info.hardware_version.major, info.hardware_version.minor, info.hardware_version.patch}},
                {"firmware", {info.software_version.major, info.software_version.minor, info.software_version.patch}},
                {"mechanical",
                 {info.structure_version.major, info.structure_version.minor, info.structure_version.patch}}};
            identity.firmware_version = info.software_version.to_string();
            identity.hardware_version = info.hardware_version.to_string();
            identity.mechanical_version = info.structure_version.to_string();
            identity.timestamp = runtime->response_provenance().received_at;
            return identity;
        }

        [[nodiscard]] std::vector<uint8_t> read_o30_range(const std::shared_ptr<runtime::DeviceRuntime> &runtime,
                                                          uint32_t request_id, uint8_t offset, uint8_t length,
                                                          runtime::Deadline deadline) {
            return runtime->query<std::vector<uint8_t>>(
                o30::protocol::transaction(request_id, o30::protocol::kMiProductInfo, offset, length, {}, false),
                deadline);
        }

        [[nodiscard]] DeviceIdentity probe_o30(const std::shared_ptr<runtime::DeviceRuntime> &runtime,
                                               const Target &target, runtime::Deadline deadline) {
            if (target.request_id > 0x3FFU) {
                throw ValidationError("O30 identity request ID must leave an 11-bit response ID");
            }

            auto operation = runtime->operation("identity.o30", deadline);
            auto blob = read_o30_range(runtime, target.request_id, 0, o30::protocol::kProductInfoBytes, deadline);
            if (o30::product_info_uses_documented_layout(blob)) {
                auto tail = read_o30_range(runtime, target.request_id, 0xE1, 0x18, deadline);
                blob.insert(blob.end(), tail.begin(), tail.end());
            }
            auto info = o30::decode_product_info_blob(blob);
            // Discovery may intentionally leave O30 side unresolved. Validate
            // every device-reported identity field first, then allow an
            // explicit HandDevice side to resolve only an absent side.
            const auto reported_side = verified_o30_side(info);
            const auto expected_side = identity_side(target.expected_side);
            if (expected_side && reported_side && *expected_side != *reported_side) {
                throw IdentityMismatchError("O30 side does not match expected side");
            }

            DeviceIdentity identity;
            identity.model = Model::kO30;
            if (reported_side) {
                identity.side = public_side(*reported_side);
            } else if (expected_side) {
                identity.side = public_side(*expected_side);
            }
            assign_if_present(identity.product_code, info.model);
            if (!protocol::hop::missing_uid(info.device_uid)) {
                identity.device_uid = info.device_uid;
            }
            assign_if_present(identity.firmware_version, info.app_version);
            assign_if_present(identity.protocol_name, info.protocol_name);
            assign_if_present(identity.protocol_version, info.protocol_version);
            assign_if_present(identity.hardware_version, info.control_hw_version);
            assign_if_present(identity.mechanical_version, info.mechanical_version);
            identity.timestamp = runtime->response_provenance().received_at;
            return identity;
        }
    } // namespace

    const std::vector<ModelRule> &model_rules() {
        static const std::vector<ModelRule> rules{
            {Model::kL6, TransportKind::kCan, {"LHL6"}, {"L6", "LHL6"}, true, HopFamily::kSixAxisL6},
            {Model::kO6, TransportKind::kCan, {"LHO6"}, {"O6", "LHO6"}, true, HopFamily::kSixAxis},
            {Model::kO6B, TransportKind::kCanFd, {}, {"O6B", "LHO6B"}, false, HopFamily::kSixAxis},
            {Model::kL20Lite, TransportKind::kCan, {"LHT10"}},
            {Model::kL20, TransportKind::kCan, {"L20", "LHT20", "L25", "LHL25", "LHG20"}, {}, true},
            {Model::kL30, TransportKind::kCanFd, {}},
            {Model::kO30, TransportKind::kCanFd, {}, {"O30", "O30I"}, false, HopFamily::kO30},
            {Model::kA30, TransportKind::kCanFd, {}, {"A30", "LHA30"}, false, HopFamily::kA30},
        };
        return rules;
    }

    const ModelRule &rule_for(Model model) {
        const auto &rules = model_rules();
        const auto found =
            std::find_if(rules.begin(), rules.end(), [model](const ModelRule &rule) { return rule.model == model; });
        if (found == rules.end()) {
            throw UnsupportedOperationError("no identity probe is registered for the requested model");
        }
        return *found;
    }

    static Model model_from_prefix(const std::string &prefix, bool hop) {
        for (const auto &rule : model_rules()) {
            for (const auto expected : hop ? rule.hop_prefixes : rule.factory_prefixes) {
                if (prefix == expected) {
                    return rule.model;
                }
            }
        }
        return Model::kUnknown;
    }

    Model classic_model_from_product_code(std::string_view code) {
        return model_from_prefix(identity_detail::upper(identity_detail::split_product(code).front()), false);
    }

    HopProduct parse_hop_product(std::string_view value, bool device_uid) {
        // Older firmware may return an opaque UTF-8 UID instead of a product code.
        if (device_uid && std::any_of(value.begin(), value.end(), [](unsigned char c) { return c > 0x7f; })) {
            return {};
        }
        const auto parts = identity_detail::split_hop_product(value);
        HopProduct product;
        product.model = model_from_prefix(identity_detail::upper(parts.front()), true);
        if (product.model == Model::kUnknown) {
            return {};
        }
        // A short model field is only 16 bytes and may truncate a long code.
        // The 32-byte UID must provide complete evidence before it can refine it.
        if (parts.size() >= 4 && !parts[1].empty() && !parts[2].empty()) {
            const auto side = identity_detail::upper(parts[3]);
            if (side == "L" || side == "R" || side == "LEFT" || side == "RIGHT") {
                product.side = identity_detail::parse_side(side);
                product.serial = parts[2];
            }
        }
        if (device_uid && !product.side) {
            if (product.model == Model::kO6B || parts.size() >= 4) {
                throw IdentityProtocolError("incomplete HOP factory UID or invalid side");
            }
            return {};
        }
        return product;
    }

    Model hop_model_from_product_code(std::string_view code) { return parse_hop_product(code, false).model; }

    std::optional<IdentitySide> verified_o30_side(const o30::ProductInfo &info) {
        auto product = parse_hop_product(info.model, false);
        if (product.model != Model::kO30) {
            throw IdentityMismatchError("expected O30/O30i product model, got " + info.model);
        }
        if (identity_detail::upper(info.protocol_name) != "HOP" || info.protocol_version.empty() ||
            info.device_uid.empty() || info.app_version.empty()) {
            throw IdentityProtocolError("O30 requires HOP protocol, version, device UID and app version");
        }
        protocol::hop::merge_uid(product.model, product.side, parse_hop_product(info.device_uid, true));
        protocol::hop::merge_side(product.side, identity_detail::parse_side(info.hand_side));
        return product.side;
    }

    DeviceIdentity six_axis_hop_identity(const std::vector<uint8_t> &blob, Model model, HandSide side,
                                         uint32_t address) {
        // Native L6/O6 read MI 0x41 in one transfer. Apply the same field checks
        // as discovery without additional bus requests.
        protocol::hop::IdentityReader reader(model_spelling(model));
        try {
            while (!reader.done()) {
                const auto field = reader.request();
                if (blob.size() < static_cast<size_t>(field.si) + field.length) {
                    throw IdentityProtocolError("short HOP product record");
                }
                const auto start = blob.begin() + field.si;
                reader.offer({start, start + field.length});
            }
        } catch (const std::invalid_argument &error) {
            throw IdentityProtocolError(error.what());
        } catch (const UnsupportedOperationError &error) {
            throw IdentityProtocolError(error.what());
        }
        if (reader.reported_side() && reader.reported_side() != identity_side(side)) {
            throw IdentityMismatchError("HOP reported side does not match configuration");
        }
        auto result = reader.device_identity();
        result.side = side;
        result.address = address;
        // These two native managers expose the factory serial segment, not
        // the complete UID used by the shared HandDevice profile.
        result.serial_number.reset();
        if (result.device_uid) {
            const auto product = parse_hop_product(*result.device_uid, true);
            if (!product.serial.empty()) {
                result.product_code = result.device_uid;
                result.serial_number = product.serial;
            }
        }
        return result;
    }

    ClassicProduct classify_classic_product(std::string_view product, uint32_t address) {
        ClassicProduct result;
        result.product = product;
        try {
            result.model = classic_model_from_product_code(product);
            const auto fields = identity_detail::split_product(product);
            const auto side = fields.size() > 3 ? identity_detail::upper(fields[3]) : std::string{};
            if (side == "L" || side == "R") {
                result.side = side == "L" ? HandSide::kLeft : HandSide::kRight;
            }
            if (result.model == Model::kUnknown) {
                result.code = "unknown_model";
                result.message = "unrecognized classic product code '" + result.product + "'";
            } else if (result.side == HandSide::kUnknown) {
                result.code = "malformed_identity";
                result.message = "classic product code has no valid hand side";
            } else {
                result.product = parse_factory_identity(product, rule_for(result.model).factory_prefixes,
                                                        *identity_side(result.side))
                                     .product_code;
                if (address != l6::kLeftArbitrationId && address != l6::kRightArbitrationId) {
                    result.code = "unsupported_address";
                    result.message = "classic control supports only the default 0x27/0x28 addresses";
                } else if ((address == l6::kLeftArbitrationId) != (result.side == HandSide::kLeft)) {
                    result.code = "identity_mismatch";
                    result.message = "product code side disagrees with the responding CAN address";
                } else {
                    result.code = "identity_pending";
                    result.message = "complete classic identity needs verification";
                }
            }
        } catch (const IdentityProtocolError &error) {
            result.code = "malformed_identity";
            result.message = error.what();
        }
        return result;
    }

    protocol::TransactionPlan classic_product_plan(uint32_t arbitration_id) {
        return l6::protocol::read_serial(arbitration_id);
    }

    DeviceIdentity probe(const std::shared_ptr<runtime::DeviceRuntime> &runtime, const Target &target,
                         std::chrono::milliseconds timeout) {
        if (!runtime) {
            throw ValidationError("identity probe requires a runtime");
        }
        if (timeout.count() <= 0) {
            throw ValidationError("identity probe timeout must be positive");
        }

        const auto &rule = rule_for(target.model);
        const auto deadline = runtime::deadline_after(timeout);
        switch (target.model) {
        case Model::kL6:
            return probe_classic<l6::Version>(
                runtime, target, rule, deadline, l6::protocol::read_serial,
                [](uint32_t id) { return l6::protocol::read_version(id, l6::kPcbVersionOpcode); },
                [](uint32_t id) { return l6::protocol::read_version(id, l6::kFirmwareVersionOpcode); },
                [](uint32_t id) { return l6::protocol::read_version(id, l6::kMechanicalVersionOpcode); });
        case Model::kO6:
            return probe_classic<o6::Version>(runtime, target, rule, deadline, o6::protocol::read_version_sn,
                                              o6::protocol::read_version_pcb, o6::protocol::read_version_firmware,
                                              o6::protocol::read_version_mechanical);
        case Model::kL20Lite:
            return probe_classic<l20lite::Version>(runtime, target, rule, deadline, l20lite::protocol::read_version_sn,
                                                   l20lite::protocol::read_version_pcb,
                                                   l20lite::protocol::read_version_firmware,
                                                   l20lite::protocol::read_version_mechanical);
        case Model::kL20:
            return probe_classic<l20::Version>(runtime, target, rule, deadline, l20::protocol::read_version_sn,
                                               l20::protocol::read_version_pcb, l20::protocol::read_version_firmware,
                                               l20::protocol::read_version_mechanical);
        case Model::kL30:
            return probe_l30(runtime, target, deadline);
        case Model::kO30:
            return probe_o30(runtime, target, deadline);
        default: // HOP-only devices read identity through the shared object device.
            break;
        }
        throw UnsupportedOperationError("no identity probe is registered for the requested model");
    }
} // namespace linkerbot::hand::identity_probe
