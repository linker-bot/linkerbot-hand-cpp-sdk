#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <linkerbot/hand/identity.hpp>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace linkerbot::hand::modbus {
    using Words = std::vector<uint16_t>;
    using Shape = std::pair<unsigned, unsigned>;

    struct RegisterLayout {
        size_t count;
        std::vector<size_t> offsets;

        Words encode(const Words &values) const {
            if (values.size() != offsets.size()) {
                throw std::invalid_argument("command length does not match register layout");
            }
            Words block(count);
            for (size_t i = 0; i < values.size(); ++i) {
                block.at(offsets[i]) = values[i];
            }
            return block;
        }

        Words decode(const Words &block) const {
            if (block.size() != count) {
                throw std::invalid_argument("response length does not match register layout");
            }
            Words values;
            values.reserve(offsets.size());
            for (auto offset : offsets) {
                values.push_back(block.at(offset));
            }
            return values;
        }
    };

    // Device register addresses only. RTU framing, bus ownership and CRC
    // belong to linkerbot-transport, including on a shared RS485 channel.
    struct RegisterProfile {
        RegisterLayout joints;
        std::map<std::string, uint16_t> writes;
        std::map<std::string, std::pair<uint8_t, uint16_t>> reads;
        uint16_t identity, identity_count;
        uint16_t selector, matrix, max_cells;
        std::optional<uint16_t> size;
        uint16_t cell_max;
        uint8_t selector_function;
        bool variable;
        Words pcb, firmware, mechanical;                // Revision word indices in the identity block.
        std::optional<size_t> uid_start;                // Opaque revisions, low-byte-first factory UID.
        std::optional<uint16_t> clear_faults_address{}; // FC16, independent of the FC04 fault read.
        std::optional<uint16_t> fault_max{};            // Unspecified fault codes retain all 16 bits.
    };

    inline const RegisterProfile &profile(const std::string &model) {
        static const RegisterProfile o6{{6, {0, 1, 2, 3, 4, 5}},
                                        {{"angles", 0}, {"torques", 6}, {"speeds", 12}},
                                        {{"angles", {4, 0}},
                                         {"torques", {4, 6}},
                                         {"measured_speeds", {4, 12}},
                                         {"temperatures", {4, 18}},
                                         {"faults", {4, 24}}},
                                        30,
                                        15,
                                        18,
                                        45,
                                        225,
                                        {},
                                        255,
                                        0x10,
                                        true,
                                        {6, 7, 8},
                                        {9, 10, 11},
                                        {12, 13, 14},
                                        {}};
        static const RegisterProfile l6 = [] {
            auto p = o6;
            p.identity = 154;
            p.identity_count = 10;
            p.pcb = {9};
            p.firmware = {6, 7, 8};
            p.mechanical.clear();
            p.selector = 36;
            p.matrix = 56;
            p.max_cells = 72;
            p.selector_function = 0x06;
            p.variable = false;
            p.writes.insert({{"stall_thresholds", 18}, {"stall_detection_times", 24}, {"stall_hold_torques", 30}});
            p.reads.insert({{"currents", {4, 30}},
                            {"configured_speeds", {3, 12}},
                            {"configured_angles", {3, 0}},
                            {"configured_torques", {3, 6}},
                            {"stall_thresholds", {3, 18}},
                            {"stall_detection_times", {3, 24}},
                            {"stall_hold_torques", {3, 30}}});
            return p;
        }();
        static const RegisterProfile l20{
            {30, {5, 0, 10, 25, 6, 11, 26, 7, 12, 27, 8, 13, 28, 9, 14, 29}},
            {{"angles", 0}, {"speeds", 30}, {"torques", 60}, {"temperature_limits", 120}, {"current_limits", 150}},
            {{"angles", {4, 0}},
             {"measured_speeds", {4, 30}},
             {"configured_speeds", {3, 30}},
             {"configured_angles", {3, 0}},
             {"configured_torques", {3, 60}},
             {"faults", {4, 90}},
             {"temperatures", {4, 120}},
             {"torques", {4, 60}},
             {"temperature_limits", {3, 120}},
             {"currents", {4, 150}},
             {"current_limits", {3, 150}},
             {"force_fns", {4, 180}},
             {"force_fts", {4, 185}},
             {"force_fds", {4, 190}},
             {"force_px", {4, 195}}},
            200,
            23,
            198,
            223,
            96,
            199,
            65535,
            0x06,
            false,
            {0, 1},
            {2, 3},
            {4, 5},
            12,
            90,
            255};
        if (model == "L6") {
            return l6;
        }
        if (model == "O6") {
            return o6;
        }
        if (model == "L20") {
            return l20;
        }
        throw std::invalid_argument("unsupported RS485 hand model");
    }

    // FC04 uses the low byte of the geometry word. O6 returns metadata
    // separately and may need two reads (125 registers maximum per request).
    inline Shape geometry(const Words &words, uint16_t sensor, const unsigned limit,
                          const std::optional<Shape> &size = {}) {
        if (words.size() < 2) {
            throw std::invalid_argument("invalid matrix metadata response length");
        }
        if (words[0] != sensor) {
            throw std::invalid_argument("matrix selector not ready: requested " + std::to_string(sensor) + ", got " +
                                        std::to_string(words[0]));
        }
        const Shape shape{(words[1] >> 4) & 15u, words[1] & 15u};
        const auto count = shape.first * shape.second;
        if (!count || count > limit) {
            throw std::invalid_argument("invalid matrix dimensions returned by device");
        }
        if (size && shape != *size) {
            throw std::invalid_argument("matrix output dimensions have not applied");
        }
        return shape;
    }

    inline std::vector<Words> matrix_rows(const Words &data, size_t offset, const Shape &shape, uint16_t cell_max) {
        const auto [rows, columns] = shape;
        if (!rows || !columns || rows > 15 || columns > 15 || offset > data.size() ||
            data.size() - offset < static_cast<size_t>(rows) * columns) {
            throw std::invalid_argument("invalid matrix cells returned by device");
        }
        auto cell = data.data() + offset;
        std::vector<Words> matrix;
        matrix.reserve(rows);
        for (unsigned r = 0; r < rows; ++r) {
            auto next = cell + columns;
            if (std::any_of(cell, next, [=](auto v) { return v > cell_max; })) {
                throw std::invalid_argument("invalid matrix cells returned by device");
            }
            matrix.emplace_back(cell, next);
            cell = next;
        }
        return matrix;
    }

    struct RegisterRequest {
        uint8_t function;
        uint16_t address, count;
        Words values;
    };

    inline RegisterRequest identity_request(const RegisterProfile &p) { return {4, p.identity, p.identity_count, {}}; }

    inline RegisterRequest command_request(const RegisterProfile &p, const std::string &name, const Words &values) {
        const auto it = p.writes.find(name);
        if (it == p.writes.end()) {
            throw std::invalid_argument("unsupported Modbus command " + name);
        }
        if (std::any_of(values.begin(), values.end(), [](uint16_t n) { return n > 255; })) {
            throw std::invalid_argument("Modbus command values must be within 0..255");
        }
        return {0x10, it->second, static_cast<uint16_t>(p.joints.count), p.joints.encode(values)};
    }

    inline RegisterRequest clear_faults_request(const RegisterProfile &p) {
        if (!p.clear_faults_address) {
            throw std::invalid_argument("unsupported Modbus operation clear_faults");
        }
        return {0x10, *p.clear_faults_address, static_cast<uint16_t>(p.joints.count),
                p.joints.encode(Words(p.joints.offsets.size(), 1))};
    }

    inline const RegisterLayout &read_layout(const RegisterProfile &p, const std::string &name) {
        // The registered force_* vectors carry one scalar per finger. The
        // independent matrix transaction below owns the selector and geometry.
        static const RegisterLayout fingers{5, {0, 1, 2, 3, 4}};
        return name.compare(0, 6, "force_") == 0 ? fingers : p.joints;
    }

    inline RegisterRequest read_request(const RegisterProfile &p, const std::string &name) {
        const auto it = p.reads.find(name);
        if (it == p.reads.end()) {
            throw std::invalid_argument("unsupported Modbus telemetry " + name);
        }
        const auto [fc, address] = it->second;
        return {fc, address, static_cast<uint16_t>(read_layout(p, name).count), {}};
    }

    inline Words decode_read(const RegisterProfile &p, const std::string &name, const Words &block) {
        if (!p.reads.count(name)) {
            throw std::invalid_argument("unsupported Modbus telemetry " + name);
        }
        auto values = read_layout(p, name).decode(block);
        if (name == "faults" && p.fault_max &&
            std::any_of(values.begin(), values.end(), [&](uint16_t n) { return n > *p.fault_max; })) {
            throw std::invalid_argument("L20 Modbus fault register exceeds the documented byte mask");
        }
        return values;
    }

    // One sensor owns the selector until the last chunk has been read.
    // The transport may yield to other work only at this boundary.
    inline std::vector<RegisterRequest> matrix_plan(const RegisterProfile &p, uint16_t sensor,
                                                    const std::optional<Shape> &size) {
        if (sensor < 1 || sensor > 5) {
            throw std::invalid_argument("invalid matrix selector");
        }
        std::vector<RegisterRequest> result{{p.selector_function, p.selector, 1, {sensor}}};
        unsigned cells = p.variable ? 0 : p.max_cells;
        if (size) {
            auto [r, c] = *size;
            if (!p.size || !r || !c || r > 15 || c > 15 || r * c > p.max_cells) {
                throw std::invalid_argument("matrix output size is unsupported by this profile");
            }
            result.push_back({6, *p.size, 1, {static_cast<uint16_t>((r << 4) | c)}});
            cells = r * c;
        }
        result.push_back({4, p.matrix, static_cast<uint16_t>(2 + cells), {}});
        return result;
    }

    inline std::vector<RegisterRequest> matrix_plan(const std::string &model, uint16_t sensor,
                                                    const std::optional<Shape> &size) {
        return matrix_plan(profile(model), sensor, size);
    }

    inline RegisterRequest matrix_chunk(const RegisterProfile &p, const Shape &shape, unsigned offset) {
        auto [r, c] = shape;
        if (!p.variable || r > 15 || c > 15 || offset >= r * c || r * c > p.max_cells) {
            throw std::invalid_argument("invalid matrix chunk");
        }
        return {
            4, static_cast<uint16_t>(p.matrix + 2 + offset), static_cast<uint16_t>(std::min(125u, r * c - offset)), {}};
    }

    inline RegisterRequest matrix_chunk(const std::string &model, const Shape &shape, unsigned offset) {
        return matrix_chunk(profile(model), shape, offset);
    }

    // Each stage ends with exactly one FC04 response. Preserve selector
    // ownership through the last chunk; never publish an incomplete hand.
    class MatrixRound {
    public:
        using Matrix = std::vector<Words>;
        explicit MatrixRound(const std::string &model, std::optional<Shape> size = {})
            : MatrixRound(profile(model), size) {}
        MatrixRound(RegisterProfile layout, std::optional<Shape> size)
            : layout_(std::move(layout)), size_(size), plan_(matrix_plan(layout_, 1, size)) {}

        const std::vector<RegisterRequest> &requests() const { return plan_; }
        unsigned sensor() const { return static_cast<unsigned>(matrices_.size()) + 1; }
        size_t offset() const { return cells_.size(); }
        bool variable() const { return layout_.variable; }
        bool chunk() const { return shape_.has_value(); }
        bool last_chunk() const {
            return !layout_.variable || (shape_ && cells_.size() + plan_.back().count ==
                                                       static_cast<size_t>(shape_->first) * shape_->second);
        }
        bool done() const { return matrices_.size() == 5; }
        unsigned max_exchanges() const {
            // Per finger: selector, optional geometry write, first read,
            // then variable-geometry data split at the RTU read limit.
            return 5 * (2 + unsigned(size_.has_value()) + (layout_.variable ? (layout_.max_cells + 124) / 125 : 0));
        }
        const std::vector<Matrix> &matrices() const {
            if (!done()) {
                throw std::logic_error("matrix round is incomplete");
            }
            return matrices_;
        }

        std::vector<Matrix> take_matrices() && {
            if (!done()) {
                throw std::logic_error("matrix round is incomplete");
            }
            return std::move(matrices_);
        }

        void offer(const Words &words) {
            if (plan_.empty()) {
                throw std::invalid_argument("matrix round already complete");
            }
            const auto &read = plan_.back();
            if (!layout_.variable) {
                if (words.size() != read.count) {
                    throw std::invalid_argument("matrix response length does not match request");
                }
                const auto shape = geometry(words, sensor(), layout_.max_cells, size_);
                matrices_.push_back(matrix_rows(words, 2, shape, layout_.cell_max));
            } else if (!shape_) {
                if (words.size() != read.count) {
                    throw std::invalid_argument("invalid matrix metadata response length");
                }
                shape_ = geometry(words, sensor(), layout_.max_cells);
                cells_.reserve(static_cast<size_t>(shape_->first) * shape_->second);
                plan_ = {matrix_chunk(layout_, *shape_, 0)};
                return;
            } else {
                if (words.size() != read.count ||
                    std::any_of(words.begin(), words.end(), [&](auto value) { return value > layout_.cell_max; })) {
                    throw std::invalid_argument("invalid matrix cells returned by device");
                }
                cells_.insert(cells_.end(), words.begin(), words.end());
                if (cells_.size() < static_cast<size_t>(shape_->first) * shape_->second) {
                    plan_ = {matrix_chunk(layout_, *shape_, static_cast<unsigned>(cells_.size()))};
                    return;
                }
                matrices_.push_back(matrix_rows(cells_, 0, *shape_, layout_.cell_max));
                shape_.reset();
                cells_.clear();
            }
            if (done()) {
                plan_.clear();
            } else {
                plan_ = matrix_plan(layout_, sensor(), size_);
            }
        }

    private:
        const RegisterProfile layout_;
        const std::optional<Shape> size_;
        std::vector<RegisterRequest> plan_;
        std::optional<Shape> shape_;
        Words cells_;
        std::vector<Matrix> matrices_;
    };

    inline std::string register_bytes(const Words &values, bool little) {
        std::string bytes;
        bytes.reserve(values.size() * 2);
        for (auto value : values) {
            bytes.push_back(static_cast<char>(little ? value : value >> 8));
            bytes.push_back(static_cast<char>(little ? value >> 8 : value));
        }
        return bytes;
    }

    struct Revision {
        std::string raw, text;
        Words components;
    };

    struct RegisterIdentity {
        std::string raw;
        std::optional<IdentitySide> side;
        std::optional<std::string> serial, product, sensor, method;
        std::optional<uint16_t> dof;
        Words serial_parts;
        Revision pcb, firmware, mechanical, hand;
        std::vector<Words> fingerprint;
    };

    inline Revision revision(const Words &block, const Words &indices, bool opaque) {
        Revision result;
        if (indices.empty()) {
            return result;
        }
        Words values(indices.size());
        std::transform(indices.begin(), indices.end(), values.begin(),
                       [&block](auto index) { return block.at(index); });
        result.raw = register_bytes(values, false);
        if (opaque) {
            constexpr auto digits = "0123456789abcdef";
            result.text = "raw:";
            for (unsigned char c : result.raw) {
                result.text += digits[c >> 4];
                result.text += digits[c & 15];
            }
        } else {
            for (auto n : values) {
                result.text += (result.text.empty() ? "" : ".") + std::to_string(n);
            }
            result.components = std::move(values);
        }
        return result;
    }

    // A low-byte-first UID is proof only if the whole code follows the
    // documented factory grammar. Reject embedded zeros, padding and partial
    // fields before calling the shared, more permissive classic parser.
    inline void decode_uid(RegisterIdentity &result, const std::string &model, const Words &uid) {
        auto code = register_bytes(uid, true);
        while (!code.empty() && code.back() == '\0') {
            code.pop_back();
        }
        if (code.empty() || code.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-") != std::string::npos) {
            return;
        }
        const auto fields = identity_detail::split_product(code);
        if (fields.size() < 4 || fields.size() > 7 || (fields[3] != "L" && fields[3] != "R") ||
            std::any_of(fields.begin(), fields.end(), [](const auto &value) { return value.empty(); })) {
            return;
        }
        const auto identified = identity_probe::classic_model_from_product_code(code);
        if (identified == Model::kUnknown || model_spelling(identified) != model) {
            return;
        }
        const auto &prefixes = identity_probe::rule_for(identified).factory_prefixes;
        const auto side = fields[3] == "L" ? IdentitySide::kLeft : IdentitySide::kRight;
        const auto factory = parse_factory_identity(code, prefixes, side);
        result.side = factory.side;
        result.product = factory.product_code;
        result.serial = factory.serial_number;
        if (fields.size() > 4) {
            result.sensor = fields[4];
        }
    }

    // An explicit endpoint may retain an opaque UID. Discovery must instead
    // return no match, and the caller must still check competing profiles.
    inline std::optional<RegisterIdentity> decode_identity(const std::string &model, const Words &block,
                                                           std::optional<IdentitySide> configured = {}) {
        const auto &p = profile(model);
        if (block.size() != p.identity_count) {
            if (p.uid_start) {
                throw std::invalid_argument(model + " identity requires registers " + std::to_string(p.identity) +
                                            ".." + std::to_string(p.identity + p.identity_count - 1));
            }
            throw std::invalid_argument(model + " identity register count is invalid");
        }
        RegisterIdentity result;
        if (p.uid_start) {
            const Words uid(block.begin() + static_cast<Words::difference_type>(*p.uid_start), block.end());
            decode_uid(result, model, uid);
            if (!configured && !result.side) {
                return {};
            }
            if (result.side && configured && result.side != configured) {
                throw IdentityMismatchError("factory product code side does not match the configured endpoint");
            }
            if (result.side) {
                result.method = "modbus_factory_uid:" + std::to_string(p.identity + *p.uid_start) + ".." +
                                std::to_string(p.identity + p.identity_count - 1);
            }
            result.fingerprint = {uid};
        } else {
            if (block[0] != p.joints.offsets.size()) {
                if (!configured) {
                    return {};
                }
                throw IdentityMismatchError("expected six-axis profile, got DOF " + std::to_string(block[0]));
            }
            if (block[5] != 'L' && block[5] != 'R') {
                if (!configured) {
                    return {};
                }
                throw std::invalid_argument("Modbus identity contains an invalid ASCII hand direction");
            }
            result.side = block[5] == 'L' ? IdentitySide::kLeft : IdentitySide::kRight;
            if (configured && configured != result.side) {
                throw IdentityMismatchError("reported Modbus side does not match configuration");
            }
            result.method = "modbus_direction_register:" + std::to_string(p.identity + 5);
            result.dof = block[0];
            result.hand = revision(block, {1}, false);
            result.serial_parts.assign(block.begin() + 2, block.begin() + 5);
            result.serial = std::to_string(block[2]) + "-" + std::to_string(block[3]) + "-" + std::to_string(block[4]);
            result.fingerprint.emplace_back(block.begin(), block.begin() + 6);
        }
        result.raw = register_bytes(block, false);
        result.pcb = revision(block, p.pcb, p.uid_start.has_value());
        result.firmware = revision(block, p.firmware, p.uid_start.has_value());
        result.mechanical = revision(block, p.mechanical, p.uid_start.has_value());
        if (!p.uid_start) {
            result.fingerprint.push_back(result.pcb.components); // Firmware updates do not change the endpoint.
        }
        return result;
    }
} // namespace linkerbot::hand::modbus
