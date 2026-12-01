#include "vbi/ros2_bridge.hpp"

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <sstream>
#include <utility>

#include "vbi/iox2_meta.hpp"
#include "vbi/trace.hpp"

namespace vbi::bridge {
namespace {

constexpr uint64_t kNsPerSec = 1000000000ULL;

std::string_view trim_sv(std::string_view sv) noexcept {
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front())) != 0) {
        sv.remove_prefix(1U);
    }
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back())) != 0) {
        sv.remove_suffix(1U);
    }
    return sv;
}

std::string strip_comment_and_trim(std::string_view line) {
    bool in_single = false;
    bool in_double = false;
    std::size_t cut = line.size();
    for (std::size_t i = 0U; i < line.size(); ++i) {
        const char ch = line[i];
        if (ch == '\'' && !in_double) {
            in_single = !in_single;
        } else if (ch == '"' && !in_single) {
            in_double = !in_double;
        } else if (ch == '#' && !in_single && !in_double) {
            cut = i;
            break;
        }
    }
    return std::string(trim_sv(line.substr(0U, cut)));
}

bool unquote_scalar(std::string_view raw, std::string& out) {
    raw = trim_sv(raw);
    if (raw.size() >= 2U) {
        const char first = raw.front();
        const char last = raw.back();
        if ((first == '"' && last == '"') || (first == '\'' && last == '\'')) {
            out.assign(raw.substr(1U, raw.size() - 2U));
            return true;
        }
    }
    if (!raw.empty() && (raw.front() == '"' || raw.front() == '\'')) {
        return false;
    }
    out.assign(raw);
    return true;
}

bool parse_u64_scalar(std::string_view raw, uint64_t& out) noexcept {
    std::string text;
    if (!unquote_scalar(raw, text) || text.empty()) {
        return false;
    }
    for (const char ch : text) {
        if (std::isdigit(static_cast<unsigned char>(ch)) == 0) {
            return false;
        }
    }
    try {
        std::size_t idx = 0U;
        const unsigned long long val = std::stoull(text, &idx, 10);
        if (idx != text.size()) {
            return false;
        }
        out = static_cast<uint64_t>(val);
        return true;
    } catch (...) {
        return false;
    }
}

bool parse_bool_scalar(std::string_view raw, bool& out) noexcept {
    std::string text;
    if (!unquote_scalar(raw, text) || text.empty()) {
        return false;
    }
    if (text == "true" || text == "True" || text == "1") {
        out = true;
        return true;
    }
    if (text == "false" || text == "False" || text == "0") {
        out = false;
        return true;
    }
    return false;
}

bool is_ident_segment(std::string_view seg) noexcept {
    if (seg.empty()) {
        return false;
    }
    for (const char ch : seg) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch) == 0 && ch != '_') {
            return false;
        }
    }
    return true;
}

std::string normalize_route_type(std::string_view raw_type, bool raw_cdr) {
    if (!raw_cdr) {
        const std::string_view canonical = vbi::cdr::normalize_type_name(raw_type);
        if (canonical.empty() || !vbi::cdr::is_supported_type(canonical)) {
            return {};
        }
        return std::string(canonical);
    }
    const std::string_view built_in = vbi::cdr::normalize_type_name(raw_type);
    if (!built_in.empty()) {
        return std::string(built_in);
    }
    const std::size_t first = raw_type.find('/');
    if (first == std::string_view::npos) {
        return {};
    }
    const std::string_view pkg = raw_type.substr(0U, first);
    const std::string_view rest = raw_type.substr(first + 1U);
    if (!is_ident_segment(pkg)) {
        return {};
    }
    const std::size_t second = rest.find('/');
    if (second == std::string_view::npos) {
        if (!is_ident_segment(rest)) {
            return {};
        }
        return std::string(pkg) + "/msg/" + std::string(rest);
    }
    const std::string_view iface = rest.substr(0U, second);
    const std::string_view name = rest.substr(second + 1U);
    if (iface != "msg" || !is_ident_segment(name)) {
        return {};
    }
    return std::string(pkg) + "/msg/" + std::string(name);
}

struct PendingRoute {
    std::string iox2_topic;
    std::string ros2_topic;
    std::string type;
    std::string direction;
    bool has_direction{false};
    std::string qos;
    uint64_t qos_depth{10U};
    std::string iox2_root;
    uint64_t subscriber_buffer_size{16U};
    uint64_t initial_max_slice_len{4096U};
    bool raw_cdr{false};
    bool has_header{false};
};

bool apply_route_kv(PendingRoute& route, std::string_view key, std::string_view val,
                    std::string& err) {
    if (key == "iox2_topic") {
        if (!unquote_scalar(val, route.iox2_topic)) {
            err = "invalid quoted value for iox2_topic";
            return false;
        }
        return true;
    }
    if (key == "ros2_topic") {
        if (!unquote_scalar(val, route.ros2_topic)) {
            err = "invalid quoted value for ros2_topic";
            return false;
        }
        return true;
    }
    if (key == "type") {
        if (!unquote_scalar(val, route.type)) {
            err = "invalid quoted value for type";
            return false;
        }
        return true;
    }
    if (key == "direction") {
        if (!unquote_scalar(val, route.direction)) {
            err = "invalid quoted value for direction";
            return false;
        }
        route.has_direction = true;
        return true;
    }
    if (key == "qos") {
        if (!unquote_scalar(val, route.qos)) {
            err = "invalid quoted value for qos";
            return false;
        }
        return true;
    }
    if (key == "qos_depth") {
        if (!parse_u64_scalar(val, route.qos_depth) || route.qos_depth == 0U) {
            err = "invalid qos_depth";
            return false;
        }
        return true;
    }
    if (key == "iox2_root") {
        if (!unquote_scalar(val, route.iox2_root)) {
            err = "invalid quoted value for iox2_root";
            return false;
        }
        return true;
    }
    if (key == "subscriber_buffer_size") {
        if (!parse_u64_scalar(val, route.subscriber_buffer_size) ||
            route.subscriber_buffer_size == 0U) {
            err = "invalid subscriber_buffer_size";
            return false;
        }
        return true;
    }
    if (key == "initial_max_slice_len") {
        if (!parse_u64_scalar(val, route.initial_max_slice_len) ||
            route.initial_max_slice_len == 0U) {
            err = "invalid initial_max_slice_len";
            return false;
        }
        return true;
    }
    if (key == "raw_cdr") {
        if (!parse_bool_scalar(val, route.raw_cdr)) {
            err = "invalid raw_cdr boolean";
            return false;
        }
        return true;
    }
    if (key == "has_header") {
        if (!parse_bool_scalar(val, route.has_header)) {
            err = "invalid has_header boolean";
            return false;
        }
        return true;
    }
    err = "unknown route key '" + std::string(key) + "'";
    return false;
}

bool finalize_route(const PendingRoute& pending, const std::string& default_root, BridgeRoute& out,
                    std::string& err) {
    if (pending.iox2_topic.empty()) {
        err = "route missing iox2_topic";
        return false;
    }
    if (pending.ros2_topic.empty()) {
        err = "route missing ros2_topic";
        return false;
    }
    if (pending.type.empty()) {
        err = "route missing type";
        return false;
    }
    const std::string canonical_type = normalize_route_type(pending.type, pending.raw_cdr);
    if (canonical_type.empty()) {
        err = (pending.raw_cdr ? "invalid ROS 2 message type '"
                               : "unsupported ROS 2 message type '") +
              pending.type + "'";
        return false;
    }
    if (!pending.has_direction) {
        err = "route missing direction";
        return false;
    }
    const auto parsed_dir = parse_direction(pending.direction);
    if (!parsed_dir.has_value()) {
        err = "invalid route direction '" + pending.direction + "'";
        return false;
    }
    RosQosProfile qos_profile = RosQosProfile::Reliable;
    if (!pending.qos.empty()) {
        const auto parsed_qos = parse_qos_profile(pending.qos);
        if (!parsed_qos.has_value()) {
            err = "invalid route qos '" + pending.qos + "'";
            return false;
        }
        qos_profile = *parsed_qos;
    }
    out.iox2_topic = pending.iox2_topic;
    out.ros2_topic = pending.ros2_topic;
    out.type = canonical_type;
    out.direction = *parsed_dir;
    out.qos = qos_profile;
    out.qos_depth = pending.qos_depth;
    out.iox2_root = pending.iox2_root.empty() ? default_root : pending.iox2_root;
    out.subscriber_buffer_size = pending.subscriber_buffer_size;
    out.initial_max_slice_len = pending.initial_max_slice_len;
    out.raw_cdr = pending.raw_cdr;
    out.has_header = pending.has_header;
    return true;
}

bool split_kv(std::string_view item, std::string_view& key, std::string_view& val) noexcept {
    const std::size_t colon = item.find(':');
    if (colon == std::string_view::npos) {
        return false;
    }
    key = trim_sv(item.substr(0U, colon));
    val = trim_sv(item.substr(colon + 1U));
    return !key.empty();
}

bool parse_flow_map(std::string_view text, PendingRoute& route, std::string& err) {
    text = trim_sv(text);
    if (text.size() < 2U || text.front() != '{' || text.back() != '}') {
        err = "malformed inline route map";
        return false;
    }
    std::string_view inner = trim_sv(text.substr(1U, text.size() - 2U));
    std::size_t start = 0U;
    bool in_single = false;
    bool in_double = false;
    for (std::size_t i = 0U; i <= inner.size(); ++i) {
        const bool at_end = (i == inner.size());
        const char ch = at_end ? ',' : inner[i];
        if (!at_end && ch == '\'' && !in_double) {
            in_single = !in_single;
            continue;
        }
        if (!at_end && ch == '"' && !in_single) {
            in_double = !in_double;
            continue;
        }
        if ((at_end || ch == ',') && !in_single && !in_double) {
            const std::string_view token = trim_sv(inner.substr(start, i - start));
            if (!token.empty()) {
                std::string_view k;
                std::string_view v;
                if (!split_kv(token, k, v)) {
                    err = "malformed key:value inside inline route map";
                    return false;
                }
                if (!apply_route_kv(route, k, v, err)) {
                    return false;
                }
            }
            start = i + 1U;
        }
    }
    return true;
}

std::atomic<uint64_t> g_bridge_instance_counter{1U};

uint64_t next_bridge_source_hash(std::size_t route_index, std::string_view topic) noexcept {
    const uint64_t instance_id = g_bridge_instance_counter.fetch_add(1U, std::memory_order_relaxed);
    const uint64_t pid = static_cast<uint64_t>(::getpid());
    const std::string tag = "vbi_bridge:" + std::to_string(pid) + ":" +
                            std::to_string(instance_id) + ":" + std::to_string(route_index) + ":" +
                            std::string(topic);
    uint64_t h = vbi::fnv1a_64(tag);
    return (h == 0U) ? 1U : h;
}

uint64_t make_trace_id(uint64_t source_hash, uint64_t seq, uint64_t sensor_ts_ns) noexcept {
    uint64_t mixed = source_hash ^ (seq * 0x9E3779B97F4A7C15ULL) ^ (sensor_ts_ns << 1U);
    return (mixed == 0U) ? (seq + 1U) : mixed;
}

bool stamp_ns_to_ros_time(uint64_t ns, vbi::cdr::Time& out) noexcept {
    const uint64_t sec_u64 = ns / kNsPerSec;
    if (sec_u64 > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())) {
        return false;
    }
    out.sec = static_cast<int32_t>(sec_u64);
    out.nanosec = static_cast<uint32_t>(ns % kNsPerSec);
    return true;
}

uint64_t ros_time_to_ns(const vbi::cdr::Time& stamp) noexcept {
    if (stamp.sec < 0) {
        return 0U;
    }
    return (static_cast<uint64_t>(stamp.sec) * kNsPerSec) + static_cast<uint64_t>(stamp.nanosec);
}

} // namespace

std::optional<BridgeDirection> parse_direction(std::string_view text) noexcept {
    if (text == "iox2_to_ros2")
        return BridgeDirection::Iox2ToRos2;
    if (text == "ros2_to_iox2")
        return BridgeDirection::Ros2ToIox2;
    if (text == "both")
        return BridgeDirection::Both;
    return std::nullopt;
}

std::string_view to_string(BridgeDirection dir) noexcept {
    switch (dir) {
    case BridgeDirection::Iox2ToRos2:
        return "iox2_to_ros2";
    case BridgeDirection::Ros2ToIox2:
        return "ros2_to_iox2";
    case BridgeDirection::Both:
        return "both";
    }
    return "both";
}

std::optional<StampMode> parse_stamp_mode(std::string_view text) noexcept {
    if (text == "convert")
        return StampMode::Convert;
    if (text == "passthrough")
        return StampMode::Passthrough;
    return std::nullopt;
}

std::optional<RosQosProfile> parse_qos_profile(std::string_view text) noexcept {
    if (text == "reliable")
        return RosQosProfile::Reliable;
    if (text == "sensor_data")
        return RosQosProfile::SensorData;
    return std::nullopt;
}

ConfigParseResult parse_bridge_config(std::string_view yaml_text) {
    BridgeConfig cfg;
    std::vector<PendingRoute> pending_routes;
    bool in_routes = false;
    bool has_current_route = false;
    PendingRoute current_route{};

    std::istringstream iss{std::string(yaml_text)};
    std::string raw_line;
    std::size_t line_no = 0U;
    while (std::getline(iss, raw_line)) {
        ++line_no;
        if (!raw_line.empty() && raw_line.back() == '\r') {
            raw_line.pop_back();
        }
        const std::size_t indent = raw_line.find_first_not_of(" \t");
        const std::string cleaned = strip_comment_and_trim(raw_line);
        if (cleaned.empty()) {
            continue;
        }
        const std::string_view sv(cleaned);

        if (indent == 0U && sv.front() != '-') {
            if (has_current_route) {
                pending_routes.push_back(std::move(current_route));
                current_route = PendingRoute{};
                has_current_route = false;
            }
            in_routes = false;
            std::string_view key;
            std::string_view val;
            if (!split_kv(sv, key, val)) {
                return {std::nullopt, "line " + std::to_string(line_no) + ": expected key: value"};
            }
            if (key == "routes") {
                if (!val.empty() && val != "[]") {
                    return {std::nullopt,
                            "line " + std::to_string(line_no) + ": routes must be a YAML list"};
                }
                in_routes = true;
            } else if (key == "iox2_root") {
                if (!unquote_scalar(val, cfg.iox2_root)) {
                    return {std::nullopt,
                            "line " + std::to_string(line_no) + ": invalid iox2_root"};
                }
            } else if (key == "node_name") {
                if (!unquote_scalar(val, cfg.node_name) || cfg.node_name.empty()) {
                    return {std::nullopt,
                            "line " + std::to_string(line_no) + ": invalid node_name"};
                }
            } else if (key == "stamp_mode") {
                std::string mode_str;
                if (!unquote_scalar(val, mode_str)) {
                    return {std::nullopt,
                            "line " + std::to_string(line_no) + ": invalid stamp_mode"};
                }
                const auto parsed_mode = parse_stamp_mode(mode_str);
                if (!parsed_mode.has_value()) {
                    return {std::nullopt, "line " + std::to_string(line_no) +
                                              ": invalid stamp_mode '" + mode_str + "'"};
                }
                cfg.stamp_mode = *parsed_mode;
            } else {
                return {std::nullopt, "line " + std::to_string(line_no) +
                                          ": unknown top-level key '" + std::string(key) + "'"};
            }
            continue;
        }

        if (!in_routes) {
            return {std::nullopt, "line " + std::to_string(line_no) +
                                      ": unexpected indented or list entry outside routes:"};
        }

        if (sv.front() == '-') {
            if (has_current_route) {
                pending_routes.push_back(std::move(current_route));
                current_route = PendingRoute{};
            }
            has_current_route = true;
            const std::string_view rest = trim_sv(sv.substr(1U));
            if (rest.empty()) {
                continue;
            }
            if (rest.front() == '{') {
                std::string err;
                if (!parse_flow_map(rest, current_route, err)) {
                    return {std::nullopt, "line " + std::to_string(line_no) + ": " + err};
                }
                continue;
            }
            std::string_view key;
            std::string_view val;
            if (!split_kv(rest, key, val)) {
                return {std::nullopt,
                        "line " + std::to_string(line_no) + ": expected key: value after '-'"};
            }
            std::string err;
            if (!apply_route_kv(current_route, key, val, err)) {
                return {std::nullopt, "line " + std::to_string(line_no) + ": " + err};
            }
            continue;
        }

        if (!has_current_route) {
            return {std::nullopt,
                    "line " + std::to_string(line_no) + ": route property before list item '-'"};
        }
        std::string_view key;
        std::string_view val;
        if (!split_kv(sv, key, val)) {
            return {std::nullopt, "line " + std::to_string(line_no) + ": expected key: value"};
        }
        std::string err;
        if (!apply_route_kv(current_route, key, val, err)) {
            return {std::nullopt, "line " + std::to_string(line_no) + ": " + err};
        }
    }

    if (has_current_route) {
        pending_routes.push_back(std::move(current_route));
    }

    if (pending_routes.empty()) {
        return {std::nullopt, "bridge config contains no routes"};
    }

    cfg.routes.reserve(pending_routes.size());
    for (std::size_t i = 0U; i < pending_routes.size(); ++i) {
        BridgeRoute finalized;
        std::string err;
        if (!finalize_route(pending_routes[i], cfg.iox2_root, finalized, err)) {
            return {std::nullopt, "route[" + std::to_string(i) + "]: " + err};
        }
        cfg.routes.push_back(std::move(finalized));
    }
    return {std::move(cfg), {}};
}

ConfigParseResult load_bridge_config_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return {std::nullopt, "failed to open config file: " + path};
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return parse_bridge_config(oss.str());
}

namespace {

bool validate_and_read_ros2_stamp(std::string_view canonical, bool raw_cdr, bool raw_has_header,
                                  const uint8_t* cdr_data, std::size_t cdr_size,
                                  StampMode stamp_mode, uint64_t& sensor_ts_ns, std::string& err) {
    if (cdr_data == nullptr || cdr_size < vbi::cdr::kEncapsulationSize ||
        cdr_size > static_cast<std::size_t>(std::numeric_limits<uint32_t>::max())) {
        err = "invalid ROS 2 CDR payload size";
        return false;
    }
    if (raw_cdr) {
        if (!vbi::cdr::CdrReader(cdr_data, cdr_size).valid()) {
            err = "malformed raw XCDR1 encapsulation header";
            return false;
        }
        if (raw_has_header) {
            const auto stamp = vbi::cdr::read_raw_cdr_header_stamp(cdr_data, cdr_size);
            if (!stamp.has_value()) {
                err = "failed to read raw ROS header.stamp";
                return false;
            }
            sensor_ts_ns = ros_time_to_ns(*stamp);
            if (stamp_mode == StampMode::Convert) {
                sensor_ts_ns = vbi::realtime_to_boottime_ns(sensor_ts_ns);
            }
        } else {
            sensor_ts_ns = 0U;
        }
        return true;
    }

    if (!vbi::cdr::validate_cdr_message(canonical, cdr_data, cdr_size)) {
        err = "malformed or truncated ROS 2 CDR payload";
        return false;
    }
    sensor_ts_ns = 0U;
    if (vbi::cdr::type_has_header(canonical)) {
        const auto stamp = vbi::cdr::read_cdr_header_stamp(canonical, cdr_data, cdr_size);
        if (!stamp.has_value()) {
            err = "failed to read ROS header.stamp";
            return false;
        }
        sensor_ts_ns = ros_time_to_ns(*stamp);
        if (stamp_mode == StampMode::Convert) {
            sensor_ts_ns = vbi::realtime_to_boottime_ns(sensor_ts_ns);
        }
    }
    return true;
}

} // namespace

Iox2ToRos2Result convert_iox2_to_ros2(std::string_view ros_type, const vbi::MsgHeader& iox_hdr,
                                      const uint8_t* payload, std::size_t payload_size,
                                      StampMode stamp_mode, bool raw_cdr, bool raw_has_header) {
    Iox2ToRos2Result res;
    if (!vbi::valid_header(iox_hdr)) {
        res.error = "invalid MsgHeader magic or version";
        return res;
    }
    if (payload == nullptr || payload_size < vbi::cdr::kEncapsulationSize) {
        res.error = "empty or truncated iceoryx2 CDR payload";
        return res;
    }
    if (iox_hdr.payload_bytes != 0U &&
        static_cast<std::size_t>(iox_hdr.payload_bytes) > payload_size) {
        res.error = "MsgHeader.payload_bytes exceeds slice size";
        return res;
    }
    const std::size_t effective_size = (iox_hdr.payload_bytes != 0U)
                                           ? static_cast<std::size_t>(iox_hdr.payload_bytes)
                                           : payload_size;

    const std::string canonical = normalize_route_type(ros_type, raw_cdr);
    if (canonical.empty()) {
        res.error = raw_cdr ? "invalid ROS 2 message type" : "unsupported ROS 2 message type";
        return res;
    }
    if (raw_cdr) {
        if (!vbi::cdr::CdrReader(payload, effective_size).valid()) {
            res.error = "malformed raw XCDR1 encapsulation header";
            return res;
        }
    } else if (!vbi::cdr::validate_cdr_message(canonical, payload, effective_size)) {
        res.error = "malformed or truncated CDR message payload";
        return res;
    }

    res.cdr_bytes.assign(payload, payload + effective_size);
    const uint64_t raw_ts_ns =
        (iox_hdr.sensor_ts_ns != 0U) ? iox_hdr.sensor_ts_ns : iox_hdr.pub_ts_ns;
    const uint64_t effective_ts_ns =
        (stamp_mode == StampMode::Convert) ? vbi::boottime_to_realtime_ns(raw_ts_ns) : raw_ts_ns;

    const bool patch_header = raw_cdr ? raw_has_header : vbi::cdr::type_has_header(canonical);
    if (patch_header) {
        if (effective_ts_ns != 0U) {
            vbi::cdr::Time stamp{};
            if (!stamp_ns_to_ros_time(effective_ts_ns, stamp)) {
                res.error = "timestamp exceeds ROS builtin_interfaces/Time int32 range";
                res.cdr_bytes.clear();
                return res;
            }
            const bool write_ok =
                raw_cdr ? vbi::cdr::write_raw_cdr_header_stamp(res.cdr_bytes.data(),
                                                               res.cdr_bytes.size(), stamp)
                        : vbi::cdr::write_cdr_header_stamp(canonical, res.cdr_bytes.data(),
                                                           res.cdr_bytes.size(), stamp);
            if (!write_ok) {
                res.error = "failed to write ROS header.stamp";
                res.cdr_bytes.clear();
                return res;
            }
            res.preserved_stamp_ns = effective_ts_ns;
        } else {
            const auto existing =
                raw_cdr ? vbi::cdr::read_raw_cdr_header_stamp(res.cdr_bytes.data(),
                                                              res.cdr_bytes.size())
                        : vbi::cdr::read_cdr_header_stamp(canonical, res.cdr_bytes.data(),
                                                          res.cdr_bytes.size());
            res.preserved_stamp_ns = existing.has_value() ? ros_time_to_ns(*existing) : 0U;
        }
    } else {
        res.preserved_stamp_ns = effective_ts_ns;
    }

    res.ok = true;
    return res;
}

Ros2ToIox2Result convert_ros2_to_iox2(std::string_view ros_type, const uint8_t* cdr_data,
                                      std::size_t cdr_size, uint64_t seq, uint64_t source_hash,
                                      uint64_t trace_id_hint, StampMode stamp_mode, bool raw_cdr,
                                      bool raw_has_header) {
    Ros2ToIox2Result res;
    const std::string canonical = normalize_route_type(ros_type, raw_cdr);
    if (canonical.empty()) {
        res.error = raw_cdr ? "invalid ROS 2 message type" : "unsupported ROS 2 message type";
        return res;
    }
    uint64_t sensor_ts_ns = 0U;
    if (!validate_and_read_ros2_stamp(canonical, raw_cdr, raw_has_header, cdr_data, cdr_size,
                                      stamp_mode, sensor_ts_ns, res.error)) {
        return res;
    }

    vbi::MsgHeader hdr{};
    hdr.seq = seq;
    hdr.sensor_ts_ns = sensor_ts_ns;
    hdr.pub_ts_ns = vbi::now_boottime_ns();
    hdr.trace_id =
        (trace_id_hint != 0U) ? trace_id_hint : make_trace_id(source_hash, seq, sensor_ts_ns);
    hdr.source_hash = source_hash;
    hdr.payload_bytes = static_cast<uint32_t>(cdr_size);

    res.header = hdr;
    res.cdr_bytes.assign(cdr_data, cdr_data + cdr_size);
    res.ok = true;
    return res;
}

struct BridgeCore::Impl {
    struct RouteState {
        BridgeRoute route;
        uint64_t bridge_source_hash{0U};
        std::optional<vbi::RawPublisher<iox2::ServiceType::Ipc>> pub;
        std::optional<vbi::RawSubscriber<iox2::ServiceType::Ipc>> sub;
        std::mutex pub_mutex;
        std::atomic<uint64_t> tx_seq{0U};
    };

    BridgeConfig config;
    Ros2PublishFn ros2_publish_fn;
    std::vector<iox2::Node<iox2::ServiceType::Ipc>> nodes;
    std::vector<std::unique_ptr<RouteState>> route_states;

    std::atomic<uint64_t> iox2_rx{0U};
    std::atomic<uint64_t> iox2_to_ros2_tx{0U};
    std::atomic<uint64_t> ros2_rx{0U};
    std::atomic<uint64_t> ros2_to_iox2_tx{0U};
    std::atomic<uint64_t> dropped_invalid{0U};
    std::atomic<uint64_t> dropped_echo{0U};
    std::atomic<uint64_t> dropped_send_failed{0U};
};

BridgeCore::BridgeCore(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}
BridgeCore::~BridgeCore() = default;

std::unique_ptr<BridgeCore> BridgeCore::create(BridgeConfig config, Ros2PublishFn ros2_publish_fn,
                                               std::string* error_out) {
    auto set_err = [&](std::string msg) -> std::unique_ptr<BridgeCore> {
        if (error_out != nullptr) {
            *error_out = std::move(msg);
        }
        return nullptr;
    };

    if (config.routes.empty()) {
        return set_err("BridgeConfig has no routes");
    }

    auto impl = std::make_unique<Impl>();
    impl->config = std::move(config);
    impl->ros2_publish_fn = std::move(ros2_publish_fn);

    std::map<std::string, std::size_t> root_to_node_idx;

    for (std::size_t i = 0U; i < impl->config.routes.size(); ++i) {
        auto& route = impl->config.routes[i];
        const std::string canonical = normalize_route_type(route.type, route.raw_cdr);
        if (canonical.empty()) {
            return set_err((route.raw_cdr ? "invalid" : "unsupported") +
                           std::string(" message type on route[") + std::to_string(i) +
                           "]: " + route.type);
        }
        route.type = canonical;
        if (route.iox2_root.empty() && !impl->config.iox2_root.empty()) {
            route.iox2_root = impl->config.iox2_root;
        }

        std::size_t node_idx = 0U;
        auto it = root_to_node_idx.find(route.iox2_root);
        if (it != root_to_node_idx.end()) {
            node_idx = it->second;
        } else {
            auto cfg = iox2::Config::global_config().to_owned();
            if (!route.iox2_root.empty()) {
                auto path_res = iox2::bb::Path::create(route.iox2_root.c_str());
                if (!path_res.has_value()) {
                    return set_err("invalid iox2_root path: " + route.iox2_root);
                }
                cfg.global().set_root_path(*path_res);
            }
            auto node_res =
                iox2::NodeBuilder().config(std::move(cfg)).create<iox2::ServiceType::Ipc>();
            if (!node_res.has_value()) {
                return set_err("failed to create iceoryx2 node for root '" + route.iox2_root + "'");
            }
            node_idx = impl->nodes.size();
            impl->nodes.push_back(std::move(*node_res));
            root_to_node_idx.emplace(route.iox2_root, node_idx);
        }

        const vbi::ServiceDescriptor desc{"cdr", route.type, ""};
        vbi::PubSubOptions pub_sub_opts;
        pub_sub_opts.subscriber_max_buffer_size = route.subscriber_buffer_size;

        auto svc_res = vbi::open_or_create_pub_sub(impl->nodes[node_idx], route.iox2_topic, desc,
                                                   pub_sub_opts);
        if (!svc_res.has_value()) {
            return set_err("failed to open_or_create iceoryx2 service '" + route.iox2_topic +
                           "' (type=" + route.type + ")");
        }

        auto state = std::make_unique<Impl::RouteState>();
        state->route = route;
        state->bridge_source_hash = next_bridge_source_hash(i, route.iox2_topic);

        if (route.direction == BridgeDirection::Ros2ToIox2 ||
            route.direction == BridgeDirection::Both) {
            auto pub_res = svc_res->publisher_builder()
                               .initial_max_slice_len(route.initial_max_slice_len)
                               .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                               .create();
            if (!pub_res.has_value()) {
                return set_err("failed to create iceoryx2 publisher for '" + route.iox2_topic +
                               "'");
            }
            state->pub.emplace(std::move(*pub_res));
        }

        if (route.direction == BridgeDirection::Iox2ToRos2 ||
            route.direction == BridgeDirection::Both) {
            auto sub_res = svc_res->subscriber_builder().create();
            if (!sub_res.has_value()) {
                return set_err("failed to create iceoryx2 subscriber for '" + route.iox2_topic +
                               "'");
            }
            state->sub.emplace(std::move(*sub_res));
        }

        impl->route_states.push_back(std::move(state));
    }

    return std::unique_ptr<BridgeCore>(new BridgeCore(std::move(impl)));
}

const BridgeConfig& BridgeCore::config() const noexcept { return impl_->config; }

std::size_t BridgeCore::route_count() const noexcept { return impl_->route_states.size(); }

std::size_t BridgeCore::poll_iox2() {
    std::size_t forwarded = 0U;
    for (std::size_t i = 0U; i < impl_->route_states.size(); ++i) {
        auto& state = *impl_->route_states[i];
        if (!state.sub.has_value()) {
            continue;
        }
        while (true) {
            auto recv_res = state.sub->receive();
            if (!recv_res.has_value()) {
                impl_->dropped_invalid.fetch_add(1U, std::memory_order_relaxed);
                break;
            }
            if (!recv_res->has_value()) {
                break;
            }
            const auto& sample = **recv_res;
            const auto& hdr = sample.user_header();
            if (hdr.source_hash == state.bridge_source_hash) {
                impl_->dropped_echo.fetch_add(1U, std::memory_order_relaxed);
                continue;
            }
            impl_->iox2_rx.fetch_add(1U, std::memory_order_relaxed);
            vbi::trace::on_receive(state.route.iox2_topic, hdr);
            VBI_TRACE_SCOPE("vbi.ros", "bridge_iox2_to_ros2", hdr.trace_id);

            const auto payload = sample.payload();
            auto converted = convert_iox2_to_ros2(
                state.route.type, hdr, payload.data(), payload.number_of_bytes(),
                impl_->config.stamp_mode, state.route.raw_cdr, state.route.has_header);
            if (!converted.ok) {
                impl_->dropped_invalid.fetch_add(1U, std::memory_order_relaxed);
                continue;
            }
            if (!impl_->ros2_publish_fn || !impl_->ros2_publish_fn(i, converted.cdr_bytes.data(),
                                                                   converted.cdr_bytes.size())) {
                impl_->dropped_send_failed.fetch_add(1U, std::memory_order_relaxed);
                continue;
            }
            impl_->iox2_to_ros2_tx.fetch_add(1U, std::memory_order_relaxed);
            ++forwarded;
        }
    }
    return forwarded;
}

bool BridgeCore::on_ros2_message(std::size_t route_index, const uint8_t* cdr_data,
                                 std::size_t cdr_size) {
    if (route_index >= impl_->route_states.size()) {
        impl_->dropped_invalid.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }
    auto& state = *impl_->route_states[route_index];
    if (!state.pub.has_value()) {
        return false;
    }
    impl_->ros2_rx.fetch_add(1U, std::memory_order_relaxed);

    uint64_t sensor_ts_ns = 0U;
    std::string stamp_err;
    if (!validate_and_read_ros2_stamp(state.route.type, state.route.raw_cdr, state.route.has_header,
                                      cdr_data, cdr_size, impl_->config.stamp_mode, sensor_ts_ns,
                                      stamp_err)) {
        impl_->dropped_invalid.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    const uint64_t seq = state.tx_seq.fetch_add(1U, std::memory_order_relaxed) + 1U;
    const uint64_t trace_id = make_trace_id(state.bridge_source_hash, seq, sensor_ts_ns);
    VBI_TRACE_SCOPE("vbi.ros", "bridge_ros2_to_iox2", trace_id);

    std::lock_guard<std::mutex> lock(state.pub_mutex);
    auto sample_res = state.pub->loan_slice_uninit(cdr_size);
    if (!sample_res.has_value()) {
        impl_->dropped_send_failed.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }
    auto payload_mut = sample_res->payload_mut();
    if (payload_mut.number_of_bytes() != cdr_size || payload_mut.data() == nullptr) {
        impl_->dropped_send_failed.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }
    std::memcpy(payload_mut.data(), cdr_data, cdr_size);

    auto& hdr = sample_res->user_header_mut();
    hdr = vbi::MsgHeader{};
    hdr.seq = seq;
    hdr.sensor_ts_ns = sensor_ts_ns;
    hdr.pub_ts_ns = vbi::now_boottime_ns();
    hdr.trace_id = trace_id;
    hdr.source_hash = state.bridge_source_hash;
    hdr.payload_bytes = static_cast<uint32_t>(cdr_size);

    const vbi::MsgHeader hdr_copy = hdr;
    if (!iox2::send(iox2::assume_init(std::move(*sample_res))).has_value()) {
        impl_->dropped_send_failed.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    vbi::trace::on_publish(state.route.iox2_topic, hdr_copy);
    impl_->ros2_to_iox2_tx.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

bool BridgeCore::wait_iox2(uint64_t duration_ms) {
    if (impl_->nodes.empty()) {
        return true;
    }
    return impl_->nodes.front().wait(iox2::bb::Duration::from_millis(duration_ms)).has_value();
}

BridgeStats BridgeCore::stats() const noexcept {
    BridgeStats out;
    out.iox2_rx = impl_->iox2_rx.load(std::memory_order_relaxed);
    out.iox2_to_ros2_tx = impl_->iox2_to_ros2_tx.load(std::memory_order_relaxed);
    out.ros2_rx = impl_->ros2_rx.load(std::memory_order_relaxed);
    out.ros2_to_iox2_tx = impl_->ros2_to_iox2_tx.load(std::memory_order_relaxed);
    out.dropped_invalid = impl_->dropped_invalid.load(std::memory_order_relaxed);
    out.dropped_echo = impl_->dropped_echo.load(std::memory_order_relaxed);
    out.dropped_send_failed = impl_->dropped_send_failed.load(std::memory_order_relaxed);
    return out;
}

} // namespace vbi::bridge
