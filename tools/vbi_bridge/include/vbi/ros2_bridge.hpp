#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "vbi/cdr.hpp"
#include "vbi/meta.hpp"
#include "vbi/ros_messages.hpp"

namespace vbi::bridge {

enum class BridgeDirection {
    Iox2ToRos2,
    Ros2ToIox2,
    Both,
};

enum class StampMode {
    Convert,
    Passthrough,
};

enum class RosQosProfile {
    Reliable,
    SensorData,
};

[[nodiscard]] std::optional<BridgeDirection> parse_direction(std::string_view text) noexcept;
[[nodiscard]] std::string_view to_string(BridgeDirection dir) noexcept;
[[nodiscard]] std::optional<StampMode> parse_stamp_mode(std::string_view text) noexcept;
[[nodiscard]] std::optional<RosQosProfile> parse_qos_profile(std::string_view text) noexcept;

struct BridgeRoute {
    std::string iox2_topic;
    std::string ros2_topic;
    std::string type;
    BridgeDirection direction{BridgeDirection::Both};
    RosQosProfile qos{RosQosProfile::Reliable};
    uint64_t qos_depth{10U};
    std::string iox2_root;
    uint64_t subscriber_buffer_size{16U};
    uint64_t initial_max_slice_len{4096U};
};

struct BridgeConfig {
    std::string iox2_root;
    std::string node_name{"vbi_bridge"};
    StampMode stamp_mode{StampMode::Convert};
    std::vector<BridgeRoute> routes;
};

struct ConfigParseResult {
    std::optional<BridgeConfig> config;
    std::string error;

    [[nodiscard]] explicit operator bool() const noexcept { return config.has_value(); }
};

[[nodiscard]] ConfigParseResult parse_bridge_config(std::string_view yaml_text);
[[nodiscard]] ConfigParseResult load_bridge_config_file(const std::string& path);

struct Iox2ToRos2Result {
    bool ok{false};
    std::vector<uint8_t> cdr_bytes;
    uint64_t preserved_stamp_ns{0U};
    std::string error;
};

/// Convert an iceoryx2 CDR payload + MsgHeader into ROS 2 serialized CDR bytes.
/// Timestamp rule: takes MsgHeader.sensor_ts_ns (else pub_ts_ns), and converts BOOTTIME->REALTIME
/// when stamp_mode == StampMode::Convert.
[[nodiscard]] Iox2ToRos2Result convert_iox2_to_ros2(std::string_view ros_type,
                                                    const vbi::MsgHeader& iox_hdr,
                                                    const uint8_t* payload,
                                                    std::size_t payload_size,
                                                    StampMode stamp_mode = StampMode::Convert);

struct Ros2ToIox2Result {
    bool ok{false};
    vbi::MsgHeader header{};
    std::vector<uint8_t> cdr_bytes;
    std::string error;
};

/// Convert ROS 2 serialized CDR bytes into MsgHeader + payload metadata.
/// Timestamp rule: extracts ROS header.stamp (converting REALTIME->BOOTTIME when
/// stamp_mode == StampMode::Convert) into MsgHeader.sensor_ts_ns and sets pub_ts_ns =
/// now_boottime_ns().
[[nodiscard]] Ros2ToIox2Result convert_ros2_to_iox2(std::string_view ros_type,
                                                    const uint8_t* cdr_data, std::size_t cdr_size,
                                                    uint64_t seq, uint64_t source_hash,
                                                    uint64_t trace_id_hint = 0U,
                                                    StampMode stamp_mode = StampMode::Convert);

struct BridgeStats {
    uint64_t iox2_rx{0U};
    uint64_t iox2_to_ros2_tx{0U};
    uint64_t ros2_rx{0U};
    uint64_t ros2_to_iox2_tx{0U};
    uint64_t dropped_invalid{0U};
    uint64_t dropped_echo{0U};
    uint64_t dropped_send_failed{0U};
};

/// Middleware-decoupled bidirectional bridge runtime managing iceoryx2 pub/sub ports.
class BridgeCore {
  public:
    using Ros2PublishFn =
        std::function<bool(std::size_t route_index, const uint8_t* cdr_data, std::size_t cdr_size)>;

    static std::unique_ptr<BridgeCore> create(BridgeConfig config, Ros2PublishFn ros2_publish_fn,
                                              std::string* error_out = nullptr);

    ~BridgeCore();
    BridgeCore(const BridgeCore&) = delete;
    BridgeCore& operator=(const BridgeCore&) = delete;
    BridgeCore(BridgeCore&&) = delete;
    BridgeCore& operator=(BridgeCore&&) = delete;

    [[nodiscard]] const BridgeConfig& config() const noexcept;
    [[nodiscard]] std::size_t route_count() const noexcept;

    /// Poll all iceoryx2 subscribers and forward converted CDR frames via ros2_publish_fn.
    std::size_t poll_iox2();

    /// Receive serialized ROS 2 CDR bytes for route_index and publish onto iceoryx2.
    bool on_ros2_message(std::size_t route_index, const uint8_t* cdr_data, std::size_t cdr_size);

    /// Wait on iceoryx2 event/timer; returns false if a termination signal was received.
    bool wait_iox2(uint64_t duration_ms);

    [[nodiscard]] BridgeStats stats() const noexcept;

  private:
    struct Impl;
    explicit BridgeCore(std::unique_ptr<Impl> impl);
    std::unique_ptr<Impl> impl_;
};

} // namespace vbi::bridge
