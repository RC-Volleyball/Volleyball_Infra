#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "vbi/cdr.hpp"

namespace vbi::cdr {

struct Time {
    int32_t sec{0};
    uint32_t nanosec{0U};
};

struct Header {
    Time stamp{};
    std::string frame_id;
};

struct Bool {
    static constexpr const char* kTypeName = "std_msgs/msg/Bool";

    bool data{false};
};

struct MultiArrayDimension {
    std::string label;
    uint32_t size{0U};
    uint32_t stride{0U};
};

struct MultiArrayLayout {
    std::vector<MultiArrayDimension> dim;
    uint32_t data_offset{0U};
};

struct Float32MultiArray {
    static constexpr const char* kTypeName = "std_msgs/msg/Float32MultiArray";

    MultiArrayLayout layout{};
    std::vector<float> data;
};

struct Vector3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct Point {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

struct Quaternion {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double w{1.0};
};

struct Pose {
    Point position{};
    Quaternion orientation{};
};

struct PoseWithCovariance {
    Pose pose{};
    std::array<double, 36> covariance{};
};

struct Twist {
    static constexpr const char* kTypeName = "geometry_msgs/msg/Twist";

    Vector3 linear{};
    Vector3 angular{};
};

struct TwistWithCovariance {
    Twist twist{};
    std::array<double, 36> covariance{};
};

struct PoseStamped {
    static constexpr const char* kTypeName = "geometry_msgs/msg/PoseStamped";

    Header header{};
    Pose pose{};
};

struct Odometry {
    static constexpr const char* kTypeName = "nav_msgs/msg/Odometry";

    Header header{};
    std::string child_frame_id;
    PoseWithCovariance pose{};
    TwistWithCovariance twist{};
};

struct Image {
    static constexpr const char* kTypeName = "sensor_msgs/msg/Image";

    Header header{};
    uint32_t height{0U};
    uint32_t width{0U};
    std::string encoding;
    uint8_t is_bigendian{0U};
    uint32_t step{0U};
    std::vector<uint8_t> data;
};

struct NxBallObservation {
    static constexpr const char* kTypeName = "volleyball_interfaces/msg/NxBallObservation";

    Header header{};
    uint32_t source_epoch{0U};
    int32_t frame_id{0};
    int32_t track_id{0};
    int32_t class_id{0};
    float detection_confidence{0.0F};
    std::array<float, 4> bbox_left_xyxy{};
    std::array<float, 4> bbox_right_xyxy{};
    Point position{};
    std::array<double, 9> position_covariance{};
    float depth_m{0.0F};
    float disparity_px{0.0F};
    float depth_sigma_m{0.0F};
    float match_confidence{0.0F};
    uint8_t depth_method{0U};
    bool detection_valid{false};
    bool stereo_valid{false};
    bool fallback_observation{false};
    uint64_t left_device_timestamp{0U};
    uint64_t right_device_timestamp{0U};
    int64_t stereo_timestamp_delta_ns{0};
    bool capture_timestamp_mapping_valid{false};
    uint64_t capture_timestamp_uncertainty_ns{0U};
};

struct SteerWheelState {
    std::string steer_motor_name;
    double steer_angle{0.0};
    double steer_angle_target{0.0};
    std::string drive_motor_name;
    double drive_velocity{0.0};
    double drive_velocity_target{0.0};
    bool steer_online{false};
    bool drive_online{false};
    bool steer_saturated{false};
    bool drive_saturated{false};
    bool steer_fault{false};
    bool drive_fault{false};
    int16_t steer_current{0};
    int16_t drive_current{0};
    uint8_t steer_temperature{0U};
    uint8_t drive_temperature{0U};
};

struct ChassisState {
    static constexpr const char* kTypeName = "motor_control_ros2/msg/ChassisState";

    Header header{};
    double linear_x{0.0};
    double linear_y{0.0};
    double angular_z{0.0};
    double requested_linear_x{0.0};
    double requested_linear_y{0.0};
    double requested_angular_z{0.0};
    double command_linear_x{0.0};
    double command_linear_y{0.0};
    double command_angular_z{0.0};
    bool all_motors_online{false};
    bool all_motors_healthy{false};
    bool command_timed_out{false};
    bool estop_active{false};
    bool safety_stop{false};
    SteerWheelState fl_wheel{};
    SteerWheelState fr_wheel{};
    SteerWheelState rl_wheel{};
    SteerWheelState rr_wheel{};
};

// Equality operators
bool operator==(const Time& lhs, const Time& rhs) noexcept;
bool operator!=(const Time& lhs, const Time& rhs) noexcept;
bool operator==(const Header& lhs, const Header& rhs) noexcept;
bool operator!=(const Header& lhs, const Header& rhs) noexcept;
bool operator==(const Bool& lhs, const Bool& rhs) noexcept;
bool operator!=(const Bool& lhs, const Bool& rhs) noexcept;
bool operator==(const MultiArrayDimension& lhs, const MultiArrayDimension& rhs) noexcept;
bool operator!=(const MultiArrayDimension& lhs, const MultiArrayDimension& rhs) noexcept;
bool operator==(const MultiArrayLayout& lhs, const MultiArrayLayout& rhs) noexcept;
bool operator!=(const MultiArrayLayout& lhs, const MultiArrayLayout& rhs) noexcept;
bool operator==(const Float32MultiArray& lhs, const Float32MultiArray& rhs) noexcept;
bool operator!=(const Float32MultiArray& lhs, const Float32MultiArray& rhs) noexcept;
bool operator==(const Vector3& lhs, const Vector3& rhs) noexcept;
bool operator!=(const Vector3& lhs, const Vector3& rhs) noexcept;
bool operator==(const Point& lhs, const Point& rhs) noexcept;
bool operator!=(const Point& lhs, const Point& rhs) noexcept;
bool operator==(const Quaternion& lhs, const Quaternion& rhs) noexcept;
bool operator!=(const Quaternion& lhs, const Quaternion& rhs) noexcept;
bool operator==(const Pose& lhs, const Pose& rhs) noexcept;
bool operator!=(const Pose& lhs, const Pose& rhs) noexcept;
bool operator==(const PoseWithCovariance& lhs, const PoseWithCovariance& rhs) noexcept;
bool operator!=(const PoseWithCovariance& lhs, const PoseWithCovariance& rhs) noexcept;
bool operator==(const Twist& lhs, const Twist& rhs) noexcept;
bool operator!=(const Twist& lhs, const Twist& rhs) noexcept;
bool operator==(const TwistWithCovariance& lhs, const TwistWithCovariance& rhs) noexcept;
bool operator!=(const TwistWithCovariance& lhs, const TwistWithCovariance& rhs) noexcept;
bool operator==(const PoseStamped& lhs, const PoseStamped& rhs) noexcept;
bool operator!=(const PoseStamped& lhs, const PoseStamped& rhs) noexcept;
bool operator==(const Odometry& lhs, const Odometry& rhs) noexcept;
bool operator!=(const Odometry& lhs, const Odometry& rhs) noexcept;
bool operator==(const Image& lhs, const Image& rhs) noexcept;
bool operator!=(const Image& lhs, const Image& rhs) noexcept;
bool operator==(const NxBallObservation& lhs, const NxBallObservation& rhs) noexcept;
bool operator!=(const NxBallObservation& lhs, const NxBallObservation& rhs) noexcept;
bool operator==(const SteerWheelState& lhs, const SteerWheelState& rhs) noexcept;
bool operator!=(const SteerWheelState& lhs, const SteerWheelState& rhs) noexcept;
bool operator==(const ChassisState& lhs, const ChassisState& rhs) noexcept;
bool operator!=(const ChassisState& lhs, const ChassisState& rhs) noexcept;

// CDR codecs
bool encode(CdrWriter& w, const Time& msg);
bool decode(CdrReader& r, Time& msg);

bool encode(CdrWriter& w, const Header& msg);
bool decode(CdrReader& r, Header& msg);

bool encode(CdrWriter& w, const Bool& msg);
bool decode(CdrReader& r, Bool& msg);

bool encode(CdrWriter& w, const MultiArrayDimension& msg);
bool decode(CdrReader& r, MultiArrayDimension& msg);

bool encode(CdrWriter& w, const MultiArrayLayout& msg);
bool decode(CdrReader& r, MultiArrayLayout& msg);

bool encode(CdrWriter& w, const Float32MultiArray& msg);
bool decode(CdrReader& r, Float32MultiArray& msg);

bool encode(CdrWriter& w, const Vector3& msg);
bool decode(CdrReader& r, Vector3& msg);

bool encode(CdrWriter& w, const Point& msg);
bool decode(CdrReader& r, Point& msg);

bool encode(CdrWriter& w, const Quaternion& msg);
bool decode(CdrReader& r, Quaternion& msg);

bool encode(CdrWriter& w, const Pose& msg);
bool decode(CdrReader& r, Pose& msg);

bool encode(CdrWriter& w, const PoseWithCovariance& msg);
bool decode(CdrReader& r, PoseWithCovariance& msg);

bool encode(CdrWriter& w, const Twist& msg);
bool decode(CdrReader& r, Twist& msg);

bool encode(CdrWriter& w, const TwistWithCovariance& msg);
bool decode(CdrReader& r, TwistWithCovariance& msg);

bool encode(CdrWriter& w, const PoseStamped& msg);
bool decode(CdrReader& r, PoseStamped& msg);

bool encode(CdrWriter& w, const Odometry& msg);
bool decode(CdrReader& r, Odometry& msg);

bool encode(CdrWriter& w, const Image& msg);
bool decode(CdrReader& r, Image& msg);

bool encode(CdrWriter& w, const NxBallObservation& msg);
bool decode(CdrReader& r, NxBallObservation& msg);

bool encode(CdrWriter& w, const SteerWheelState& msg);
bool decode(CdrReader& r, SteerWheelState& msg);

bool encode(CdrWriter& w, const ChassisState& msg);
bool decode(CdrReader& r, ChassisState& msg);

template <typename Msg> [[nodiscard]] std::vector<uint8_t> serialize(const Msg& msg) {
    CdrWriter writer;
    if (!encode(writer, msg)) {
        return {};
    }
    return writer.take();
}

template <typename Msg>
[[nodiscard]] std::optional<Msg> deserialize(const uint8_t* data, std::size_t size) {
    CdrReader reader(data, size);
    if (!reader.valid()) {
        return std::nullopt;
    }
    Msg out{};
    if (!decode(reader, out)) {
        return std::nullopt;
    }
    return out;
}

template <typename Msg>
[[nodiscard]] std::optional<Msg> deserialize(const std::vector<uint8_t>& bytes) {
    return deserialize<Msg>(bytes.data(), bytes.size());
}

// Type registry, schema text lookup, and O(1) header-stamp helpers for bridging.
[[nodiscard]] const std::array<std::string_view, 8>& supported_message_types() noexcept;
[[nodiscard]] std::string_view normalize_type_name(std::string_view type_name) noexcept;
[[nodiscard]] bool is_supported_type(std::string_view type_name) noexcept;
[[nodiscard]] bool type_has_header(std::string_view type_name) noexcept;
[[nodiscard]] std::optional<std::string_view> schema_text(std::string_view type_name) noexcept;

/// Validate CDR encapsulation and message wire structure without copying bulk pixel arrays.
[[nodiscard]] bool validate_cdr_message(std::string_view type_name, const uint8_t* data,
                                        std::size_t size) noexcept;

/// Read header.stamp from a CDR-encoded message that begins with std_msgs/Header.
[[nodiscard]] std::optional<Time>
read_cdr_header_stamp(std::string_view type_name, const uint8_t* data, std::size_t size) noexcept;

/// Patch header.stamp (bytes 4..11) in-place on a CDR-encoded message with std_msgs/Header.
[[nodiscard]] bool write_cdr_header_stamp(std::string_view type_name, uint8_t* data,
                                          std::size_t size, const Time& stamp) noexcept;

/// Read header.stamp from an arbitrary XCDR1 LE payload whose first field is std_msgs/Header.
[[nodiscard]] std::optional<Time> read_raw_cdr_header_stamp(const uint8_t* data,
                                                            std::size_t size) noexcept;

/// Patch header.stamp (bytes 4..11) in-place on an arbitrary XCDR1 LE payload with std_msgs/Header.
[[nodiscard]] bool write_raw_cdr_header_stamp(uint8_t* data, std::size_t size,
                                              const Time& stamp) noexcept;

} // namespace vbi::cdr
