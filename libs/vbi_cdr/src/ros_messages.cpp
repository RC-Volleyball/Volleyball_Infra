#include "vbi/ros_messages.hpp"

#include <cstring>

namespace vbi::cdr {
namespace {

bool read_f64_elem(CdrReader& r, double& out) noexcept { return r.read_f64(out); }

bool read_f32_elem(CdrReader& r, float& out) noexcept { return r.read_f32(out); }

void write_f64_elem(CdrWriter& w, double value) { w.write_f64(value); }

void write_f32_elem(CdrWriter& w, float value) { w.write_f32(value); }

bool validate_image_cdr(CdrReader& r) noexcept {
    Time stamp{};
    uint32_t height = 0U;
    uint32_t width = 0U;
    uint8_t is_bigendian = 0U;
    uint32_t step = 0U;
    return decode(r, stamp) && r.skip_string() && r.read_u32(height) && r.read_u32(width) &&
           r.skip_string() && r.read_u8(is_bigendian) && r.read_u32(step) && r.skip_u8_sequence();
}

// Embedded ROS 2 .msg definitions (standard ros2msg concatenated schema format).
inline constexpr const char* kSchemaTime = "int32 sec\n"
                                           "uint32 nanosec\n";

inline constexpr const char* kSchemaHeader =
    "builtin_interfaces/Time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: builtin_interfaces/Time\n"
    "int32 sec\n"
    "uint32 nanosec\n";

inline constexpr const char* kSchemaBool = "bool data\n";

inline constexpr const char* kSchemaMultiArrayDimension = "string label\n"
                                                          "uint32 size\n"
                                                          "uint32 stride\n";

inline constexpr const char* kSchemaMultiArrayLayout =
    "MultiArrayDimension[] dim\n"
    "uint32 data_offset\n"
    "================================================================================\n"
    "MSG: std_msgs/MultiArrayDimension\n"
    "string label\n"
    "uint32 size\n"
    "uint32 stride\n";

inline constexpr const char* kSchemaFloat32MultiArray =
    "MultiArrayLayout layout\n"
    "float32[] data\n"
    "================================================================================\n"
    "MSG: std_msgs/MultiArrayLayout\n"
    "MultiArrayDimension[] dim\n"
    "uint32 data_offset\n"
    "================================================================================\n"
    "MSG: std_msgs/MultiArrayDimension\n"
    "string label\n"
    "uint32 size\n"
    "uint32 stride\n";

inline constexpr const char* kSchemaVector3 = "float64 x\n"
                                              "float64 y\n"
                                              "float64 z\n";

inline constexpr const char* kSchemaPoint = "float64 x\n"
                                            "float64 y\n"
                                            "float64 z\n";

inline constexpr const char* kSchemaQuaternion = "float64 x 0\n"
                                                 "float64 y 0\n"
                                                 "float64 z 0\n"
                                                 "float64 w 1\n";

inline constexpr const char* kSchemaPose =
    "geometry_msgs/Point position\n"
    "geometry_msgs/Quaternion orientation\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Point\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Quaternion\n"
    "float64 x 0\n"
    "float64 y 0\n"
    "float64 z 0\n"
    "float64 w 1\n";

inline constexpr const char* kSchemaPoseWithCovariance =
    "geometry_msgs/Pose pose\n"
    "float64[36] covariance\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Pose\n"
    "geometry_msgs/Point position\n"
    "geometry_msgs/Quaternion orientation\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Point\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Quaternion\n"
    "float64 x 0\n"
    "float64 y 0\n"
    "float64 z 0\n"
    "float64 w 1\n";

inline constexpr const char* kSchemaTwist =
    "Vector3 linear\n"
    "Vector3 angular\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Vector3\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n";

inline constexpr const char* kSchemaTwistWithCovariance =
    "Twist twist\n"
    "float64[36] covariance\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Twist\n"
    "Vector3 linear\n"
    "Vector3 angular\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Vector3\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n";

inline constexpr const char* kSchemaPoseStamped =
    "std_msgs/Header header\n"
    "Pose pose\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "builtin_interfaces/Time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: builtin_interfaces/Time\n"
    "int32 sec\n"
    "uint32 nanosec\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Pose\n"
    "geometry_msgs/Point position\n"
    "geometry_msgs/Quaternion orientation\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Point\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Quaternion\n"
    "float64 x 0\n"
    "float64 y 0\n"
    "float64 z 0\n"
    "float64 w 1\n";

inline constexpr const char* kSchemaOdometry =
    "std_msgs/Header header\n"
    "string child_frame_id\n"
    "geometry_msgs/PoseWithCovariance pose\n"
    "geometry_msgs/TwistWithCovariance twist\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "builtin_interfaces/Time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: builtin_interfaces/Time\n"
    "int32 sec\n"
    "uint32 nanosec\n"
    "================================================================================\n"
    "MSG: geometry_msgs/PoseWithCovariance\n"
    "geometry_msgs/Pose pose\n"
    "float64[36] covariance\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Pose\n"
    "geometry_msgs/Point position\n"
    "geometry_msgs/Quaternion orientation\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Point\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Quaternion\n"
    "float64 x 0\n"
    "float64 y 0\n"
    "float64 z 0\n"
    "float64 w 1\n"
    "================================================================================\n"
    "MSG: geometry_msgs/TwistWithCovariance\n"
    "geometry_msgs/Twist twist\n"
    "float64[36] covariance\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Twist\n"
    "geometry_msgs/Vector3 linear\n"
    "geometry_msgs/Vector3 angular\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Vector3\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n";

inline constexpr const char* kSchemaImage =
    "std_msgs/Header header\n"
    "uint32 height\n"
    "uint32 width\n"
    "string encoding\n"
    "uint8 is_bigendian\n"
    "uint32 step\n"
    "uint8[] data\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "builtin_interfaces/Time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: builtin_interfaces/Time\n"
    "int32 sec\n"
    "uint32 nanosec\n";

inline constexpr const char* kSchemaNxBallObservation =
    "std_msgs/Header header\n"
    "uint32 source_epoch\n"
    "int32 frame_id\n"
    "int32 track_id\n"
    "int32 class_id\n"
    "float32 detection_confidence\n"
    "float32[4] bbox_left_xyxy\n"
    "float32[4] bbox_right_xyxy\n"
    "geometry_msgs/Point position\n"
    "float64[9] position_covariance\n"
    "float32 depth_m\n"
    "float32 disparity_px\n"
    "float32 depth_sigma_m\n"
    "float32 match_confidence\n"
    "uint8 depth_method\n"
    "bool detection_valid\n"
    "bool stereo_valid\n"
    "bool fallback_observation\n"
    "uint64 left_device_timestamp\n"
    "uint64 right_device_timestamp\n"
    "int64 stereo_timestamp_delta_ns\n"
    "bool capture_timestamp_mapping_valid\n"
    "uint64 capture_timestamp_uncertainty_ns\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "builtin_interfaces/Time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: builtin_interfaces/Time\n"
    "int32 sec\n"
    "uint32 nanosec\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Point\n"
    "float64 x\n"
    "float64 y\n"
    "float64 z\n";

inline constexpr const char* kSchemaSteerWheelState = "string steer_motor_name\n"
                                                      "float64 steer_angle\n"
                                                      "float64 steer_angle_target\n"
                                                      "string drive_motor_name\n"
                                                      "float64 drive_velocity\n"
                                                      "float64 drive_velocity_target\n"
                                                      "bool steer_online\n"
                                                      "bool drive_online\n"
                                                      "bool steer_saturated\n"
                                                      "bool drive_saturated\n"
                                                      "bool steer_fault\n"
                                                      "bool drive_fault\n"
                                                      "int16 steer_current\n"
                                                      "int16 drive_current\n"
                                                      "uint8 steer_temperature\n"
                                                      "uint8 drive_temperature\n";

inline constexpr const char* kSchemaChassisState =
    "std_msgs/Header header\n"
    "float64 linear_x\n"
    "float64 linear_y\n"
    "float64 angular_z\n"
    "float64 requested_linear_x\n"
    "float64 requested_linear_y\n"
    "float64 requested_angular_z\n"
    "float64 command_linear_x\n"
    "float64 command_linear_y\n"
    "float64 command_angular_z\n"
    "bool all_motors_online\n"
    "bool all_motors_healthy\n"
    "bool command_timed_out\n"
    "bool estop_active\n"
    "bool safety_stop\n"
    "SteerWheelState fl_wheel\n"
    "SteerWheelState fr_wheel\n"
    "SteerWheelState rl_wheel\n"
    "SteerWheelState rr_wheel\n"
    "================================================================================\n"
    "MSG: std_msgs/Header\n"
    "builtin_interfaces/Time stamp\n"
    "string frame_id\n"
    "================================================================================\n"
    "MSG: builtin_interfaces/Time\n"
    "int32 sec\n"
    "uint32 nanosec\n"
    "================================================================================\n"
    "MSG: motor_control_ros2/SteerWheelState\n"
    "string steer_motor_name\n"
    "float64 steer_angle\n"
    "float64 steer_angle_target\n"
    "string drive_motor_name\n"
    "float64 drive_velocity\n"
    "float64 drive_velocity_target\n"
    "bool steer_online\n"
    "bool drive_online\n"
    "bool steer_saturated\n"
    "bool drive_saturated\n"
    "bool steer_fault\n"
    "bool drive_fault\n"
    "int16 steer_current\n"
    "int16 drive_current\n"
    "uint8 steer_temperature\n"
    "uint8 drive_temperature\n";

} // namespace

// Equality operators

bool operator==(const Time& lhs, const Time& rhs) noexcept {
    return lhs.sec == rhs.sec && lhs.nanosec == rhs.nanosec;
}
bool operator!=(const Time& lhs, const Time& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Header& lhs, const Header& rhs) noexcept {
    return lhs.stamp == rhs.stamp && lhs.frame_id == rhs.frame_id;
}
bool operator!=(const Header& lhs, const Header& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Bool& lhs, const Bool& rhs) noexcept { return lhs.data == rhs.data; }
bool operator!=(const Bool& lhs, const Bool& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const MultiArrayDimension& lhs, const MultiArrayDimension& rhs) noexcept {
    return lhs.label == rhs.label && lhs.size == rhs.size && lhs.stride == rhs.stride;
}
bool operator!=(const MultiArrayDimension& lhs, const MultiArrayDimension& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const MultiArrayLayout& lhs, const MultiArrayLayout& rhs) noexcept {
    return lhs.dim == rhs.dim && lhs.data_offset == rhs.data_offset;
}
bool operator!=(const MultiArrayLayout& lhs, const MultiArrayLayout& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const Float32MultiArray& lhs, const Float32MultiArray& rhs) noexcept {
    return lhs.layout == rhs.layout && lhs.data == rhs.data;
}
bool operator!=(const Float32MultiArray& lhs, const Float32MultiArray& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const Vector3& lhs, const Vector3& rhs) noexcept {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
}
bool operator!=(const Vector3& lhs, const Vector3& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Point& lhs, const Point& rhs) noexcept {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
}
bool operator!=(const Point& lhs, const Point& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Quaternion& lhs, const Quaternion& rhs) noexcept {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z && lhs.w == rhs.w;
}
bool operator!=(const Quaternion& lhs, const Quaternion& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Pose& lhs, const Pose& rhs) noexcept {
    return lhs.position == rhs.position && lhs.orientation == rhs.orientation;
}
bool operator!=(const Pose& lhs, const Pose& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const PoseWithCovariance& lhs, const PoseWithCovariance& rhs) noexcept {
    return lhs.pose == rhs.pose && lhs.covariance == rhs.covariance;
}
bool operator!=(const PoseWithCovariance& lhs, const PoseWithCovariance& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const Twist& lhs, const Twist& rhs) noexcept {
    return lhs.linear == rhs.linear && lhs.angular == rhs.angular;
}
bool operator!=(const Twist& lhs, const Twist& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const TwistWithCovariance& lhs, const TwistWithCovariance& rhs) noexcept {
    return lhs.twist == rhs.twist && lhs.covariance == rhs.covariance;
}
bool operator!=(const TwistWithCovariance& lhs, const TwistWithCovariance& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const PoseStamped& lhs, const PoseStamped& rhs) noexcept {
    return lhs.header == rhs.header && lhs.pose == rhs.pose;
}
bool operator!=(const PoseStamped& lhs, const PoseStamped& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Odometry& lhs, const Odometry& rhs) noexcept {
    return lhs.header == rhs.header && lhs.child_frame_id == rhs.child_frame_id &&
           lhs.pose == rhs.pose && lhs.twist == rhs.twist;
}
bool operator!=(const Odometry& lhs, const Odometry& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const Image& lhs, const Image& rhs) noexcept {
    return lhs.header == rhs.header && lhs.height == rhs.height && lhs.width == rhs.width &&
           lhs.encoding == rhs.encoding && lhs.is_bigendian == rhs.is_bigendian &&
           lhs.step == rhs.step && lhs.data == rhs.data;
}
bool operator!=(const Image& lhs, const Image& rhs) noexcept { return !(lhs == rhs); }

bool operator==(const NxBallObservation& lhs, const NxBallObservation& rhs) noexcept {
    return lhs.header == rhs.header && lhs.source_epoch == rhs.source_epoch &&
           lhs.frame_id == rhs.frame_id && lhs.track_id == rhs.track_id &&
           lhs.class_id == rhs.class_id && lhs.detection_confidence == rhs.detection_confidence &&
           lhs.bbox_left_xyxy == rhs.bbox_left_xyxy && lhs.bbox_right_xyxy == rhs.bbox_right_xyxy &&
           lhs.position == rhs.position && lhs.position_covariance == rhs.position_covariance &&
           lhs.depth_m == rhs.depth_m && lhs.disparity_px == rhs.disparity_px &&
           lhs.depth_sigma_m == rhs.depth_sigma_m && lhs.match_confidence == rhs.match_confidence &&
           lhs.depth_method == rhs.depth_method && lhs.detection_valid == rhs.detection_valid &&
           lhs.stereo_valid == rhs.stereo_valid &&
           lhs.fallback_observation == rhs.fallback_observation &&
           lhs.left_device_timestamp == rhs.left_device_timestamp &&
           lhs.right_device_timestamp == rhs.right_device_timestamp &&
           lhs.stereo_timestamp_delta_ns == rhs.stereo_timestamp_delta_ns &&
           lhs.capture_timestamp_mapping_valid == rhs.capture_timestamp_mapping_valid &&
           lhs.capture_timestamp_uncertainty_ns == rhs.capture_timestamp_uncertainty_ns;
}
bool operator!=(const NxBallObservation& lhs, const NxBallObservation& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const SteerWheelState& lhs, const SteerWheelState& rhs) noexcept {
    return lhs.steer_motor_name == rhs.steer_motor_name && lhs.steer_angle == rhs.steer_angle &&
           lhs.steer_angle_target == rhs.steer_angle_target &&
           lhs.drive_motor_name == rhs.drive_motor_name &&
           lhs.drive_velocity == rhs.drive_velocity &&
           lhs.drive_velocity_target == rhs.drive_velocity_target &&
           lhs.steer_online == rhs.steer_online && lhs.drive_online == rhs.drive_online &&
           lhs.steer_saturated == rhs.steer_saturated &&
           lhs.drive_saturated == rhs.drive_saturated && lhs.steer_fault == rhs.steer_fault &&
           lhs.drive_fault == rhs.drive_fault && lhs.steer_current == rhs.steer_current &&
           lhs.drive_current == rhs.drive_current &&
           lhs.steer_temperature == rhs.steer_temperature &&
           lhs.drive_temperature == rhs.drive_temperature;
}
bool operator!=(const SteerWheelState& lhs, const SteerWheelState& rhs) noexcept {
    return !(lhs == rhs);
}

bool operator==(const ChassisState& lhs, const ChassisState& rhs) noexcept {
    return lhs.header == rhs.header && lhs.linear_x == rhs.linear_x &&
           lhs.linear_y == rhs.linear_y && lhs.angular_z == rhs.angular_z &&
           lhs.requested_linear_x == rhs.requested_linear_x &&
           lhs.requested_linear_y == rhs.requested_linear_y &&
           lhs.requested_angular_z == rhs.requested_angular_z &&
           lhs.command_linear_x == rhs.command_linear_x &&
           lhs.command_linear_y == rhs.command_linear_y &&
           lhs.command_angular_z == rhs.command_angular_z &&
           lhs.all_motors_online == rhs.all_motors_online &&
           lhs.all_motors_healthy == rhs.all_motors_healthy &&
           lhs.command_timed_out == rhs.command_timed_out && lhs.estop_active == rhs.estop_active &&
           lhs.safety_stop == rhs.safety_stop && lhs.fl_wheel == rhs.fl_wheel &&
           lhs.fr_wheel == rhs.fr_wheel && lhs.rl_wheel == rhs.rl_wheel &&
           lhs.rr_wheel == rhs.rr_wheel;
}
bool operator!=(const ChassisState& lhs, const ChassisState& rhs) noexcept { return !(lhs == rhs); }

// CDR codecs

bool encode(CdrWriter& w, const Time& msg) {
    w.write_i32(msg.sec);
    w.write_u32(msg.nanosec);
    return true;
}

bool decode(CdrReader& r, Time& msg) { return r.read_i32(msg.sec) && r.read_u32(msg.nanosec); }

bool encode(CdrWriter& w, const Header& msg) {
    return encode(w, msg.stamp) && w.write_string(msg.frame_id);
}

bool decode(CdrReader& r, Header& msg) {
    return decode(r, msg.stamp) && r.read_string(msg.frame_id);
}

bool encode(CdrWriter& w, const Bool& msg) {
    w.write_bool(msg.data);
    return true;
}

bool decode(CdrReader& r, Bool& msg) { return r.read_bool(msg.data); }

bool encode(CdrWriter& w, const MultiArrayDimension& msg) {
    if (!w.write_string(msg.label)) {
        return false;
    }
    w.write_u32(msg.size);
    w.write_u32(msg.stride);
    return true;
}

bool decode(CdrReader& r, MultiArrayDimension& msg) {
    return r.read_string(msg.label) && r.read_u32(msg.size) && r.read_u32(msg.stride);
}

bool encode(CdrWriter& w, const MultiArrayLayout& msg) {
    bool elem_ok = true;
    const bool seq_ok = w.write_sequence(msg.dim, [&](CdrWriter& cw, const MultiArrayDimension& d) {
        if (!encode(cw, d)) {
            elem_ok = false;
        }
    });
    if (!seq_ok || !elem_ok) {
        return false;
    }
    w.write_u32(msg.data_offset);
    return true;
}

bool decode(CdrReader& r, MultiArrayLayout& msg) {
    return r.read_sequence(msg.dim, 12U, [](CdrReader& cr, MultiArrayDimension& d) {
        return decode(cr, d);
    }) && r.read_u32(msg.data_offset);
}

bool encode(CdrWriter& w, const Float32MultiArray& msg) {
    return encode(w, msg.layout) && w.write_sequence(msg.data, write_f32_elem);
}

bool decode(CdrReader& r, Float32MultiArray& msg) {
    return decode(r, msg.layout) && r.read_sequence(msg.data, 4U, read_f32_elem);
}

bool encode(CdrWriter& w, const Vector3& msg) {
    w.write_f64(msg.x);
    w.write_f64(msg.y);
    w.write_f64(msg.z);
    return true;
}

bool decode(CdrReader& r, Vector3& msg) {
    return r.read_f64(msg.x) && r.read_f64(msg.y) && r.read_f64(msg.z);
}

bool encode(CdrWriter& w, const Point& msg) {
    w.write_f64(msg.x);
    w.write_f64(msg.y);
    w.write_f64(msg.z);
    return true;
}

bool decode(CdrReader& r, Point& msg) {
    return r.read_f64(msg.x) && r.read_f64(msg.y) && r.read_f64(msg.z);
}

bool encode(CdrWriter& w, const Quaternion& msg) {
    w.write_f64(msg.x);
    w.write_f64(msg.y);
    w.write_f64(msg.z);
    w.write_f64(msg.w);
    return true;
}

bool decode(CdrReader& r, Quaternion& msg) {
    return r.read_f64(msg.x) && r.read_f64(msg.y) && r.read_f64(msg.z) && r.read_f64(msg.w);
}

bool encode(CdrWriter& w, const Pose& msg) {
    return encode(w, msg.position) && encode(w, msg.orientation);
}

bool decode(CdrReader& r, Pose& msg) {
    return decode(r, msg.position) && decode(r, msg.orientation);
}

bool encode(CdrWriter& w, const PoseWithCovariance& msg) {
    if (!encode(w, msg.pose)) {
        return false;
    }
    w.write_array(msg.covariance, write_f64_elem);
    return true;
}

bool decode(CdrReader& r, PoseWithCovariance& msg) {
    return decode(r, msg.pose) && r.read_array(msg.covariance, read_f64_elem);
}

bool encode(CdrWriter& w, const Twist& msg) {
    return encode(w, msg.linear) && encode(w, msg.angular);
}

bool decode(CdrReader& r, Twist& msg) { return decode(r, msg.linear) && decode(r, msg.angular); }

bool encode(CdrWriter& w, const TwistWithCovariance& msg) {
    if (!encode(w, msg.twist)) {
        return false;
    }
    w.write_array(msg.covariance, write_f64_elem);
    return true;
}

bool decode(CdrReader& r, TwistWithCovariance& msg) {
    return decode(r, msg.twist) && r.read_array(msg.covariance, read_f64_elem);
}

bool encode(CdrWriter& w, const PoseStamped& msg) {
    return encode(w, msg.header) && encode(w, msg.pose);
}

bool decode(CdrReader& r, PoseStamped& msg) { return decode(r, msg.header) && decode(r, msg.pose); }

bool encode(CdrWriter& w, const Odometry& msg) {
    return encode(w, msg.header) && w.write_string(msg.child_frame_id) && encode(w, msg.pose) &&
           encode(w, msg.twist);
}

bool decode(CdrReader& r, Odometry& msg) {
    return decode(r, msg.header) && r.read_string(msg.child_frame_id) && decode(r, msg.pose) &&
           decode(r, msg.twist);
}

bool encode(CdrWriter& w, const Image& msg) {
    if (!encode(w, msg.header)) {
        return false;
    }
    w.write_u32(msg.height);
    w.write_u32(msg.width);
    if (!w.write_string(msg.encoding)) {
        return false;
    }
    w.write_u8(msg.is_bigendian);
    w.write_u32(msg.step);
    return w.write_u8_sequence(msg.data);
}

bool decode(CdrReader& r, Image& msg) {
    return decode(r, msg.header) && r.read_u32(msg.height) && r.read_u32(msg.width) &&
           r.read_string(msg.encoding) && r.read_u8(msg.is_bigendian) && r.read_u32(msg.step) &&
           r.read_u8_sequence(msg.data);
}

bool encode(CdrWriter& w, const NxBallObservation& msg) {
    if (!encode(w, msg.header)) {
        return false;
    }
    w.write_u32(msg.source_epoch);
    w.write_i32(msg.frame_id);
    w.write_i32(msg.track_id);
    w.write_i32(msg.class_id);
    w.write_f32(msg.detection_confidence);
    w.write_array(msg.bbox_left_xyxy, write_f32_elem);
    w.write_array(msg.bbox_right_xyxy, write_f32_elem);
    if (!encode(w, msg.position)) {
        return false;
    }
    w.write_array(msg.position_covariance, write_f64_elem);
    w.write_f32(msg.depth_m);
    w.write_f32(msg.disparity_px);
    w.write_f32(msg.depth_sigma_m);
    w.write_f32(msg.match_confidence);
    w.write_u8(msg.depth_method);
    w.write_bool(msg.detection_valid);
    w.write_bool(msg.stereo_valid);
    w.write_bool(msg.fallback_observation);
    w.write_u64(msg.left_device_timestamp);
    w.write_u64(msg.right_device_timestamp);
    w.write_i64(msg.stereo_timestamp_delta_ns);
    w.write_bool(msg.capture_timestamp_mapping_valid);
    w.write_u64(msg.capture_timestamp_uncertainty_ns);
    return true;
}

bool decode(CdrReader& r, NxBallObservation& msg) {
    return decode(r, msg.header) && r.read_u32(msg.source_epoch) && r.read_i32(msg.frame_id) &&
           r.read_i32(msg.track_id) && r.read_i32(msg.class_id) &&
           r.read_f32(msg.detection_confidence) &&
           r.read_array(msg.bbox_left_xyxy, read_f32_elem) &&
           r.read_array(msg.bbox_right_xyxy, read_f32_elem) && decode(r, msg.position) &&
           r.read_array(msg.position_covariance, read_f64_elem) && r.read_f32(msg.depth_m) &&
           r.read_f32(msg.disparity_px) && r.read_f32(msg.depth_sigma_m) &&
           r.read_f32(msg.match_confidence) && r.read_u8(msg.depth_method) &&
           r.read_bool(msg.detection_valid) && r.read_bool(msg.stereo_valid) &&
           r.read_bool(msg.fallback_observation) && r.read_u64(msg.left_device_timestamp) &&
           r.read_u64(msg.right_device_timestamp) && r.read_i64(msg.stereo_timestamp_delta_ns) &&
           r.read_bool(msg.capture_timestamp_mapping_valid) &&
           r.read_u64(msg.capture_timestamp_uncertainty_ns);
}

bool encode(CdrWriter& w, const SteerWheelState& msg) {
    if (!w.write_string(msg.steer_motor_name)) {
        return false;
    }
    w.write_f64(msg.steer_angle);
    w.write_f64(msg.steer_angle_target);
    if (!w.write_string(msg.drive_motor_name)) {
        return false;
    }
    w.write_f64(msg.drive_velocity);
    w.write_f64(msg.drive_velocity_target);
    w.write_bool(msg.steer_online);
    w.write_bool(msg.drive_online);
    w.write_bool(msg.steer_saturated);
    w.write_bool(msg.drive_saturated);
    w.write_bool(msg.steer_fault);
    w.write_bool(msg.drive_fault);
    w.write_i16(msg.steer_current);
    w.write_i16(msg.drive_current);
    w.write_u8(msg.steer_temperature);
    w.write_u8(msg.drive_temperature);
    return true;
}

bool decode(CdrReader& r, SteerWheelState& msg) {
    return r.read_string(msg.steer_motor_name) && r.read_f64(msg.steer_angle) &&
           r.read_f64(msg.steer_angle_target) && r.read_string(msg.drive_motor_name) &&
           r.read_f64(msg.drive_velocity) && r.read_f64(msg.drive_velocity_target) &&
           r.read_bool(msg.steer_online) && r.read_bool(msg.drive_online) &&
           r.read_bool(msg.steer_saturated) && r.read_bool(msg.drive_saturated) &&
           r.read_bool(msg.steer_fault) && r.read_bool(msg.drive_fault) &&
           r.read_i16(msg.steer_current) && r.read_i16(msg.drive_current) &&
           r.read_u8(msg.steer_temperature) && r.read_u8(msg.drive_temperature);
}

bool encode(CdrWriter& w, const ChassisState& msg) {
    if (!encode(w, msg.header)) {
        return false;
    }
    w.write_f64(msg.linear_x);
    w.write_f64(msg.linear_y);
    w.write_f64(msg.angular_z);
    w.write_f64(msg.requested_linear_x);
    w.write_f64(msg.requested_linear_y);
    w.write_f64(msg.requested_angular_z);
    w.write_f64(msg.command_linear_x);
    w.write_f64(msg.command_linear_y);
    w.write_f64(msg.command_angular_z);
    w.write_bool(msg.all_motors_online);
    w.write_bool(msg.all_motors_healthy);
    w.write_bool(msg.command_timed_out);
    w.write_bool(msg.estop_active);
    w.write_bool(msg.safety_stop);
    return encode(w, msg.fl_wheel) && encode(w, msg.fr_wheel) && encode(w, msg.rl_wheel) &&
           encode(w, msg.rr_wheel);
}

bool decode(CdrReader& r, ChassisState& msg) {
    return decode(r, msg.header) && r.read_f64(msg.linear_x) && r.read_f64(msg.linear_y) &&
           r.read_f64(msg.angular_z) && r.read_f64(msg.requested_linear_x) &&
           r.read_f64(msg.requested_linear_y) && r.read_f64(msg.requested_angular_z) &&
           r.read_f64(msg.command_linear_x) && r.read_f64(msg.command_linear_y) &&
           r.read_f64(msg.command_angular_z) && r.read_bool(msg.all_motors_online) &&
           r.read_bool(msg.all_motors_healthy) && r.read_bool(msg.command_timed_out) &&
           r.read_bool(msg.estop_active) && r.read_bool(msg.safety_stop) &&
           decode(r, msg.fl_wheel) && decode(r, msg.fr_wheel) && decode(r, msg.rl_wheel) &&
           decode(r, msg.rr_wheel);
}

// Schema registry and bridge helpers

const std::array<std::string_view, 8>& supported_message_types() noexcept {
    static constexpr std::array<std::string_view, 8> kTypes{
        Twist::kTypeName, PoseStamped::kTypeName,       Odometry::kTypeName,
        Image::kTypeName, NxBallObservation::kTypeName, ChassisState::kTypeName,
        Bool::kTypeName,  Float32MultiArray::kTypeName,
    };
    return kTypes;
}

std::string_view normalize_type_name(std::string_view type_name) noexcept {
    if (type_name == "std_msgs/msg/Bool" || type_name == "std_msgs/Bool") {
        return Bool::kTypeName;
    }
    if (type_name == "std_msgs/msg/MultiArrayDimension" ||
        type_name == "std_msgs/MultiArrayDimension") {
        return "std_msgs/msg/MultiArrayDimension";
    }
    if (type_name == "std_msgs/msg/MultiArrayLayout" || type_name == "std_msgs/MultiArrayLayout") {
        return "std_msgs/msg/MultiArrayLayout";
    }
    if (type_name == "std_msgs/msg/Float32MultiArray" ||
        type_name == "std_msgs/Float32MultiArray") {
        return Float32MultiArray::kTypeName;
    }
    if (type_name == "geometry_msgs/msg/Twist" || type_name == "geometry_msgs/Twist") {
        return Twist::kTypeName;
    }
    if (type_name == "geometry_msgs/msg/PoseStamped" || type_name == "geometry_msgs/PoseStamped") {
        return PoseStamped::kTypeName;
    }
    if (type_name == "nav_msgs/msg/Odometry" || type_name == "nav_msgs/Odometry") {
        return Odometry::kTypeName;
    }
    if (type_name == "sensor_msgs/msg/Image" || type_name == "sensor_msgs/Image") {
        return Image::kTypeName;
    }
    if (type_name == "volleyball_interfaces/msg/NxBallObservation" ||
        type_name == "volleyball_interfaces/NxBallObservation") {
        return NxBallObservation::kTypeName;
    }
    if (type_name == "motor_control_ros2/msg/ChassisState" ||
        type_name == "motor_control_ros2/ChassisState") {
        return ChassisState::kTypeName;
    }
    if (type_name == "builtin_interfaces/msg/Time" || type_name == "builtin_interfaces/Time") {
        return "builtin_interfaces/msg/Time";
    }
    if (type_name == "std_msgs/msg/Header" || type_name == "std_msgs/Header") {
        return "std_msgs/msg/Header";
    }
    if (type_name == "geometry_msgs/msg/Vector3" || type_name == "geometry_msgs/Vector3") {
        return "geometry_msgs/msg/Vector3";
    }
    if (type_name == "geometry_msgs/msg/Point" || type_name == "geometry_msgs/Point") {
        return "geometry_msgs/msg/Point";
    }
    if (type_name == "geometry_msgs/msg/Quaternion" || type_name == "geometry_msgs/Quaternion") {
        return "geometry_msgs/msg/Quaternion";
    }
    if (type_name == "geometry_msgs/msg/Pose" || type_name == "geometry_msgs/Pose") {
        return "geometry_msgs/msg/Pose";
    }
    if (type_name == "geometry_msgs/msg/PoseWithCovariance" ||
        type_name == "geometry_msgs/PoseWithCovariance") {
        return "geometry_msgs/msg/PoseWithCovariance";
    }
    if (type_name == "geometry_msgs/msg/TwistWithCovariance" ||
        type_name == "geometry_msgs/TwistWithCovariance") {
        return "geometry_msgs/msg/TwistWithCovariance";
    }
    if (type_name == "motor_control_ros2/msg/SteerWheelState" ||
        type_name == "motor_control_ros2/SteerWheelState") {
        return "motor_control_ros2/msg/SteerWheelState";
    }
    return {};
}

bool is_supported_type(std::string_view type_name) noexcept {
    const std::string_view canonical = normalize_type_name(type_name);
    for (const auto& t : supported_message_types()) {
        if (canonical == t) {
            return true;
        }
    }
    return false;
}

bool type_has_header(std::string_view type_name) noexcept {
    const std::string_view canonical = normalize_type_name(type_name);
    return canonical == PoseStamped::kTypeName || canonical == Odometry::kTypeName ||
           canonical == Image::kTypeName || canonical == NxBallObservation::kTypeName ||
           canonical == ChassisState::kTypeName;
}

std::optional<std::string_view> schema_text(std::string_view type_name) noexcept {
    const std::string_view canonical = normalize_type_name(type_name);
    if (canonical == Twist::kTypeName)
        return std::string_view(kSchemaTwist);
    if (canonical == PoseStamped::kTypeName)
        return std::string_view(kSchemaPoseStamped);
    if (canonical == Odometry::kTypeName)
        return std::string_view(kSchemaOdometry);
    if (canonical == Image::kTypeName)
        return std::string_view(kSchemaImage);
    if (canonical == NxBallObservation::kTypeName) {
        return std::string_view(kSchemaNxBallObservation);
    }
    if (canonical == ChassisState::kTypeName)
        return std::string_view(kSchemaChassisState);
    if (canonical == Bool::kTypeName)
        return std::string_view(kSchemaBool);
    if (canonical == "std_msgs/msg/MultiArrayDimension")
        return std::string_view(kSchemaMultiArrayDimension);
    if (canonical == "std_msgs/msg/MultiArrayLayout")
        return std::string_view(kSchemaMultiArrayLayout);
    if (canonical == Float32MultiArray::kTypeName)
        return std::string_view(kSchemaFloat32MultiArray);
    if (canonical == "builtin_interfaces/msg/Time")
        return std::string_view(kSchemaTime);
    if (canonical == "std_msgs/msg/Header")
        return std::string_view(kSchemaHeader);
    if (canonical == "geometry_msgs/msg/Vector3")
        return std::string_view(kSchemaVector3);
    if (canonical == "geometry_msgs/msg/Point")
        return std::string_view(kSchemaPoint);
    if (canonical == "geometry_msgs/msg/Quaternion")
        return std::string_view(kSchemaQuaternion);
    if (canonical == "geometry_msgs/msg/Pose")
        return std::string_view(kSchemaPose);
    if (canonical == "geometry_msgs/msg/PoseWithCovariance") {
        return std::string_view(kSchemaPoseWithCovariance);
    }
    if (canonical == "geometry_msgs/msg/TwistWithCovariance") {
        return std::string_view(kSchemaTwistWithCovariance);
    }
    if (canonical == "motor_control_ros2/msg/SteerWheelState") {
        return std::string_view(kSchemaSteerWheelState);
    }
    return std::nullopt;
}

bool validate_cdr_message(std::string_view type_name, const uint8_t* data,
                          std::size_t size) noexcept {
    const std::string_view canonical = normalize_type_name(type_name);
    if (canonical.empty()) {
        return false;
    }
    CdrReader reader(data, size);
    if (!reader.valid()) {
        return false;
    }
    try {
        if (canonical == Twist::kTypeName) {
            Twist msg{};
            return decode(reader, msg);
        }
        if (canonical == PoseStamped::kTypeName) {
            PoseStamped msg{};
            return decode(reader, msg);
        }
        if (canonical == Odometry::kTypeName) {
            Odometry msg{};
            return decode(reader, msg);
        }
        if (canonical == Image::kTypeName) {
            return validate_image_cdr(reader);
        }
        if (canonical == NxBallObservation::kTypeName) {
            NxBallObservation msg{};
            return decode(reader, msg);
        }
        if (canonical == ChassisState::kTypeName) {
            ChassisState msg{};
            return decode(reader, msg);
        }
        if (canonical == Bool::kTypeName) {
            Bool msg{};
            return decode(reader, msg);
        }
        if (canonical == Float32MultiArray::kTypeName) {
            Float32MultiArray msg{};
            return decode(reader, msg);
        }
    } catch (...) {
        return false;
    }
    return false;
}

std::optional<Time> read_cdr_header_stamp(std::string_view type_name, const uint8_t* data,
                                          std::size_t size) noexcept {
    if (!type_has_header(type_name)) {
        return std::nullopt;
    }
    CdrReader reader(data, size);
    if (!reader.valid()) {
        return std::nullopt;
    }
    Time stamp{};
    if (!decode(reader, stamp)) {
        return std::nullopt;
    }
    return stamp;
}

namespace {

void patch_stamp_bytes(uint8_t* data, const Time& stamp) noexcept {
    uint32_t sec_bits = 0U;
    std::memcpy(&sec_bits, &stamp.sec, sizeof(sec_bits));
    data[4] = static_cast<uint8_t>(sec_bits & 0xFFU);
    data[5] = static_cast<uint8_t>((sec_bits >> 8U) & 0xFFU);
    data[6] = static_cast<uint8_t>((sec_bits >> 16U) & 0xFFU);
    data[7] = static_cast<uint8_t>((sec_bits >> 24U) & 0xFFU);

    data[8] = static_cast<uint8_t>(stamp.nanosec & 0xFFU);
    data[9] = static_cast<uint8_t>((stamp.nanosec >> 8U) & 0xFFU);
    data[10] = static_cast<uint8_t>((stamp.nanosec >> 16U) & 0xFFU);
    data[11] = static_cast<uint8_t>((stamp.nanosec >> 24U) & 0xFFU);
}

} // namespace

bool write_cdr_header_stamp(std::string_view type_name, uint8_t* data, std::size_t size,
                            const Time& stamp) noexcept {
    if (!type_has_header(type_name) || data == nullptr || size < 12U) {
        return false;
    }
    CdrReader reader(data, size);
    if (!reader.valid()) {
        return false;
    }
    // std_msgs/Header begins immediately at payload offset 0 (byte offset 4):
    // int32 sec [4..7], uint32 nanosec [8..11].
    patch_stamp_bytes(data, stamp);
    return true;
}

std::optional<Time> read_raw_cdr_header_stamp(const uint8_t* data, std::size_t size) noexcept {
    if (data == nullptr || size < 12U) {
        return std::nullopt;
    }
    CdrReader reader(data, size);
    if (!reader.valid()) {
        return std::nullopt;
    }
    Time stamp{};
    if (!decode(reader, stamp) || !reader.skip_string()) {
        return std::nullopt;
    }
    return stamp;
}

bool write_raw_cdr_header_stamp(uint8_t* data, std::size_t size, const Time& stamp) noexcept {
    if (data == nullptr || size < 12U) {
        return false;
    }
    CdrReader reader(data, size);
    if (!reader.valid()) {
        return false;
    }
    Time unused_stamp{};
    if (!decode(reader, unused_stamp) || !reader.skip_string()) {
        return false;
    }
    patch_stamp_bytes(data, stamp);
    return true;
}

} // namespace vbi::cdr
