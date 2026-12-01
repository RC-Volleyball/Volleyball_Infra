#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "vbi/cdr.hpp"
#include "vbi/ros_messages.hpp"

namespace {

using namespace vbi::cdr;

std::string read_file_text(const std::filesystem::path& path) {
    std::ifstream ifs(path);
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

TEST(CdrTest, EncapsulationAndPayloadRelativeAlignment) {
    CdrWriter writer;
    writer.write_u8(0xAAU);
    // Payload offset is 1 -> 8-byte alignment must insert 7 zero pad bytes (not 3!).
    writer.write_u64(0x0102030405060708ULL);
    writer.write_u8(0x55U);
    writer.write_u16(0xBEEFU);
    writer.write_u8(0x77U);
    writer.write_u32(0xCAFEBABEU);
    ASSERT_TRUE(writer.write_string("hi"));
    writer.write_bool(true);
    writer.write_bool(false);

    const std::vector<uint8_t> expected{
        0x00U, 0x01U, 0x00U, 0x00U,                             // CDR_LE encapsulation
        0xAAU,                                                  // payload[0]
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,        // pad to payload[8]
        0x08U, 0x07U, 0x06U, 0x05U, 0x04U, 0x03U, 0x02U, 0x01U, // u64 LE
        0x55U,                                                  // payload[16]
        0x00U,                                                  // pad to payload[18]
        0xEFU, 0xBEU,                                           // u16 LE
        0x77U,                                                  // payload[20]
        0x00U, 0x00U, 0x00U,                                    // pad to payload[24]
        0xBEU, 0xBAU, 0xFEU, 0xCAU,                             // u32 LE
        0x03U, 0x00U, 0x00U, 0x00U, 'h',   'i',   0x00U,        // string "hi" + NUL
        0x01U, 0x00U,                                           // bool true, bool false
    };
    EXPECT_EQ(writer.bytes(), expected);

    CdrReader reader(writer.bytes());
    ASSERT_TRUE(reader.valid());
    uint8_t a = 0U;
    uint64_t b = 0U;
    uint8_t c = 0U;
    uint16_t d = 0U;
    uint8_t e = 0U;
    uint32_t f = 0U;
    std::string s;
    bool t = false;
    bool fl = true;
    ASSERT_TRUE(reader.read_u8(a));
    ASSERT_TRUE(reader.read_u64(b));
    ASSERT_TRUE(reader.read_u8(c));
    ASSERT_TRUE(reader.read_u16(d));
    ASSERT_TRUE(reader.read_u8(e));
    ASSERT_TRUE(reader.read_u32(f));
    ASSERT_TRUE(reader.read_string(s));
    ASSERT_TRUE(reader.read_bool(t));
    ASSERT_TRUE(reader.read_bool(fl));
    EXPECT_TRUE(reader.at_end());
    EXPECT_EQ(a, 0xAAU);
    EXPECT_EQ(b, 0x0102030405060708ULL);
    EXPECT_EQ(c, 0x55U);
    EXPECT_EQ(d, 0xBEEFU);
    EXPECT_EQ(e, 0x77U);
    EXPECT_EQ(f, 0xCAFEBABEU);
    EXPECT_EQ(s, "hi");
    EXPECT_TRUE(t);
    EXPECT_FALSE(fl);
}

TEST(CdrTest, EmptyAndNonEmptyVectorsAndEmptyString) {
    CdrWriter writer;
    ASSERT_TRUE(writer.write_string(""));
    const std::vector<double> empty_vec;
    ASSERT_TRUE(writer.write_sequence(empty_vec, [](CdrWriter& w, double v) { w.write_f64(v); }));
    const std::vector<double> vals{1.5, -2.25};
    ASSERT_TRUE(writer.write_sequence(vals, [](CdrWriter& w, double v) { w.write_f64(v); }));

    // Empty string: len=1 + NUL (5 bytes, payload 0..5).
    // Empty vec count aligns to 4 -> 3 pad bytes (payload 5..8), writes 0 (payload 8..12).
    // Note NO 8-byte padding emitted after empty vector count!
    // Non-empty vec count at payload 12..16, then 1st double aligns to 16 (0 pad) + 16 bytes ->
    // total payload 32, buf 36.
    EXPECT_EQ(writer.size(), 36U);

    CdrReader reader(writer.bytes());
    ASSERT_TRUE(reader.valid());
    std::string s;
    std::vector<double> out_empty;
    std::vector<double> out_vals;
    ASSERT_TRUE(reader.read_string(s));
    ASSERT_TRUE(reader.read_sequence(out_empty, sizeof(double),
                                     [](CdrReader& r, double& v) { return r.read_f64(v); }));
    ASSERT_TRUE(reader.read_sequence(out_vals, sizeof(double),
                                     [](CdrReader& r, double& v) { return r.read_f64(v); }));
    EXPECT_TRUE(reader.at_end());
    EXPECT_EQ(s, "");
    EXPECT_TRUE(out_empty.empty());
    EXPECT_EQ(out_vals, vals);
}

TEST(CdrTest, GoldenTwistLayoutAndRoundtrip) {
    Twist twist;
    twist.linear = {1.0, -2.5, 0.0};
    twist.angular = {0.25, 0.0, -3.5};

    const auto bytes = serialize(twist);
    ASSERT_EQ(bytes.size(), 4U + 6U * 8U);
    EXPECT_EQ(bytes[0], 0x00U);
    EXPECT_EQ(bytes[1], 0x01U);
    EXPECT_EQ(bytes[2], 0x00U);
    EXPECT_EQ(bytes[3], 0x00U);

    // 1.0 in IEEE-754 LE: 00 00 00 00 00 00 F0 3F at bytes[4..11]
    EXPECT_EQ(bytes[10], 0xF0U);
    EXPECT_EQ(bytes[11], 0x3FU);

    const auto decoded = deserialize<Twist>(bytes);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(*decoded, twist);
}

TEST(CdrTest, GoldenPoseStampedAlignmentAndRoundtrip) {
    PoseStamped pose;
    pose.header.stamp = {1700000001, 123456789U};
    pose.header.frame_id = "ab"; // len=3 -> stamp(8) + len(4) + 3 = payload 15 -> 1 pad byte to 16
    pose.pose.position = {1.25, -2.5, 3.75};
    pose.pose.orientation = {0.0, 0.0, 0.7071067811865475, 0.7071067811865476};

    const auto bytes = serialize(pose);
    // 4 (encap) + 8 (stamp) + 4 (str len) + 3 ("ab\0") + 1 (pad) + 7*8 (pose) = 76 bytes
    ASSERT_EQ(bytes.size(), 76U);
    EXPECT_EQ(bytes[19], 0x00U); // pad byte at buffer offset 19 (payload offset 15)

    // Verify O(1) stamp read & patch
    const auto stamp = read_cdr_header_stamp(PoseStamped::kTypeName, bytes.data(), bytes.size());
    ASSERT_TRUE(stamp.has_value());
    EXPECT_EQ(*stamp, pose.header.stamp);

    const auto decoded = deserialize<PoseStamped>(bytes);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(*decoded, pose);
}

TEST(CdrTest, OdometryRoundtrip) {
    Odometry odom;
    odom.header.stamp = {42, 999U};
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position = {10.5, -4.25, 0.1};
    odom.pose.pose.orientation = {0.1, 0.2, 0.3, 0.9273618495495703};
    odom.twist.twist.linear = {1.5, -0.5, 0.0};
    odom.twist.twist.angular = {0.0, 0.0, 0.75};
    for (std::size_t i = 0U; i < 36U; ++i) {
        odom.pose.covariance[i] = static_cast<double>(i) * 0.01;
        odom.twist.covariance[i] = static_cast<double>(36U - i) * 0.02;
    }

    const auto bytes = serialize(odom);
    ASSERT_FALSE(bytes.empty());
    EXPECT_TRUE(validate_cdr_message(Odometry::kTypeName, bytes.data(), bytes.size()));

    const auto decoded = deserialize<Odometry>(bytes);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(*decoded, odom);
}

TEST(CdrTest, ImageAlignmentAndLargeStereoRoundtrip) {
    Image img;
    img.header.stamp = {1710000123, 456789000U};
    img.header.frame_id = "nx_left_rectified";
    img.height = 720U;
    img.width = 1280U;
    img.encoding =
        "rgb8"; // len=5 -> triggers 3 pad bytes before uint32 step after u8 is_bigendian!
    img.is_bigendian = 0U;
    img.step = 1280U * 3U;
    img.data.resize(static_cast<std::size_t>(img.height) * img.step);
    for (std::size_t i = 0U; i < img.data.size(); i += 97U) {
        img.data[i] = static_cast<uint8_t>((i * 13U + 5U) & 0xFFU);
    }

    const auto bytes = serialize(img);
    ASSERT_GT(bytes.size(), img.data.size());
    EXPECT_TRUE(validate_cdr_message(Image::kTypeName, bytes.data(), bytes.size()));

    const auto decoded = deserialize<Image>(bytes);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(*decoded, img);
}

TEST(CdrTest, NxBallObservationGoldenAlignmentAndRoundtrip) {
    NxBallObservation obs;
    obs.header.stamp = {12345, 678901234U};
    obs.header.frame_id = "nx_left_rectified_optical_frame";
    obs.source_epoch = 23U;
    obs.frame_id = 108;
    obs.track_id = 7;
    obs.class_id = 0;
    obs.detection_confidence = 0.94F;
    obs.bbox_left_xyxy = {100.5F, 200.25F, 140.5F, 240.25F};
    obs.bbox_right_xyxy = {50.5F, 200.25F, 90.5F, 240.25F};
    obs.position = {1.25, -0.45, 5.75};
    obs.position_covariance = {0.01, 0.001, 0.0, 0.001, 0.01, 0.0, 0.0, 0.0, 0.09};
    obs.depth_m = 5.75F;
    obs.disparity_px = 50.0F;
    obs.depth_sigma_m = 0.30F;
    obs.match_confidence = 0.88F;
    obs.depth_method = 2U;
    obs.detection_valid = true;
    obs.stereo_valid = true;
    obs.fallback_observation = false;
    obs.left_device_timestamp = 111222333444555666ULL;
    obs.right_device_timestamp = 111222333444555663ULL;
    obs.stereo_timestamp_delta_ns = 3;
    obs.capture_timestamp_mapping_valid = true;
    obs.capture_timestamp_uncertainty_ns = 42000ULL;

    const auto bytes = serialize(obs);
    ASSERT_GT(bytes.size(), 180U);
    EXPECT_TRUE(validate_cdr_message(NxBallObservation::kTypeName, bytes.data(), bytes.size()));

    // Last 8 bytes are capture_timestamp_uncertainty_ns; preceding 7 bytes must be 0x00 padding
    // after 1-byte bool capture_timestamp_mapping_valid.
    const std::size_t n = bytes.size();
    ASSERT_GE(n, 16U);
    EXPECT_EQ(bytes[n - 16U], 0x01U); // capture_timestamp_mapping_valid == true
    for (std::size_t pad = 0U; pad < 7U; ++pad) {
        EXPECT_EQ(bytes[n - 15U + pad], 0x00U);
    }

    const auto decoded = deserialize<NxBallObservation>(bytes);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(*decoded, obs);
}

TEST(CdrTest, ChassisStateAllFourWheelsAlignmentAndRoundtrip) {
    ChassisState cs;
    cs.header.stamp = {999, 111222333U};
    cs.header.frame_id = "base_link";
    cs.linear_x = 1.2;
    cs.linear_y = -0.35;
    cs.angular_z = 0.8;
    cs.requested_linear_x = 1.3;
    cs.requested_linear_y = -0.4;
    cs.requested_angular_z = 0.9;
    cs.command_linear_x = 1.25;
    cs.command_linear_y = -0.36;
    cs.command_angular_z = 0.82;
    cs.all_motors_online = true;
    cs.all_motors_healthy = true;
    cs.command_timed_out = false;
    cs.estop_active = false;
    cs.safety_stop = false;

    auto make_wheel = [](const char* steer, const char* drive, double ang, double vel, int16_t cur,
                         uint8_t temp) {
        SteerWheelState w;
        w.steer_motor_name = steer;
        w.steer_angle = ang;
        w.steer_angle_target = ang + 1.5;
        w.drive_motor_name = drive;
        w.drive_velocity = vel;
        w.drive_velocity_target = vel + 0.1;
        w.steer_online = true;
        w.drive_online = true;
        w.steer_saturated = false;
        w.drive_saturated = true;
        w.steer_fault = false;
        w.drive_fault = false;
        w.steer_current = cur;
        w.drive_current = static_cast<int16_t>(-cur);
        w.steer_temperature = temp;
        w.drive_temperature = static_cast<uint8_t>(temp + 5U);
        return w;
    };

    // Varying string lengths intentionally stress 2/4/8-byte alignment transitions between wheels.
    cs.fl_wheel = make_wheel("fl_s", "fl_drive_0", 45.0, 1.1, 320, 40U);
    cs.fr_wheel = make_wheel("fr_steer", "fr_d", 46.5, 1.2, -410, 41U);
    cs.rl_wheel = make_wheel("rl_steer_motor", "rl_drv", 135.0, -0.9, 512, 42U);
    cs.rr_wheel = make_wheel("r", "rr_drive_motor_x", 134.5, -0.85, -128, 43U);

    const auto bytes = serialize(cs);
    ASSERT_FALSE(bytes.empty());
    EXPECT_TRUE(validate_cdr_message(ChassisState::kTypeName, bytes.data(), bytes.size()));

    const auto decoded = deserialize<ChassisState>(bytes);
    ASSERT_TRUE(decoded.has_value());
    EXPECT_EQ(*decoded, cs);
}

TEST(CdrTest, RejectsTruncatedAndCorruptFrames) {
    // Null / short / bad encapsulation headers
    EXPECT_FALSE(deserialize<Twist>(nullptr, 0U).has_value());
    const std::vector<uint8_t> too_short{0x00U, 0x01U, 0x00U};
    EXPECT_FALSE(deserialize<Twist>(too_short).has_value());
    const std::vector<uint8_t> cdr_be{0x00U, 0x00U, 0x00U, 0x00U};
    EXPECT_FALSE(deserialize<Twist>(cdr_be).has_value());
    const std::vector<uint8_t> bad_opts{0x00U, 0x01U, 0x00U, 0x01U};
    EXPECT_FALSE(deserialize<Twist>(bad_opts).has_value());

    // Every strict prefix truncation of all 6 message types must fail cleanly.
    Twist twist;
    PoseStamped pose;
    pose.header.frame_id = "f";
    Odometry odom;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base";
    Image img;
    img.header.frame_id = "cam";
    img.encoding = "rgb8";
    img.data = {1U, 2U, 3U, 4U, 5U, 6U};
    NxBallObservation obs;
    obs.header.frame_id = "nx";
    ChassisState cs;
    cs.header.frame_id = "base";
    cs.fl_wheel.steer_motor_name = "fl";

    auto check_all_truncations = [](const auto& msg, std::string_view type_name) {
        const auto full = serialize(msg);
        ASSERT_FALSE(full.empty());
        for (std::size_t len = 0U; len < full.size(); ++len) {
            EXPECT_FALSE(validate_cdr_message(type_name, full.data(), len))
                << "type=" << type_name << " len=" << len;
        }
    };
    check_all_truncations(twist, Twist::kTypeName);
    check_all_truncations(pose, PoseStamped::kTypeName);
    check_all_truncations(odom, Odometry::kTypeName);
    check_all_truncations(img, Image::kTypeName);
    check_all_truncations(obs, NxBallObservation::kTypeName);
    check_all_truncations(cs, ChassisState::kTypeName);

    // Invalid string length == 0
    {
        const std::vector<uint8_t> zero_str_len{
            0x00U, 0x01U, 0x00U, 0x00U, // encap
            0x00U, 0x00U, 0x00U, 0x00U, // len = 0 (invalid; NUL must be counted)
        };
        CdrReader r(zero_str_len);
        std::string s;
        EXPECT_FALSE(r.read_string(s));
    }

    // String missing NUL terminator
    {
        const std::vector<uint8_t> missing_nul{
            0x00U, 0x01U, 0x00U, 0x00U, // encap
            0x03U, 0x00U, 0x00U, 0x00U, // len = 3
            'a',   'b',   'c',          // missing '\0'
        };
        CdrReader r(missing_nul);
        std::string s;
        EXPECT_FALSE(r.read_string(s));
    }

    // Huge sequence count OOM guard on Image.data
    {
        auto raw = serialize(img);
        // Overwrite uint32 data length (immediately before last 6 data bytes) with 0xFFFFFFFF
        const std::size_t count_offset = raw.size() - img.data.size() - 4U;
        raw[count_offset + 0U] = 0xFFU;
        raw[count_offset + 1U] = 0xFFU;
        raw[count_offset + 2U] = 0xFFU;
        raw[count_offset + 3U] = 0xFFU;
        EXPECT_FALSE(deserialize<Image>(raw).has_value());
        EXPECT_FALSE(validate_cdr_message(Image::kTypeName, raw.data(), raw.size()));
    }
}

TEST(CdrTest, SchemaRegistryAndMsgFilesMatch) {
    EXPECT_FALSE(schema_text("unknown_pkg/msg/Nope").has_value());
    EXPECT_EQ(normalize_type_name("geometry_msgs/Twist"), Twist::kTypeName);
    EXPECT_EQ(normalize_type_name("volleyball_interfaces/NxBallObservation"),
              NxBallObservation::kTypeName);
    EXPECT_EQ(normalize_type_name("motor_control_ros2/ChassisState"), ChassisState::kTypeName);

    const std::filesystem::path schemas_root(VBI_SCHEMAS_DIR);
    for (const auto& type_name : supported_message_types()) {
        const auto embedded = schema_text(type_name);
        ASSERT_TRUE(embedded.has_value()) << "Missing embedded schema for " << type_name;
        EXPECT_FALSE(embedded->empty());

        const std::filesystem::path msg_path = schemas_root / (std::string(type_name) + ".msg");
        ASSERT_TRUE(std::filesystem::exists(msg_path)) << "Missing .msg file " << msg_path;
        const std::string disk_text = read_file_text(msg_path);
        ASSERT_FALSE(disk_text.empty());
        EXPECT_EQ(embedded->substr(0U, disk_text.size()), disk_text)
            << "Embedded schema prefix mismatch for " << type_name;
    }
}

TEST(CdrTest, BoolFloat32MultiArrayAndRawHeaderHelpers) {
    Bool b_in{true};
    const auto b_raw = serialize(b_in);
    ASSERT_EQ(b_raw.size(), 5U);
    EXPECT_TRUE(validate_cdr_message(Bool::kTypeName, b_raw.data(), b_raw.size()));
    const auto b_out = deserialize<Bool>(b_raw);
    ASSERT_TRUE(b_out.has_value());
    EXPECT_EQ(*b_out, b_in);

    Float32MultiArray arr_in;
    arr_in.layout.dim.push_back(MultiArrayDimension{"axis0", 3U, 3U});
    arr_in.layout.data_offset = 1U;
    arr_in.data = {0.25F, -0.5F, 0.75F};
    auto arr_raw = serialize(arr_in);
    EXPECT_TRUE(validate_cdr_message(Float32MultiArray::kTypeName, arr_raw.data(), arr_raw.size()));
    const auto arr_out = deserialize<Float32MultiArray>(arr_raw);
    ASSERT_TRUE(arr_out.has_value());
    EXPECT_EQ(*arr_out, arr_in);

    // Raw header helper on arbitrary message beginning with std_msgs/Header
    CdrWriter rw;
    ASSERT_TRUE(encode(rw, Header{Time{12, 345U}, "imu_link"}));
    rw.write_f64(9.81);
    auto arbitrary = rw.take();
    const auto raw_stamp = read_raw_cdr_header_stamp(arbitrary.data(), arbitrary.size());
    ASSERT_TRUE(raw_stamp.has_value());
    EXPECT_EQ(raw_stamp->sec, 12);
    EXPECT_EQ(raw_stamp->nanosec, 345U);
    ASSERT_TRUE(write_raw_cdr_header_stamp(arbitrary.data(), arbitrary.size(), Time{99, 777U}));
    const auto patched = read_raw_cdr_header_stamp(arbitrary.data(), arbitrary.size());
    ASSERT_TRUE(patched.has_value());
    EXPECT_EQ(patched->sec, 99);
    EXPECT_EQ(patched->nanosec, 777U);
}

} // namespace
