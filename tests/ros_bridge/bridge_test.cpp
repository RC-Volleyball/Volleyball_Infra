#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>
#include <vector>

#include "vbi/cdr.hpp"
#include "vbi/meta.hpp"
#include "vbi/ros2_bridge.hpp"
#include "vbi/ros_messages.hpp"

namespace {

using namespace vbi::bridge;

class ScopedTempDir {
  public:
    explicit ScopedTempDir(const char* prefix) {
        const auto base = std::filesystem::temp_directory_path();
        std::string pattern = (base / (std::string(prefix) + "_XXXXXX")).string();
        std::vector<char> buf(pattern.begin(), pattern.end());
        buf.push_back('\0');
        char* created = ::mkdtemp(buf.data());
        if (created != nullptr) {
            path_ = created;
        }
    }

    ~ScopedTempDir() {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }
    }

    ScopedTempDir(const ScopedTempDir&) = delete;
    ScopedTempDir& operator=(const ScopedTempDir&) = delete;

    const std::string& path() const noexcept { return path_; }

  private:
    std::string path_;
};

TEST(BridgeConfigTest, ParsesValidYamlAndRejectsMalformedConfigs) {
    const char* valid_yaml = R"(
# bridge routes
iox2_root: /tmp/vbi_root
node_name: custom_bridge
routes:
  - iox2_topic: /nx/ball/observation
    ros2_topic: /nx/ball/observation
    type: volleyball_interfaces/msg/NxBallObservation
    direction: iox2_to_ros2
  - { iox2_topic: /chassis/state, ros2_topic: /chassis_state, type: motor_control_ros2/ChassisState, direction: both, iox2_root: /tmp/other }
)";
    const auto parsed = parse_bridge_config(valid_yaml);
    ASSERT_TRUE(parsed) << parsed.error;
    EXPECT_EQ(parsed.config->iox2_root, "/tmp/vbi_root");
    EXPECT_EQ(parsed.config->node_name, "custom_bridge");
    ASSERT_EQ(parsed.config->routes.size(), 2U);

    EXPECT_EQ(parsed.config->routes[0].iox2_topic, "/nx/ball/observation");
    EXPECT_EQ(parsed.config->routes[0].type, vbi::cdr::NxBallObservation::kTypeName);
    EXPECT_EQ(parsed.config->routes[0].direction, BridgeDirection::Iox2ToRos2);
    EXPECT_EQ(parsed.config->routes[0].iox2_root, "/tmp/vbi_root");

    EXPECT_EQ(parsed.config->routes[1].type, vbi::cdr::ChassisState::kTypeName);
    EXPECT_EQ(parsed.config->routes[1].direction, BridgeDirection::Both);
    EXPECT_EQ(parsed.config->routes[1].iox2_root, "/tmp/other");
    EXPECT_EQ(parsed.config->stamp_mode, StampMode::Convert);

    const char* qos_yaml = R"(
stamp_mode: passthrough
routes:
  - iox2_topic: /cam/left/image_raw
    ros2_topic: /cam/left/image_raw
    type: sensor_msgs/msg/Image
    direction: ros2_to_iox2
    qos: sensor_data
    qos_depth: 5
)";
    const auto qos_parsed = parse_bridge_config(qos_yaml);
    ASSERT_TRUE(qos_parsed) << qos_parsed.error;
    EXPECT_EQ(qos_parsed.config->stamp_mode, StampMode::Passthrough);
    ASSERT_EQ(qos_parsed.config->routes.size(), 1U);
    EXPECT_EQ(qos_parsed.config->routes[0].qos, RosQosProfile::SensorData);
    EXPECT_EQ(qos_parsed.config->routes[0].qos_depth, 5U);

    EXPECT_FALSE(parse_bridge_config("routes:\n"));
    EXPECT_FALSE(
        parse_bridge_config("stamp_mode: bogus\nroutes:\n  - iox2_topic: /a\n    ros2_topic: /a\n  "
                            "  type: geometry_msgs/msg/Twist\n    direction: both\n"));
    EXPECT_FALSE(
        parse_bridge_config("routes:\n  - iox2_topic: /a\n    ros2_topic: /a\n    type: "
                            "geometry_msgs/msg/Twist\n    direction: both\n    qos: bogus\n"));
    EXPECT_FALSE(parse_bridge_config("routes:\n  - iox2_topic: /a\n    ros2_topic: /a\n    type: "
                                     "bad/Type\n    direction: both\n"));
    EXPECT_FALSE(parse_bridge_config("routes:\n  - iox2_topic: /a\n    ros2_topic: /a\n    type: "
                                     "geometry_msgs/msg/Twist\n    direction: sideways\n"));
    EXPECT_FALSE(parse_bridge_config(
        "routes:\n  - iox2_topic: /a\n    type: geometry_msgs/msg/Twist\n    direction: both\n"));
}

TEST(BridgeTimestampTest, PureConversionsPreserveTimestampsWithoutWallClockOverwrite) {
    vbi::cdr::PoseStamped pose;
    pose.header.stamp = {10, 20U};
    pose.header.frame_id = "world";
    pose.pose.position = {1.0, 2.0, 3.0};
    const auto pose_cdr = vbi::cdr::serialize(pose);

    // 1. iox2 -> ros2 prefers MsgHeader.sensor_ts_ns over pub_ts_ns and wall clock
    vbi::MsgHeader hdr{};
    hdr.seq = 5U;
    hdr.sensor_ts_ns = 123456789012345678ULL;
    hdr.pub_ts_ns = 999999999000000000ULL;
    hdr.payload_bytes = static_cast<uint32_t>(pose_cdr.size());

    const auto to_ros = convert_iox2_to_ros2(vbi::cdr::PoseStamped::kTypeName, hdr, pose_cdr.data(),
                                             pose_cdr.size(), StampMode::Passthrough);
    ASSERT_TRUE(to_ros.ok) << to_ros.error;
    EXPECT_EQ(to_ros.preserved_stamp_ns, hdr.sensor_ts_ns);
    const auto decoded_pose = vbi::cdr::deserialize<vbi::cdr::PoseStamped>(to_ros.cdr_bytes);
    ASSERT_TRUE(decoded_pose.has_value());
    EXPECT_EQ(decoded_pose->header.stamp.sec, 123456789);
    EXPECT_EQ(decoded_pose->header.stamp.nanosec, 12345678U);

    // 2. iox2 -> ros2 falls back to pub_ts_ns when sensor_ts_ns == 0 (Passthrough)
    hdr.sensor_ts_ns = 0ULL;
    hdr.pub_ts_ns = 55000000123ULL;
    const auto fallback_ros =
        convert_iox2_to_ros2(vbi::cdr::PoseStamped::kTypeName, hdr, pose_cdr.data(),
                             pose_cdr.size(), StampMode::Passthrough);
    ASSERT_TRUE(fallback_ros.ok);
    const auto decoded_fb = vbi::cdr::deserialize<vbi::cdr::PoseStamped>(fallback_ros.cdr_bytes);
    ASSERT_TRUE(decoded_fb.has_value());
    EXPECT_EQ(decoded_fb->header.stamp.sec, 55);
    EXPECT_EQ(decoded_fb->header.stamp.nanosec, 123U);

    // 3. ros2 -> iox2 preserves exact ROS header.stamp in Passthrough mode, sets pub_ts_ns
    vbi::cdr::ChassisState cs;
    cs.header.stamp = {777, 888999000U};
    cs.header.frame_id = "base_link";
    const auto cs_cdr = vbi::cdr::serialize(cs);
    const uint64_t t_before = vbi::now_boottime_ns();
    const auto to_iox =
        convert_ros2_to_iox2(vbi::cdr::ChassisState::kTypeName, cs_cdr.data(), cs_cdr.size(), 9U,
                             0x1234ULL, 0ULL, StampMode::Passthrough);
    const uint64_t t_after = vbi::now_boottime_ns();
    ASSERT_TRUE(to_iox.ok) << to_iox.error;
    EXPECT_EQ(to_iox.header.sensor_ts_ns, 777888999000ULL);
    EXPECT_GE(to_iox.header.pub_ts_ns, t_before);
    EXPECT_LE(to_iox.header.pub_ts_ns, t_after);
    EXPECT_NE(to_iox.header.trace_id, 0ULL);

    // 4. StampMode::Convert aligns BOOTTIME <-> REALTIME within 50 ms
    vbi::MsgHeader live_hdr{};
    live_hdr.seq = 10U;
    live_hdr.sensor_ts_ns = vbi::now_boottime_ns();
    live_hdr.pub_ts_ns = live_hdr.sensor_ts_ns;
    live_hdr.payload_bytes = static_cast<uint32_t>(pose_cdr.size());
    const auto conv_ros =
        convert_iox2_to_ros2(vbi::cdr::PoseStamped::kTypeName, live_hdr, pose_cdr.data(),
                             pose_cdr.size(), StampMode::Convert);
    ASSERT_TRUE(conv_ros.ok) << conv_ros.error;
    const uint64_t rt_now = vbi::now_realtime_ns();
    const uint64_t diff_rt = (rt_now > conv_ros.preserved_stamp_ns)
                                 ? (rt_now - conv_ros.preserved_stamp_ns)
                                 : (conv_ros.preserved_stamp_ns - rt_now);
    EXPECT_LT(diff_rt, 50000000ULL);

    const auto roundtrip_iox =
        convert_ros2_to_iox2(vbi::cdr::PoseStamped::kTypeName, conv_ros.cdr_bytes.data(),
                             conv_ros.cdr_bytes.size(), 11U, 0x5678ULL, 0ULL, StampMode::Convert);
    ASSERT_TRUE(roundtrip_iox.ok) << roundtrip_iox.error;
    const uint64_t diff_bt = (roundtrip_iox.header.sensor_ts_ns > live_hdr.sensor_ts_ns)
                                 ? (roundtrip_iox.header.sensor_ts_ns - live_hdr.sensor_ts_ns)
                                 : (live_hdr.sensor_ts_ns - roundtrip_iox.header.sensor_ts_ns);
    EXPECT_LT(diff_bt, 50000000ULL);

    // 5. Headerless Twist leaves CDR intact and sets sensor_ts_ns = 0
    vbi::cdr::Twist twist;
    twist.linear.x = 2.0;
    const auto twist_cdr = vbi::cdr::serialize(twist);
    vbi::MsgHeader twist_hdr{};
    twist_hdr.sensor_ts_ns = 123456789ULL;
    twist_hdr.payload_bytes = static_cast<uint32_t>(twist_cdr.size());
    const auto twist_ros =
        convert_iox2_to_ros2(vbi::cdr::Twist::kTypeName, twist_hdr, twist_cdr.data(),
                             twist_cdr.size(), StampMode::Passthrough);
    ASSERT_TRUE(twist_ros.ok);
    EXPECT_EQ(twist_ros.cdr_bytes, twist_cdr);
}

TEST(BridgeIntegrationTest, TwoProcessIox2AndFakeRclcppBidirectionalRoundtrip) {
    rclcpp::fake::reset_bus();
    ScopedTempDir tmp("vbi_bridge_e2e");
    ASSERT_FALSE(tmp.path().empty());

    const std::string yaml = "iox2_root: " + tmp.path() +
                             "\n"
                             "node_name: vbi_test_bridge\n"
                             "stamp_mode: passthrough\n"
                             "routes:\n"
                             "  - iox2_topic: /test/nx_ball\n"
                             "    ros2_topic: /ros/nx_ball\n"
                             "    type: volleyball_interfaces/msg/NxBallObservation\n"
                             "    direction: iox2_to_ros2\n"
                             "  - iox2_topic: /test/pose_fallback\n"
                             "    ros2_topic: /ros/pose_fallback\n"
                             "    type: geometry_msgs/msg/PoseStamped\n"
                             "    direction: iox2_to_ros2\n"
                             "  - iox2_topic: /test/stereo_img\n"
                             "    ros2_topic: /ros/stereo_img\n"
                             "    type: sensor_msgs/msg/Image\n"
                             "    direction: both\n"
                             "  - iox2_topic: /test/chassis_state\n"
                             "    ros2_topic: /ros/chassis_state\n"
                             "    type: motor_control_ros2/msg/ChassisState\n"
                             "    direction: ros2_to_iox2\n"
                             "  - iox2_topic: /test/cmd_vel\n"
                             "    ros2_topic: /ros/cmd_vel\n"
                             "    type: geometry_msgs/msg/Twist\n"
                             "    direction: ros2_to_iox2\n";

    const auto parsed = parse_bridge_config(yaml);
    ASSERT_TRUE(parsed) << parsed.error;
    const BridgeConfig& cfg = *parsed.config;

    auto bridge_ros_node = rclcpp::Node::make_shared(cfg.node_name);
    auto tester_ros_node = rclcpp::Node::make_shared("ros2_tester_node");
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(16)).reliable();

    std::vector<rclcpp::GenericPublisher::SharedPtr> bridge_pubs(cfg.routes.size());
    for (std::size_t i = 0U; i < cfg.routes.size(); ++i) {
        if (cfg.routes[i].direction == BridgeDirection::Iox2ToRos2 ||
            cfg.routes[i].direction == BridgeDirection::Both) {
            bridge_pubs[i] = bridge_ros_node->create_generic_publisher(cfg.routes[i].ros2_topic,
                                                                       cfg.routes[i].type, qos);
        }
    }

    std::string err;
    auto bridge = BridgeCore::create(
        cfg,
        [&bridge_pubs](std::size_t idx, const uint8_t* data, std::size_t size) -> bool {
            if (idx >= bridge_pubs.size() || !bridge_pubs[idx]) {
                return false;
            }
            rclcpp::SerializedMessage msg(size);
            auto& raw = msg.get_rcl_serialized_message();
            std::memcpy(raw.buffer, data, size);
            raw.buffer_length = size;
            bridge_pubs[idx]->publish(msg);
            return true;
        },
        &err);
    ASSERT_NE(bridge, nullptr) << err;

    std::vector<rclcpp::GenericSubscription::SharedPtr> bridge_subs(cfg.routes.size());
    rclcpp::SubscriptionOptions bridge_sub_opts;
    bridge_sub_opts.ignore_local_publications = true;
    for (std::size_t i = 0U; i < cfg.routes.size(); ++i) {
        if (cfg.routes[i].direction == BridgeDirection::Ros2ToIox2 ||
            cfg.routes[i].direction == BridgeDirection::Both) {
            bridge_subs[i] = bridge_ros_node->create_generic_subscription(
                cfg.routes[i].ros2_topic, cfg.routes[i].type, qos,
                [&bridge, i](std::shared_ptr<rclcpp::SerializedMessage> msg) {
                    const auto& raw = msg->get_rcl_serialized_message();
                    bridge->on_ros2_message(i, raw.buffer, raw.buffer_length);
                },
                bridge_sub_opts);
        }
    }

    // Tester ROS2 subscriptions (for iox2 -> ros2 routes)
    std::vector<vbi::cdr::NxBallObservation> rx_nx;
    std::vector<vbi::cdr::PoseStamped> rx_pose;
    std::vector<vbi::cdr::Image> rx_img;

    auto sub_nx = tester_ros_node->create_generic_subscription(
        "/ros/nx_ball", vbi::cdr::NxBallObservation::kTypeName, qos,
        [&rx_nx](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            const auto& raw = msg->get_rcl_serialized_message();
            auto decoded =
                vbi::cdr::deserialize<vbi::cdr::NxBallObservation>(raw.buffer, raw.buffer_length);
            if (decoded.has_value()) {
                rx_nx.push_back(std::move(*decoded));
            }
        });

    auto sub_pose = tester_ros_node->create_generic_subscription(
        "/ros/pose_fallback", vbi::cdr::PoseStamped::kTypeName, qos,
        [&rx_pose](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            const auto& raw = msg->get_rcl_serialized_message();
            auto decoded =
                vbi::cdr::deserialize<vbi::cdr::PoseStamped>(raw.buffer, raw.buffer_length);
            if (decoded.has_value()) {
                rx_pose.push_back(std::move(*decoded));
            }
        });

    auto sub_img = tester_ros_node->create_generic_subscription(
        "/ros/stereo_img", vbi::cdr::Image::kTypeName, qos,
        [&rx_img](std::shared_ptr<rclcpp::SerializedMessage> msg) {
            const auto& raw = msg->get_rcl_serialized_message();
            auto decoded = vbi::cdr::deserialize<vbi::cdr::Image>(raw.buffer, raw.buffer_length);
            if (decoded.has_value()) {
                rx_img.push_back(std::move(*decoded));
            }
        });

    // Tester ROS2 publishers (for ros2 -> iox2 routes)
    auto pub_chassis = tester_ros_node->create_generic_publisher(
        "/ros/chassis_state", vbi::cdr::ChassisState::kTypeName, qos);
    auto pub_twist =
        tester_ros_node->create_generic_publisher("/ros/cmd_vel", vbi::cdr::Twist::kTypeName, qos);
    auto pub_img = tester_ros_node->create_generic_publisher("/ros/stereo_img",
                                                             vbi::cdr::Image::kTypeName, qos);

    // Spawn real 2nd OS process iceoryx2 peer
    int pipe_fds[2]{-1, -1};
    ASSERT_EQ(::pipe(pipe_fds), 0);
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ::close(pipe_fds[0]);
        const std::string fd_str = std::to_string(pipe_fds[1]);
        const char* argv[] = {VBI_BRIDGE_PEER_PATH, "--root-dir",   tmp.path().c_str(),
                              "--ready-fd",         fd_str.c_str(), nullptr};
        ::execv(VBI_BRIDGE_PEER_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }
    ::close(pipe_fds[1]);
    char ready_byte = 0;
    ASSERT_EQ(::read(pipe_fds[0], &ready_byte, 1), 1);
    ::close(pipe_fds[0]);
    ASSERT_EQ(ready_byte, 'R');

    // Publish ROS 2 -> iox2 messages from tester_ros_node
    auto publish_ros_cdr = [](const rclcpp::GenericPublisher::SharedPtr& pub, const auto& msg) {
        const auto bytes = vbi::cdr::serialize(msg);
        ASSERT_FALSE(bytes.empty());
        rclcpp::SerializedMessage ser(bytes.size());
        auto& raw = ser.get_rcl_serialized_message();
        std::memcpy(raw.buffer, bytes.data(), bytes.size());
        raw.buffer_length = bytes.size();
        pub->publish(ser);
    };

    {
        vbi::cdr::ChassisState cs;
        cs.header.stamp = {1654321098, 765432100U};
        cs.header.frame_id = "base_link";
        cs.linear_x = 0.8;
        cs.all_motors_online = true;
        cs.all_motors_healthy = true;
        cs.fl_wheel.steer_motor_name = "fl_s";
        cs.fl_wheel.drive_motor_name = "fl_d";
        publish_ros_cdr(pub_chassis, cs);
    }

    {
        vbi::cdr::Twist tw;
        tw.linear = {1.5, 0.0, 0.0};
        tw.angular = {0.0, 0.0, -0.75};
        publish_ros_cdr(pub_twist, tw);
    }

    {
        vbi::cdr::Image img;
        img.header.stamp = {1500000000, 123U};
        img.header.frame_id = "ros2_cam";
        img.height = 120U;
        img.width = 160U;
        img.encoding = "rgb8";
        img.step = 160U * 3U;
        img.data.resize(static_cast<std::size_t>(img.height) * img.step);
        for (std::size_t idx = 0U; idx < img.data.size(); ++idx) {
            img.data[idx] = static_cast<uint8_t>((idx * 5U + 1U) & 0xFFU);
        }
        publish_ros_cdr(pub_img, img);
    }

    // Pump bridge + fake rclcpp until all iox2 -> ros2 messages arrive and peer exits.
    const uint64_t deadline_ns = vbi::now_boottime_ns() + 10000000000ULL;
    while ((rx_nx.empty() || rx_pose.empty() || rx_img.size() < 2U) &&
           vbi::now_boottime_ns() < deadline_ns) {
        bridge->poll_iox2();
        rclcpp::spin_some(bridge_ros_node);
        rclcpp::spin_some(tester_ros_node);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    // Pump a bit more to flush any remaining ros2 -> iox2 messages and verify no echo loop occurs.
    for (int iter = 0; iter < 30; ++iter) {
        bridge->poll_iox2();
        rclcpp::spin_some(bridge_ros_node);
        rclcpp::spin_some(tester_ros_node);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);

    ASSERT_EQ(rx_nx.size(), 1U);
    EXPECT_EQ(rx_nx[0].header.stamp.sec, 1712345678);
    EXPECT_EQ(rx_nx[0].header.stamp.nanosec, 987654321U);
    EXPECT_EQ(rx_nx[0].frame_id, 42);
    EXPECT_DOUBLE_EQ(rx_nx[0].position.z, 4.5);
    EXPECT_EQ(rx_nx[0].stereo_timestamp_delta_ns, 3);

    ASSERT_EQ(rx_pose.size(), 1U);
    // pub_ts_ns = 987654321123456 ns -> sec=987654, nanosec=321123456
    EXPECT_EQ(rx_pose[0].header.stamp.sec, 987654);
    EXPECT_EQ(rx_pose[0].header.stamp.nanosec, 321123456U);
    EXPECT_DOUBLE_EQ(rx_pose[0].pose.position.x, 2.5);

    // Note: tester_ros_node also receives its own pub_img (ignore_local_publications is default
    // false on tester_ros_node) + the iox2_cam image bridged by bridge_ros_node.
    bool saw_iox2_cam = false;
    std::size_t iox2_cam_count = 0U;
    for (const auto& im : rx_img) {
        if (im.header.frame_id == "iox2_cam") {
            saw_iox2_cam = true;
            ++iox2_cam_count;
            EXPECT_EQ(im.header.stamp.sec, 1700000001);
            EXPECT_EQ(im.header.stamp.nanosec, 234567890U);
            ASSERT_EQ(im.data.size(), 320U * 240U * 3U);
            EXPECT_EQ(im.data[4321U], static_cast<uint8_t>((4321U * 7U + 3U) & 0xFFU));
        }
    }
    EXPECT_TRUE(saw_iox2_cam);
    EXPECT_EQ(iox2_cam_count, 1U);

    const auto st = bridge->stats();
    EXPECT_EQ(st.iox2_to_ros2_tx, 3U);
    EXPECT_EQ(st.ros2_to_iox2_tx, 3U);
    EXPECT_EQ(st.dropped_invalid, 0U);
    // On the "both" route, bridge's own ROS2->iox2 publish is also seen by bridge's iox2 subscriber
    // and cleanly suppressed by source_hash echo filtering.
    EXPECT_GE(st.dropped_echo, 1U);
}

TEST(BridgeCliTest, VbiBridgeSimStartsAndExitsCleanly) {
    ScopedTempDir tmp("vbi_bridge_cli");
    ASSERT_FALSE(tmp.path().empty());

    const std::string cfg_path = tmp.path() + "/routes.yaml";
    {
        std::ofstream ofs(cfg_path);
        ofs << "iox2_root: " << tmp.path() << "\n"
            << "routes:\n"
            << "  - iox2_topic: /cli/twist\n"
            << "    ros2_topic: /cli/twist\n"
            << "    type: geometry_msgs/msg/Twist\n"
            << "    direction: both\n"
            << "    qos: sensor_data\n";
    }

    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0) {
        const char* argv[] = {VBI_BRIDGE_SIM_PATH,
                              "--config",
                              cfg_path.c_str(),
                              "--duration-ms",
                              "120",
                              "--quiet",
                              "--ros-args",
                              "-r",
                              "__node:=remapped_bridge",
                              "--",
                              nullptr};
        ::execv(VBI_BRIDGE_SIM_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
}

TEST(BridgeQosTest, FakeRclcppEnforcesBestEffortVsReliableCompatibility) {
    rclcpp::fake::reset_bus();
    auto node = rclcpp::Node::make_shared("qos_test_node");
    std::size_t reliable_rx = 0U;
    std::size_t best_effort_rx = 0U;

    const auto rel_qos = rclcpp::QoS(rclcpp::KeepLast(4)).reliable();
    const auto sd_qos = rclcpp::QoS(rclcpp::KeepLast(4)).best_effort().durability_volatile();

    auto sub_rel = node->create_generic_subscription(
        "/qos/sensor", vbi::cdr::Twist::kTypeName, rel_qos,
        [&reliable_rx](std::shared_ptr<rclcpp::SerializedMessage>) { ++reliable_rx; });
    auto sub_sd = node->create_generic_subscription(
        "/qos/sensor", vbi::cdr::Twist::kTypeName, sd_qos,
        [&best_effort_rx](std::shared_ptr<rclcpp::SerializedMessage>) { ++best_effort_rx; });

    auto pub_sd = node->create_generic_publisher("/qos/sensor", vbi::cdr::Twist::kTypeName, sd_qos);
    vbi::cdr::Twist tw;
    const auto bytes = vbi::cdr::serialize(tw);
    rclcpp::SerializedMessage msg(bytes.size());
    std::memcpy(msg.get_rcl_serialized_message().buffer, bytes.data(), bytes.size());
    msg.get_rcl_serialized_message().buffer_length = bytes.size();
    pub_sd->publish(msg);

    rclcpp::spin_some(node);
    EXPECT_EQ(reliable_rx, 0U);
    EXPECT_EQ(best_effort_rx, 1U);
}

TEST(BridgeRawCdrTest, SupportsUnknownMessageTypesWithOptionalHeaderConversion) {
    const char* yaml = R"(
stamp_mode: convert
routes:
  - iox2_topic: /imu/data
    ros2_topic: /imu/data
    type: sensor_msgs/Imu
    direction: both
    raw_cdr: true
    has_header: true
  - iox2_topic: /flag/raw
    ros2_topic: /flag/raw
    type: custom_msgs/msg/CustomFlag
    direction: ros2_to_iox2
    raw_cdr: true
    has_header: false
)";
    const auto parsed = parse_bridge_config(yaml);
    ASSERT_TRUE(parsed) << parsed.error;
    ASSERT_EQ(parsed.config->routes.size(), 2U);
    EXPECT_EQ(parsed.config->routes[0].type, "sensor_msgs/msg/Imu");
    EXPECT_TRUE(parsed.config->routes[0].raw_cdr);
    EXPECT_TRUE(parsed.config->routes[0].has_header);
    EXPECT_EQ(parsed.config->routes[1].type, "custom_msgs/msg/CustomFlag");
    EXPECT_TRUE(parsed.config->routes[1].raw_cdr);
    EXPECT_FALSE(parsed.config->routes[1].has_header);

    vbi::cdr::CdrWriter w;
    ASSERT_TRUE(vbi::cdr::encode(w, vbi::cdr::Header{vbi::cdr::Time{0, 0U}, "imu"}));
    w.write_f64(1.25);
    const auto imu_bytes = w.take();

    vbi::MsgHeader hdr{};
    hdr.seq = 1U;
    hdr.sensor_ts_ns = vbi::now_boottime_ns();
    hdr.pub_ts_ns = hdr.sensor_ts_ns;
    hdr.payload_bytes = static_cast<uint32_t>(imu_bytes.size());

    const auto to_ros = convert_iox2_to_ros2("sensor_msgs/msg/Imu", hdr, imu_bytes.data(),
                                             imu_bytes.size(), StampMode::Convert, true, true);
    ASSERT_TRUE(to_ros.ok) << to_ros.error;
    EXPECT_GE(to_ros.preserved_stamp_ns, 1000000000000000000ULL);

    const auto to_iox =
        convert_ros2_to_iox2("sensor_msgs/msg/Imu", to_ros.cdr_bytes.data(),
                             to_ros.cdr_bytes.size(), 2U, 42U, 0U, StampMode::Convert, true, true);
    ASSERT_TRUE(to_iox.ok) << to_iox.error;
    EXPECT_LT(to_iox.header.sensor_ts_ns, 1000000000000000000ULL);

    // Headerless raw_cdr passthrough
    vbi::cdr::CdrWriter fw;
    fw.write_u32(0x12345678U);
    const auto flag_bytes = fw.take();
    const auto raw_flag =
        convert_ros2_to_iox2("custom_msgs/msg/CustomFlag", flag_bytes.data(), flag_bytes.size(), 3U,
                             99U, 0U, StampMode::Convert, true, false);
    ASSERT_TRUE(raw_flag.ok) << raw_flag.error;
    EXPECT_EQ(raw_flag.header.sensor_ts_ns, 0U);
    EXPECT_EQ(raw_flag.cdr_bytes, flag_bytes);
}

} // namespace
