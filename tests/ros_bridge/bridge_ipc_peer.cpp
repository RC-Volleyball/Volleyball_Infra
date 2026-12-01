#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>
#include <vector>

#include "vbi/cdr.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"
#include "vbi/ros_messages.hpp"

int main(int argc, char** argv) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);

    std::string root_dir;
    int ready_fd = -1;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto next_val = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                return nullptr;
            }
            return argv[++i];
        };
        if (arg == "--root-dir") {
            const char* v = next_val("--root-dir");
            if (v == nullptr)
                return 2;
            root_dir = v;
        } else if (arg == "--ready-fd") {
            const char* v = next_val("--ready-fd");
            if (v == nullptr)
                return 2;
            ready_fd = std::atoi(v);
        }
    }

    if (root_dir.empty()) {
        std::fprintf(stderr, "--root-dir is required\n");
        return 2;
    }

    auto cfg = iox2::Config::global_config().to_owned();
    cfg.global().set_root_path(iox2::bb::Path::create(root_dir.c_str()).value());
    auto node = iox2::NodeBuilder().config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();

    vbi::PubSubOptions opts;
    opts.subscriber_max_buffer_size = 16U;

    auto nx_svc =
        vbi::open_or_create_pub_sub(
            node, "/test/nx_ball",
            vbi::ServiceDescriptor{"cdr", vbi::cdr::NxBallObservation::kTypeName, ""}, opts)
            .value();
    auto pose_svc = vbi::open_or_create_pub_sub(
                        node, "/test/pose_fallback",
                        vbi::ServiceDescriptor{"cdr", vbi::cdr::PoseStamped::kTypeName, ""}, opts)
                        .value();
    auto img_svc = vbi::open_or_create_pub_sub(
                       node, "/test/stereo_img",
                       vbi::ServiceDescriptor{"cdr", vbi::cdr::Image::kTypeName, ""}, opts)
                       .value();
    auto chassis_svc =
        vbi::open_or_create_pub_sub(
            node, "/test/chassis_state",
            vbi::ServiceDescriptor{"cdr", vbi::cdr::ChassisState::kTypeName, ""}, opts)
            .value();
    auto twist_svc = vbi::open_or_create_pub_sub(
                         node, "/test/cmd_vel",
                         vbi::ServiceDescriptor{"cdr", vbi::cdr::Twist::kTypeName, ""}, opts)
                         .value();

    auto nx_pub = nx_svc.publisher_builder()
                      .initial_max_slice_len(4096U)
                      .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                      .create()
                      .value();
    auto pose_pub = pose_svc.publisher_builder()
                        .initial_max_slice_len(4096U)
                        .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                        .create()
                        .value();
    auto img_pub = img_svc.publisher_builder()
                       .initial_max_slice_len(512U * 1024U)
                       .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                       .create()
                       .value();

    auto img_sub = img_svc.subscriber_builder().create().value();
    auto chassis_sub = chassis_svc.subscriber_builder().create().value();
    auto twist_sub = twist_svc.subscriber_builder().create().value();

    // Signal readiness to parent before publishing so bridge subscribers don't miss initial
    // samples.
    if (ready_fd >= 0) {
        const char ready = 'R';
        if (::write(ready_fd, &ready, 1) != 1) {
            return 3;
        }
        ::close(ready_fd);
    }

    // Small settle delay to let parent open subscribers after readiness signal if needed.
    (void)node.wait(iox2::bb::Duration::from_millis(50));

    const uint64_t peer_source_hash = vbi::fnv1a_64("peer_iox2_publisher");

    auto send_cdr = [&](auto& pub, const auto& msg, uint64_t seq, uint64_t sensor_ts,
                        uint64_t pub_ts, uint64_t trace_id) -> bool {
        const auto bytes = vbi::cdr::serialize(msg);
        if (bytes.empty())
            return false;
        auto sample = pub.loan_slice_uninit(bytes.size()).value();
        auto mut = sample.payload_mut();
        std::memcpy(mut.data(), bytes.data(), bytes.size());
        auto& hdr = sample.user_header_mut();
        hdr = vbi::MsgHeader{};
        hdr.seq = seq;
        hdr.sensor_ts_ns = sensor_ts;
        hdr.pub_ts_ns = pub_ts;
        hdr.trace_id = trace_id;
        hdr.source_hash = peer_source_hash;
        hdr.payload_bytes = static_cast<uint32_t>(bytes.size());
        return iox2::send(iox2::assume_init(std::move(sample))).has_value();
    };

    // 1. NxBallObservation with nonzero sensor_ts_ns (bridge must preserve sensor_ts_ns into
    // header.stamp)
    {
        vbi::cdr::NxBallObservation obs;
        obs.header.stamp = {0, 0U}; // intentionally 0 to verify MsgHeader.sensor_ts_ns takes effect
        obs.header.frame_id = "nx_left_rectified_optical_frame";
        obs.source_epoch = 7U;
        obs.frame_id = 42;
        obs.track_id = 3;
        obs.class_id = 0;
        obs.detection_confidence = 0.96F;
        obs.bbox_left_xyxy = {10.0F, 20.0F, 50.0F, 60.0F};
        obs.bbox_right_xyxy = {8.0F, 20.0F, 48.0F, 60.0F};
        obs.position = {1.2, -0.3, 4.5};
        obs.position_covariance = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.04};
        obs.depth_m = 4.5F;
        obs.disparity_px = 44.0F;
        obs.depth_sigma_m = 0.2F;
        obs.match_confidence = 0.91F;
        obs.depth_method = 2U;
        obs.detection_valid = true;
        obs.stereo_valid = true;
        obs.fallback_observation = false;
        obs.left_device_timestamp = 11111111ULL;
        obs.right_device_timestamp = 11111108ULL;
        obs.stereo_timestamp_delta_ns = 3;
        obs.capture_timestamp_mapping_valid = true;
        obs.capture_timestamp_uncertainty_ns = 5000ULL;

        if (!send_cdr(nx_pub, obs, 1U, 1712345678987654321ULL, vbi::now_boottime_ns(),
                      0xCAFE1111ULL)) {
            std::fprintf(stderr, "Failed to send NxBallObservation\n");
            return 4;
        }
    }

    // 2. PoseStamped with sensor_ts_ns == 0 (bridge must fall back to pub_ts_ns!)
    {
        vbi::cdr::PoseStamped pose;
        pose.header.stamp = {0, 0U};
        pose.header.frame_id = "vision_world";
        pose.pose.position = {2.5, -1.25, 0.0};
        pose.pose.orientation = {0.0, 0.0, 0.0, 1.0};

        if (!send_cdr(pose_pub, pose, 1U, 0ULL, 987654321123456ULL, 0xCAFE2222ULL)) {
            std::fprintf(stderr, "Failed to send PoseStamped\n");
            return 5;
        }
    }

    // 3. Image on bidirectional ("both") route from iox2 -> ros2
    {
        vbi::cdr::Image img;
        img.header.stamp = {0, 0U};
        img.header.frame_id = "iox2_cam";
        img.height = 240U;
        img.width = 320U;
        img.encoding = "rgb8";
        img.is_bigendian = 0U;
        img.step = 320U * 3U;
        img.data.resize(static_cast<std::size_t>(img.height) * img.step);
        for (std::size_t idx = 0U; idx < img.data.size(); ++idx) {
            img.data[idx] = static_cast<uint8_t>((idx * 7U + 3U) & 0xFFU);
        }
        if (!send_cdr(img_pub, img, 1U, 1700000001234567890ULL, vbi::now_boottime_ns(),
                      0xCAFE3333ULL)) {
            std::fprintf(stderr, "Failed to send Image\n");
            return 6;
        }
    }

    bool got_chassis = false;
    bool got_twist = false;
    bool got_ros2_img = false;

    const uint64_t deadline_ns = vbi::now_boottime_ns() + 10000000000ULL;
    while (!got_chassis || !got_twist || !got_ros2_img) {
        while (auto sample = chassis_sub.receive().value()) {
            const auto& hdr = sample->user_header();
            if (!vbi::valid_header(hdr) || hdr.trace_id == 0U || hdr.pub_ts_ns == 0U) {
                std::fprintf(stderr, "Invalid ChassisState MsgHeader from bridge\n");
                return 7;
            }
            const auto payload = sample->payload();
            auto decoded = vbi::cdr::deserialize<vbi::cdr::ChassisState>(payload.data(),
                                                                         payload.number_of_bytes());
            if (!decoded.has_value()) {
                std::fprintf(stderr, "Failed to decode ChassisState CDR from bridge\n");
                return 8;
            }
            // ROS header.stamp {1654321098, 765432100} -> exact sensor_ts_ns
            if (hdr.sensor_ts_ns != 1654321098765432100ULL ||
                decoded->header.frame_id != "base_link" ||
                decoded->fl_wheel.steer_motor_name != "fl_s" || !decoded->all_motors_online) {
                std::fprintf(stderr,
                             "ChassisState content/timestamp mismatch (sensor_ts_ns=%llu)\n",
                             static_cast<unsigned long long>(hdr.sensor_ts_ns));
                return 9;
            }
            got_chassis = true;
        }

        while (auto sample = twist_sub.receive().value()) {
            const auto& hdr = sample->user_header();
            if (!vbi::valid_header(hdr) || hdr.sensor_ts_ns != 0U || hdr.pub_ts_ns == 0U ||
                hdr.trace_id == 0U) {
                std::fprintf(stderr, "Invalid Twist MsgHeader from bridge\n");
                return 10;
            }
            const auto payload = sample->payload();
            auto decoded =
                vbi::cdr::deserialize<vbi::cdr::Twist>(payload.data(), payload.number_of_bytes());
            if (!decoded.has_value() || decoded->linear.x != 1.5 || decoded->angular.z != -0.75) {
                std::fprintf(stderr, "Twist payload mismatch\n");
                return 11;
            }
            got_twist = true;
        }

        while (auto sample = img_sub.receive().value()) {
            const auto& hdr = sample->user_header();
            if (hdr.source_hash == peer_source_hash) {
                continue; // skip our own iox2-originated sample
            }
            const auto payload = sample->payload();
            auto decoded =
                vbi::cdr::deserialize<vbi::cdr::Image>(payload.data(), payload.number_of_bytes());
            if (!decoded.has_value()) {
                std::fprintf(stderr, "Failed to decode bridged Image CDR\n");
                return 12;
            }
            if (decoded->header.frame_id == "iox2_cam") {
                std::fprintf(stderr, "Unexpected echo of iox2_cam image back onto iceoryx2!\n");
                return 13;
            }
            if (decoded->header.frame_id == "ros2_cam") {
                if (hdr.sensor_ts_ns != 1500000000000000123ULL || decoded->width != 160U ||
                    decoded->height != 120U || decoded->data.size() != 160U * 120U * 3U ||
                    decoded->data[1234U] != static_cast<uint8_t>((1234U * 5U + 1U) & 0xFFU)) {
                    std::fprintf(stderr, "ROS2->iox2 Image content/timestamp mismatch\n");
                    return 14;
                }
                got_ros2_img = true;
            }
        }

        if (vbi::now_boottime_ns() > deadline_ns) {
            std::fprintf(stderr, "Peer timeout (chassis=%d twist=%d img=%d)\n",
                         static_cast<int>(got_chassis), static_cast<int>(got_twist),
                         static_cast<int>(got_ros2_img));
            return 15;
        }
        (void)node.wait(iox2::bb::Duration::from_millis(2));
    }

    return 0;
}
