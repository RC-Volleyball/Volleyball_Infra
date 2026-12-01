#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "ipc_test_common.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"

namespace {

using vbi::meta_test::ball_descriptor;
using vbi::meta_test::BallPod256;
using vbi::meta_test::image_descriptor;
using vbi::meta_test::image_pattern;
using vbi::meta_test::kStereoImageBytes;

TEST(IpcTwoProcessTest, TransfersPodAndStereoSliceAcrossProcesses) {
    const auto base = std::filesystem::temp_directory_path();
    std::string pattern = (base / "vbi_meta_ipc_XXXXXX").string();
    std::vector<char> dir_buf(pattern.begin(), pattern.end());
    dir_buf.push_back('\0');
    char* created = ::mkdtemp(dir_buf.data());
    ASSERT_NE(created, nullptr);
    const std::string root_dir(created);

    struct Cleanup {
        std::string dir;
        ~Cleanup() {
            std::error_code ec;
            std::filesystem::remove_all(dir, ec);
        }
    } cleanup{root_dir};

    int pipe_fds[2]{-1, -1};
    ASSERT_EQ(::pipe(pipe_fds), 0);

    const std::string prefix = "/vbi/ipc_test";
    constexpr uint64_t kSampleCount = 4U;

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);

    if (child == 0) {
        ::close(pipe_fds[0]);
        const std::string ready_fd_str = std::to_string(pipe_fds[1]);
        const std::string count_str = std::to_string(kSampleCount);
        const char* argv[] = {VBI_IPC_PEER_PATH,    "--root-dir", root_dir.c_str(),  "--prefix",
                              prefix.c_str(),       "--count",    count_str.c_str(), "--ready-fd",
                              ready_fd_str.c_str(), nullptr};
        ::execv(VBI_IPC_PEER_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    ::close(pipe_fds[1]);

    auto cfg = iox2::Config::global_config().to_owned();
    cfg.global().set_root_path(iox2::bb::Path::create(root_dir.c_str()).value());
    auto node = iox2::NodeBuilder().config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();

    char ready_byte = 0;
    ASSERT_EQ(::read(pipe_fds[0], &ready_byte, 1), 1);
    ::close(pipe_fds[0]);
    ASSERT_EQ(ready_byte, 'R');

    const vbi::ServiceDescriptor ball_desc = ball_descriptor();
    const vbi::ServiceDescriptor img_desc = image_descriptor();

    vbi::PubSubOptions opts;
    opts.subscriber_max_buffer_size = 16U;

    auto ball_svc = vbi::open_or_create_pub_sub(node, prefix + "/ball", ball_desc, opts).value();
    auto img_svc =
        vbi::open_or_create_pub_sub(node, prefix + "/stereo_rgb", img_desc, opts).value();

    EXPECT_EQ(std::string(ball_svc.name().to_string().unchecked_access().c_str()),
              prefix + "/ball");
    EXPECT_EQ(std::string(img_svc.name().to_string().unchecked_access().c_str()),
              prefix + "/stereo_rgb");
    EXPECT_EQ(vbi::read_descriptor(ball_svc.attributes()), ball_desc);
    EXPECT_EQ(vbi::read_descriptor(img_svc.attributes()), img_desc);

    auto ball_pub = ball_svc.publisher_builder()
                        .initial_max_slice_len(sizeof(BallPod256))
                        .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                        .create()
                        .value();
    auto img_pub = img_svc.publisher_builder()
                       .initial_max_slice_len(kStereoImageBytes)
                       .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                       .create()
                       .value();

    const uint64_t source_hash = vbi::fnv1a_64("ipc_two_process_pub");
    for (uint64_t seq = 1U; seq <= kSampleCount; ++seq) {
        const uint64_t sensor_ts = vbi::now_boottime_ns();

        {
            auto sample = vbi::loan_pod_uninit<BallPod256>(ball_pub).value();
            auto* pod = vbi::pod_ptr_mut<BallPod256>(sample);
            ASSERT_NE(pod, nullptr);
            new (pod) BallPod256{};
            pod->frame_id = seq;
            pod->xyz[0] = static_cast<double>(seq);
            pod->xyz[1] = -static_cast<double>(seq);
            pod->xyz[2] = 2.5;

            auto& hdr = sample.user_header_mut();
            hdr.seq = seq;
            hdr.sensor_ts_ns = sensor_ts;
            hdr.pub_ts_ns = vbi::now_boottime_ns();
            hdr.trace_id = seq * 10U;
            hdr.source_hash = source_hash;
            ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
        }

        {
            auto sample = img_pub.loan_slice_uninit(kStereoImageBytes).value();
            auto payload = sample.payload_mut();
            ASSERT_EQ(payload.number_of_bytes(), kStereoImageBytes);
            for (uint64_t idx = 0U; idx < kStereoImageBytes; idx += 4093U) {
                payload[idx] = image_pattern(seq, idx);
            }
            payload[kStereoImageBytes - 1U] = image_pattern(seq, kStereoImageBytes - 1U);

            auto& hdr = sample.user_header_mut();
            hdr.seq = seq;
            hdr.sensor_ts_ns = sensor_ts;
            hdr.pub_ts_ns = vbi::now_boottime_ns();
            hdr.trace_id = seq * 10U + 1U;
            hdr.source_hash = source_hash;
            hdr.payload_bytes = static_cast<uint32_t>(kStereoImageBytes);
            ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
        }
    }

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
}

} // namespace
