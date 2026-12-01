#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>

#include "ipc_test_common.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"

using vbi::meta_test::ball_descriptor;
using vbi::meta_test::BallPod256;
using vbi::meta_test::image_descriptor;
using vbi::meta_test::image_pattern;
using vbi::meta_test::kStereoImageBytes;

int main(int argc, char** argv) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);

    std::string root_dir;
    std::string prefix = "/vbi/ipc_test";
    uint64_t count = 4U;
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
        } else if (arg == "--prefix") {
            const char* v = next_val("--prefix");
            if (v == nullptr)
                return 2;
            prefix = v;
        } else if (arg == "--count") {
            const char* v = next_val("--count");
            if (v == nullptr)
                return 2;
            count = std::strtoull(v, nullptr, 10);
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

    const vbi::ServiceDescriptor ball_desc = ball_descriptor();
    const vbi::ServiceDescriptor img_desc = image_descriptor();

    vbi::PubSubOptions opts;
    opts.subscriber_max_buffer_size = 16U;

    auto ball_svc = vbi::open_or_create_pub_sub(node, prefix + "/ball", ball_desc, opts).value();
    auto img_svc =
        vbi::open_or_create_pub_sub(node, prefix + "/stereo_rgb", img_desc, opts).value();

    if (vbi::read_descriptor(ball_svc.attributes()) != ball_desc ||
        vbi::read_descriptor(img_svc.attributes()) != img_desc) {
        std::fprintf(stderr, "Descriptor mismatch in peer subscriber\n");
        return 3;
    }

    const vbi::ServiceDescriptor wrong_desc{"cdr", "vbi.ipc.BallPod256.v1", "ball_v1"};
    auto bad_open = vbi::open_or_create_pub_sub(node, prefix + "/ball", wrong_desc, opts);
    if (bad_open.has_value() ||
        bad_open.error() != iox2::PublishSubscribeOpenOrCreateError::OpenIncompatibleAttributes) {
        std::fprintf(stderr, "Expected OpenIncompatibleAttributes on mismatched descriptor\n");
        return 4;
    }

    auto ball_sub = ball_svc.subscriber_builder().create().value();
    auto img_sub = img_svc.subscriber_builder().create().value();

    if (ready_fd >= 0) {
        const char ready_byte = 'R';
        if (::write(ready_fd, &ready_byte, 1) != 1) {
            std::fprintf(stderr, "Failed to signal readiness to parent\n");
            return 5;
        }
        ::close(ready_fd);
    }

    uint64_t ball_rx = 0U;
    uint64_t img_rx = 0U;
    const uint64_t deadline_ns = vbi::now_boottime_ns() + 10000000000ULL;
    const auto sleep_dur = iox2::bb::Duration::from_millis(2);

    while (ball_rx < count || img_rx < count) {
        while (auto sample = ball_sub.receive().value()) {
            const auto& hdr = sample->user_header();
            const auto* pod = vbi::as_pod<BallPod256>(*sample);
            const uint64_t expected_seq = ball_rx + 1U;
            if (!vbi::valid_header(hdr) || pod == nullptr || hdr.seq != expected_seq ||
                hdr.payload_bytes != sizeof(BallPod256) || pod->frame_id != expected_seq) {
                std::fprintf(stderr, "Invalid ball sample at seq=%llu\n",
                             static_cast<unsigned long long>(expected_seq));
                return 6;
            }
            ++ball_rx;
        }

        while (auto sample = img_sub.receive().value()) {
            const auto& hdr = sample->user_header();
            const auto payload = sample->payload();
            const uint64_t expected_seq = img_rx + 1U;
            if (!vbi::valid_header(hdr) || hdr.seq != expected_seq ||
                hdr.payload_bytes != kStereoImageBytes ||
                payload.number_of_bytes() != kStereoImageBytes) {
                std::fprintf(stderr, "Invalid image header/size at seq=%llu\n",
                             static_cast<unsigned long long>(expected_seq));
                return 7;
            }
            for (uint64_t idx = 0U; idx < kStereoImageBytes; idx += 4093U) {
                if (payload[idx] != image_pattern(expected_seq, idx)) {
                    std::fprintf(stderr, "Corrupted image byte at seq=%llu idx=%llu\n",
                                 static_cast<unsigned long long>(expected_seq),
                                 static_cast<unsigned long long>(idx));
                    return 8;
                }
            }
            if (payload[kStereoImageBytes - 1U] !=
                image_pattern(expected_seq, kStereoImageBytes - 1U)) {
                std::fprintf(stderr, "Corrupted tail image byte at seq=%llu\n",
                             static_cast<unsigned long long>(expected_seq));
                return 8;
            }
            ++img_rx;
        }

        if (vbi::now_boottime_ns() > deadline_ns) {
            std::fprintf(stderr, "Peer subscriber timeout (ball=%llu img=%llu)\n",
                         static_cast<unsigned long long>(ball_rx),
                         static_cast<unsigned long long>(img_rx));
            return 9;
        }
        (void)node.wait(sleep_dur);
    }

    return 0;
}
