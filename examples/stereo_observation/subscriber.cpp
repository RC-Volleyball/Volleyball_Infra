#include <cstdio>

#include "types.hpp"

int main(int argc, char** argv) {
    using namespace vbi::stereo_demo;
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);

    const CliOptions opts = parse_cli(argc, argv);
    auto node = make_node(opts);

    vbi::PubSubOptions sub_opts;
    sub_opts.subscriber_max_buffer_size = 8U;

    auto ball_svc =
        vbi::open_or_create_pub_sub(node, opts.prefix + "/ball_obs", ball_descriptor(), sub_opts)
            .value();
    auto img_svc =
        vbi::open_or_create_pub_sub(node, opts.prefix + "/stereo_rgb", image_descriptor(), sub_opts)
            .value();

    const auto ball_desc = vbi::read_descriptor(ball_svc.attributes());
    const auto img_desc = vbi::read_descriptor(img_svc.attributes());
    std::printf("[sub] ball schema=%s (%s), stereo schema=%s (%s)\n", ball_desc.schema.c_str(),
                ball_desc.encoding.c_str(), img_desc.schema.c_str(), img_desc.encoding.c_str());

    auto ball_sub = ball_svc.subscriber_builder().create().value();
    auto img_sub = img_svc.subscriber_builder().create().value();

    uint64_t ball_rx = 0U;
    uint64_t img_rx = 0U;
    const uint64_t deadline_ns = vbi::now_boottime_ns() + opts.timeout_ms * 1000000ULL;
    const auto poll_wait = iox2::bb::Duration::from_millis(2);

    while (opts.count == 0U || ball_rx < opts.count || img_rx < opts.count) {
        while (auto maybe = ball_sub.receive().value()) {
            const auto& hdr = maybe->user_header();
            const auto* obs = vbi::as_pod<BallObservation>(*maybe);
            if (!vbi::valid_header(hdr) || obs == nullptr) {
                std::fprintf(stderr, "Invalid BallObservation sample\n");
                return 1;
            }
            const uint64_t now_ns = vbi::now_boottime_ns();
            const uint64_t lat_ns = (now_ns >= hdr.pub_ts_ns) ? (now_ns - hdr.pub_ts_ns) : 0U;
            std::printf("[sub] ball seq=%llu frame=%llu pos=(%.2f,%.2f,%.2f) lat_us=%.1f\n",
                        static_cast<unsigned long long>(hdr.seq),
                        static_cast<unsigned long long>(obs->frame_id), obs->position_m[0],
                        obs->position_m[1], obs->position_m[2],
                        static_cast<double>(lat_ns) / 1000.0);
            ++ball_rx;
        }

        while (auto maybe = img_sub.receive().value()) {
            const auto& hdr = maybe->user_header();
            const auto payload = maybe->payload();
            if (!vbi::valid_header(hdr) || payload.number_of_bytes() != kStereoImageBytes) {
                std::fprintf(stderr, "Invalid stereo image size or header\n");
                return 1;
            }
            if (payload[0] != pattern_byte(hdr.seq, 0U) ||
                payload[kStereoImageBytes / 2U] != pattern_byte(hdr.seq, kStereoImageBytes / 2U) ||
                payload[kStereoImageBytes - 1U] != pattern_byte(hdr.seq, kStereoImageBytes - 1U)) {
                std::fprintf(stderr, "Corrupted stereo image pixel pattern at seq=%llu\n",
                             static_cast<unsigned long long>(hdr.seq));
                return 1;
            }
            const uint64_t now_ns = vbi::now_boottime_ns();
            const uint64_t lat_ns = (now_ns >= hdr.pub_ts_ns) ? (now_ns - hdr.pub_ts_ns) : 0U;
            std::printf("[sub] stereo seq=%llu bytes=%llu lat_us=%.1f\n",
                        static_cast<unsigned long long>(hdr.seq),
                        static_cast<unsigned long long>(payload.number_of_bytes()),
                        static_cast<double>(lat_ns) / 1000.0);
            ++img_rx;
        }

        if (opts.count > 0U && vbi::now_boottime_ns() > deadline_ns) {
            std::fprintf(stderr, "Timeout waiting for samples (ball=%llu img=%llu)\n",
                         static_cast<unsigned long long>(ball_rx),
                         static_cast<unsigned long long>(img_rx));
            return 1;
        }
        if (!node.wait(poll_wait).has_value()) {
            break;
        }
    }

    return 0;
}
