#include <cstdio>
#include <utility>

#include "types.hpp"

int main(int argc, char** argv) {
    using namespace vbi::stereo_demo;
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);

    const CliOptions opts = parse_cli(argc, argv);
    auto node = make_node(opts);

    vbi::PubSubOptions pub_opts;
    pub_opts.subscriber_max_buffer_size = 8U;

    auto ball_svc =
        vbi::open_or_create_pub_sub(node, opts.prefix + "/ball_obs", ball_descriptor(), pub_opts)
            .value();
    auto img_svc =
        vbi::open_or_create_pub_sub(node, opts.prefix + "/stereo_rgb", image_descriptor(), pub_opts)
            .value();

    auto ball_pub = ball_svc.publisher_builder()
                        .initial_max_slice_len(sizeof(BallObservation))
                        .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                        .create()
                        .value();
    auto img_pub = img_svc.publisher_builder()
                       .initial_max_slice_len(kStereoImageBytes)
                       .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                       .create()
                       .value();

    const uint64_t source_hash = vbi::fnv1a_64("stereo_publisher");
    const auto interval = iox2::bb::Duration::from_millis(opts.interval_ms);

    uint64_t seq = 1U;
    while (opts.count == 0U || seq <= opts.count) {
        const uint64_t sensor_ts = vbi::now_boottime_ns();

        {
            auto sample = vbi::loan_pod_uninit<BallObservation>(ball_pub).value();
            auto* obs = vbi::pod_ptr_mut<BallObservation>(sample);
            if (obs == nullptr) {
                std::fprintf(stderr, "Failed to obtain aligned BallObservation slot\n");
                return 1;
            }
            new (obs) BallObservation{};
            obs->frame_id = seq;
            obs->capture_ts_ns = sensor_ts;
            obs->position_m[0] = 1.5 + 0.05 * static_cast<double>(seq);
            obs->position_m[1] = -0.3;
            obs->position_m[2] = 2.1;
            obs->velocity_mps[0] = 4.2;
            obs->confidence = 0.99F;
            obs->track_id = 7U;
            obs->camera_mask = 0x03U;

            auto& hdr = sample.user_header_mut();
            hdr.seq = seq;
            hdr.sensor_ts_ns = sensor_ts;
            hdr.pub_ts_ns = vbi::now_boottime_ns();
            hdr.trace_id = seq * 100U + 1U;
            hdr.source_hash = source_hash;
            iox2::send(iox2::assume_init(std::move(sample))).value();
        }

        {
            auto img_sample = img_pub.loan_slice_uninit(kStereoImageBytes).value();
            auto pixels = img_sample.payload_mut();
            pixels[0] = pattern_byte(seq, 0U);
            pixels[kStereoImageBytes / 2U] = pattern_byte(seq, kStereoImageBytes / 2U);
            pixels[kStereoImageBytes - 1U] = pattern_byte(seq, kStereoImageBytes - 1U);

            auto& hdr = img_sample.user_header_mut();
            hdr.seq = seq;
            hdr.sensor_ts_ns = sensor_ts;
            hdr.pub_ts_ns = vbi::now_boottime_ns();
            hdr.trace_id = seq * 100U + 2U;
            hdr.source_hash = source_hash;
            hdr.payload_bytes = static_cast<uint32_t>(kStereoImageBytes);
            iox2::send(iox2::assume_init(std::move(img_sample))).value();
        }

        std::printf("[pub] seq=%llu ball=%zuB stereo=%lluB\n", static_cast<unsigned long long>(seq),
                    sizeof(BallObservation), static_cast<unsigned long long>(kStereoImageBytes));
        ++seq;

        if ((opts.count == 0U || seq <= opts.count) && !node.wait(interval).has_value()) {
            break;
        }
    }

    return 0;
}
