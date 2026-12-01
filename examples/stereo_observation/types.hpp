#pragma once

#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"

namespace vbi::stereo_demo {

inline constexpr uint32_t kImageWidth = 1280U;
inline constexpr uint32_t kImageHeight = 720U;
inline constexpr uint32_t kImageChannels = 3U;
inline constexpr uint64_t kStereoImageBytes =
    static_cast<uint64_t>(kImageWidth) * kImageHeight * kImageChannels;

/// 256-byte POD ball state observation transferred zero-copy via Slice<uint8_t>.
struct alignas(8) BallObservation {
    uint64_t frame_id{0U};
    uint64_t capture_ts_ns{0U};
    double position_m[3]{0.0, 0.0, 0.0};
    double velocity_mps[3]{0.0, 0.0, 0.0};
    float confidence{0.0F};
    uint32_t track_id{0U};
    uint32_t camera_mask{0U};
    uint32_t state_flags{0U};
    double covariance_diag[6]{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    uint8_t reserved[128]{};
};

static_assert(sizeof(BallObservation) == 256U, "BallObservation must be 256 bytes");
static_assert(alignof(BallObservation) == 8U, "BallObservation must be 8-byte aligned");
static_assert(std::is_trivially_copyable<BallObservation>::value,
              "BallObservation must be trivially copyable");
static_assert(std::is_standard_layout<BallObservation>::value,
              "BallObservation must have standard layout");

inline auto ball_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{
        "pod",
        "vbi.demo.BallObservation.v1",
        "256b_v1",
    };
}

inline auto image_descriptor() -> ServiceDescriptor {
    return ServiceDescriptor{
        "rgb8",
        "vbi.demo.Image1280x720x3.v1",
        "1280x720x3_v1",
    };
}

inline constexpr uint8_t pattern_byte(uint64_t seq, uint64_t index) noexcept {
    return static_cast<uint8_t>((seq * 31U + index * 17U) & 0xFFU);
}

struct CliOptions {
    std::string prefix{"/vbi/demo"};
    uint64_t count{10U};
    uint64_t interval_ms{20U};
    uint64_t timeout_ms{5000U};
    std::optional<std::string> root_dir;
};

inline auto parse_cli(int argc, char** argv) -> CliOptions {
    CliOptions opts;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto next_val = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--prefix") {
            opts.prefix = next_val("--prefix");
        } else if (arg == "--count") {
            opts.count = std::strtoull(next_val("--count"), nullptr, 10);
        } else if (arg == "--interval-ms") {
            opts.interval_ms = std::strtoull(next_val("--interval-ms"), nullptr, 10);
        } else if (arg == "--timeout-ms") {
            opts.timeout_ms = std::strtoull(next_val("--timeout-ms"), nullptr, 10);
        } else if (arg == "--root-dir") {
            opts.root_dir = next_val("--root-dir");
        }
    }
    return opts;
}

inline auto make_node(const CliOptions& opts) -> iox2::Node<iox2::ServiceType::Ipc> {
    if (opts.root_dir.has_value()) {
        auto cfg = iox2::Config::global_config().to_owned();
        auto path = iox2::bb::Path::create(opts.root_dir->c_str()).value();
        cfg.global().set_root_path(path);
        return iox2::NodeBuilder().config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();
    }
    if (::access("/tmp", W_OK | X_OK) != 0) {
        const auto fallback = std::filesystem::temp_directory_path() / "vbi_iceoryx2";
        std::error_code ec;
        std::filesystem::create_directories(fallback, ec);
        auto cfg = iox2::Config::global_config().to_owned();
        auto path = iox2::bb::Path::create(fallback.c_str()).value();
        cfg.global().set_root_path(path);
        return iox2::NodeBuilder().config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();
    }
    return iox2::NodeBuilder().create<iox2::ServiceType::Ipc>().value();
}

} // namespace vbi::stereo_demo
