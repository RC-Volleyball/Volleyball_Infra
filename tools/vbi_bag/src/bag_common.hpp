#pragma once

#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "vbi/iox2_meta.hpp"
#include "vbi/mcap.hpp"
#include "vbi/meta.hpp"

namespace vbi::bag {

/// 12-byte POD header optionally prepended to raw image payloads.
struct StereoImageHeader {
    uint32_t width{0U};
    uint32_t height{0U};
    uint32_t channels{0U};
};

static_assert(sizeof(StereoImageHeader) == 12U, "StereoImageHeader must be 12 bytes");
static_assert(std::is_trivially_copyable<StereoImageHeader>::value,
              "StereoImageHeader must be trivially copyable");

/// Exact ABI match for vbi::control::BallObservation3D (152 bytes, align 8).
struct alignas(8) BallObservation3D {
    uint64_t stamp_ns{0U};
    uint64_t frame_idx{0U};
    uint8_t valid{0U};
    uint8_t fallback{0U};
    uint8_t reserved0[6]{};
    double pos[3]{0.0, 0.0, 0.0};
    double cov[9]{};
    double vel_hint[3]{0.0, 0.0, 0.0};
    double confidence{0.0};
};

static_assert(sizeof(BallObservation3D) == 152U, "BallObservation3D must be 152 bytes");
static_assert(alignof(BallObservation3D) == 8U, "BallObservation3D must be 8-byte aligned");
static_assert(std::is_trivially_copyable<BallObservation3D>::value,
              "BallObservation3D must be trivially copyable");

/// Exact ABI match for volleyball.BallObservation256 / vbi.demo.BallObservation.v1 (256 bytes).
struct alignas(8) BallObservation256 {
    uint64_t frame_id{0U};
    uint64_t capture_ts_ns{0U};
    double position_m[3]{0.0, 0.0, 0.0};
    double velocity_mps[3]{0.0, 0.0, 0.0};
    float confidence{0.0F};
    uint32_t track_id{0U};
    uint32_t camera_mask{0U};
    uint32_t state_flags{0U};
    double covariance_diag[6]{};
    uint8_t reserved[128]{};
};

static_assert(sizeof(BallObservation256) == 256U, "BallObservation256 must be 256 bytes");
static_assert(alignof(BallObservation256) == 8U, "BallObservation256 must be 8-byte aligned");
static_assert(std::is_trivially_copyable<BallObservation256>::value,
              "BallObservation256 must be trivially copyable");

/// Create an iceoryx2 IPC node configured with an optional isolated --root-path.
inline auto make_iox2_node(const std::optional<std::string>& root_path,
                           iox2::SignalHandlingMode sig_mode = iox2::SignalHandlingMode::Disabled)
    -> std::optional<iox2::Node<iox2::ServiceType::Ipc>> {
    auto builder = iox2::NodeBuilder().signal_handling_mode(sig_mode);

    std::string resolved_root;
    if (root_path.has_value() && !root_path->empty()) {
        resolved_root = *root_path;
    } else if (::access("/tmp", W_OK | X_OK) != 0) {
        const auto fallback = std::filesystem::temp_directory_path() / "vbi_iceoryx2";
        std::error_code ec;
        std::filesystem::create_directories(fallback, ec);
        resolved_root = fallback.string();
    }

    if (!resolved_root.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(resolved_root, ec);
        auto cfg = iox2::Config::global_config().to_owned();
        auto path = iox2::bb::Path::create(resolved_root.c_str());
        if (!path.has_value()) {
            return std::nullopt;
        }
        cfg.global().set_root_path(*path);
        std::move(builder).config(std::move(cfg));
    }

    auto maybe_node = std::move(builder).create<iox2::ServiceType::Ipc>();
    if (!maybe_node.has_value()) {
        return std::nullopt;
    }
    return std::move(*maybe_node);
}

/// Sanitize a topic name like "/vbi/ball_obs" into a safe filename stem like "vbi_ball_obs".
inline std::string sanitize_topic_filename(std::string_view topic) {
    std::string out;
    out.reserve(topic.size());
    bool prev_underscore = true;
    for (const char ch : topic) {
        const bool ok = (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
                        (ch >= '0' && ch <= '9') || ch == '-' || ch == '.';
        if (ok) {
            out.push_back(ch);
            prev_underscore = false;
        } else if (!prev_underscore) {
            out.push_back('_');
            prev_underscore = true;
        }
    }
    while (!out.empty() && out.back() == '_') {
        out.pop_back();
    }
    return out.empty() ? std::string("topic") : out;
}

/// Derive split part path `<prefix>_<index>.mcap` from `--output`.
inline std::filesystem::path make_split_part_path(const std::filesystem::path& base,
                                                  std::size_t part_idx) {
    const std::string suffix = "_" + std::to_string(part_idx) + ".mcap";
    const std::string raw = base.string();
    std::error_code ec;
    const bool is_existing_dir = std::filesystem::is_directory(base, ec);
    const bool trailing_slash = !raw.empty() && raw.back() == '/';
    if (is_existing_dir || trailing_slash) {
        return base / ("part" + suffix);
    }
    if (base.extension() == ".mcap") {
        return std::filesystem::path(raw.substr(0U, raw.size() - 5U) + suffix);
    }
    return std::filesystem::path(raw + suffix);
}

inline std::string channel_schema_name(const vbi::mcap::Channel& ch,
                                       const vbi::mcap::Schema* schema) {
    auto it = ch.metadata.find(vbi::kAttrSchema);
    if (it != ch.metadata.end() && !it->second.empty()) {
        return it->second;
    }
    if (schema != nullptr && !schema->name.empty()) {
        return schema->name;
    }
    return {};
}

inline std::string channel_encoding(const vbi::mcap::Channel& ch, const vbi::mcap::Schema* schema) {
    auto it = ch.metadata.find(vbi::kAttrEncoding);
    if (it != ch.metadata.end() && !it->second.empty()) {
        return it->second;
    }
    if (!ch.message_encoding.empty()) {
        return ch.message_encoding;
    }
    if (schema != nullptr && !schema->encoding.empty()) {
        return schema->encoding;
    }
    return "raw";
}

} // namespace vbi::bag
