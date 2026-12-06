#pragma once

#include <unistd.h>

#include <charconv>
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

inline constexpr const char* kMetaSourceHash = "vbi.source_hash";
inline constexpr const char* kBagFormatMetaName = "vbi.bag.format";
inline constexpr const char* kMsgMetaAttachmentName = "vbi.msg_meta.v1";

inline std::string format_source_hash_hex(uint64_t hash) {
    static constexpr char kHex[] = "0123456789abcdef";
    std::string out(18U, '0');
    out[0] = '0';
    out[1] = 'x';
    for (int i = 0; i < 16; ++i) {
        const unsigned shift = static_cast<unsigned>((15 - i) * 4);
        out[static_cast<std::size_t>(2 + i)] = kHex[(hash >> shift) & 0xFU];
    }
    return out;
}

inline std::optional<uint64_t> parse_source_hash_hex(std::string_view s) {
    if (s.empty()) {
        return std::nullopt;
    }
    int base = 10;
    if (s.size() > 2U && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
        s.remove_prefix(2U);
        base = 16;
    }
    if (s.empty()) {
        return std::nullopt;
    }
    uint64_t val = 0U;
    const char* begin = s.data();
    const char* end = begin + s.size();
    auto [ptr, ec] = std::from_chars(begin, end, val, base);
    if (ec != std::errc{} || ptr != end) {
        return std::nullopt;
    }
    return val;
}

inline vbi::mcap::Metadata make_v2_bag_metadata() {
    vbi::mcap::Metadata m;
    m.name = kBagFormatMetaName;
    m.metadata["format_version"] = "2";
    m.metadata["publish_time_source"] = "pub_ts_ns";
    m.metadata["sensor_ts_attachment"] = kMsgMetaAttachmentName;
    m.metadata["source_hash_channel_metadata"] = kMetaSourceHash;
    return m;
}

inline int detect_bag_format_version(const vbi::mcap::Reader& reader) {
    for (const auto& m : reader.metadata()) {
        if (m.name == kBagFormatMetaName) {
            auto it = m.metadata.find("format_version");
            if (it != m.metadata.end() && it->second == "2") {
                return 2;
            }
        }
    }
    return 1;
}

inline bool is_v2_bag(const vbi::mcap::Reader& reader) {
    return detect_bag_format_version(reader) >= 2;
}

struct MsgMetaEntry {
    uint16_t channel_id{0U};
    uint16_t flags{0U};
    uint32_t sequence{0U};
    uint64_t log_time{0U};
    uint64_t sensor_ts_ns{0U};
    uint64_t trace_id{0U};
};

inline constexpr std::size_t kMsgMetaEntryBytes = 32U;

inline void encode_le16(uint8_t* dst, uint16_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
}

inline void encode_le32(uint8_t* dst, uint32_t v) noexcept {
    dst[0] = static_cast<uint8_t>(v & 0xFFU);
    dst[1] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
    dst[2] = static_cast<uint8_t>((v >> 16U) & 0xFFU);
    dst[3] = static_cast<uint8_t>((v >> 24U) & 0xFFU);
}

inline void encode_le64(uint8_t* dst, uint64_t v) noexcept {
    for (std::size_t i = 0U; i < 8U; ++i) {
        dst[i] = static_cast<uint8_t>((v >> (i * 8U)) & 0xFFU);
    }
}

inline uint16_t decode_le16(const uint8_t* src) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) |
                                 (static_cast<uint16_t>(src[1]) << 8U));
}

inline uint32_t decode_le32(const uint8_t* src) noexcept {
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8U) |
           (static_cast<uint32_t>(src[2]) << 16U) | (static_cast<uint32_t>(src[3]) << 24U);
}

inline uint64_t decode_le64(const uint8_t* src) noexcept {
    uint64_t v = 0U;
    for (std::size_t i = 0U; i < 8U; ++i) {
        v |= (static_cast<uint64_t>(src[i]) << (i * 8U));
    }
    return v;
}

inline std::vector<uint8_t> encode_msg_meta_v1(const std::vector<MsgMetaEntry>& entries) {
    std::vector<uint8_t> out(entries.size() * kMsgMetaEntryBytes);
    for (std::size_t i = 0U; i < entries.size(); ++i) {
        uint8_t* p = out.data() + i * kMsgMetaEntryBytes;
        const auto& e = entries[i];
        encode_le16(p + 0U, e.channel_id);
        encode_le16(p + 2U, e.flags);
        encode_le32(p + 4U, e.sequence);
        encode_le64(p + 8U, e.log_time);
        encode_le64(p + 16U, e.sensor_ts_ns);
        encode_le64(p + 24U, e.trace_id);
    }
    return out;
}

inline vbi::mcap::Attachment make_msg_meta_attachment(const std::vector<MsgMetaEntry>& entries) {
    vbi::mcap::Attachment att;
    att.name = kMsgMetaAttachmentName;
    att.media_type = "application/octet-stream";
    if (!entries.empty()) {
        att.create_time = entries.front().log_time;
        att.log_time = entries.back().log_time;
    }
    att.data = encode_msg_meta_v1(entries);
    return att;
}

class MsgMetaLookup {
  public:
    explicit MsgMetaLookup(const vbi::mcap::Reader& reader) {
        for (const auto& att : reader.attachments()) {
            if (att.name != kMsgMetaAttachmentName) {
                continue;
            }
            const std::size_t count = att.data.size() / kMsgMetaEntryBytes;
            entries_.reserve(entries_.size() + count);
            for (std::size_t i = 0U; i < count; ++i) {
                const uint8_t* p = att.data.data() + i * kMsgMetaEntryBytes;
                MsgMetaEntry e;
                e.channel_id = decode_le16(p + 0U);
                e.flags = decode_le16(p + 2U);
                e.sequence = decode_le32(p + 4U);
                e.log_time = decode_le64(p + 8U);
                e.sensor_ts_ns = decode_le64(p + 16U);
                e.trace_id = decode_le64(p + 24U);
                entries_.push_back(e);
            }
        }
    }

    void reset_cursor() noexcept { cursor_ = 0U; }

    [[nodiscard]] std::optional<MsgMetaEntry> find(const vbi::mcap::Message& msg) noexcept {
        if (entries_.empty()) {
            return std::nullopt;
        }
        auto matches = [&](const MsgMetaEntry& e) noexcept {
            return e.channel_id == msg.channel_id && e.sequence == msg.sequence &&
                   e.log_time == msg.log_time;
        };
        const std::size_t n = entries_.size();
        for (std::size_t off = 0U; off < n; ++off) {
            const std::size_t idx = (cursor_ + off) % n;
            if (matches(entries_[idx])) {
                cursor_ = (idx + 1U) % n;
                return entries_[idx];
            }
        }
        return std::nullopt;
    }

  private:
    std::vector<MsgMetaEntry> entries_;
    std::size_t cursor_{0U};
};

} // namespace vbi::bag
