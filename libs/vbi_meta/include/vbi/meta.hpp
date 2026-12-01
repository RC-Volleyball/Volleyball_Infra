#pragma once

#include <cstddef>
#include <cstdint>
#include <ctime>
#include <string_view>
#include <type_traits>

namespace vbi {

inline constexpr uint32_t kMsgMagic = 0x56424932U; // "VBI2"
inline constexpr uint16_t kMsgVersion = 1U;
inline constexpr uint64_t kFnv1a64OffsetBasis = 14695981039346656037ULL;
inline constexpr uint64_t kFnv1a64Prime = 1099511628211ULL;

/// Fixed 64-byte out-of-band user header attached to every iceoryx2 sample.
struct alignas(8) MsgHeader {
    static constexpr const char* IOX2_TYPE_NAME = "vbi.MsgHeader.v1";

    uint32_t magic{kMsgMagic};
    uint16_t version{kMsgVersion};
    uint16_t flags{0U};
    uint64_t seq{0U};
    uint64_t sensor_ts_ns{0U};
    uint64_t pub_ts_ns{0U};
    uint64_t trace_id{0U};
    uint64_t source_hash{0U};
    uint32_t payload_bytes{0U};
    uint32_t reserved0{0U};
    uint64_t reserved1{0U};
};

static_assert(sizeof(MsgHeader) == 64U, "MsgHeader must be exactly 64 bytes");
static_assert(alignof(MsgHeader) == 8U, "MsgHeader must be 8-byte aligned");
static_assert(std::is_trivially_copyable<MsgHeader>::value, "MsgHeader must be trivially copyable");
static_assert(std::is_standard_layout<MsgHeader>::value, "MsgHeader must have standard layout");

/// Compute 64-bit FNV-1a hash over raw bytes.
constexpr uint64_t fnv1a_64(const uint8_t* data, std::size_t len) noexcept {
    uint64_t hash = kFnv1a64OffsetBasis;
    for (std::size_t i = 0; i < len; ++i) {
        hash ^= static_cast<uint64_t>(data[i]);
        hash *= kFnv1a64Prime;
    }
    return hash;
}

/// Compute 64-bit FNV-1a hash over a string view.
constexpr uint64_t fnv1a_64(std::string_view text) noexcept {
    uint64_t hash = kFnv1a64OffsetBasis;
    for (const char ch : text) {
        hash ^= static_cast<uint64_t>(static_cast<uint8_t>(ch));
        hash *= kFnv1a64Prime;
    }
    return hash;
}

/// Return current CLOCK_BOOTTIME timestamp in nanoseconds (MONOTONIC fallback).
inline uint64_t now_boottime_ns() noexcept {
    struct timespec ts{};
#ifdef CLOCK_BOOTTIME
    constexpr clockid_t kClock = CLOCK_BOOTTIME;
#else
    constexpr clockid_t kClock = CLOCK_MONOTONIC;
#endif
    if (::clock_gettime(kClock, &ts) != 0) {
        return 0U;
    }
    if (ts.tv_sec < 0 || ts.tv_nsec < 0) {
        return 0U;
    }
    return (static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL) + static_cast<uint64_t>(ts.tv_nsec);
}

/// Return current CLOCK_REALTIME timestamp in nanoseconds.
inline uint64_t now_realtime_ns() noexcept {
    struct timespec ts{};
    if (::clock_gettime(CLOCK_REALTIME, &ts) != 0) {
        return 0U;
    }
    if (ts.tv_sec < 0 || ts.tv_nsec < 0) {
        return 0U;
    }
    return (static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL) + static_cast<uint64_t>(ts.tv_nsec);
}

/// Estimate (CLOCK_REALTIME - CLOCK_BOOTTIME) offset in nanoseconds using bracketed sampling.
inline int64_t boottime_to_realtime_offset_ns() noexcept {
    const uint64_t bt0 = now_boottime_ns();
    const uint64_t rt = now_realtime_ns();
    const uint64_t bt1 = now_boottime_ns();
    if (rt == 0U || bt0 == 0U || bt1 < bt0) {
        return 0;
    }
    const uint64_t bt_mid = bt0 + ((bt1 - bt0) / 2ULL);
    if (rt >= bt_mid) {
        return static_cast<int64_t>(rt - bt_mid);
    }
    return -static_cast<int64_t>(bt_mid - rt);
}

inline constexpr uint64_t kUnixEpochThresholdNs = 1000000000000000000ULL;

/// Convert a CLOCK_BOOTTIME timestamp to CLOCK_REALTIME nanoseconds.
inline uint64_t boottime_to_realtime_ns(uint64_t bt_ns) noexcept {
    if (bt_ns == 0U || bt_ns >= kUnixEpochThresholdNs) {
        return bt_ns;
    }
    const int64_t offset = boottime_to_realtime_offset_ns();
    if (offset >= 0) {
        return bt_ns + static_cast<uint64_t>(offset);
    }
    const uint64_t neg = static_cast<uint64_t>(-offset);
    return (bt_ns > neg) ? (bt_ns - neg) : 0U;
}

/// Convert a CLOCK_REALTIME timestamp to CLOCK_BOOTTIME nanoseconds.
inline uint64_t realtime_to_boottime_ns(uint64_t rt_ns) noexcept {
    if (rt_ns == 0U || rt_ns < kUnixEpochThresholdNs) {
        return rt_ns;
    }
    const int64_t offset = boottime_to_realtime_offset_ns();
    if (offset >= 0) {
        const uint64_t off_u = static_cast<uint64_t>(offset);
        return (rt_ns > off_u) ? (rt_ns - off_u) : 0U;
    }
    return rt_ns + static_cast<uint64_t>(-offset);
}

/// Check whether a MsgHeader carries the expected magic and protocol version.
constexpr bool valid_header(const MsgHeader& hdr) noexcept {
    return hdr.magic == kMsgMagic && hdr.version == kMsgVersion;
}

constexpr bool operator==(const MsgHeader& lhs, const MsgHeader& rhs) noexcept {
    return lhs.magic == rhs.magic && lhs.version == rhs.version && lhs.flags == rhs.flags &&
           lhs.seq == rhs.seq && lhs.sensor_ts_ns == rhs.sensor_ts_ns &&
           lhs.pub_ts_ns == rhs.pub_ts_ns && lhs.trace_id == rhs.trace_id &&
           lhs.source_hash == rhs.source_hash && lhs.payload_bytes == rhs.payload_bytes &&
           lhs.reserved0 == rhs.reserved0 && lhs.reserved1 == rhs.reserved1;
}

constexpr bool operator!=(const MsgHeader& lhs, const MsgHeader& rhs) noexcept {
    return !(lhs == rhs);
}

} // namespace vbi
