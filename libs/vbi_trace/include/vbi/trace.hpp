#pragma once

#include <cstddef>
#include <cstdint>
#include <string_view>

#include "vbi/meta.hpp"

#ifndef VBI_TRACING_ENABLED
#define VBI_TRACING_ENABLED 0
#endif

namespace vbi::trace {

inline constexpr std::size_t kDefaultRingCapacity = 16384U;
inline constexpr std::size_t kMaxRingCapacity = 65536U;

/// Configuration options for vbi::trace initialization.
struct TraceOptions {
    bool in_process{false};
    std::size_t ring_capacity{kDefaultRingCapacity};
};

/// Bounded ring-buffer and export diagnostics.
struct TraceStats {
    uint64_t recorded{0U};
    uint64_t exported{0U};
    uint64_t dropped_capacity{0U};
    uint64_t dropped_contention{0U};
};

#if VBI_TRACING_ENABLED

/// Initialize Perfetto tracing backend and bounded ring buffer.
bool init(TraceOptions options = {}) noexcept;

/// Stop active in-process session (if any) and release ring-buffer state.
void shutdown() noexcept;

/// Drain up to max_items queued trace events to Perfetto TrackEvent.
std::size_t export_pending(std::size_t max_items = 4096U) noexcept;

/// Read cumulative non-blocking trace ring statistics.
TraceStats statistics() noexcept;

/// Return true if vbi::trace is initialized (VBI_ENABLE_TRACING=ON).
bool enabled() noexcept;

/// Return true if a Perfetto tracing session is currently active.
bool session_active() noexcept;

/// Wait up to timeout_ms for a Perfetto tracing session to become active.
bool wait_for_session(uint32_t timeout_ms) noexcept;

/// Record a non-blocking publish trace instant linked by hdr.trace_id.
void on_publish(std::string_view topic, const vbi::MsgHeader& hdr) noexcept;

/// Record a non-blocking receive trace instant linked by hdr.trace_id.
void on_receive(std::string_view topic, const vbi::MsgHeader& hdr) noexcept;

/// RAII scope guard recording slice begin/end timestamps into the bounded ring buffer.
class Scope {
  public:
    Scope(std::string_view category, std::string_view name, uint64_t flow_id = 0U) noexcept;
    ~Scope() noexcept;

    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
    Scope(Scope&&) = delete;
    Scope& operator=(Scope&&) = delete;

  private:
    uint64_t epoch_{0U};
    uint8_t category_id_{0U};
    uint8_t custom_cat_len_{0U};
    bool active_{false};
    char custom_cat_[32]{};
};

#else

constexpr bool init(TraceOptions = {}) noexcept { return true; }

inline void shutdown() noexcept {}

constexpr std::size_t export_pending(std::size_t = 4096U) noexcept { return 0U; }

constexpr TraceStats statistics() noexcept { return TraceStats{}; }

constexpr bool enabled() noexcept { return false; }

constexpr bool session_active() noexcept { return false; }

constexpr bool wait_for_session(uint32_t) noexcept { return false; }

inline void on_publish(std::string_view, const vbi::MsgHeader&) noexcept {}

inline void on_receive(std::string_view, const vbi::MsgHeader&) noexcept {}

class Scope {
  public:
    constexpr Scope(std::string_view, std::string_view, uint64_t = 0U) noexcept {}
    ~Scope() = default;

    Scope(const Scope&) = delete;
    Scope& operator=(const Scope&) = delete;
    Scope(Scope&&) = delete;
    Scope& operator=(Scope&&) = delete;
};

#endif

} // namespace vbi::trace

#define VBI_TRACE_CONCAT_IMPL(a, b) a##b
#define VBI_TRACE_CONCAT(a, b) VBI_TRACE_CONCAT_IMPL(a, b)

#if VBI_TRACING_ENABLED
#define VBI_TRACE_SCOPE(category, name, flow_id)                                                   \
    ::vbi::trace::Scope VBI_TRACE_CONCAT(_vbi_trace_scope_, __LINE__)(category, name, flow_id)
#else
#define VBI_TRACE_SCOPE(category, name, flow_id)                                                   \
    do {                                                                                           \
        if constexpr (false) {                                                                     \
            static_cast<void>(category);                                                           \
            static_cast<void>(name);                                                               \
            static_cast<void>(flow_id);                                                            \
        }                                                                                          \
    } while (false)
#endif
