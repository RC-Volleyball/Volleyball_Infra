#include "vbi/trace.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string_view>
#include <sys/syscall.h>
#include <thread>
#include <unistd.h>
#include <vector>

#include "perfetto.h"

PERFETTO_DEFINE_CATEGORIES(
    perfetto::Category("vbi.ipc").SetDescription("VBI IPC publish and receive events"),
    perfetto::Category("vbi.pipeline").SetDescription("VBI pipeline stage scopes"),
    perfetto::Category("vbi.control").SetDescription("VBI control loop and safety gate"),
    perfetto::Category("vbi.ros").SetDescription("VBI ROS 2 bridge hops"));

PERFETTO_TRACK_EVENT_STATIC_STORAGE();

namespace vbi::trace {
namespace {

enum class EntryKind : uint8_t {
    kSliceBegin = 0U,
    kSliceEnd = 1U,
    kPublish = 2U,
    kReceive = 3U,
};

enum class CategoryId : uint8_t {
    kIpc = 0U,
    kPipeline = 1U,
    kControl = 2U,
    kRos = 3U,
    kCustom = 255U,
};

struct Entry {
    EntryKind kind{EntryKind::kSliceBegin};
    CategoryId category_id{CategoryId::kPipeline};
    uint8_t custom_cat_len{0U};
    uint8_t name_len{0U};
    uint64_t epoch{0U};
    uint64_t timestamp_ns{0U};
    uint64_t tid{0U};
    uint64_t flow_id{0U};
    uint64_t seq{0U};
    uint64_t sensor_ts_ns{0U};
    uint64_t pub_ts_ns{0U};
    std::array<char, 32> custom_cat{};
    std::array<char, 96> name{};
};

struct State {
    explicit State(TraceOptions opts) : options(opts), entries(opts.ring_capacity) {}

    const TraceOptions options;
    std::vector<Entry> entries;
    std::atomic_flag queue_lock = ATOMIC_FLAG_INIT;
    std::mutex export_mutex;
    std::size_t head{0U};
    std::size_t tail{0U};
    std::size_t queued{0U};

    std::atomic<uint64_t> epoch{0U};
    std::atomic<uint64_t> recorded{0U};
    std::atomic<uint64_t> exported{0U};
    std::atomic<uint64_t> dropped_capacity{0U};
    std::atomic<uint64_t> dropped_contention{0U};

    std::unique_ptr<perfetto::TracingSession> in_process_session;
    std::atomic<bool> stopping{false};
    std::mutex session_wait_mutex;
    std::condition_variable session_wait_cv;
};

std::mutex g_lifecycle_mutex;
std::shared_ptr<State> g_owned_state;
std::atomic<State*> g_active_state{nullptr};
std::atomic<uint64_t> g_active_calls{0U};

std::mutex g_observer_mutex;
State* g_observer_state{nullptr};
std::atomic<uint64_t> g_next_epoch{1U};
std::atomic<uint64_t> g_current_epoch{0U};

bool g_track_event_registered{false};
uint32_t g_initialized_backends{0U};

class VbiSessionObserver final : public perfetto::TrackEventSessionObserver {
  public:
    void OnSetup(const perfetto::DataSourceBase::SetupArgs&) override {}

    void OnStart(const perfetto::DataSourceBase::StartArgs&) override {
        const uint64_t ep = g_next_epoch.fetch_add(1U, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lock(g_observer_mutex);
        g_current_epoch.store(ep, std::memory_order_release);
        if (g_observer_state != nullptr) {
            g_observer_state->epoch.store(ep, std::memory_order_release);
            std::lock_guard<std::mutex> wait_lock(g_observer_state->session_wait_mutex);
            g_observer_state->session_wait_cv.notify_all();
        }
    }

    void OnStop(const perfetto::DataSourceBase::StopArgs&) override {
        std::lock_guard<std::mutex> lock(g_observer_mutex);
        g_current_epoch.store(0U, std::memory_order_release);
        if (g_observer_state != nullptr) {
            g_observer_state->epoch.store(0U, std::memory_order_release);
        }
    }
};

VbiSessionObserver& session_observer() {
    static VbiSessionObserver observer;
    return observer;
}

class ActiveCallGuard {
  public:
    ActiveCallGuard() noexcept {
        g_active_calls.fetch_add(1U, std::memory_order_acq_rel);
        state_ = g_active_state.load(std::memory_order_acquire);
    }

    ~ActiveCallGuard() noexcept { g_active_calls.fetch_sub(1U, std::memory_order_release); }

    ActiveCallGuard(const ActiveCallGuard&) = delete;
    ActiveCallGuard& operator=(const ActiveCallGuard&) = delete;

    State* get() const noexcept { return state_; }

  private:
    State* state_{nullptr};
};

CategoryId resolve_category(std::string_view cat, char* custom_buf, uint8_t& custom_len) noexcept {
    if (cat == "vbi.ipc" || cat == "ipc") {
        custom_len = 0U;
        return CategoryId::kIpc;
    }
    if (cat == "vbi.pipeline" || cat == "pipeline") {
        custom_len = 0U;
        return CategoryId::kPipeline;
    }
    if (cat == "vbi.control" || cat == "control") {
        custom_len = 0U;
        return CategoryId::kControl;
    }
    if (cat == "vbi.ros" || cat == "ros") {
        custom_len = 0U;
        return CategoryId::kRos;
    }
    const std::size_t n = std::min<std::size_t>(cat.size(), 31U);
    if (n > 0U && custom_buf != nullptr) {
        std::memcpy(custom_buf, cat.data(), n);
    }
    custom_len = static_cast<uint8_t>(n);
    return CategoryId::kCustom;
}

uint64_t current_tid() noexcept { return static_cast<uint64_t>(::syscall(SYS_gettid)); }

bool enqueue_entry(State& state, Entry& entry) noexcept {
    const uint64_t ep = state.epoch.load(std::memory_order_acquire);
    if (ep == 0U) {
        return false;
    }
    entry.epoch = ep;
    entry.tid = current_tid();

    if (state.queue_lock.test_and_set(std::memory_order_acquire)) {
        state.dropped_contention.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    bool stored = false;
    if (state.queued == state.entries.size()) {
        state.dropped_capacity.fetch_add(1U, std::memory_order_relaxed);
    } else {
        entry.timestamp_ns = vbi::now_boottime_ns();
        state.entries[state.tail] = entry;
        state.tail = (state.tail + 1U) % state.entries.size();
        ++state.queued;
        state.recorded.fetch_add(1U, std::memory_order_relaxed);
        stored = true;
    }
    state.queue_lock.clear(std::memory_order_release);
    return stored;
}

void add_uint_arg(perfetto::EventContext& ctx, const char* key, uint64_t value) {
    auto* ann = ctx.event()->add_debug_annotations();
    ann->set_name(key);
    ann->set_uint_value(value);
}

void add_string_arg(perfetto::EventContext& ctx, const char* key, std::string_view value) {
    auto* ann = ctx.event()->add_debug_annotations();
    ann->set_name(key);
    ann->set_string_value(value.data(), value.size());
}

#define VBI_EMIT_BEGIN(cat_expr)                                                                   \
    TRACE_EVENT_BEGIN(cat_expr, perfetto::DynamicString(entry.name.data(), entry.name_len), track, \
                      ts, [&](perfetto::EventContext ctx) {                                        \
                          if (entry.flow_id != 0U) {                                               \
                              perfetto::Flow::Global(entry.flow_id)(ctx);                          \
                              add_uint_arg(ctx, "trace_id", entry.flow_id);                        \
                          }                                                                        \
                      })

#define VBI_EMIT_END(cat_expr) TRACE_EVENT_END(cat_expr, track, ts)

void write_entry_to_perfetto(const Entry& entry) {
    const auto track =
        perfetto::ThreadTrack::ForThread(static_cast<perfetto::base::PlatformThreadId>(entry.tid));
    const perfetto::TraceTimestamp ts{
        static_cast<uint32_t>(perfetto::protos::pbzero::BUILTIN_CLOCK_BOOTTIME),
        entry.timestamp_ns};

    if (entry.kind == EntryKind::kPublish || entry.kind == EntryKind::kReceive) {
        const std::string_view prefix = entry.kind == EntryKind::kPublish ? "publish:" : "receive:";
        std::array<char, 112> label{};
        std::memcpy(label.data(), prefix.data(), prefix.size());
        const std::size_t topic_len = std::min<std::size_t>(entry.name_len, 95U);
        if (topic_len > 0U) {
            std::memcpy(label.data() + prefix.size(), entry.name.data(), topic_len);
        }
        const std::size_t total_len = prefix.size() + topic_len;

        TRACE_EVENT_INSTANT("vbi.ipc", perfetto::DynamicString(label.data(), total_len), track, ts,
                            [&](perfetto::EventContext ctx) {
                                if (entry.flow_id != 0U) {
                                    perfetto::Flow::Global(entry.flow_id)(ctx);
                                    add_uint_arg(ctx, "trace_id", entry.flow_id);
                                }
                                add_string_arg(ctx, "topic",
                                               std::string_view(entry.name.data(), topic_len));
                                add_uint_arg(ctx, "seq", entry.seq);
                                add_uint_arg(ctx, "sensor_ts_ns", entry.sensor_ts_ns);
                                add_uint_arg(ctx, "pub_ts_ns", entry.pub_ts_ns);
                            });
        return;
    }

    if (entry.kind == EntryKind::kSliceBegin) {
        switch (entry.category_id) {
        case CategoryId::kIpc:
            VBI_EMIT_BEGIN("vbi.ipc");
            break;
        case CategoryId::kPipeline:
            VBI_EMIT_BEGIN("vbi.pipeline");
            break;
        case CategoryId::kControl:
            VBI_EMIT_BEGIN("vbi.control");
            break;
        case CategoryId::kRos:
            VBI_EMIT_BEGIN("vbi.ros");
            break;
        case CategoryId::kCustom: {
            const perfetto::DynamicCategory dyn_cat(
                std::string(entry.custom_cat.data(), entry.custom_cat_len));
            perfetto::TrackEvent::CallIfEnabled([&](uint32_t instances) {
                perfetto::TrackEvent::TraceForCategory(
                    instances, dyn_cat, perfetto::DynamicString(entry.name.data(), entry.name_len),
                    perfetto::protos::pbzero::TrackEvent::TYPE_SLICE_BEGIN, track, ts,
                    [&](perfetto::EventContext ctx) {
                        if (entry.flow_id != 0U) {
                            perfetto::Flow::Global(entry.flow_id)(ctx);
                            add_uint_arg(ctx, "trace_id", entry.flow_id);
                        }
                    });
            });
            break;
        }
        }
        return;
    }

    switch (entry.category_id) {
    case CategoryId::kIpc:
        VBI_EMIT_END("vbi.ipc");
        break;
    case CategoryId::kPipeline:
        VBI_EMIT_END("vbi.pipeline");
        break;
    case CategoryId::kControl:
        VBI_EMIT_END("vbi.control");
        break;
    case CategoryId::kRos:
        VBI_EMIT_END("vbi.ros");
        break;
    case CategoryId::kCustom: {
        const perfetto::DynamicCategory dyn_cat(
            std::string(entry.custom_cat.data(), entry.custom_cat_len));
        perfetto::TrackEvent::CallIfEnabled([&](uint32_t instances) {
            perfetto::TrackEvent::TraceForCategory(
                instances, dyn_cat, nullptr, perfetto::protos::pbzero::TrackEvent::TYPE_SLICE_END,
                track, ts);
        });
        break;
    }
    }
}

#undef VBI_EMIT_BEGIN
#undef VBI_EMIT_END

void shutdown_locked() noexcept {
    State* state = g_active_state.exchange(nullptr, std::memory_order_acq_rel);
    if (state != nullptr) {
        state->stopping.store(true, std::memory_order_release);
        {
            std::lock_guard<std::mutex> wait_lock(state->session_wait_mutex);
            state->session_wait_cv.notify_all();
        }
    }
    while (g_active_calls.load(std::memory_order_acquire) > 0U) {
        std::this_thread::yield();
    }
    if (state != nullptr) {
        {
            std::lock_guard<std::mutex> lock(g_observer_mutex);
            if (g_observer_state == state) {
                g_observer_state = nullptr;
            }
        }
        if (state->in_process_session) {
            perfetto::TrackEvent::Flush();
            state->in_process_session->FlushBlocking(1000U);
            state->in_process_session->StopBlocking();
            state->in_process_session.reset();
        }
        state->epoch.store(0U, std::memory_order_release);
    }
    g_owned_state.reset();
}

} // namespace

bool init(TraceOptions options) noexcept {
    if (options.ring_capacity == 0U || options.ring_capacity > kMaxRingCapacity) {
        return false;
    }

    std::lock_guard<std::mutex> lifecycle_lock(g_lifecycle_mutex);
    if (g_active_state.load(std::memory_order_relaxed) != nullptr) {
        shutdown_locked();
    }

    try {
        const uint32_t backend =
            options.in_process ? perfetto::kInProcessBackend : perfetto::kSystemBackend;
        if ((g_initialized_backends & backend) == 0U) {
            perfetto::TracingInitArgs args;
            args.backends = backend;
            args.track_event_buffer_exhausted_policy = perfetto::BufferExhaustedPolicy::kDrop;
            perfetto::Tracing::Initialize(args);
            g_initialized_backends |= backend;
        }

        if (!g_track_event_registered) {
            if (!perfetto::TrackEvent::Register()) {
                return false;
            }
            perfetto::TrackEvent::AddSessionObserver(&session_observer());
            g_track_event_registered = true;
        }

        auto state = std::make_shared<State>(options);
        {
            std::lock_guard<std::mutex> lock(g_observer_mutex);
            g_observer_state = state.get();
            state->epoch.store(g_current_epoch.load(std::memory_order_acquire),
                               std::memory_order_release);
        }

        if (options.in_process) {
            perfetto::TraceConfig cfg;
            cfg.add_buffers()->set_size_kb(4096U);
            auto* ds = cfg.add_data_sources()->mutable_config();
            ds->set_name("track_event");
            perfetto::protos::gen::TrackEventConfig te_cfg;
            te_cfg.add_enabled_categories("vbi.ipc");
            te_cfg.add_enabled_categories("vbi.pipeline");
            te_cfg.add_enabled_categories("vbi.control");
            te_cfg.add_enabled_categories("vbi.ros");
            ds->set_track_event_config_raw(te_cfg.SerializeAsString());

            state->in_process_session = perfetto::Tracing::NewTrace(perfetto::kInProcessBackend);
            state->in_process_session->Setup(cfg);
            state->in_process_session->StartBlocking();
        }

        g_owned_state = state;
        g_active_state.store(state.get(), std::memory_order_release);
        return true;
    } catch (...) {
        std::lock_guard<std::mutex> lock(g_observer_mutex);
        g_observer_state = nullptr;
        return false;
    }
}

void shutdown() noexcept {
    std::lock_guard<std::mutex> lifecycle_lock(g_lifecycle_mutex);
    shutdown_locked();
}

std::size_t export_pending(std::size_t max_items) noexcept {
    if (max_items == 0U) {
        return 0U;
    }
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return 0U;
    }

    std::unique_lock<std::mutex> export_lock(state->export_mutex, std::try_to_lock);
    if (!export_lock.owns_lock()) {
        return 0U;
    }

    std::size_t count = 0U;
    while (count < max_items) {
        if (state->queue_lock.test_and_set(std::memory_order_acquire)) {
            break;
        }
        if (state->queued == 0U) {
            state->queue_lock.clear(std::memory_order_release);
            break;
        }
        const Entry entry = state->entries[state->head];
        state->head = (state->head + 1U) % state->entries.size();
        --state->queued;
        state->queue_lock.clear(std::memory_order_release);

        const uint64_t current_ep = state->epoch.load(std::memory_order_acquire);
        if (current_ep == 0U || entry.epoch != current_ep || !perfetto::TrackEvent::IsEnabled()) {
            continue;
        }

        try {
            write_entry_to_perfetto(entry);
            state->exported.fetch_add(1U, std::memory_order_relaxed);
            ++count;
        } catch (...) {
            break;
        }
    }

    if (count > 0U) {
        perfetto::TrackEvent::Flush();
    }
    return count;
}

TraceStats statistics() noexcept {
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return TraceStats{};
    }
    return TraceStats{
        state->recorded.load(std::memory_order_relaxed),
        state->exported.load(std::memory_order_relaxed),
        state->dropped_capacity.load(std::memory_order_relaxed),
        state->dropped_contention.load(std::memory_order_relaxed),
    };
}

bool enabled() noexcept { return g_active_state.load(std::memory_order_acquire) != nullptr; }

bool session_active() noexcept {
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return false;
    }
    return state->epoch.load(std::memory_order_acquire) != 0U;
}

bool wait_for_session(uint32_t timeout_ms) noexcept {
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return false;
    }
    if (state->epoch.load(std::memory_order_acquire) != 0U) {
        return true;
    }
    std::unique_lock<std::mutex> lock(state->session_wait_mutex);
    state->session_wait_cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), [state] {
        return state->stopping.load(std::memory_order_acquire) ||
               state->epoch.load(std::memory_order_acquire) != 0U;
    });
    return !state->stopping.load(std::memory_order_acquire) &&
           state->epoch.load(std::memory_order_acquire) != 0U;
}

void on_publish(std::string_view topic, const vbi::MsgHeader& hdr) noexcept {
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return;
    }
    Entry entry;
    entry.kind = EntryKind::kPublish;
    entry.category_id = CategoryId::kIpc;
    entry.flow_id = hdr.trace_id;
    entry.seq = hdr.seq;
    entry.sensor_ts_ns = hdr.sensor_ts_ns;
    entry.pub_ts_ns = hdr.pub_ts_ns;
    const std::size_t n = std::min<std::size_t>(topic.size(), 95U);
    if (n > 0U) {
        std::memcpy(entry.name.data(), topic.data(), n);
    }
    entry.name_len = static_cast<uint8_t>(n);
    static_cast<void>(enqueue_entry(*state, entry));
}

void on_receive(std::string_view topic, const vbi::MsgHeader& hdr) noexcept {
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return;
    }
    Entry entry;
    entry.kind = EntryKind::kReceive;
    entry.category_id = CategoryId::kIpc;
    entry.flow_id = hdr.trace_id;
    entry.seq = hdr.seq;
    entry.sensor_ts_ns = hdr.sensor_ts_ns;
    entry.pub_ts_ns = hdr.pub_ts_ns;
    const std::size_t n = std::min<std::size_t>(topic.size(), 95U);
    if (n > 0U) {
        std::memcpy(entry.name.data(), topic.data(), n);
    }
    entry.name_len = static_cast<uint8_t>(n);
    static_cast<void>(enqueue_entry(*state, entry));
}

Scope::Scope(std::string_view category, std::string_view name, uint64_t flow_id) noexcept {
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return;
    }
    Entry entry;
    entry.kind = EntryKind::kSliceBegin;
    entry.category_id = resolve_category(category, custom_cat_, custom_cat_len_);
    entry.custom_cat_len = custom_cat_len_;
    if (entry.custom_cat_len > 0U) {
        std::memcpy(entry.custom_cat.data(), custom_cat_, entry.custom_cat_len);
    }
    entry.flow_id = flow_id;
    const std::size_t n = std::min<std::size_t>(name.size(), 95U);
    if (n > 0U) {
        std::memcpy(entry.name.data(), name.data(), n);
    }
    entry.name_len = static_cast<uint8_t>(n);

    if (enqueue_entry(*state, entry)) {
        epoch_ = entry.epoch;
        category_id_ = static_cast<uint8_t>(entry.category_id);
        active_ = true;
    }
}

Scope::~Scope() noexcept {
    if (!active_) {
        return;
    }
    ActiveCallGuard guard;
    State* state = guard.get();
    if (state == nullptr) {
        return;
    }
    if (state->epoch.load(std::memory_order_acquire) != epoch_) {
        return;
    }
    Entry entry;
    entry.kind = EntryKind::kSliceEnd;
    entry.category_id = static_cast<CategoryId>(category_id_);
    entry.custom_cat_len = custom_cat_len_;
    if (entry.custom_cat_len > 0U) {
        std::memcpy(entry.custom_cat.data(), custom_cat_, entry.custom_cat_len);
    }
    static_cast<void>(enqueue_entry(*state, entry));
}

} // namespace vbi::trace
