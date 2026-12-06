#include "bag_record.hpp"

#include <fcntl.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <set>
#include <thread>
#include <tuple>
#include <unordered_map>

#include "bag_common.hpp"
#include "vbi/ros_messages.hpp"

namespace vbi::bag {
namespace {

volatile std::sig_atomic_t g_stop_requested = 0;
volatile std::sig_atomic_t g_usr1_requested = 0;
volatile std::sig_atomic_t g_wake_fd = -1;

extern "C" void bag_signal_handler(int sig) {
    if (sig == SIGUSR1) {
        g_usr1_requested = 1;
    } else {
        g_stop_requested = 1;
    }
    const int fd = g_wake_fd;
    if (fd >= 0) {
        const char byte = (sig == SIGUSR1) ? 'U' : 'S';
        const ssize_t rc = ::write(fd, &byte, 1);
        (void)rc;
    }
}

class SignalScope {
  public:
    SignalScope() {
        g_stop_requested = 0;
        g_usr1_requested = 0;
        if (::pipe(pipe_fds_) == 0) {
            for (int fd : pipe_fds_) {
                const int flags = ::fcntl(fd, F_GETFL, 0);
                if (flags >= 0) {
                    (void)::fcntl(fd, F_SETFL, flags | O_NONBLOCK);
                }
                const int fd_flags = ::fcntl(fd, F_GETFD, 0);
                if (fd_flags >= 0) {
                    (void)::fcntl(fd, F_SETFD, fd_flags | FD_CLOEXEC);
                }
            }
            g_wake_fd = pipe_fds_[1];
        }

        struct sigaction sa{};
        sa.sa_handler = bag_signal_handler;
        sigemptyset(&sa.sa_mask);
        sa.sa_flags = SA_RESTART;
        (void)::sigaction(SIGINT, &sa, &old_int_);
        (void)::sigaction(SIGTERM, &sa, &old_term_);
        (void)::sigaction(SIGUSR1, &sa, &old_usr1_);
    }

    ~SignalScope() {
        (void)::sigaction(SIGINT, &old_int_, nullptr);
        (void)::sigaction(SIGTERM, &old_term_, nullptr);
        (void)::sigaction(SIGUSR1, &old_usr1_, nullptr);
        g_wake_fd = -1;
        for (int fd : pipe_fds_) {
            if (fd >= 0) {
                ::close(fd);
            }
        }
    }

    void wait_ms(int timeout_ms) const {
        if (pipe_fds_[0] < 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(timeout_ms));
            return;
        }
        struct pollfd pfd{};
        pfd.fd = pipe_fds_[0];
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, timeout_ms);
        if (rc > 0 && (pfd.revents & POLLIN) != 0) {
            char buf[64];
            while (::read(pipe_fds_[0], buf, sizeof(buf)) > 0) {
            }
        }
    }

  private:
    int pipe_fds_[2]{-1, -1};
    struct sigaction old_int_{};
    struct sigaction old_term_{};
    struct sigaction old_usr1_{};
};

struct TopicSnapshot {
    std::size_t topic_idx{0U};
    std::string topic;
    vbi::ServiceDescriptor desc;
};

struct SourceSeqState {
    bool has_last_seq{false};
    uint64_t last_seq{0U};
    uint64_t gaps{0U};
    uint64_t resets{0U};
    uint64_t duplicates{0U};
    uint64_t rx_count{0U};
};

struct TopicSubscription {
    std::string topic;
    bool required{true};
    std::string fallback_schema;
    std::string fallback_encoding;
    bool is_trigger{false};

    vbi::ServiceDescriptor desc;
    std::shared_ptr<const TopicSnapshot> snapshot;
    std::optional<vbi::RawService<iox2::ServiceType::Ipc>> service;
    std::optional<vbi::RawSubscriber<iox2::ServiceType::Ipc>> subscriber;
    bool subscribed{false};

    uint64_t rx_count{0U};
    std::unordered_map<uint64_t, SourceSeqState> source_seq_states;

    [[nodiscard]] uint64_t total_seq_gaps() const noexcept {
        uint64_t total = 0U;
        for (const auto& kv : source_seq_states) {
            total += kv.second.gaps;
        }
        return total;
    }
};

struct RecordedSample {
    std::shared_ptr<const TopicSnapshot> topic;
    uint32_t sequence{0U};
    uint64_t log_time{0U};
    uint64_t publish_time{0U};
    uint64_t sensor_ts_ns{0U};
    uint64_t trace_id{0U};
    uint64_t source_hash{0U};
    uint16_t flags{0U};
    std::vector<uint8_t> data;
};

std::vector<uint8_t> load_schema_bytes(const std::optional<std::string>& schema_dir,
                                       const std::string& schema_name, std::string& out_encoding) {
    if (!schema_dir.has_value() || schema_dir->empty() || schema_name.empty()) {
        return {};
    }
    const std::filesystem::path dir(*schema_dir);
    std::string underscore_name = schema_name;
    std::replace(underscore_name.begin(), underscore_name.end(), '/', '_');

    const std::filesystem::path candidates[] = {
        dir / (schema_name + ".msg"),
        dir / (schema_name + ".schema"),
        dir / schema_name,
        dir / (underscore_name + ".msg"),
    };
    for (const auto& candidate : candidates) {
        std::error_code ec;
        if (!std::filesystem::is_regular_file(candidate, ec)) {
            continue;
        }
        std::FILE* f = std::fopen(candidate.c_str(), "rb");
        if (f == nullptr) {
            continue;
        }
        std::vector<uint8_t> bytes;
        uint8_t buf[4096];
        while (true) {
            const std::size_t n = std::fread(buf, 1U, sizeof(buf), f);
            if (n > 0U) {
                bytes.insert(bytes.end(), buf, buf + n);
            }
            if (n < sizeof(buf)) {
                break;
            }
        }
        std::fclose(f);
        if (candidate.extension() == ".msg") {
            out_encoding = "ros2msg";
        }
        return bytes;
    }
    return {};
}

class WriterManager {
  public:
    WriterManager(std::filesystem::path output_path, uint64_t split_bytes,
                  std::optional<std::string> schema_dir, bool verify_on_close,
                  std::string compression, uint64_t chunk_size_bytes, bool use_chunks)
        : output_path_(std::move(output_path)), split_bytes_(split_bytes),
          schema_dir_(std::move(schema_dir)), verify_on_close_(verify_on_close),
          compression_(std::move(compression)), chunk_size_bytes_(chunk_size_bytes),
          use_chunks_(use_chunks) {}

    ~WriterManager() {
        if (writer_.is_open()) {
            writer_.abort();
        }
    }

    vbi::mcap::Status write_sample(const RecordedSample& s) {
        if (s.topic == nullptr) {
            return vbi::mcap::Status::Error("missing topic snapshot on sample");
        }
        if (split_bytes_ > 0U && writer_.is_open() && writer_.message_count() > 0U &&
            writer_.bytes_written() + 31U + s.data.size() > split_bytes_) {
            vbi::mcap::Status cst = close_current_part();
            if (!cst) {
                return cst;
            }
        }
        if (!writer_.is_open()) {
            vbi::mcap::Status ost = open_next_part();
            if (!ost) {
                return ost;
            }
        }
        uint16_t cid = 0U;
        vbi::mcap::Status est = ensure_channel(*s.topic, s.source_hash, cid);
        if (!est) {
            return est;
        }
        vbi::mcap::Status wst = writer_.write_message(cid, s.sequence, s.log_time, s.publish_time,
                                                      s.data.data(), s.data.size());
        if (!wst) {
            return wst;
        }
        msg_meta_entries_.push_back(MsgMetaEntry{
            cid,
            s.flags,
            s.sequence,
            s.log_time,
            s.sensor_ts_ns,
            s.trace_id,
        });
        auto& ws = written_stats_[std::make_pair(s.topic->topic_idx, s.source_hash)];
        ws.topic_idx = s.topic->topic_idx;
        ws.source_hash = s.source_hash;
        ws.channel_id = cid;
        ++ws.count;
        written_topics_.insert(s.topic->topic_idx);
        ++total_messages_;
        return vbi::mcap::Status::Ok();
    }

    vbi::mcap::Status finalize(bool write_empty_if_unopened, std::deque<TopicSubscription>& subs) {
        if (!writer_.is_open() && write_empty_if_unopened) {
            vbi::mcap::Status ost = open_next_part();
            if (!ost) {
                return ost;
            }
        }
        if (writer_.is_open()) {
            for (std::size_t i = 0U; i < subs.size(); ++i) {
                if (subs[i].subscribed && subs[i].snapshot != nullptr &&
                    written_topics_.find(i) == written_topics_.end()) {
                    uint16_t cid = 0U;
                    vbi::mcap::Status est = ensure_channel(*subs[i].snapshot, 0ULL, cid);
                    if (!est) {
                        return est;
                    }
                    auto& ws = written_stats_[std::make_pair(i, 0ULL)];
                    ws.topic_idx = i;
                    ws.source_hash = 0ULL;
                    ws.channel_id = cid;
                }
            }
        }
        return close_current_part();
    }

    struct WrittenChannelStats {
        std::size_t topic_idx{0U};
        uint64_t source_hash{0U};
        uint16_t channel_id{0U};
        uint64_t count{0U};
    };

    [[nodiscard]] const std::map<std::pair<std::size_t, uint64_t>, WrittenChannelStats>&
    written_stats() const noexcept {
        return written_stats_;
    }

    [[nodiscard]] const std::vector<std::filesystem::path>& outputs() const noexcept {
        return outputs_;
    }
    [[nodiscard]] uint64_t total_messages() const noexcept { return total_messages_; }

  private:
    using SchemaKey = std::tuple<std::string, std::string, std::vector<uint8_t>>;
    using ChannelKey = std::pair<std::size_t, uint64_t>;

    std::filesystem::path next_part_path() const {
        if (split_bytes_ > 0U) {
            return make_split_part_path(output_path_, part_idx_);
        }
        std::error_code ec;
        const std::string raw = output_path_.string();
        if (std::filesystem::is_directory(output_path_, ec) ||
            (!raw.empty() && raw.back() == '/')) {
            return output_path_ / "recording.mcap";
        }
        return output_path_;
    }

    vbi::mcap::Status open_next_part() {
        active_schemas_.clear();
        active_channels_.clear();
        msg_meta_entries_.clear();
        vbi::mcap::WriterOptions wopts;
        wopts.profile = "vbi";
        wopts.library = "vbi-mcap";
        wopts.compute_data_crc = true;
        wopts.compute_summary_crc = true;
        wopts.atomic_partial = true;
        wopts.verify_on_close = verify_on_close_;
        wopts.fsync_on_close = true;
        wopts.use_chunks = use_chunks_;
        wopts.chunk_size_bytes = chunk_size_bytes_;
        wopts.compression = compression_;
        const auto part_path = next_part_path();
        vbi::mcap::Status ost = writer_.open(part_path, wopts);
        if (!ost) {
            return ost;
        }
        return writer_.add_metadata(make_v2_bag_metadata());
    }

    vbi::mcap::Status close_current_part() {
        if (!writer_.is_open()) {
            return vbi::mcap::Status::Ok();
        }
        if (!msg_meta_entries_.empty()) {
            vbi::mcap::Status ast =
                writer_.add_attachment(make_msg_meta_attachment(msg_meta_entries_));
            if (!ast) {
                writer_.abort();
                msg_meta_entries_.clear();
                return ast;
            }
            msg_meta_entries_.clear();
        }
        const auto finished_path = writer_.output_path();
        vbi::mcap::Status st = writer_.close();
        if (!st) {
            return st;
        }
        outputs_.push_back(finished_path);
        ++part_idx_;
        return vbi::mcap::Status::Ok();
    }

    vbi::mcap::Status ensure_channel(const TopicSnapshot& snap, uint64_t source_hash,
                                     uint16_t& out_cid) {
        const ChannelKey ckey{snap.topic_idx, source_hash};
        auto ch_it = active_channels_.find(ckey);
        if (ch_it != active_channels_.end()) {
            out_cid = ch_it->second;
            return vbi::mcap::Status::Ok();
        }

        uint16_t schema_id = 0U;
        if (!snap.desc.schema.empty()) {
            const std::string_view canonical_schema =
                vbi::cdr::normalize_type_name(snap.desc.schema);
            const std::string schema_name =
                canonical_schema.empty() ? snap.desc.schema : std::string(canonical_schema);
            std::string schema_enc;
            std::vector<uint8_t> schema_bytes;
            if (const auto embedded = vbi::cdr::schema_text(schema_name); embedded.has_value()) {
                schema_enc = "ros2msg";
                schema_bytes.assign(embedded->begin(), embedded->end());
            } else {
                schema_enc = (snap.desc.encoding == "cdr") ? std::string{} : snap.desc.encoding;
                schema_bytes = load_schema_bytes(schema_dir_, schema_name, schema_enc);
            }
            const SchemaKey skey{schema_name, schema_enc, schema_bytes};
            auto s_it = active_schemas_.find(skey);
            if (s_it != active_schemas_.end()) {
                schema_id = s_it->second;
            } else {
                vbi::mcap::Schema schema;
                schema.name = schema_name;
                schema.encoding = std::move(schema_enc);
                schema.data = std::move(schema_bytes);
                vbi::mcap::Status sst = writer_.add_schema(schema);
                if (!sst) {
                    return sst;
                }
                schema_id = schema.id;
                active_schemas_.emplace(skey, schema_id);
            }
        }

        vbi::mcap::Channel ch;
        ch.schema_id = schema_id;
        ch.topic = snap.topic;
        ch.message_encoding = snap.desc.encoding.empty() ? "raw" : snap.desc.encoding;
        ch.metadata[vbi::kAttrEncoding] = ch.message_encoding;
        if (!snap.desc.schema.empty()) {
            ch.metadata[vbi::kAttrSchema] = snap.desc.schema;
        }
        if (!snap.desc.schema_hash.empty()) {
            ch.metadata[vbi::kAttrSchemaHash] = snap.desc.schema_hash;
        }
        if (source_hash != 0U) {
            ch.metadata[kMetaSourceHash] = format_source_hash_hex(source_hash);
        }
        vbi::mcap::Status cst = writer_.add_channel(ch);
        if (!cst) {
            return cst;
        }
        active_channels_.emplace(ckey, ch.id);
        out_cid = ch.id;
        return vbi::mcap::Status::Ok();
    }

    std::filesystem::path output_path_;
    uint64_t split_bytes_{0U};
    std::optional<std::string> schema_dir_;
    bool verify_on_close_{false};
    std::string compression_{"auto"};
    uint64_t chunk_size_bytes_{4ULL * 1024ULL * 1024ULL};
    bool use_chunks_{true};
    vbi::mcap::Writer writer_;
    std::size_t part_idx_{0U};
    std::map<SchemaKey, uint16_t> active_schemas_;
    std::map<ChannelKey, uint16_t> active_channels_;
    std::map<ChannelKey, WrittenChannelStats> written_stats_;
    std::set<std::size_t> written_topics_;
    std::vector<MsgMetaEntry> msg_meta_entries_;
    std::vector<std::filesystem::path> outputs_;
    uint64_t total_messages_{0U};
};

bool try_subscribe_topic(const iox2::Node<iox2::ServiceType::Ipc>& node, std::size_t topic_idx,
                         TopicSubscription& ts) {
    if (ts.subscribed) {
        return true;
    }
    auto sname = iox2::ServiceName::create(ts.topic.c_str());
    if (!sname.has_value()) {
        return false;
    }
    auto maybe_svc = node.service_builder(*sname)
                         .publish_subscribe<iox2::bb::Slice<uint8_t>>()
                         .user_header<vbi::MsgHeader>()
                         .open();
    if (!maybe_svc.has_value()) {
        return false;
    }
    const vbi::ServiceDescriptor attr_desc = vbi::read_descriptor(maybe_svc->attributes());
    ts.desc.encoding = !attr_desc.encoding.empty()
                           ? attr_desc.encoding
                           : (!ts.fallback_encoding.empty() ? ts.fallback_encoding : "raw");
    ts.desc.schema = !attr_desc.schema.empty() ? attr_desc.schema : ts.fallback_schema;
    ts.desc.schema_hash = attr_desc.schema_hash;

    auto maybe_sub = maybe_svc->subscriber_builder().create();
    if (!maybe_sub.has_value()) {
        return false;
    }
    ts.snapshot = std::make_shared<TopicSnapshot>(TopicSnapshot{topic_idx, ts.topic, ts.desc});
    ts.service = std::move(*maybe_svc);
    ts.subscriber = std::move(*maybe_sub);
    ts.subscribed = true;
    return true;
}

void discover_services(const iox2::Node<iox2::ServiceType::Ipc>& node,
                       std::deque<TopicSubscription>& subs,
                       std::unordered_map<std::string, std::size_t>& known_topics) {
    struct Entry {
        std::string name;
        vbi::ServiceDescriptor desc;
    };
    std::vector<Entry> discovered;
    auto* discovered_ptr = &discovered;
    (void)iox2::Service<iox2::ServiceType::Ipc>::list(
        node.config(),
        [discovered_ptr](
            iox2::ServiceDetails<iox2::ServiceType::Ipc> details) -> iox2::CallbackProgression {
            if (details.static_details.messaging_pattern() ==
                iox2::MessagingPattern::PublishSubscribe) {
                Entry e;
                e.name = details.static_details.name();
                e.desc = vbi::read_descriptor(details.static_details.attributes());
                discovered_ptr->push_back(std::move(e));
            }
            return iox2::CallbackProgression::Continue;
        });

    for (const auto& entry : discovered) {
        if (known_topics.find(entry.name) == known_topics.end()) {
            TopicSubscription ts;
            ts.topic = entry.name;
            ts.required = false;
            ts.fallback_schema = entry.desc.schema;
            ts.fallback_encoding = entry.desc.encoding;
            known_topics.emplace(entry.name, subs.size());
            subs.push_back(std::move(ts));
        }
    }
}

bool all_required_subscribed(const std::deque<TopicSubscription>& subs, bool discover_all) {
    if (discover_all) {
        for (const auto& ts : subs) {
            if (ts.subscribed) {
                return true;
            }
        }
        return false;
    }
    for (const auto& ts : subs) {
        if (ts.required && !ts.subscribed) {
            return false;
        }
    }
    return !subs.empty();
}

nlohmann::json build_receipt(const std::string& status, const WriterManager* wm,
                             const std::deque<TopicSubscription>& subs, uint64_t dropped,
                             bool event_enabled, bool event_triggered,
                             const std::string& trigger_reason, uint64_t pre_msgs,
                             uint64_t post_msgs) {
    nlohmann::json j;
    j["status"] = status;
    std::vector<std::string> outputs_str;
    if (wm != nullptr) {
        for (const auto& p : wm->outputs()) {
            outputs_str.push_back(p.string());
        }
    }
    j["output"] = outputs_str.empty() ? std::string("") : outputs_str.front();
    j["outputs"] = outputs_str;
    j["messages"] = (wm != nullptr) ? wm->total_messages() : 0ULL;
    j["dropped"] = dropped;

    uint64_t total_gaps = 0U;
    nlohmann::json ch_arr = nlohmann::json::array();
    for (const auto& ts : subs) {
        total_gaps += ts.total_seq_gaps();
    }
    if (wm != nullptr) {
        for (const auto& kv : wm->written_stats()) {
            const auto& ws = kv.second;
            if (ws.topic_idx >= subs.size()) {
                continue;
            }
            const auto& ts = subs[ws.topic_idx];
            uint64_t src_gaps = 0U;
            auto sit = ts.source_seq_states.find(ws.source_hash);
            if (sit != ts.source_seq_states.end()) {
                src_gaps = sit->second.gaps;
            }
            nlohmann::json ch_obj = {
                {"id", ws.channel_id},
                {"topic", ts.topic},
                {"schema", ts.desc.schema},
                {"encoding", ts.desc.encoding},
                {"messages", ws.count},
                {"gaps", src_gaps},
            };
            if (ws.source_hash != 0U) {
                ch_obj["source_hash"] = format_source_hash_hex(ws.source_hash);
            }
            ch_arr.push_back(std::move(ch_obj));
        }
    } else {
        for (const auto& ts : subs) {
            if (ts.subscribed) {
                ch_arr.push_back({
                    {"id", 0U},
                    {"topic", ts.topic},
                    {"schema", ts.desc.schema},
                    {"encoding", ts.desc.encoding},
                    {"messages", 0U},
                    {"gaps", ts.total_seq_gaps()},
                });
            }
        }
    }
    j["sequence_gaps"] = total_gaps;
    j["channels"] = std::move(ch_arr);

    nlohmann::json ev;
    ev["enabled"] = event_enabled;
    ev["triggered"] = event_triggered;
    if (event_triggered) {
        ev["trigger_reason"] = trigger_reason;
        ev["pre_messages"] = pre_msgs;
        ev["post_messages"] = post_msgs;
    }
    j["event"] = std::move(ev);
    return j;
}

} // namespace

int run_record(const RecordOptions& opts) {
    if (opts.output_path.empty()) {
        std::fprintf(stderr, "vbi-bag record: --output is required\n");
        return 2;
    }

    vbi::mcap::RecordProfile profile;
    if (opts.profile_path.has_value()) {
        vbi::mcap::Status pst = vbi::mcap::load_record_profile_yaml(*opts.profile_path, profile);
        if (!pst) {
            std::fprintf(stderr, "vbi-bag record: invalid profile: %s\n", pst.message.c_str());
            return 2;
        }
    }

    const uint64_t max_queue_bytes =
        opts.max_queue_bytes.value_or(profile.max_queue_bytes.value_or(64ULL * 1024ULL * 1024ULL));
    const uint64_t split_bytes = opts.split_bytes.value_or(profile.split_bytes.value_or(0U));
    const double event_before_sec =
        opts.event_before_sec.value_or(profile.event_before_sec.value_or(0.0));
    const double event_after_sec =
        opts.event_after_sec.value_or(profile.event_after_sec.value_or(0.0));
    const std::string trigger_topic =
        opts.trigger_topic.value_or(profile.trigger_topic.value_or(std::string{}));

    if (event_before_sec < 0.0 || event_after_sec < 0.0 || !std::isfinite(event_before_sec) ||
        !std::isfinite(event_after_sec)) {
        std::fprintf(stderr, "vbi-bag record: event window durations must be non-negative\n");
        return 2;
    }
    if (opts.duration_sec.has_value() &&
        (*opts.duration_sec < 0.0 || !std::isfinite(*opts.duration_sec))) {
        std::fprintf(stderr, "vbi-bag record: --duration must be non-negative\n");
        return 2;
    }

    const bool event_mode =
        (event_before_sec > 0.0) || (event_after_sec > 0.0) || !trigger_topic.empty();
    const uint64_t event_before_ns =
        static_cast<uint64_t>(std::llround(event_before_sec * 1000000000.0));
    const uint64_t event_after_ns =
        static_cast<uint64_t>(std::llround(event_after_sec * 1000000000.0));

    std::deque<TopicSubscription> subs;
    std::unordered_map<std::string, std::size_t> known_topics;

    for (const auto& entry : profile.topics) {
        if (known_topics.find(entry.name) != known_topics.end()) {
            continue;
        }
        TopicSubscription ts;
        ts.topic = entry.name;
        ts.required = entry.required;
        ts.fallback_schema = entry.schema;
        ts.fallback_encoding = entry.encoding;
        ts.is_trigger = (!trigger_topic.empty() && entry.name == trigger_topic);
        known_topics.emplace(ts.topic, subs.size());
        subs.push_back(std::move(ts));
    }

    for (const auto& topic : opts.topics) {
        auto it = known_topics.find(topic);
        if (it == known_topics.end()) {
            TopicSubscription ts;
            ts.topic = topic;
            ts.required = true;
            ts.is_trigger = (!trigger_topic.empty() && topic == trigger_topic);
            known_topics.emplace(ts.topic, subs.size());
            subs.push_back(std::move(ts));
        } else {
            subs[it->second].required = true;
        }
    }

    if (!trigger_topic.empty()) {
        auto it = known_topics.find(trigger_topic);
        if (it == known_topics.end()) {
            TopicSubscription ts;
            ts.topic = trigger_topic;
            ts.required = true;
            ts.is_trigger = true;
            known_topics.emplace(ts.topic, subs.size());
            subs.push_back(std::move(ts));
        } else {
            subs[it->second].required = true;
            subs[it->second].is_trigger = true;
        }
    }

    const bool discover_all = subs.empty();

    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    auto maybe_node = make_iox2_node(opts.root_path, iox2::SignalHandlingMode::Disabled);
    if (!maybe_node.has_value()) {
        std::fprintf(stderr, "vbi-bag record: failed to create iceoryx2 node\n");
        return 1;
    }
    auto node = std::move(*maybe_node);

    SignalScope signals;
    const uint64_t start_ns = vbi::now_boottime_ns();
    const bool has_deadline = opts.duration_sec.has_value();
    const uint64_t deadline_ns =
        has_deadline
            ? (start_ns + static_cast<uint64_t>(std::llround(*opts.duration_sec * 1000000000.0)))
            : 0ULL;

    auto poll_discovery = [&]() {
        if (discover_all) {
            discover_services(node, subs, known_topics);
        }
        for (std::size_t i = 0U; i < subs.size(); ++i) {
            if (!subs[i].subscribed) {
                (void)try_subscribe_topic(node, i, subs[i]);
            }
        }
    };

    auto drain_sample = [&](TopicSubscription& ts,
                            const std::function<void(RecordedSample&&)>& on_sample,
                            uint64_t& dropped) {
        if (!ts.subscribed || !ts.subscriber.has_value() || ts.snapshot == nullptr) {
            return;
        }
        while (true) {
            auto recv_res = ts.subscriber->receive();
            if (!recv_res.has_value() || !recv_res->has_value()) {
                break;
            }
            const auto& sample = **recv_res;
            const auto& hdr = sample.user_header();
            if (!vbi::valid_header(hdr)) {
                ++dropped;
                continue;
            }
            auto& sst = ts.source_seq_states[hdr.source_hash];
            ++sst.rx_count;
            if (!sst.has_last_seq) {
                sst.has_last_seq = true;
                sst.last_seq = hdr.seq;
            } else if (hdr.seq > sst.last_seq) {
                const uint64_t diff = hdr.seq - sst.last_seq;
                if (diff > 1ULL) {
                    sst.gaps += (diff - 1ULL);
                }
                sst.last_seq = hdr.seq;
            } else if (hdr.seq == sst.last_seq) {
                ++sst.duplicates;
            } else {
                ++sst.resets;
                sst.last_seq = hdr.seq;
            }
            ++ts.rx_count;

            const uint64_t log_t = vbi::now_boottime_ns();
            const uint64_t pub_t = (hdr.pub_ts_ns != 0U) ? hdr.pub_ts_ns : log_t;
            const auto payload = sample.payload();
            const std::size_t nbytes = payload.number_of_bytes();

            RecordedSample rs;
            rs.topic = ts.snapshot;
            rs.sequence = static_cast<uint32_t>(hdr.seq);
            rs.log_time = log_t;
            rs.publish_time = pub_t;
            rs.sensor_ts_ns = hdr.sensor_ts_ns;
            rs.trace_id = hdr.trace_id;
            rs.source_hash = hdr.source_hash;
            rs.flags = hdr.flags;
            if (nbytes > 0U && payload.data() != nullptr) {
                rs.data.assign(payload.data(), payload.data() + nbytes);
            }
            on_sample(std::move(rs));
        }
    };

    uint64_t dropped = 0U;

    if (!event_mode) {
        WriterManager wm(opts.output_path, split_bytes, opts.schema_dir, opts.verify_on_close,
                         opts.compression, opts.chunk_size_bytes, opts.use_chunks);
        std::mutex queue_mu;
        std::condition_variable queue_cv;
        std::deque<RecordedSample> queue;
        uint64_t queued_bytes = 0U;
        bool producer_done = false;
        std::atomic<bool> writer_failed{false};
        vbi::mcap::Status writer_status = vbi::mcap::Status::Ok();

        std::thread writer_thread([&]() {
            while (true) {
                RecordedSample item;
                {
                    std::unique_lock<std::mutex> lk(queue_mu);
                    queue_cv.wait(lk, [&]() { return !queue.empty() || producer_done; });
                    if (queue.empty() && producer_done) {
                        break;
                    }
                    item = std::move(queue.front());
                    queued_bytes -= item.data.size();
                    queue.pop_front();
                }
                vbi::mcap::Status st = wm.write_sample(item);
                if (!st) {
                    std::lock_guard<std::mutex> lk(queue_mu);
                    writer_status = st;
                    writer_failed.store(true);
                    break;
                }
            }
        });

        while (g_stop_requested == 0 && !writer_failed.load()) {
            poll_discovery();
            for (std::size_t i = 0U; i < subs.size(); ++i) {
                drain_sample(
                    subs[i],
                    [&](RecordedSample&& rs) {
                        std::lock_guard<std::mutex> lk(queue_mu);
                        if (max_queue_bytes > 0U &&
                            (rs.data.size() > max_queue_bytes ||
                             queued_bytes + rs.data.size() > max_queue_bytes)) {
                            ++dropped;
                            return;
                        }
                        queued_bytes += rs.data.size();
                        queue.push_back(std::move(rs));
                        queue_cv.notify_one();
                    },
                    dropped);
            }
            if (has_deadline && vbi::now_boottime_ns() >= deadline_ns) {
                break;
            }
            signals.wait_ms(2);
        }

        {
            std::lock_guard<std::mutex> lk(queue_mu);
            producer_done = true;
            queue_cv.notify_all();
        }
        writer_thread.join();

        if (!writer_status) {
            std::fprintf(stderr, "vbi-bag record: write error: %s\n",
                         writer_status.message.c_str());
            return 1;
        }
        vbi::mcap::Status fst = wm.finalize(true, subs);
        if (!fst) {
            std::fprintf(stderr, "vbi-bag record: finalize failed: %s\n", fst.message.c_str());
            return 1;
        }

        const auto receipt = build_receipt("ok", &wm, subs, dropped, false, false, "", 0U, 0U);
        std::printf("%s\n", receipt.dump().c_str());
        std::fflush(stdout);
        return 0;
    }

    // Event-triggered pre/post window mode.
    while (g_stop_requested == 0) {
        poll_discovery();
        if (all_required_subscribed(subs, discover_all)) {
            break;
        }
        if (has_deadline && vbi::now_boottime_ns() >= deadline_ns) {
            const auto receipt =
                build_receipt("not_triggered", nullptr, subs, dropped, true, false, "", 0U, 0U);
            std::printf("%s\n", receipt.dump().c_str());
            std::fflush(stdout);
            return 0;
        }
        signals.wait_ms(2);
    }

    if (g_stop_requested != 0) {
        const auto receipt =
            build_receipt("not_triggered", nullptr, subs, dropped, true, false, "", 0U, 0U);
        std::printf("%s\n", receipt.dump().c_str());
        std::fflush(stdout);
        return 0;
    }

    std::fprintf(stderr, "event armed\n");
    std::fflush(stderr);

    std::deque<RecordedSample> ring;
    uint64_t ring_bytes = 0U;
    std::vector<RecordedSample> post_samples;
    bool triggered = false;
    std::string trigger_reason;
    uint64_t trigger_ns = 0U;
    uint64_t post_deadline_ns = 0U;

    auto prune_ring_by_time = [&](uint64_t ref_ns) {
        if (ref_ns <= event_before_ns) {
            return;
        }
        const uint64_t cutoff = ref_ns - event_before_ns;
        while (!ring.empty() && ring.front().log_time < cutoff) {
            ring_bytes -= ring.front().data.size();
            ring.pop_front();
        }
    };

    while (true) {
        poll_discovery();

        if (!triggered && g_usr1_requested != 0) {
            triggered = true;
            trigger_reason = "sigusr1";
            trigger_ns = vbi::now_boottime_ns();
            post_deadline_ns = trigger_ns + event_after_ns;
            if (event_before_ns == 0U) {
                ring.clear();
                ring_bytes = 0U;
            } else {
                prune_ring_by_time(trigger_ns);
            }
        }

        for (std::size_t i = 0U; i < subs.size(); ++i) {
            drain_sample(
                subs[i],
                [&](RecordedSample&& rs) {
                    if (!triggered) {
                        if (subs[i].is_trigger) {
                            triggered = true;
                            trigger_reason = "topic";
                            trigger_ns = rs.log_time;
                            post_deadline_ns = vbi::now_boottime_ns() + event_after_ns;
                            if (event_before_ns == 0U) {
                                ring.clear();
                                ring_bytes = 0U;
                            } else {
                                prune_ring_by_time(trigger_ns);
                            }
                            post_samples.push_back(std::move(rs));
                            return;
                        }
                        if (max_queue_bytes > 0U && rs.data.size() > max_queue_bytes) {
                            ++dropped;
                            return;
                        }
                        const uint64_t msg_t = rs.log_time;
                        ring_bytes += rs.data.size();
                        ring.push_back(std::move(rs));
                        prune_ring_by_time(msg_t);
                        if (max_queue_bytes > 0U) {
                            while (!ring.empty() && ring_bytes > max_queue_bytes) {
                                ring_bytes -= ring.front().data.size();
                                ring.pop_front();
                                ++dropped;
                            }
                        }
                    } else {
                        if (rs.log_time <= post_deadline_ns || event_after_ns == 0U) {
                            post_samples.push_back(std::move(rs));
                        }
                    }
                },
                dropped);
        }

        if (!triggered && g_usr1_requested != 0) {
            triggered = true;
            trigger_reason = "sigusr1";
            trigger_ns = vbi::now_boottime_ns();
            post_deadline_ns = trigger_ns + event_after_ns;
            if (event_before_ns == 0U) {
                ring.clear();
                ring_bytes = 0U;
            } else {
                prune_ring_by_time(trigger_ns);
            }
        }

        if (triggered) {
            if (vbi::now_boottime_ns() >= post_deadline_ns || g_stop_requested != 0) {
                break;
            }
        } else {
            if (g_stop_requested != 0 || (has_deadline && vbi::now_boottime_ns() >= deadline_ns)) {
                break;
            }
        }

        signals.wait_ms(2);
    }

    if (!triggered) {
        const auto receipt =
            build_receipt("not_triggered", nullptr, subs, dropped, true, false, "", 0U, 0U);
        std::printf("%s\n", receipt.dump().c_str());
        std::fflush(stdout);
        return 0;
    }

    const uint64_t pre_count = ring.size();
    const uint64_t post_count = post_samples.size();
    std::vector<RecordedSample> all_samples;
    all_samples.reserve(pre_count + post_count);
    for (auto& item : ring) {
        all_samples.push_back(std::move(item));
    }
    for (auto& item : post_samples) {
        all_samples.push_back(std::move(item));
    }
    std::stable_sort(
        all_samples.begin(), all_samples.end(),
        [](const RecordedSample& a, const RecordedSample& b) { return a.log_time < b.log_time; });

    WriterManager wm(opts.output_path, split_bytes, opts.schema_dir, opts.verify_on_close,
                     opts.compression, opts.chunk_size_bytes, opts.use_chunks);
    for (const auto& item : all_samples) {
        vbi::mcap::Status wst = wm.write_sample(item);
        if (!wst) {
            std::fprintf(stderr, "vbi-bag record: write failed: %s\n", wst.message.c_str());
            return 1;
        }
    }
    vbi::mcap::Status fst = wm.finalize(true, subs);
    if (!fst) {
        std::fprintf(stderr, "vbi-bag record: finalize failed: %s\n", fst.message.c_str());
        return 1;
    }

    const auto receipt =
        build_receipt("ok", &wm, subs, dropped, true, true, trigger_reason, pre_count, post_count);
    std::printf("%s\n", receipt.dump().c_str());
    std::fflush(stdout);
    return 0;
}

} // namespace vbi::bag
