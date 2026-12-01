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
#include <thread>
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
    uint64_t written_count{0U};
    uint64_t seq_gaps{0U};
    bool has_last_seq{false};
    uint64_t last_seq{0U};
    uint16_t channel_id{0U};
};

struct RecordedSample {
    std::shared_ptr<const TopicSnapshot> topic;
    uint32_t sequence{0U};
    uint64_t log_time{0U};
    uint64_t publish_time{0U};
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
        vbi::mcap::Status est = ensure_channel(*s.topic, cid);
        if (!est) {
            return est;
        }
        vbi::mcap::Status wst = writer_.write_message(cid, s.sequence, s.log_time, s.publish_time,
                                                      s.data.data(), s.data.size());
        if (!wst) {
            return wst;
        }
        auto& ws = written_stats_[s.topic->topic_idx];
        ws.channel_id = cid;
        ++ws.count;
        ++total_messages_;
        return vbi::mcap::Status::Ok();
    }

    vbi::mcap::Status finalize(bool write_empty_if_unopened, std::deque<TopicSubscription>& subs) {
        if (!writer_.is_open() && write_empty_if_unopened) {
            vbi::mcap::Status ost = open_next_part();
            if (!ost) {
                return ost;
            }
            for (std::size_t i = 0U; i < subs.size(); ++i) {
                if (subs[i].subscribed && subs[i].snapshot != nullptr) {
                    uint16_t cid = 0U;
                    vbi::mcap::Status est = ensure_channel(*subs[i].snapshot, cid);
                    if (!est) {
                        return est;
                    }
                    written_stats_[i].channel_id = cid;
                }
            }
        }
        vbi::mcap::Status cst = close_current_part();
        if (!cst) {
            return cst;
        }
        for (const auto& kv : written_stats_) {
            if (kv.first < subs.size()) {
                subs[kv.first].channel_id = kv.second.channel_id;
                subs[kv.first].written_count = kv.second.count;
            }
        }
        return vbi::mcap::Status::Ok();
    }

    [[nodiscard]] const std::vector<std::filesystem::path>& outputs() const noexcept {
        return outputs_;
    }
    [[nodiscard]] uint64_t total_messages() const noexcept { return total_messages_; }

  private:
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
        return writer_.open(part_path, wopts);
    }

    vbi::mcap::Status close_current_part() {
        if (!writer_.is_open()) {
            return vbi::mcap::Status::Ok();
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

    vbi::mcap::Status ensure_channel(const TopicSnapshot& snap, uint16_t& out_cid) {
        auto ch_it = active_channels_.find(snap.topic_idx);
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
            auto s_it = active_schemas_.find(schema_name);
            if (s_it != active_schemas_.end()) {
                schema_id = s_it->second;
            } else {
                vbi::mcap::Schema schema;
                schema.name = schema_name;
                if (const auto embedded = vbi::cdr::schema_text(schema_name);
                    embedded.has_value()) {
                    schema.encoding = "ros2msg";
                    schema.data.assign(embedded->begin(), embedded->end());
                } else {
                    std::string schema_enc =
                        (snap.desc.encoding == "cdr") ? std::string{} : snap.desc.encoding;
                    schema.data = load_schema_bytes(schema_dir_, schema_name, schema_enc);
                    schema.encoding = std::move(schema_enc);
                }
                vbi::mcap::Status sst = writer_.add_schema(schema);
                if (!sst) {
                    return sst;
                }
                schema_id = schema.id;
                active_schemas_.emplace(schema_name, schema_id);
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
        vbi::mcap::Status cst = writer_.add_channel(ch);
        if (!cst) {
            return cst;
        }
        active_channels_.emplace(snap.topic_idx, ch.id);
        out_cid = ch.id;
        return vbi::mcap::Status::Ok();
    }

    struct WrittenTopicStats {
        uint16_t channel_id{0U};
        uint64_t count{0U};
    };

    std::filesystem::path output_path_;
    uint64_t split_bytes_{0U};
    std::optional<std::string> schema_dir_;
    bool verify_on_close_{false};
    std::string compression_{"auto"};
    uint64_t chunk_size_bytes_{4ULL * 1024ULL * 1024ULL};
    bool use_chunks_{true};
    vbi::mcap::Writer writer_;
    std::size_t part_idx_{0U};
    std::unordered_map<std::string, uint16_t> active_schemas_;
    std::unordered_map<std::size_t, uint16_t> active_channels_;
    std::unordered_map<std::size_t, WrittenTopicStats> written_stats_;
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
        total_gaps += ts.seq_gaps;
        if (ts.subscribed || ts.written_count > 0U) {
            ch_arr.push_back({
                {"id", ts.channel_id},
                {"topic", ts.topic},
                {"schema", ts.desc.schema},
                {"encoding", ts.desc.encoding},
                {"messages", ts.written_count},
                {"gaps", ts.seq_gaps},
            });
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
            if (ts.has_last_seq && hdr.seq > ts.last_seq + 1U) {
                ts.seq_gaps += (hdr.seq - ts.last_seq - 1U);
            }
            ts.last_seq = hdr.seq;
            ts.has_last_seq = true;
            ++ts.rx_count;

            const uint64_t log_t = vbi::now_boottime_ns();
            const uint64_t pub_t = (hdr.sensor_ts_ns != 0U)
                                       ? hdr.sensor_ts_ns
                                       : ((hdr.pub_ts_ns != 0U) ? hdr.pub_ts_ns : log_t);
            const auto payload = sample.payload();
            const std::size_t nbytes = payload.number_of_bytes();

            RecordedSample rs;
            rs.topic = ts.snapshot;
            rs.sequence = static_cast<uint32_t>(hdr.seq);
            rs.log_time = log_t;
            rs.publish_time = pub_t;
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
