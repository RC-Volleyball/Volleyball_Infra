#include "bag_ops.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <queue>
#include <set>
#include <thread>
#include <tuple>
#include <unordered_map>

#include "bag_common.hpp"
#include "vbi/mcap.hpp"

namespace vbi::bag {
namespace {

volatile std::sig_atomic_t g_play_stop = 0;

extern "C" void play_signal_handler(int /*sig*/) { g_play_stop = 1; }

class PlaySignalScope {
  public:
    PlaySignalScope() {
        g_play_stop = 0;
        struct sigaction sa{};
        sa.sa_handler = play_signal_handler;
        sigemptyset(&sa.sa_mask);
        (void)::sigaction(SIGINT, &sa, &old_int_);
        (void)::sigaction(SIGTERM, &sa, &old_term_);
    }

    ~PlaySignalScope() {
        (void)::sigaction(SIGINT, &old_int_, nullptr);
        (void)::sigaction(SIGTERM, &old_term_, nullptr);
    }

  private:
    struct sigaction old_int_{};
    struct sigaction old_term_{};
};

struct ChannelInfoStats {
    uint64_t messages{0U};
    uint64_t seq_gaps{0U};
    uint64_t seq_resets{0U};
    uint64_t duplicates{0U};
    uint64_t min_log_time{0U};
    uint64_t max_log_time{0U};
    uint64_t min_pub_time{0U};
    uint64_t max_pub_time{0U};
    bool has_last_seq{false};
    uint32_t last_seq{0U};
};

class ChannelCopyMapper {
  public:
    vbi::mcap::Status ensure(vbi::mcap::Writer& writer, const vbi::mcap::Channel& src_ch,
                             const vbi::mcap::Schema* src_schema, uint16_t& out_cid) {
        uint16_t new_schema_id = 0U;
        if (src_schema != nullptr) {
            auto skey = std::make_tuple(src_schema->name, src_schema->encoding, src_schema->data);
            auto sit = schema_map_.find(skey);
            if (sit != schema_map_.end()) {
                new_schema_id = sit->second;
            } else {
                vbi::mcap::Schema s_copy = *src_schema;
                s_copy.id = 0U;
                vbi::mcap::Status sst = writer.add_schema(s_copy);
                if (!sst) {
                    return sst;
                }
                new_schema_id = s_copy.id;
                schema_map_.emplace(std::move(skey), new_schema_id);
            }
        }

        auto ch_key = std::make_tuple(src_ch.topic, src_ch.message_encoding, new_schema_id,
                                      src_ch.metadata);
        auto cit = channel_map_.find(ch_key);
        if (cit != channel_map_.end()) {
            out_cid = cit->second;
            return vbi::mcap::Status::Ok();
        }

        vbi::mcap::Channel ch_copy = src_ch;
        ch_copy.id = 0U;
        ch_copy.schema_id = new_schema_id;
        vbi::mcap::Status cst = writer.add_channel(ch_copy);
        if (!cst) {
            return cst;
        }
        channel_map_.emplace(std::move(ch_key), ch_copy.id);
        out_cid = ch_copy.id;
        return vbi::mcap::Status::Ok();
    }

    void reset() {
        schema_map_.clear();
        channel_map_.clear();
    }

  private:
    using SchemaKey = std::tuple<std::string, std::string, std::vector<uint8_t>>;
    using ChannelKey =
        std::tuple<std::string, std::string, uint16_t, std::map<std::string, std::string>>;

    std::map<SchemaKey, uint16_t> schema_map_;
    std::map<ChannelKey, uint16_t> channel_map_;
};

vbi::mcap::WriterOptions default_atomic_writer_opts() {
    vbi::mcap::WriterOptions opts;
    opts.profile = "vbi";
    opts.library = "vbi-mcap";
    opts.compute_data_crc = true;
    opts.compute_summary_crc = true;
    opts.atomic_partial = true;
    opts.verify_on_close = false;
    opts.fsync_on_close = true;
    return opts;
}

} // namespace

int run_info(const InfoOptions& opts) {
    if (opts.input_path.empty()) {
        std::fprintf(stderr, "vbi-bag info: <path> is required\n");
        return 2;
    }

    vbi::mcap::Reader reader;
    vbi::mcap::Status st = reader.open(opts.input_path);
    if (!st) {
        std::fprintf(stderr, "vbi-bag info: failed to open '%s': %s\n", opts.input_path.c_str(),
                     st.message.c_str());
        return 1;
    }

    std::map<uint16_t, ChannelInfoStats> ch_stats;
    uint64_t total_msgs = 0U;
    uint64_t total_gaps = 0U;
    uint64_t total_resets = 0U;
    uint64_t total_dups = 0U;
    uint64_t min_log = 0U;
    uint64_t max_log = 0U;
    uint64_t min_pub = 0U;
    uint64_t max_pub = 0U;

    st = reader.read_messages([&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
                                  const vbi::mcap::Schema* /*schema*/) -> bool {
        auto& cs = ch_stats[ch.id];
        if (cs.messages == 0U) {
            cs.min_log_time = msg.log_time;
            cs.max_log_time = msg.log_time;
            cs.min_pub_time = msg.publish_time;
            cs.max_pub_time = msg.publish_time;
        } else {
            cs.min_log_time = std::min(cs.min_log_time, msg.log_time);
            cs.max_log_time = std::max(cs.max_log_time, msg.log_time);
            cs.min_pub_time = std::min(cs.min_pub_time, msg.publish_time);
            cs.max_pub_time = std::max(cs.max_pub_time, msg.publish_time);
        }
        if (cs.has_last_seq) {
            if (msg.sequence > cs.last_seq) {
                const uint64_t diff =
                    static_cast<uint64_t>(msg.sequence) - static_cast<uint64_t>(cs.last_seq);
                if (diff > 1ULL) {
                    const uint64_t g = diff - 1ULL;
                    cs.seq_gaps += g;
                    total_gaps += g;
                }
                cs.last_seq = msg.sequence;
            } else if (cs.last_seq == UINT32_MAX && msg.sequence == 0U) {
                cs.last_seq = 0U;
            } else if (msg.sequence < cs.last_seq) {
                ++cs.seq_resets;
                ++total_resets;
                cs.last_seq = msg.sequence;
            } else {
                ++cs.duplicates;
                ++total_dups;
            }
        } else {
            cs.last_seq = msg.sequence;
            cs.has_last_seq = true;
        }
        ++cs.messages;

        if (total_msgs == 0U) {
            min_log = msg.log_time;
            max_log = msg.log_time;
            min_pub = msg.publish_time;
            max_pub = msg.publish_time;
        } else {
            min_log = std::min(min_log, msg.log_time);
            max_log = std::max(max_log, msg.log_time);
            min_pub = std::min(min_pub, msg.publish_time);
            max_pub = std::max(max_pub, msg.publish_time);
        }
        ++total_msgs;
        return true;
    });
    if (!st) {
        std::fprintf(stderr, "vbi-bag info: error reading '%s': %s\n", opts.input_path.c_str(),
                     st.message.c_str());
        return 1;
    }

    const int fmt_ver = detect_bag_format_version(reader);
    const char* pub_semantics = (fmt_ver >= 2) ? "pub_ts_ns" : "legacy_sensor_ts";

    if (opts.json) {
        nlohmann::json j;
        j["path"] = opts.input_path;
        j["format_version"] = fmt_ver;
        j["publish_time_semantics"] = pub_semantics;
        j["profile"] = reader.header().profile;
        j["library"] = reader.header().library;
        j["file_size_bytes"] = reader.file_size();
        j["message_count"] = total_msgs;
        j["schema_count"] = reader.schemas().size();
        j["channel_count"] = reader.channels().size();
        j["chunk_count"] = reader.statistics().has_value()
                               ? reader.statistics()->chunk_count
                               : static_cast<uint32_t>(reader.chunk_indexes().size());
        j["min_log_time_ns"] = min_log;
        j["max_log_time_ns"] = max_log;
        j["min_publish_time_ns"] = min_pub;
        j["max_publish_time_ns"] = max_pub;
        j["total_sequence_gaps"] = total_gaps;
        j["total_sequence_resets"] = total_resets;
        j["total_duplicate_sequences"] = total_dups;
        j["data_section_crc"] = reader.data_end().data_section_crc;
        j["summary_crc"] = reader.footer().summary_crc;

        nlohmann::json schemas_arr = nlohmann::json::array();
        for (const auto& kv : reader.schemas()) {
            schemas_arr.push_back({
                {"id", kv.second.id},
                {"name", kv.second.name},
                {"encoding", kv.second.encoding},
                {"data_bytes", kv.second.data.size()},
            });
        }
        j["schemas"] = std::move(schemas_arr);

        nlohmann::json ch_arr = nlohmann::json::array();
        for (const auto& kv : reader.channels()) {
            const auto& ch = kv.second;
            const vbi::mcap::Schema* s_ptr = nullptr;
            if (ch.schema_id != 0U) {
                auto sit = reader.schemas().find(ch.schema_id);
                if (sit != reader.schemas().end()) {
                    s_ptr = &sit->second;
                }
            }
            const auto cs_it = ch_stats.find(ch.id);
            const ChannelInfoStats cs =
                (cs_it != ch_stats.end()) ? cs_it->second : ChannelInfoStats{};
            ch_arr.push_back({
                {"id", ch.id},
                {"topic", ch.topic},
                {"schema_id", ch.schema_id},
                {"schema", channel_schema_name(ch, s_ptr)},
                {"encoding", channel_encoding(ch, s_ptr)},
                {"message_count", cs.messages},
                {"sequence_gaps", cs.seq_gaps},
                {"sequence_resets", cs.seq_resets},
                {"duplicate_sequences", cs.duplicates},
                {"min_log_time_ns", cs.min_log_time},
                {"max_log_time_ns", cs.max_log_time},
                {"min_publish_time_ns", cs.min_pub_time},
                {"max_publish_time_ns", cs.max_pub_time},
                {"metadata", ch.metadata},
            });
        }
        j["channels"] = std::move(ch_arr);
        std::printf("%s\n", j.dump(2).c_str());
        return 0;
    }

    std::printf("path:            %s\n", opts.input_path.c_str());
    std::printf("format_version:  v%d (%s)\n", fmt_ver, pub_semantics);
    std::printf("profile/library: %s / %s\n", reader.header().profile.c_str(),
                reader.header().library.c_str());
    std::printf("size:            %llu bytes\n",
                static_cast<unsigned long long>(reader.file_size()));
    std::printf("messages:        %llu (gaps: %llu)\n", static_cast<unsigned long long>(total_msgs),
                static_cast<unsigned long long>(total_gaps));
    std::printf("log_time_ns:     [%llu, %llu]\n", static_cast<unsigned long long>(min_log),
                static_cast<unsigned long long>(max_log));
    std::printf("publish_time_ns: [%llu, %llu]\n", static_cast<unsigned long long>(min_pub),
                static_cast<unsigned long long>(max_pub));
    std::printf("channels (%zu):\n", reader.channels().size());
    for (const auto& kv : reader.channels()) {
        const auto& ch = kv.second;
        const vbi::mcap::Schema* s_ptr = nullptr;
        if (ch.schema_id != 0U) {
            auto sit = reader.schemas().find(ch.schema_id);
            if (sit != reader.schemas().end()) {
                s_ptr = &sit->second;
            }
        }
        const auto cs_it = ch_stats.find(ch.id);
        const uint64_t cnt = (cs_it != ch_stats.end()) ? cs_it->second.messages : 0U;
        const uint64_t gaps = (cs_it != ch_stats.end()) ? cs_it->second.seq_gaps : 0U;
        std::printf("  [%u] %s  encoding=%s  schema=%s  msgs=%llu  gaps=%llu\n", ch.id,
                    ch.topic.c_str(), channel_encoding(ch, s_ptr).c_str(),
                    channel_schema_name(ch, s_ptr).c_str(), static_cast<unsigned long long>(cnt),
                    static_cast<unsigned long long>(gaps));
    }
    return 0;
}

int run_play(const PlayOptions& opts) {
    if (opts.input_path.empty()) {
        std::fprintf(stderr, "vbi-bag play: <path> is required\n");
        return 2;
    }
    if (!std::isfinite(opts.rate) || opts.rate < 0.0) {
        std::fprintf(stderr, "vbi-bag play: --rate must be >= 0\n");
        return 2;
    }

    vbi::mcap::Reader reader;
    vbi::mcap::Status st = reader.open(opts.input_path);
    if (!st) {
        std::fprintf(stderr, "vbi-bag play: failed to open '%s': %s\n", opts.input_path.c_str(),
                     st.message.c_str());
        return 1;
    }

    vbi::mcap::ReadFilter filter;
    filter.topics.insert(opts.topics.begin(), opts.topics.end());

    std::unordered_map<std::string, std::string> remap_map;
    for (const auto& rm : opts.remaps) {
        remap_map[rm.first] = rm.second;
    }

    std::map<uint16_t, std::size_t> max_slice_per_ch;
    st = reader.read_messages(
        [&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
            const vbi::mcap::Schema* /*schema*/) -> bool {
            auto& cur_max = max_slice_per_ch[ch.id];
            cur_max = std::max(cur_max, msg.data.size());
            return true;
        },
        filter);
    if (!st) {
        std::fprintf(stderr, "vbi-bag play: pre-scan failed: %s\n", st.message.c_str());
        return 1;
    }

    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    auto maybe_node = make_iox2_node(opts.root_path, iox2::SignalHandlingMode::Disabled);
    if (!maybe_node.has_value()) {
        std::fprintf(stderr, "vbi-bag play: failed to create iceoryx2 node\n");
        return 1;
    }
    auto node = std::move(*maybe_node);

    struct PlayPub {
        std::string out_topic;
        uint64_t source_hash{0U};
        std::optional<vbi::RawService<iox2::ServiceType::Ipc>> service;
        std::optional<vbi::RawPublisher<iox2::ServiceType::Ipc>> publisher;
    };
    std::map<uint16_t, PlayPub> publishers;

    for (const auto& kv : max_slice_per_ch) {
        const uint16_t cid = kv.first;
        const auto ch_it = reader.channels().find(cid);
        if (ch_it == reader.channels().end()) {
            continue;
        }
        const auto& ch = ch_it->second;
        const vbi::mcap::Schema* s_ptr = nullptr;
        if (ch.schema_id != 0U) {
            auto sit = reader.schemas().find(ch.schema_id);
            if (sit != reader.schemas().end()) {
                s_ptr = &sit->second;
            }
        }

        auto rm_it = remap_map.find(ch.topic);
        const std::string out_topic = (rm_it != remap_map.end()) ? rm_it->second : ch.topic;

        vbi::ServiceDescriptor desc;
        desc.encoding = channel_encoding(ch, s_ptr);
        desc.schema = channel_schema_name(ch, s_ptr);
        auto hit = ch.metadata.find(vbi::kAttrSchemaHash);
        if (hit != ch.metadata.end()) {
            desc.schema_hash = hit->second;
        }

        vbi::PubSubOptions popts;
        popts.subscriber_max_buffer_size = 16U;
        auto svc_res = vbi::open_or_create_pub_sub(node, out_topic, desc, popts);
        if (!svc_res.has_value()) {
            std::fprintf(stderr, "vbi-bag play: failed to open/create service '%s'\n",
                         out_topic.c_str());
            return 1;
        }
        const uint64_t max_len = std::max<uint64_t>(kv.second, 64U);
        auto pub_res = svc_res->publisher_builder()
                           .initial_max_slice_len(max_len)
                           .allocation_strategy(iox2::AllocationStrategy::PowerOfTwo)
                           .create();
        if (!pub_res.has_value()) {
            std::fprintf(stderr, "vbi-bag play: failed to create publisher for '%s'\n",
                         out_topic.c_str());
            return 1;
        }

        PlayPub pp;
        pp.out_topic = out_topic;
        pp.source_hash = vbi::fnv1a_64(out_topic);
        auto sh_it = ch.metadata.find(kMetaSourceHash);
        if (sh_it != ch.metadata.end()) {
            if (const auto parsed = parse_source_hash_hex(sh_it->second); parsed.has_value()) {
                pp.source_hash = *parsed;
            }
        }
        pp.service = std::move(*svc_res);
        pp.publisher = std::move(*pub_res);
        publishers.emplace(cid, std::move(pp));
    }

    const bool is_v2 = is_v2_bag(reader);
    MsgMetaLookup meta_lookup(reader);

    PlaySignalScope signals;
    uint64_t total_replayed = 0U;
    uint64_t loops = 0U;

    do {
        meta_lookup.reset_cursor();
        bool has_first = false;
        uint64_t first_log_ns = 0U;
        uint64_t wall_start_ns = 0U;

        st = reader.read_messages(
            [&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
                const vbi::mcap::Schema* /*schema*/) -> bool {
                if (g_play_stop != 0) {
                    return false;
                }
                if (!has_first) {
                    has_first = true;
                    first_log_ns = msg.log_time;
                    wall_start_ns = vbi::now_boottime_ns();
                } else if (opts.rate > 0.0 && msg.log_time > first_log_ns) {
                    const uint64_t delta_ns = msg.log_time - first_log_ns;
                    const uint64_t scaled_ns =
                        static_cast<uint64_t>(static_cast<double>(delta_ns) / opts.rate);
                    const uint64_t target_ns = wall_start_ns + scaled_ns;
                    while (g_play_stop == 0) {
                        const uint64_t now = vbi::now_boottime_ns();
                        if (now >= target_ns) {
                            break;
                        }
                        const uint64_t rem_ns = target_ns - now;
                        const uint64_t chunk_ns = std::min<uint64_t>(rem_ns, 10000000ULL);
                        std::this_thread::sleep_for(std::chrono::nanoseconds(chunk_ns));
                    }
                    if (g_play_stop != 0) {
                        return false;
                    }
                }

                auto pit = publishers.find(ch.id);
                if (pit == publishers.end() || !pit->second.publisher.has_value()) {
                    return true;
                }
                auto& pp = pit->second;
                auto sample_res = pp.publisher->loan_slice_uninit(msg.data.size());
                if (!sample_res.has_value()) {
                    std::fprintf(stderr, "vbi-bag play: failed to loan %zu bytes on '%s'\n",
                                 msg.data.size(), pp.out_topic.c_str());
                    return false;
                }
                if (!msg.data.empty()) {
                    auto slice = sample_res->payload_mut();
                    std::memcpy(slice.data(), msg.data.data(), msg.data.size());
                }
                const auto meta = meta_lookup.find(msg);
                auto& hdr = sample_res->user_header_mut();
                hdr.seq = msg.sequence;
                hdr.sensor_ts_ns =
                    meta.has_value() ? meta->sensor_ts_ns : (is_v2 ? 0ULL : msg.publish_time);
                hdr.pub_ts_ns = vbi::now_boottime_ns();
                hdr.trace_id = meta.has_value() ? meta->trace_id : 0ULL;
                hdr.source_hash = pp.source_hash;
                hdr.flags = meta.has_value() ? meta->flags : 0U;
                hdr.payload_bytes = static_cast<uint32_t>(msg.data.size());

                auto send_res = iox2::send(iox2::assume_init(std::move(*sample_res)));
                if (!send_res.has_value()) {
                    std::fprintf(stderr, "vbi-bag play: send failed on '%s'\n",
                                 pp.out_topic.c_str());
                    return false;
                }
                ++total_replayed;
                return true;
            },
            filter);

        if (!st) {
            std::fprintf(stderr, "vbi-bag play: read error: %s\n", st.message.c_str());
            return 1;
        }
        ++loops;
    } while (opts.loop && g_play_stop == 0);

    // Briefly retain publishers so active subscribers can drain final samples before SHM cleanup.
    for (int w = 0; w < 10 && g_play_stop == 0; ++w) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    nlohmann::json j;
    j["status"] = "ok";
    j["input"] = opts.input_path;
    j["replayed"] = total_replayed;
    j["loops"] = loops;
    std::printf("%s\n", j.dump().c_str());
    return 0;
}

int run_extract(const ExtractOptions& opts) {
    if (opts.input_path.empty() || opts.output_path.empty()) {
        std::fprintf(stderr, "vbi-bag extract: --output and <input> are required\n");
        return 2;
    }

    vbi::mcap::Reader reader;
    vbi::mcap::Status st = reader.open(opts.input_path);
    if (!st) {
        std::fprintf(stderr, "vbi-bag extract: failed to open '%s': %s\n", opts.input_path.c_str(),
                     st.message.c_str());
        return 1;
    }

    vbi::mcap::Writer writer;
    st = writer.open(opts.output_path, default_atomic_writer_opts());
    if (!st) {
        std::fprintf(stderr, "vbi-bag extract: failed to open output '%s': %s\n",
                     opts.output_path.c_str(), st.message.c_str());
        return 1;
    }
    st = writer.add_metadata(make_v2_bag_metadata());
    if (!st) {
        writer.abort();
        std::fprintf(stderr, "vbi-bag extract: failed to write metadata: %s\n", st.message.c_str());
        return 1;
    }

    const bool is_v2 = is_v2_bag(reader);
    MsgMetaLookup meta_lookup(reader);
    std::vector<MsgMetaEntry> out_meta;

    vbi::mcap::ReadFilter filter;
    filter.topics.insert(opts.topics.begin(), opts.topics.end());
    filter.start_time_ns = opts.start_ns;
    filter.end_time_ns = opts.end_ns;
    filter.use_publish_time = opts.use_publish_time;

    ChannelCopyMapper mapper;
    vbi::mcap::Status write_err = vbi::mcap::Status::Ok();
    st = reader.read_messages(
        [&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
            const vbi::mcap::Schema* schema) -> bool {
            uint16_t new_cid = 0U;
            write_err = mapper.ensure(writer, ch, schema, new_cid);
            if (!write_err) {
                return false;
            }
            write_err = writer.write_message(new_cid, msg.sequence, msg.log_time, msg.publish_time,
                                             msg.data.data(), msg.data.size());
            if (!write_err) {
                return false;
            }
            const auto meta = meta_lookup.find(msg);
            out_meta.push_back(MsgMetaEntry{
                new_cid,
                meta.has_value() ? meta->flags : static_cast<uint16_t>(0U),
                msg.sequence,
                msg.log_time,
                meta.has_value() ? meta->sensor_ts_ns : (is_v2 ? 0ULL : msg.publish_time),
                meta.has_value() ? meta->trace_id : 0ULL,
            });
            return true;
        },
        filter);
    if (!st) {
        writer.abort();
        std::fprintf(stderr, "vbi-bag extract: read error: %s\n", st.message.c_str());
        return 1;
    }
    if (!write_err) {
        writer.abort();
        std::fprintf(stderr, "vbi-bag extract: write error: %s\n", write_err.message.c_str());
        return 1;
    }

    if (!out_meta.empty()) {
        st = writer.add_attachment(make_msg_meta_attachment(out_meta));
        if (!st) {
            writer.abort();
            std::fprintf(stderr, "vbi-bag extract: attachment error: %s\n", st.message.c_str());
            return 1;
        }
    }

    const uint64_t count = writer.message_count();
    st = writer.close();
    if (!st) {
        std::fprintf(stderr, "vbi-bag extract: finalize error: %s\n", st.message.c_str());
        return 1;
    }

    nlohmann::json j = {
        {"status", "ok"},
        {"input", opts.input_path},
        {"output", opts.output_path},
        {"messages", count},
    };
    std::printf("%s\n", j.dump().c_str());
    return 0;
}

int run_merge(const MergeOptions& opts) {
    if (opts.output_path.empty() || opts.input_paths.empty()) {
        std::fprintf(stderr, "vbi-bag merge: --output and at least one <input> are required\n");
        return 2;
    }

    struct InputCursor {
        vbi::mcap::Reader reader;
        vbi::mcap::MessageStream stream;
        vbi::mcap::Message msg;
        const vbi::mcap::Channel* ch{nullptr};
        const vbi::mcap::Schema* schema{nullptr};
        std::optional<MsgMetaLookup> meta_lookup;
        bool is_v2{false};
        bool has_more{false};
    };

    std::vector<InputCursor> inputs(opts.input_paths.size());
    for (std::size_t i = 0U; i < opts.input_paths.size(); ++i) {
        vbi::mcap::Status st = inputs[i].reader.open(opts.input_paths[i]);
        if (!st) {
            std::fprintf(stderr, "vbi-bag merge: failed to open '%s': %s\n",
                         opts.input_paths[i].c_str(), st.message.c_str());
            return 1;
        }
        inputs[i].is_v2 = is_v2_bag(inputs[i].reader);
        inputs[i].meta_lookup.emplace(inputs[i].reader);
        st = inputs[i].reader.open_stream(inputs[i].stream);
        if (!st) {
            std::fprintf(stderr, "vbi-bag merge: failed to open stream '%s': %s\n",
                         opts.input_paths[i].c_str(), st.message.c_str());
            return 1;
        }
        st = inputs[i].reader.next(inputs[i].stream, inputs[i].msg, inputs[i].ch, inputs[i].schema,
                                   inputs[i].has_more);
        if (!st) {
            std::fprintf(stderr, "vbi-bag merge: read error in '%s': %s\n",
                         opts.input_paths[i].c_str(), st.message.c_str());
            return 1;
        }
    }

    vbi::mcap::Writer writer;
    vbi::mcap::Status st = writer.open(opts.output_path, default_atomic_writer_opts());
    if (!st) {
        std::fprintf(stderr, "vbi-bag merge: failed to open output '%s': %s\n",
                     opts.output_path.c_str(), st.message.c_str());
        return 1;
    }
    st = writer.add_metadata(make_v2_bag_metadata());
    if (!st) {
        writer.abort();
        std::fprintf(stderr, "vbi-bag merge: metadata error: %s\n", st.message.c_str());
        return 1;
    }

    struct HeapEntry {
        uint64_t log_time{0U};
        std::size_t input_idx{0U};
        bool operator>(const HeapEntry& other) const noexcept {
            if (log_time != other.log_time) {
                return log_time > other.log_time;
            }
            return input_idx > other.input_idx;
        }
    };
    std::priority_queue<HeapEntry, std::vector<HeapEntry>, std::greater<HeapEntry>> pq;
    for (std::size_t i = 0U; i < inputs.size(); ++i) {
        if (inputs[i].has_more) {
            pq.push(HeapEntry{inputs[i].msg.log_time, i});
        }
    }

    ChannelCopyMapper mapper;
    std::vector<MsgMetaEntry> out_meta;
    while (!pq.empty()) {
        const auto top = pq.top();
        pq.pop();
        auto& cur = inputs[top.input_idx];
        uint16_t new_cid = 0U;
        st = mapper.ensure(writer, *cur.ch, cur.schema, new_cid);
        if (!st) {
            writer.abort();
            std::fprintf(stderr, "vbi-bag merge: schema/channel error: %s\n", st.message.c_str());
            return 1;
        }
        st = writer.write_message(new_cid, cur.msg.sequence, cur.msg.log_time, cur.msg.publish_time,
                                  cur.msg.data.data(), cur.msg.data.size());
        if (!st) {
            writer.abort();
            std::fprintf(stderr, "vbi-bag merge: write error: %s\n", st.message.c_str());
            return 1;
        }
        const auto meta = cur.meta_lookup->find(cur.msg);
        out_meta.push_back(MsgMetaEntry{
            new_cid,
            meta.has_value() ? meta->flags : static_cast<uint16_t>(0U),
            cur.msg.sequence,
            cur.msg.log_time,
            meta.has_value() ? meta->sensor_ts_ns : (cur.is_v2 ? 0ULL : cur.msg.publish_time),
            meta.has_value() ? meta->trace_id : 0ULL,
        });
        st = cur.reader.next(cur.stream, cur.msg, cur.ch, cur.schema, cur.has_more);
        if (!st) {
            writer.abort();
            std::fprintf(stderr, "vbi-bag merge: read error: %s\n", st.message.c_str());
            return 1;
        }
        if (cur.has_more) {
            pq.push(HeapEntry{cur.msg.log_time, top.input_idx});
        }
    }

    if (!out_meta.empty()) {
        st = writer.add_attachment(make_msg_meta_attachment(out_meta));
        if (!st) {
            writer.abort();
            std::fprintf(stderr, "vbi-bag merge: attachment error: %s\n", st.message.c_str());
            return 1;
        }
    }

    const uint64_t count = writer.message_count();
    st = writer.close();
    if (!st) {
        std::fprintf(stderr, "vbi-bag merge: finalize error: %s\n", st.message.c_str());
        return 1;
    }

    nlohmann::json j = {
        {"status", "ok"},
        {"inputs", opts.input_paths},
        {"output", opts.output_path},
        {"messages", count},
    };
    std::printf("%s\n", j.dump().c_str());
    return 0;
}

int run_split(const SplitOptions& opts) {
    if (opts.input_path.empty() || opts.output_prefix.empty() || opts.split_bytes == 0U) {
        std::fprintf(stderr,
                     "vbi-bag split: --output PREFIX, --split-bytes N (>0), and <input> are "
                     "required\n");
        return 2;
    }

    vbi::mcap::Reader reader;
    vbi::mcap::Status st = reader.open(opts.input_path);
    if (!st) {
        std::fprintf(stderr, "vbi-bag split: failed to open '%s': %s\n", opts.input_path.c_str(),
                     st.message.c_str());
        return 1;
    }

    vbi::mcap::Writer writer;
    ChannelCopyMapper mapper;
    std::size_t part_idx = 0U;
    std::vector<std::string> outputs;
    uint64_t total_msgs = 0U;
    vbi::mcap::Status write_err = vbi::mcap::Status::Ok();
    const bool is_v2 = is_v2_bag(reader);
    MsgMetaLookup meta_lookup(reader);
    std::vector<MsgMetaEntry> part_meta;

    auto open_part = [&]() -> vbi::mcap::Status {
        mapper.reset();
        part_meta.clear();
        const auto p = make_split_part_path(opts.output_prefix, part_idx);
        vbi::mcap::Status ost = writer.open(p, default_atomic_writer_opts());
        if (!ost) {
            return ost;
        }
        return writer.add_metadata(make_v2_bag_metadata());
    };
    auto close_part = [&]() -> vbi::mcap::Status {
        if (!writer.is_open()) {
            return vbi::mcap::Status::Ok();
        }
        if (!part_meta.empty()) {
            vbi::mcap::Status ast = writer.add_attachment(make_msg_meta_attachment(part_meta));
            if (!ast) {
                writer.abort();
                part_meta.clear();
                return ast;
            }
            part_meta.clear();
        }
        const auto p = writer.output_path().string();
        vbi::mcap::Status cst = writer.close();
        if (cst) {
            outputs.push_back(p);
            ++part_idx;
        }
        return cst;
    };

    st = reader.read_messages([&](const vbi::mcap::Message& msg, const vbi::mcap::Channel& ch,
                                  const vbi::mcap::Schema* schema) -> bool {
        if (writer.is_open() && writer.message_count() > 0U &&
            writer.bytes_written() + 31U + msg.data.size() > opts.split_bytes) {
            write_err = close_part();
            if (!write_err) {
                return false;
            }
        }
        if (!writer.is_open()) {
            write_err = open_part();
            if (!write_err) {
                return false;
            }
        }
        uint16_t new_cid = 0U;
        write_err = mapper.ensure(writer, ch, schema, new_cid);
        if (!write_err) {
            return false;
        }
        write_err = writer.write_message(new_cid, msg.sequence, msg.log_time, msg.publish_time,
                                         msg.data.data(), msg.data.size());
        if (!write_err) {
            return false;
        }
        const auto meta = meta_lookup.find(msg);
        part_meta.push_back(MsgMetaEntry{
            new_cid,
            meta.has_value() ? meta->flags : static_cast<uint16_t>(0U),
            msg.sequence,
            msg.log_time,
            meta.has_value() ? meta->sensor_ts_ns : (is_v2 ? 0ULL : msg.publish_time),
            meta.has_value() ? meta->trace_id : 0ULL,
        });
        ++total_msgs;
        return true;
    });

    if (!st) {
        writer.abort();
        std::fprintf(stderr, "vbi-bag split: read error: %s\n", st.message.c_str());
        return 1;
    }
    if (!write_err) {
        writer.abort();
        std::fprintf(stderr, "vbi-bag split: write error: %s\n", write_err.message.c_str());
        return 1;
    }

    if (!writer.is_open() && outputs.empty()) {
        st = open_part();
        if (!st) {
            std::fprintf(stderr, "vbi-bag split: open empty part failed: %s\n", st.message.c_str());
            return 1;
        }
    }
    st = close_part();
    if (!st) {
        std::fprintf(stderr, "vbi-bag split: finalize error: %s\n", st.message.c_str());
        return 1;
    }

    nlohmann::json j = {
        {"status", "ok"},
        {"input", opts.input_path},
        {"outputs", outputs},
        {"messages", total_msgs},
    };
    std::printf("%s\n", j.dump().c_str());
    return 0;
}

} // namespace vbi::bag
