#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

#include "iox2/iceoryx2.hpp"
#include "shm_inspect.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"

namespace {

using nlohmann::json;

struct CommonOpts {
    std::string root_path;
    std::string iox2_prefix{"iox2_"};
    std::string topic_prefix;
    bool json_output{false};
};

struct BundleOpts {
    std::string out_dir;
    bool include_shm{false};
    bool include_topics{false};
    bool include_nodes{false};
    bool include_sys{false};
    uint64_t max_bytes{16ULL * 1024ULL * 1024ULL};
};

const char* pattern_to_str(iox2::MessagingPattern pat) noexcept {
    switch (pat) {
    case iox2::MessagingPattern::PublishSubscribe:
        return "publish_subscribe";
    case iox2::MessagingPattern::Event:
        return "event";
    case iox2::MessagingPattern::RequestResponse:
        return "request_response";
    case iox2::MessagingPattern::Blackboard:
        return "blackboard";
    }
    return "unknown";
}

std::string hex_node_id(const iox2::UniqueNodeId& id) {
    std::ostringstream oss;
    oss << std::hex << std::setfill('0') << std::setw(16) << id.value_high() << std::setw(16)
        << id.value_low();
    return oss.str();
}

iox2::Config build_iox2_config(const CommonOpts& opts) {
    auto cfg = iox2::Config::global_config().to_owned();
    if (!opts.root_path.empty()) {
        auto p = iox2::bb::Path::create(opts.root_path.c_str());
        if (!p.has_value()) {
            std::fprintf(stderr, "Invalid --root-path: %s\n", opts.root_path.c_str());
            std::exit(2);
        }
        cfg.global().set_root_path(*p);
    }
    if (!opts.iox2_prefix.empty()) {
        auto f = iox2::bb::FileName::create(opts.iox2_prefix.c_str());
        if (!f.has_value()) {
            std::fprintf(stderr, "Invalid --prefix: %s\n", opts.iox2_prefix.c_str());
            std::exit(2);
        }
        cfg.global().set_prefix(*f);
    }
    return cfg;
}

json collect_topics_json(const CommonOpts& opts, bool& ok_out) {
    auto cfg = build_iox2_config(opts);
    json topics = json::array();
    std::vector<std::string> errors;

    if (!opts.root_path.empty() && !std::filesystem::exists(opts.root_path)) {
        ok_out = true;
        return json{
            {"root_path", opts.root_path},
            {"prefix", opts.iox2_prefix},
            {"observed_at_ns", vbi::now_boottime_ns()},
            {"count", 0},
            {"topics", topics},
            {"errors", errors},
        };
    }

    auto res = iox2::Service<iox2::ServiceType::Ipc>::list(
        cfg.view(), [&](iox2::ServiceDetails<iox2::ServiceType::Ipc> svc) {
            const auto& sc = svc.static_details;
            const std::string name = sc.name();
            if (!opts.topic_prefix.empty() && name.rfind(opts.topic_prefix, 0U) != 0U) {
                return iox2::CallbackProgression::Continue;
            }
            const auto attrs = sc.attributes();
            const vbi::ServiceDescriptor desc = vbi::read_descriptor(attrs);
            json attr_map = json::object();
            const uint64_t attr_count = attrs.number_of_attributes();
            for (uint64_t i = 0U; i < attr_count; ++i) {
                const auto attr = attrs[i];
                const auto k = attr.key();
                const auto v = attr.value();
                attr_map[std::string(k.unchecked_access().c_str(), k.size())] =
                    std::string(v.unchecked_access().c_str(), v.size());
            }

            json entry{
                {"name", name},
                {"id", sc.id()},
                {"pattern", pattern_to_str(sc.messaging_pattern())},
                {"vbi",
                 {
                     {"encoding", desc.encoding},
                     {"schema", desc.schema},
                     {"schema_hash", desc.schema_hash},
                 }},
                {"attributes", std::move(attr_map)},
            };

            if (sc.messaging_pattern() == iox2::MessagingPattern::PublishSubscribe) {
                const auto ps = sc.publish_subscribe();
                const auto types = ps.message_type_details();
                entry["qos"] = {
                    {"max_nodes", ps.max_nodes()},
                    {"max_publishers", ps.max_publishers()},
                    {"max_subscribers", ps.max_subscribers()},
                    {"history_size", ps.history_size()},
                    {"subscriber_max_buffer_size", ps.subscriber_max_buffer_size()},
                    {"subscriber_max_borrowed_samples", ps.subscriber_max_borrowed_samples()},
                    {"has_safe_overflow", ps.has_safe_overflow()},
                };
                entry["types"] = {
                    {"payload", types.payload().type_name()},
                    {"user_header", types.user_header().type_name()},
                    {"user_header_bytes", types.user_header().size()},
                };
            }
            topics.push_back(std::move(entry));
            return iox2::CallbackProgression::Continue;
        });

    if (!res.has_value()) {
        errors.emplace_back("service_list_failed");
        ok_out = false;
    } else {
        ok_out = true;
    }

    std::sort(topics.begin(), topics.end(), [](const json& a, const json& b) {
        return a.value("name", "") < b.value("name", "");
    });

    return json{
        {"root_path", opts.root_path.empty() ? "default" : opts.root_path},
        {"prefix", opts.iox2_prefix},
        {"observed_at_ns", vbi::now_boottime_ns()},
        {"count", topics.size()},
        {"topics", std::move(topics)},
        {"errors", std::move(errors)},
    };
}

json collect_nodes_json(const CommonOpts& opts, bool& ok_out) {
    auto cfg = build_iox2_config(opts);
    json nodes = json::array();
    std::vector<std::string> errors;

    if (!opts.root_path.empty() && !std::filesystem::exists(opts.root_path)) {
        ok_out = true;
        return json{
            {"root_path", opts.root_path},
            {"prefix", opts.iox2_prefix},
            {"observed_at_ns", vbi::now_boottime_ns()},
            {"count", 0},
            {"nodes", nodes},
            {"errors", errors},
        };
    }

    auto res = iox2::Node<iox2::ServiceType::Ipc>::list(
        cfg.view(), [&](iox2::NodeState<iox2::ServiceType::Ipc> node_state) {
            json entry;
            const auto& root_id = node_state.node_id();
            entry["node_id"] = hex_node_id(root_id);
            const auto pid_res = root_id.pid<iox2::ServiceType::Ipc>();
            if (pid_res.has_value()) {
                entry["pid"] = *pid_res;
            }

            node_state.alive([&](iox2::AliveNodeView<iox2::ServiceType::Ipc>& view) {
                entry["state"] = "alive";
                if (view.details().has_value()) {
                    const auto& det = *view.details();
                    entry["name"] = det.name().to_string().unchecked_access().c_str();
                    entry["executable"] = det.executable().as_string().unchecked_access().c_str();
                }
            });
            node_state.dead([&](iox2::DeadNodeView<iox2::ServiceType::Ipc>& view) {
                entry["state"] = "dead";
                const auto det = view.details();
                if (det.has_value()) {
                    entry["name"] = det->name().to_string().unchecked_access().c_str();
                    entry["executable"] = det->executable().as_string().unchecked_access().c_str();
                }
            });
            node_state.inaccessible([&](iox2::UniqueNodeId&) { entry["state"] = "inaccessible"; });
            node_state.undefined([&](iox2::UniqueNodeId&) { entry["state"] = "undefined"; });

            nodes.push_back(std::move(entry));
            return iox2::CallbackProgression::Continue;
        });

    if (!res.has_value()) {
        errors.emplace_back("node_list_failed");
        ok_out = false;
    } else {
        ok_out = true;
    }

    return json{
        {"root_path", opts.root_path.empty() ? "default" : opts.root_path},
        {"prefix", opts.iox2_prefix},
        {"observed_at_ns", vbi::now_boottime_ns()},
        {"count", nodes.size()},
        {"nodes", std::move(nodes)},
        {"errors", std::move(errors)},
    };
}

json collect_sys_snapshot_json() {
    json out{{"observed_at_ns", vbi::now_boottime_ns()}};
    std::ifstream meminfo("/proc/meminfo");
    if (meminfo.is_open()) {
        std::string line;
        while (std::getline(meminfo, line)) {
            std::istringstream iss(line);
            std::string key;
            uint64_t val = 0U;
            if (iss >> key >> val) {
                if (key == "MemTotal:") {
                    out["mem_total_bytes"] = val * 1024ULL;
                } else if (key == "MemAvailable:") {
                    out["mem_available_bytes"] = val * 1024ULL;
                }
            }
        }
    }
    std::ifstream loadavg("/proc/loadavg");
    if (loadavg.is_open()) {
        std::string l1, l5, l15;
        if (loadavg >> l1 >> l5 >> l15) {
            out["loadavg"] = {l1, l5, l15};
        }
    }
    return out;
}

void print_shm_human(const vbi::diag::ShmReport& r) {
    std::printf("SHM prefix=%s dir=%s files=%llu (active=%llu orphaned=%llu deleted_maps=%llu "
                "bytes=%llu)\n",
                r.prefix.c_str(), r.shm_dir.c_str(),
                static_cast<unsigned long long>(r.summary.total_files),
                static_cast<unsigned long long>(r.summary.active_files),
                static_cast<unsigned long long>(r.summary.orphaned_files),
                static_cast<unsigned long long>(r.summary.deleted_mappings),
                static_cast<unsigned long long>(r.summary.total_bytes));
    for (const auto& f : r.files) {
        std::printf("  [%s] %s size=%llu alloc=%llu pids=%zu\n", f.status.c_str(), f.name.c_str(),
                    static_cast<unsigned long long>(f.size_bytes),
                    static_cast<unsigned long long>(f.allocated_bytes), f.mapped_pids.size());
    }
    for (const auto& d : r.deleted) {
        std::printf("  [deleted] pid=%d (%s) %s len=%llu\n", d.pid, d.comm.c_str(),
                    d.mapping.path.c_str(),
                    static_cast<unsigned long long>(d.mapping.length_bytes));
    }
}

void print_topics_human(const json& j) {
    std::printf("Topics (%zu):\n", j["topics"].size());
    for (const auto& t : j["topics"]) {
        const auto enc = t["vbi"].value("encoding", "");
        const auto sch = t["vbi"].value("schema", "");
        std::printf("  %s  [%s] encoding=%s schema=%s\n", t.value("name", "").c_str(),
                    t.value("pattern", "").c_str(), enc.c_str(), sch.c_str());
    }
}

void print_nodes_human(const json& j) {
    std::printf("Nodes (%zu):\n", j["nodes"].size());
    for (const auto& n : j["nodes"]) {
        const int32_t pid = n.value("pid", -1);
        std::printf("  [%s] id=%s pid=%d name=%s exe=%s\n", n.value("state", "").c_str(),
                    n.value("node_id", "").c_str(), pid, n.value("name", "").c_str(),
                    n.value("executable", "").c_str());
    }
}

bool write_bounded_json(const std::filesystem::path& path, const json& doc, uint64_t budget_left,
                        uint64_t& written_bytes, uint64_t& hash_out) {
    const std::string text = doc.dump(2) + "\n";
    if (text.size() > budget_left) {
        return false;
    }
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open()) {
        return false;
    }
    ofs.write(text.data(), static_cast<std::streamsize>(text.size()));
    if (!ofs.good()) {
        return false;
    }
    written_bytes = text.size();
    hash_out = vbi::fnv1a_64(text);
    return true;
}

void print_usage() {
    std::printf("Usage: vbi-diag <subcommand> [options]\n"
                "Subcommands:\n"
                "  shm     [--prefix iox2_] [--json]\n"
                "  topics  [--root-path DIR] [--prefix iox2_] [--topic-prefix P] [--json]\n"
                "  nodes   [--root-path DIR] [--prefix iox2_] [--json]\n"
                "  bundle  --out DIR [--shm] [--topics] [--nodes] [--sys] [--root-path DIR]\n"
                "          [--prefix iox2_] [--max-bytes N] [--json]\n");
}

} // namespace

int main(int argc, char** argv) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    if (argc < 2) {
        print_usage();
        return 2;
    }
    const std::string_view cmd(argv[1]);
    if (cmd == "--help" || cmd == "-h") {
        print_usage();
        return 0;
    }

    CommonOpts common;
    BundleOpts bundle_opts;
    bool any_bundle_section = false;

    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto next_val = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--prefix") {
            common.iox2_prefix = next_val("--prefix");
        } else if (arg == "--topic-prefix") {
            common.topic_prefix = next_val("--topic-prefix");
        } else if (arg == "--root-path" || arg == "--root-dir") {
            common.root_path = next_val(argv[i]);
        } else if (arg == "--json") {
            common.json_output = true;
        } else if (arg == "--out") {
            bundle_opts.out_dir = next_val("--out");
        } else if (arg == "--shm") {
            bundle_opts.include_shm = true;
            any_bundle_section = true;
        } else if (arg == "--topics") {
            bundle_opts.include_topics = true;
            any_bundle_section = true;
        } else if (arg == "--nodes") {
            bundle_opts.include_nodes = true;
            any_bundle_section = true;
        } else if (arg == "--sys") {
            bundle_opts.include_sys = true;
            any_bundle_section = true;
        } else if (arg == "--max-bytes") {
            bundle_opts.max_bytes = std::strtoull(next_val("--max-bytes"), nullptr, 10);
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::fprintf(stderr, "Unknown option: %s\n", argv[i]);
            return 2;
        }
    }

    if (cmd == "shm") {
        vbi::diag::ShmInspectOptions opts;
        opts.prefix = common.iox2_prefix;
        const auto report = vbi::diag::inspect_shm(opts);
        if (common.json_output) {
            std::printf("%s\n", vbi::diag::shm_report_to_json(report).dump(2).c_str());
        } else {
            print_shm_human(report);
        }
        return report.complete ? 0 : 1;
    }

    if (cmd == "topics") {
        bool ok = false;
        const json j = collect_topics_json(common, ok);
        if (common.json_output) {
            std::printf("%s\n", j.dump(2).c_str());
        } else {
            print_topics_human(j);
        }
        return ok ? 0 : 1;
    }

    if (cmd == "nodes") {
        bool ok = false;
        const json j = collect_nodes_json(common, ok);
        if (common.json_output) {
            std::printf("%s\n", j.dump(2).c_str());
        } else {
            print_nodes_human(j);
        }
        return ok ? 0 : 1;
    }

    if (cmd == "bundle") {
        if (bundle_opts.out_dir.empty()) {
            std::fprintf(stderr, "bundle requires --out DIR\n");
            return 2;
        }
        if (!any_bundle_section) {
            bundle_opts.include_shm = true;
            bundle_opts.include_topics = true;
            bundle_opts.include_nodes = true;
            bundle_opts.include_sys = true;
        }

        const std::filesystem::path out_dir(bundle_opts.out_dir);
        std::error_code ec;
        std::filesystem::create_directories(out_dir, ec);
        if (ec) {
            std::fprintf(stderr, "Failed to create bundle dir: %s\n", ec.message().c_str());
            return 1;
        }

        json bundle{
            {"schema", "vbi.diag.bundle.v1"},
            {"created_at_ns", vbi::now_boottime_ns()},
            {"root_path", common.root_path.empty() ? "default" : common.root_path},
            {"prefix", common.iox2_prefix},
            {"max_bytes", bundle_opts.max_bytes},
            {"truncated", false},
        };
        json attachments = json::array();
        uint64_t total_written = 0U;
        bool truncated = false;

        auto emit_section = [&](const std::string& key, const std::string& filename,
                                const json& data) {
            bundle[key] = data;
            uint64_t bytes = 0U;
            uint64_t hash = 0U;
            const uint64_t remaining = (bundle_opts.max_bytes > total_written)
                                           ? (bundle_opts.max_bytes - total_written)
                                           : 0U;
            if (write_bounded_json(out_dir / filename, data, remaining, bytes, hash)) {
                total_written += bytes;
                attachments.push_back({
                    {"name", key},
                    {"file", filename},
                    {"bytes", bytes},
                    {"fnv1a_64", hash},
                });
            } else {
                truncated = true;
            }
        };

        if (bundle_opts.include_shm) {
            vbi::diag::ShmInspectOptions shm_opts;
            shm_opts.prefix = common.iox2_prefix;
            emit_section("shm", "shm.json",
                         vbi::diag::shm_report_to_json(vbi::diag::inspect_shm(shm_opts)));
        }
        if (bundle_opts.include_topics) {
            bool ok = false;
            emit_section("topics", "topics.json", collect_topics_json(common, ok));
        }
        if (bundle_opts.include_nodes) {
            bool ok = false;
            emit_section("nodes", "nodes.json", collect_nodes_json(common, ok));
        }
        if (bundle_opts.include_sys) {
            emit_section("sys", "sys.json", collect_sys_snapshot_json());
        }

        bundle["truncated"] = truncated;
        uint64_t bundle_bytes = 0U;
        uint64_t bundle_hash = 0U;
        const uint64_t rem_bundle =
            (bundle_opts.max_bytes > total_written) ? (bundle_opts.max_bytes - total_written) : 0U;
        if (write_bounded_json(out_dir / "bundle.json", bundle, rem_bundle, bundle_bytes,
                               bundle_hash)) {
            total_written += bundle_bytes;
            attachments.push_back({
                {"name", "bundle"},
                {"file", "bundle.json"},
                {"bytes", bundle_bytes},
                {"fnv1a_64", bundle_hash},
            });
        } else {
            // If full bundle exceeded remaining budget, write a compact summary instead.
            truncated = true;
            json compact{
                {"schema", "vbi.diag.bundle.v1"},
                {"created_at_ns", bundle["created_at_ns"]},
                {"truncated", true},
                {"sections_attached", attachments.size()},
            };
            const std::string compact_text = compact.dump(2) + "\n";
            std::ofstream ofs(out_dir / "bundle.json", std::ios::binary | std::ios::trunc);
            if (ofs.is_open()) {
                ofs.write(compact_text.data(), static_cast<std::streamsize>(compact_text.size()));
                total_written += compact_text.size();
                attachments.push_back({
                    {"name", "bundle"},
                    {"file", "bundle.json"},
                    {"bytes", compact_text.size()},
                    {"fnv1a_64", vbi::fnv1a_64(compact_text)},
                });
            }
        }

        const json manifest{
            {"schema", "vbi.diag.manifest.v1"},
            {"output_dir", out_dir.string()},
            {"max_bytes", bundle_opts.max_bytes},
            {"total_bytes", total_written},
            {"truncated", truncated},
            {"attachments", attachments},
        };
        const std::string manifest_text = manifest.dump(2) + "\n";
        std::ofstream mfs(out_dir / "manifest.json", std::ios::binary | std::ios::trunc);
        if (!mfs.is_open()) {
            std::fprintf(stderr, "Failed to write manifest.json\n");
            return 1;
        }
        mfs.write(manifest_text.data(), static_cast<std::streamsize>(manifest_text.size()));
        if (!mfs.good()) {
            std::fprintf(stderr, "Failed to flush manifest.json\n");
            return 1;
        }

        if (common.json_output) {
            std::printf("%s\n", manifest.dump(2).c_str());
        } else {
            std::printf("Bundle written to %s (%zu attachments, %llu bytes, truncated=%s)\n",
                        out_dir.c_str(), attachments.size(),
                        static_cast<unsigned long long>(total_written),
                        truncated ? "true" : "false");
        }
        return 0;
    }

    std::fprintf(stderr, "Unknown subcommand: %s\n", argv[1]);
    print_usage();
    return 2;
}
