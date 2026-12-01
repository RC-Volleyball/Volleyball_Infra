#include <cerrno>
#include <charconv>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <string_view>

#include "bag_export.hpp"
#include "bag_ops.hpp"
#include "bag_record.hpp"

namespace {

void print_usage() {
    std::fprintf(stderr,
                 "Usage: vbi-bag <subcommand> [options]\n\n"
                 "Subcommands:\n"
                 "  record        Record native iceoryx2 topics to MCAP v0\n"
                 "  info          Inspect MCAP metadata, counts, timestamps, and sequence gaps\n"
                 "  play          Replay MCAP messages back onto native iceoryx2 topics\n"
                 "  extract       Extract time/topic subset from an MCAP file\n"
                 "  merge         Merge multiple MCAP files chronologically\n"
                 "  split         Split an MCAP file into size-bounded parts\n"
                 "  export-csv    Export MCAP messages (and decoded BallObservation3D/256) to CSV\n"
                 "  export-image  Export raw_image / sensor_msgs/msg/Image frames to PPM/PGM + "
                 "frames.csv\n");
}

bool parse_u64_arg(const char* s, uint64_t& out) {
    if (s == nullptr || s[0] == '\0') {
        return false;
    }
    const char* end = s + std::strlen(s);
    auto [ptr, ec] = std::from_chars(s, end, out);
    return ec == std::errc{} && ptr == end;
}

bool parse_u32_arg(const char* s, uint32_t& out) {
    uint64_t v = 0U;
    if (!parse_u64_arg(s, v) || v > 0xFFFFFFFFULL) {
        return false;
    }
    out = static_cast<uint32_t>(v);
    return true;
}

bool parse_double_arg(const char* s, double& out) {
    if (s == nullptr || s[0] == '\0') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    if (errno != 0 || end == s || *end != '\0') {
        return false;
    }
    out = v;
    return true;
}

const char* require_next(int argc, char** argv, int& i, const char* flag) {
    if (i + 1 >= argc) {
        std::fprintf(stderr, "Missing value for %s\n", flag);
        return nullptr;
    }
    return argv[++i];
}

int parse_and_run_record(int argc, char** argv) {
    vbi::bag::RecordOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--topic") {
            const char* v = require_next(argc, argv, i, "--topic");
            if (v == nullptr)
                return 2;
            opts.topics.emplace_back(v);
        } else if (arg == "--profile") {
            const char* v = require_next(argc, argv, i, "--profile");
            if (v == nullptr)
                return 2;
            opts.profile_path = v;
        } else if (arg == "--output" || arg == "-o") {
            const char* v = require_next(argc, argv, i, "--output");
            if (v == nullptr)
                return 2;
            opts.output_path = v;
        } else if (arg == "--max-queue-bytes") {
            const char* v = require_next(argc, argv, i, "--max-queue-bytes");
            uint64_t val = 0U;
            if (v == nullptr || !parse_u64_arg(v, val))
                return 2;
            opts.max_queue_bytes = val;
        } else if (arg == "--split-bytes") {
            const char* v = require_next(argc, argv, i, "--split-bytes");
            uint64_t val = 0U;
            if (v == nullptr || !parse_u64_arg(v, val))
                return 2;
            opts.split_bytes = val;
        } else if (arg == "--duration") {
            const char* v = require_next(argc, argv, i, "--duration");
            double val = 0.0;
            if (v == nullptr || !parse_double_arg(v, val))
                return 2;
            opts.duration_sec = val;
        } else if (arg == "--root-path") {
            const char* v = require_next(argc, argv, i, "--root-path");
            if (v == nullptr)
                return 2;
            opts.root_path = v;
        } else if (arg == "--schema-dir") {
            const char* v = require_next(argc, argv, i, "--schema-dir");
            if (v == nullptr)
                return 2;
            opts.schema_dir = v;
        } else if (arg == "--event-before") {
            const char* v = require_next(argc, argv, i, "--event-before");
            double val = 0.0;
            if (v == nullptr || !parse_double_arg(v, val))
                return 2;
            opts.event_before_sec = val;
        } else if (arg == "--event-after") {
            const char* v = require_next(argc, argv, i, "--event-after");
            double val = 0.0;
            if (v == nullptr || !parse_double_arg(v, val))
                return 2;
            opts.event_after_sec = val;
        } else if (arg == "--trigger-topic") {
            const char* v = require_next(argc, argv, i, "--trigger-topic");
            if (v == nullptr)
                return 2;
            opts.trigger_topic = v;
        } else if (arg == "--verify-on-close") {
            opts.verify_on_close = true;
        } else if (arg == "--compression") {
            const char* v = require_next(argc, argv, i, "--compression");
            if (v == nullptr)
                return 2;
            opts.compression = v;
        } else if (arg == "--chunk-size-bytes") {
            const char* v = require_next(argc, argv, i, "--chunk-size-bytes");
            uint64_t val = 0U;
            if (v == nullptr || !parse_u64_arg(v, val))
                return 2;
            opts.chunk_size_bytes = val;
        } else if (arg == "--unchunked") {
            opts.use_chunks = false;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else {
            std::fprintf(stderr, "Unknown option for record: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_record(opts);
}

int parse_and_run_info(int argc, char** argv) {
    vbi::bag::InfoOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--json") {
            opts.json = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_path = argv[i];
        } else {
            std::fprintf(stderr, "Unknown option for info: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_info(opts);
}

int parse_and_run_play(int argc, char** argv) {
    vbi::bag::PlayOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--rate") {
            const char* v = require_next(argc, argv, i, "--rate");
            if (v == nullptr || !parse_double_arg(v, opts.rate))
                return 2;
        } else if (arg == "--topic") {
            const char* v = require_next(argc, argv, i, "--topic");
            if (v == nullptr)
                return 2;
            opts.topics.emplace_back(v);
        } else if (arg == "--remap") {
            const char* v = require_next(argc, argv, i, "--remap");
            if (v == nullptr)
                return 2;
            const std::string_view sv(v);
            const std::size_t sep = sv.find(":=");
            if (sep == std::string_view::npos || sep == 0U || sep + 2U >= sv.size()) {
                std::fprintf(stderr, "Invalid --remap syntax '%s' (expected OLD:=NEW)\n", v);
                return 2;
            }
            opts.remaps.emplace_back(std::string(sv.substr(0U, sep)),
                                     std::string(sv.substr(sep + 2U)));
        } else if (arg == "--root-path") {
            const char* v = require_next(argc, argv, i, "--root-path");
            if (v == nullptr)
                return 2;
            opts.root_path = v;
        } else if (arg == "--loop") {
            opts.loop = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_path = argv[i];
        } else {
            std::fprintf(stderr, "Unknown option for play: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_play(opts);
}

int parse_and_run_extract(int argc, char** argv) {
    vbi::bag::ExtractOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--output" || arg == "-o") {
            const char* v = require_next(argc, argv, i, "--output");
            if (v == nullptr)
                return 2;
            opts.output_path = v;
        } else if (arg == "--start-nsec") {
            const char* v = require_next(argc, argv, i, "--start-nsec");
            uint64_t val = 0U;
            if (v == nullptr || !parse_u64_arg(v, val))
                return 2;
            opts.start_ns = val;
        } else if (arg == "--end-nsec") {
            const char* v = require_next(argc, argv, i, "--end-nsec");
            uint64_t val = 0U;
            if (v == nullptr || !parse_u64_arg(v, val))
                return 2;
            opts.end_ns = val;
        } else if (arg == "--topic") {
            const char* v = require_next(argc, argv, i, "--topic");
            if (v == nullptr)
                return 2;
            opts.topics.emplace_back(v);
        } else if (arg == "--by-publish-time") {
            opts.use_publish_time = true;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_path = argv[i];
        } else {
            std::fprintf(stderr, "Unknown option for extract: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_extract(opts);
}

int parse_and_run_merge(int argc, char** argv) {
    vbi::bag::MergeOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--output" || arg == "-o") {
            const char* v = require_next(argc, argv, i, "--output");
            if (v == nullptr)
                return 2;
            opts.output_path = v;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_paths.emplace_back(argv[i]);
        } else {
            std::fprintf(stderr, "Unknown option for merge: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_merge(opts);
}

int parse_and_run_split(int argc, char** argv) {
    vbi::bag::SplitOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--output" || arg == "-o") {
            const char* v = require_next(argc, argv, i, "--output");
            if (v == nullptr)
                return 2;
            opts.output_prefix = v;
        } else if (arg == "--split-bytes") {
            const char* v = require_next(argc, argv, i, "--split-bytes");
            if (v == nullptr || !parse_u64_arg(v, opts.split_bytes))
                return 2;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_path = argv[i];
        } else {
            std::fprintf(stderr, "Unknown option for split: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_split(opts);
}

int parse_and_run_export_csv(int argc, char** argv) {
    vbi::bag::ExportCsvOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--output" || arg == "-o") {
            const char* v = require_next(argc, argv, i, "--output");
            if (v == nullptr)
                return 2;
            opts.output_path = v;
        } else if (arg == "--topic") {
            const char* v = require_next(argc, argv, i, "--topic");
            if (v == nullptr)
                return 2;
            opts.topics.emplace_back(v);
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_path = argv[i];
        } else {
            std::fprintf(stderr, "Unknown option for export-csv: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_export_csv(opts);
}

int parse_and_run_export_image(int argc, char** argv) {
    vbi::bag::ExportImageOptions opts;
    for (int i = 2; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--output" || arg == "-o") {
            const char* v = require_next(argc, argv, i, "--output");
            if (v == nullptr)
                return 2;
            opts.output_dir = v;
        } else if (arg == "--topic") {
            const char* v = require_next(argc, argv, i, "--topic");
            if (v == nullptr)
                return 2;
            opts.topics.emplace_back(v);
        } else if (arg == "--width") {
            const char* v = require_next(argc, argv, i, "--width");
            uint32_t val = 0U;
            if (v == nullptr || !parse_u32_arg(v, val))
                return 2;
            opts.width = val;
        } else if (arg == "--height") {
            const char* v = require_next(argc, argv, i, "--height");
            uint32_t val = 0U;
            if (v == nullptr || !parse_u32_arg(v, val))
                return 2;
            opts.height = val;
        } else if (arg == "--channels") {
            const char* v = require_next(argc, argv, i, "--channels");
            uint32_t val = 0U;
            if (v == nullptr || !parse_u32_arg(v, val))
                return 2;
            opts.channels = val;
        } else if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        } else if (!arg.empty() && arg[0] != '-') {
            opts.input_path = argv[i];
        } else {
            std::fprintf(stderr, "Unknown option for export-image: %s\n", argv[i]);
            return 2;
        }
    }
    return vbi::bag::run_export_image(opts);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        print_usage();
        return 2;
    }
    const std::string_view sub(argv[1]);
    if (sub == "--help" || sub == "-h") {
        print_usage();
        return 0;
    }
    if (sub == "record") {
        return parse_and_run_record(argc, argv);
    }
    if (sub == "info") {
        return parse_and_run_info(argc, argv);
    }
    if (sub == "play") {
        return parse_and_run_play(argc, argv);
    }
    if (sub == "extract") {
        return parse_and_run_extract(argc, argv);
    }
    if (sub == "merge") {
        return parse_and_run_merge(argc, argv);
    }
    if (sub == "split") {
        return parse_and_run_split(argc, argv);
    }
    if (sub == "export-csv") {
        return parse_and_run_export_csv(argc, argv);
    }
    if (sub == "export-image") {
        return parse_and_run_export_image(argc, argv);
    }
    std::fprintf(stderr, "Unknown subcommand: %s\n", argv[1]);
    print_usage();
    return 2;
}
