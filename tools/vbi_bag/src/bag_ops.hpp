#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace vbi::bag {

struct InfoOptions {
    std::string input_path;
    bool json{false};
};

struct PlayOptions {
    std::string input_path;
    double rate{1.0};
    std::vector<std::string> topics;
    std::vector<std::pair<std::string, std::string>> remaps;
    std::optional<std::string> root_path;
    bool loop{false};
};

struct ExtractOptions {
    std::string input_path;
    std::string output_path;
    std::optional<uint64_t> start_ns;
    std::optional<uint64_t> end_ns;
    std::vector<std::string> topics;
    bool use_publish_time{false};
};

struct MergeOptions {
    std::vector<std::string> input_paths;
    std::string output_path;
};

struct SplitOptions {
    std::string input_path;
    std::string output_prefix;
    uint64_t split_bytes{0U};
};

int run_info(const InfoOptions& opts);
int run_play(const PlayOptions& opts);
int run_extract(const ExtractOptions& opts);
int run_merge(const MergeOptions& opts);
int run_split(const SplitOptions& opts);

} // namespace vbi::bag
