#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "vbi/mcap.hpp"

namespace vbi::bag {

struct RecordOptions {
    std::vector<std::string> topics;
    std::optional<std::string> profile_path;
    std::string output_path;
    std::optional<uint64_t> max_queue_bytes;
    std::optional<uint64_t> split_bytes;
    std::optional<double> duration_sec;
    std::optional<std::string> root_path;
    std::optional<std::string> schema_dir;
    std::optional<double> event_before_sec;
    std::optional<double> event_after_sec;
    std::optional<std::string> trigger_topic;
    bool verify_on_close{false};
    std::string compression{"auto"};
    uint64_t chunk_size_bytes{4ULL * 1024ULL * 1024ULL};
    bool use_chunks{true};
};

int run_record(const RecordOptions& opts);

} // namespace vbi::bag
