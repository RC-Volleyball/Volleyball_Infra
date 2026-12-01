#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace vbi::diag {

struct ShmFileInfo {
    std::string name;
    std::string path;
    uint64_t device{0U};
    uint64_t inode{0U};
    uint64_t ctime_ns{0U};
    uint64_t size_bytes{0U};
    uint64_t allocated_bytes{0U};
    std::string status; // "active" or "orphaned"
    std::vector<int32_t> mapped_pids;
};

struct ShmMappingInfo {
    std::string path;
    std::string permissions;
    uint64_t device{0U};
    uint64_t inode{0U};
    uint64_t offset{0U};
    uint64_t length_bytes{0U};
    bool deleted{false};
};

struct ShmProcessInfo {
    int32_t pid{0};
    std::string comm;
    uint64_t start_ticks{0U};
    std::vector<ShmMappingInfo> mappings;
};

struct DeletedMappingInfo {
    int32_t pid{0};
    std::string comm;
    ShmMappingInfo mapping;
};

struct ShmSummary {
    uint64_t total_files{0U};
    uint64_t active_files{0U};
    uint64_t orphaned_files{0U};
    uint64_t deleted_mappings{0U};
    uint64_t total_bytes{0U};
    uint64_t total_allocated_bytes{0U};
    uint64_t mapped_processes{0U};
    uint64_t skipped_processes{0U};
};

struct ShmReport {
    std::string prefix{"iox2_"};
    std::string shm_dir{"/dev/shm"};
    uint64_t shm_device{0U};
    uint64_t shm_inode{0U};
    uint64_t observed_at_ns{0U};
    uint64_t elapsed_ns{0U};
    bool complete{false};
    ShmSummary summary{};
    std::vector<ShmFileInfo> files;
    std::vector<ShmProcessInfo> processes;
    std::vector<DeletedMappingInfo> deleted;
    std::vector<std::string> warnings;
    std::vector<std::string> errors;
};

struct ShmInspectOptions {
    std::string prefix{"iox2_"};
    std::string shm_dir{"/dev/shm"};
    uint64_t timeout_ms{5000U};
};

/// Read-only inspection of /dev/shm + /proc/<pid>/maps without any UDS sockets.
ShmReport inspect_shm(const ShmInspectOptions& opts = {});

/// Serialize ShmReport to JSON.
nlohmann::json shm_report_to_json(const ShmReport& report);

} // namespace vbi::diag
