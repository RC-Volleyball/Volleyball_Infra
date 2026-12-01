#include "shm_inspect.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "vbi/meta.hpp"

namespace vbi::diag {
namespace {

constexpr std::size_t kMaxShmFiles = 4096U;
constexpr std::size_t kMaxShmDirEntries = 16384U;
constexpr std::size_t kMaxProcEntries = 32768U;
constexpr std::size_t kMaxProcMapsPerPid = 8192U;
constexpr std::size_t kMaxMapsBytes = 8U * 1024U * 1024U;
constexpr std::size_t kMaxSmallProcBytes = 16384U;

class FdGuard {
  public:
    FdGuard() noexcept = default;
    explicit FdGuard(int fd) noexcept : fd_(fd) {}
    ~FdGuard() { reset(); }

    FdGuard(const FdGuard&) = delete;
    FdGuard& operator=(const FdGuard&) = delete;

    FdGuard(FdGuard&& other) noexcept : fd_(other.release()) {}
    FdGuard& operator=(FdGuard&& other) noexcept {
        if (this != &other) {
            reset(other.release());
        }
        return *this;
    }

    int get() const noexcept { return fd_; }
    bool valid() const noexcept { return fd_ >= 0; }

    int release() noexcept {
        const int old = fd_;
        fd_ = -1;
        return old;
    }

    void reset(int next_fd = -1) noexcept {
        if (fd_ >= 0) {
            ::close(fd_);
        }
        fd_ = next_fd;
    }

  private:
    int fd_{-1};
};

bool prefix_match(std::string_view value, std::string_view prefix) noexcept {
    return value.size() >= prefix.size() && value.substr(0U, prefix.size()) == prefix;
}

bool valid_native_name(std::string_view value) noexcept {
    if (value.empty()) {
        return false;
    }
    constexpr std::string_view kAllowed =
        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-";
    return value.find_first_not_of(kAllowed) == std::string_view::npos;
}

bool parse_uint64(std::string_view text, uint64_t& out, int base = 10) noexcept {
    if (text.empty()) {
        return false;
    }
    const auto res = std::from_chars(text.data(), text.data() + text.size(), out, base);
    return res.ec == std::errc{} && res.ptr == text.data() + text.size();
}

bool parse_pid_name(std::string_view name, int32_t& pid_out) noexcept {
    if (name.empty()) {
        return false;
    }
    for (const char ch : name) {
        if (ch < '0' || ch > '9') {
            return false;
        }
    }
    uint64_t val = 0U;
    if (!parse_uint64(name, val, 10) || val == 0U || val > 0x7FFFFFFFU) {
        return false;
    }
    pid_out = static_cast<int32_t>(val);
    return true;
}

bool read_at_bounded(int dir_fd, const char* rel_path, std::size_t max_bytes, std::string& out,
                     int& err_out) {
    out.clear();
    err_out = 0;
    FdGuard fd(::openat(dir_fd, rel_path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK));
    if (!fd.valid()) {
        err_out = errno;
        return false;
    }
    std::array<char, 4096U> buf{};
    for (;;) {
        const ssize_t n = ::read(fd.get(), buf.data(), buf.size());
        if (n == 0) {
            return true;
        }
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            err_out = errno;
            return false;
        }
        const auto count = static_cast<std::size_t>(n);
        if (out.size() + count > max_bytes) {
            err_out = EMSGSIZE;
            return false;
        }
        out.append(buf.data(), count);
    }
}

bool parse_start_ticks(std::string_view stat_content, uint64_t& ticks_out) {
    // Field 2 (comm) may contain spaces and ')'; field 3 begins right after the last ')'.
    const auto rparen = stat_content.rfind(')');
    if (rparen == std::string_view::npos || rparen + 1U >= stat_content.size()) {
        return false;
    }
    std::istringstream iss(std::string(stat_content.substr(rparen + 1U)));
    std::string token;
    for (std::size_t field = 3U; field <= 22U; ++field) {
        if (!(iss >> token)) {
            return false;
        }
    }
    return parse_uint64(token, ticks_out, 10);
}

std::string trim_copy(std::string_view text) {
    while (!text.empty() && (text.back() == '\n' || text.back() == '\r' || text.back() == ' ' ||
                             text.back() == '\t')) {
        text.remove_suffix(1U);
    }
    while (!text.empty() && (text.front() == ' ' || text.front() == '\t')) {
        text.remove_prefix(1U);
    }
    return std::string(text);
}

void scan_shm_dir(const ShmInspectOptions& opts, ShmReport& report) {
    FdGuard shm_fd(::open(opts.shm_dir.c_str(), O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC));
    if (!shm_fd.valid()) {
        report.errors.emplace_back("shm_directory_unavailable");
        return;
    }

    struct stat dir_stat{};
    if (::fstat(shm_fd.get(), &dir_stat) != 0) {
        report.errors.emplace_back("shm_directory_stat_failed");
        return;
    }
    report.shm_device = static_cast<uint64_t>(dir_stat.st_dev);
    report.shm_inode = static_cast<uint64_t>(dir_stat.st_ino);

    const int dup_fd = ::dup(shm_fd.get());
    if (dup_fd < 0) {
        report.errors.emplace_back("shm_directory_dup_failed");
        return;
    }
    DIR* stream = ::fdopendir(dup_fd);
    if (stream == nullptr) {
        ::close(dup_fd);
        report.errors.emplace_back("shm_directory_fdopendir_failed");
        return;
    }
    const auto dir_closer = [](DIR* d) { ::closedir(d); };
    std::unique_ptr<DIR, decltype(dir_closer)> dir_guard(stream, dir_closer);

    std::size_t visited = 0U;
    for (;;) {
        errno = 0;
        const struct dirent* entry = ::readdir(stream);
        if (entry == nullptr) {
            if (errno != 0) {
                report.errors.emplace_back("shm_directory_read_failed");
            }
            break;
        }
        if (++visited > kMaxShmDirEntries) {
            report.warnings.emplace_back("shm_directory_entry_limit_reached");
            break;
        }
        const std::string_view name(entry->d_name);
        if (name == "." || name == "..") {
            continue;
        }
        if (!prefix_match(name, opts.prefix)) {
            continue;
        }
        if (!valid_native_name(name)) {
            report.warnings.emplace_back("shm_entry_invalid_name");
            continue;
        }
        if (report.files.size() >= kMaxShmFiles) {
            report.warnings.emplace_back("shm_file_limit_reached");
            break;
        }
        struct stat st{};
        if (::fstatat(shm_fd.get(), entry->d_name, &st, AT_SYMLINK_NOFOLLOW) != 0) {
            report.warnings.emplace_back("shm_entry_vanished");
            continue;
        }
        if (!S_ISREG(st.st_mode) || st.st_size < 0 || st.st_blocks < 0 || st.st_ctim.tv_sec < 0 ||
            st.st_ctim.tv_nsec < 0) {
            report.warnings.emplace_back("shm_entry_not_regular");
            continue;
        }

        ShmFileInfo info;
        info.name = std::string(name);
        info.path = opts.shm_dir + "/" + info.name;
        info.device = static_cast<uint64_t>(st.st_dev);
        info.inode = static_cast<uint64_t>(st.st_ino);
        info.ctime_ns = static_cast<uint64_t>(st.st_ctim.tv_sec) * 1000000000ULL +
                        static_cast<uint64_t>(st.st_ctim.tv_nsec);
        info.size_bytes = static_cast<uint64_t>(st.st_size);
        info.allocated_bytes = static_cast<uint64_t>(st.st_blocks) * 512ULL;
        info.status = "orphaned";
        report.files.push_back(std::move(info));
    }

    std::sort(report.files.begin(), report.files.end(),
              [](const ShmFileInfo& a, const ShmFileInfo& b) { return a.path < b.path; });
}

bool parse_maps_for_pid(int proc_pid_fd, const ShmInspectOptions& opts, uint64_t shm_device,
                        std::vector<ShmMappingInfo>& out, bool& hit_limit) {
    out.clear();
    hit_limit = false;
    std::string maps_text;
    int err = 0;
    if (!read_at_bounded(proc_pid_fd, "maps", kMaxMapsBytes, maps_text, err)) {
        return false;
    }

    std::string dir_prefix = opts.shm_dir;
    if (dir_prefix.empty() || dir_prefix.back() != '/') {
        dir_prefix.push_back('/');
    }
    const std::string match_prefix = dir_prefix + opts.prefix;
    constexpr std::string_view kDeletedSuffix = " (deleted)";

    std::istringstream iss(maps_text);
    std::string line;
    while (std::getline(iss, line)) {
        std::istringstream lss(line);
        std::string range;
        std::string perms;
        std::string offset_str;
        std::string dev_str;
        std::string inode_str;
        if (!(lss >> range >> perms >> offset_str >> dev_str >> inode_str)) {
            continue;
        }
        std::string path;
        std::getline(lss >> std::ws, path);
        if (!prefix_match(path, match_prefix)) {
            continue;
        }

        const auto dash = range.find('-');
        const auto colon = dev_str.find(':');
        if (dash == std::string::npos || colon == std::string::npos) {
            continue;
        }
        uint64_t start = 0U;
        uint64_t end = 0U;
        uint64_t offset = 0U;
        uint64_t inode = 0U;
        uint64_t maj = 0U;
        uint64_t min = 0U;
        if (!parse_uint64(std::string_view(range).substr(0U, dash), start, 16) ||
            !parse_uint64(std::string_view(range).substr(dash + 1U), end, 16) || end <= start ||
            !parse_uint64(offset_str, offset, 16) || !parse_uint64(inode_str, inode, 10) ||
            !parse_uint64(std::string_view(dev_str).substr(0U, colon), maj, 16) ||
            !parse_uint64(std::string_view(dev_str).substr(colon + 1U), min, 16) ||
            maj > 0xFFFFFFFFULL || min > 0xFFFFFFFFULL) {
            continue;
        }
        const uint64_t dev = static_cast<uint64_t>(
            ::makedev(static_cast<unsigned>(maj), static_cast<unsigned>(min)));
        if (shm_device != 0U && dev != shm_device) {
            continue;
        }

        bool deleted = false;
        if (path.size() >= kDeletedSuffix.size() &&
            path.compare(path.size() - kDeletedSuffix.size(), kDeletedSuffix.size(),
                         kDeletedSuffix) == 0) {
            deleted = true;
            path.resize(path.size() - kDeletedSuffix.size());
        }

        if (path.size() <= dir_prefix.size()) {
            continue;
        }
        const std::string_view base_name = std::string_view(path).substr(dir_prefix.size());
        if (!valid_native_name(base_name)) {
            continue;
        }

        if (out.size() >= kMaxProcMapsPerPid) {
            hit_limit = true;
            break;
        }
        out.push_back(ShmMappingInfo{std::move(path), std::move(perms), dev, inode, offset,
                                     end - start, deleted});
    }
    return true;
}

void scan_proc_mappings(const ShmInspectOptions& opts, ShmReport& report, uint64_t deadline_ns) {
    FdGuard proc_fd(::open("/proc", O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC));
    if (!proc_fd.valid()) {
        report.errors.emplace_back("proc_directory_unavailable");
        return;
    }
    const int dup_fd = ::dup(proc_fd.get());
    if (dup_fd < 0) {
        report.errors.emplace_back("proc_directory_dup_failed");
        return;
    }
    DIR* stream = ::fdopendir(dup_fd);
    if (stream == nullptr) {
        ::close(dup_fd);
        report.errors.emplace_back("proc_directory_fdopendir_failed");
        return;
    }
    const auto dir_closer = [](DIR* d) { ::closedir(d); };
    std::unique_ptr<DIR, decltype(dir_closer)> dir_guard(stream, dir_closer);

    std::size_t visited = 0U;
    for (;;) {
        if (vbi::now_boottime_ns() > deadline_ns) {
            report.warnings.emplace_back("proc_scan_timeout");
            break;
        }
        errno = 0;
        const struct dirent* entry = ::readdir(stream);
        if (entry == nullptr) {
            if (errno != 0) {
                report.warnings.emplace_back("proc_directory_read_error");
            }
            break;
        }
        if (++visited > kMaxProcEntries) {
            report.warnings.emplace_back("proc_entry_limit_reached");
            break;
        }

        int32_t pid = 0;
        if (!parse_pid_name(entry->d_name, pid)) {
            continue;
        }

        FdGuard pid_fd(::openat(proc_fd.get(), entry->d_name,
                                O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC));
        if (!pid_fd.valid()) {
            if (errno == EACCES || errno == EPERM) {
                ++report.summary.skipped_processes;
            }
            continue;
        }

        std::string stat_before;
        int err = 0;
        uint64_t ticks_before = 0U;
        if (!read_at_bounded(pid_fd.get(), "stat", kMaxSmallProcBytes, stat_before, err) ||
            !parse_start_ticks(stat_before, ticks_before)) {
            if (err == EACCES || err == EPERM) {
                ++report.summary.skipped_processes;
            }
            continue;
        }

        std::vector<ShmMappingInfo> found;
        bool hit_limit = false;
        if (!parse_maps_for_pid(pid_fd.get(), opts, report.shm_device, found, hit_limit)) {
            ++report.summary.skipped_processes;
            continue;
        }
        if (hit_limit) {
            report.warnings.emplace_back("process_mapping_limit_reached");
        }
        if (found.empty()) {
            continue;
        }

        // Verify PID was not recycled during maps read.
        std::string stat_after;
        uint64_t ticks_after = 0U;
        if (!read_at_bounded(pid_fd.get(), "stat", kMaxSmallProcBytes, stat_after, err) ||
            !parse_start_ticks(stat_after, ticks_after) || ticks_after != ticks_before) {
            continue;
        }

        std::string comm_raw;
        std::string comm;
        if (read_at_bounded(pid_fd.get(), "comm", 1024U, comm_raw, err)) {
            comm = trim_copy(comm_raw);
        }

        for (const auto& mapping : found) {
            if (mapping.deleted) {
                report.deleted.push_back(DeletedMappingInfo{pid, comm, mapping});
            }
        }

        report.processes.push_back(
            ShmProcessInfo{pid, std::move(comm), ticks_before, std::move(found)});
    }

    std::sort(report.processes.begin(), report.processes.end(),
              [](const ShmProcessInfo& a, const ShmProcessInfo& b) { return a.pid < b.pid; });
}

void cross_reference(ShmReport& report) {
    // Index mappings by (device, inode) and fallback path for live files.
    std::map<std::pair<uint64_t, uint64_t>, std::set<int32_t>> inode_to_pids;
    std::map<std::string, std::set<int32_t>> path_to_pids;

    for (const auto& proc : report.processes) {
        for (const auto& m : proc.mappings) {
            if (!m.deleted) {
                inode_to_pids[{m.device, m.inode}].insert(proc.pid);
                path_to_pids[m.path].insert(proc.pid);
            }
        }
    }

    for (auto& file : report.files) {
        std::set<int32_t> pids;
        if (const auto it = inode_to_pids.find({file.device, file.inode});
            it != inode_to_pids.end()) {
            pids.insert(it->second.begin(), it->second.end());
        }
        if (const auto it = path_to_pids.find(file.path); it != path_to_pids.end()) {
            pids.insert(it->second.begin(), it->second.end());
        }
        file.mapped_pids.assign(pids.begin(), pids.end());
        file.status = file.mapped_pids.empty() ? "orphaned" : "active";

        report.summary.total_bytes += file.size_bytes;
        report.summary.total_allocated_bytes += file.allocated_bytes;
        if (file.status == "active") {
            ++report.summary.active_files;
        } else {
            ++report.summary.orphaned_files;
        }
    }

    report.summary.total_files = report.files.size();
    report.summary.deleted_mappings = report.deleted.size();
    report.summary.mapped_processes = report.processes.size();
}

} // namespace

ShmReport inspect_shm(const ShmInspectOptions& opts) {
    const uint64_t start_ns = vbi::now_boottime_ns();
    const uint64_t deadline_ns = start_ns + opts.timeout_ms * 1000000ULL;

    ShmReport report;
    report.prefix = opts.prefix;
    report.shm_dir = opts.shm_dir;
    report.observed_at_ns = start_ns;

    scan_shm_dir(opts, report);
    if (report.errors.empty()) {
        scan_proc_mappings(opts, report, deadline_ns);
    }
    cross_reference(report);

    report.complete = report.errors.empty();
    const uint64_t end_ns = vbi::now_boottime_ns();
    report.elapsed_ns = (end_ns >= start_ns) ? (end_ns - start_ns) : 0ULL;
    return report;
}

nlohmann::json shm_report_to_json(const ShmReport& report) {
    nlohmann::json files_json = nlohmann::json::array();
    for (const auto& f : report.files) {
        files_json.push_back({
            {"name", f.name},
            {"path", f.path},
            {"device", f.device},
            {"inode", f.inode},
            {"ctime_ns", f.ctime_ns},
            {"size_bytes", f.size_bytes},
            {"allocated_bytes", f.allocated_bytes},
            {"status", f.status},
            {"mapped_pids", f.mapped_pids},
        });
    }

    nlohmann::json procs_json = nlohmann::json::array();
    for (const auto& p : report.processes) {
        nlohmann::json maps_json = nlohmann::json::array();
        for (const auto& m : p.mappings) {
            maps_json.push_back({
                {"path", m.path},
                {"permissions", m.permissions},
                {"device", m.device},
                {"inode", m.inode},
                {"offset", m.offset},
                {"length_bytes", m.length_bytes},
                {"deleted", m.deleted},
            });
        }
        procs_json.push_back({
            {"pid", p.pid},
            {"comm", p.comm},
            {"start_ticks", p.start_ticks},
            {"mappings", std::move(maps_json)},
        });
    }

    nlohmann::json deleted_json = nlohmann::json::array();
    for (const auto& d : report.deleted) {
        deleted_json.push_back({
            {"pid", d.pid},
            {"comm", d.comm},
            {"path", d.mapping.path},
            {"inode", d.mapping.inode},
            {"length_bytes", d.mapping.length_bytes},
        });
    }

    return nlohmann::json{
        {"prefix", report.prefix},
        {"shm_dir", report.shm_dir},
        {"shm_device", report.shm_device},
        {"shm_inode", report.shm_inode},
        {"observed_at_ns", report.observed_at_ns},
        {"elapsed_ns", report.elapsed_ns},
        {"complete", report.complete},
        {"summary",
         {
             {"total_files", report.summary.total_files},
             {"active_files", report.summary.active_files},
             {"orphaned_files", report.summary.orphaned_files},
             {"deleted_mappings", report.summary.deleted_mappings},
             {"total_bytes", report.summary.total_bytes},
             {"total_allocated_bytes", report.summary.total_allocated_bytes},
             {"mapped_processes", report.summary.mapped_processes},
             {"skipped_processes", report.summary.skipped_processes},
         }},
        {"files", std::move(files_json)},
        {"processes", std::move(procs_json)},
        {"deleted", std::move(deleted_json)},
        {"warnings", report.warnings},
        {"errors", report.errors},
    };
}

} // namespace vbi::diag
