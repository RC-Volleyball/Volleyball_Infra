#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "vbi/control.hpp"
#include "vbi/meta.hpp"

namespace {

std::atomic<bool> g_stop{false};

void handle_signal(int /*sig*/) { g_stop.store(true, std::memory_order_relaxed); }

struct Options {
    int32_t pid{vbi::control::kNoPid};
    bool once{false};
    bool json{false};
    bool force_publish{false};
    bool no_ipc{false};
    std::string root_path;
    std::string topic_prefix;
    uint64_t interval_ms{500U};
    bool interval_set{false};
    uint64_t count{0U};
    double duration_sec{0.0};
};

Options parse_args(int argc, char** argv) {
    Options opts;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        auto next_val = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--pid") {
            opts.pid = static_cast<int32_t>(std::strtol(next_val("--pid"), nullptr, 10));
        } else if (arg == "--once") {
            opts.once = true;
        } else if (arg == "--json") {
            opts.json = true;
        } else if (arg == "--publish") {
            opts.force_publish = true;
        } else if (arg == "--no-ipc") {
            opts.no_ipc = true;
        } else if (arg == "--root-path" || arg == "--root-dir") {
            opts.root_path = next_val(argv[i]);
        } else if (arg == "--prefix") {
            opts.topic_prefix = next_val("--prefix");
        } else if (arg == "--interval-ms") {
            opts.interval_ms =
                std::max<uint64_t>(10U, std::strtoull(next_val("--interval-ms"), nullptr, 10));
            opts.interval_set = true;
        } else if (arg == "--count") {
            opts.count = std::strtoull(next_val("--count"), nullptr, 10);
        } else if (arg == "--duration") {
            opts.duration_sec = std::strtod(next_val("--duration"), nullptr);
        } else if (arg == "--help" || arg == "-h") {
            std::printf("Usage: vbi-sys [--pid PID] [--once] [--json] [--publish] [--no-ipc]\n"
                        "               [--root-path DIR] [--prefix P] [--interval-ms MS]\n"
                        "               [--count N] [--duration SEC]\n");
            std::exit(0);
        } else {
            std::fprintf(stderr, "Unknown argument: %s\n", argv[i]);
            std::exit(2);
        }
    }
    if (opts.once && !opts.interval_set) {
        opts.interval_ms = 80U;
    }
    if (opts.once && opts.count == 0U) {
        opts.count = 1U;
    }
    return opts;
}

struct CpuTicks {
    uint64_t total{0U};
    uint64_t idle{0U};
    bool valid{false};
};

CpuTicks read_proc_stat_cpu() {
    std::ifstream ifs("/proc/stat");
    if (!ifs.is_open()) {
        return {};
    }
    std::string line;
    if (!std::getline(ifs, line)) {
        return {};
    }
    std::istringstream iss(line);
    std::string label;
    if (!(iss >> label) || label != "cpu") {
        return {};
    }
    std::vector<uint64_t> cols;
    uint64_t v = 0U;
    while (iss >> v) {
        cols.push_back(v);
    }
    if (cols.size() < 4U) {
        return {};
    }
    uint64_t total = 0U;
    for (const uint64_t c : cols) {
        total += c;
    }
    const uint64_t idle = cols[3] + (cols.size() > 4U ? cols[4] : 0U);
    return CpuTicks{total, idle, true};
}

struct ProcSnapshot {
    uint64_t ticks{0U};
    bool valid{false};
};

ProcSnapshot read_pid_cpu_ticks(int32_t pid) {
    if (pid <= 0) {
        return {};
    }
    const std::string path = "/proc/" + std::to_string(pid) + "/stat";
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return {};
    }
    std::string content;
    if (!std::getline(ifs, content)) {
        return {};
    }
    const auto rparen = content.rfind(')');
    if (rparen == std::string::npos || rparen + 1U >= content.size()) {
        return {};
    }
    std::istringstream iss(content.substr(rparen + 1U));
    std::string tok;
    uint64_t utime = 0U;
    uint64_t stime = 0U;
    for (std::size_t field = 3U; field <= 15U; ++field) {
        if (!(iss >> tok)) {
            return {};
        }
        if (field == 14U) {
            utime = std::strtoull(tok.c_str(), nullptr, 10);
        } else if (field == 15U) {
            stime = std::strtoull(tok.c_str(), nullptr, 10);
        }
    }
    return ProcSnapshot{utime + stime, true};
}

uint64_t read_pid_rss_bytes(int32_t pid) {
    if (pid <= 0) {
        return vbi::control::kUnavailableBytes;
    }
    const std::string path = "/proc/" + std::to_string(pid) + "/status";
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return vbi::control::kUnavailableBytes;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.rfind("VmRSS:", 0U) == 0U) {
            std::istringstream iss(line.substr(6U));
            uint64_t kb = 0U;
            if (iss >> kb) {
                return kb * 1024ULL;
            }
            break;
        }
    }
    return vbi::control::kUnavailableBytes;
}

void read_meminfo(uint64_t& used_out, uint64_t& total_out) {
    used_out = vbi::control::kUnavailableBytes;
    total_out = vbi::control::kUnavailableBytes;
    std::ifstream ifs("/proc/meminfo");
    if (!ifs.is_open()) {
        return;
    }
    std::optional<uint64_t> mem_total_kb;
    std::optional<uint64_t> mem_avail_kb;
    std::optional<uint64_t> mem_free_kb;
    std::optional<uint64_t> buffers_kb;
    std::optional<uint64_t> cached_kb;

    std::string line;
    while (std::getline(ifs, line)) {
        std::istringstream iss(line);
        std::string key;
        uint64_t val = 0U;
        if (!(iss >> key >> val)) {
            continue;
        }
        if (key == "MemTotal:") {
            mem_total_kb = val;
        } else if (key == "MemAvailable:") {
            mem_avail_kb = val;
        } else if (key == "MemFree:") {
            mem_free_kb = val;
        } else if (key == "Buffers:") {
            buffers_kb = val;
        } else if (key == "Cached:") {
            cached_kb = val;
        }
    }
    if (!mem_total_kb.has_value()) {
        return;
    }
    total_out = (*mem_total_kb) * 1024ULL;
    if (mem_avail_kb.has_value()) {
        const uint64_t used_kb =
            (*mem_total_kb > *mem_avail_kb) ? (*mem_total_kb - *mem_avail_kb) : 0ULL;
        used_out = used_kb * 1024ULL;
    } else if (mem_free_kb.has_value()) {
        const uint64_t avail_kb =
            *mem_free_kb + buffers_kb.value_or(0ULL) + cached_kb.value_or(0ULL);
        const uint64_t used_kb = (*mem_total_kb > avail_kb) ? (*mem_total_kb - avail_kb) : 0ULL;
        used_out = used_kb * 1024ULL;
    }
}

bool parse_int32_file(const std::filesystem::path& path, int32_t& value_out) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return false;
    }
    std::string text;
    if (!std::getline(ifs, text)) {
        return false;
    }
    while (!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r')) {
        text.pop_back();
    }
    if (text.empty()) {
        return false;
    }
    int32_t parsed = 0;
    const auto res = std::from_chars(text.data(), text.data() + text.size(), parsed, 10);
    if (res.ec != std::errc{} || res.ptr != text.data() + text.size()) {
        return false;
    }
    value_out = parsed;
    return true;
}

double read_jetson_gpu_util_pct() {
    // Jetson sysfs reports 0..1000 (tenths of a percent).
    int32_t raw_load = 0;
    if (!parse_int32_file("/sys/devices/gpu.0/load", raw_load) || raw_load < 0) {
        return vbi::control::kUnavailablePct;
    }
    return std::clamp(static_cast<double>(raw_load) / 10.0, 0.0, 100.0);
}

int32_t read_thermal_mc() {
    std::error_code ec;
    const std::filesystem::path thermal_dir("/sys/class/thermal");
    if (!std::filesystem::exists(thermal_dir, ec)) {
        return vbi::control::kUnavailableThermalMc;
    }
    std::optional<int32_t> max_mc;
    for (const auto& entry : std::filesystem::directory_iterator(thermal_dir, ec)) {
        if (ec) {
            break;
        }
        const std::string name = entry.path().filename().string();
        if (name.rfind("thermal_zone", 0U) != 0U) {
            continue;
        }
        int32_t temp_mc = 0;
        if (!parse_int32_file(entry.path() / "temp", temp_mc)) {
            continue;
        }
        // Filter uncalibrated 0 K ACPI sentinels (-273200 mC) while preserving genuine readings.
        if (temp_mc <= -200000 || temp_mc >= 250000) {
            continue;
        }
        if (!max_mc.has_value() || temp_mc > *max_mc) {
            max_mc = temp_mc;
        }
    }
    return max_mc.value_or(vbi::control::kUnavailableThermalMc);
}

vbi::control::SystemStats sample_stats(int32_t pid, const CpuTicks& prev_cpu,
                                       const CpuTicks& curr_cpu, const ProcSnapshot& prev_proc,
                                       const ProcSnapshot& curr_proc) {
    vbi::control::SystemStats stats{};
    stats.stamp_ns = vbi::now_boottime_ns();
    stats.pid = (pid > 0) ? pid : vbi::control::kNoPid;

    if (prev_cpu.valid && curr_cpu.valid && curr_cpu.total > prev_cpu.total) {
        const uint64_t d_total = curr_cpu.total - prev_cpu.total;
        const uint64_t d_idle =
            (curr_cpu.idle >= prev_cpu.idle) ? (curr_cpu.idle - prev_cpu.idle) : 0ULL;
        const uint64_t d_busy = (d_total >= d_idle) ? (d_total - d_idle) : 0ULL;
        stats.cpu_total_pct = std::clamp(
            100.0 * static_cast<double>(d_busy) / static_cast<double>(d_total), 0.0, 100.0);

        if (pid > 0 && prev_proc.valid && curr_proc.valid && curr_proc.ticks >= prev_proc.ticks) {
            const uint64_t d_proc = curr_proc.ticks - prev_proc.ticks;
            stats.cpu_proc_pct = std::clamp(
                100.0 * static_cast<double>(d_proc) / static_cast<double>(d_total), 0.0, 100.0);
        }
    }

    read_meminfo(stats.mem_used_bytes, stats.mem_total_bytes);
    stats.proc_rss_bytes = read_pid_rss_bytes(pid);
    stats.gpu_util_pct = read_jetson_gpu_util_pct();
    stats.thermal_mc = read_thermal_mc();
    return stats;
}

nlohmann::json stats_to_json(const vbi::control::SystemStats& s) {
    return nlohmann::json{
        {"stamp_ns", s.stamp_ns},
        {"pid", s.pid},
        {"cpu_total_pct", s.cpu_total_pct},
        {"cpu_proc_pct", s.cpu_proc_pct},
        {"mem_used_bytes", s.mem_used_bytes},
        {"mem_total_bytes", s.mem_total_bytes},
        {"proc_rss_bytes", s.proc_rss_bytes},
        {"gpu_util_pct", s.gpu_util_pct},
        {"thermal_mc", s.thermal_mc},
        {"available",
         {
             {"cpu_total_pct", s.cpu_total_pct >= 0.0},
             {"cpu_proc_pct", s.cpu_proc_pct >= 0.0},
             {"mem_used_bytes", s.mem_used_bytes != vbi::control::kUnavailableBytes},
             {"mem_total_bytes", s.mem_total_bytes != vbi::control::kUnavailableBytes},
             {"proc_rss_bytes", s.proc_rss_bytes != vbi::control::kUnavailableBytes},
             {"gpu_util_pct", s.gpu_util_pct >= 0.0},
             {"thermal_mc", s.thermal_mc != vbi::control::kUnavailableThermalMc},
         }},
    };
}

} // namespace

int main(int argc, char** argv) {
    using namespace vbi::control;
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    const Options opts = parse_args(argc, argv);

    const bool should_publish = !opts.no_ipc && (opts.force_publish || !opts.root_path.empty() ||
                                                 !(opts.once && opts.json));

    std::optional<ControlBus> bus;
    std::optional<PodPublisher<SystemStats>> pub;
    if (should_publish) {
        ControlBusOptions bus_opts;
        bus_opts.root_path = opts.root_path;
        bus_opts.topic_prefix = opts.topic_prefix;
        bus_opts.node_name = "vbi_sys";
        bus_opts.source_name = "vbi_sys";
        bus.emplace(bus_opts);
        pub.emplace(bus->open_sys_stats_pub());
    }

    CpuTicks prev_cpu = read_proc_stat_cpu();
    ProcSnapshot prev_proc = read_pid_cpu_ticks(opts.pid);

    const uint64_t start_ns = vbi::now_boottime_ns();
    const uint64_t duration_ns =
        (opts.duration_sec > 0.0) ? static_cast<uint64_t>(opts.duration_sec * 1e9) : 0ULL;

    uint64_t emitted = 0U;
    while (!g_stop.load(std::memory_order_relaxed)) {
        if (opts.count > 0U && emitted >= opts.count) {
            break;
        }
        const uint64_t now_ns = vbi::now_boottime_ns();
        if (duration_ns > 0U && (now_ns - start_ns) >= duration_ns) {
            break;
        }

        if (bus.has_value()) {
            if (!bus->wait_ms(opts.interval_ms)) {
                break;
            }
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(opts.interval_ms));
        }

        const CpuTicks curr_cpu = read_proc_stat_cpu();
        const ProcSnapshot curr_proc = read_pid_cpu_ticks(opts.pid);
        const SystemStats stats = sample_stats(opts.pid, prev_cpu, curr_cpu, prev_proc, curr_proc);
        prev_cpu = curr_cpu;
        prev_proc = curr_proc;

        if (pub.has_value()) {
            (void)pub->publish(stats, stats.stamp_ns, emitted + 1U);
        }
        if (opts.json) {
            std::printf("%s\n", stats_to_json(stats).dump(opts.once ? 2 : -1).c_str());
            std::fflush(stdout);
        }
        ++emitted;
    }

    return 0;
}
