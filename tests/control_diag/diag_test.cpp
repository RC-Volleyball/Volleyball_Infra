#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "vbi/control.hpp"
#include "vbi/meta.hpp"

namespace {

using nlohmann::json;
using namespace vbi::control;

struct TempDirGuard {
    std::string path;
    ~TempDirGuard() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

std::string make_temp_dir(const char* prefix) {
    const auto base = std::filesystem::temp_directory_path();
    std::string tmpl = (base / (std::string(prefix) + "_XXXXXX")).string();
    std::vector<char> buf(tmpl.begin(), tmpl.end());
    buf.push_back('\0');
    char* res = ::mkdtemp(buf.data());
    if (res == nullptr) {
        return {};
    }
    return std::string(res);
}

struct CmdResult {
    int exit_code{-1};
    std::string stdout_text;
    std::string stderr_text;
};

CmdResult run_exec(const char* bin_path, const std::vector<std::string>& args) {
    int out_pipe[2]{-1, -1};
    int err_pipe[2]{-1, -1};
    if (::pipe(out_pipe) != 0 || ::pipe(err_pipe) != 0) {
        return {};
    }

    const pid_t pid = ::fork();
    if (pid < 0) {
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);
        return {};
    }

    if (pid == 0) {
        ::dup2(out_pipe[1], STDOUT_FILENO);
        ::dup2(err_pipe[1], STDERR_FILENO);
        ::close(out_pipe[0]);
        ::close(out_pipe[1]);
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);

        std::vector<char*> argv;
        argv.push_back(const_cast<char*>(bin_path));
        for (const auto& a : args) {
            argv.push_back(const_cast<char*>(a.c_str()));
        }
        argv.push_back(nullptr);
        ::execv(bin_path, argv.data());
        ::_exit(127);
    }

    ::close(out_pipe[1]);
    ::close(err_pipe[1]);

    auto read_all = [](int fd) {
        std::string out;
        char buf[4096];
        for (;;) {
            const ssize_t n = ::read(fd, buf, sizeof(buf));
            if (n <= 0) {
                break;
            }
            out.append(buf, static_cast<std::size_t>(n));
        }
        ::close(fd);
        return out;
    };

    CmdResult res;
    res.stdout_text = read_all(out_pipe[0]);
    res.stderr_text = read_all(err_pipe[0]);

    int status = 0;
    if (::waitpid(pid, &status, 0) == pid && WIFEXITED(status)) {
        res.exit_code = WEXITSTATUS(status);
    }
    return res;
}

TEST(DiagTest, VbiSysOnceJsonReportsRealProcMetricsAndHonestSentinels) {
    const std::string pid_str = std::to_string(::getpid());
    const CmdResult res =
        run_exec(VBI_SYS_BIN_PATH, {"--once", "--json", "--pid", pid_str, "--interval-ms", "40"});
    ASSERT_EQ(res.exit_code, 0) << "stderr: " << res.stderr_text;

    const json j = json::parse(res.stdout_text);
    EXPECT_GT(j.at("stamp_ns").get<uint64_t>(), 0ULL);
    EXPECT_EQ(j.at("pid").get<int32_t>(), static_cast<int32_t>(::getpid()));

    const double cpu_total = j.at("cpu_total_pct").get<double>();
    EXPECT_GE(cpu_total, 0.0);
    EXPECT_LE(cpu_total, 100.0);

    const double cpu_proc = j.at("cpu_proc_pct").get<double>();
    EXPECT_GE(cpu_proc, 0.0);
    EXPECT_LE(cpu_proc, 100.0);

    const uint64_t mem_total = j.at("mem_total_bytes").get<uint64_t>();
    const uint64_t mem_used = j.at("mem_used_bytes").get<uint64_t>();
    const uint64_t proc_rss = j.at("proc_rss_bytes").get<uint64_t>();
    EXPECT_NE(mem_total, kUnavailableBytes);
    EXPECT_GT(mem_total, 0ULL);
    EXPECT_NE(mem_used, kUnavailableBytes);
    EXPECT_LE(mem_used, mem_total);
    EXPECT_NE(proc_rss, kUnavailableBytes);
    EXPECT_GT(proc_rss, 0ULL);

    if (!std::filesystem::exists("/sys/devices/gpu.0/load")) {
        EXPECT_DOUBLE_EQ(j.at("gpu_util_pct").get<double>(), kUnavailablePct);
        EXPECT_FALSE(j.at("available").at("gpu_util_pct").get<bool>());
    }
}

TEST(DiagTest, VbiSysPublishesSystemStatsOverIceoryx2) {
    const std::string root_dir = make_temp_dir("vbi_sys_ipc");
    ASSERT_FALSE(root_dir.empty());
    TempDirGuard guard{root_dir};

    ControlBusOptions opts;
    opts.root_path = root_dir;
    opts.node_name = "vbi_sys_test_sub";
    ControlBus bus(opts);
    auto sub = bus.open_sys_stats_sub();

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        const std::string pid_str = std::to_string(::getppid());
        const char* argv[] = {
            VBI_SYS_BIN_PATH, "--root-path", root_dir.c_str(), "--pid", pid_str.c_str(),
            "--interval-ms",  "30",          "--count",        "5",     nullptr};
        ::execv(VBI_SYS_BIN_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    uint64_t rx_count = 0U;
    SystemStats last_stats{};
    const uint64_t deadline = vbi::now_boottime_ns() + 5000000000ULL;
    while (rx_count < 2U && vbi::now_boottime_ns() < deadline) {
        sub.drain_zero_copy([&](const vbi::MsgHeader& hdr, const SystemStats& st) {
            if (vbi::valid_header(hdr) && hdr.payload_bytes == sizeof(SystemStats)) {
                last_stats = st;
                ++rx_count;
            }
        });
        if (rx_count < 2U) {
            (void)bus.wait_ms(5U);
        }
    }

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);

    ASSERT_GE(rx_count, 2U);
    EXPECT_GT(last_stats.stamp_ns, 0ULL);
    EXPECT_EQ(last_stats.pid, static_cast<int32_t>(::getpid()));
    EXPECT_GE(last_stats.cpu_total_pct, 0.0);
    EXPECT_NE(last_stats.mem_total_bytes, kUnavailableBytes);
    EXPECT_GT(last_stats.proc_rss_bytes, 0ULL);
}

TEST(DiagTest, VbiDiagShmTopicsNodesAndBundleAgainstLiveNode) {
    const std::string root_dir = make_temp_dir("vbi_diag_live");
    ASSERT_FALSE(root_dir.empty());
    TempDirGuard guard{root_dir};

    const std::string bundle_dir = make_temp_dir("vbi_diag_bundle");
    ASSERT_FALSE(bundle_dir.empty());
    TempDirGuard bundle_guard{bundle_dir};

    ControlBusOptions opts;
    opts.root_path = root_dir;
    opts.node_name = "diag_live_node";
    opts.source_name = "diag_live_node";
    ControlBus bus(opts);

    auto ball_pub = bus.open_ball_obs_pub();
    auto state_pub = bus.open_chassis_state_pub();

    BallObservation3D ball{};
    ball.stamp_ns = vbi::now_boottime_ns();
    ball.frame_idx = 1U;
    ball.valid = 1U;
    ASSERT_TRUE(ball_pub.publish(ball));

    ChassisState state{};
    state.stamp_ns = vbi::now_boottime_ns();
    state.seq = 1U;
    ASSERT_TRUE(state_pub.publish(state));

    // 1. topics --json
    const CmdResult topics_res =
        run_exec(VBI_DIAG_BIN_PATH, {"topics", "--root-path", root_dir, "--json"});
    ASSERT_EQ(topics_res.exit_code, 0) << topics_res.stderr_text;
    const json topics_json = json::parse(topics_res.stdout_text);
    ASSERT_GE(topics_json.at("count").get<std::size_t>(), 2U);

    bool found_ball = false;
    bool found_state = false;
    for (const auto& t : topics_json.at("topics")) {
        const std::string name = t.at("name").get<std::string>();
        if (name == kTopicBallObs) {
            found_ball = true;
            EXPECT_EQ(t.at("vbi").at("encoding").get<std::string>(), "pod");
            EXPECT_EQ(t.at("vbi").at("schema").get<std::string>(), BallObservation3D::kSchemaName);
        } else if (name == kTopicChassisState) {
            found_state = true;
            EXPECT_EQ(t.at("vbi").at("encoding").get<std::string>(), "pod");
            EXPECT_EQ(t.at("vbi").at("schema").get<std::string>(), ChassisState::kSchemaName);
        }
    }
    EXPECT_TRUE(found_ball);
    EXPECT_TRUE(found_state);

    // 2. nodes --json
    const CmdResult nodes_res =
        run_exec(VBI_DIAG_BIN_PATH, {"nodes", "--root-path", root_dir, "--json"});
    ASSERT_EQ(nodes_res.exit_code, 0) << nodes_res.stderr_text;
    const json nodes_json = json::parse(nodes_res.stdout_text);
    ASSERT_GE(nodes_json.at("count").get<std::size_t>(), 1U);
    bool found_self_node = false;
    for (const auto& n : nodes_json.at("nodes")) {
        if (n.value("state", "") == "alive" &&
            n.value("pid", -1) == static_cast<int32_t>(::getpid())) {
            found_self_node = true;
        }
    }
    EXPECT_TRUE(found_self_node);

    // 3. shm --json
    const CmdResult shm_res = run_exec(VBI_DIAG_BIN_PATH, {"shm", "--prefix", "iox2_", "--json"});
    ASSERT_EQ(shm_res.exit_code, 0) << shm_res.stderr_text;
    const json shm_json = json::parse(shm_res.stdout_text);
    EXPECT_TRUE(shm_json.at("complete").get<bool>());
    EXPECT_GE(shm_json.at("summary").at("active_files").get<uint64_t>(), 1ULL);
    EXPECT_GE(shm_json.at("summary").at("mapped_processes").get<uint64_t>(), 1ULL);

    // 4. bundle --out DIR --shm --topics --nodes --sys
    const CmdResult bundle_res = run_exec(
        VBI_DIAG_BIN_PATH, {"bundle", "--out", bundle_dir, "--shm", "--topics", "--nodes", "--sys",
                            "--root-path", root_dir, "--max-bytes", "1048576", "--json"});
    ASSERT_EQ(bundle_res.exit_code, 0) << bundle_res.stderr_text;
    const json manifest_json = json::parse(bundle_res.stdout_text);
    EXPECT_FALSE(manifest_json.at("truncated").get<bool>());
    EXPECT_LE(manifest_json.at("total_bytes").get<uint64_t>(), 1048576ULL);
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bundle_dir) / "bundle.json"));
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bundle_dir) / "manifest.json"));
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bundle_dir) / "shm.json"));
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bundle_dir) / "topics.json"));
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bundle_dir) / "nodes.json"));
    EXPECT_TRUE(std::filesystem::exists(std::filesystem::path(bundle_dir) / "sys.json"));
}

TEST(DiagTest, RlControlLoopExampleRunsEndToEnd) {
    const std::string root_dir = make_temp_dir("vbi_rl_loop");
    ASSERT_FALSE(root_dir.empty());
    TempDirGuard guard{root_dir};

    int p1_out[2]{-1, -1};
    int p2_out[2]{-1, -1};
    ASSERT_EQ(::pipe(p1_out), 0);
    ASSERT_EQ(::pipe(p2_out), 0);

    const pid_t plant_pid = ::fork();
    ASSERT_GE(plant_pid, 0);
    if (plant_pid == 0) {
        ::dup2(p1_out[1], STDOUT_FILENO);
        ::close(p1_out[0]);
        ::close(p1_out[1]);
        ::close(p2_out[0]);
        ::close(p2_out[1]);
        const char* argv[] = {VBI_SIM_PLANT_BIN_PATH,
                              "--root-path",
                              root_dir.c_str(),
                              "--steps",
                              "40",
                              "--rate-hz",
                              "100",
                              nullptr};
        ::execv(VBI_SIM_PLANT_BIN_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    const pid_t ctrl_pid = ::fork();
    ASSERT_GE(ctrl_pid, 0);
    if (ctrl_pid == 0) {
        ::dup2(p2_out[1], STDOUT_FILENO);
        ::close(p2_out[0]);
        ::close(p2_out[1]);
        ::close(p1_out[0]);
        ::close(p1_out[1]);
        const char* argv[] = {VBI_RL_CONTROLLER_BIN_PATH,
                              "--root-path",
                              root_dir.c_str(),
                              "--steps",
                              "40",
                              "--rate-hz",
                              "100",
                              nullptr};
        ::execv(VBI_RL_CONTROLLER_BIN_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    ::close(p1_out[1]);
    ::close(p2_out[1]);

    auto read_pipe = [](int fd) {
        std::string out;
        char buf[1024];
        for (;;) {
            const ssize_t n = ::read(fd, buf, sizeof(buf));
            if (n <= 0) {
                break;
            }
            out.append(buf, static_cast<std::size_t>(n));
        }
        ::close(fd);
        return out;
    };

    const std::string plant_stdout = read_pipe(p1_out[0]);
    const std::string ctrl_stdout = read_pipe(p2_out[0]);

    int st1 = 0;
    int st2 = 0;
    ASSERT_EQ(::waitpid(plant_pid, &st1, 0), plant_pid);
    ASSERT_EQ(::waitpid(ctrl_pid, &st2, 0), ctrl_pid);
    ASSERT_TRUE(WIFEXITED(st1));
    ASSERT_TRUE(WIFEXITED(st2));
    EXPECT_EQ(WEXITSTATUS(st1), 0);
    EXPECT_EQ(WEXITSTATUS(st2), 0);

    EXPECT_NE(plant_stdout.find("sim_plant finished: steps=40"), std::string::npos) << plant_stdout;
    EXPECT_EQ(plant_stdout.find("cmd_rx=0 "), std::string::npos) << plant_stdout;
    EXPECT_NE(ctrl_stdout.find("policy_controller finished: steps=40"), std::string::npos)
        << ctrl_stdout;
    EXPECT_EQ(ctrl_stdout.find("ball_rx=0 "), std::string::npos) << ctrl_stdout;
}

} // namespace
