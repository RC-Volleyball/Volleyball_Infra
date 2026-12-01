#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "nlohmann/json.hpp"
#include "vbi/iox2_meta.hpp"
#include "vbi/meta.hpp"
#include "vbi/trace.hpp"

namespace {

struct alignas(8) TraceTestPayload {
    uint64_t frame{0U};
    double data[3]{0.0, 0.0, 0.0};
};

static_assert(std::is_trivially_copyable<TraceTestPayload>::value);
static_assert(std::is_standard_layout<TraceTestPayload>::value);

vbi::ServiceDescriptor test_descriptor() {
    return vbi::ServiceDescriptor{"pod", "vbi.trace_e2e.Ball.v1", "trace_e2e_v1"};
}

iox2::Node<iox2::ServiceType::Ipc> create_iox2_node(const std::string& root_dir) {
    auto cfg = iox2::Config::global_config().to_owned();
    cfg.global().set_root_path(iox2::bb::Path::create(root_dir.c_str()).value());
    return iox2::NodeBuilder().config(std::move(cfg)).create<iox2::ServiceType::Ipc>().value();
}

int run_subscriber(const std::string& root_dir, const std::string& topic, uint64_t count,
                   int ready_fd) {
    if (!vbi::trace::init({false, 4096U})) {
        return 10;
    }
    if (!vbi::trace::wait_for_session(5000U)) {
        vbi::trace::shutdown();
        return 11;
    }

    auto node = create_iox2_node(root_dir);
    vbi::PubSubOptions opts;
    opts.subscriber_max_buffer_size = 32U;
    auto service = vbi::open_or_create_pub_sub(node, topic, test_descriptor(), opts).value();
    auto sub = service.subscriber_builder().create().value();

    const char ready = 'S';
    if (::write(ready_fd, &ready, 1) != 1) {
        return 12;
    }
    ::close(ready_fd);

    uint64_t received = 0U;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
    while (received < count && std::chrono::steady_clock::now() < deadline) {
        auto maybe_sample = sub.receive();
        if (!maybe_sample.has_value() || !maybe_sample->has_value()) {
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            continue;
        }
        const auto& sample = **maybe_sample;
        const auto& hdr = sample.user_header();
        if (!vbi::valid_header(hdr)) {
            return 13;
        }
        vbi::trace::on_receive(topic, hdr);
        {
            VBI_TRACE_SCOPE("vbi.control", "control_step", hdr.trace_id);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        ++received;
    }

    while (vbi::trace::export_pending(4096U) > 0U) {
    }
    vbi::trace::shutdown();
    return received == count ? 0 : 14;
}

int run_publisher(const std::string& root_dir, const std::string& topic, uint64_t count,
                  int ready_fd) {
    if (!vbi::trace::init({false, 4096U})) {
        return 20;
    }
    if (!vbi::trace::wait_for_session(5000U)) {
        vbi::trace::shutdown();
        return 21;
    }

    auto node = create_iox2_node(root_dir);
    vbi::PubSubOptions opts;
    opts.subscriber_max_buffer_size = 32U;
    auto service = vbi::open_or_create_pub_sub(node, topic, test_descriptor(), opts).value();
    auto pub = service.publisher_builder()
                   .initial_max_slice_len(sizeof(TraceTestPayload))
                   .create()
                   .value();

    const char ready = 'P';
    if (::write(ready_fd, &ready, 1) != 1) {
        return 22;
    }
    ::close(ready_fd);

    const uint64_t source_hash = vbi::fnv1a_64("trace_e2e_pub");
    for (uint64_t seq = 1U; seq <= count; ++seq) {
        const uint64_t trace_id = 5000U + seq;
        uint64_t sensor_ts = 0U;
        {
            VBI_TRACE_SCOPE("vbi.pipeline", "prepare_ball", trace_id);
            sensor_ts = vbi::now_boottime_ns();
            std::this_thread::sleep_for(std::chrono::microseconds(150));
        }

        auto sample = vbi::loan_pod_uninit<TraceTestPayload>(pub).value();
        auto* pod = vbi::pod_ptr_mut<TraceTestPayload>(sample);
        if (pod == nullptr) {
            return 23;
        }
        new (pod) TraceTestPayload{};
        pod->frame = seq;
        pod->data[0] = static_cast<double>(seq);

        auto& hdr = sample.user_header_mut();
        hdr.seq = seq;
        hdr.sensor_ts_ns = sensor_ts;
        hdr.pub_ts_ns = vbi::now_boottime_ns();
        hdr.trace_id = trace_id;
        hdr.source_hash = source_hash;

        vbi::trace::on_publish(topic, hdr);
        if (!iox2::send(iox2::assume_init(std::move(sample))).has_value()) {
            return 24;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }

    while (vbi::trace::export_pending(4096U) > 0U) {
    }
    vbi::trace::shutdown();
    return 0;
}

int run_worker(int argc, char** argv) {
    if (argc < 7) {
        return 2;
    }
    const std::string_view role = argv[2];
    const std::string root_dir = argv[3];
    const std::string topic = argv[4];
    const uint64_t count = std::stoull(argv[5]);
    const int ready_fd = std::stoi(argv[6]);
    if (role == "sub") {
        return run_subscriber(root_dir, topic, count, ready_fd);
    }
    if (role == "pub") {
        return run_publisher(root_dir, topic, count, ready_fd);
    }
    return 3;
}

std::string make_temp_dir(const std::filesystem::path& base, const std::string& prefix) {
    std::string pattern = (base / (prefix + "XXXXXX")).string();
    std::vector<char> buf(pattern.begin(), pattern.end());
    buf.push_back('\0');
    char* created = ::mkdtemp(buf.data());
    if (created == nullptr) {
        return {};
    }
    return std::string(created);
}

std::string read_file_text(const std::filesystem::path& p) {
    std::ifstream ifs(p);
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

int run_command_capture(const std::vector<std::string>& args, std::string& stdout_out) {
    int pipe_fds[2]{-1, -1};
    if (::pipe(pipe_fds) != 0) {
        return -1;
    }
    const pid_t pid = ::fork();
    if (pid < 0) {
        ::close(pipe_fds[0]);
        ::close(pipe_fds[1]);
        return -1;
    }
    if (pid == 0) {
        ::close(pipe_fds[0]);
        ::dup2(pipe_fds[1], STDOUT_FILENO);
        ::close(pipe_fds[1]);
        std::vector<char*> c_args;
        c_args.reserve(args.size() + 1U);
        for (const auto& s : args) {
            c_args.push_back(const_cast<char*>(s.c_str()));
        }
        c_args.push_back(nullptr);
        ::execv(args[0].c_str(), c_args.data());
        ::_exit(127);
    }
    ::close(pipe_fds[1]);
    stdout_out.clear();
    char buf[4096];
    ssize_t n = 0;
    while ((n = ::read(pipe_fds[0], buf, sizeof(buf))) > 0) {
        stdout_out.append(buf, static_cast<std::size_t>(n));
    }
    ::close(pipe_fds[0]);
    int status = 0;
    if (::waitpid(pid, &status, 0) < 0 || !WIFEXITED(status)) {
        return -1;
    }
    return WEXITSTATUS(status);
}

TEST(TraceE2ETest, CrossProcessFlowAndStageAnalysis) {
    const auto tmp_base = std::filesystem::temp_directory_path();
    const std::string iox_root = make_temp_dir(tmp_base, "vbi_e2e_iox_");
    const std::string out_dir = make_temp_dir(tmp_base, "vbi_e2e_out_");
    ASSERT_FALSE(iox_root.empty());
    ASSERT_FALSE(out_dir.empty());

    struct Cleanup {
        std::vector<std::string> dirs;
        ~Cleanup() {
            for (const auto& d : dirs) {
                std::error_code ec;
                std::filesystem::remove_all(d, ec);
            }
        }
    } cleanup{{iox_root, out_dir}};

    const std::filesystem::path pftrace_path = std::filesystem::path(out_dir) / "e2e.pftrace";
    const std::filesystem::path ready_path = std::filesystem::path(out_dir) / "ready.json";
    const std::filesystem::path html_path = std::filesystem::path(out_dir) / "report.html";

    const pid_t collector = ::fork();
    ASSERT_GE(collector, 0);
    if (collector == 0) {
        const char* argv[] = {VBI_PYTHON_EXECUTABLE,
                              VBI_TRACE_CLI_PATH,
                              "collect",
                              "--spawn-traced",
                              "--ready-file",
                              ready_path.c_str(),
                              "--tools-dir",
                              VBI_TRACE_TOOLS_DIR,
                              "--out",
                              pftrace_path.c_str(),
                              "--duration",
                              "1.5",
                              "--buffer-kb",
                              "8192",
                              "--categories",
                              "vbi.ipc,vbi.pipeline,vbi.control,vbi.ros",
                              nullptr};
        ::execv(VBI_PYTHON_EXECUTABLE, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    const auto ready_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(8);
    while (!std::filesystem::exists(ready_path) &&
           std::chrono::steady_clock::now() < ready_deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    ASSERT_TRUE(std::filesystem::exists(ready_path)) << "vbi_trace collect did not become ready";

    const auto ready_info = nlohmann::json::parse(read_file_text(ready_path));
    const std::string prod_sock = ready_info.at("producer_sock").get<std::string>();
    const std::string cons_sock = ready_info.at("consumer_sock").get<std::string>();
    ASSERT_FALSE(prod_sock.empty());
    ASSERT_FALSE(cons_sock.empty());
    const std::string topic = "/trace_e2e/ball";
    constexpr uint64_t kCount = 10U;
    const std::string count_str = std::to_string(kCount);

    int sub_pipe[2]{-1, -1};
    int pub_pipe[2]{-1, -1};
    ASSERT_EQ(::pipe(sub_pipe), 0);
    ASSERT_EQ(::pipe(pub_pipe), 0);

    const pid_t sub_pid = ::fork();
    ASSERT_GE(sub_pid, 0);
    if (sub_pid == 0) {
        ::close(sub_pipe[0]);
        ::close(pub_pipe[0]);
        ::close(pub_pipe[1]);
        ::setenv("PERFETTO_PRODUCER_SOCK_NAME", prod_sock.c_str(), 1);
        ::setenv("PERFETTO_CONSUMER_SOCK_NAME", cons_sock.c_str(), 1);
        const std::string fd_str = std::to_string(sub_pipe[1]);
        const char* argv[] = {"/proc/self/exe", "--worker",        "sub",          iox_root.c_str(),
                              topic.c_str(),    count_str.c_str(), fd_str.c_str(), nullptr};
        ::execv("/proc/self/exe", const_cast<char* const*>(argv));
        ::_exit(127);
    }
    ::close(sub_pipe[1]);

    char sub_ready = 0;
    ASSERT_EQ(::read(sub_pipe[0], &sub_ready, 1), 1);
    ::close(sub_pipe[0]);
    ASSERT_EQ(sub_ready, 'S');

    const pid_t pub_pid = ::fork();
    ASSERT_GE(pub_pid, 0);
    if (pub_pid == 0) {
        ::close(pub_pipe[0]);
        ::setenv("PERFETTO_PRODUCER_SOCK_NAME", prod_sock.c_str(), 1);
        ::setenv("PERFETTO_CONSUMER_SOCK_NAME", cons_sock.c_str(), 1);
        const std::string fd_str = std::to_string(pub_pipe[1]);
        const char* argv[] = {"/proc/self/exe", "--worker",        "pub",          iox_root.c_str(),
                              topic.c_str(),    count_str.c_str(), fd_str.c_str(), nullptr};
        ::execv("/proc/self/exe", const_cast<char* const*>(argv));
        ::_exit(127);
    }
    ::close(pub_pipe[1]);

    char pub_ready = 0;
    ASSERT_EQ(::read(pub_pipe[0], &pub_ready, 1), 1);
    ::close(pub_pipe[0]);
    ASSERT_EQ(pub_ready, 'P');

    int pub_status = 0;
    int sub_status = 0;
    ASSERT_EQ(::waitpid(pub_pid, &pub_status, 0), pub_pid);
    ASSERT_EQ(::waitpid(sub_pid, &sub_status, 0), sub_pid);
    ASSERT_TRUE(WIFEXITED(pub_status));
    ASSERT_TRUE(WIFEXITED(sub_status));
    EXPECT_EQ(WEXITSTATUS(pub_status), 0);
    EXPECT_EQ(WEXITSTATUS(sub_status), 0);

    int col_status = 0;
    ASSERT_EQ(::waitpid(collector, &col_status, 0), collector);
    ASSERT_TRUE(WIFEXITED(col_status));
    EXPECT_EQ(WEXITSTATUS(col_status), 0);
    ASSERT_TRUE(std::filesystem::exists(pftrace_path));
    EXPECT_GT(std::filesystem::file_size(pftrace_path), 0U);

    std::string analyze_json;
    const int analyze_rc =
        run_command_capture({VBI_PYTHON_EXECUTABLE, VBI_TRACE_CLI_PATH, "analyze", "--tools-dir",
                             VBI_TRACE_TOOLS_DIR, "--json", pftrace_path.string()},
                            analyze_json);
    ASSERT_EQ(analyze_rc, 0) << analyze_json;

    const auto report = nlohmann::json::parse(analyze_json);
    ASSERT_TRUE(report.contains("stages"));
    ASSERT_TRUE(report.contains("flows"));
    ASSERT_TRUE(report.contains("integrity"));

    auto find_stage = [&](const std::string& name) -> const nlohmann::json* {
        for (const auto& st : report["stages"]) {
            if (st["name"] == name) {
                return &st;
            }
        }
        return nullptr;
    };

    const auto* prepare = find_stage("prepare_ball");
    const auto* ctrl = find_stage("control_step");
    const auto* pub_ev = find_stage("publish:/trace_e2e/ball");
    const auto* sub_ev = find_stage("receive:/trace_e2e/ball");
    ASSERT_NE(prepare, nullptr) << analyze_json;
    ASSERT_NE(ctrl, nullptr) << analyze_json;
    ASSERT_NE(pub_ev, nullptr) << analyze_json;
    ASSERT_NE(sub_ev, nullptr) << analyze_json;
    EXPECT_EQ((*prepare)["count"].get<int>(), 10);
    EXPECT_EQ((*ctrl)["count"].get<int>(), 10);
    EXPECT_EQ((*pub_ev)["count"].get<int>(), 10);
    EXPECT_EQ((*sub_ev)["count"].get<int>(), 10);
    EXPECT_GT((*prepare)["avg_us"].get<double>(), 50.0);
    EXPECT_GT((*ctrl)["avg_us"].get<double>(), 50.0);

    const auto& flow_summary = report["flows"]["summary"];
    EXPECT_GE(flow_summary["count"].get<int>(), 10);
    EXPECT_GE(flow_summary["cross_process_count"].get<int>(), 10);
    EXPECT_GT(flow_summary["min_e2e_us"].get<double>(), 0.0);
    EXPECT_GE(flow_summary["p95_e2e_us"].get<double>(), flow_summary["p50_e2e_us"].get<double>());

    const auto& integrity = report["integrity"];
    EXPECT_TRUE(integrity["has_boottime_clock"].get<bool>()) << analyze_json;
    EXPECT_FALSE(integrity["loss_detected"].get<bool>()) << analyze_json;

    std::string open_out;
    const int open_rc = run_command_capture({VBI_PYTHON_EXECUTABLE, VBI_TRACE_CLI_PATH, "open",
                                             "--tools-dir", VBI_TRACE_TOOLS_DIR, "--out",
                                             html_path.string(), pftrace_path.string()},
                                            open_out);
    ASSERT_EQ(open_rc, 0) << open_out;
    ASSERT_TRUE(std::filesystem::exists(html_path));
    const std::string html = read_file_text(html_path);
    EXPECT_NE(html.find("prepare_ball"), std::string::npos);
    EXPECT_NE(html.find("control_step"), std::string::npos);
    EXPECT_NE(html.find("ui.perfetto.dev"), std::string::npos);
}

} // namespace

int main(int argc, char** argv) {
    if (argc >= 2 && std::string_view(argv[1]) == "--worker") {
        return run_worker(argc, argv);
    }
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
