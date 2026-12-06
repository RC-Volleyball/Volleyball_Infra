#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/wait.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "vbi/iox2_meta.hpp"
#include "vbi/mcap.hpp"
#include "vbi/meta.hpp"

namespace {

struct alignas(8) TestBallObs3D {
    uint64_t stamp_ns{0U};
    uint64_t frame_idx{0U};
    uint8_t valid{0U};
    uint8_t fallback{0U};
    uint8_t reserved0[6]{};
    double pos[3]{0.0, 0.0, 0.0};
    double cov[9]{};
    double vel_hint[3]{0.0, 0.0, 0.0};
    double confidence{0.0};
};
static_assert(sizeof(TestBallObs3D) == 152U);

struct alignas(8) TestBallObs256 {
    uint64_t frame_id{0U};
    uint64_t capture_ts_ns{0U};
    double position_m[3]{0.0, 0.0, 0.0};
    double velocity_mps[3]{0.0, 0.0, 0.0};
    float confidence{0.0F};
    uint32_t track_id{0U};
    uint32_t camera_mask{0U};
    uint32_t state_flags{0U};
    double covariance_diag[6]{};
    uint8_t reserved[128]{};
};
static_assert(sizeof(TestBallObs256) == 256U);

struct TestStereoImageHeader {
    uint32_t width{0U};
    uint32_t height{0U};
    uint32_t channels{0U};
};
static_assert(sizeof(TestStereoImageHeader) == 12U);

class TempDir {
  public:
    TempDir() {
        const auto base = std::filesystem::temp_directory_path();
        std::string pattern = (base / "vbi_bag_e2e_XXXXXX").string();
        std::vector<char> buf(pattern.begin(), pattern.end());
        buf.push_back('\0');
        char* created = ::mkdtemp(buf.data());
        if (created != nullptr) {
            path_ = created;
        }
    }

    ~TempDir() {
        if (!path_.empty()) {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }
    }

    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

  private:
    std::filesystem::path path_;
};

struct ChildProc {
    pid_t pid{-1};
    int stdout_fd{-1};
    int stderr_fd{-1};
    std::string stdout_buf;
    std::string stderr_buf;

    ~ChildProc() {
        if (stdout_fd >= 0) {
            ::close(stdout_fd);
        }
        if (stderr_fd >= 0) {
            ::close(stderr_fd);
        }
        if (pid > 0) {
            int st = 0;
            if (::waitpid(pid, &st, WNOHANG) == 0) {
                ::kill(pid, SIGKILL);
                (void)::waitpid(pid, &st, 0);
            }
            pid = -1;
        }
    }
};

ChildProc spawn_vbi_bag(const std::vector<std::string>& args) {
    int out_pipe[2]{-1, -1};
    int err_pipe[2]{-1, -1};
    if (::pipe(out_pipe) != 0 || ::pipe(err_pipe) != 0) {
        std::abort();
    }

    const pid_t pid = ::fork();
    if (pid == 0) {
        ::close(out_pipe[0]);
        ::close(err_pipe[0]);
        ::dup2(out_pipe[1], STDOUT_FILENO);
        ::dup2(err_pipe[1], STDERR_FILENO);
        ::close(out_pipe[1]);
        ::close(err_pipe[1]);

        std::vector<char*> argv;
        argv.push_back(const_cast<char*>(VBI_BAG_EXE_PATH));
        for (const auto& a : args) {
            argv.push_back(const_cast<char*>(a.c_str()));
        }
        argv.push_back(nullptr);
        ::execv(VBI_BAG_EXE_PATH, argv.data());
        ::_exit(127);
    }

    ::close(out_pipe[1]);
    ::close(err_pipe[1]);
    ::fcntl(out_pipe[0], F_SETFL, ::fcntl(out_pipe[0], F_GETFL, 0) | O_NONBLOCK);
    ::fcntl(err_pipe[0], F_SETFL, ::fcntl(err_pipe[0], F_GETFL, 0) | O_NONBLOCK);

    ChildProc cp;
    cp.pid = pid;
    cp.stdout_fd = out_pipe[0];
    cp.stderr_fd = err_pipe[0];
    return cp;
}

void drain_fd(int fd, std::string& dst) {
    if (fd < 0) {
        return;
    }
    char buf[4096];
    while (true) {
        const ssize_t n = ::read(fd, buf, sizeof(buf));
        if (n > 0) {
            dst.append(buf, static_cast<std::size_t>(n));
        } else {
            break;
        }
    }
}

bool wait_for_stderr_substr(ChildProc& cp, const std::string& needle, uint64_t timeout_ms) {
    const uint64_t deadline = vbi::now_boottime_ns() + timeout_ms * uint64_t{1000000U};
    while (vbi::now_boottime_ns() < deadline) {
        drain_fd(cp.stdout_fd, cp.stdout_buf);
        drain_fd(cp.stderr_fd, cp.stderr_buf);
        if (cp.stderr_buf.find(needle) != std::string::npos) {
            return true;
        }
        struct pollfd pfd{};
        pfd.fd = cp.stderr_fd;
        pfd.events = POLLIN;
        (void)::poll(&pfd, 1, 5);
    }
    drain_fd(cp.stderr_fd, cp.stderr_buf);
    return cp.stderr_buf.find(needle) != std::string::npos;
}

int wait_child_exit(ChildProc& cp, uint64_t timeout_ms = 10000U) {
    const uint64_t deadline = vbi::now_boottime_ns() + timeout_ms * uint64_t{1000000U};
    int status = 0;
    while (true) {
        drain_fd(cp.stdout_fd, cp.stdout_buf);
        drain_fd(cp.stderr_fd, cp.stderr_buf);
        const pid_t w = ::waitpid(cp.pid, &status, WNOHANG);
        if (w == cp.pid) {
            cp.pid = -1;
            drain_fd(cp.stdout_fd, cp.stdout_buf);
            drain_fd(cp.stderr_fd, cp.stderr_buf);
            return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
        }
        if (vbi::now_boottime_ns() >= deadline) {
            ::kill(cp.pid, SIGKILL);
            (void)::waitpid(cp.pid, &status, 0);
            cp.pid = -1;
            return -2;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}

int run_vbi_bag_sync(const std::vector<std::string>& args, std::string& out_stdout,
                     std::string& out_stderr) {
    ChildProc cp = spawn_vbi_bag(args);
    const int rc = wait_child_exit(cp);
    out_stdout = std::move(cp.stdout_buf);
    out_stderr = std::move(cp.stderr_buf);
    return rc;
}

iox2::Node<iox2::ServiceType::Ipc> make_test_node(const std::filesystem::path& root_dir) {
    auto cfg = iox2::Config::global_config().to_owned();
    cfg.global().set_root_path(iox2::bb::Path::create(root_dir.c_str()).value());
    return iox2::NodeBuilder()
        .signal_handling_mode(iox2::SignalHandlingMode::Disabled)
        .config(std::move(cfg))
        .create<iox2::ServiceType::Ipc>()
        .value();
}

std::vector<uint8_t> build_cdr_mono8_image(uint32_t w, uint32_t h, int32_t sec, uint32_t nsec,
                                           uint8_t fill_base) {
    std::vector<uint8_t> buf;
    auto push_u8 = [&](uint8_t v) { buf.push_back(v); };
    auto push_u32 = [&](uint32_t v) {
        buf.push_back(static_cast<uint8_t>(v & 0xFFU));
        buf.push_back(static_cast<uint8_t>((v >> 8U) & 0xFFU));
        buf.push_back(static_cast<uint8_t>((v >> 16U) & 0xFFU));
        buf.push_back(static_cast<uint8_t>((v >> 24U) & 0xFFU));
    };
    auto align4 = [&]() {
        while (((buf.size() - 4U) % 4U) != 0U) {
            buf.push_back(0U);
        }
    };
    auto push_str = [&](const std::string& s) {
        align4();
        push_u32(static_cast<uint32_t>(s.size() + 1U));
        buf.insert(buf.end(), s.begin(), s.end());
        buf.push_back('\0');
    };

    // CDR_LE encapsulation
    buf.push_back(0x00U);
    buf.push_back(0x01U);
    buf.push_back(0x00U);
    buf.push_back(0x00U);

    push_u32(static_cast<uint32_t>(sec));
    push_u32(nsec);
    push_str("cam_left");
    align4();
    push_u32(h);
    push_u32(w);
    push_str("mono8");
    push_u8(0U); // is_bigendian
    align4();
    push_u32(w);
    push_u32(w * h);
    for (uint32_t i = 0U; i < w * h; ++i) {
        buf.push_back(static_cast<uint8_t>((fill_base + i) & 0xFFU));
    }
    return buf;
}

TEST(VbiBagE2ETest, ContinuousRecordInfoExtractSplitMergeExportAndPlay) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto iox_root = tmp.path() / "iox_root";
    const auto replay_root = tmp.path() / "iox_replay";
    std::filesystem::create_directories(iox_root);
    std::filesystem::create_directories(replay_root);

    auto node = make_test_node(iox_root);

    vbi::PubSubOptions pub_opts;
    pub_opts.subscriber_max_buffer_size = 32U;

    const vbi::ServiceDescriptor ball3d_desc{"pod", "vbi.control.BallObservation3D", "152b_v1"};
    const vbi::ServiceDescriptor ball256_desc{"pod", "volleyball.BallObservation256", "256b_v1"};
    const vbi::ServiceDescriptor stereo_desc{"rgb8", "raw_image", "stereo12b"};
    const vbi::ServiceDescriptor ros_img_desc{"cdr", "sensor_msgs/msg/Image", "cdr_v1"};

    auto svc_b3d = vbi::open_or_create_pub_sub(node, "/e2e/ball3d", ball3d_desc, pub_opts).value();
    auto svc_b256 =
        vbi::open_or_create_pub_sub(node, "/e2e/ball256", ball256_desc, pub_opts).value();
    auto svc_stereo =
        vbi::open_or_create_pub_sub(node, "/e2e/stereo_img", stereo_desc, pub_opts).value();
    auto svc_ros =
        vbi::open_or_create_pub_sub(node, "/e2e/ros_img", ros_img_desc, pub_opts).value();

    auto pub_b3d = svc_b3d.publisher_builder().initial_max_slice_len(256U).create().value();
    auto pub_b256 = svc_b256.publisher_builder().initial_max_slice_len(256U).create().value();
    auto pub_stereo = svc_stereo.publisher_builder().initial_max_slice_len(16384U).create().value();
    auto pub_ros = svc_ros.publisher_builder().initial_max_slice_len(4096U).create().value();

    const auto profile_path = tmp.path() / "profile.yaml";
    {
        std::ofstream pf(profile_path);
        pf << "max_queue_bytes: 16777216\n"
           << "topics:\n"
           << "  - name: /e2e/ball3d\n"
           << "    required: true\n"
           << "  - {name: /e2e/ball256, required: true}\n"
           << "  - {name: /e2e/stereo_img, required: true}\n"
           << "  - {name: /e2e/ros_img, required: true}\n";
    }

    const auto rec_path = tmp.path() / "recorded.mcap";
    ChildProc recorder = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--profile",
        profile_path.string(),
        "--output",
        rec_path.string(),
    });

    // Wait until vbi-bag subscribes to all 4 services.
    const uint64_t sub_deadline = vbi::now_boottime_ns() + 5000000000ULL;
    while (svc_b3d.dynamic_config().number_of_subscribers() == 0U ||
           svc_b256.dynamic_config().number_of_subscribers() == 0U ||
           svc_stereo.dynamic_config().number_of_subscribers() == 0U ||
           svc_ros.dynamic_config().number_of_subscribers() == 0U) {
        ASSERT_LT(vbi::now_boottime_ns(), sub_deadline)
            << "recorder stderr: " << recorder.stderr_buf;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Publish 5 BallObservation3D samples with intentional gap (seq 1, 2, 4, 5, 6).
    const uint64_t b3d_seqs[5] = {1U, 2U, 4U, 5U, 6U};
    for (std::size_t i = 0U; i < 5U; ++i) {
        auto sample = vbi::loan_pod_uninit<TestBallObs3D>(pub_b3d).value();
        auto* obs = vbi::pod_ptr_mut<TestBallObs3D>(sample);
        ASSERT_NE(obs, nullptr);
        new (obs) TestBallObs3D{};
        obs->stamp_ns = uint64_t{5000000000U} + static_cast<uint64_t>(i) * uint64_t{10000000U};
        obs->frame_idx = b3d_seqs[i];
        obs->valid = 1U;
        obs->pos[0] = 1.0 + 0.5 * static_cast<double>(i);
        obs->pos[1] = -0.25;
        obs->pos[2] = 2.0;
        obs->vel_hint[0] = 3.5;
        obs->confidence = 0.95;

        auto& hdr = sample.user_header_mut();
        hdr.seq = b3d_seqs[i];
        hdr.sensor_ts_ns = obs->stamp_ns;
        hdr.pub_ts_ns = vbi::now_boottime_ns();
        hdr.trace_id = 100U + b3d_seqs[i];
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    // Publish 4 BallObservation256 samples.
    for (uint64_t i = 1U; i <= 4U; ++i) {
        auto sample = vbi::loan_pod_uninit<TestBallObs256>(pub_b256).value();
        auto* obs = vbi::pod_ptr_mut<TestBallObs256>(sample);
        ASSERT_NE(obs, nullptr);
        new (obs) TestBallObs256{};
        obs->frame_id = i;
        obs->capture_ts_ns = 6000000000ULL + i * 1000000ULL;
        obs->position_m[0] = 2.0 * static_cast<double>(i);
        obs->velocity_mps[1] = -1.25;
        obs->confidence = 0.88F;
        obs->track_id = 42U;
        obs->camera_mask = 0x03U;

        auto& hdr = sample.user_header_mut();
        hdr.seq = i;
        hdr.sensor_ts_ns = obs->capture_ts_ns;
        hdr.pub_ts_ns = vbi::now_boottime_ns();
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
    }

    // Publish 3 StereoImageHeader 64x48x3 frames.
    constexpr uint32_t kSW = 64U;
    constexpr uint32_t kSH = 48U;
    constexpr uint32_t kSC = 3U;
    constexpr std::size_t kStereoBytes =
        sizeof(TestStereoImageHeader) + static_cast<std::size_t>(kSW) * kSH * kSC;
    for (uint64_t i = 1U; i <= 3U; ++i) {
        auto sample = pub_stereo.loan_slice_uninit(kStereoBytes).value();
        auto payload = sample.payload_mut();
        TestStereoImageHeader shdr{kSW, kSH, kSC};
        std::memcpy(payload.data(), &shdr, sizeof(shdr));
        uint8_t* px = payload.data() + sizeof(shdr);
        for (std::size_t p = 0U; p < static_cast<std::size_t>(kSW) * kSH * kSC; ++p) {
            px[p] = static_cast<uint8_t>((i * 29U + p * 7U) & 0xFFU);
        }
        auto& hdr = sample.user_header_mut();
        hdr.seq = i;
        hdr.sensor_ts_ns = 7000000000ULL + i * 1000000ULL;
        hdr.pub_ts_ns = vbi::now_boottime_ns();
        hdr.payload_bytes = static_cast<uint32_t>(kStereoBytes);
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
    }

    // Publish 2 CDR sensor_msgs/msg/Image (32x24 mono8) frames.
    for (uint64_t i = 1U; i <= 2U; ++i) {
        const auto cdr_bytes = build_cdr_mono8_image(32U, 24U, 8, static_cast<uint32_t>(i * 1000U),
                                                     static_cast<uint8_t>(i * 10U));
        auto sample = pub_ros.loan_slice_uninit(cdr_bytes.size()).value();
        std::memcpy(sample.payload_mut().data(), cdr_bytes.data(), cdr_bytes.size());
        auto& hdr = sample.user_header_mut();
        hdr.seq = i;
        hdr.sensor_ts_ns = 8000000000ULL + i * 1000U;
        hdr.pub_ts_ns = vbi::now_boottime_ns();
        hdr.payload_bytes = static_cast<uint32_t>(cdr_bytes.size());
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
    }

    // Allow recorder to drain all 14 samples then stop via SIGINT.
    std::this_thread::sleep_for(std::chrono::milliseconds(80));
    ASSERT_EQ(::kill(recorder.pid, SIGINT), 0);
    const int rec_rc = wait_child_exit(recorder);
    ASSERT_EQ(rec_rc, 0) << "stderr: " << recorder.stderr_buf;
    EXPECT_TRUE(std::filesystem::exists(rec_path));
    EXPECT_FALSE(std::filesystem::exists(rec_path.string() + ".partial"));

    const auto rec_json = nlohmann::json::parse(recorder.stdout_buf);
    EXPECT_EQ(rec_json.at("status"), "ok");
    EXPECT_EQ(rec_json.at("messages"), 14ULL);
    EXPECT_EQ(rec_json.at("dropped"), 0ULL);
    EXPECT_EQ(rec_json.at("sequence_gaps"), 1ULL);

    // 1) info --json
    std::string out, err;
    ASSERT_EQ(run_vbi_bag_sync({"info", "--json", rec_path.string()}, out, err), 0) << err;
    const auto info_json = nlohmann::json::parse(out);
    EXPECT_EQ(info_json.at("message_count"), 14ULL);
    EXPECT_EQ(info_json.at("channel_count"), 4ULL);
    EXPECT_GE(info_json.at("chunk_count").get<uint64_t>(), 1ULL);
    EXPECT_EQ(info_json.at("total_sequence_gaps"), 1ULL);
    EXPECT_LE(info_json.at("min_log_time_ns").get<uint64_t>(),
              info_json.at("max_log_time_ns").get<uint64_t>());

    // Verify embedded full ros2msg schema auto-population for sensor_msgs/msg/Image.
    bool saw_ros_img_schema = false;
    for (const auto& s : info_json.at("schemas")) {
        if (s.at("name") == "sensor_msgs/msg/Image") {
            EXPECT_EQ(s.at("encoding"), "ros2msg");
            EXPECT_GT(s.at("data_bytes").get<uint64_t>(), 100ULL);
            saw_ros_img_schema = true;
        }
    }
    EXPECT_TRUE(saw_ros_img_schema);

    // 2) extract
    const auto extracted_path = tmp.path() / "ball3d_only.mcap";
    ASSERT_EQ(run_vbi_bag_sync({"extract", "--output", extracted_path.string(), "--topic",
                                "/e2e/ball3d", rec_path.string()},
                               out, err),
              0)
        << err;
    vbi::mcap::Reader ext_reader;
    ASSERT_TRUE(ext_reader.open(extracted_path).ok);
    ASSERT_TRUE(ext_reader.statistics().has_value());
    EXPECT_EQ(ext_reader.statistics()->message_count, 5U);

    // 3) split + merge
    const auto split_prefix = tmp.path() / "parts";
    ASSERT_EQ(run_vbi_bag_sync({"split", "--output", split_prefix.string(), "--split-bytes",
                                "10000", rec_path.string()},
                               out, err),
              0)
        << err;
    const auto split_json = nlohmann::json::parse(out);
    const auto part_files = split_json.at("outputs").get<std::vector<std::string>>();
    ASSERT_GE(part_files.size(), 2U);

    const auto merged_path = tmp.path() / "merged.mcap";
    std::vector<std::string> merge_args = {"merge", "--output", merged_path.string()};
    merge_args.insert(merge_args.end(), part_files.begin(), part_files.end());
    ASSERT_EQ(run_vbi_bag_sync(merge_args, out, err), 0) << err;
    vbi::mcap::Reader merged_reader;
    ASSERT_TRUE(merged_reader.open(merged_path).ok);
    ASSERT_TRUE(merged_reader.statistics().has_value());
    EXPECT_EQ(merged_reader.statistics()->message_count, 14U);

    // 4) export-csv
    const auto csv_dir = tmp.path() / "csv_export";
    ASSERT_EQ(
        run_vbi_bag_sync({"export-csv", "--output", csv_dir.string(), rec_path.string()}, out, err),
        0)
        << err;
    {
        std::ifstream f3d(csv_dir / "e2e_ball3d.csv");
        ASSERT_TRUE(f3d.good());
        std::string header_line;
        std::getline(f3d, header_line);
        EXPECT_NE(header_line.find("seq,log_time_ns,publish_time_ns,sensor_ts_ns"),
                  std::string::npos);
        EXPECT_NE(header_line.find("pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,confidence"),
                  std::string::npos);
        std::vector<std::string> rows;
        std::string line;
        while (std::getline(f3d, line)) {
            if (!line.empty()) {
                rows.push_back(line);
            }
        }
        EXPECT_EQ(rows.size(), 5U);
        EXPECT_NE(rows.back().find(",3,"), std::string::npos); // pos_x == 3.0 on i=4
    }
    {
        std::ifstream f256(csv_dir / "e2e_ball256.csv");
        ASSERT_TRUE(f256.good());
        std::string header_line;
        std::getline(f256, header_line);
        EXPECT_NE(header_line.find("frame_id,capture_ts_ns"), std::string::npos);
        EXPECT_NE(header_line.find("track_id,camera_mask,state_flags"), std::string::npos);
    }

    // 5) export-image (StereoImageHeader PPM + CDR Image PGM)
    const auto stereo_out = tmp.path() / "img_stereo";
    ASSERT_EQ(run_vbi_bag_sync({"export-image", "--output", stereo_out.string(), "--topic",
                                "/e2e/stereo_img", rec_path.string()},
                               out, err),
              0)
        << err;
    EXPECT_TRUE(std::filesystem::exists(stereo_out / "frame_000000.ppm"));
    EXPECT_TRUE(std::filesystem::exists(stereo_out / "frame_000002.ppm"));
    {
        std::ifstream frames_f(stereo_out / "frames.csv");
        ASSERT_TRUE(frames_f.good());
        std::string hdr;
        std::getline(frames_f, hdr);
        EXPECT_EQ(hdr,
                  "frame_idx,seq,sensor_ts_ns,pub_ts_ns,log_time_ns,width,height,channels,file");
    }

    const auto ros_img_out = tmp.path() / "img_ros";
    ASSERT_EQ(run_vbi_bag_sync({"export-image", "--output", ros_img_out.string(), "--topic",
                                "/e2e/ros_img", rec_path.string()},
                               out, err),
              0)
        << err;
    EXPECT_TRUE(std::filesystem::exists(ros_img_out / "frame_000000.pgm"));
    EXPECT_TRUE(std::filesystem::exists(ros_img_out / "frame_000001.pgm"));

    // 6) play back onto isolated replay_root to a concurrent live subscriber
    auto replay_node = make_test_node(replay_root);
    auto replay_svc =
        vbi::open_or_create_pub_sub(replay_node, "/replay/ball3d", ball3d_desc, pub_opts).value();
    auto replay_sub = replay_svc.subscriber_builder().create().value();

    std::vector<uint64_t> replayed_seqs;
    std::vector<uint64_t> replayed_sensor_ts;
    std::vector<uint64_t> expected_sensor_ts;
    std::atomic<bool> play_done{false};
    std::thread rx_thread([&]() {
        const uint64_t rx_deadline = vbi::now_boottime_ns() + uint64_t{5000000000U};
        while (replayed_seqs.size() < 5U && vbi::now_boottime_ns() < rx_deadline) {
            while (auto s = replay_sub.receive().value()) {
                const auto& hdr = s->user_header();
                const auto* pod = vbi::as_pod<TestBallObs3D>(*s);
                if (vbi::valid_header(hdr) && pod != nullptr) {
                    replayed_seqs.push_back(hdr.seq);
                    replayed_sensor_ts.push_back(hdr.sensor_ts_ns);
                    expected_sensor_ts.push_back(pod->stamp_ns);
                }
            }
            if (play_done.load() && replayed_seqs.size() >= 5U) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });

    const int play_rc = run_vbi_bag_sync({"play", "--root-path", replay_root.string(), "--rate",
                                          "10.0", "--topic", "/e2e/ball3d", "--remap",
                                          "/e2e/ball3d:=/replay/ball3d", rec_path.string()},
                                         out, err);
    play_done.store(true);
    rx_thread.join();
    ASSERT_EQ(play_rc, 0) << err;

    ASSERT_EQ(replayed_seqs.size(), 5U);
    EXPECT_EQ(replayed_seqs[0], 1U);
    EXPECT_EQ(replayed_seqs[4], 6U);
    for (std::size_t i = 0U; i < 5U; ++i) {
        EXPECT_EQ(replayed_sensor_ts[i], expected_sensor_ts[i]);
    }
}

TEST(VbiBagE2ETest, EventWindowSigusr1AndNotTriggeredCleanExit) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto iox_root = tmp.path() / "iox_ev";
    std::filesystem::create_directories(iox_root);

    auto node = make_test_node(iox_root);
    vbi::PubSubOptions pub_opts;
    pub_opts.subscriber_max_buffer_size = 64U;
    const vbi::ServiceDescriptor desc{"pod", "vbi.control.BallObservation3D", "152b_v1"};
    auto svc = vbi::open_or_create_pub_sub(node, "/e2e/ev_ball", desc, pub_opts).value();
    auto pub = svc.publisher_builder().initial_max_slice_len(256U).create().value();

    const auto event_mcap = tmp.path() / "event.mcap";
    ChildProc recorder = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--topic",
        "/e2e/ev_ball",
        "--event-before",
        "0.25",
        "--event-after",
        "0.20",
        "--max-queue-bytes",
        "1048576",
        "--output",
        event_mcap.string(),
    });

    ASSERT_TRUE(wait_for_stderr_substr(recorder, "event armed", 5000))
        << "stderr: " << recorder.stderr_buf;

    auto send_seq = [&](uint64_t seq) {
        auto sample = vbi::loan_pod_uninit<TestBallObs3D>(pub).value();
        auto* obs = vbi::pod_ptr_mut<TestBallObs3D>(sample);
        ASSERT_NE(obs, nullptr);
        new (obs) TestBallObs3D{};
        obs->stamp_ns = vbi::now_boottime_ns();
        obs->frame_idx = seq;
        obs->valid = 1U;
        auto& hdr = sample.user_header_mut();
        hdr.seq = seq;
        hdr.sensor_ts_ns = obs->stamp_ns;
        hdr.pub_ts_ns = obs->stamp_ns;
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(sample))).has_value());
    };

    // Old messages (seq 1..3) that should age out of the 0.25s pre-window.
    for (uint64_t seq = 1U; seq <= 3U; ++seq) {
        send_seq(seq);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(350));

    // Recent pre-window messages (seq 4..6).
    for (uint64_t seq = 4U; seq <= 6U; ++seq) {
        send_seq(seq);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    // Trigger via SIGUSR1, then publish post-window messages (seq 7..9).
    ASSERT_EQ(::kill(recorder.pid, SIGUSR1), 0);
    for (uint64_t seq = 7U; seq <= 9U; ++seq) {
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        send_seq(seq);
    }

    const int rc = wait_child_exit(recorder, 5000);
    ASSERT_EQ(rc, 0) << "stderr: " << recorder.stderr_buf;
    ASSERT_TRUE(std::filesystem::exists(event_mcap));
    EXPECT_FALSE(std::filesystem::exists(event_mcap.string() + ".partial"));

    const auto rec_json = nlohmann::json::parse(recorder.stdout_buf);
    EXPECT_EQ(rec_json.at("status"), "ok");
    EXPECT_TRUE(rec_json.at("event").at("triggered").get<bool>());
    EXPECT_EQ(rec_json.at("event").at("trigger_reason"), "sigusr1");

    vbi::mcap::Reader ev_reader;
    ASSERT_TRUE(ev_reader.open(event_mcap).ok);
    std::vector<uint32_t> captured_seqs;
    ASSERT_TRUE(ev_reader
                    .read_messages([&](const vbi::mcap::Message& msg, const vbi::mcap::Channel&,
                                       const vbi::mcap::Schema*) -> bool {
                        captured_seqs.push_back(msg.sequence);
                        return true;
                    })
                    .ok);
    ASSERT_FALSE(captured_seqs.empty());
    // Aged-out seq 1..3 should be pruned; pre (4..6) and post (7..9) should be captured.
    EXPECT_GE(captured_seqs.front(), 4U);
    EXPECT_EQ(captured_seqs.back(), 9U);

    // Untriggered SIGINT exits clean with status="not_triggered" and writes no file.
    const auto never_mcap = tmp.path() / "never.mcap";
    ChildProc un_rec = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--topic",
        "/e2e/ev_ball",
        "--event-before",
        "0.5",
        "--event-after",
        "0.3",
        "--output",
        never_mcap.string(),
    });
    ASSERT_TRUE(wait_for_stderr_substr(un_rec, "event armed", 5000))
        << "stderr: " << un_rec.stderr_buf;
    ASSERT_EQ(::kill(un_rec.pid, SIGINT), 0);
    ASSERT_EQ(wait_child_exit(un_rec, 5000), 0) << "stderr: " << un_rec.stderr_buf;

    const auto un_json = nlohmann::json::parse(un_rec.stdout_buf);
    EXPECT_EQ(un_json.at("status"), "not_triggered");
    EXPECT_FALSE(un_json.at("event").at("triggered").get<bool>());
    EXPECT_FALSE(std::filesystem::exists(never_mcap));
    EXPECT_FALSE(std::filesystem::exists(never_mcap.string() + ".partial"));
}

TEST(VbiBagE2ETest, TriggerTopicAndSplitRecordRollover) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto iox_root = tmp.path() / "iox_trig";
    std::filesystem::create_directories(iox_root);

    auto node = make_test_node(iox_root);
    vbi::PubSubOptions pub_opts;
    pub_opts.subscriber_max_buffer_size = 32U;
    const vbi::ServiceDescriptor data_desc{"pod", "vbi.control.BallObservation3D", "152b_v1"};
    const vbi::ServiceDescriptor trig_desc{"raw", "vbi.event.Trigger", "1b"};

    auto data_svc = vbi::open_or_create_pub_sub(node, "/e2e/t_data", data_desc, pub_opts).value();
    auto trig_svc = vbi::open_or_create_pub_sub(node, "/e2e/t_trig", trig_desc, pub_opts).value();
    auto data_pub = data_svc.publisher_builder().initial_max_slice_len(256U).create().value();
    auto trig_pub = trig_svc.publisher_builder().initial_max_slice_len(64U).create().value();

    // 1) --trigger-topic mode
    const auto trig_out = tmp.path() / "trig_event.mcap";
    ChildProc trig_rec = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--topic",
        "/e2e/t_data",
        "--trigger-topic",
        "/e2e/t_trig",
        "--event-before",
        "0.5",
        "--event-after",
        "0.15",
        "--output",
        trig_out.string(),
    });
    ASSERT_TRUE(wait_for_stderr_substr(trig_rec, "event armed", 5000))
        << "stderr: " << trig_rec.stderr_buf;

    for (uint64_t seq = 1U; seq <= 3U; ++seq) {
        auto s = vbi::loan_pod_uninit<TestBallObs3D>(data_pub).value();
        auto* obs = vbi::pod_ptr_mut<TestBallObs3D>(s);
        new (obs) TestBallObs3D{};
        obs->stamp_ns = vbi::now_boottime_ns();
        obs->frame_idx = seq;
        auto& hdr = s.user_header_mut();
        hdr.seq = seq;
        hdr.sensor_ts_ns = obs->stamp_ns;
        hdr.pub_ts_ns = obs->stamp_ns;
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(s))).has_value());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));

    {
        auto ts = trig_pub.loan_slice_uninit(1U).value();
        ts.payload_mut()[0] = 1U;
        auto& hdr = ts.user_header_mut();
        hdr.seq = 1U;
        hdr.pub_ts_ns = vbi::now_boottime_ns();
        hdr.payload_bytes = 1U;
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(ts))).has_value());
    }

    ASSERT_EQ(wait_child_exit(trig_rec, 5000), 0) << "stderr: " << trig_rec.stderr_buf;
    const auto trig_json = nlohmann::json::parse(trig_rec.stdout_buf);
    EXPECT_EQ(trig_json.at("status"), "ok");
    EXPECT_EQ(trig_json.at("event").at("trigger_reason"), "topic");
    EXPECT_GE(trig_json.at("messages").get<uint64_t>(), 4ULL);
    EXPECT_TRUE(std::filesystem::exists(trig_out));

    // 2) Continuous record --split-bytes rollover
    const auto split_dir = tmp.path() / "split_rec";
    std::filesystem::create_directories(split_dir);
    ChildProc split_rec = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--topic",
        "/e2e/t_data",
        "--split-bytes",
        "600",
        "--output",
        split_dir.string(),
    });
    const uint64_t sub_deadline = vbi::now_boottime_ns() + uint64_t{5000000000U};
    while (data_svc.dynamic_config().number_of_subscribers() == 0U) {
        ASSERT_LT(vbi::now_boottime_ns(), sub_deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    for (uint64_t seq = 10U; seq < 20U; ++seq) {
        auto s = vbi::loan_pod_uninit<TestBallObs3D>(data_pub).value();
        auto* obs = vbi::pod_ptr_mut<TestBallObs3D>(s);
        new (obs) TestBallObs3D{};
        obs->stamp_ns = vbi::now_boottime_ns();
        obs->frame_idx = seq;
        auto& hdr = s.user_header_mut();
        hdr.seq = seq;
        hdr.sensor_ts_ns = obs->stamp_ns;
        hdr.pub_ts_ns = obs->stamp_ns;
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(s))).has_value());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    ASSERT_EQ(::kill(split_rec.pid, SIGINT), 0);
    ASSERT_EQ(wait_child_exit(split_rec, 5000), 0) << "stderr: " << split_rec.stderr_buf;

    const auto s_json = nlohmann::json::parse(split_rec.stdout_buf);
    EXPECT_EQ(s_json.at("status"), "ok");
    EXPECT_EQ(s_json.at("messages"), 10ULL);
    EXPECT_GE(s_json.at("outputs").size(), 2U);
    for (const auto& p : s_json.at("outputs")) {
        vbi::mcap::Reader r;
        EXPECT_TRUE(r.open(p.get<std::string>()).ok);
    }

    // 3) discover_all mode (no --topic or --profile) with late-discovered topic
    const auto disc_out = tmp.path() / "discover_all.mcap";
    ChildProc disc_rec = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--output",
        disc_out.string(),
    });
    const uint64_t disc_deadline = vbi::now_boottime_ns() + uint64_t{5000000000U};
    while (data_svc.dynamic_config().number_of_subscribers() == 0U) {
        ASSERT_LT(vbi::now_boottime_ns(), disc_deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    auto late_svc = vbi::open_or_create_pub_sub(node, "/e2e/t_late", data_desc, pub_opts).value();
    auto late_pub = late_svc.publisher_builder().initial_max_slice_len(256U).create().value();
    while (late_svc.dynamic_config().number_of_subscribers() == 0U) {
        ASSERT_LT(vbi::now_boottime_ns(), disc_deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    for (uint64_t seq = 1U; seq <= 3U; ++seq) {
        auto s = vbi::loan_pod_uninit<TestBallObs3D>(late_pub).value();
        auto* obs = vbi::pod_ptr_mut<TestBallObs3D>(s);
        new (obs) TestBallObs3D{};
        obs->stamp_ns = vbi::now_boottime_ns();
        obs->frame_idx = seq;
        auto& hdr = s.user_header_mut();
        hdr.seq = seq;
        hdr.sensor_ts_ns = obs->stamp_ns;
        hdr.pub_ts_ns = obs->stamp_ns;
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(s))).has_value());
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
    ASSERT_EQ(::kill(disc_rec.pid, SIGINT), 0);
    ASSERT_EQ(wait_child_exit(disc_rec, 5000), 0) << "stderr: " << disc_rec.stderr_buf;
    const auto d_json = nlohmann::json::parse(disc_rec.stdout_buf);
    EXPECT_EQ(d_json.at("status"), "ok");
    EXPECT_EQ(d_json.at("messages"), 3ULL);
}

TEST(VbiBagE2ETest, MergePreservesSameNameSchemasWithDifferentEncodingOrData) {
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());

    auto write_single_msg_bag = [&](const std::filesystem::path& path, const std::string& schema_enc,
                                    const std::string& schema_data, const std::string& msg_text,
                                    uint64_t log_ns) {
        vbi::mcap::Writer w;
        ASSERT_TRUE(w.open(path).ok);
        vbi::mcap::Schema s;
        s.name = "Observation";
        s.encoding = schema_enc;
        s.data.assign(schema_data.begin(), schema_data.end());
        ASSERT_TRUE(w.add_schema(s).ok);
        vbi::mcap::Channel ch;
        ch.schema_id = s.id;
        ch.topic = "/obs";
        ch.message_encoding = "json";
        ASSERT_TRUE(w.add_channel(ch).ok);
        ASSERT_TRUE(w.write_message(ch.id, 1U, log_ns, log_ns,
                                    reinterpret_cast<const uint8_t*>(msg_text.data()),
                                    msg_text.size())
                        .ok);
        ASSERT_TRUE(w.close().ok);
    };

    const auto bag_a = tmp.path() / "bag_a.mcap";
    const auto bag_b = tmp.path() / "bag_b.mcap";
    const auto bag_c = tmp.path() / "bag_c.mcap";
    const auto bag_a_dup = tmp.path() / "bag_a_dup.mcap";

    write_single_msg_bag(bag_a, "jsonschema", R"({"type":"integer"})", "7", 1000ULL);
    write_single_msg_bag(bag_b, "jsonschema", R"({"type":"string"})", R"("good")", 2000ULL);
    write_single_msg_bag(bag_c, "protobuf", R"({"type":"integer"})", "9", 3000ULL);
    write_single_msg_bag(bag_a_dup, "jsonschema", R"({"type":"integer"})", "11", 4000ULL);

    const auto merged_path = tmp.path() / "merged_schemas.mcap";
    std::string out;
    std::string err;
    ASSERT_EQ(run_vbi_bag_sync({"merge", "--output", merged_path.string(), bag_a.string(),
                                bag_b.string(), bag_c.string(), bag_a_dup.string()},
                               out, err),
              0)
        << err;

    vbi::mcap::Reader r;
    ASSERT_TRUE(r.open(merged_path).ok);
    EXPECT_EQ(r.schemas().size(), 3U);
    EXPECT_EQ(r.channels().size(), 3U);

    std::vector<std::tuple<std::string, std::string, std::string>> seen;
    ASSERT_TRUE(r.read_messages([&](const vbi::mcap::Message& m, const vbi::mcap::Channel&,
                                    const vbi::mcap::Schema* s) -> bool {
                     EXPECT_NE(s, nullptr);
                     seen.emplace_back(
                         s ? s->encoding : std::string{},
                         s ? std::string(s->data.begin(), s->data.end()) : std::string{},
                         std::string(m.data.begin(), m.data.end()));
                     return true;
                 }).ok);
    ASSERT_EQ(seen.size(), 4U);
    EXPECT_EQ(seen[0], std::make_tuple(std::string("jsonschema"),
                                       std::string(R"({"type":"integer"})"), std::string("7")));
    EXPECT_EQ(seen[1], std::make_tuple(std::string("jsonschema"),
                                       std::string(R"({"type":"string"})"), std::string(R"("good")")));
    EXPECT_EQ(seen[2], std::make_tuple(std::string("protobuf"),
                                       std::string(R"({"type":"integer"})"), std::string("9")));
    EXPECT_EQ(seen[3], std::make_tuple(std::string("jsonschema"),
                                       std::string(R"({"type":"integer"})"), std::string("11")));

    // Extract & split must also preserve all 3 schemas/channels.
    const auto ext_path = tmp.path() / "extracted_schemas.mcap";
    ASSERT_EQ(
        run_vbi_bag_sync({"extract", "--output", ext_path.string(), merged_path.string()}, out, err),
        0)
        << err;
    vbi::mcap::Reader ext_r;
    ASSERT_TRUE(ext_r.open(ext_path).ok);
    EXPECT_EQ(ext_r.schemas().size(), 3U);
    EXPECT_EQ(ext_r.channels().size(), 3U);

    const auto split_prefix = tmp.path() / "split_schemas";
    ASSERT_EQ(run_vbi_bag_sync({"split", "--output", split_prefix.string(), "--split-bytes",
                                "100000", merged_path.string()},
                               out, err),
              0)
        << err;
    const auto split_json = nlohmann::json::parse(out);
    const auto parts = split_json.at("outputs").get<std::vector<std::string>>();
    ASSERT_EQ(parts.size(), 1U);
    vbi::mcap::Reader split_r;
    ASSERT_TRUE(split_r.open(parts[0]).ok);
    EXPECT_EQ(split_r.schemas().size(), 3U);
    EXPECT_EQ(split_r.channels().size(), 3U);
}

TEST(VbiBagE2ETest, PreservesPublishTimeDistinctFromSensorTsAndVirtualClock) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto iox_root = tmp.path() / "iox_ts";
    const auto replay_root = tmp.path() / "iox_ts_replay";
    std::filesystem::create_directories(iox_root);
    std::filesystem::create_directories(replay_root);

    auto node = make_test_node(iox_root);
    vbi::PubSubOptions pub_opts;
    pub_opts.subscriber_max_buffer_size = 32U;
    const vbi::ServiceDescriptor stereo_desc{"rgb8", "raw_image", "stereo12b"};
    auto svc_stereo = vbi::open_or_create_pub_sub(node, "/e2e/ts_stereo", stereo_desc, pub_opts).value();
    auto pub_stereo = svc_stereo.publisher_builder().initial_max_slice_len(4096U).create().value();

    const auto rec_path = tmp.path() / "ts_v2.mcap";
    ChildProc recorder = spawn_vbi_bag({
        "record",
        "--root-path",
        iox_root.string(),
        "--topic",
        "/e2e/ts_stereo",
        "--output",
        rec_path.string(),
    });
    const uint64_t sub_deadline = vbi::now_boottime_ns() + 5000000000ULL;
    while (svc_stereo.dynamic_config().number_of_subscribers() == 0U) {
        ASSERT_LT(vbi::now_boottime_ns(), sub_deadline);
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    constexpr uint32_t kW = 4U;
    constexpr uint32_t kH = 4U;
    constexpr uint32_t kC = 3U;
    constexpr std::size_t kBytes =
        sizeof(TestStereoImageHeader) + static_cast<std::size_t>(kW) * kH * kC;

    const uint64_t wall_now = vbi::now_boottime_ns();
    const uint64_t expected_sensor_ts[2] = {
        wall_now - 100000000ULL, // boottime sensor_ts 100ms earlier than pub_ts
        1000000000ULL,           // SIL virtual clock sensor_ts = 1.00s
    };
    const uint64_t expected_pub_ts[2] = {
        wall_now,                // boottime pub_ts
        1020000000ULL,           // SIL virtual clock pub_ts = 1.02s (<< log_time)
    };
    const uint64_t expected_trace_id[2] = {7001ULL, 7002ULL};

    for (std::size_t i = 0U; i < 2U; ++i) {
        auto s = pub_stereo.loan_slice_uninit(kBytes).value();
        TestStereoImageHeader shdr{kW, kH, kC};
        std::memcpy(s.payload_mut().data(), &shdr, sizeof(shdr));
        std::memset(s.payload_mut().data() + sizeof(shdr), static_cast<int>(0x20U + i),
                    kBytes - sizeof(shdr));
        auto& hdr = s.user_header_mut();
        hdr.seq = static_cast<uint64_t>(i + 1U);
        hdr.sensor_ts_ns = expected_sensor_ts[i];
        hdr.pub_ts_ns = expected_pub_ts[i];
        hdr.trace_id = expected_trace_id[i];
        hdr.source_hash = vbi::fnv1a_64("cam_src");
        hdr.payload_bytes = static_cast<uint32_t>(kBytes);
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(s))).has_value());
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(60));
    ASSERT_EQ(::kill(recorder.pid, SIGINT), 0);
    ASSERT_EQ(wait_child_exit(recorder), 0) << "stderr: " << recorder.stderr_buf;

    vbi::mcap::Reader r;
    ASSERT_TRUE(r.open(rec_path).ok);
    bool saw_fmt_v2 = false;
    for (const auto& m : r.metadata()) {
        if (m.name == "vbi.bag.format" && m.metadata.count("format_version") &&
            m.metadata.at("format_version") == "2") {
            saw_fmt_v2 = true;
        }
    }
    EXPECT_TRUE(saw_fmt_v2);
    ASSERT_EQ(r.attachments().size(), 1U);
    EXPECT_EQ(r.attachments()[0].name, "vbi.msg_meta.v1");

    std::vector<vbi::mcap::Message> msgs;
    ASSERT_TRUE(r.read_messages([&](const vbi::mcap::Message& msg, const vbi::mcap::Channel&,
                                    const vbi::mcap::Schema*) -> bool {
                     msgs.push_back(msg);
                     return true;
                 }).ok);
    ASSERT_EQ(msgs.size(), 2U);
    EXPECT_EQ(msgs[0].publish_time, expected_pub_ts[0]);
    EXPECT_GE(msgs[0].log_time, msgs[0].publish_time);
    EXPECT_EQ(msgs[1].publish_time, expected_pub_ts[1]);
    EXPECT_GT(msgs[1].log_time, msgs[1].publish_time);

    std::string out;
    std::string err;
    ASSERT_EQ(run_vbi_bag_sync({"info", "--json", rec_path.string()}, out, err), 0) << err;
    const auto info_json = nlohmann::json::parse(out);
    EXPECT_EQ(info_json.at("format_version"), 2);
    EXPECT_EQ(info_json.at("publish_time_semantics"), "pub_ts_ns");

    const auto csv_path = tmp.path() / "ts_v2.csv";
    ASSERT_EQ(run_vbi_bag_sync({"export-csv", "--output", csv_path.string(), rec_path.string()}, out,
                               err),
              0)
        << err;
    {
        std::ifstream cf(csv_path);
        std::string line;
        ASSERT_TRUE(std::getline(cf, line));
        ASSERT_TRUE(std::getline(cf, line));
        EXPECT_NE(line.find(std::to_string(expected_pub_ts[0]) + "," +
                            std::to_string(expected_sensor_ts[0]) + "," +
                            std::to_string(expected_trace_id[0])),
                  std::string::npos);
        ASSERT_TRUE(std::getline(cf, line));
        EXPECT_NE(line.find(std::to_string(expected_pub_ts[1]) + "," +
                            std::to_string(expected_sensor_ts[1]) + "," +
                            std::to_string(expected_trace_id[1])),
                  std::string::npos);
    }

    const auto img_dir = tmp.path() / "ts_imgs";
    ASSERT_EQ(run_vbi_bag_sync({"export-image", "--output", img_dir.string(), rec_path.string()},
                               out, err),
              0)
        << err;
    {
        std::ifstream ff(img_dir / "frames.csv");
        std::string line;
        ASSERT_TRUE(std::getline(ff, line));
        ASSERT_TRUE(std::getline(ff, line));
        EXPECT_NE(line.find(std::to_string(expected_sensor_ts[0]) + "," +
                            std::to_string(expected_pub_ts[0])),
                  std::string::npos);
        ASSERT_TRUE(std::getline(ff, line));
        EXPECT_NE(line.find(std::to_string(expected_sensor_ts[1]) + "," +
                            std::to_string(expected_pub_ts[1])),
                  std::string::npos);
    }

    // Play back v2 bag and verify original sensor_ts_ns & trace_id are restored while pub_ts_ns is fresh.
    auto replay_node = make_test_node(replay_root);
    auto replay_svc =
        vbi::open_or_create_pub_sub(replay_node, "/replay/ts_stereo", stereo_desc, pub_opts).value();
    auto replay_sub = replay_svc.subscriber_builder().create().value();
    std::vector<vbi::MsgHeader> rx_hdrs;
    std::atomic<bool> play_done{false};
    std::thread rx_thread([&]() {
        const uint64_t dl = vbi::now_boottime_ns() + 5000000000ULL;
        while (rx_hdrs.size() < 2U && vbi::now_boottime_ns() < dl) {
            while (auto s = replay_sub.receive().value()) {
                if (vbi::valid_header(s->user_header())) {
                    rx_hdrs.push_back(s->user_header());
                }
            }
            if (play_done.load() && rx_hdrs.size() >= 2U) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    const int play_rc = run_vbi_bag_sync({"play", "--root-path", replay_root.string(), "--rate",
                                          "0", "--remap", "/e2e/ts_stereo:=/replay/ts_stereo",
                                          rec_path.string()},
                                         out, err);
    play_done.store(true);
    rx_thread.join();
    ASSERT_EQ(play_rc, 0) << err;
    ASSERT_EQ(rx_hdrs.size(), 2U);
    EXPECT_EQ(rx_hdrs[0].sensor_ts_ns, expected_sensor_ts[0]);
    EXPECT_EQ(rx_hdrs[0].trace_id, expected_trace_id[0]);
    EXPECT_GE(rx_hdrs[0].pub_ts_ns, wall_now);
    EXPECT_EQ(rx_hdrs[1].sensor_ts_ns, expected_sensor_ts[1]);
    EXPECT_EQ(rx_hdrs[1].trace_id, expected_trace_id[1]);

    // Synthetic legacy v1 bag (no vbi.bag.format metadata): info identifies v1 and play falls back to publish_time.
    const auto v1_path = tmp.path() / "legacy_v1.mcap";
    {
        vbi::mcap::Writer w;
        ASSERT_TRUE(w.open(v1_path).ok);
        vbi::mcap::Schema s{0U, "raw_image", "rgb8", {}};
        ASSERT_TRUE(w.add_schema(s).ok);
        vbi::mcap::Channel ch{0U, s.id, "/e2e/v1_img", "rgb8", {}};
        ASSERT_TRUE(w.add_channel(ch).ok);
        const std::vector<uint8_t> raw(4U, 0x77U);
        ASSERT_TRUE(w.write_message(ch.id, 1U, 9000000000ULL, 8888000000ULL, raw.data(), raw.size()).ok);
        ASSERT_TRUE(w.close().ok);
    }
    ASSERT_EQ(run_vbi_bag_sync({"info", "--json", v1_path.string()}, out, err), 0) << err;
    const auto v1_info = nlohmann::json::parse(out);
    EXPECT_EQ(v1_info.at("format_version"), 1);
    EXPECT_EQ(v1_info.at("publish_time_semantics"), "legacy_sensor_ts");

    auto v1_svc =
        vbi::open_or_create_pub_sub(replay_node, "/replay/v1_img", stereo_desc, pub_opts).value();
    auto v1_sub = v1_svc.subscriber_builder().create().value();
    std::vector<vbi::MsgHeader> v1_hdrs;
    std::atomic<bool> v1_done{false};
    std::thread v1_rx([&]() {
        const uint64_t dl = vbi::now_boottime_ns() + 5000000000ULL;
        while (v1_hdrs.empty() && vbi::now_boottime_ns() < dl) {
            while (auto s = v1_sub.receive().value()) {
                if (vbi::valid_header(s->user_header())) {
                    v1_hdrs.push_back(s->user_header());
                }
            }
            if (v1_done.load() && !v1_hdrs.empty()) {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
        }
    });
    ASSERT_EQ(run_vbi_bag_sync({"play", "--root-path", replay_root.string(), "--rate", "0",
                                "--remap", "/e2e/v1_img:=/replay/v1_img", v1_path.string()},
                               out, err),
              0)
        << err;
    v1_done.store(true);
    v1_rx.join();
    ASSERT_EQ(v1_hdrs.size(), 1U);
    EXPECT_EQ(v1_hdrs[0].sensor_ts_ns, 8888000000ULL);
}

TEST(VbiBagE2ETest, MultiPublisherSameTopicPerSourceSeqTrackingAndRestart) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    TempDir tmp;
    ASSERT_FALSE(tmp.path().empty());
    const auto iox_root = tmp.path() / "iox_multi";
    std::filesystem::create_directories(iox_root);

    auto node = make_test_node(iox_root);
    vbi::PubSubOptions pub_opts;
    pub_opts.subscriber_max_buffer_size = 32U;
    const vbi::ServiceDescriptor desc{"raw", "vbi.test.Multi", "4b"};
    auto svc = vbi::open_or_create_pub_sub(node, "/e2e/multi_pub", desc, pub_opts).value();
    auto pub_a = svc.publisher_builder().initial_max_slice_len(64U).create().value();
    auto pub_b = svc.publisher_builder().initial_max_slice_len(64U).create().value();

    const uint64_t hash_a = vbi::fnv1a_64("pub_A");
    const uint64_t hash_b = vbi::fnv1a_64("pub_B");

    auto send_msg = [&](auto& pub, uint64_t seq, uint64_t source_hash) {
        auto s = pub.loan_slice_uninit(4U).value();
        std::memset(s.payload_mut().data(), static_cast<int>(seq & 0xFFU), 4U);
        auto& hdr = s.user_header_mut();
        hdr.seq = seq;
        hdr.sensor_ts_ns = vbi::now_boottime_ns();
        hdr.pub_ts_ns = hdr.sensor_ts_ns;
        hdr.source_hash = source_hash;
        hdr.payload_bytes = 4U;
        ASSERT_TRUE(iox2::send(iox2::assume_init(std::move(s))).has_value());
    };

    // Part 1: Interleaved A1, A2, A3, B1, A4 -> zero drops, zero gaps.
    const auto rec_interleaved = tmp.path() / "multi_ok.mcap";
    {
        ChildProc rec = spawn_vbi_bag({
            "record",
            "--root-path",
            iox_root.string(),
            "--topic",
            "/e2e/multi_pub",
            "--output",
            rec_interleaved.string(),
        });
        const uint64_t dl = vbi::now_boottime_ns() + 5000000000ULL;
        while (svc.dynamic_config().number_of_subscribers() == 0U) {
            ASSERT_LT(vbi::now_boottime_ns(), dl);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        send_msg(pub_a, 1U, hash_a);
        send_msg(pub_a, 2U, hash_a);
        send_msg(pub_a, 3U, hash_a);
        send_msg(pub_b, 1U, hash_b);
        send_msg(pub_a, 4U, hash_a);

        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        ASSERT_EQ(::kill(rec.pid, SIGINT), 0);
        ASSERT_EQ(wait_child_exit(rec), 0) << rec.stderr_buf;
        const auto rj = nlohmann::json::parse(rec.stdout_buf);
        EXPECT_EQ(rj.at("messages"), 5ULL);
        EXPECT_EQ(rj.at("dropped"), 0ULL);
        EXPECT_EQ(rj.at("sequence_gaps"), 0ULL);
    }

    std::string out;
    std::string err;
    ASSERT_EQ(run_vbi_bag_sync({"info", "--json", rec_interleaved.string()}, out, err), 0) << err;
    const auto info_ok = nlohmann::json::parse(out);
    EXPECT_EQ(info_ok.at("total_sequence_gaps"), 0ULL);
    EXPECT_EQ(info_ok.at("channel_count"), 2ULL);
    std::set<std::string> seen_hashes;
    for (const auto& ch : info_ok.at("channels")) {
        EXPECT_EQ(ch.at("topic"), "/e2e/multi_pub");
        ASSERT_TRUE(ch.at("metadata").contains("vbi.source_hash"));
        seen_hashes.insert(ch.at("metadata").at("vbi.source_hash").get<std::string>());
    }
    EXPECT_EQ(seen_hashes.size(), 2U);

    // Part 2: Real gap (A5->A7 = 1 gap) + duplicate (A7) + restart (A1, A2) -> exactly 1 gap.
    const auto rec_gap = tmp.path() / "multi_gap.mcap";
    {
        ChildProc rec = spawn_vbi_bag({
            "record",
            "--root-path",
            iox_root.string(),
            "--topic",
            "/e2e/multi_pub",
            "--output",
            rec_gap.string(),
        });
        const uint64_t dl = vbi::now_boottime_ns() + 5000000000ULL;
        while (svc.dynamic_config().number_of_subscribers() == 0U) {
            ASSERT_LT(vbi::now_boottime_ns(), dl);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }

        send_msg(pub_a, 5U, hash_a);
        send_msg(pub_a, 7U, hash_a); // 1 gap (6 missing)
        send_msg(pub_a, 7U, hash_a); // duplicate
        send_msg(pub_a, 1U, hash_a); // restart reset
        send_msg(pub_a, 2U, hash_a);

        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        ASSERT_EQ(::kill(rec.pid, SIGINT), 0);
        ASSERT_EQ(wait_child_exit(rec), 0) << rec.stderr_buf;
        const auto rj = nlohmann::json::parse(rec.stdout_buf);
        EXPECT_EQ(rj.at("messages"), 5ULL);
        EXPECT_EQ(rj.at("sequence_gaps"), 1ULL);
    }
    ASSERT_EQ(run_vbi_bag_sync({"info", "--json", rec_gap.string()}, out, err), 0) << err;
    const auto info_gap = nlohmann::json::parse(out);
    EXPECT_EQ(info_gap.at("total_sequence_gaps"), 1ULL);
    EXPECT_EQ(info_gap.at("total_sequence_resets"), 1ULL);
    EXPECT_EQ(info_gap.at("total_duplicate_sequences"), 1ULL);
}

} // namespace
