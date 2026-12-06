#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

#include "vbi/control.hpp"
#include "vbi/meta.hpp"

namespace {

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

int run_ipc_peer(const char* root_path, int ready_fd, int ack_fd) {
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    ControlBusOptions opts;
    opts.root_path = root_path;
    opts.node_name = "control_test_peer";
    opts.source_name = "control_test_peer";

    ControlBus bus(opts);
    auto ball_sub = bus.open_ball_obs_sub();
    auto state_sub = bus.open_chassis_state_sub();
    auto cmd_pub = bus.open_cmd_pub();

    const char ready = 'R';
    if (::write(ready_fd, &ready, 1) != 1) {
        return 2;
    }
    ::close(ready_fd);

    bool got_ball = false;
    bool got_state = false;
    const uint64_t deadline_ns = vbi::now_boottime_ns() + 5000000000ULL;

    while ((!got_ball || !got_state) && vbi::now_boottime_ns() < deadline_ns) {
        ball_sub.drain_zero_copy([&](const vbi::MsgHeader& hdr, const BallObservation3D& obs) {
            if (hdr.payload_bytes == sizeof(BallObservation3D) && obs.frame_idx == 77U &&
                obs.valid == 1U && std::abs(obs.pos[0] - 1.25) < 1e-9 &&
                std::abs(obs.confidence - 0.92) < 1e-9) {
                got_ball = true;
            }
        });
        state_sub.drain_zero_copy([&](const vbi::MsgHeader& hdr, const ChassisState& st) {
            if (hdr.payload_bytes == sizeof(ChassisState) && st.seq == 88U &&
                std::abs(st.x - 0.5) < 1e-9 && std::abs(st.battery_v - 24.1) < 1e-9) {
                got_state = true;
            }
        });
        if (!got_ball || !got_state) {
            (void)bus.wait_ms(2U);
        }
    }

    if (!got_ball || !got_state) {
        return 3;
    }

    ControlCommand reply{};
    reply.stamp_ns = vbi::now_boottime_ns();
    reply.seq = 99U;
    reply.mode = ControlMode::kRlResidual;
    reply.vx = 1.0;
    reply.vy = -0.2;
    reply.wz = 0.3;
    reply.residual_vx = 0.04;
    reply.residual_vy = -0.02;
    reply.residual_wz = 0.01;
    reply.arm_pitch_rad = 0.4;
    reply.arm_yaw_rad = -0.15;
    reply.strike_trigger = 1U;

    if (!cmd_pub.publish(reply, reply.stamp_ns, 999U)) {
        return 4;
    }

    // Keep publisher alive until parent confirms receipt of the reply sample.
    char ack = 0;
    const ssize_t ack_n = ::read(ack_fd, &ack, 1);
    ::close(ack_fd);
    return (ack_n == 1 && ack == 'A') ? 0 : 5;
}

TEST(ControlTypesTest, GoldenBinaryEncodingLayout) {
    BallObservation3D ball{};
    ball.stamp_ns = 0x0102030405060708ULL;
    ball.frame_idx = 42U;
    ball.valid = 1U;
    ball.fallback = 0U;
    ball.pos[0] = 1.5;
    ball.pos[1] = -2.25;
    ball.pos[2] = 3.75;
    ball.cov[0] = 0.01;
    ball.cov[4] = 0.02;
    ball.cov[8] = 0.03;
    ball.vel_hint[0] = 0.5;
    ball.vel_hint[1] = -0.5;
    ball.vel_hint[2] = -4.0;
    ball.confidence = 0.875;

    uint8_t raw[sizeof(BallObservation3D)]{};
    std::memcpy(raw, &ball, sizeof(BallObservation3D));
    uint64_t stamp_out = 0U;
    std::memcpy(&stamp_out, raw + 0, sizeof(stamp_out));
    EXPECT_EQ(stamp_out, 0x0102030405060708ULL);
    EXPECT_EQ(raw[16], 1U);
    EXPECT_EQ(raw[17], 0U);
    double pos0 = 0.0;
    std::memcpy(&pos0, raw + 24, sizeof(pos0));
    EXPECT_DOUBLE_EQ(pos0, 1.5);
    double conf = 0.0;
    std::memcpy(&conf, raw + 144, sizeof(conf));
    EXPECT_DOUBLE_EQ(conf, 0.875);

    SystemStats stats{};
    EXPECT_EQ(stats.pid, kNoPid);
    EXPECT_DOUBLE_EQ(stats.cpu_total_pct, kUnavailablePct);
    EXPECT_DOUBLE_EQ(stats.cpu_proc_pct, kUnavailablePct);
    EXPECT_DOUBLE_EQ(stats.gpu_util_pct, kUnavailablePct);
    EXPECT_EQ(stats.mem_used_bytes, kUnavailableBytes);
    EXPECT_EQ(stats.mem_total_bytes, kUnavailableBytes);
    EXPECT_EQ(stats.proc_rss_bytes, kUnavailableBytes);
    EXPECT_EQ(stats.thermal_mc, kUnavailableThermalMc);
}

TEST(SafetyGateTest, RejectsNaNAndInfInputs) {
    SafetyGate gate;
    ChassisState state{};
    ControlCommand cmd{};
    const uint64_t now = 1000000000ULL;
    cmd.stamp_ns = now;
    cmd.seq = 1U;
    cmd.mode = ControlMode::kClassic;
    cmd.vx = std::numeric_limits<double>::quiet_NaN();
    cmd.strike_trigger = 1U;

    const auto out_nan = gate.step(cmd, state, now);
    EXPECT_EQ(out_nan.reason, SafetyReason::kInvalidInput);
    EXPECT_EQ(out_nan.command.mode, ControlMode::kEstop);
    EXPECT_DOUBLE_EQ(out_nan.command.vx, 0.0);
    EXPECT_DOUBLE_EQ(out_nan.command.vy, 0.0);
    EXPECT_DOUBLE_EQ(out_nan.command.wz, 0.0);
    EXPECT_EQ(out_nan.command.strike_trigger, 0U);

    cmd.vx = 0.5;
    state.battery_v = std::numeric_limits<double>::infinity();
    const auto out_inf = gate.step(cmd, state, now);
    EXPECT_EQ(out_inf.reason, SafetyReason::kInvalidInput);
    EXPECT_DOUBLE_EQ(out_inf.command.vx, 0.0);
}

TEST(SafetyGateTest, EnforcesEstopAndFaultLatch) {
    SafetyGate gate;
    ChassisState state{};
    const uint64_t t0 = 1000000000ULL;
    state.stamp_ns = t0;

    ControlCommand cmd{};
    cmd.stamp_ns = t0;
    cmd.seq = 10U;
    cmd.mode = ControlMode::kClassic;
    cmd.vx = 1.0;
    cmd.strike_trigger = 1U;

    state.estop_active = 1U;
    const auto estop_out = gate.step(cmd, state, t0);
    EXPECT_TRUE(estop_out.estopped);
    EXPECT_FALSE(estop_out.faulted);
    EXPECT_EQ(estop_out.reason, SafetyReason::kEstopActive);
    EXPECT_DOUBLE_EQ(estop_out.command.vx, 0.0);
    EXPECT_EQ(estop_out.command.strike_trigger, 0U);

    state.estop_active = 0U;
    state.fault_flags = 0x04U;
    state.stamp_ns = t0 + 10000000ULL;
    const auto fault_out = gate.step(cmd, state, t0 + 10000000ULL);
    EXPECT_TRUE(fault_out.faulted);
    EXPECT_TRUE(gate.is_fault_latched());
    EXPECT_EQ(fault_out.reason, SafetyReason::kFaultLatched);
    EXPECT_DOUBLE_EQ(fault_out.command.vx, 0.0);

    // Fault remains latched even after fault_flags clears until reset().
    state.fault_flags = 0U;
    cmd.stamp_ns = t0 + 20000000ULL;
    state.stamp_ns = cmd.stamp_ns;
    const auto still_latched = gate.step(cmd, state, cmd.stamp_ns);
    EXPECT_TRUE(still_latched.faulted);
    EXPECT_TRUE(gate.is_fault_latched());
    EXPECT_EQ(still_latched.reason, SafetyReason::kFaultLatched);
    EXPECT_DOUBLE_EQ(still_latched.command.vx, 0.0);

    gate.reset();
    EXPECT_FALSE(gate.is_fault_latched());
    cmd.stamp_ns = t0 + 30000000ULL;
    state.stamp_ns = cmd.stamp_ns;
    const auto recovered = gate.step(cmd, state, cmd.stamp_ns);
    EXPECT_FALSE(recovered.faulted);
    EXPECT_EQ(recovered.reason, SafetyReason::kOk);
    EXPECT_DOUBLE_EQ(recovered.command.vx, 1.0);
}

TEST(SafetyGateTest, WatchdogTimeoutAndClassicFallback) {
    SafetyLimits limits;
    limits.command_timeout_ns = 100000000ULL; // 100 ms
    limits.state_timeout_ns = 100000000ULL;
    SafetyGate gate(limits);
    ChassisState state{};

    const uint64_t t0 = 5000000000ULL;
    ControlCommand stale_rl{};
    stale_rl.stamp_ns = t0;
    stale_rl.seq = 1U;
    stale_rl.mode = ControlMode::kRlResidual;
    stale_rl.vx = 1.0;
    stale_rl.residual_vx = 0.05;

    // 150 ms later: stale RL cmd with fresh chassis state and no fallback -> zero velocity
    const uint64_t t1 = t0 + 150000000ULL;
    state.stamp_ns = t1;
    const auto no_fb = gate.step(stale_rl, state, t1, nullptr);
    EXPECT_TRUE(no_fb.timed_out);
    EXPECT_EQ(no_fb.reason, SafetyReason::kWatchdogTimeout);
    EXPECT_DOUBLE_EQ(no_fb.command.vx, 0.0);

    // Stale fallback must NEVER be accepted
    ControlCommand stale_classic{};
    stale_classic.stamp_ns = t0;
    stale_classic.seq = 2U;
    stale_classic.mode = ControlMode::kClassic;
    stale_classic.vx = 0.8;
    const auto stale_fb = gate.step(stale_rl, state, t1, &stale_classic);
    EXPECT_TRUE(stale_fb.timed_out);
    EXPECT_EQ(stale_fb.reason, SafetyReason::kWatchdogTimeout);
    EXPECT_DOUBLE_EQ(stale_fb.command.vx, 0.0);

    // Fresh fallback IS accepted, slewed smoothly from 0
    ControlCommand fresh_classic = stale_classic;
    fresh_classic.stamp_ns = t1 + 50000000ULL; // now = t1 + 100ms (age 50ms <= 100ms)
    const uint64_t t2 = t1 + 100000000ULL;
    state.stamp_ns = t2;
    const auto ok_fb = gate.step(stale_rl, state, t2, &fresh_classic);
    EXPECT_TRUE(ok_fb.timed_out);
    EXPECT_EQ(ok_fb.reason, SafetyReason::kFallbackToClassic);
    EXPECT_EQ(ok_fb.command.mode, ControlMode::kClassic);
    // dt = 0.1s from stopped at t1 -> max_accel_xy(4.0)*0.1 = 0.4 m/s
    EXPECT_NEAR(ok_fb.command.vx, 0.4, 1e-9);
    EXPECT_TRUE(ok_fb.clamped);
}

TEST(SafetyGateTest, ClampsFivePercentResidualAndVelocityAndAccel) {
    SafetyLimits limits;
    limits.max_vx = 2.0;
    limits.max_vy = 1.0;
    limits.max_wz = 3.0;
    limits.max_accel_xy = 4.0;
    limits.max_accel_wz = 8.0;
    limits.max_residual_ratio = 0.05; // 5% -> 0.10 vx, 0.05 vy, 0.15 wz
    SafetyGate gate(limits);
    ChassisState state{};

    const uint64_t t0 = 2000000000ULL;
    state.stamp_ns = t0;
    ControlCommand cmd{};
    cmd.stamp_ns = t0;
    cmd.seq = 1U;
    cmd.mode = ControlMode::kRlResidual;
    cmd.vx = 0.5;
    cmd.vy = 0.2;
    cmd.wz = 0.4;
    cmd.residual_vx = 1.0;  // clamped to +0.10
    cmd.residual_vy = -0.5; // clamped to -0.05
    cmd.residual_wz = 1.0;  // clamped to +0.15

    const auto out0 = gate.step(cmd, state, t0);
    EXPECT_TRUE(out0.clamped);
    EXPECT_EQ(out0.reason, SafetyReason::kClamped);
    EXPECT_NEAR(out0.command.residual_vx, 0.10, 1e-9);
    EXPECT_NEAR(out0.command.residual_vy, -0.05, 1e-9);
    EXPECT_NEAR(out0.command.residual_wz, 0.15, 1e-9);
    EXPECT_NEAR(out0.command.vx, 0.60, 1e-9);
    EXPECT_NEAR(out0.command.vy, 0.15, 1e-9);
    EXPECT_NEAR(out0.command.wz, 0.55, 1e-9);

    // Next step 10 ms later asking for step within velocity bounds -> pure accel slew limit
    const uint64_t t1 = t0 + 10000000ULL;
    state.stamp_ns = t1;
    ControlCommand jump{};
    jump.stamp_ns = t1;
    jump.seq = 2U;
    jump.mode = ControlMode::kClassic;
    jump.vx = 1.8; // inside max_vx=2.0 ellipse, exceeds accel=4.0*0.01=0.04
    jump.vy = 0.15;
    jump.wz = 2.0;

    const auto out1 = gate.step(jump, state, t1);
    EXPECT_TRUE(out1.clamped);
    EXPECT_NEAR(out1.command.vx, 0.64, 1e-9);
    EXPECT_NEAR(out1.command.vy, 0.15, 1e-9);
    EXPECT_NEAR(out1.command.wz, 0.63, 1e-9);

    // 1 second later asking for huge diagonal velocity -> velocity ellipse clamp
    const uint64_t t2 = t1 + 1000000000ULL;
    state.stamp_ns = t2;
    ControlCommand over_vel{};
    over_vel.stamp_ns = t2;
    over_vel.seq = 3U;
    over_vel.mode = ControlMode::kClassic;
    over_vel.vx = 4.0;
    over_vel.vy = 2.0;
    over_vel.wz = 10.0;
    const auto out2 = gate.step(over_vel, state, t2);
    EXPECT_TRUE(out2.clamped);
    EXPECT_LE(std::hypot(out2.command.vx / limits.max_vx, out2.command.vy / limits.max_vy),
              1.0 + 1e-9);
    EXPECT_NEAR(out2.command.wz, limits.max_wz, 1e-9);
}

TEST(SafetyGateTest, StateTimeoutNormalizedResidualArmClampAndStrikeCooldown) {
    SafetyLimits limits;
    limits.max_vx = 2.0;
    limits.max_vy = 2.0;
    limits.max_wz = 3.0;
    limits.max_residual_ratio = 0.05;
    limits.residual_is_normalized = true;
    limits.state_timeout_ns = 100000000ULL;
    limits.min_arm_pitch_rad = -0.5;
    limits.max_arm_pitch_rad = 1.0;
    limits.max_arm_pitch_rate_rad_s = 2.0;
    limits.strike_min_interval_ns = 250000000ULL;

    SafetyGate gate(limits);
    ChassisState state{};
    const uint64_t t0 = 4000000000ULL;
    state.stamp_ns = t0;

    // 1) Normalized residual [-1, 1] maps to +/-5% * max_v, arm pitch clamped to 1.0, strike
    // allowed
    ControlCommand cmd{};
    cmd.stamp_ns = t0;
    cmd.seq = 1U;
    cmd.mode = ControlMode::kRlResidual;
    cmd.vx = 0.5;
    cmd.residual_vx = 0.5;   // 0.5 * 0.05 * 2.0 = 0.05 m/s
    cmd.residual_vy = -2.0;  // clamped to -1.0 -> -0.10 m/s
    cmd.arm_pitch_rad = 2.5; // clamped to 1.0 rad
    cmd.strike_trigger = 1U;

    const auto out0 = gate.step(cmd, state, t0);
    EXPECT_TRUE(out0.clamped);
    EXPECT_NEAR(out0.command.residual_vx, 0.05, 1e-9);
    EXPECT_NEAR(out0.command.residual_vy, -0.10, 1e-9);
    EXPECT_NEAR(out0.command.vx, 0.55, 1e-9);
    EXPECT_NEAR(out0.command.vy, -0.10, 1e-9);
    EXPECT_NEAR(out0.command.arm_pitch_rad, 1.0, 1e-9);
    EXPECT_EQ(out0.command.strike_trigger, 1U);

    // 2) 50 ms later: strike rejected during 250 ms cooldown; arm rate clamped (2.0 * 0.05 = 0.1
    // rad)
    const uint64_t t1 = t0 + 50000000ULL;
    state.stamp_ns = t1;
    cmd.stamp_ns = t1;
    cmd.seq = 2U;
    cmd.residual_vy = 0.0;
    cmd.arm_pitch_rad = -0.4;
    cmd.strike_trigger = 1U;
    const auto out1 = gate.step(cmd, state, t1);
    EXPECT_TRUE(out1.clamped);
    EXPECT_EQ(out1.command.strike_trigger, 0U);
    EXPECT_NEAR(out1.command.arm_pitch_rad, 0.9, 1e-9);

    // 3) 300 ms since first strike: cooldown elapsed, strike permitted again
    const uint64_t t2 = t0 + 300000000ULL;
    state.stamp_ns = t2;
    cmd.stamp_ns = t2;
    cmd.seq = 3U;
    cmd.arm_pitch_rad = 0.9;
    const auto out2 = gate.step(cmd, state, t2);
    EXPECT_EQ(out2.command.strike_trigger, 1U);

    // 4) Stale state feedback (150 ms old > 100 ms limit) with fresh cmd -> kStateTimeout hard stop
    const uint64_t t3 = t2 + 150000000ULL;
    cmd.stamp_ns = t3;
    cmd.seq = 4U;
    state.stamp_ns = t2;
    const auto out_stale = gate.step(cmd, state, t3);
    EXPECT_TRUE(out_stale.timed_out);
    EXPECT_EQ(out_stale.reason, SafetyReason::kStateTimeout);
    EXPECT_EQ(out_stale.command.mode, ControlMode::kEstop);
    EXPECT_DOUBLE_EQ(out_stale.command.vx, 0.0);
    EXPECT_EQ(out_stale.command.strike_trigger, 0U);
}

TEST(ControlBusIpcTest, TwoProcessRoundtripZeroCopy) {
    const std::string root_dir = make_temp_dir("vbi_ctrl_ipc");
    ASSERT_FALSE(root_dir.empty());
    TempDirGuard guard{root_dir};

    int pipe_fds[2]{-1, -1};
    int ack_fds[2]{-1, -1};
    ASSERT_EQ(::pipe(pipe_fds), 0);
    ASSERT_EQ(::pipe(ack_fds), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        ::close(pipe_fds[0]);
        ::close(ack_fds[1]);
        const std::string ready_str = std::to_string(pipe_fds[1]);
        const std::string ack_str = std::to_string(ack_fds[0]);
        const char* argv[] = {VBI_CONTROL_TEST_PATH, "--ipc-peer",    root_dir.c_str(),
                              ready_str.c_str(),     ack_str.c_str(), nullptr};
        ::execv(VBI_CONTROL_TEST_PATH, const_cast<char* const*>(argv));
        ::_exit(127);
    }

    ::close(pipe_fds[1]);
    ::close(ack_fds[0]);

    ControlBusOptions opts;
    opts.root_path = root_dir;
    opts.node_name = "control_test_parent";
    opts.source_name = "control_test_parent";
    ControlBus bus(opts);

    auto ball_pub = bus.open_ball_obs_pub();
    auto state_pub = bus.open_chassis_state_pub();
    auto cmd_sub = bus.open_cmd_sub();

    char ready = 0;
    ASSERT_EQ(::read(pipe_fds[0], &ready, 1), 1);
    ::close(pipe_fds[0]);
    ASSERT_EQ(ready, 'R');

    BallObservation3D ball{};
    ball.stamp_ns = vbi::now_boottime_ns();
    ball.frame_idx = 77U;
    ball.valid = 1U;
    ball.pos[0] = 1.25;
    ball.pos[1] = -0.5;
    ball.pos[2] = 2.0;
    ball.confidence = 0.92;
    ASSERT_TRUE(ball_pub.publish(ball, ball.stamp_ns, 700U));

    ChassisState st{};
    st.stamp_ns = vbi::now_boottime_ns();
    st.seq = 88U;
    st.x = 0.5;
    st.battery_v = 24.1;
    ASSERT_TRUE(state_pub.publish(st, st.stamp_ns, 800U));

    bool got_cmd = false;
    ControlCommand rx_cmd{};
    vbi::MsgHeader rx_hdr{};
    const uint64_t deadline = vbi::now_boottime_ns() + 5000000000ULL;
    while (!got_cmd && vbi::now_boottime_ns() < deadline) {
        cmd_sub.drain_zero_copy([&](const vbi::MsgHeader& hdr, const ControlCommand& cmd) {
            rx_hdr = hdr;
            rx_cmd = cmd;
            got_cmd = true;
        });
        if (!got_cmd) {
            (void)bus.wait_ms(2U);
        }
    }

    const char ack_byte = 'A';
    EXPECT_EQ(::write(ack_fds[1], &ack_byte, 1), 1);
    ::close(ack_fds[1]);

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);

    ASSERT_TRUE(got_cmd);
    EXPECT_TRUE(vbi::valid_header(rx_hdr));
    EXPECT_EQ(rx_hdr.trace_id, 999U);
    EXPECT_EQ(rx_hdr.payload_bytes, sizeof(ControlCommand));
    EXPECT_EQ(rx_cmd.seq, 99U);
    EXPECT_EQ(rx_cmd.mode, ControlMode::kRlResidual);
    EXPECT_DOUBLE_EQ(rx_cmd.vx, 1.0);
    EXPECT_DOUBLE_EQ(rx_cmd.residual_vx, 0.04);
    EXPECT_EQ(rx_cmd.strike_trigger, 1U);
}

TEST(SafetyGateTest, AxisWiseSlewPostEllipseResidualTimeoutAndRejectOutOfRange) {
    SafetyLimits limits;
    limits.max_vx = 1.5;
    limits.max_vy = 1.0;
    limits.max_wz = 2.5;
    limits.max_accel_x = 5.0;
    limits.max_accel_y = 2.0;
    limits.max_accel_wz = 10.0;
    limits.max_residual_ratio = 0.05;
    limits.residual_is_normalized = true;
    limits.reject_out_of_range_residual = true;
    limits.command_timeout_ns = 200000000ULL;
    limits.residual_timeout_ns = 100000000ULL;
    limits.state_timeout_ns = 200000000ULL;
    SafetyGate gate(limits);

    const uint64_t t0 = 5000000000ULL;
    ChassisState state{};
    state.stamp_ns = t0;

    // 1) Move cleanly to boundary (max_vx, 0)
    ControlCommand c0{};
    c0.stamp_ns = t0;
    c0.seq = 1U;
    c0.mode = ControlMode::kClassic;
    c0.vx = 1.5;
    c0.vy = 0.0;
    const auto o0 = gate.step(c0, state, t0);
    EXPECT_EQ(o0.reason, SafetyReason::kOk);
    EXPECT_NEAR(o0.command.vx, 1.5, 1e-9);

    // 2) Turn rapidly toward (1.5, 0.8): axis-wise slew tries to keep vx=1.5 while vy steps to
    // 0.2, which would poke outside the ellipse unless re-projected after slew!
    const uint64_t t1 = t0 + 100000000ULL;
    state.stamp_ns = t1;
    ControlCommand c1{};
    c1.stamp_ns = t1;
    c1.seq = 2U;
    c1.mode = ControlMode::kClassic;
    c1.vx = 1.5;
    c1.vy = 0.8;
    const auto o1 = gate.step(c1, state, t1);
    EXPECT_TRUE(o1.clamped);
    EXPECT_LE(std::hypot(o1.command.vx / limits.max_vx, o1.command.vy / limits.max_vy),
              1.0 + 1e-12);

    // 3) Out-of-range normalized residual (>1.0) stripped -> kFallbackToClassic
    const uint64_t t2 = t1 + 20000000ULL;
    state.stamp_ns = t2;
    ControlCommand bad_rl{};
    bad_rl.stamp_ns = t2;
    bad_rl.seq = 3U;
    bad_rl.mode = ControlMode::kRlResidual;
    bad_rl.vx = 0.5;
    bad_rl.residual_vx = 1.5;
    const auto o2 = gate.step(bad_rl, state, t2);
    EXPECT_EQ(o2.reason, SafetyReason::kFallbackToClassic);
    EXPECT_EQ(o2.command.mode, ControlMode::kClassic);
    EXPECT_DOUBLE_EQ(o2.command.residual_vx, 0.0);

    // 4) Residual stale (>100ms) with fresh classic_fallback (<200ms) -> kFallbackToClassic
    const uint64_t t3 = t2 + 120000000ULL;
    state.stamp_ns = t3;
    ControlCommand stale_rl{};
    stale_rl.stamp_ns = t2; // age = 120ms > residual_timeout_ns(100ms)
    stale_rl.seq = 4U;
    stale_rl.mode = ControlMode::kRlResidual;
    stale_rl.vx = 0.5;
    stale_rl.residual_vx = 0.5;
    ControlCommand fresh_classic{};
    fresh_classic.stamp_ns = t3;
    fresh_classic.seq = 4U;
    fresh_classic.mode = ControlMode::kClassic;
    fresh_classic.vx = 0.5;
    const auto o3 = gate.step(stale_rl, state, t3, &fresh_classic);
    EXPECT_EQ(o3.reason, SafetyReason::kFallbackToClassic);
    EXPECT_TRUE(o3.timed_out);
    EXPECT_EQ(o3.command.mode, ControlMode::kClassic);
}

TEST(SafetyGateTest, IsFreshEdgeCasesAndClockDomainMixing) {
    // 1) stamp_ns == 0 with now_ns > 0 must be rejected even when now_ns < timeout_ns
    EXPECT_FALSE(SafetyGate::is_fresh(0ULL, 1000000ULL, 200000000ULL));
    EXPECT_TRUE(SafetyGate::is_fresh(0ULL, 0ULL, 200000000ULL));

    // 2) Future skew bounded by min(timeout_ns, max_future_skew_ns)
    const uint64_t now = 1000000000ULL;
    EXPECT_TRUE(SafetyGate::is_fresh(now + 5000000ULL, now, 200000000ULL, 10000000ULL));
    EXPECT_FALSE(SafetyGate::is_fresh(now + 50000000ULL, now, 200000000ULL, 10000000ULL));

    // 3) Mixed sim_ns (1s) vs wall CLOCK_BOOTTIME fails closed; backward now_ns fails closed
    SafetyLimits limits;
    limits.command_timeout_ns = 200000000ULL;
    limits.state_timeout_ns = 200000000ULL;
    limits.max_future_skew_ns = 10000000ULL;
    SafetyGate gate(limits);

    const uint64_t sim_ns = 1020000000ULL;
    ChassisState state{};
    state.stamp_ns = sim_ns;

    ControlCommand wall_cmd{};
    wall_cmd.stamp_ns = vbi::now_boottime_ns();
    wall_cmd.seq = 1U;
    wall_cmd.mode = ControlMode::kClassic;
    wall_cmd.vx = 1.0;
    if (wall_cmd.stamp_ns > sim_ns + limits.max_future_skew_ns) {
        const auto mixed_out = gate.step(wall_cmd, state, sim_ns);
        EXPECT_EQ(mixed_out.reason, SafetyReason::kWatchdogTimeout);
        EXPECT_EQ(mixed_out.command.mode, ControlMode::kEstop);
        EXPECT_DOUBLE_EQ(mixed_out.command.vx, 0.0);
    }

    const uint64_t sim_ns2 = sim_ns + 250000000ULL;
    state.stamp_ns = sim_ns2;
    ControlCommand sim_cmd{};
    sim_cmd.stamp_ns = sim_ns2;
    sim_cmd.seq = 2U;
    sim_cmd.mode = ControlMode::kClassic;
    sim_cmd.vx = 0.8;
    const auto ok_out = gate.step(sim_cmd, state, sim_ns2);
    EXPECT_EQ(ok_out.reason, SafetyReason::kOk);
    EXPECT_DOUBLE_EQ(ok_out.command.vx, 0.8);

    // Non-monotonic now_ns < prev_ns_ fails closed to kInvalidInput + zero velocity
    const uint64_t back_ns = sim_ns2 - 5000000ULL;
    state.stamp_ns = back_ns;
    sim_cmd.stamp_ns = back_ns;
    const auto back_out = gate.step(sim_cmd, state, back_ns);
    EXPECT_EQ(back_out.reason, SafetyReason::kInvalidInput);
    EXPECT_EQ(back_out.command.mode, ControlMode::kEstop);
    EXPECT_DOUBLE_EQ(back_out.command.vx, 0.0);
}

TEST(SafetyGateTest, SilVirtualClockResidualFlow) {
    SafetyLimits limits;
    limits.max_vx = 2.0;
    limits.max_vy = 2.0;
    limits.max_wz = 3.0;
    limits.max_accel_xy = 100.0;
    limits.max_accel_wz = 100.0;
    limits.max_residual_ratio = 0.10;
    limits.residual_is_normalized = true;
    limits.reject_out_of_range_residual = true;
    limits.command_timeout_ns = 200000000ULL;
    limits.residual_timeout_ns = 40000000ULL;
    limits.state_timeout_ns = 200000000ULL;
    SafetyGate gate(limits);

    const uint64_t t0 = 1000000000ULL;
    ChassisState state{};
    state.stamp_ns = t0;

    ControlCommand rl_cmd{};
    rl_cmd.stamp_ns = t0;
    rl_cmd.seq = 1U;
    rl_cmd.mode = ControlMode::kRlResidual;
    rl_cmd.vx = 0.5;
    rl_cmd.residual_vx = 0.5; // 0.5 * 0.10 * 2.0 = 0.10 m/s
    const auto out0 = gate.step(rl_cmd, state, t0);
    EXPECT_EQ(out0.reason, SafetyReason::kOk);
    EXPECT_NEAR(out0.command.residual_vx, 0.10, 1e-9);
    EXPECT_NEAR(out0.command.vx, 0.60, 1e-9);

    // Out-of-range residual rejected to classic
    const uint64_t t1 = t0 + 20000000ULL;
    state.stamp_ns = t1;
    rl_cmd.stamp_ns = t1;
    rl_cmd.seq = 2U;
    rl_cmd.residual_vx = 1.25;
    const auto out1 = gate.step(rl_cmd, state, t1);
    EXPECT_EQ(out1.reason, SafetyReason::kFallbackToClassic);
    EXPECT_EQ(out1.command.mode, ControlMode::kClassic);
    EXPECT_DOUBLE_EQ(out1.command.residual_vx, 0.0);

    // Residual timeout (>40ms) degrades to classic_fallback
    const uint64_t t2 = t1 + 60000000ULL;
    state.stamp_ns = t2;
    rl_cmd.residual_vx = 0.5;
    rl_cmd.stamp_ns = t1; // 60ms old > 40ms residual_timeout_ns
    ControlCommand fb{};
    fb.stamp_ns = t2;
    fb.seq = 3U;
    fb.mode = ControlMode::kClassic;
    fb.vx = 0.4;
    const auto out2 = gate.step(rl_cmd, state, t2, &fb);
    EXPECT_EQ(out2.reason, SafetyReason::kFallbackToClassic);
    EXPECT_TRUE(out2.timed_out);
    EXPECT_DOUBLE_EQ(out2.command.vx, 0.4);
}

TEST(ControlBusIpcTest, ExplicitPubTimestampPreservedInHeader) {
    const std::string root_dir = make_temp_dir("vbi_ctrl_ts");
    ASSERT_FALSE(root_dir.empty());
    TempDirGuard guard{root_dir};

    ControlBusOptions opts;
    opts.root_path = root_dir;
    opts.node_name = "ts_test_node";
    opts.source_name = "ts_test_src";
    ControlBus bus(opts);

    auto ball_pub = bus.open_ball_obs_pub();
    auto ball_sub = bus.open_ball_obs_sub();

    const uint64_t sim_ns = 1020000000ULL;
    BallObservation3D ball{};
    ball.stamp_ns = sim_ns;
    ball.frame_idx = 11U;
    ball.valid = 1U;
    ASSERT_TRUE(ball_pub.publish(ball, sim_ns, 555U, sim_ns));

    auto rx1 = ball_sub.receive_one();
    ASSERT_TRUE(rx1.has_value());
    EXPECT_EQ(rx1->first.sensor_ts_ns, sim_ns);
    EXPECT_EQ(rx1->first.pub_ts_ns, sim_ns);
    EXPECT_EQ(rx1->first.trace_id, 555U);

    // Default pub_ts_ns = 0U falls back to CLOCK_BOOTTIME
    const uint64_t before_wall = vbi::now_boottime_ns();
    ASSERT_TRUE(ball_pub.publish_in_place(
        [&](BallObservation3D& dst) {
            dst.stamp_ns = sim_ns;
            dst.frame_idx = 12U;
            dst.valid = 1U;
        },
        sim_ns, 556U));
    auto rx2 = ball_sub.receive_one();
    ASSERT_TRUE(rx2.has_value());
    EXPECT_EQ(rx2->first.sensor_ts_ns, sim_ns);
    EXPECT_GE(rx2->first.pub_ts_ns, before_wall);
}

} // namespace

int main(int argc, char** argv) {
    if (argc == 5 && std::string_view(argv[1]) == "--ipc-peer") {
        return run_ipc_peer(argv[2], std::atoi(argv[3]), std::atoi(argv[4]));
    }
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
