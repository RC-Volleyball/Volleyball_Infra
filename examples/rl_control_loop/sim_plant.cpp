#include <algorithm>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <string_view>

#include "vbi/control.hpp"
#include "vbi/meta.hpp"
#include "vbi/trace.hpp"

namespace {

std::atomic<bool> g_stop{false};

void handle_signal(int /*sig*/) { g_stop.store(true, std::memory_order_relaxed); }

struct Options {
    std::string root_path;
    std::string topic_prefix;
    uint64_t steps{200U};
    double duration_sec{0.0};
    double rate_hz{100.0};
    bool trace{false};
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
        if (arg == "--root-path" || arg == "--root-dir") {
            opts.root_path = next_val(argv[i]);
        } else if (arg == "--prefix") {
            opts.topic_prefix = next_val("--prefix");
        } else if (arg == "--steps") {
            opts.steps = std::strtoull(next_val("--steps"), nullptr, 10);
        } else if (arg == "--duration") {
            opts.duration_sec = std::strtod(next_val("--duration"), nullptr);
        } else if (arg == "--rate-hz") {
            opts.rate_hz = std::max(1.0, std::strtod(next_val("--rate-hz"), nullptr));
        } else if (arg == "--trace") {
            opts.trace = true;
        } else if (arg == "--help" || arg == "-h") {
            std::printf("Usage: vbi_rl_sim_plant [--root-path DIR] [--prefix P] "
                        "[--steps N] [--duration SEC] [--rate-hz HZ] [--trace]\n");
            std::exit(0);
        }
    }
    return opts;
}

void compute_swerve_wheels(double vx, double vy, double wz, double (&angles)[4],
                           double (&speeds)[4]) noexcept {
    // 4 symmetric modules at (+/-L, +/-W) around chassis center.
    constexpr double kHalfL = 0.25;
    constexpr double kHalfW = 0.25;
    constexpr double kPosX[4] = {kHalfL, kHalfL, -kHalfL, -kHalfL};
    constexpr double kPosY[4] = {kHalfW, -kHalfW, kHalfW, -kHalfW};
    for (int i = 0; i < 4; ++i) {
        const double wvx = vx - wz * kPosY[i];
        const double wvy = vy + wz * kPosX[i];
        speeds[i] = std::hypot(wvx, wvy);
        angles[i] = (speeds[i] > 1e-4) ? std::atan2(wvy, wvx) : angles[i];
    }
}

} // namespace

int main(int argc, char** argv) {
    using namespace vbi::control;
    iox2::set_log_level_from_env_or(iox2::LogLevel::Warn);
    std::signal(SIGINT, handle_signal);
    std::signal(SIGTERM, handle_signal);

    const Options opts = parse_args(argc, argv);
    if (opts.trace) {
        vbi::trace::TraceOptions topts;
        topts.in_process = false;
        (void)vbi::trace::init(topts);
    }

    ControlBusOptions bus_opts;
    bus_opts.root_path = opts.root_path;
    bus_opts.topic_prefix = opts.topic_prefix;
    bus_opts.node_name = "vbi_rl_sim_plant";
    bus_opts.source_name = "vbi_rl_sim_plant";

    ControlBus bus(bus_opts);
    auto ball_pub = bus.open_ball_obs_pub();
    auto state_pub = bus.open_chassis_state_pub();
    auto cmd_sub = bus.open_cmd_sub();

    SafetyLimits plant_limits;
    SafetyGate plant_gate(plant_limits);

    const uint64_t period_ms =
        std::max<uint64_t>(1U, static_cast<uint64_t>(std::llround(1000.0 / opts.rate_hz)));
    const double dt = 1.0 / opts.rate_hz;
    const uint64_t start_ns = vbi::now_boottime_ns();
    const uint64_t duration_ns =
        (opts.duration_sec > 0.0) ? static_cast<uint64_t>(opts.duration_sec * 1e9) : 0ULL;

    ChassisState state{};
    state.battery_v = 24.4;

    ControlCommand latest_cmd{};
    bool has_cmd = false;
    uint64_t cmd_rx_count = 0U;
    uint64_t step = 0U;

    while (!g_stop.load(std::memory_order_relaxed)) {
        if (opts.steps > 0U && step >= opts.steps) {
            break;
        }
        const uint64_t now_ns = vbi::now_boottime_ns();
        if (duration_ns > 0U && (now_ns - start_ns) >= duration_ns) {
            break;
        }

        const uint64_t trace_id = (step + 1U) * 100U;
        VBI_TRACE_SCOPE("vbi.control", "sim_plant_step", trace_id);

        cmd_sub.drain_zero_copy([&](const vbi::MsgHeader& /*hdr*/, const ControlCommand& cmd) {
            latest_cmd = cmd;
            has_cmd = true;
            ++cmd_rx_count;
        });

        ControlCommand effective_cmd = has_cmd ? latest_cmd : ControlCommand{};
        if (!has_cmd) {
            effective_cmd.mode = ControlMode::kClassic;
            effective_cmd.stamp_ns = now_ns;
        }
        state.stamp_ns = now_ns;
        const SafetyOutcome gated = plant_gate.step(effective_cmd, state, now_ns);

        state.vx = gated.command.vx;
        state.vy = gated.command.vy;
        state.wz = gated.command.wz;
        const double c = std::cos(state.yaw);
        const double s = std::sin(state.yaw);
        state.x += (c * state.vx - s * state.vy) * dt;
        state.y += (s * state.vx + c * state.vy) * dt;
        state.yaw += state.wz * dt;
        compute_swerve_wheels(state.vx, state.vy, state.wz, state.wheel_angles, state.wheel_speeds);
        state.stamp_ns = now_ns;
        state.seq = step + 1U;

        const double sim_t = static_cast<double>(step) * dt;

        (void)ball_pub.publish_in_place(
            [&](BallObservation3D& ball) {
                ball.stamp_ns = now_ns;
                ball.frame_idx = step + 1U;
                ball.valid = 1U;
                ball.fallback = 0U;
                ball.pos[0] = 2.0 + 0.35 * std::sin(sim_t * 1.2);
                ball.pos[1] = 0.8 * std::cos(sim_t * 0.8);
                ball.pos[2] = std::max(0.2, 2.5 - 0.5 * std::fmod(sim_t, 2.0));
                ball.cov[0] = 0.002;
                ball.cov[4] = 0.002;
                ball.cov[8] = 0.004;
                ball.vel_hint[0] = 0.42 * std::cos(sim_t * 1.2);
                ball.vel_hint[1] = -0.64 * std::sin(sim_t * 0.8);
                ball.vel_hint[2] = -1.2;
                ball.confidence = 0.96;
            },
            now_ns, trace_id);

        (void)state_pub.publish(state, now_ns, trace_id);
        if (opts.trace) {
            (void)vbi::trace::export_pending();
        }

        ++step;
        if (!bus.wait_ms(period_ms)) {
            break;
        }
    }

    if (opts.trace) {
        (void)vbi::trace::export_pending();
        vbi::trace::shutdown();
    }

    std::printf("sim_plant finished: steps=%llu cmd_rx=%llu pos=(%.3f, %.3f, %.3f)\n",
                static_cast<unsigned long long>(step),
                static_cast<unsigned long long>(cmd_rx_count), state.x, state.y, state.yaw);
    return 0;
}
