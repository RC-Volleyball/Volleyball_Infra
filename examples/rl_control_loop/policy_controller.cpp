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
            std::printf("Usage: vbi_rl_controller [--root-path DIR] [--prefix P] "
                        "[--steps N] [--duration SEC] [--rate-hz HZ] [--trace]\n");
            std::exit(0);
        }
    }
    return opts;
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
    bus_opts.node_name = "vbi_rl_controller";
    bus_opts.source_name = "vbi_rl_controller";

    ControlBus bus(bus_opts);
    auto ball_sub = bus.open_ball_obs_sub();
    auto state_sub = bus.open_chassis_state_sub();
    auto cmd_pub = bus.open_cmd_pub();

    SafetyLimits limits;
    limits.max_vx = 2.0;
    limits.max_vy = 2.0;
    limits.max_wz = 2.5;
    limits.max_accel_xy = 4.0;
    limits.max_accel_wz = 6.0;
    limits.max_residual_ratio = 0.05; // 5% RL residual cap per USB2CAN_motor
    SafetyGate gate(limits);

    const uint64_t period_ms =
        std::max<uint64_t>(1U, static_cast<uint64_t>(std::llround(1000.0 / opts.rate_hz)));
    const uint64_t start_ns = vbi::now_boottime_ns();
    const uint64_t duration_ns =
        (opts.duration_sec > 0.0) ? static_cast<uint64_t>(opts.duration_sec * 1e9) : 0ULL;

    BallObservation3D latest_ball{};
    ChassisState latest_state{};
    uint64_t ball_rx = 0U;
    uint64_t state_rx = 0U;
    uint64_t cmd_tx = 0U;
    uint64_t clamped_count = 0U;
    uint64_t last_trace_id = 0U;
    uint64_t step = 0U;

    while (!g_stop.load(std::memory_order_relaxed)) {
        if (opts.steps > 0U && step >= opts.steps) {
            break;
        }
        const uint64_t now_ns = vbi::now_boottime_ns();
        if (duration_ns > 0U && (now_ns - start_ns) >= duration_ns) {
            break;
        }

        ball_sub.drain_zero_copy([&](const vbi::MsgHeader& hdr, const BallObservation3D& obs) {
            latest_ball = obs;
            last_trace_id = hdr.trace_id;
            ++ball_rx;
        });
        state_sub.drain_zero_copy([&](const vbi::MsgHeader& /*hdr*/, const ChassisState& st) {
            latest_state = st;
            ++state_rx;
        });

        VBI_TRACE_SCOPE("vbi.control", "policy_step", last_trace_id);

        ControlCommand raw_cmd{};
        raw_cmd.stamp_ns = now_ns;
        raw_cmd.seq = step + 1U;
        raw_cmd.mode = ControlMode::kRlResidual;

        if (latest_ball.valid != 0U) {
            const double dx = latest_ball.pos[0] - latest_state.x;
            const double dy = latest_ball.pos[1] - latest_state.y;
            const double c = std::cos(latest_state.yaw);
            const double s = std::sin(latest_state.yaw);
            // World interception velocity -> body FLU frame
            const double world_vx = std::clamp(1.2 * dx, -limits.max_vx, limits.max_vx);
            const double world_vy = std::clamp(1.2 * dy, -limits.max_vy, limits.max_vy);
            raw_cmd.vx = c * world_vx + s * world_vy;
            raw_cmd.vy = -s * world_vx + c * world_vy;
            raw_cmd.wz = std::clamp(-0.5 * latest_state.yaw, -limits.max_wz, limits.max_wz);

            // Simulated policy residual (exceeds 5% intentionally at peaks to exercise SafetyGate)
            const double phase = static_cast<double>(step) * 0.1;
            raw_cmd.residual_vx = 0.25 * std::sin(phase);
            raw_cmd.residual_vy = 0.15 * std::cos(phase);
            raw_cmd.residual_wz = 0.05 * std::sin(phase * 0.5);
            raw_cmd.arm_pitch_rad = 0.35;
            raw_cmd.arm_yaw_rad = 0.0;
        }

        ControlCommand classic_fallback = raw_cmd;
        classic_fallback.mode = ControlMode::kClassic;
        classic_fallback.residual_vx = 0.0;
        classic_fallback.residual_vy = 0.0;
        classic_fallback.residual_wz = 0.0;

        const SafetyOutcome safe = gate.step(raw_cmd, latest_state, now_ns, &classic_fallback);
        if (safe.clamped) {
            ++clamped_count;
        }
        if (cmd_pub.publish(safe.command, now_ns, last_trace_id)) {
            ++cmd_tx;
        }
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

    std::printf("policy_controller finished: steps=%llu ball_rx=%llu state_rx=%llu "
                "cmd_tx=%llu clamped=%llu\n",
                static_cast<unsigned long long>(step), static_cast<unsigned long long>(ball_rx),
                static_cast<unsigned long long>(state_rx), static_cast<unsigned long long>(cmd_tx),
                static_cast<unsigned long long>(clamped_count));
    return 0;
}
