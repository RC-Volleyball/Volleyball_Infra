#include "vbi/control.hpp"

#include <algorithm>
#include <cmath>

namespace vbi::control {
namespace {

bool is_finite_limits(const SafetyLimits& limits) noexcept {
    return std::isfinite(limits.max_vx) && limits.max_vx >= 0.0 && std::isfinite(limits.max_vy) &&
           limits.max_vy >= 0.0 && std::isfinite(limits.max_wz) && limits.max_wz >= 0.0 &&
           std::isfinite(limits.max_accel_xy) && limits.max_accel_xy >= 0.0 &&
           std::isfinite(limits.max_accel_x) && limits.max_accel_x >= 0.0 &&
           std::isfinite(limits.max_accel_y) && limits.max_accel_y >= 0.0 &&
           std::isfinite(limits.max_accel_wz) && limits.max_accel_wz >= 0.0 &&
           std::isfinite(limits.max_residual_ratio) && limits.max_residual_ratio >= 0.0 &&
           limits.max_residual_ratio <= 1.0 && limits.command_timeout_ns > 0U &&
           std::isfinite(limits.min_arm_pitch_rad) && std::isfinite(limits.max_arm_pitch_rad) &&
           limits.min_arm_pitch_rad <= limits.max_arm_pitch_rad &&
           std::isfinite(limits.min_arm_yaw_rad) && std::isfinite(limits.max_arm_yaw_rad) &&
           limits.min_arm_yaw_rad <= limits.max_arm_yaw_rad &&
           std::isfinite(limits.max_arm_pitch_rate_rad_s) &&
           limits.max_arm_pitch_rate_rad_s >= 0.0 && std::isfinite(limits.max_arm_yaw_rate_rad_s) &&
           limits.max_arm_yaw_rate_rad_s >= 0.0;
}

bool is_finite_state(const ChassisState& state) noexcept {
    if (!std::isfinite(state.x) || !std::isfinite(state.y) || !std::isfinite(state.yaw) ||
        !std::isfinite(state.vx) || !std::isfinite(state.vy) || !std::isfinite(state.wz) ||
        !std::isfinite(state.battery_v)) {
        return false;
    }
    for (int i = 0; i < 4; ++i) {
        if (!std::isfinite(state.wheel_angles[i]) || !std::isfinite(state.wheel_speeds[i])) {
            return false;
        }
    }
    return true;
}

bool is_valid_command(const ControlCommand& cmd) noexcept {
    const auto raw_mode = static_cast<uint8_t>(cmd.mode);
    if (raw_mode > static_cast<uint8_t>(ControlMode::kDirectVel)) {
        return false;
    }
    return std::isfinite(cmd.vx) && std::isfinite(cmd.vy) && std::isfinite(cmd.wz) &&
           std::isfinite(cmd.residual_vx) && std::isfinite(cmd.residual_vy) &&
           std::isfinite(cmd.residual_wz) && std::isfinite(cmd.arm_pitch_rad) &&
           std::isfinite(cmd.arm_yaw_rad);
}

void clamp_xy_velocity(double& vx, double& vy, double max_vx, double max_vy,
                       bool& clamped) noexcept {
    if (max_vx <= 0.0) {
        if (vx != 0.0) {
            vx = 0.0;
            clamped = true;
        }
    }
    if (max_vy <= 0.0) {
        if (vy != 0.0) {
            vy = 0.0;
            clamped = true;
        }
    }
    if (max_vx > 0.0 && max_vy > 0.0) {
        const double norm = std::hypot(vx / max_vx, vy / max_vy);
        if (norm > 1.0) {
            vx /= norm;
            vy /= norm;
            clamped = true;
        }
    } else if (max_vx > 0.0) {
        const double c = std::clamp(vx, -max_vx, max_vx);
        if (c != vx) {
            vx = c;
            clamped = true;
        }
    } else if (max_vy > 0.0) {
        const double c = std::clamp(vy, -max_vy, max_vy);
        if (c != vy) {
            vy = c;
            clamped = true;
        }
    }
}

} // namespace

SafetyGate::SafetyGate(const SafetyLimits& limits) noexcept : limits_(limits) {}

bool SafetyGate::is_fresh(uint64_t stamp_ns, uint64_t now_ns, uint64_t timeout_ns,
                          uint64_t max_future_skew_ns) noexcept {
    if (stamp_ns == 0U && now_ns > 0U) {
        return false;
    }
    if (now_ns >= stamp_ns) {
        return (now_ns - stamp_ns) <= timeout_ns;
    }
    const uint64_t allowed_future = std::min(timeout_ns, max_future_skew_ns);
    return (stamp_ns - now_ns) <= allowed_future;
}

void SafetyGate::reset() noexcept {
    has_prev_ = false;
    prev_ns_ = 0U;
    prev_vx_ = 0.0;
    prev_vy_ = 0.0;
    prev_wz_ = 0.0;
    prev_arm_pitch_rad_ = 0.0;
    prev_arm_yaw_rad_ = 0.0;
    has_strike_ = false;
    last_strike_ns_ = 0U;
    latched_fault_ = false;
}

SafetyOutcome SafetyGate::step(const ControlCommand& cmd, const ChassisState& state,
                               uint64_t now_ns, const ControlCommand* classic_fallback) noexcept {
    SafetyOutcome outcome;
    outcome.command.stamp_ns = now_ns;
    outcome.command.seq = cmd.seq;

    auto hard_stop = [&](SafetyReason reason, bool estopped, bool faulted, bool timed_out) {
        prev_vx_ = 0.0;
        prev_vy_ = 0.0;
        prev_wz_ = 0.0;
        prev_arm_pitch_rad_ = 0.0;
        prev_arm_yaw_rad_ = 0.0;
        prev_ns_ = now_ns;
        has_prev_ = true;

        outcome.command = ControlCommand{};
        outcome.command.stamp_ns = now_ns;
        outcome.command.seq = cmd.seq;
        outcome.command.mode = ControlMode::kEstop;
        outcome.estopped = estopped;
        outcome.faulted = faulted;
        outcome.timed_out = timed_out;
        outcome.reason = reason;
        return outcome;
    };

    if (!is_finite_limits(limits_) || !is_finite_state(state) || !is_valid_command(cmd)) {
        return hard_stop(SafetyReason::kInvalidInput, false, false, false);
    }

    const bool estop_cond =
        (limits_.estop_required && state.estop_active != 0U) || (cmd.mode == ControlMode::kEstop);

    if (state.fault_flags != 0U) {
        latched_fault_ = true;
    }
    if (latched_fault_) {
        return hard_stop(SafetyReason::kFaultLatched, estop_cond, true, false);
    }
    if (estop_cond) {
        return hard_stop(SafetyReason::kEstopActive, true, false, false);
    }
    if (has_prev_ && now_ns < prev_ns_) {
        return hard_stop(SafetyReason::kInvalidInput, false, false, false);
    }
    if (limits_.state_timeout_ns > 0U &&
        !is_fresh(state.stamp_ns, now_ns, limits_.state_timeout_ns, limits_.max_future_skew_ns)) {
        return hard_stop(SafetyReason::kStateTimeout, false, false, true);
    }

    ControlCommand active_cmd = cmd;
    bool used_fallback = false;
    bool rejected_residual = false;

    const uint64_t cmd_timeout =
        (cmd.mode == ControlMode::kRlResidual && limits_.residual_timeout_ns > 0U)
            ? limits_.residual_timeout_ns
            : limits_.command_timeout_ns;

    if (!is_fresh(cmd.stamp_ns, now_ns, cmd_timeout, limits_.max_future_skew_ns)) {
        if (classic_fallback != nullptr) {
            if (!is_valid_command(*classic_fallback)) {
                return hard_stop(SafetyReason::kInvalidInput, false, false, true);
            }
            if (classic_fallback->mode != ControlMode::kEstop &&
                is_fresh(classic_fallback->stamp_ns, now_ns, limits_.command_timeout_ns,
                         limits_.max_future_skew_ns)) {
                active_cmd = *classic_fallback;
                active_cmd.mode = ControlMode::kClassic;
                active_cmd.residual_vx = 0.0;
                active_cmd.residual_vy = 0.0;
                active_cmd.residual_wz = 0.0;
                used_fallback = true;
            } else {
                return hard_stop(SafetyReason::kWatchdogTimeout, false, false, true);
            }
        } else {
            return hard_stop(SafetyReason::kWatchdogTimeout, false, false, true);
        }
    }

    bool clamped = false;
    double rvx = 0.0;
    double rvy = 0.0;
    double rwz = 0.0;
    double target_vx = active_cmd.vx;
    double target_vy = active_cmd.vy;
    double target_wz = active_cmd.wz;

    if (active_cmd.mode == ControlMode::kRlResidual) {
        const double max_rvx = limits_.max_residual_ratio * limits_.max_vx;
        const double max_rvy = limits_.max_residual_ratio * limits_.max_vy;
        const double max_rwz = limits_.max_residual_ratio * limits_.max_wz;

        if (limits_.residual_is_normalized) {
            if (limits_.reject_out_of_range_residual &&
                (std::abs(active_cmd.residual_vx) > 1.0 || std::abs(active_cmd.residual_vy) > 1.0 ||
                 std::abs(active_cmd.residual_wz) > 1.0)) {
                active_cmd.mode = ControlMode::kClassic;
                active_cmd.residual_vx = 0.0;
                active_cmd.residual_vy = 0.0;
                active_cmd.residual_wz = 0.0;
                rejected_residual = true;
            } else {
                const double nx = std::clamp(active_cmd.residual_vx, -1.0, 1.0);
                const double ny = std::clamp(active_cmd.residual_vy, -1.0, 1.0);
                const double nz = std::clamp(active_cmd.residual_wz, -1.0, 1.0);
                if (nx != active_cmd.residual_vx || ny != active_cmd.residual_vy ||
                    nz != active_cmd.residual_wz) {
                    clamped = true;
                }
                rvx = nx * max_rvx;
                rvy = ny * max_rvy;
                rwz = nz * max_rwz;
            }
        } else {
            rvx = std::clamp(active_cmd.residual_vx, -max_rvx, max_rvx);
            rvy = std::clamp(active_cmd.residual_vy, -max_rvy, max_rvy);
            rwz = std::clamp(active_cmd.residual_wz, -max_rwz, max_rwz);
            if (rvx != active_cmd.residual_vx || rvy != active_cmd.residual_vy ||
                rwz != active_cmd.residual_wz) {
                clamped = true;
            }
        }
        target_vx += rvx;
        target_vy += rvy;
        target_wz += rwz;
    }

    clamp_xy_velocity(target_vx, target_vy, limits_.max_vx, limits_.max_vy, clamped);
    const double clamped_wz = std::clamp(target_wz, -limits_.max_wz, limits_.max_wz);
    if (clamped_wz != target_wz) {
        target_wz = clamped_wz;
        clamped = true;
    }

    double target_pitch =
        std::clamp(active_cmd.arm_pitch_rad, limits_.min_arm_pitch_rad, limits_.max_arm_pitch_rad);
    double target_yaw =
        std::clamp(active_cmd.arm_yaw_rad, limits_.min_arm_yaw_rad, limits_.max_arm_yaw_rad);
    if (target_pitch != active_cmd.arm_pitch_rad || target_yaw != active_cmd.arm_yaw_rad) {
        clamped = true;
    }

    if (has_prev_) {
        const double dt = (now_ns > prev_ns_) ? static_cast<double>(now_ns - prev_ns_) * 1e-9 : 0.0;
        if (limits_.max_accel_x > 0.0 || limits_.max_accel_y > 0.0) {
            const double ax =
                (limits_.max_accel_x > 0.0) ? limits_.max_accel_x : limits_.max_accel_xy;
            const double ay =
                (limits_.max_accel_y > 0.0) ? limits_.max_accel_y : limits_.max_accel_xy;
            const double max_dx = ax * dt;
            const double max_dy = ay * dt;
            const double dvx = target_vx - prev_vx_;
            if (std::abs(dvx) > max_dx) {
                target_vx = prev_vx_ + std::clamp(dvx, -max_dx, max_dx);
                clamped = true;
            }
            const double dvy = target_vy - prev_vy_;
            if (std::abs(dvy) > max_dy) {
                target_vy = prev_vy_ + std::clamp(dvy, -max_dy, max_dy);
                clamped = true;
            }
        } else {
            const double max_dxy = limits_.max_accel_xy * dt;
            const double dvx = target_vx - prev_vx_;
            const double dvy = target_vy - prev_vy_;
            const double dnorm = std::hypot(dvx, dvy);
            if (dnorm > max_dxy && dnorm > 0.0) {
                const double scale = max_dxy / dnorm;
                target_vx = prev_vx_ + dvx * scale;
                target_vy = prev_vy_ + dvy * scale;
                clamped = true;
            }
        }
        clamp_xy_velocity(target_vx, target_vy, limits_.max_vx, limits_.max_vy, clamped);
        const double max_dwz = limits_.max_accel_wz * dt;
        const double dwz = target_wz - prev_wz_;
        if (std::abs(dwz) > max_dwz) {
            target_wz = prev_wz_ + std::clamp(dwz, -max_dwz, max_dwz);
            clamped = true;
        }

        const double max_dpitch = limits_.max_arm_pitch_rate_rad_s * dt;
        const double dpitch = target_pitch - prev_arm_pitch_rad_;
        if (std::abs(dpitch) > max_dpitch) {
            target_pitch = prev_arm_pitch_rad_ + std::clamp(dpitch, -max_dpitch, max_dpitch);
            clamped = true;
        }
        const double max_dyaw = limits_.max_arm_yaw_rate_rad_s * dt;
        const double dyaw = target_yaw - prev_arm_yaw_rad_;
        if (std::abs(dyaw) > max_dyaw) {
            target_yaw = prev_arm_yaw_rad_ + std::clamp(dyaw, -max_dyaw, max_dyaw);
            clamped = true;
        }
    }

    uint8_t safe_strike = 0U;
    if (!used_fallback && active_cmd.strike_trigger != 0U) {
        if (!has_strike_ || limits_.strike_min_interval_ns == 0U ||
            (now_ns >= last_strike_ns_ &&
             (now_ns - last_strike_ns_) >= limits_.strike_min_interval_ns)) {
            safe_strike = active_cmd.strike_trigger;
            has_strike_ = true;
            last_strike_ns_ = now_ns;
        } else {
            clamped = true;
        }
    }

    prev_vx_ = target_vx;
    prev_vy_ = target_vy;
    prev_wz_ = target_wz;
    prev_arm_pitch_rad_ = target_pitch;
    prev_arm_yaw_rad_ = target_yaw;
    prev_ns_ = now_ns;
    has_prev_ = true;

    outcome.command.stamp_ns = now_ns;
    outcome.command.seq = active_cmd.seq;
    outcome.command.mode = active_cmd.mode;
    outcome.command.vx = target_vx;
    outcome.command.vy = target_vy;
    outcome.command.wz = target_wz;
    outcome.command.residual_vx = rvx;
    outcome.command.residual_vy = rvy;
    outcome.command.residual_wz = rwz;
    outcome.command.arm_pitch_rad = target_pitch;
    outcome.command.arm_yaw_rad = target_yaw;
    outcome.command.strike_trigger = safe_strike;

    outcome.clamped = clamped || rejected_residual;
    outcome.timed_out = used_fallback;
    if (used_fallback || rejected_residual) {
        outcome.reason = SafetyReason::kFallbackToClassic;
    } else if (clamped) {
        outcome.reason = SafetyReason::kClamped;
    } else {
        outcome.reason = SafetyReason::kOk;
    }
    return outcome;
}

} // namespace vbi::control
