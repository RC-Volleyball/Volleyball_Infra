#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

#include "vbi/meta.hpp"

namespace vbi::control {

inline constexpr const char* kTopicBallObs = "/control/ball_obs";
inline constexpr const char* kTopicChassisState = "/control/chassis_state";
inline constexpr const char* kTopicControlCmd = "/control/cmd";
inline constexpr const char* kTopicSystemStats = "/sys/stats";

inline constexpr int32_t kNoPid = -1;
inline constexpr double kUnavailablePct = -1.0;
inline constexpr uint64_t kUnavailableBytes = std::numeric_limits<uint64_t>::max();
inline constexpr int32_t kUnavailableThermalMc = std::numeric_limits<int32_t>::min();

/// 3D ball observation POD message shared by perception, RL policy, and control loops.
struct alignas(8) BallObservation3D {
    static constexpr const char* kSchemaName = "vbi.control.BallObservation3D";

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

static_assert(sizeof(BallObservation3D) == 152U, "BallObservation3D must be 152 bytes");
static_assert(alignof(BallObservation3D) == 8U, "BallObservation3D must be 8-byte aligned");
static_assert(offsetof(BallObservation3D, pos) == 24U, "Unexpected pos offset");
static_assert(offsetof(BallObservation3D, cov) == 48U, "Unexpected cov offset");
static_assert(offsetof(BallObservation3D, vel_hint) == 120U, "Unexpected vel_hint offset");
static_assert(offsetof(BallObservation3D, confidence) == 144U, "Unexpected confidence offset");
static_assert(std::is_trivially_copyable<BallObservation3D>::value,
              "BallObservation3D must be trivially copyable");
static_assert(std::is_standard_layout<BallObservation3D>::value,
              "BallObservation3D must have standard layout");

/// Swerve chassis state feedback POD message (SI units, body FLU / world Z-up).
struct alignas(8) ChassisState {
    static constexpr const char* kSchemaName = "vbi.control.ChassisState";

    uint64_t stamp_ns{0U};
    uint64_t seq{0U};
    double x{0.0};
    double y{0.0};
    double yaw{0.0};
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
    double wheel_angles[4]{0.0, 0.0, 0.0, 0.0};
    double wheel_speeds[4]{0.0, 0.0, 0.0, 0.0};
    uint32_t fault_flags{0U};
    uint8_t estop_active{0U};
    uint8_t reserved0[3]{};
    double battery_v{0.0};
};

static_assert(sizeof(ChassisState) == 144U, "ChassisState must be 144 bytes");
static_assert(alignof(ChassisState) == 8U, "ChassisState must be 8-byte aligned");
static_assert(offsetof(ChassisState, wheel_angles) == 64U, "Unexpected wheel_angles offset");
static_assert(offsetof(ChassisState, wheel_speeds) == 96U, "Unexpected wheel_speeds offset");
static_assert(offsetof(ChassisState, fault_flags) == 128U, "Unexpected fault_flags offset");
static_assert(offsetof(ChassisState, estop_active) == 132U, "Unexpected estop_active offset");
static_assert(offsetof(ChassisState, battery_v) == 136U, "Unexpected battery_v offset");
static_assert(std::is_trivially_copyable<ChassisState>::value,
              "ChassisState must be trivially copyable");
static_assert(std::is_standard_layout<ChassisState>::value,
              "ChassisState must have standard layout");

enum class ControlMode : uint8_t {
    kEstop = 0U,
    kClassic = 1U,
    kRlResidual = 2U,
    kDirectVel = 3U,
};

/// Robot chassis + strike arm command POD message.
struct alignas(8) ControlCommand {
    static constexpr const char* kSchemaName = "vbi.control.ControlCommand";

    uint64_t stamp_ns{0U};
    uint64_t seq{0U};
    ControlMode mode{ControlMode::kEstop};
    uint8_t strike_trigger{0U};
    uint8_t reserved0[6]{};
    double vx{0.0};
    double vy{0.0};
    double wz{0.0};
    double residual_vx{0.0};
    double residual_vy{0.0};
    double residual_wz{0.0};
    double arm_pitch_rad{0.0};
    double arm_yaw_rad{0.0};
};

static_assert(sizeof(ControlCommand) == 88U, "ControlCommand must be 88 bytes");
static_assert(alignof(ControlCommand) == 8U, "ControlCommand must be 8-byte aligned");
static_assert(offsetof(ControlCommand, mode) == 16U, "Unexpected mode offset");
static_assert(offsetof(ControlCommand, strike_trigger) == 17U, "Unexpected strike_trigger offset");
static_assert(offsetof(ControlCommand, vx) == 24U, "Unexpected vx offset");
static_assert(offsetof(ControlCommand, arm_yaw_rad) == 80U, "Unexpected arm_yaw_rad offset");
static_assert(std::is_trivially_copyable<ControlCommand>::value,
              "ControlCommand must be trivially copyable");
static_assert(std::is_standard_layout<ControlCommand>::value,
              "ControlCommand must have standard layout");

/// Host and process health telemetry POD message.
/// Unavailable fields carry explicit negative or max sentinel values (never fake 0).
struct alignas(8) SystemStats {
    static constexpr const char* kSchemaName = "vbi.control.SystemStats";

    uint64_t stamp_ns{0U};
    int32_t pid{kNoPid};
    int32_t thermal_mc{kUnavailableThermalMc};
    double cpu_total_pct{kUnavailablePct};
    double cpu_proc_pct{kUnavailablePct};
    double gpu_util_pct{kUnavailablePct};
    uint64_t mem_used_bytes{kUnavailableBytes};
    uint64_t mem_total_bytes{kUnavailableBytes};
    uint64_t proc_rss_bytes{kUnavailableBytes};
};

static_assert(sizeof(SystemStats) == 64U, "SystemStats must be 64 bytes");
static_assert(alignof(SystemStats) == 8U, "SystemStats must be 8-byte aligned");
static_assert(offsetof(SystemStats, pid) == 8U, "Unexpected pid offset");
static_assert(offsetof(SystemStats, thermal_mc) == 12U, "Unexpected thermal_mc offset");
static_assert(offsetof(SystemStats, cpu_total_pct) == 16U, "Unexpected cpu_total_pct offset");
static_assert(offsetof(SystemStats, mem_used_bytes) == 40U, "Unexpected mem_used_bytes offset");
static_assert(offsetof(SystemStats, proc_rss_bytes) == 56U, "Unexpected proc_rss_bytes offset");
static_assert(std::is_trivially_copyable<SystemStats>::value,
              "SystemStats must be trivially copyable");
static_assert(std::is_standard_layout<SystemStats>::value, "SystemStats must have standard layout");

/// Configurable kinematic and watchdog safety bounds shared by RL sim and real robot control.
struct SafetyLimits {
    double max_vx{2.0};
    double max_vy{2.0};
    double max_wz{3.0};
    double max_accel_xy{4.0};
    double max_accel_x{0.0};
    double max_accel_y{0.0};
    double max_accel_wz{8.0};
    double max_residual_ratio{0.05};
    uint64_t command_timeout_ns{200000000ULL};
    uint64_t residual_timeout_ns{0ULL};
    uint64_t state_timeout_ns{200000000ULL};
    bool estop_required{true};
    bool residual_is_normalized{false};
    bool reject_out_of_range_residual{false};
    double min_arm_pitch_rad{-0.6};
    double max_arm_pitch_rad{1.2};
    double min_arm_yaw_rad{-1.57};
    double max_arm_yaw_rad{1.57};
    double max_arm_pitch_rate_rad_s{6.0};
    double max_arm_yaw_rate_rad_s{6.0};
    uint64_t strike_min_interval_ns{250000000ULL};
    uint64_t max_future_skew_ns{10000000ULL};
};

enum class SafetyReason : uint8_t {
    kOk = 0U,
    kEstopActive = 1U,
    kFaultLatched = 2U,
    kInvalidInput = 3U,
    kWatchdogTimeout = 4U,
    kFallbackToClassic = 5U,
    kClamped = 6U,
    kStateTimeout = 7U,
};

constexpr const char* safety_reason_str(SafetyReason reason) noexcept {
    switch (reason) {
    case SafetyReason::kOk:
        return "ok";
    case SafetyReason::kEstopActive:
        return "estop_active";
    case SafetyReason::kFaultLatched:
        return "fault_latched";
    case SafetyReason::kInvalidInput:
        return "invalid_input";
    case SafetyReason::kWatchdogTimeout:
        return "watchdog_timeout";
    case SafetyReason::kFallbackToClassic:
        return "fallback_to_classic";
    case SafetyReason::kClamped:
        return "clamped";
    case SafetyReason::kStateTimeout:
        return "state_timeout";
    }
    return "unknown";
}

struct SafetyOutcome {
    ControlCommand command{};
    bool clamped{false};
    bool timed_out{false};
    bool estopped{false};
    bool faulted{false};
    SafetyReason reason{SafetyReason::kOk};
};

/// Pure, deterministic velocity/residual/watchdog/accel/arm safety gate.
class SafetyGate {
  public:
    static constexpr uint64_t kDefaultMaxFutureSkewNs = 10000000ULL;

    SafetyGate() noexcept = default;
    explicit SafetyGate(const SafetyLimits& limits) noexcept;

    [[nodiscard]] static bool is_fresh(
        uint64_t stamp_ns, uint64_t now_ns, uint64_t timeout_ns,
        uint64_t max_future_skew_ns = kDefaultMaxFutureSkewNs) noexcept;

    [[nodiscard]] const SafetyLimits& limits() const noexcept { return limits_; }
    void set_limits(const SafetyLimits& limits) noexcept { limits_ = limits; }

    [[nodiscard]] bool is_fault_latched() const noexcept { return latched_fault_; }
    void reset() noexcept;

    [[nodiscard]] SafetyOutcome step(const ControlCommand& cmd, const ChassisState& state,
                                     uint64_t now_ns,
                                     const ControlCommand* classic_fallback = nullptr) noexcept;

  private:
    SafetyLimits limits_{};
    bool has_prev_{false};
    uint64_t prev_ns_{0U};
    double prev_vx_{0.0};
    double prev_vy_{0.0};
    double prev_wz_{0.0};
    double prev_arm_pitch_rad_{0.0};
    double prev_arm_yaw_rad_{0.0};
    bool has_strike_{false};
    uint64_t last_strike_ns_{0U};
    bool latched_fault_{false};
};

} // namespace vbi::control

#include "vbi/control_bus.hpp"
