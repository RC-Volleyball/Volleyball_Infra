"""Real swerve chassis adapter enforcing USB2CAN_motor G0 gates and triple watchdogs."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any, Literal

from vbi.control import (
    ChassisState,
    ControlCommand,
    ControlMode,
    SafetyGate,
    SafetyLimits,
    SafetyOutcome,
)
from vbi.meta import UNIX_EPOCH_THRESHOLD_NS, realtime_to_boottime_ns


def _ros_stamp_to_ns(stamp_obj: Any, fallback_ns: int) -> int:
    if stamp_obj is None:
        return fallback_ns
    if isinstance(stamp_obj, int):
        return stamp_obj
    if isinstance(stamp_obj, Mapping):
        sec = int(stamp_obj.get("sec", 0))
        nsec = int(stamp_obj.get("nanosec", 0))
        return max(0, sec) * 1_000_000_000 + max(0, nsec)
    sec = int(getattr(stamp_obj, "sec", 0))
    nsec = int(getattr(stamp_obj, "nanosec", 0))
    return max(0, sec) * 1_000_000_000 + max(0, nsec)


def _msg_field(obj: Any, key: str, default: Any = 0.0) -> Any:
    return obj.get(key, default) if isinstance(obj, Mapping) else getattr(obj, key, default)


def chassis_state_from_ros(msg: Any, *, now_ns: int = 0) -> ChassisState:
    """Convert motor_control_ros2/msg/ChassisState-like object/dict to POD ChassisState."""
    header = _msg_field(msg, "header", None)
    stamp = header.get("stamp", None) if isinstance(header, Mapping) else getattr(header, "stamp", None)
    stamp_ns = _ros_stamp_to_ns(stamp, now_ns)

    online = bool(_msg_field(msg, "all_motors_online", False))
    healthy = bool(_msg_field(msg, "all_motors_healthy", False))
    cmd_timed_out = bool(_msg_field(msg, "command_timed_out", False))
    estop = bool(_msg_field(msg, "estop_active", False))
    safety_stop = bool(_msg_field(msg, "safety_stop", False))

    fault_flags = 0
    if not online:
        fault_flags |= 1 << 0
    if not healthy:
        fault_flags |= 1 << 1
    if safety_stop:
        fault_flags |= 1 << 2
    if cmd_timed_out:
        fault_flags |= 1 << 3

    wheel_names = ("fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel")
    angles: list[float] = []
    speeds: list[float] = []
    for wname in wheel_names:
        w = _msg_field(msg, wname, None)
        if w is None:
            angles.append(0.0)
            speeds.append(0.0)
        elif isinstance(w, Mapping):
            angles.append(float(w.get("steer_angle", 0.0)))
            speeds.append(float(w.get("drive_velocity", 0.0)))
            if bool(w.get("steer_fault", False)) or bool(w.get("drive_fault", False)):
                fault_flags |= 1 << 4
        else:
            angles.append(float(getattr(w, "steer_angle", 0.0)))
            speeds.append(float(getattr(w, "drive_velocity", 0.0)))
            if bool(getattr(w, "steer_fault", False)) or bool(getattr(w, "drive_fault", False)):
                fault_flags |= 1 << 4

    return ChassisState(
        stamp_ns=stamp_ns,
        seq=0,
        vx=float(_msg_field(msg, "linear_x", 0.0)),
        vy=float(_msg_field(msg, "linear_y", 0.0)),
        wz=float(_msg_field(msg, "angular_z", 0.0)),
        wheel_angles=(angles[0], angles[1], angles[2], angles[3]),
        wheel_speeds=(speeds[0], speeds[1], speeds[2], speeds[3]),
        fault_flags=fault_flags,
        estop_active=estop,
        battery_v=0.0,
    )


@dataclass(slots=True)
class RealChassisConfig:
    """Real robot G0 chassis limits and watchdog configuration (fail-closed if zero)."""

    limits: SafetyLimits = field(
        default_factory=lambda: SafetyLimits(
            max_vx=0.0,
            max_vy=0.0,
            max_wz=0.0,
            max_accel_xy=0.0,
            max_accel_wz=0.0,
            max_residual_ratio=0.05,
            command_timeout_ns=150_000_000,
            state_timeout_ns=150_000_000,
            estop_required=True,
            residual_is_normalized=True,
        )
    )
    estop_heartbeat_timeout_ns: int = 200_000_000
    stamp_mode: Literal["auto", "convert", "passthrough"] = "auto"


@dataclass(slots=True)
class RealCommandOutput:
    """Arbitrated real chassis output ready for USB2CAN_motor cmd_vel_mux."""

    safety: SafetyOutcome
    cmd_vel_xyz: tuple[float, float, float]
    normalized_residual_xyz: tuple[float, float, float]
    estop_heartbeat_fresh: bool


class RealChassisAdapter:
    """Hardware-safe adapter aligned with USB2CAN_motor triple watchdog & 5% RL residual cap."""

    def __init__(self, config: RealChassisConfig) -> None:
        lim = config.limits
        # Fail-closed G0 limit gate matching USB2CAN_motor policy.
        if config.stamp_mode not in ("auto", "convert", "passthrough"):
            raise ValueError(f"Unsupported stamp_mode: {config.stamp_mode!r}")
        has_xy_accel = lim.max_accel_xy > 0.0 or (lim.max_accel_x > 0.0 and lim.max_accel_y > 0.0)
        if (
            lim.max_vx <= 0.0
            or lim.max_vy <= 0.0
            or lim.max_wz <= 0.0
            or not has_xy_accel
            or lim.max_accel_wz <= 0.0
            or lim.state_timeout_ns <= 0
            or config.estop_heartbeat_timeout_ns <= 0
        ):
            raise ValueError("G0 hardware limits and watchdogs must all be strictly positive")
        self._config = config
        self._gate = SafetyGate(lim)
        self._last_estop_hb_ns: int = 0
        self._estop_hb_active: bool = True

    @property
    def gate(self) -> SafetyGate:
        return self._gate

    def reset(self) -> None:
        self._gate.reset()

    def update_estop_heartbeat(self, *, active: bool, now_ns: int) -> None:
        """Record latest /emergency_stop message; disconnect/stale acts as ESTOP=true."""
        self._estop_hb_active = bool(active)
        self._last_estop_hb_ns = now_ns

    def step(
        self,
        cmd: ControlCommand,
        chassis_msg: Any,
        *,
        now_ns: int,
        classic_fallback: ControlCommand | None = None,
    ) -> RealCommandOutput:
        if isinstance(chassis_msg, ChassisState):
            state = chassis_msg
        else:
            state = chassis_state_from_ros(chassis_msg, now_ns=0)
            if self._config.stamp_mode == "convert" or (
                self._config.stamp_mode == "auto"
                and now_ns < UNIX_EPOCH_THRESHOLD_NS
                and state.stamp_ns >= UNIX_EPOCH_THRESHOLD_NS
            ):
                state.stamp_ns = realtime_to_boottime_ns(state.stamp_ns)
        hb_fresh = (
            self._last_estop_hb_ns > 0
            and now_ns >= self._last_estop_hb_ns
            and (now_ns - self._last_estop_hb_ns) <= self._config.estop_heartbeat_timeout_ns
        )
        if not hb_fresh or self._estop_hb_active:
            state.estop_active = True

        outcome = self._gate.step(cmd, state, now_ns, classic_fallback=classic_fallback)

        max_rvx = self._config.limits.max_residual_ratio * self._config.limits.max_vx
        max_rvy = self._config.limits.max_residual_ratio * self._config.limits.max_vy
        max_rwz = self._config.limits.max_residual_ratio * self._config.limits.max_wz
        if outcome.command.mode == ControlMode.ESTOP:
            norm_res = (0.0, 0.0, 0.0)
        else:
            norm_res = (
                outcome.command.residual_vx / max_rvx if max_rvx > 0.0 else 0.0,
                outcome.command.residual_vy / max_rvy if max_rvy > 0.0 else 0.0,
                outcome.command.residual_wz / max_rwz if max_rwz > 0.0 else 0.0,
            )

        return RealCommandOutput(
            safety=outcome,
            cmd_vel_xyz=(outcome.command.vx, outcome.command.vy, outcome.command.wz),
            normalized_residual_xyz=norm_res,
            estop_heartbeat_fresh=hb_fresh,
        )

    def step_split(
        self,
        classic_xyz: tuple[float, float, float],
        classic_stamp_ns: int,
        residual_xyz: tuple[float, float, float] | None,
        residual_stamp_ns: int,
        chassis_msg: Any,
        *,
        now_ns: int,
        seq: int = 0,
    ) -> RealCommandOutput:
        """Arbitrate separate classic and RL residual streams under the 4-watchdog contract."""
        lim = self._config.limits
        classic_cmd = ControlCommand(
            stamp_ns=classic_stamp_ns,
            seq=seq,
            mode=ControlMode.CLASSIC,
            vx=float(classic_xyz[0]),
            vy=float(classic_xyz[1]),
            wz=float(classic_xyz[2]),
        )
        classic_delta = (
            now_ns - classic_stamp_ns
            if now_ns >= classic_stamp_ns
            else classic_stamp_ns - now_ns
        )
        classic_ok = not (classic_stamp_ns == 0 and now_ns > 0) and (
            classic_delta <= lim.command_timeout_ns
        )
        if not classic_ok or residual_xyz is None:
            return self.step(classic_cmd, chassis_msg, now_ns=now_ns)
        if not all(math.isfinite(float(v)) for v in residual_xyz):
            return self.step(classic_cmd, chassis_msg, now_ns=now_ns)
        rl_cmd = ControlCommand(
            stamp_ns=residual_stamp_ns,
            seq=seq,
            mode=ControlMode.RL_RESIDUAL,
            vx=float(classic_xyz[0]),
            vy=float(classic_xyz[1]),
            wz=float(classic_xyz[2]),
            residual_vx=float(residual_xyz[0]),
            residual_vy=float(residual_xyz[1]),
            residual_wz=float(residual_xyz[2]),
        )
        return self.step(rl_cmd, chassis_msg, now_ns=now_ns, classic_fallback=classic_cmd)
