"""POD wire codecs and SafetyGate matching C++ libs/vbi_control/include/vbi/control.hpp."""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import TypeAlias

BufferLike: TypeAlias = bytes | bytearray | memoryview
WritableBuffer: TypeAlias = bytearray | memoryview

TOPIC_BALL_OBS: str = "/control/ball_obs"
TOPIC_CHASSIS_STATE: str = "/control/chassis_state"
TOPIC_CONTROL_CMD: str = "/control/cmd"
TOPIC_SYSTEM_STATS: str = "/sys/stats"

SCHEMA_BALL_OBS: str = "vbi.control.BallObservation3D"
SCHEMA_CHASSIS_STATE: str = "vbi.control.ChassisState"
SCHEMA_CONTROL_CMD: str = "vbi.control.ControlCommand"
SCHEMA_SYSTEM_STATS: str = "vbi.control.SystemStats"

NO_PID: int = -1
UNAVAILABLE_PCT: float = -1.0
UNAVAILABLE_BYTES: int = (1 << 64) - 1
UNAVAILABLE_THERMAL_MC: int = -(1 << 31)

BALL_OBSERVATION_3D_SIZE: int = 152
CHASSIS_STATE_SIZE: int = 144
CONTROL_COMMAND_SIZE: int = 88
SYSTEM_STATS_SIZE: int = 64

BALL_OBSERVATION_3D_STRUCT: struct.Struct = struct.Struct("<QQBB6x3d9d3dd")
CHASSIS_STATE_STRUCT: struct.Struct = struct.Struct("<QQ6d4d4dIB3xd")
CONTROL_COMMAND_STRUCT: struct.Struct = struct.Struct("<QQBB6x8d")
SYSTEM_STATS_STRUCT: struct.Struct = struct.Struct("<Qii3d3Q")

assert BALL_OBSERVATION_3D_STRUCT.size == BALL_OBSERVATION_3D_SIZE
assert CHASSIS_STATE_STRUCT.size == CHASSIS_STATE_SIZE
assert CONTROL_COMMAND_STRUCT.size == CONTROL_COMMAND_SIZE
assert SYSTEM_STATS_STRUCT.size == SYSTEM_STATS_SIZE


class ControlMode(IntEnum):
    """Command arbitration mode matching vbi::control::ControlMode."""

    ESTOP = 0
    CLASSIC = 1
    RL_RESIDUAL = 2
    DIRECT_VEL = 3


class SafetyReason(IntEnum):
    """SafetyGate step outcome reason matching vbi::control::SafetyReason."""

    OK = 0
    ESTOP_ACTIVE = 1
    FAULT_LATCHED = 2
    INVALID_INPUT = 3
    WATCHDOG_TIMEOUT = 4
    FALLBACK_TO_CLASSIC = 5
    CLAMPED = 6
    STATE_TIMEOUT = 7


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass(slots=True)
class BallObservation3D:
    """3D ball observation POD wire type (152 bytes)."""

    stamp_ns: int = 0
    frame_idx: int = 0
    valid: bool = False
    fallback: bool = False
    pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
    cov: tuple[float, ...] = field(default_factory=lambda: (0.0,) * 9)
    vel_hint: tuple[float, float, float] = (0.0, 0.0, 0.0)
    confidence: float = 0.0

    def _wire_args(self) -> tuple[object, ...]:
        if len(self.pos) != 3:
            raise ValueError(f"pos must have 3 elements, got {len(self.pos)}")
        if len(self.cov) != 9:
            raise ValueError(f"cov must have 9 elements, got {len(self.cov)}")
        if len(self.vel_hint) != 3:
            raise ValueError(f"vel_hint must have 3 elements, got {len(self.vel_hint)}")
        return (
            self.stamp_ns,
            self.frame_idx,
            1 if self.valid else 0,
            1 if self.fallback else 0,
            *self.pos,
            *self.cov,
            *self.vel_hint,
            self.confidence,
        )

    def pack(self) -> bytes:
        return BALL_OBSERVATION_3D_STRUCT.pack(*self._wire_args())

    def pack_into(self, buffer: WritableBuffer, offset: int = 0) -> None:
        BALL_OBSERVATION_3D_STRUCT.pack_into(buffer, offset, *self._wire_args())

    @classmethod
    def unpack(cls, data: BufferLike, offset: int = 0) -> BallObservation3D:
        fields = BALL_OBSERVATION_3D_STRUCT.unpack_from(data, offset)
        return cls(
            stamp_ns=fields[0],
            frame_idx=fields[1],
            valid=bool(fields[2]),
            fallback=bool(fields[3]),
            pos=(fields[4], fields[5], fields[6]),
            cov=fields[7:16],
            vel_hint=(fields[16], fields[17], fields[18]),
            confidence=fields[19],
        )


@dataclass(slots=True)
class ChassisState:
    """Swerve chassis feedback POD wire type (144 bytes)."""

    stamp_ns: int = 0
    seq: int = 0
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    wheel_angles: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    wheel_speeds: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    fault_flags: int = 0
    estop_active: bool = False
    battery_v: float = 0.0

    def _wire_args(self) -> tuple[object, ...]:
        if len(self.wheel_angles) != 4:
            raise ValueError(f"wheel_angles must have 4 elements, got {len(self.wheel_angles)}")
        if len(self.wheel_speeds) != 4:
            raise ValueError(f"wheel_speeds must have 4 elements, got {len(self.wheel_speeds)}")
        return (
            self.stamp_ns,
            self.seq,
            self.x,
            self.y,
            self.yaw,
            self.vx,
            self.vy,
            self.wz,
            *self.wheel_angles,
            *self.wheel_speeds,
            self.fault_flags,
            1 if self.estop_active else 0,
            self.battery_v,
        )

    def pack(self) -> bytes:
        return CHASSIS_STATE_STRUCT.pack(*self._wire_args())

    def pack_into(self, buffer: WritableBuffer, offset: int = 0) -> None:
        CHASSIS_STATE_STRUCT.pack_into(buffer, offset, *self._wire_args())

    @classmethod
    def unpack(cls, data: BufferLike, offset: int = 0) -> ChassisState:
        fields = CHASSIS_STATE_STRUCT.unpack_from(data, offset)
        return cls(
            stamp_ns=fields[0],
            seq=fields[1],
            x=fields[2],
            y=fields[3],
            yaw=fields[4],
            vx=fields[5],
            vy=fields[6],
            wz=fields[7],
            wheel_angles=(fields[8], fields[9], fields[10], fields[11]),
            wheel_speeds=(fields[12], fields[13], fields[14], fields[15]),
            fault_flags=fields[16],
            estop_active=bool(fields[17]),
            battery_v=fields[18],
        )


@dataclass(slots=True)
class ControlCommand:
    """Chassis + arm command POD wire type (88 bytes)."""

    stamp_ns: int = 0
    seq: int = 0
    mode: ControlMode = ControlMode.ESTOP
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    residual_vx: float = 0.0
    residual_vy: float = 0.0
    residual_wz: float = 0.0
    arm_pitch_rad: float = 0.0
    arm_yaw_rad: float = 0.0
    strike_trigger: int = 0

    def _wire_args(self) -> tuple[object, ...]:
        return (
            self.stamp_ns,
            self.seq,
            int(self.mode),
            int(self.strike_trigger),
            self.vx,
            self.vy,
            self.wz,
            self.residual_vx,
            self.residual_vy,
            self.residual_wz,
            self.arm_pitch_rad,
            self.arm_yaw_rad,
        )

    def pack(self) -> bytes:
        return CONTROL_COMMAND_STRUCT.pack(*self._wire_args())

    def pack_into(self, buffer: WritableBuffer, offset: int = 0) -> None:
        CONTROL_COMMAND_STRUCT.pack_into(buffer, offset, *self._wire_args())

    @classmethod
    def unpack(cls, data: BufferLike, offset: int = 0) -> ControlCommand:
        fields = CONTROL_COMMAND_STRUCT.unpack_from(data, offset)
        return cls(
            stamp_ns=fields[0],
            seq=fields[1],
            mode=ControlMode(fields[2]),
            strike_trigger=fields[3],
            vx=fields[4],
            vy=fields[5],
            wz=fields[6],
            residual_vx=fields[7],
            residual_vy=fields[8],
            residual_wz=fields[9],
            arm_pitch_rad=fields[10],
            arm_yaw_rad=fields[11],
        )


@dataclass(slots=True)
class SystemStats:
    """Host and process telemetry POD wire type (64 bytes)."""

    stamp_ns: int = 0
    pid: int = NO_PID
    cpu_total_pct: float = UNAVAILABLE_PCT
    cpu_proc_pct: float = UNAVAILABLE_PCT
    mem_used_bytes: int = UNAVAILABLE_BYTES
    mem_total_bytes: int = UNAVAILABLE_BYTES
    proc_rss_bytes: int = UNAVAILABLE_BYTES
    gpu_util_pct: float = UNAVAILABLE_PCT
    thermal_mc: int = UNAVAILABLE_THERMAL_MC

    def _wire_args(self) -> tuple[object, ...]:
        return (
            self.stamp_ns,
            self.pid,
            self.thermal_mc,
            self.cpu_total_pct,
            self.cpu_proc_pct,
            self.gpu_util_pct,
            self.mem_used_bytes,
            self.mem_total_bytes,
            self.proc_rss_bytes,
        )

    def pack(self) -> bytes:
        return SYSTEM_STATS_STRUCT.pack(*self._wire_args())

    def pack_into(self, buffer: WritableBuffer, offset: int = 0) -> None:
        SYSTEM_STATS_STRUCT.pack_into(buffer, offset, *self._wire_args())

    @classmethod
    def unpack(cls, data: BufferLike, offset: int = 0) -> SystemStats:
        fields = SYSTEM_STATS_STRUCT.unpack_from(data, offset)
        return cls(
            stamp_ns=fields[0],
            pid=fields[1],
            thermal_mc=fields[2],
            cpu_total_pct=fields[3],
            cpu_proc_pct=fields[4],
            gpu_util_pct=fields[5],
            mem_used_bytes=fields[6],
            mem_total_bytes=fields[7],
            proc_rss_bytes=fields[8],
        )


DEFAULT_MAX_FUTURE_SKEW_NS: int = 10_000_000


@dataclass(slots=True)
class SafetyLimits:
    """SafetyGate limits matching C++ vbi::control::SafetyLimits."""

    max_vx: float = 2.0
    max_vy: float = 2.0
    max_wz: float = 3.0
    max_accel_xy: float = 4.0
    max_accel_x: float = 0.0
    max_accel_y: float = 0.0
    max_accel_wz: float = 8.0
    max_residual_ratio: float = 0.05
    command_timeout_ns: int = 200_000_000
    residual_timeout_ns: int = 0
    state_timeout_ns: int = 200_000_000
    estop_required: bool = True
    residual_is_normalized: bool = False
    reject_out_of_range_residual: bool = False
    min_arm_pitch_rad: float = -0.6
    max_arm_pitch_rad: float = 1.2
    min_arm_yaw_rad: float = -1.57
    max_arm_yaw_rad: float = 1.57
    max_arm_pitch_rate_rad_s: float = 6.0
    max_arm_yaw_rate_rad_s: float = 6.0
    strike_min_interval_ns: int = 250_000_000
    max_future_skew_ns: int = DEFAULT_MAX_FUTURE_SKEW_NS


@dataclass(slots=True)
class SafetyOutcome:
    """Result of one SafetyGate::step evaluation."""

    command: ControlCommand
    clamped: bool = False
    timed_out: bool = False
    estopped: bool = False
    faulted: bool = False
    reason: SafetyReason = SafetyReason.OK


def _is_finite_limits(limits: SafetyLimits) -> bool:
    return (
        math.isfinite(limits.max_vx)
        and limits.max_vx >= 0.0
        and math.isfinite(limits.max_vy)
        and limits.max_vy >= 0.0
        and math.isfinite(limits.max_wz)
        and limits.max_wz >= 0.0
        and math.isfinite(limits.max_accel_xy)
        and limits.max_accel_xy >= 0.0
        and math.isfinite(limits.max_accel_x)
        and limits.max_accel_x >= 0.0
        and math.isfinite(limits.max_accel_y)
        and limits.max_accel_y >= 0.0
        and math.isfinite(limits.max_accel_wz)
        and limits.max_accel_wz >= 0.0
        and math.isfinite(limits.max_residual_ratio)
        and 0.0 <= limits.max_residual_ratio <= 1.0
        and limits.command_timeout_ns > 0
        and limits.max_future_skew_ns >= 0
        and math.isfinite(limits.min_arm_pitch_rad)
        and math.isfinite(limits.max_arm_pitch_rad)
        and limits.min_arm_pitch_rad <= limits.max_arm_pitch_rad
        and math.isfinite(limits.min_arm_yaw_rad)
        and math.isfinite(limits.max_arm_yaw_rad)
        and limits.min_arm_yaw_rad <= limits.max_arm_yaw_rad
        and math.isfinite(limits.max_arm_pitch_rate_rad_s)
        and limits.max_arm_pitch_rate_rad_s >= 0.0
        and math.isfinite(limits.max_arm_yaw_rate_rad_s)
        and limits.max_arm_yaw_rate_rad_s >= 0.0
    )


def _is_finite_state(state: ChassisState) -> bool:
    scalars = (state.x, state.y, state.yaw, state.vx, state.vy, state.wz, state.battery_v)
    if not all(math.isfinite(v) for v in scalars):
        return False
    return (
        len(state.wheel_angles) == 4
        and len(state.wheel_speeds) == 4
        and all(math.isfinite(v) for v in state.wheel_angles)
        and all(math.isfinite(v) for v in state.wheel_speeds)
    )


def _is_valid_command(cmd: ControlCommand) -> bool:
    try:
        raw_mode = int(cmd.mode)
    except (TypeError, ValueError):
        return False
    if raw_mode < int(ControlMode.ESTOP) or raw_mode > int(ControlMode.DIRECT_VEL):
        return False
    return all(
        math.isfinite(v)
        for v in (
            cmd.vx,
            cmd.vy,
            cmd.wz,
            cmd.residual_vx,
            cmd.residual_vy,
            cmd.residual_wz,
            cmd.arm_pitch_rad,
            cmd.arm_yaw_rad,
        )
    )


def _is_fresh(
    stamp_ns: int,
    now_ns: int,
    timeout_ns: int,
    max_future_skew_ns: int = DEFAULT_MAX_FUTURE_SKEW_NS,
) -> bool:
    return SafetyGate.is_fresh(stamp_ns, now_ns, timeout_ns, max_future_skew_ns)


class SafetyGate:
    """Deterministic Python parity SafetyGate for RL gym/sim-to-real verification."""

    @staticmethod
    def is_fresh(
        stamp_ns: int,
        now_ns: int,
        timeout_ns: int,
        max_future_skew_ns: int = DEFAULT_MAX_FUTURE_SKEW_NS,
    ) -> bool:
        if stamp_ns == 0 and now_ns > 0:
            return False
        if now_ns >= stamp_ns:
            return (now_ns - stamp_ns) <= timeout_ns
        allowed_future = min(timeout_ns, max(0, max_future_skew_ns))
        return (stamp_ns - now_ns) <= allowed_future

    def __init__(self, limits: SafetyLimits | None = None) -> None:
        self._limits: SafetyLimits = limits if limits is not None else SafetyLimits()
        self._has_prev: bool = False
        self._prev_ns: int = 0
        self._prev_vx: float = 0.0
        self._prev_vy: float = 0.0
        self._prev_wz: float = 0.0
        self._prev_arm_pitch_rad: float = 0.0
        self._prev_arm_yaw_rad: float = 0.0
        self._has_strike: bool = False
        self._last_strike_ns: int = 0
        self._latched_fault: bool = False

    @property
    def limits(self) -> SafetyLimits:
        return self._limits

    def set_limits(self, limits: SafetyLimits) -> None:
        self._limits = limits

    def is_fault_latched(self) -> bool:
        return self._latched_fault

    def reset(self) -> None:
        self._has_prev = False
        self._prev_ns = 0
        self._prev_vx = 0.0
        self._prev_vy = 0.0
        self._prev_wz = 0.0
        self._prev_arm_pitch_rad = 0.0
        self._prev_arm_yaw_rad = 0.0
        self._has_strike = False
        self._last_strike_ns = 0
        self._latched_fault = False

    def _hard_stop(
        self,
        seq: int,
        now_ns: int,
        reason: SafetyReason,
        *,
        estopped: bool,
        faulted: bool,
        timed_out: bool,
    ) -> SafetyOutcome:
        self._prev_vx = 0.0
        self._prev_vy = 0.0
        self._prev_wz = 0.0
        self._prev_arm_pitch_rad = 0.0
        self._prev_arm_yaw_rad = 0.0
        self._prev_ns = now_ns
        self._has_prev = True
        return SafetyOutcome(
            command=ControlCommand(stamp_ns=now_ns, seq=seq, mode=ControlMode.ESTOP),
            clamped=False,
            timed_out=timed_out,
            estopped=estopped,
            faulted=faulted,
            reason=reason,
        )

    def _clamp_xy_velocity(
        self, vx: float, vy: float, clamped: bool
    ) -> tuple[float, float, bool]:
        if self._limits.max_vx <= 0.0 and vx != 0.0:
            vx = 0.0
            clamped = True
        if self._limits.max_vy <= 0.0 and vy != 0.0:
            vy = 0.0
            clamped = True
        if self._limits.max_vx > 0.0 and self._limits.max_vy > 0.0:
            norm = math.hypot(vx / self._limits.max_vx, vy / self._limits.max_vy)
            if norm > 1.0:
                vx /= norm
                vy /= norm
                clamped = True
        elif self._limits.max_vx > 0.0:
            c = _clamp(vx, -self._limits.max_vx, self._limits.max_vx)
            if c != vx:
                vx = c
                clamped = True
        elif self._limits.max_vy > 0.0:
            c = _clamp(vy, -self._limits.max_vy, self._limits.max_vy)
            if c != vy:
                vy = c
                clamped = True
        return vx, vy, clamped

    def step(
        self,
        cmd: ControlCommand,
        state: ChassisState,
        now_ns: int,
        classic_fallback: ControlCommand | None = None,
    ) -> SafetyOutcome:
        if (
            not _is_finite_limits(self._limits)
            or not _is_finite_state(state)
            or not _is_valid_command(cmd)
        ):
            return self._hard_stop(
                cmd.seq,
                now_ns,
                SafetyReason.INVALID_INPUT,
                estopped=False,
                faulted=False,
                timed_out=False,
            )

        estop_cond = (
            self._limits.estop_required and state.estop_active
        ) or cmd.mode == ControlMode.ESTOP

        if state.fault_flags != 0:
            self._latched_fault = True
        if self._latched_fault:
            return self._hard_stop(
                cmd.seq,
                now_ns,
                SafetyReason.FAULT_LATCHED,
                estopped=estop_cond,
                faulted=True,
                timed_out=False,
            )
        if estop_cond:
            return self._hard_stop(
                cmd.seq,
                now_ns,
                SafetyReason.ESTOP_ACTIVE,
                estopped=True,
                faulted=False,
                timed_out=False,
            )
        if self._has_prev and now_ns < self._prev_ns:
            return self._hard_stop(
                cmd.seq,
                now_ns,
                SafetyReason.INVALID_INPUT,
                estopped=False,
                faulted=False,
                timed_out=False,
            )

        if self._limits.state_timeout_ns > 0 and not SafetyGate.is_fresh(
            state.stamp_ns, now_ns, self._limits.state_timeout_ns, self._limits.max_future_skew_ns
        ):
            return self._hard_stop(
                cmd.seq,
                now_ns,
                SafetyReason.STATE_TIMEOUT,
                estopped=False,
                faulted=False,
                timed_out=True,
            )

        active_cmd = cmd
        used_fallback = False
        rejected_residual = False
        cmd_timeout = (
            self._limits.residual_timeout_ns
            if cmd.mode == ControlMode.RL_RESIDUAL and self._limits.residual_timeout_ns > 0
            else self._limits.command_timeout_ns
        )
        if not SafetyGate.is_fresh(
            cmd.stamp_ns, now_ns, cmd_timeout, self._limits.max_future_skew_ns
        ):
            if classic_fallback is not None:
                if not _is_valid_command(classic_fallback):
                    return self._hard_stop(
                        cmd.seq,
                        now_ns,
                        SafetyReason.INVALID_INPUT,
                        estopped=False,
                        faulted=False,
                        timed_out=True,
                    )
                if classic_fallback.mode != ControlMode.ESTOP and SafetyGate.is_fresh(
                    classic_fallback.stamp_ns,
                    now_ns,
                    self._limits.command_timeout_ns,
                    self._limits.max_future_skew_ns,
                ):
                    active_cmd = ControlCommand(
                        stamp_ns=classic_fallback.stamp_ns,
                        seq=classic_fallback.seq,
                        mode=ControlMode.CLASSIC,
                        vx=classic_fallback.vx,
                        vy=classic_fallback.vy,
                        wz=classic_fallback.wz,
                        residual_vx=0.0,
                        residual_vy=0.0,
                        residual_wz=0.0,
                        arm_pitch_rad=classic_fallback.arm_pitch_rad,
                        arm_yaw_rad=classic_fallback.arm_yaw_rad,
                        strike_trigger=classic_fallback.strike_trigger,
                    )
                    used_fallback = True
                else:
                    return self._hard_stop(
                        cmd.seq,
                        now_ns,
                        SafetyReason.WATCHDOG_TIMEOUT,
                        estopped=False,
                        faulted=False,
                        timed_out=True,
                    )
            else:
                return self._hard_stop(
                    cmd.seq,
                    now_ns,
                    SafetyReason.WATCHDOG_TIMEOUT,
                    estopped=False,
                    faulted=False,
                    timed_out=True,
                )

        clamped = False
        rvx = 0.0
        rvy = 0.0
        rwz = 0.0
        target_vx = active_cmd.vx
        target_vy = active_cmd.vy
        target_wz = active_cmd.wz
        effective_mode = active_cmd.mode

        if active_cmd.mode == ControlMode.RL_RESIDUAL:
            max_rvx = self._limits.max_residual_ratio * self._limits.max_vx
            max_rvy = self._limits.max_residual_ratio * self._limits.max_vy
            max_rwz = self._limits.max_residual_ratio * self._limits.max_wz
            if self._limits.residual_is_normalized:
                if self._limits.reject_out_of_range_residual and (
                    abs(active_cmd.residual_vx) > 1.0
                    or abs(active_cmd.residual_vy) > 1.0
                    or abs(active_cmd.residual_wz) > 1.0
                ):
                    effective_mode = ControlMode.CLASSIC
                    rejected_residual = True
                else:
                    nx = _clamp(active_cmd.residual_vx, -1.0, 1.0)
                    ny = _clamp(active_cmd.residual_vy, -1.0, 1.0)
                    nz = _clamp(active_cmd.residual_wz, -1.0, 1.0)
                    if (
                        nx != active_cmd.residual_vx
                        or ny != active_cmd.residual_vy
                        or nz != active_cmd.residual_wz
                    ):
                        clamped = True
                    rvx = nx * max_rvx
                    rvy = ny * max_rvy
                    rwz = nz * max_rwz
            else:
                rvx = _clamp(active_cmd.residual_vx, -max_rvx, max_rvx)
                rvy = _clamp(active_cmd.residual_vy, -max_rvy, max_rvy)
                rwz = _clamp(active_cmd.residual_wz, -max_rwz, max_rwz)
                if (
                    rvx != active_cmd.residual_vx
                    or rvy != active_cmd.residual_vy
                    or rwz != active_cmd.residual_wz
                ):
                    clamped = True
            target_vx += rvx
            target_vy += rvy
            target_wz += rwz

        target_vx, target_vy, clamped = self._clamp_xy_velocity(target_vx, target_vy, clamped)

        clamped_wz = _clamp(target_wz, -self._limits.max_wz, self._limits.max_wz)
        if clamped_wz != target_wz:
            target_wz = clamped_wz
            clamped = True

        target_pitch = _clamp(
            active_cmd.arm_pitch_rad,
            self._limits.min_arm_pitch_rad,
            self._limits.max_arm_pitch_rad,
        )
        target_yaw = _clamp(
            active_cmd.arm_yaw_rad,
            self._limits.min_arm_yaw_rad,
            self._limits.max_arm_yaw_rad,
        )
        if target_pitch != active_cmd.arm_pitch_rad or target_yaw != active_cmd.arm_yaw_rad:
            clamped = True

        if self._has_prev:
            dt = float(now_ns - self._prev_ns) * 1e-9 if now_ns > self._prev_ns else 0.0
            if self._limits.max_accel_x > 0.0 or self._limits.max_accel_y > 0.0:
                ax = (
                    self._limits.max_accel_x
                    if self._limits.max_accel_x > 0.0
                    else self._limits.max_accel_xy
                )
                ay = (
                    self._limits.max_accel_y
                    if self._limits.max_accel_y > 0.0
                    else self._limits.max_accel_xy
                )
                max_dx = ax * dt
                max_dy = ay * dt
                dvx = target_vx - self._prev_vx
                if abs(dvx) > max_dx:
                    target_vx = self._prev_vx + _clamp(dvx, -max_dx, max_dx)
                    clamped = True
                dvy = target_vy - self._prev_vy
                if abs(dvy) > max_dy:
                    target_vy = self._prev_vy + _clamp(dvy, -max_dy, max_dy)
                    clamped = True
            else:
                max_dxy = self._limits.max_accel_xy * dt
                dvx = target_vx - self._prev_vx
                dvy = target_vy - self._prev_vy
                dnorm = math.hypot(dvx, dvy)
                if dnorm > max_dxy and dnorm > 0.0:
                    scale = max_dxy / dnorm
                    target_vx = self._prev_vx + dvx * scale
                    target_vy = self._prev_vy + dvy * scale
                    clamped = True
            target_vx, target_vy, clamped = self._clamp_xy_velocity(target_vx, target_vy, clamped)
            max_dwz = self._limits.max_accel_wz * dt
            dwz = target_wz - self._prev_wz
            if abs(dwz) > max_dwz:
                target_wz = self._prev_wz + _clamp(dwz, -max_dwz, max_dwz)
                clamped = True

            max_dpitch = self._limits.max_arm_pitch_rate_rad_s * dt
            dpitch = target_pitch - self._prev_arm_pitch_rad
            if abs(dpitch) > max_dpitch:
                target_pitch = self._prev_arm_pitch_rad + _clamp(dpitch, -max_dpitch, max_dpitch)
                clamped = True
            max_dyaw = self._limits.max_arm_yaw_rate_rad_s * dt
            dyaw = target_yaw - self._prev_arm_yaw_rad
            if abs(dyaw) > max_dyaw:
                target_yaw = self._prev_arm_yaw_rad + _clamp(dyaw, -max_dyaw, max_dyaw)
                clamped = True

        safe_strike = 0
        if not used_fallback and active_cmd.strike_trigger != 0:
            if (
                not self._has_strike
                or self._limits.strike_min_interval_ns == 0
                or (
                    now_ns >= self._last_strike_ns
                    and (now_ns - self._last_strike_ns) >= self._limits.strike_min_interval_ns
                )
            ):
                safe_strike = active_cmd.strike_trigger
                self._has_strike = True
                self._last_strike_ns = now_ns
            else:
                clamped = True

        self._prev_vx = target_vx
        self._prev_vy = target_vy
        self._prev_wz = target_wz
        self._prev_arm_pitch_rad = target_pitch
        self._prev_arm_yaw_rad = target_yaw
        self._prev_ns = now_ns
        self._has_prev = True

        if used_fallback or rejected_residual:
            reason = SafetyReason.FALLBACK_TO_CLASSIC
        elif clamped:
            reason = SafetyReason.CLAMPED
        else:
            reason = SafetyReason.OK

        return SafetyOutcome(
            command=ControlCommand(
                stamp_ns=now_ns,
                seq=active_cmd.seq,
                mode=effective_mode,
                vx=target_vx,
                vy=target_vy,
                wz=target_wz,
                residual_vx=rvx,
                residual_vy=rvy,
                residual_wz=rwz,
                arm_pitch_rad=target_pitch,
                arm_yaw_rad=target_yaw,
                strike_trigger=safe_strike,
            ),
            clamped=clamped or rejected_residual,
            timed_out=used_fallback,
            estopped=False,
            faulted=False,
            reason=reason,
        )
