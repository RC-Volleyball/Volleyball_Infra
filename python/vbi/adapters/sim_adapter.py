"""Unified RL simulation control adapter supporting lockstep and live SIL modes."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Literal

from vbi.control import (
    TOPIC_BALL_OBS,
    TOPIC_CHASSIS_STATE,
    BallObservation3D,
    ChassisState,
    ControlCommand,
    ControlMode,
    SafetyGate,
    SafetyLimits,
    SafetyOutcome,
)
from vbi.ipc import ControlBus, PodPublisher, PodSubscriber
from vbi.meta import now_boottime_ns
from vbi.trace import TraceLogger

PlantStepFn = Callable[[ControlCommand, int], tuple[BallObservation3D, ChassisState]]


@dataclass(slots=True)
class SimStepResult:
    """Output of one SimControlAdapter.step invocation."""

    safety: SafetyOutcome
    ball_obs: BallObservation3D
    chassis_state: ChassisState
    trace_id: int


class SimControlAdapter:
    """Adapter bridging any physics step callback into SafetyGate + optional ControlBus SIL."""

    def __init__(
        self,
        plant_step_fn: PlantStepFn,
        *,
        mode: Literal["lockstep", "sil"] = "lockstep",
        limits: SafetyLimits | None = None,
        bus: ControlBus | None = None,
        trace_logger: TraceLogger | None = None,
        wheel_reorder: tuple[int, int, int, int] | None = None,
        step_dt_ns: int | None = None,
        start_ns: int = 1_000_000_000,
    ) -> None:
        if mode not in ("lockstep", "sil"):
            raise ValueError(f"Unsupported SimControlAdapter mode: {mode!r}")
        if mode == "sil" and bus is None:
            raise ValueError("SIL mode requires an active vbi.ipc.ControlBus instance")
        if wheel_reorder is not None and (
            len(wheel_reorder) != 4 or set(wheel_reorder) != {0, 1, 2, 3}
        ):
            raise ValueError(f"wheel_reorder must be a 4-element permutation: {wheel_reorder!r}")
        if step_dt_ns is not None and step_dt_ns < 0:
            raise ValueError(f"step_dt_ns must be non-negative, got {step_dt_ns}")

        self._plant_step_fn = plant_step_fn
        self._mode = mode
        self._gate = SafetyGate(limits if limits is not None else SafetyLimits())
        self._bus = bus
        self._trace_logger = trace_logger
        self._wheel_reorder = wheel_reorder
        self._step_dt_ns = step_dt_ns
        self._start_ns = start_ns
        self._latest_state = ChassisState()
        self._latest_cmd = ControlCommand(mode=ControlMode.CLASSIC)
        self._has_cmd = False
        self._step_idx = 0

        self._ball_pub: PodPublisher[BallObservation3D] | None = None
        self._state_pub: PodPublisher[ChassisState] | None = None
        self._cmd_sub: PodSubscriber[ControlCommand] | None = None
        if self._bus is not None:
            self._ball_pub = self._bus.open_ball_obs_pub()
            self._state_pub = self._bus.open_chassis_state_pub()
            self._cmd_sub = self._bus.open_cmd_sub()

    @property
    def gate(self) -> SafetyGate:
        return self._gate

    @property
    def step_count(self) -> int:
        return self._step_idx

    def reset(self, initial_state: ChassisState | None = None) -> None:
        self._gate.reset()
        self._latest_state = initial_state if initial_state is not None else ChassisState()
        self._latest_cmd = ControlCommand(mode=ControlMode.CLASSIC)
        self._has_cmd = False
        self._step_idx = 0

    def step(
        self,
        cmd: ControlCommand | None = None,
        *,
        now_ns: int | None = None,
        classic_fallback: ControlCommand | None = None,
    ) -> SimStepResult:
        """Advance one simulation step with SafetyGate enforcement and optional SHM pub/sub."""
        if now_ns is not None:
            cur_ns = now_ns
        elif self._step_dt_ns is not None:
            cur_ns = self._start_ns + self._step_idx * self._step_dt_ns
        else:
            cur_ns = now_boottime_ns()

        if self._cmd_sub is not None and (self._mode == "sil" or cmd is None):
            for hdr, rx_cmd in self._cmd_sub.drain():
                self._latest_cmd = rx_cmd
                self._has_cmd = True
                if self._trace_logger is not None:
                    self._trace_logger.on_receive(self._cmd_sub.topic, hdr)

        if cmd is not None:
            active_cmd = cmd
        elif self._has_cmd:
            active_cmd = self._latest_cmd
        else:
            active_cmd = ControlCommand(stamp_ns=cur_ns, seq=self._step_idx + 1, mode=ControlMode.CLASSIC)

        if self._latest_state.stamp_ns == 0:
            self._latest_state.stamp_ns = cur_ns

        trace_id = (self._step_idx + 1) * 100
        if self._trace_logger is not None:
            with self._trace_logger.scope("control", "sim_adapter_step", trace_id=trace_id):
                outcome, ball, state = self._eval_and_step(active_cmd, cur_ns, classic_fallback)
        else:
            outcome, ball, state = self._eval_and_step(active_cmd, cur_ns, classic_fallback)

        self._latest_state = state
        self._step_idx += 1

        if self._ball_pub is not None:
            ball_sensor_ts = ball.stamp_ns if ball.stamp_ns != 0 else cur_ns
            seq_b = self._ball_pub.publish(
                ball, sensor_ts_ns=ball_sensor_ts, pub_ts_ns=cur_ns, trace_id=trace_id
            )
            if self._trace_logger is not None:
                self._trace_logger.on_publish(
                    TOPIC_BALL_OBS,
                    trace_id=trace_id,
                    seq=seq_b,
                    sensor_ts_ns=ball_sensor_ts,
                    pub_ts_ns=cur_ns,
                )
        if self._state_pub is not None:
            state_sensor_ts = state.stamp_ns if state.stamp_ns != 0 else cur_ns
            seq_s = self._state_pub.publish(
                state, sensor_ts_ns=state_sensor_ts, pub_ts_ns=cur_ns, trace_id=trace_id
            )
            if self._trace_logger is not None:
                self._trace_logger.on_publish(
                    TOPIC_CHASSIS_STATE,
                    trace_id=trace_id,
                    seq=seq_s,
                    sensor_ts_ns=state_sensor_ts,
                    pub_ts_ns=cur_ns,
                )

        return SimStepResult(safety=outcome, ball_obs=ball, chassis_state=state, trace_id=trace_id)

    def _eval_and_step(
        self,
        cmd: ControlCommand,
        cur_ns: int,
        classic_fallback: ControlCommand | None,
    ) -> tuple[SafetyOutcome, BallObservation3D, ChassisState]:
        outcome = self._gate.step(cmd, self._latest_state, cur_ns, classic_fallback=classic_fallback)
        ball, state = self._plant_step_fn(outcome.command, cur_ns)
        if state.stamp_ns == 0:
            state.stamp_ns = cur_ns
        if self._wheel_reorder is not None:
            i0, i1, i2, i3 = self._wheel_reorder
            wa = state.wheel_angles
            ws = state.wheel_speeds
            state.wheel_angles = (wa[i0], wa[i1], wa[i2], wa[i3])
            state.wheel_speeds = (ws[i0], ws[i1], ws[i2], ws[i3])
        return outcome, ball, state
