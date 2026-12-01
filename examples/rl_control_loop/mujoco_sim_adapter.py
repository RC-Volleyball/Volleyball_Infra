#!/usr/bin/env python3
"""MuJoCo-backed RL plant connected to VBI native iceoryx2 ControlBus + Perfetto TraceLogger."""

from __future__ import annotations

import argparse
import math
import signal
import sys
from pathlib import Path

_PYTHON_DIR = str(Path(__file__).resolve().parents[2] / "python")
if _PYTHON_DIR not in sys.path:
    sys.path.insert(0, _PYTHON_DIR)

from vbi.adapters import SimControlAdapter  # noqa: E402
from vbi.control import BallObservation3D, ChassisState, ControlCommand, SafetyLimits  # noqa: E402
from vbi.ipc import ControlBus  # noqa: E402
from vbi.meta import now_boottime_ns  # noqa: E402
from vbi.trace import TraceLogger  # noqa: E402

_MJCF_XML = """
<mujoco model="vbi_swerve_volleyball">
  <option timestep="0.005" gravity="0 0 -9.81" integrator="RK4"/>
  <worldbody>
    <geom name="court" type="plane" size="12 12 0.1" solref="0.012 0.15"/>
    <body name="chassis" pos="0 0 0.1">
      <joint name="chassis_x" type="slide" axis="1 0 0" damping="1.0"/>
      <joint name="chassis_y" type="slide" axis="0 1 0" damping="1.0"/>
      <joint name="chassis_yaw" type="hinge" axis="0 0 1" damping="0.5"/>
      <geom type="box" size="0.28 0.28 0.08" mass="18.0"/>
    </body>
    <body name="volleyball" pos="2.0 0.5 2.4">
      <freejoint name="ball_free"/>
      <geom type="sphere" size="0.105" mass="0.27" solref="0.01 0.1"/>
    </body>
  </worldbody>
</mujoco>
"""


class MujocoVolleyballPlant:
    """Minimal MuJoCo rigid-body ball + planar chassis simulation plant."""

    def __init__(self, rate_hz: float) -> None:
        import mujoco

        self._mj = mujoco
        self.model = mujoco.MjModel.from_xml_string(_MJCF_XML)
        self.data = mujoco.MjData(self.model)
        self._dt = 1.0 / max(1.0, rate_hz)
        self._substeps = max(1, round(self._dt / float(self.model.opt.timestep)))
        # Initial toss towards robot
        self.data.qvel[3] = -0.6
        self.data.qvel[4] = -0.2
        self.data.qvel[5] = 0.8
        self._seq = 0

    def step(self, cmd: ControlCommand, now_ns: int) -> tuple[BallObservation3D, ChassisState]:
        yaw = float(self.data.qpos[2])
        c, s = math.cos(yaw), math.sin(yaw)
        self.data.qvel[0] = c * cmd.vx - s * cmd.vy
        self.data.qvel[1] = s * cmd.vx + c * cmd.vy
        self.data.qvel[2] = cmd.wz

        for _ in range(self._substeps):
            self._mj.mj_step(self.model, self.data)
        self._seq += 1

        # Re-toss ball if nearly resting on ground
        if float(self.data.qpos[5]) < 0.18 and abs(float(self.data.qvel[5])) < 0.35:
            self.data.qpos[3] = 2.0
            self.data.qpos[4] = 0.4
            self.data.qpos[5] = 2.3
            self.data.qvel[3:6] = [-0.5, -0.15, 0.5]

        ball = BallObservation3D(
            stamp_ns=now_ns,
            frame_idx=self._seq,
            valid=True,
            fallback=False,
            pos=(float(self.data.qpos[3]), float(self.data.qpos[4]), float(self.data.qpos[5])),
            cov=(0.002, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.004),
            vel_hint=(float(self.data.qvel[3]), float(self.data.qvel[4]), float(self.data.qvel[5])),
            confidence=0.98,
        )
        state = ChassisState(
            stamp_ns=now_ns,
            seq=self._seq,
            x=float(self.data.qpos[0]),
            y=float(self.data.qpos[1]),
            yaw=float(self.data.qpos[2]),
            vx=cmd.vx,
            vy=cmd.vy,
            wz=cmd.wz,
            wheel_angles=(0.0, 0.0, 0.0, 0.0),
            wheel_speeds=(cmd.vx, cmd.vx, cmd.vx, cmd.vx),
            fault_flags=0,
            estop_active=False,
            battery_v=24.4,
        )
        return ball, state


def main() -> int:
    parser = argparse.ArgumentParser(description="MuJoCo SIL plant bridged to VBI ControlBus")
    parser.add_argument("--root-path", default="")
    parser.add_argument("--prefix", default="")
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--rate-hz", type=float, default=100.0)
    parser.add_argument("--trace-out", default="")
    parser.add_argument("--perfetto", action="store_true")
    args = parser.parse_args()

    stop = False

    def _on_sig(_signum: int, _frame: object) -> None:
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    plant = MujocoVolleyballPlant(args.rate_hz)
    period_ms = max(1, round(1000.0 / max(1.0, args.rate_hz)))
    trace_logger = TraceLogger(args.trace_out, process_name="mujoco_sim_adapter") if args.trace_out else None

    with ControlBus(
        root_path=args.root_path,
        topic_prefix=args.prefix,
        node_name="vbi_mujoco_sim_plant",
        source_name="vbi_mujoco_sim_plant",
        enable_perfetto=args.perfetto,
    ) as bus:
        adapter = SimControlAdapter(
            plant.step,
            mode="sil",
            limits=SafetyLimits(),
            bus=bus,
            trace_logger=trace_logger,
        )
        last = None
        while not stop and adapter.step_count < args.steps:
            last = adapter.step(now_ns=now_boottime_ns())
            if not bus.wait_ms(period_ms):
                break

    if trace_logger is not None:
        trace_logger.flush()

    if last is not None:
        s = last.chassis_state
        print(
            f"mujoco_sim_adapter finished: steps={adapter.step_count} "
            f"chassis=({s.x:.3f}, {s.y:.3f}, {s.yaw:.3f}) "
            f"ball=({last.ball_obs.pos[0]:.3f}, {last.ball_obs.pos[1]:.3f}, {last.ball_obs.pos[2]:.3f})"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
