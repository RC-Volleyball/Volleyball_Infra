"""Unit and SIL tests for SimControlAdapter and RealChassisAdapter."""

from __future__ import annotations

import math
import sys
import tempfile
import unittest
from collections.abc import Callable
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[2]
_PYTHON_DIR = str(_REPO_ROOT / "python")
if _PYTHON_DIR not in sys.path:
    sys.path.insert(0, _PYTHON_DIR)

from vbi.adapters import RealChassisAdapter, RealChassisConfig, SimControlAdapter  # noqa: E402
from vbi.control import (  # noqa: E402
    BallObservation3D,
    ChassisState,
    ControlCommand,
    ControlMode,
    SafetyLimits,
    SafetyReason,
)
from vbi.ipc import ControlBus  # noqa: E402
from vbi.meta import now_boottime_ns, now_realtime_ns  # noqa: E402


def _make_kinematic_plant() -> Callable[[ControlCommand, int], tuple[BallObservation3D, ChassisState]]:
    state_xyyaw = [0.0, 0.0, 0.0]
    dt = 0.01

    def _step(cmd: ControlCommand, now_ns: int) -> tuple[BallObservation3D, ChassisState]:
        yaw = state_xyyaw[2]
        c, s = math.cos(yaw), math.sin(yaw)
        state_xyyaw[0] += (c * cmd.vx - s * cmd.vy) * dt
        state_xyyaw[1] += (s * cmd.vx + c * cmd.vy) * dt
        state_xyyaw[2] += cmd.wz * dt
        ball = BallObservation3D(
            stamp_ns=now_ns,
            frame_idx=cmd.seq,
            valid=True,
            pos=(2.0, 0.5, 1.5),
            confidence=0.99,
        )
        st = ChassisState(
            stamp_ns=now_ns,
            seq=cmd.seq,
            x=state_xyyaw[0],
            y=state_xyyaw[1],
            yaw=state_xyyaw[2],
            vx=cmd.vx,
            vy=cmd.vy,
            wz=cmd.wz,
            battery_v=24.2,
        )
        return ball, st

    return _step


class AdapterTests(unittest.TestCase):
    def test_sim_adapter_lockstep_is_deterministic(self) -> None:
        a1 = SimControlAdapter(_make_kinematic_plant(), mode="lockstep", limits=SafetyLimits())
        a2 = SimControlAdapter(_make_kinematic_plant(), mode="lockstep", limits=SafetyLimits())

        res1 = []
        res2 = []
        base_ns = 10_000_000_000
        for step in range(25):
            now_ns = base_ns + step * 10_000_000
            cmd = ControlCommand(
                stamp_ns=now_ns,
                seq=step + 1,
                mode=ControlMode.RL_RESIDUAL,
                vx=0.9,
                vy=-0.2,
                wz=0.1,
                residual_vx=0.05,
                arm_pitch_rad=0.25,
            )
            res1.append(a1.step(cmd, now_ns=now_ns).chassis_state.pack())
            res2.append(a2.step(cmd, now_ns=now_ns).chassis_state.pack())

        self.assertEqual(res1, res2)

    def test_sim_adapter_sil_publishes_to_control_bus(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vbi_sim_sil_") as tmpdir:
            with (
                ControlBus(root_path=tmpdir, node_name="sim_plant") as plant_bus,
                ControlBus(root_path=tmpdir, node_name="observer") as obs_bus,
            ):
                ball_sub = obs_bus.open_ball_obs_sub()
                state_sub = obs_bus.open_chassis_state_sub()
                cmd_pub = obs_bus.open_cmd_pub()

                adapter = SimControlAdapter(
                    _make_kinematic_plant(),
                    mode="sil",
                    limits=SafetyLimits(),
                    bus=plant_bus,
                )

                t0 = now_boottime_ns()
                cmd_pub.publish(
                    ControlCommand(stamp_ns=t0, seq=1, mode=ControlMode.CLASSIC, vx=0.5),
                    sensor_ts_ns=t0,
                    trace_id=9001,
                )
                r0 = adapter.step(now_ns=t0)
                self.assertEqual(r0.safety.reason, SafetyReason.OK)

                balls = ball_sub.drain()
                states = state_sub.drain()
                self.assertEqual(len(balls), 1)
                self.assertEqual(len(states), 1)
                self.assertEqual(balls[0][1].pos, (2.0, 0.5, 1.5))

    def test_real_chassis_adapter_g0_gate_and_triple_watchdog(self) -> None:
        with self.assertRaises(ValueError):
            RealChassisAdapter(RealChassisConfig())

        limits = SafetyLimits(
            max_vx=2.0,
            max_vy=2.0,
            max_wz=3.0,
            max_accel_xy=10.0,
            max_accel_wz=20.0,
            max_residual_ratio=0.05,
            command_timeout_ns=100_000_000,
            state_timeout_ns=100_000_000,
            residual_is_normalized=True,
        )
        adapter = RealChassisAdapter(RealChassisConfig(limits=limits, estop_heartbeat_timeout_ns=150_000_000))

        t0 = 1_700_000_000_000_000_000
        ros_chassis = {
            "header": {"stamp": {"sec": t0 // 1_000_000_000, "nanosec": t0 % 1_000_000_000}},
            "linear_x": 0.4,
            "linear_y": 0.0,
            "angular_z": 0.0,
            "all_motors_online": True,
            "all_motors_healthy": True,
            "command_timed_out": False,
            "estop_active": False,
            "safety_stop": False,
            "fl_wheel": {"steer_angle": 0.1, "drive_velocity": 0.4},
            "fr_wheel": {"steer_angle": 0.1, "drive_velocity": 0.4},
            "rl_wheel": {"steer_angle": 0.1, "drive_velocity": 0.4},
            "rr_wheel": {"steer_angle": 0.1, "drive_velocity": 0.4},
        }

        # 1) Missing estop heartbeat -> ESTOP
        cmd = ControlCommand(stamp_ns=t0, seq=1, mode=ControlMode.RL_RESIDUAL, vx=0.5, residual_vx=0.5)
        out_no_hb = adapter.step(cmd, ros_chassis, now_ns=t0)
        self.assertFalse(out_no_hb.estop_heartbeat_fresh)
        self.assertEqual(out_no_hb.safety.reason, SafetyReason.ESTOP_ACTIVE)
        self.assertEqual(out_no_hb.cmd_vel_xyz, (0.0, 0.0, 0.0))

        # 2) Fresh estop heartbeat=false shortly after estop -> slew-rate clamped on recovery, then full OK
        t_ramp = t0 + 10_000_000
        adapter.update_estop_heartbeat(active=False, now_ns=t_ramp)
        cmd.stamp_ns = t_ramp
        ros_chassis["header"] = {
            "stamp": {
                "sec": t_ramp // 1_000_000_000,
                "nanosec": t_ramp % 1_000_000_000,
            }
        }
        out_ramp = adapter.step(cmd, ros_chassis, now_ns=t_ramp)
        self.assertTrue(out_ramp.estop_heartbeat_fresh)
        self.assertEqual(out_ramp.safety.reason, SafetyReason.CLAMPED)
        self.assertAlmostEqual(out_ramp.cmd_vel_xyz[0], 0.1)

        t1 = t0 + 80_000_000
        adapter.update_estop_heartbeat(active=False, now_ns=t1)
        cmd.stamp_ns = t1
        ros_chassis["header"] = {
            "stamp": {
                "sec": t1 // 1_000_000_000,
                "nanosec": t1 % 1_000_000_000,
            }
        }
        out_ok = adapter.step(cmd, ros_chassis, now_ns=t1)
        self.assertTrue(out_ok.estop_heartbeat_fresh)
        self.assertEqual(out_ok.safety.reason, SafetyReason.OK)
        self.assertAlmostEqual(out_ok.cmd_vel_xyz[0], 0.55)
        self.assertAlmostEqual(out_ok.normalized_residual_xyz[0], 0.5)

        # 3) Stale chassis state -> STATE_TIMEOUT
        t_stale = t1 + 250_000_000
        adapter.update_estop_heartbeat(active=False, now_ns=t_stale)
        cmd.stamp_ns = t_stale
        out_stale = adapter.step(cmd, ros_chassis, now_ns=t_stale)
        self.assertEqual(out_stale.safety.reason, SafetyReason.STATE_TIMEOUT)
        self.assertEqual(out_stale.cmd_vel_xyz, (0.0, 0.0, 0.0))

        # 4) Motor fault -> FAULT_LATCHED even after recovery until reset()
        ros_chassis["header"] = {"stamp": {"sec": t_stale // 1_000_000_000, "nanosec": t_stale % 1_000_000_000}}
        ros_chassis["all_motors_healthy"] = False
        out_fault = adapter.step(cmd, ros_chassis, now_ns=t_stale)
        self.assertEqual(out_fault.safety.reason, SafetyReason.FAULT_LATCHED)
        self.assertTrue(adapter.gate.is_fault_latched())

        ros_chassis["all_motors_healthy"] = True
        out_still = adapter.step(cmd, ros_chassis, now_ns=t_stale)
        self.assertEqual(out_still.safety.reason, SafetyReason.FAULT_LATCHED)

    def test_real_chassis_adapter_auto_realtime_to_boottime_stamp(self) -> None:
        limits = SafetyLimits(
            max_vx=2.0,
            max_vy=2.0,
            max_wz=3.0,
            max_accel_xy=20.0,
            max_accel_wz=30.0,
            max_residual_ratio=0.05,
            command_timeout_ns=150_000_000,
            state_timeout_ns=150_000_000,
            residual_is_normalized=True,
        )
        adapter = RealChassisAdapter(
            RealChassisConfig(limits=limits, estop_heartbeat_timeout_ns=150_000_000)
        )
        now_bt = now_boottime_ns()
        now_rt = now_realtime_ns()
        adapter.update_estop_heartbeat(active=False, now_ns=now_bt)
        ros_chassis = {
            "header": {
                "stamp": {"sec": now_rt // 1_000_000_000, "nanosec": now_rt % 1_000_000_000}
            },
            "linear_x": 0.4,
            "all_motors_online": True,
            "all_motors_healthy": True,
            "command_timed_out": False,
            "estop_active": False,
            "safety_stop": False,
        }
        cmd = ControlCommand(
            stamp_ns=now_bt, seq=1, mode=ControlMode.RL_RESIDUAL, vx=0.5, residual_vx=0.5
        )
        out_ok = adapter.step(cmd, ros_chassis, now_ns=now_bt)
        self.assertEqual(out_ok.safety.reason, SafetyReason.OK)
        self.assertAlmostEqual(out_ok.cmd_vel_xyz[0], 0.55)

        stale_rt = now_rt - 300_000_000
        ros_chassis["header"] = {
            "stamp": {"sec": stale_rt // 1_000_000_000, "nanosec": stale_rt % 1_000_000_000}
        }
        out_stale = adapter.step(cmd, ros_chassis, now_ns=now_bt)
        self.assertEqual(out_stale.safety.reason, SafetyReason.STATE_TIMEOUT)
        self.assertEqual(out_stale.cmd_vel_xyz, (0.0, 0.0, 0.0))

    def test_step_split_watchdogs_and_sim_wheel_reorder(self) -> None:
        # 1) SimControlAdapter wheel_reorder maps FR,FL,RL,RR -> FL,FR,RL,RR
        def unordered_plant(
            cmd: ControlCommand, now_ns: int
        ) -> tuple[BallObservation3D, ChassisState]:
            ball = BallObservation3D(stamp_ns=now_ns, frame_idx=1, valid=True)
            state = ChassisState(
                stamp_ns=now_ns,
                seq=1,
                wheel_angles=(10.0, 20.0, 30.0, 40.0),
                wheel_speeds=(1.0, 2.0, 3.0, 4.0),
            )
            return ball, state

        sim = SimControlAdapter(unordered_plant, mode="lockstep", wheel_reorder=(1, 0, 2, 3))
        res = sim.step(ControlCommand(stamp_ns=1_000_000_000, seq=1, mode=ControlMode.CLASSIC), now_ns=1_000_000_000)
        self.assertEqual(res.chassis_state.wheel_angles, (20.0, 10.0, 30.0, 40.0))
        self.assertEqual(res.chassis_state.wheel_speeds, (2.0, 1.0, 3.0, 4.0))

        # 2) RealChassisAdapter.step_split with axis-wise limits & 4 watchdogs
        limits = SafetyLimits(
            max_vx=2.0,
            max_vy=1.0,
            max_wz=3.0,
            max_accel_xy=0.0,
            max_accel_x=50.0,
            max_accel_y=50.0,
            max_accel_wz=50.0,
            max_residual_ratio=0.05,
            command_timeout_ns=200_000_000,
            residual_timeout_ns=100_000_000,
            state_timeout_ns=200_000_000,
            residual_is_normalized=True,
            reject_out_of_range_residual=True,
        )
        adapter = RealChassisAdapter(
            RealChassisConfig(limits=limits, estop_heartbeat_timeout_ns=200_000_000)
        )
        bt = now_boottime_ns()
        rt = now_realtime_ns()
        adapter.update_estop_heartbeat(active=False, now_ns=bt)
        ros_chassis = {
            "header": {"stamp": {"sec": rt // 1_000_000_000, "nanosec": rt % 1_000_000_000}},
            "all_motors_online": True,
            "all_motors_healthy": True,
        }
        out_rl = adapter.step_split((0.4, 0.0, 0.0), bt, (0.5, 0.0, 0.0), bt, ros_chassis, now_ns=bt, seq=1)
        self.assertEqual(out_rl.safety.reason, SafetyReason.OK)
        self.assertAlmostEqual(out_rl.cmd_vel_xyz[0], 0.45)

        # Residual stale -> fallback to classic
        bt2 = bt + 20_000_000
        out_fb = adapter.step_split(
            (0.4, 0.0, 0.0), bt2, (0.5, 0.0, 0.0), bt - 150_000_000, ros_chassis, now_ns=bt2, seq=2
        )
        self.assertEqual(out_fb.safety.reason, SafetyReason.FALLBACK_TO_CLASSIC)
        self.assertAlmostEqual(out_fb.cmd_vel_xyz[0], 0.4)

        # Classic stale -> zero stop even with fresh residual
        bt3 = bt2 + 20_000_000
        out_zero = adapter.step_split(
            (0.4, 0.0, 0.0), bt3 - 300_000_000, (0.5, 0.0, 0.0), bt3, ros_chassis, now_ns=bt3, seq=3
        )
        self.assertEqual(out_zero.safety.reason, SafetyReason.WATCHDOG_TIMEOUT)
        self.assertEqual(out_zero.cmd_vel_xyz, (0.0, 0.0, 0.0))

    def test_sim_adapter_sil_stamps_virtual_sim_ns_on_shm(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vbi_sim_vclock_") as tmpdir:
            with (
                ControlBus(root_path=tmpdir, node_name="sim_plant") as plant_bus,
                ControlBus(root_path=tmpdir, node_name="observer") as obs_bus,
            ):
                ball_sub = obs_bus.open_ball_obs_sub()
                state_sub = obs_bus.open_chassis_state_sub()
                adapter = SimControlAdapter(
                    _make_kinematic_plant(),
                    mode="sil",
                    limits=SafetyLimits(),
                    bus=plant_bus,
                )
                sim_ns = 1_020_000_000
                cmd = ControlCommand(stamp_ns=sim_ns, seq=1, mode=ControlMode.CLASSIC, vx=0.5)
                res = adapter.step(cmd, now_ns=sim_ns)
                self.assertEqual(res.safety.reason, SafetyReason.OK)

                balls = ball_sub.drain()
                states = state_sub.drain()
                self.assertEqual(len(balls), 1)
                self.assertEqual(len(states), 1)
                self.assertEqual(balls[0][0].sensor_ts_ns, sim_ns)
                self.assertEqual(balls[0][0].pub_ts_ns, sim_ns)
                self.assertEqual(states[0][0].sensor_ts_ns, sim_ns)
                self.assertEqual(states[0][0].pub_ts_ns, sim_ns)

    def test_sim_adapter_rejects_wall_clock_cmd_under_virtual_sim_clock(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vbi_sim_mix_") as tmpdir:
            with ControlBus(root_path=tmpdir, node_name="sim_plant") as plant_bus:
                adapter = SimControlAdapter(
                    _make_kinematic_plant(),
                    mode="sil",
                    limits=SafetyLimits(),
                    bus=plant_bus,
                )
                sim_ns = 1_020_000_000
                wall_cmd = ControlCommand(
                    stamp_ns=now_boottime_ns(), seq=1, mode=ControlMode.CLASSIC, vx=1.0
                )
                res = adapter.step(wall_cmd, now_ns=sim_ns)
                self.assertEqual(res.safety.reason, SafetyReason.WATCHDOG_TIMEOUT)
                self.assertEqual(res.safety.command.mode, ControlMode.ESTOP)
                self.assertEqual(res.safety.command.vx, 0.0)

    def test_sim_adapter_fixed_step_virtual_clock(self) -> None:
        adapter = SimControlAdapter(
            _make_kinematic_plant(),
            mode="lockstep",
            limits=SafetyLimits(),
            start_ns=1_000_000_000,
            step_dt_ns=20_000_000,
        )
        r0 = adapter.step()
        r1 = adapter.step()
        self.assertEqual(r0.safety.reason, SafetyReason.OK)
        self.assertEqual(r0.chassis_state.stamp_ns, 1_000_000_000)
        self.assertEqual(r1.safety.reason, SafetyReason.OK)
        self.assertEqual(r1.chassis_state.stamp_ns, 1_020_000_000)


if __name__ == "__main__":
    unittest.main()
