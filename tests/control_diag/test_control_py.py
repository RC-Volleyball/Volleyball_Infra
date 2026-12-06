"""Unit tests for python/vbi/control.py wire codecs and SafetyGate parity."""

from __future__ import annotations

import math
import random
import struct
import sys
import unittest
from pathlib import Path

_PYTHON_DIR = str(Path(__file__).resolve().parents[2] / "python")
if _PYTHON_DIR not in sys.path:
    sys.path.insert(0, _PYTHON_DIR)

from vbi.control import (  # noqa: E402
    BALL_OBSERVATION_3D_SIZE,
    BALL_OBSERVATION_3D_STRUCT,
    CHASSIS_STATE_SIZE,
    CHASSIS_STATE_STRUCT,
    CONTROL_COMMAND_SIZE,
    CONTROL_COMMAND_STRUCT,
    NO_PID,
    SYSTEM_STATS_SIZE,
    SYSTEM_STATS_STRUCT,
    UNAVAILABLE_BYTES,
    UNAVAILABLE_PCT,
    UNAVAILABLE_THERMAL_MC,
    BallObservation3D,
    ChassisState,
    ControlCommand,
    ControlMode,
    SafetyGate,
    SafetyLimits,
    SafetyReason,
    SystemStats,
)


class ControlWireTests(unittest.TestCase):
    def test_struct_sizes_and_offsets_match_cpp(self) -> None:
        self.assertEqual(BALL_OBSERVATION_3D_SIZE, 152)
        self.assertEqual(BALL_OBSERVATION_3D_STRUCT.size, 152)
        self.assertEqual(CHASSIS_STATE_SIZE, 144)
        self.assertEqual(CHASSIS_STATE_STRUCT.size, 144)
        self.assertEqual(CONTROL_COMMAND_SIZE, 88)
        self.assertEqual(CONTROL_COMMAND_STRUCT.size, 88)
        self.assertEqual(SYSTEM_STATS_SIZE, 64)
        self.assertEqual(SYSTEM_STATS_STRUCT.size, 64)

    def test_ball_observation_roundtrip_and_offsets(self) -> None:
        cov = tuple(float(i) * 0.1 for i in range(9))
        obs = BallObservation3D(
            stamp_ns=0x0102030405060708,
            frame_idx=42,
            valid=True,
            fallback=False,
            pos=(1.5, -2.25, 3.75),
            cov=cov,
            vel_hint=(0.5, -0.5, -4.0),
            confidence=0.875,
        )
        raw = obs.pack()
        self.assertEqual(len(raw), 152)
        self.assertEqual(struct.unpack_from("<Q", raw, 0)[0], 0x0102030405060708)
        self.assertEqual(struct.unpack_from("<Q", raw, 8)[0], 42)
        self.assertEqual(raw[16], 1)
        self.assertEqual(raw[17], 0)
        self.assertEqual(raw[18:24], b"\x00" * 6)
        self.assertEqual(struct.unpack_from("<d", raw, 24)[0], 1.5)
        self.assertEqual(struct.unpack_from("<d", raw, 144)[0], 0.875)

        decoded = BallObservation3D.unpack(raw)
        self.assertEqual(decoded, obs)

        buf = bytearray(170)
        obs.pack_into(buf, offset=8)
        self.assertEqual(BallObservation3D.unpack(buf, offset=8), obs)

    def test_chassis_state_and_command_roundtrip(self) -> None:
        state = ChassisState(
            stamp_ns=9_000_000_001,
            seq=11,
            x=1.2,
            y=-0.3,
            yaw=0.4,
            vx=0.5,
            vy=-0.1,
            wz=0.2,
            wheel_angles=(0.1, 0.2, 0.3, 0.4),
            wheel_speeds=(1.1, 1.2, 1.3, 1.4),
            fault_flags=0x02,
            estop_active=True,
            battery_v=24.3,
        )
        raw_s = state.pack()
        self.assertEqual(len(raw_s), 144)
        self.assertEqual(struct.unpack_from("<I", raw_s, 128)[0], 0x02)
        self.assertEqual(raw_s[132], 1)
        self.assertEqual(struct.unpack_from("<d", raw_s, 136)[0], 24.3)
        self.assertEqual(ChassisState.unpack(raw_s), state)

        cmd = ControlCommand(
            stamp_ns=9_000_000_002,
            seq=12,
            mode=ControlMode.RL_RESIDUAL,
            vx=0.8,
            vy=-0.4,
            wz=0.1,
            residual_vx=0.05,
            residual_vy=-0.02,
            residual_wz=0.01,
            arm_pitch_rad=0.35,
            arm_yaw_rad=-0.25,
            strike_trigger=1,
        )
        raw_c = cmd.pack()
        self.assertEqual(len(raw_c), 88)
        self.assertEqual(raw_c[16], int(ControlMode.RL_RESIDUAL))
        self.assertEqual(raw_c[17], 1)
        self.assertEqual(struct.unpack_from("<d", raw_c, 24)[0], 0.8)
        self.assertEqual(struct.unpack_from("<d", raw_c, 80)[0], -0.25)
        self.assertEqual(ControlCommand.unpack(raw_c), cmd)

    def test_system_stats_defaults_and_roundtrip(self) -> None:
        default_stats = SystemStats()
        self.assertEqual(default_stats.pid, NO_PID)
        self.assertEqual(default_stats.cpu_total_pct, UNAVAILABLE_PCT)
        self.assertEqual(default_stats.mem_used_bytes, UNAVAILABLE_BYTES)
        self.assertEqual(default_stats.thermal_mc, UNAVAILABLE_THERMAL_MC)
        self.assertEqual(SystemStats.unpack(default_stats.pack()), default_stats)

        live = SystemStats(
            stamp_ns=123456,
            pid=4321,
            cpu_total_pct=12.5,
            cpu_proc_pct=1.5,
            mem_used_bytes=2_000_000_000,
            mem_total_bytes=8_000_000_000,
            proc_rss_bytes=64_000_000,
            gpu_util_pct=-1.0,
            thermal_mc=54_200,
        )
        raw = live.pack()
        self.assertEqual(len(raw), 64)
        self.assertEqual(struct.unpack_from("<i", raw, 8)[0], 4321)
        self.assertEqual(struct.unpack_from("<i", raw, 12)[0], 54_200)
        self.assertEqual(SystemStats.unpack(raw), live)


class SafetyGateParityTests(unittest.TestCase):
    def test_nan_rejection_and_estop_and_fault_latch(self) -> None:
        gate = SafetyGate()
        now = 1_000_000_000
        state = ChassisState(stamp_ns=now)

        nan_cmd = ControlCommand(
            stamp_ns=now, seq=1, mode=ControlMode.CLASSIC, vx=math.nan, strike_trigger=1
        )
        out = gate.step(nan_cmd, state, now)
        self.assertEqual(out.reason, SafetyReason.INVALID_INPUT)
        self.assertEqual(out.command.vx, 0.0)
        self.assertEqual(out.command.strike_trigger, 0)

        state.estop_active = True
        ok_cmd = ControlCommand(stamp_ns=now, seq=2, mode=ControlMode.CLASSIC, vx=1.0)
        out_estop = gate.step(ok_cmd, state, now)
        self.assertTrue(out_estop.estopped)
        self.assertEqual(out_estop.reason, SafetyReason.ESTOP_ACTIVE)
        self.assertEqual(out_estop.command.vx, 0.0)

        state.estop_active = False
        state.fault_flags = 1
        state.stamp_ns = now + 10_000_000
        out_fault = gate.step(ok_cmd, state, now + 10_000_000)
        self.assertTrue(out_fault.faulted)
        self.assertTrue(gate.is_fault_latched())
        self.assertEqual(out_fault.reason, SafetyReason.FAULT_LATCHED)

        state.fault_flags = 0
        state.stamp_ns = now + 20_000_000
        still_latched = gate.step(
            ControlCommand(stamp_ns=now + 20_000_000, seq=3, mode=ControlMode.CLASSIC, vx=1.0),
            state,
            now + 20_000_000,
        )
        self.assertTrue(still_latched.faulted)
        self.assertEqual(still_latched.command.vx, 0.0)

        gate.reset()
        self.assertFalse(gate.is_fault_latched())
        state.stamp_ns = now + 30_000_000
        recovered = gate.step(
            ControlCommand(stamp_ns=now + 30_000_000, seq=4, mode=ControlMode.CLASSIC, vx=1.0),
            state,
            now + 30_000_000,
        )
        self.assertEqual(recovered.reason, SafetyReason.OK)
        self.assertEqual(recovered.command.vx, 1.0)

    def test_residual_clamp_watchdog_and_accel_slew(self) -> None:
        limits = SafetyLimits(
            max_vx=2.0,
            max_vy=1.0,
            max_wz=3.0,
            max_accel_xy=4.0,
            max_accel_wz=8.0,
            max_residual_ratio=0.05,
            command_timeout_ns=100_000_000,
            state_timeout_ns=100_000_000,
        )
        gate = SafetyGate(limits)
        t0 = 2_000_000_000
        state = ChassisState(stamp_ns=t0)

        cmd = ControlCommand(
            stamp_ns=t0,
            seq=1,
            mode=ControlMode.RL_RESIDUAL,
            vx=0.5,
            vy=0.2,
            wz=0.4,
            residual_vx=1.0,
            residual_vy=-0.5,
            residual_wz=1.0,
        )
        out0 = gate.step(cmd, state, t0)
        self.assertTrue(out0.clamped)
        self.assertEqual(out0.reason, SafetyReason.CLAMPED)
        self.assertAlmostEqual(out0.command.vx, 0.60)
        self.assertAlmostEqual(out0.command.vy, 0.15)
        self.assertAlmostEqual(out0.command.wz, 0.55)

        t1 = t0 + 10_000_000
        state.stamp_ns = t1
        jump = ControlCommand(stamp_ns=t1, seq=2, mode=ControlMode.CLASSIC, vx=1.8, vy=0.15, wz=2.0)
        out1 = gate.step(jump, state, t1)
        self.assertTrue(out1.clamped)
        self.assertAlmostEqual(out1.command.vx, 0.64)
        self.assertAlmostEqual(out1.command.vy, 0.15)
        self.assertAlmostEqual(out1.command.wz, 0.63)

        t2 = t1 + 1_000_000_000
        state.stamp_ns = t2
        over_vel = ControlCommand(
            stamp_ns=t2, seq=3, mode=ControlMode.CLASSIC, vx=4.0, vy=2.0, wz=10.0
        )
        out2 = gate.step(over_vel, state, t2)
        self.assertTrue(out2.clamped)
        self.assertLessEqual(
            math.hypot(out2.command.vx / limits.max_vx, out2.command.vy / limits.max_vy),
            1.0 + 1e-9,
        )
        self.assertAlmostEqual(out2.command.wz, limits.max_wz)

        t3 = t2 + 500_000_000
        state.stamp_ns = t3
        fresh_fb = ControlCommand(
            stamp_ns=t3 - 20_000_000, seq=4, mode=ControlMode.CLASSIC, vx=0.9
        )
        out_fb = gate.step(over_vel, state, t3, classic_fallback=fresh_fb)
        self.assertTrue(out_fb.timed_out)
        self.assertEqual(out_fb.reason, SafetyReason.FALLBACK_TO_CLASSIC)
        self.assertAlmostEqual(out_fb.command.vx, 0.9)

    def test_state_timeout_normalized_residual_arm_and_strike(self) -> None:
        limits = SafetyLimits(
            max_vx=2.0,
            max_vy=2.0,
            max_wz=3.0,
            max_residual_ratio=0.05,
            residual_is_normalized=True,
            state_timeout_ns=100_000_000,
            min_arm_pitch_rad=-0.5,
            max_arm_pitch_rad=1.0,
            max_arm_pitch_rate_rad_s=2.0,
            strike_min_interval_ns=250_000_000,
        )
        gate = SafetyGate(limits)
        t0 = 4_000_000_000
        state = ChassisState(stamp_ns=t0)

        cmd = ControlCommand(
            stamp_ns=t0,
            seq=1,
            mode=ControlMode.RL_RESIDUAL,
            vx=0.5,
            residual_vx=0.5,
            residual_vy=-2.0,
            arm_pitch_rad=2.5,
            strike_trigger=1,
        )
        out0 = gate.step(cmd, state, t0)
        self.assertTrue(out0.clamped)
        self.assertAlmostEqual(out0.command.residual_vx, 0.05)
        self.assertAlmostEqual(out0.command.residual_vy, -0.10)
        self.assertAlmostEqual(out0.command.arm_pitch_rad, 1.0)
        self.assertEqual(out0.command.strike_trigger, 1)

        t1 = t0 + 50_000_000
        state.stamp_ns = t1
        cmd = ControlCommand(
            stamp_ns=t1,
            seq=2,
            mode=ControlMode.RL_RESIDUAL,
            vx=0.5,
            arm_pitch_rad=-0.4,
            strike_trigger=1,
        )
        out1 = gate.step(cmd, state, t1)
        self.assertEqual(out1.command.strike_trigger, 0)
        self.assertAlmostEqual(out1.command.arm_pitch_rad, 0.9)

        t2 = t1 + 150_000_000
        cmd.stamp_ns = t2
        state.stamp_ns = t0
        out_stale = gate.step(cmd, state, t2)
        self.assertTrue(out_stale.timed_out)
        self.assertEqual(out_stale.reason, SafetyReason.STATE_TIMEOUT)
        self.assertEqual(out_stale.command.mode, ControlMode.ESTOP)

    def test_axis_wise_slew_post_ellipse_and_200_step_contract_parity(self) -> None:
        limits = SafetyLimits(
            max_vx=1.8,
            max_vy=1.2,
            max_wz=2.5,
            max_accel_xy=0.0,
            max_accel_x=4.5,
            max_accel_y=3.0,
            max_accel_wz=6.0,
            max_residual_ratio=0.05,
            command_timeout_ns=200_000_000,
            residual_timeout_ns=100_000_000,
            state_timeout_ns=200_000_000,
            residual_is_normalized=True,
            reject_out_of_range_residual=True,
        )
        gate = SafetyGate(limits)

        def ref_ellipse(vx: float, vy: float, wz: float) -> tuple[float, float, float]:
            planar = math.hypot(vx / limits.max_vx, vy / limits.max_vy)
            s = 1.0 / max(1.0, planar)
            wz_c = min(max(wz, -limits.max_wz), limits.max_wz)
            return vx * s, vy * s, wz_c

        rng = random.Random(42)
        now = 10_000_000_000
        dt_s = 0.02
        dt_ns = 20_000_000
        prev = (0.0, 0.0, 0.0)
        has_prev = False

        for step in range(200):
            now += dt_ns
            state = ChassisState(stamp_ns=now)
            cvx = rng.uniform(-2.4, 2.4)
            cvy = rng.uniform(-1.8, 1.8)
            cwz = rng.uniform(-3.5, 3.5)
            rvx = rng.uniform(-1.3, 1.3)
            rvy = rng.uniform(-1.3, 1.3)
            rwz = rng.uniform(-1.3, 1.3)
            rl_stale = (step % 17) == 0
            r_stamp = now - 150_000_000 if rl_stale else now

            classic = ControlCommand(
                stamp_ns=now, seq=step + 1, mode=ControlMode.CLASSIC, vx=cvx, vy=cvy, wz=cwz
            )
            rl = ControlCommand(
                stamp_ns=r_stamp,
                seq=step + 1,
                mode=ControlMode.RL_RESIDUAL,
                vx=cvx,
                vy=cvy,
                wz=cwz,
                residual_vx=rvx,
                residual_vy=rvy,
                residual_wz=rwz,
            )
            out = gate.step(rl, state, now, classic_fallback=classic)

            if rl_stale or max(abs(rvx), abs(rvy), abs(rwz)) > 1.0:
                req = (cvx, cvy, cwz)
            else:
                req = (
                    cvx + rvx * limits.max_residual_ratio * limits.max_vx,
                    cvy + rvy * limits.max_residual_ratio * limits.max_vy,
                    cwz + rwz * limits.max_residual_ratio * limits.max_wz,
                )
            lim_v = ref_ellipse(*req)
            if has_prev:
                slewed = (
                    prev[0] + min(max(lim_v[0] - prev[0], -limits.max_accel_x * dt_s), limits.max_accel_x * dt_s),
                    prev[1] + min(max(lim_v[1] - prev[1], -limits.max_accel_y * dt_s), limits.max_accel_y * dt_s),
                    prev[2] + min(max(lim_v[2] - prev[2], -limits.max_accel_wz * dt_s), limits.max_accel_wz * dt_s),
                )
                expected = ref_ellipse(*slewed)
            else:
                expected = lim_v
                has_prev = True
            prev = expected

            self.assertAlmostEqual(out.command.vx, expected[0], places=12)
            self.assertAlmostEqual(out.command.vy, expected[1], places=12)
            self.assertAlmostEqual(out.command.wz, expected[2], places=12)
            self.assertLessEqual(
                math.hypot(out.command.vx / limits.max_vx, out.command.vy / limits.max_vy),
                1.0 + 1e-12,
            )

    def test_is_fresh_edge_cases_and_clock_domain_mixing(self) -> None:
        self.assertFalse(SafetyGate.is_fresh(0, 1_000_000, 200_000_000))
        self.assertTrue(SafetyGate.is_fresh(0, 0, 200_000_000))

        now = 1_000_000_000
        self.assertTrue(SafetyGate.is_fresh(now + 5_000_000, now, 200_000_000, 10_000_000))
        self.assertFalse(SafetyGate.is_fresh(now + 50_000_000, now, 200_000_000, 10_000_000))

        gate = SafetyGate(
            SafetyLimits(
                command_timeout_ns=200_000_000,
                state_timeout_ns=200_000_000,
                max_future_skew_ns=10_000_000,
            )
        )
        sim_ns = 1_020_000_000
        state = ChassisState(stamp_ns=sim_ns)
        wall_cmd = ControlCommand(
            stamp_ns=1_000_000_000_000, seq=1, mode=ControlMode.CLASSIC, vx=1.0
        )
        mixed = gate.step(wall_cmd, state, sim_ns)
        self.assertEqual(mixed.reason, SafetyReason.WATCHDOG_TIMEOUT)
        self.assertEqual(mixed.command.mode, ControlMode.ESTOP)

        sim_ns2 = sim_ns + 250_000_000
        ok_cmd = ControlCommand(stamp_ns=sim_ns2, seq=2, mode=ControlMode.CLASSIC, vx=0.8)
        ok_out = gate.step(ok_cmd, ChassisState(stamp_ns=sim_ns2), sim_ns2)
        self.assertEqual(ok_out.reason, SafetyReason.OK)
        self.assertAlmostEqual(ok_out.command.vx, 0.8)

        back_ns = sim_ns2 - 5_000_000
        back_out = gate.step(
            ControlCommand(stamp_ns=back_ns, seq=3, mode=ControlMode.CLASSIC, vx=0.8),
            ChassisState(stamp_ns=back_ns),
            back_ns,
        )
        self.assertEqual(back_out.reason, SafetyReason.INVALID_INPUT)
        self.assertEqual(back_out.command.mode, ControlMode.ESTOP)
        self.assertEqual(back_out.command.vx, 0.0)

    def test_sil_virtual_clock_residual_flow(self) -> None:
        gate = SafetyGate(
            SafetyLimits(
                max_vx=2.0,
                max_vy=2.0,
                max_wz=3.0,
                max_accel_xy=100.0,
                max_accel_wz=100.0,
                max_residual_ratio=0.10,
                residual_is_normalized=True,
                reject_out_of_range_residual=True,
                command_timeout_ns=200_000_000,
                residual_timeout_ns=40_000_000,
                state_timeout_ns=200_000_000,
            )
        )
        t0 = 1_000_000_000
        out0 = gate.step(
            ControlCommand(
                stamp_ns=t0,
                seq=1,
                mode=ControlMode.RL_RESIDUAL,
                vx=0.5,
                residual_vx=0.5,
            ),
            ChassisState(stamp_ns=t0),
            t0,
        )
        self.assertEqual(out0.reason, SafetyReason.OK)
        self.assertAlmostEqual(out0.command.residual_vx, 0.10)
        self.assertAlmostEqual(out0.command.vx, 0.60)

        t1 = t0 + 20_000_000
        out1 = gate.step(
            ControlCommand(
                stamp_ns=t1,
                seq=2,
                mode=ControlMode.RL_RESIDUAL,
                vx=0.5,
                residual_vx=1.25,
            ),
            ChassisState(stamp_ns=t1),
            t1,
        )
        self.assertEqual(out1.reason, SafetyReason.FALLBACK_TO_CLASSIC)
        self.assertEqual(out1.command.mode, ControlMode.CLASSIC)
        self.assertEqual(out1.command.residual_vx, 0.0)

        t2 = t1 + 60_000_000
        out2 = gate.step(
            ControlCommand(
                stamp_ns=t1,
                seq=3,
                mode=ControlMode.RL_RESIDUAL,
                vx=0.5,
                residual_vx=0.5,
            ),
            ChassisState(stamp_ns=t2),
            t2,
            classic_fallback=ControlCommand(
                stamp_ns=t2, seq=3, mode=ControlMode.CLASSIC, vx=0.4
            ),
        )
        self.assertEqual(out2.reason, SafetyReason.FALLBACK_TO_CLASSIC)
        self.assertTrue(out2.timed_out)
        self.assertAlmostEqual(out2.command.vx, 0.4)


if __name__ == "__main__":
    unittest.main()
