"""Real iceoryx2 SHM IPC tests for python/vbi/ipc.py (Python<->Python and Python<->C++)."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[2]
_PYTHON_DIR = str(_REPO_ROOT / "python")
if _PYTHON_DIR not in sys.path:
    sys.path.insert(0, _PYTHON_DIR)

from vbi.control import (  # noqa: E402
    BallObservation3D,
    ControlCommand,
    ControlMode,
)
from vbi.ipc import ControlBus, IpcNode, RawPublisher, RawSubscriber  # noqa: E402
from vbi.meta import ServiceDescriptor, now_boottime_ns, valid_header  # noqa: E402


def _find_binary(rel_candidates: list[str]) -> Path | None:
    for rel in rel_candidates:
        for build_dir in sorted((_REPO_ROOT / "build").glob("vbi*")):
            p = build_dir / rel
            if p.is_file() and os.access(p, os.X_OK):
                return p
    return None


class PythonIpcTests(unittest.TestCase):
    def test_python_to_python_control_bus_shm_roundtrip(self) -> None:
        with tempfile.TemporaryDirectory(prefix="vbi_py_ipc_") as tmpdir:
            with (
                ControlBus(root_path=tmpdir, node_name="py_pub") as pub_bus,
                ControlBus(root_path=tmpdir, node_name="py_sub") as sub_bus,
            ):
                bpub = pub_bus.open_ball_obs_pub()
                bsub = sub_bus.open_ball_obs_sub()
                cpub = pub_bus.open_cmd_pub()
                csub = sub_bus.open_cmd_sub()

                t0 = now_boottime_ns()
                ball = BallObservation3D(
                    stamp_ns=t0,
                    frame_idx=77,
                    valid=True,
                    pos=(1.5, -0.25, 2.2),
                    vel_hint=(0.1, -0.2, -1.5),
                    confidence=0.95,
                )
                seq = bpub.publish(ball, sensor_ts_ns=t0, trace_id=777)
                self.assertEqual(seq, 1)

                cmd = ControlCommand(
                    stamp_ns=t0,
                    seq=5,
                    mode=ControlMode.RL_RESIDUAL,
                    vx=0.8,
                    vy=-0.2,
                    wz=0.1,
                    residual_vx=0.05,
                    arm_pitch_rad=0.4,
                    strike_trigger=1,
                )
                cpub.publish(cmd, sensor_ts_ns=t0, trace_id=888)

                got_ball = None
                got_cmd = None
                deadline = time.monotonic() + 2.0
                while (got_ball is None or got_cmd is None) and time.monotonic() < deadline:
                    if got_ball is None:
                        got_ball = bsub.receive()
                    if got_cmd is None:
                        got_cmd = csub.receive()
                    time.sleep(0.005)

                self.assertIsNotNone(got_ball)
                self.assertIsNotNone(got_cmd)
                assert got_ball is not None and got_cmd is not None

                bhdr, rball = got_ball
                self.assertTrue(valid_header(bhdr))
                self.assertEqual(bhdr.trace_id, 777)
                self.assertEqual(rball.frame_idx, 77)
                self.assertAlmostEqual(rball.pos[0], 1.5)

                chdr, rcmd = got_cmd
                self.assertTrue(valid_header(chdr))
                self.assertEqual(chdr.trace_id, 888)
                self.assertEqual(rcmd.mode, ControlMode.RL_RESIDUAL)
                self.assertEqual(rcmd.strike_trigger, 1)

    def test_python_interoperates_with_cpp_sim_plant_and_vbi_bag(self) -> None:
        plant_bin = _find_binary(["examples/rl_control_loop/vbi_rl_sim_plant"])
        bag_bin = _find_binary(["tools/vbi_bag/vbi-bag"])
        if plant_bin is None or bag_bin is None:
            self.skipTest("vbi_rl_sim_plant or vbi-bag not built yet")

        with tempfile.TemporaryDirectory(prefix="vbi_py_cpp_") as tmpdir:
            iox_root = Path(tmpdir) / "iox"
            iox_root.mkdir()
            mcap_out = Path(tmpdir) / "py_cpp.mcap"

            plant_proc = subprocess.Popen(
                [
                    str(plant_bin),
                    "--root-path",
                    str(iox_root),
                    "--steps",
                    "150",
                    "--rate-hz",
                    "100",
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            bag_proc: subprocess.Popen[str] | None = None
            try:
                with ControlBus(root_path=str(iox_root), node_name="py_ctrl_client") as bus:
                    ball_sub = bus.open_ball_obs_sub()
                    state_sub = bus.open_chassis_state_sub()
                    cmd_pub = bus.open_cmd_pub()

                    bag_proc = subprocess.Popen(
                        [
                            str(bag_bin),
                            "record",
                            "--root-path",
                            str(iox_root),
                            "--topic",
                            "/control/ball_obs",
                            "--topic",
                            "/control/cmd",
                            "--output",
                            str(mcap_out),
                        ],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        text=True,
                    )

                    rx_balls = 0
                    rx_states = 0
                    sent_cmds = 0
                    deadline = time.monotonic() + 5.0
                    while (rx_balls < 10 or rx_states < 10) and time.monotonic() < deadline:
                        balls = ball_sub.drain()
                        states = state_sub.drain()
                        rx_balls += len(balls)
                        rx_states += len(states)
                        if balls or states:
                            now_ns = now_boottime_ns()
                            cmd = ControlCommand(
                                stamp_ns=now_ns,
                                seq=sent_cmds + 1,
                                mode=ControlMode.CLASSIC,
                                vx=0.6,
                                vy=0.1,
                            )
                            cmd_pub.publish(cmd, sensor_ts_ns=now_ns, trace_id=5000 + sent_cmds)
                            sent_cmds += 1
                        time.sleep(0.01)

                    self.assertGreaterEqual(rx_balls, 10)
                    self.assertGreaterEqual(rx_states, 10)
                    self.assertGreaterEqual(sent_cmds, 3)

                plant_rc = plant_proc.wait(timeout=5.0)
                self.assertEqual(plant_rc, 0)

                assert bag_proc is not None
                time.sleep(0.05)
                bag_proc.send_signal(signal.SIGINT)
                bag_out, bag_err = bag_proc.communicate(timeout=5.0)
                self.assertEqual(bag_proc.returncode, 0, bag_err)
                receipt = json.loads(bag_out)
                self.assertEqual(receipt["status"], "ok")
                self.assertGreaterEqual(receipt["messages"], 10)
                self.assertTrue(mcap_out.is_file())
            finally:
                for p in (bag_proc, plant_proc):
                    if p is not None and p.poll() is None:
                        p.kill()
                        p.wait(timeout=2.0)

    def test_explicit_pub_ts_ns_preserved_in_header(self) -> None:
        sim_ns = 1_020_000_000
        with tempfile.TemporaryDirectory(prefix="vbi_py_ts_") as tmpdir:
            with (
                ControlBus(root_path=tmpdir, node_name="py_ts_pub") as pub_bus,
                ControlBus(root_path=tmpdir, node_name="py_ts_sub") as sub_bus,
                IpcNode(root_path=tmpdir, node_name="py_raw_node") as raw_node,
            ):
                bpub = pub_bus.open_ball_obs_pub()
                bsub = sub_bus.open_ball_obs_sub()
                bpub.publish(
                    BallObservation3D(stamp_ns=sim_ns, frame_idx=1, valid=True),
                    sensor_ts_ns=sim_ns,
                    pub_ts_ns=sim_ns,
                    trace_id=101,
                )
                got = bsub.receive()
                self.assertIsNotNone(got)
                assert got is not None
                self.assertEqual(got[0].sensor_ts_ns, sim_ns)
                self.assertEqual(got[0].pub_ts_ns, sim_ns)
                self.assertEqual(got[0].trace_id, 101)

                rpub = RawPublisher(
                    raw_node, "/test/raw_ts", descriptor=ServiceDescriptor(encoding="raw")
                )
                rsub = RawSubscriber(
                    raw_node, "/test/raw_ts", descriptor=ServiceDescriptor(encoding="raw")
                )
                rpub.send(b"abc", sensor_ts_ns=sim_ns, pub_ts_ns=sim_ns, trace_id=202)
                rgot = rsub.receive()
                self.assertIsNotNone(rgot)
                assert rgot is not None
                self.assertEqual(rgot[0].sensor_ts_ns, sim_ns)
                self.assertEqual(rgot[0].pub_ts_ns, sim_ns)
                self.assertEqual(rgot[0].trace_id, 202)
                rpub.close()
                rsub.close()


if __name__ == "__main__":
    unittest.main()
