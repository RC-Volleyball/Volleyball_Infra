# `vbi::control` — RL Control Loop & Safety Gate

`vbi::control` ([CMakeLists.txt](../libs/vbi_control/CMakeLists.txt)) provides zero-copy POD wire structs, a deterministic `SafetyGate`, and a thin `ControlBus` helper over native `iceoryx2` (`Slice<uint8_t>` + `vbi::MsgHeader`), with exact byte-level Python parity in [control.py](../python/vbi/control.py).

## Wire Contract & Standard Topics

All wire types are 8-byte aligned, `trivially_copyable`, `standard_layout`, and zero-padded.

| Topic | Type | Size | `vbi.schema` | Python Struct |
| :--- | :--- | :--- | :--- | :--- |
| `/control/ball_obs` | `BallObservation3D` | 152 B | `vbi.control.BallObservation3D` | `<QQBB6x3d9d3dd` |
| `/control/chassis_state` | `ChassisState` | 144 B | `vbi.control.ChassisState` | `<QQ6d4d4dIB3xd` |
| `/control/cmd` | `ControlCommand` | 88 B | `vbi.control.ControlCommand` | `<QQBB6x8d` |
| `/sys/stats` | `SystemStats` | 64 B | `vbi.control.SystemStats` | `<Qii3d3Q` |

All channels carry `vbi.encoding="pod"` in `iceoryx2` service attributes and use `vbi::loan_pod_uninit` / `vbi::as_pod` without intermediate serialization copies.

## `SafetyGate` Contract

Both RL simulation and real swerve chassis deployment share `SafetyGate::step(cmd, state, now_ns, classic_fallback)`:

1. **Invalid / NaN / Inf rejection**: Non-finite limits, state, or command inputs force immediate zero velocity (`ControlMode::kEstop`, `strike_trigger = 0`).
2. **Fault latch & E-stop**: `state.fault_flags != 0` latches zero velocity (`SafetyReason::kFaultLatched`) until `SafetyGate::reset()`. `state.estop_active` (`estop_required=true`) or `ControlMode::kEstop` forces zero velocity (`kEstopActive`).
3. **Command & state watchdogs**: Stale `state.stamp_ns` (`state_timeout_ns > 0`) stops with `kStateTimeout`; stale `cmd.stamp_ns` (`command_timeout_ns`) stops unless a fresh `classic_fallback` applies (`kFallbackToClassic`).
4. **Bounded RL residual (`kRlResidual`)**: Residual `(vx, vy, wz)` is clamped to `±max_residual_ratio * max_v` (or normalized `[-1, 1]` scaled when `residual_is_normalized=true`) and added to classic commands.
5. **Velocity, accel & strike limits**: Elliptic XY clamp `(max_vx, max_vy)`, `±max_wz`, step accel slew (isotropic `max_accel_xy` or axis-wise `max_accel_x`/`max_accel_y` plus `max_accel_wz`, followed by velocity ellipse re-projection), arm pitch/yaw angle+rate clamps, `strike_cooldown_ns`, plus `residual_timeout_ns` and `reject_out_of_range_residual`.

## Python SHM (`vbi.ipc`) & Deployment Adapters (`vbi.adapters`)

- `libvbi_control_c.so` (`vbi::control_c` / `vbi::ipc_c`) + `python/vbi/ipc.py` (`IpcNode`, `ControlBus`) expose zero-copy C++ `iceoryx2` SHM and Perfetto hooks directly to Python 3.10+.
- `SimControlAdapter(..., wheel_reorder=...)`: runs MuJoCo (`examples/rl_control_loop/mujoco_sim_adapter.py`) or custom plants with optional 4-wheel index remapping in lockstep or `ControlBus` SIL.
- `RealChassisAdapter`: fail-closed `USB2CAN_motor` G0 limits, split-phase `step_split(...)` watchdog checks (`/chassis_state`, `/cmd_vel`, `/emergency_stop` heartbeat), and `stamp_mode="auto"` `REALTIME -> BOOTTIME` conversion.

## Running the 2-Process RL Loop Demos

```bash
cmake --preset vbi-v2-release
cmake --build build/vbi-v2-release --target vbi_rl_sim_plant vbi_rl_controller vbi_control_c

# Terminal 1 (C++ plant or Python MuJoCo SIL plant, optional --trace / --perfetto):
./build/vbi-v2-release/examples/rl_control_loop/vbi_rl_sim_plant --root-path /tmp/vbi_rl --steps 300
python3 examples/rl_control_loop/mujoco_sim_adapter.py --root-path /tmp/vbi_rl --steps 300 --perfetto

# Terminal 2: classic + 5% RL residual policy gated by SafetyGate
./build/vbi-v2-release/examples/rl_control_loop/vbi_rl_controller --root-path /tmp/vbi_rl --steps 300 --trace
```
