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
2. **Fault latch & E-stop**: `state.fault_flags != 0` latches zero velocity (`SafetyReason::kFaultLatched`) until `SafetyGate::reset()` is called. `state.estop_active` (when `estop_required=true`) or `ControlMode::kEstop` forces zero velocity (`kEstopActive`).
3. **Watchdog & classic fallback**: If `now_ns - cmd.stamp_ns > command_timeout_ns`, `SafetyGate` drops to zero velocity unless a non-null `classic_fallback` is itself fresh and non-estop (`kFallbackToClassic`).
4. **Bounded RL residual (`kRlResidual`)**: Residual `(residual_vx, residual_vy, residual_wz)` is clamped to `±max_residual_ratio * max_v` (default `0.05` = 5%) and added to classic `(vx, vy, wz)`.
5. **Velocity & acceleration limits**: Total XY velocity is elliptically clamped to `(max_vx, max_vy)`, `wz` to `±max_wz`, and step-to-step deltas are slew-limited by `max_accel_xy * dt` and `max_accel_wz * dt`.

## Running the 2-Process RL Loop Demo

```bash
cmake --preset vbi-v2-release
cmake --build build/vbi-v2-release --target vbi_rl_sim_plant vbi_rl_controller

# Terminal 1: 100 Hz planar swerve + ball sim plant
./build/vbi-v2-release/examples/rl_control_loop/vbi_rl_sim_plant --root-path /tmp/vbi_rl --steps 300

# Terminal 2: classic + 5% RL residual policy gated by SafetyGate
./build/vbi-v2-release/examples/rl_control_loop/vbi_rl_controller --root-path /tmp/vbi_rl --steps 300
```

In Python (`python3`), `vbi.control` exposes identical `BallObservation3D`, `ChassisState`, `ControlCommand`, `SystemStats`, `SafetyLimits`, and `SafetyGate` classes for offline policy evaluation and sim-to-real checks.
