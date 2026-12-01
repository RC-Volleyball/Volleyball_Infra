# ROS 2 / CDR Bridge (`vbi::cdr` & `vbi-bridge`)

VBI uses native `iceoryx2` (`Slice<uint8_t>` + 64-byte `vbi::MsgHeader`) on the robot IPC bus and bridges cleanly to ROS 2 DDS via CDR little-endian payloads without requiring ROS 2 on host CI.

## 1. CDR Wire Library (`vbi::cdr`)

- **Strict CDR_LE codec** (`libs/vbi_cdr/include/vbi/cdr.hpp`):
  - Emits and validates the 4-byte CDR_LE encapsulation header (`00 01 00 00`).
  - Computes 1/2/4/8-byte alignment offsets relative to payload start (byte offset `4`).
  - Bounds-checks every read (`CdrReader` returns `bool` / `std::optional` on truncated buffers, missing NUL terminators, zero string lengths, or oversized sequence counts).
- **Supported typed message schemas** (`schemas/*.msg` & `vbi::cdr::schema_text(type_name)`):
  1. `geometry_msgs/msg/Twist`
  2. `geometry_msgs/msg/PoseStamped`
  3. `nav_msgs/msg/Odometry`
  4. `sensor_msgs/msg/Image`
  5. `volleyball_interfaces/msg/NxBallObservation`
  6. `motor_control_ros2/msg/ChassisState`
  7. `std_msgs/msg/Bool`
  8. `std_msgs/msg/Float32MultiArray`

On `iceoryx2`, bridged topics use readable service names with attributes `vbi.encoding="cdr"` and `vbi.schema="<ROS type>"`.

## 2. Timestamp Preservation Contract

The bridge preserves causal timestamps and converts across `CLOCK_BOOTTIME` (`iceoryx2`) and `CLOCK_REALTIME` (ROS 2 `header.stamp`) when `stamp_mode: convert` (default; set `stamp_mode: passthrough` to copy raw nanoseconds unchanged):

| Direction | `MsgHeader.sensor_ts_ns` | `MsgHeader.pub_ts_ns` | ROS 2 `header.stamp` |
| :--- | :--- | :--- | :--- |
| `iox2_to_ros2` | Source (`!= 0` preferred) | Fallback when `sensor_ts_ns == 0` | Converted `BOOTTIME -> REALTIME` (if `convert`) |
| `ros2_to_iox2` | ROS `header.stamp` converted `REALTIME -> BOOTTIME` | `vbi::now_boottime_ns()` | Preserved verbatim in CDR payload |

- Headerless messages (`geometry_msgs/msg/Twist`, `std_msgs/msg/Bool`, `std_msgs/msg/Float32MultiArray`) pass CDR bytes through unchanged and set `sensor_ts_ns = 0` on `ros2_to_iox2`.
- **Generic raw CDR passthrough**: routes with `raw_cdr: true` support arbitrary ROS 2 message types (even without compiled `vbi_cdr` schemas); set `has_header: true` to convert leading `std_msgs/Header.stamp` (`BOOTTIME <-> REALTIME`), or `has_header: false` for raw bytes:
  `routes: [{ iox2_topic: /imu/data, ros2_topic: /imu/data, type: sensor_msgs/msg/Imu, direction: ros2_to_iox2, raw_cdr: true, has_header: true }]`
- Bidirectional routes (`direction: both`) suppress echo loops via `MsgHeader.source_hash` on `iceoryx2` and `ignore_local_publications` on ROS 2.

## 3. YAML Route Configuration

```yaml
iox2_root: /tmp/vbi_iox2   # optional default iceoryx2 root path
node_name: vbi_bridge
stamp_mode: convert         # convert (default) | passthrough
routes:
  - iox2_topic: /nx/ball/observation
    ros2_topic: /nx/ball/observation
    type: volleyball_interfaces/msg/NxBallObservation
    direction: iox2_to_ros2
    qos: sensor_data        # reliable (default) | sensor_data (best-effort)
    qos_depth: 5
  - iox2_topic: /chassis/state
    ros2_topic: /chassis_state
    type: motor_control_ros2/msg/ChassisState
    direction: ros2_to_iox2
    qos: reliable
    qos_depth: 10
```

`direction` must be `iox2_to_ros2`, `ros2_to_iox2`, or `both`.

## 4. Building & Running

- **Host simulator / CI (default `-DVBI_ENABLE_ROS2=OFF`)**: builds `vbi-bridge-sim` against `tools/vbi_bridge/fake_rclcpp/rclcpp/rclcpp.hpp` and runs 2-process `iceoryx2` tests (`ctest -R "cdr|bridge"`).
- **Target robot with ROS 2 sourced (`-DVBI_ENABLE_ROS2=ON`)**: build ROS 2 message packages in `schemas/ros2_pkgs/` first, then compile `vbi-bridge` (`--trace` and `--ros-args` supported):
  ```bash
  source /opt/ros/humble/setup.bash
  colcon build --base-paths schemas/ros2_pkgs
  source install/setup.bash
  cmake -S . -B build/ros2 -G Ninja -DCMAKE_BUILD_TYPE=Release -DVBI_ENABLE_ROS2=ON
  cmake --build build/ros2 --target vbi-bridge
  ./build/ros2/tools/vbi_bridge/vbi-bridge --config routes.yaml --trace --ros-args -r __node:=vbi_bridge_live
  ```

## 5. ROS 1 Interoperability Note

If a legacy ROS 1 node is needed later, run `vbi-bridge` on ROS 2 alongside standard `ros1_bridge` (or add a thin `ros1_bridge` / `tcpros` serialized relay consuming `vbi::bridge::BridgeCore` without changing the `iceoryx2` wire format).
