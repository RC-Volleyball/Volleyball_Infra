# ROS 2 / CDR Bridge (`vbi::cdr` & `vbi-bridge`)

VBI uses native `iceoryx2` (`Slice<uint8_t>` + 64-byte `vbi::MsgHeader`) on the robot IPC bus and bridges cleanly to ROS 2 DDS via CDR little-endian payloads without requiring ROS 2 on host CI.

## 1. CDR Wire Library (`vbi::cdr`)

- **Strict CDR_LE codec** (`libs/vbi_cdr/include/vbi/cdr.hpp`):
  - Emits and validates the 4-byte CDR_LE encapsulation header (`00 01 00 00`).
  - Computes 1/2/4/8-byte alignment offsets relative to payload start (byte offset `4`).
  - Bounds-checks every read (`CdrReader` returns `bool` / `std::optional` on truncated buffers, missing NUL terminators, zero string lengths, or oversized sequence counts).
- **Supported message schemas** (`schemas/*.msg` & `vbi::cdr::schema_text(type_name)`):
  1. `geometry_msgs/msg/Twist`
  2. `geometry_msgs/msg/PoseStamped`
  3. `nav_msgs/msg/Odometry`
  4. `sensor_msgs/msg/Image`
  5. `volleyball_interfaces/msg/NxBallObservation`
  6. `motor_control_ros2/msg/ChassisState`

On `iceoryx2`, bridged topics use readable service names with attributes `vbi.encoding="cdr"` and `vbi.schema="<ROS type>"`.

## 2. Timestamp Preservation Contract

The bridge **never overwrites original sensor timestamps with wall-clock time**:

| Direction | `MsgHeader.sensor_ts_ns` | `MsgHeader.pub_ts_ns` | ROS 2 `header.stamp` |
| :--- | :--- | :--- | :--- |
| `iox2_to_ros2` | Source (`!= 0` preferred) | Fallback when `sensor_ts_ns == 0` | Set from `sensor_ts_ns` (else `pub_ts_ns`) |
| `ros2_to_iox2` | Copied from ROS `header.stamp` | `vbi::now_boottime_ns()` | Preserved verbatim in CDR payload |

- Headerless messages (`geometry_msgs/msg/Twist`) pass CDR bytes through unchanged and set `sensor_ts_ns = 0` on `ros2_to_iox2`.
- Bidirectional routes (`direction: both`) suppress echo loops via `MsgHeader.source_hash` on `iceoryx2` and `ignore_local_publications` on ROS 2.

## 3. YAML Route Configuration

```yaml
iox2_root: /tmp/vbi_iox2   # optional default iceoryx2 root path
node_name: vbi_bridge
routes:
  - iox2_topic: /nx/ball/observation
    ros2_topic: /nx/ball/observation
    type: volleyball_interfaces/msg/NxBallObservation
    direction: iox2_to_ros2
  - iox2_topic: /chassis/state
    ros2_topic: /chassis_state
    type: motor_control_ros2/msg/ChassisState
    direction: ros2_to_iox2
  - iox2_topic: /stereo/image_raw
    ros2_topic: /stereo/image_raw
    type: sensor_msgs/msg/Image
    direction: both
```

`direction` must be `iox2_to_ros2`, `ros2_to_iox2`, or `both`.

## 4. Building & Running

- **Host simulator / CI (default `-DVBI_ENABLE_ROS2=OFF`)**: builds `vbi-bridge-sim` against `tools/vbi_bridge/fake_rclcpp/rclcpp/rclcpp.hpp` (in-process serialized ROS 2 bus) and runs full 2-process `iceoryx2` tests:
  ```bash
  cmake --preset vbi-v2-release
  cmake --build --preset vbi-v2-release
  ctest --test-dir build/vbi-v2-release -R "cdr|bridge" --output-on-failure
  ./build/vbi-v2-release/tools/vbi_bridge/vbi-bridge-sim --config routes.yaml --duration-ms 5000
  ```
- **Target robot with ROS 2 sourced (`-DVBI_ENABLE_ROS2=ON`)**: builds `vbi-bridge` linking `rclcpp::rclcpp` (`GenericPublisher` / `GenericSubscription` over `rclcpp::SerializedMessage`):
  ```bash
  source /opt/ros/humble/setup.bash
  cmake -S . -B build/ros2 -G Ninja -DCMAKE_BUILD_TYPE=Release -DVBI_ENABLE_ROS2=ON
  cmake --build build/ros2 --target vbi-bridge
  ./build/ros2/tools/vbi_bridge/vbi-bridge --config routes.yaml
  ```

## 5. ROS 1 Interoperability Note

If a legacy ROS 1 node is needed later, run `vbi-bridge` on ROS 2 alongside standard `ros1_bridge` (or add a thin `ros1_bridge` / `tcpros` serialized relay consuming `vbi::bridge::BridgeCore` without changing the `iceoryx2` wire format).
