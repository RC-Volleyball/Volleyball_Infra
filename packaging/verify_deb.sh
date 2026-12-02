#!/usr/bin/env bash
set -euo pipefail

DEB_PATH=""
TGZ_PATH=""
EXPECT_VERSION=""
EXPECT_ROS2=1
TEST_REMOVE=1
REINSTALL_AFTER_REMOVE=0

while [ $# -gt 0 ]; do
    case "$1" in
        --deb)
            DEB_PATH="${2:?--deb requires a file path}"
            shift 2
            ;;
        --tgz)
            TGZ_PATH="${2:?--tgz requires a file path}"
            shift 2
            ;;
        --expect-version)
            EXPECT_VERSION="${2:?--expect-version requires a value}"
            shift 2
            ;;
        --expect-ros2)
            EXPECT_ROS2="${2:?--expect-ros2 requires 0|1}"
            shift 2
            ;;
        --test-remove)
            TEST_REMOVE="${2:?--test-remove requires 0|1}"
            shift 2
            ;;
        --reinstall-after-remove)
            REINSTALL_AFTER_REMOVE="${2:?--reinstall-after-remove requires 0|1}"
            shift 2
            ;;
        -h|--help)
            cat <<'EOF'
Usage: packaging/verify_deb.sh --deb FILE [options]
  --deb FILE                 Path to vbi-sdk_*.deb
  --tgz FILE                 Optional path to vbi-sdk_*.tar.gz
  --expect-version VER       Expected VERSION string (default: auto-detect)
  --expect-ros2 0|1          Expect /usr/bin/vbi-bridge and live ROS 2 check (default: 1)
  --test-remove 0|1          Test dpkg -r cleanup of symlinks and .pth (default: 1)
  --reinstall-after-remove 0|1 Reinstall .deb after removal check (default: 0)
EOF
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            exit 2
            ;;
    esac
done

if [ -z "${DEB_PATH}" ] || [ ! -f "${DEB_PATH}" ]; then
    echo "Missing --deb package file: ${DEB_PATH}" >&2
    exit 2
fi
DEB_ABS="$(readlink -f "${DEB_PATH}")"
TGZ_ABS=""
if [ -n "${TGZ_PATH}" ]; then
    TGZ_ABS="$(readlink -f "${TGZ_PATH}")"
fi

if [ -z "${EXPECT_VERSION}" ]; then
    ROOT_GUESS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." 2>/dev/null && pwd || true)"
    if [ -f "${ROOT_GUESS}/VERSION" ]; then
        EXPECT_VERSION="$(tr -d '[:space:]' < "${ROOT_GUESS}/VERSION")"
    fi
fi

WORK_DIR="/tmp/vbi_deb_verify_$$"
CHILD_PIDS=()
cleanup() {
    set +e
    for pid in "${CHILD_PIDS[@]:-}"; do
        if kill -0 "${pid}" 2>/dev/null; then
            kill "${pid}" 2>/dev/null || true
            wait "${pid}" 2>/dev/null || true
        fi
    done
    rm -rf "${WORK_DIR}"
}
trap cleanup EXIT

mkdir -p "${WORK_DIR}"
cd "${WORK_DIR}"

echo "=== [1/7] Install .deb cleanly ==="
rm -rf /opt/vbi
if command -v apt-get >/dev/null 2>&1 && dpkg-query -W libzstd1 libzstd-dev python3 >/dev/null 2>&1; then
    dpkg -i "${DEB_ABS}"
elif command -v apt-get >/dev/null 2>&1; then
    apt-get update
    apt-get install -y --reinstall "${DEB_ABS}"
else
    dpkg -i "${DEB_ABS}"
fi

if [ -z "${EXPECT_VERSION}" ] && [ -f /opt/vbi/VERSION ]; then
    EXPECT_VERSION="$(tr -d '[:space:]' < /opt/vbi/VERSION)"
fi
echo "Expected SDK version: ${EXPECT_VERSION}"

echo "=== [2/7] Inspect build-receipt.json & setup scripts ==="
/usr/bin/python3 - "${EXPECT_VERSION}" <<'PYEOF'
import json, pathlib, sys
expect = sys.argv[1]
receipt = json.loads(pathlib.Path("/opt/vbi/share/vbi/build-receipt.json").read_text(encoding="utf-8"))
print("Build receipt:", receipt)
assert receipt["schema"] == "vbi.sdk.receipt.v1"
if expect:
    assert receipt["version"] == expect, f"{receipt['version']} != {expect}"
assert receipt["arch"] in {"amd64", "arm64"}
PYEOF
bash -n /opt/vbi/setup.bash
test -f /opt/vbi/setup.zsh

echo "=== [3/7] Zero-source CLI, Python & ControlBus verification ==="
CLEAN_PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
CLI_TOOLS=(vbi-bag vbi-trace vbi-diag vbi-sys vbi-bridge-sim)
if [ "${EXPECT_ROS2}" -eq 1 ]; then
    CLI_TOOLS+=(vbi-bridge)
fi

for cli in "${CLI_TOOLS[@]}"; do
    resolved="$(env -i HOME=/root PATH="${CLEAN_PATH}" /bin/sh -c "command -v ${cli}")"
    echo "${cli} -> ${resolved}"
    [ "${resolved}" = "/usr/bin/${cli}" ]
done

env -i HOME=/root PATH="${CLEAN_PATH}" vbi-sys --once --json --no-ipc | \
    /usr/bin/python3 -c "import json,sys; d=json.load(sys.stdin); assert 'stamp_ns' in d"
env -i HOME=/root PATH="${CLEAN_PATH}" vbi-diag shm --json | \
    /usr/bin/python3 -c "import json,sys; d=json.load(sys.stdin); assert isinstance(d, dict)"
if [ "${EXPECT_ROS2}" -eq 1 ]; then
    env -i HOME=/root PATH="${CLEAN_PATH}" vbi-bridge --help >/dev/null
fi

mkdir -p "${WORK_DIR}/iox2_py"
env -i HOME=/root PATH="${CLEAN_PATH}" /usr/bin/python3 - "${EXPECT_VERSION}" "${WORK_DIR}/iox2_py" <<'PYEOF'
from pathlib import Path
import sys
import vbi
from vbi.adapters import RealChassisAdapter, RealChassisConfig, SimControlAdapter
from vbi.control import BallObservation3D, ChassisState, ControlCommand, ControlMode, SafetyLimits
from vbi.ipc import ControlBus

expect_ver, iox_root = sys.argv[1], sys.argv[2]
print("Zero-source vbi.__file__:", Path(vbi.__file__).resolve(), "version:", vbi.__version__)
assert "/opt/vbi/lib/python3/dist-packages/vbi" in str(Path(vbi.__file__).resolve())
if expect_ver:
    assert vbi.__version__ == expect_ver

bus_pub = ControlBus(root_path=iox_root, node_name="deb_py_pub", source_name="deb_py_pub")
bus_sub = ControlBus(root_path=iox_root, node_name="deb_py_sub", source_name="deb_py_sub")
try:
    pub = bus_pub.open_cmd_pub()
    sub = bus_sub.open_cmd_sub()
    pub.publish(ControlCommand(stamp_ns=123456, seq=7, mode=ControlMode.RL_RESIDUAL, vx=0.5, vy=-0.25),
                sensor_ts_ns=123456, trace_id=99)
    recv = sub.receive()
    assert recv is not None
    hdr, cmd = recv
    assert hdr.seq == 1 and hdr.trace_id == 99 and abs(cmd.vx - 0.5) < 1e-12
finally:
    bus_pub.close()
    bus_sub.close()

lim = SafetyLimits(
    max_vx=2.0, max_vy=1.0, max_wz=2.0,
    max_accel_x=1.0, max_accel_y=2.0, max_accel_wz=4.0,
    residual_timeout_ns=50_000_000, reject_out_of_range_residual=True,
)
rc = RealChassisAdapter(RealChassisConfig(limits=lim, estop_heartbeat_timeout_ns=200_000_000))
now = 1_000_000_000
rc.update_estop_heartbeat(active=False, now_ns=now)
out = rc.step_split((0.5, 0.25, 0.1), now, (0.01, -0.01, 0.0), now,
                    ChassisState(stamp_ns=now, estop_active=False), now_ns=now, seq=1)
assert out.safety.command.mode == ControlMode.RL_RESIDUAL

def fake_plant(_cmd, step_idx):
    obs = BallObservation3D(stamp_ns=1_000_000_000 + step_idx * 20_000_000, valid=True, pos=(1.0, 2.0, 3.0))
    cs = ChassisState(stamp_ns=obs.stamp_ns, wheel_angles=(0.1, 0.2, 0.3, 0.4), wheel_speeds=(1.0, 2.0, 3.0, 4.0))
    return obs, cs

sim = SimControlAdapter(fake_plant, mode="lockstep", limits=lim, wheel_reorder=(3, 2, 1, 0))
res = sim.step(ControlCommand(stamp_ns=1_000_000_000, mode=ControlMode.CLASSIC, vx=0.2), now_ns=1_000_000_000)
assert res.chassis_state.wheel_angles == (0.4, 0.3, 0.2, 0.1)
PYEOF

echo "=== [4/7] Downstream CMake consumers (trace_only_app zero iceoryx2 + full_sdk_app) ==="
mkdir -p "${WORK_DIR}/trace_only_src" "${WORK_DIR}/trace_only_build"
cat > "${WORK_DIR}/trace_only_src/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.20)
project(trace_only_app LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(vbi CONFIG REQUIRED)
add_executable(trace_only_app main.cpp)
target_link_libraries(trace_only_app PRIVATE vbi::trace)
EOF
cat > "${WORK_DIR}/trace_only_src/main.cpp" <<'EOF'
#include "vbi/trace.hpp"
#include "vbi/meta.hpp"
#include "vbi/version.hpp"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#define VBI_CHECK(expr)                                                                            \
    do {                                                                                           \
        if (!(expr)) {                                                                             \
            std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #expr);         \
            return 1;                                                                              \
        }                                                                                          \
    } while (0)

int main() {
    VBI_CHECK(std::strlen(vbi::kVersion) > 0);
    vbi::trace::TraceOptions opts;
    opts.in_process = false;
    opts.ring_capacity = 4096;
    VBI_CHECK(vbi::trace::init(opts));
    const bool has_sock = (std::getenv("PERFETTO_PRODUCER_SOCK_NAME") != nullptr);
    if (has_sock) {
        VBI_CHECK(vbi::trace::wait_for_session(2000));
    }
    vbi::MsgHeader hdr{};
    hdr.seq = 1;
    hdr.sensor_ts_ns = vbi::now_boottime_ns();
    hdr.pub_ts_ns = hdr.sensor_ts_ns;
    hdr.trace_id = vbi::fnv1a_64("trace_only_smoke");
    {
        VBI_TRACE_SCOPE("vbi.pipeline", "trace_only_smoke_span", hdr.trace_id);
        if (has_sock) {
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        vbi::trace::on_publish("/smoke/trace", hdr);
        vbi::trace::on_receive("/smoke/trace", hdr);
    }
    while (vbi::trace::export_pending(4096U) > 0U) {
    }
    if (has_sock) {
        VBI_CHECK(vbi::trace::statistics().exported >= 3U);
    }
    vbi::trace::shutdown();
    if (has_sock) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return 0;
}
EOF

(
    set +u
    source /opt/vbi/setup.bash
    set -u
    cmake -S "${WORK_DIR}/trace_only_src" -B "${WORK_DIR}/trace_only_build" -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    cmake --build "${WORK_DIR}/trace_only_build" --parallel
)

if grep -E "LINK_LIBRARIES|FLAGS|INCLUDES" "${WORK_DIR}/trace_only_build/build.ninja" | grep -E "iceoryx2|iox2"; then
    echo "ERROR: trace_only_app build flags/libs reference iceoryx2/iox2!" >&2
    exit 1
fi
if grep -E "iceoryx2|iox2" "${WORK_DIR}/trace_only_build/compile_commands.json"; then
    echo "ERROR: trace_only_app compile_commands references iceoryx2/iox2!" >&2
    exit 1
fi
if ldd "${WORK_DIR}/trace_only_build/trace_only_app" | grep -E "iceoryx2|iox2"; then
    echo "ERROR: trace_only_app ldd references iceoryx2/iox2!" >&2
    exit 1
fi
if nm -C "${WORK_DIR}/trace_only_build/trace_only_app" | grep -E "iceoryx2|iox2::"; then
    echo "ERROR: trace_only_app symbols reference iceoryx2/iox2!" >&2
    exit 1
fi
"${WORK_DIR}/trace_only_build/trace_only_app"

mkdir -p "${WORK_DIR}/full_sdk_src" "${WORK_DIR}/full_sdk_build" "${WORK_DIR}/iox2_full"
cat > "${WORK_DIR}/full_sdk_src/CMakeLists.txt" <<'EOF'
cmake_minimum_required(VERSION 3.20)
project(full_sdk_app LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(vbi CONFIG REQUIRED)
add_executable(full_sdk_app main.cpp)
target_link_libraries(full_sdk_app PRIVATE
    vbi::meta
    vbi::mcap
    vbi::cdr
    vbi::trace
    vbi::control
    vbi::ipc_c)
EOF
cat > "${WORK_DIR}/full_sdk_src/main.cpp" <<EOF
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include "vbi/control.hpp"
#include "vbi/control_c_api.h"
#include "vbi/mcap.hpp"
#include "vbi/meta.hpp"
#include "vbi/ros_messages.hpp"
#include "vbi/trace.hpp"
#include "vbi/version.hpp"

#define VBI_CHECK(expr)                                                                            \
    do {                                                                                           \
        if (!(expr)) {                                                                             \
            std::fprintf(stderr, "CHECK FAILED (%s:%d): %s\n", __FILE__, __LINE__, #expr);         \
            return 1;                                                                              \
        }                                                                                          \
    } while (0)

int main() {
    VBI_CHECK(std::string(VBI_VERSION_STRING) == std::string(vbi::kVersion));
    vbi::MsgHeader hdr{};
    hdr.seq = 42;
    hdr.pub_ts_ns = vbi::now_boottime_ns();
    VBI_CHECK(vbi::valid_header(hdr));

    vbi::cdr::Bool bmsg{true};
    auto bbytes = vbi::cdr::serialize(bmsg);
    auto bdec = vbi::cdr::deserialize<vbi::cdr::Bool>(bbytes);
    VBI_CHECK(bdec.has_value() && bdec->data);

    vbi::cdr::Float32MultiArray arr;
    arr.layout.dim.push_back(vbi::cdr::MultiArrayDimension{"action", 2, 2});
    arr.data = {1.5F, -2.25F};
    auto abytes = vbi::cdr::serialize(arr);
    auto adec = vbi::cdr::deserialize<vbi::cdr::Float32MultiArray>(abytes);
    VBI_CHECK(adec.has_value() && adec->data.size() == 2 && std::fabs(adec->data[0] - 1.5F) < 1e-6F);

    vbi::cdr::PoseStamped ps;
    ps.header.stamp = vbi::cdr::Time{100, 250};
    ps.header.frame_id = "base_link";
    auto pbytes = vbi::cdr::serialize(ps);
    VBI_CHECK(vbi::cdr::write_raw_cdr_header_stamp(pbytes.data(), pbytes.size(), vbi::cdr::Time{321, 654}));
    auto rstamp = vbi::cdr::read_raw_cdr_header_stamp(pbytes.data(), pbytes.size());
    VBI_CHECK(rstamp.has_value() && rstamp->sec == 321 && rstamp->nanosec == 654U);

    vbi::control::SafetyLimits lim;
    lim.max_vx = 2.0;
    lim.max_vy = 1.0;
    lim.max_wz = 2.0;
    lim.max_accel_x = 1.0;
    lim.max_accel_y = 2.0;
    lim.residual_timeout_ns = 100000000ULL;
    lim.reject_out_of_range_residual = true;
    vbi::control::SafetyGate gate(lim);

    vbi::control::ChassisState st{};
    st.stamp_ns = 1000000000ULL;
    vbi::control::ControlCommand cmd{};
    cmd.stamp_ns = 1000000000ULL;
    cmd.mode = vbi::control::ControlMode::kRlResidual;
    cmd.vx = 1.8;
    cmd.vy = 0.8;
    cmd.residual_vx = 0.01;
    auto out = gate.step(cmd, st, 1000000000ULL);
    VBI_CHECK(out.command.mode != vbi::control::ControlMode::kEstop);

    const auto mcap_path = std::filesystem::path("${WORK_DIR}/full_sdk.mcap");
    vbi::mcap::Writer writer;
    vbi::mcap::WriterOptions wopts;
    wopts.compression = "zstd";
    VBI_CHECK(writer.open(mcap_path, wopts));
    vbi::mcap::Schema sc{0, "std_msgs/msg/Bool", "ros2msg", {}};
    VBI_CHECK(writer.add_schema(sc));
    vbi::mcap::Channel ch{0, sc.id, "/test/bool", "cdr", {}};
    VBI_CHECK(writer.add_channel(ch));
    VBI_CHECK(writer.write_message(ch.id, 1, 1000ULL, 1000ULL, bbytes.data(), bbytes.size()));
    VBI_CHECK(writer.close());
    VBI_CHECK(std::filesystem::exists(mcap_path));

    auto* node = vbi_ipc_node_create("${WORK_DIR}/iox2_full", "full_sdk_node");
    VBI_CHECK(node != nullptr);
    vbi_ipc_node_destroy(node);
    return 0;
}
EOF
(
    set +u
    source /opt/vbi/setup.bash
    set -u
    cmake -S "${WORK_DIR}/full_sdk_src" -B "${WORK_DIR}/full_sdk_build" -G Ninja -DCMAKE_BUILD_TYPE=Release
    cmake --build "${WORK_DIR}/full_sdk_build" --parallel
    "${WORK_DIR}/full_sdk_build/full_sdk_app"
)

echo "=== [5/7] Zero-source vbi-bag & vbi-trace end-to-end checks ==="
mkdir -p "${WORK_DIR}/iox2_bag"
env -i HOME=/root PATH="${CLEAN_PATH}" /usr/bin/python3 - "${WORK_DIR}/iox2_bag" <<'PYEOF' &
import sys, time
from vbi.ipc import IpcNode, RawPublisher
from vbi.meta import ServiceDescriptor, now_boottime_ns
node = IpcNode(root_path=sys.argv[1], node_name="deb_bag_pub")
pub = node.track_port(RawPublisher(node, "/test/bag_ping", descriptor=ServiceDescriptor(encoding="raw", schema="bytes")))
for i in range(25):
    pub.send(f"ping-{i}".encode("utf-8"), sensor_ts_ns=now_boottime_ns(), trace_id=i + 1)
    time.sleep(0.06)
node.close()
PYEOF
BAG_PUB_PID=$!
CHILD_PIDS+=("${BAG_PUB_PID}")
sleep 0.2
env -i HOME=/root PATH="${CLEAN_PATH}" vbi-bag record \
    --root-path "${WORK_DIR}/iox2_bag" \
    --topic /test/bag_ping \
    --duration 1.2 \
    --compression zstd \
    --verify-on-close \
    -o "${WORK_DIR}/bag_test.mcap"
wait "${BAG_PUB_PID}" || true
env -i HOME=/root PATH="${CLEAN_PATH}" vbi-bag info --json "${WORK_DIR}/bag_test.mcap" | \
    /usr/bin/python3 -c "import json,sys; d=json.load(sys.stdin); assert d['message_count'] >= 1 and d['chunk_count'] >= 1"

env -i HOME=/root PATH="${CLEAN_PATH}" vbi-trace collect --spawn-traced \
    --socket-dir "${WORK_DIR}/perfetto_sock" \
    --ready-file "${WORK_DIR}/trace_ready.json" \
    --duration 2.0 \
    --out "${WORK_DIR}/sdk_trace.pftrace" &
TRACE_COL_PID=$!
CHILD_PIDS+=("${TRACE_COL_PID}")
for _ in $(seq 1 50); do
    if [ -f "${WORK_DIR}/trace_ready.json" ]; then
        break
    fi
    sleep 0.05
done
test -f "${WORK_DIR}/trace_ready.json"
PERFETTO_PRODUCER_SOCK_NAME="${WORK_DIR}/perfetto_sock/producer" \
PERFETTO_CONSUMER_SOCK_NAME="${WORK_DIR}/perfetto_sock/consumer" \
    "${WORK_DIR}/trace_only_build/trace_only_app"
wait "${TRACE_COL_PID}"
env -i HOME=/root PATH="${CLEAN_PATH}" vbi-trace analyze --json "${WORK_DIR}/sdk_trace.pftrace" | \
    /usr/bin/python3 -c "import json,sys; r=json.load(sys.stdin); print('vbi-trace analyze stages:', len(r['stages']), 'flows:', r['flows']['summary']['count']); assert len(r['stages']) >= 1 or r['flows']['summary']['count'] >= 1, r"

if [ "${EXPECT_ROS2}" -eq 1 ]; then
    echo "=== [6/7] Zero-source live ROS 2 Humble vbi-bridge test ==="
    mkdir -p "${WORK_DIR}/iox2_ros2"
    cat > "${WORK_DIR}/bridge_verify.yaml" <<EOF
node_name: vbi_deb_bridge_verify
iox2_root: ${WORK_DIR}/iox2_ros2
stamp_mode: convert
routes:
  - iox2_topic: /verify/imu
    ros2_topic: /verify/imu
    type: sensor_msgs/msg/Imu
    direction: ros2_to_iox2
    raw_cdr: true
    has_header: true
  - iox2_topic: /verify/bool
    ros2_topic: /verify/bool
    type: std_msgs/msg/Bool
    direction: ros2_to_iox2
  - iox2_topic: /verify/array
    ros2_topic: /verify/array
    type: std_msgs/msg/Float32MultiArray
    direction: iox2_to_ros2
EOF
    BRIDGE_ENV=(HOME=/root "PATH=${CLEAN_PATH}" "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}")
    if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
        BRIDGE_ENV+=("RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}")
    fi
    env -i "${BRIDGE_ENV[@]}" \
        vbi-bridge --config "${WORK_DIR}/bridge_verify.yaml" --duration-ms 8000 --poll-ms 5 &
    BRIDGE_PID=$!
    CHILD_PIDS+=("${BRIDGE_PID}")
    sleep 0.6

    (
        set +u
        source /opt/ros/humble/setup.bash
        set -u
        /usr/bin/python3 - "${WORK_DIR}/iox2_ros2" <<'PYEOF'
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float32MultiArray, MultiArrayDimension
from vbi.ipc import IpcNode, RawPublisher, RawSubscriber
from vbi.meta import ServiceDescriptor, now_boottime_ns

rclpy.init()
ros_node = Node("vbi_deb_ros2_tester")
arr_received = []
ros_node.create_subscription(Float32MultiArray, "/verify/array", lambda m: arr_received.append(list(m.data)), 10)
imu_pub = ros_node.create_publisher(Imu, "/verify/imu", 10)
bool_pub = ros_node.create_publisher(Bool, "/verify/bool", 10)

iox_node = IpcNode(root_path=sys.argv[1], node_name="ros2_deb_tester_iox")
imu_sub = iox_node.track_port(
    RawSubscriber(iox_node, "/verify/imu", descriptor=ServiceDescriptor(encoding="cdr", schema="sensor_msgs/msg/Imu"))
)
bool_sub = iox_node.track_port(
    RawSubscriber(iox_node, "/verify/bool", descriptor=ServiceDescriptor(encoding="cdr", schema="std_msgs/msg/Bool"))
)
arr_pub = iox_node.track_port(
    RawPublisher(iox_node, "/verify/array", descriptor=ServiceDescriptor(encoding="cdr", schema="std_msgs/msg/Float32MultiArray"))
)

got_imu = None
got_bool = None
deadline = time.monotonic() + 7.5
seq = 0
try:
    while time.monotonic() < deadline and (got_imu is None or got_bool is None or not arr_received):
        seq += 1
        rt_ns = time.time_ns()
        imu_msg = Imu()
        imu_msg.header.stamp.sec = rt_ns // 1_000_000_000
        imu_msg.header.stamp.nanosec = rt_ns % 1_000_000_000
        imu_msg.header.frame_id = "imu_deb_verify"
        imu_msg.linear_acceleration.z = 9.81
        imu_pub.publish(imu_msg)

        b_msg = Bool()
        b_msg.data = True
        bool_pub.publish(b_msg)

        arr_msg = Float32MultiArray()
        arr_msg.layout.dim = [MultiArrayDimension(label="vec", size=3, stride=3)]
        arr_msg.data = [1.25, -2.5, 3.75]
        arr_pub.send(serialize_message(arr_msg), sensor_ts_ns=now_boottime_ns(), trace_id=100 + seq)

        rclpy.spin_once(ros_node, timeout_sec=0.05)
        if got_imu is None:
            item = imu_sub.receive()
            if item is not None:
                got_imu = (item[0], deserialize_message(item[1], Imu))
        if got_bool is None:
            item = bool_sub.receive()
            if item is not None:
                got_bool = (item[0], deserialize_message(item[1], Bool))
        time.sleep(0.08)

    assert got_imu is not None and got_imu[1].header.frame_id == "imu_deb_verify"
    assert abs(got_imu[1].linear_acceleration.z - 9.81) < 1e-6
    bt_now = now_boottime_ns()
    delta_ns = abs(got_imu[0].sensor_ts_ns - bt_now)
    print(f"Live Imu stamp delta_ms={delta_ns / 1e6:.2f}")
    assert got_imu[0].sensor_ts_ns > 0 and delta_ns < 30_000_000_000
    assert got_bool is not None and got_bool[1].data is True
    assert arr_received and [round(x, 3) for x in arr_received[-1]] == [1.25, -2.5, 3.75]
finally:
    iox_node.close()
    ros_node.destroy_node()
    rclpy.shutdown()
PYEOF
    )
    kill -INT "${BRIDGE_PID}" 2>/dev/null || true
    wait "${BRIDGE_PID}" || true
fi

if [ -n "${TGZ_ABS}" ]; then
    echo "=== [6b] Verify portable .tar.gz archive ==="
    tar -tzf "${TGZ_ABS}" > "${WORK_DIR}/tgz_list.txt"
    if grep -E '(^|/)(opt/vbi|usr)/' "${WORK_DIR}/tgz_list.txt"; then
        echo "ERROR: portable .tar.gz contains unexpected /usr or /opt/vbi paths!" >&2
        exit 1
    fi
    mkdir -p "${WORK_DIR}/tgz_root"
    tar -xzf "${TGZ_ABS}" --strip-components=1 -C "${WORK_DIR}/tgz_root"
    SETUP_FILE="${WORK_DIR}/tgz_root/setup.bash"
    test -f "${SETUP_FILE}"
    (
        set +u
        source "${SETUP_FILE}"
        set -u
        vbi-sys --once --json --no-ipc >/dev/null
        /usr/bin/python3 - "${EXPECT_VERSION}" <<'PYEOF'
import sys, vbi
if sys.argv[1]:
    assert vbi.__version__ == sys.argv[1]
print("Tarball Python version OK:", vbi.__version__)
PYEOF
    )
fi

if [ "${TEST_REMOVE}" -eq 1 ]; then
    echo "=== [7/7] Verify clean dpkg -r removal ==="
    dpkg -r vbi-sdk
    for cli in vbi-bag vbi-trace vbi-diag vbi-sys vbi-bridge-sim vbi-bridge; do
        if [ -e "/usr/bin/${cli}" ] || [ -L "/usr/bin/${cli}" ]; then
            echo "ERROR: /usr/bin/${cli} lingered after dpkg -r" >&2
            exit 1
        fi
    done
    if [ -e /usr/lib/python3/dist-packages/vbi-sdk.pth ]; then
        echo "ERROR: vbi-sdk.pth lingered after dpkg -r" >&2
        exit 1
    fi
    if [ "${REINSTALL_AFTER_REMOVE}" -eq 1 ]; then
        dpkg -i "${DEB_ABS}"
    fi
fi

echo "=== VERIFY_DEB COMPLETED SUCCESSFULLY ==="
