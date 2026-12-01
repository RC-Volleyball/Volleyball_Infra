# `vbi::meta` — Wire Header & Native iceoryx2 Helpers

`libs/vbi_meta` ([CMakeLists.txt](../libs/vbi_meta/CMakeLists.txt)) exposes two header-only targets without wrapping `Node`, `Publisher`, or `Subscriber`:

- `vbi::meta_core`: 64-byte `MsgHeader`, monotonic/boottime clocks, and FNV-1a hashing with **zero `iceoryx2` dependency** (linked by `vbi::trace` and pure algorithm callers).
- `vbi::meta`: depends on `vbi::meta_core` + `iox2_meta.hpp` + `iceoryx2-cxx` for SHM attribute tags and POD helpers.

## 64-Byte `MsgHeader` (`vbi/meta.hpp`)

Every `iceoryx2` sample carries `vbi::MsgHeader` as `.user_header<vbi::MsgHeader>()` (`IOX2_TYPE_NAME = "vbi.MsgHeader.v1"`), keeping payload buffers unpolluted and zero-copy friendly.

| Offset | Size | Type | Field | Default / Notes |
| :--- | :--- | :--- | :--- | :--- |
| `0` | 4 | `uint32_t` | `magic` | `0x56424932` (`"VBI2"`) |
| `4` | 2 | `uint16_t` | `version` | `1` |
| `6` | 2 | `uint16_t` | `flags` | `0` |
| `8` | 8 | `uint64_t` | `seq` | Monotonic sequence number |
| `16` | 8 | `uint64_t` | `sensor_ts_ns` | Sensor capture timestamp (`CLOCK_BOOTTIME`) |
| `24` | 8 | `uint64_t` | `pub_ts_ns` | Publish timestamp (`CLOCK_BOOTTIME`) |
| `32` | 8 | `uint64_t` | `trace_id` | Distributed trace correlation ID |
| `40` | 8 | `uint64_t` | `source_hash` | `fnv1a_64(source_name)` |
| `48` | 4 | `uint32_t` | `payload_bytes` | Payload byte length |
| `52` | 4 | `uint32_t` | `reserved0` | `0` |
| `56` | 8 | `uint64_t` | `reserved1` | `0` |

Compile-time checks enforce `sizeof == 64`, `alignof == 8`, `is_trivially_copyable`, and `is_standard_layout`.

### C++ & Python Parity

- `vbi::now_boottime_ns()` / `vbi.meta.now_boottime_ns()`: `CLOCK_BOOTTIME` nanoseconds (`CLOCK_MONOTONIC` fallback).
- `vbi::fnv1a_64(...)` / `vbi.meta.fnv1a_64(...)`: 64-bit FNV-1a (`0xcbf29ce484222325`, prime `0x100000001b3`).
- `vbi::valid_header(hdr)` / `vbi.meta.valid_header(hdr)`: checks `magic` and `version == 1`.
- Python `vbi.meta.MSG_HEADER_STRUCT` uses `struct.Struct("<IHHQQQQQIIQ")` (exact 64-byte LE layout).

## Native `iceoryx2` Helpers (`vbi/iox2_meta.hpp`)

- **Readable service names**: `open_or_create_pub_sub(node, topic, desc, opts)` passes `topic` directly to `iox2::ServiceName::create(...)` with no topic hashing, using `iox2::bb::Slice<uint8_t>` + `.user_header<vbi::MsgHeader>()`.
- **Service attributes**: `ServiceDescriptor { encoding, schema, schema_hash }` maps to `vbi.encoding`, `vbi.schema`, and `vbi.schema_hash` via `make_attributes(desc)` (`AttributeVerifier`) and `read_descriptor(service.attributes())`. Mismatched descriptors fail with `OpenIncompatibleAttributes`.
- **Zero-copy POD helpers**:
  - `loan_pod_uninit<T>(publisher)`: loans `sizeof(T)` bytes and populates `user_header_mut().payload_bytes`.
  - `pod_ptr_mut<T>(sample)` / `as_pod<T>(sample)`: verifies `number_of_bytes() >= sizeof(T)` and `alignof(T)` before casting (`nullptr` otherwise). Default `PubSubOptions::payload_alignment` is 64 bytes.

```cpp
auto svc = vbi::open_or_create_pub_sub(node, "/vbi/ball_obs", desc).value();
auto pub = svc.publisher_builder().initial_max_slice_len(sizeof(BallObs)).create().value();
auto sample = vbi::loan_pod_uninit<BallObs>(pub).value();
new (vbi::pod_ptr_mut<BallObs>(sample)) BallObs{/*...*/};
sample.user_header_mut().pub_ts_ns = vbi::now_boottime_ns();
iox2::send(iox2::assume_init(std::move(sample))).value();
```
