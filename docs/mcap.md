# `vbi::mcap` & `vbi-bag` — MCAP v0 Recording, Replay & Export

`vbi::mcap` ([CMakeLists.txt](../libs/vbi_mcap/CMakeLists.txt)) is a self-contained C++17 MCAP v0 library (`\x89MCAP0\r\n` framing, IEEE CRC-32, `Statistics`, `SummaryOffset`, `Footer`, and strict YAML profile parser) powering the native `iceoryx2` CLI tool `vbi-bag` ([main.cpp](../tools/vbi_bag/src/main.cpp)).

## Design Overview

- **Zero-pollution native subscription**: `vbi-bag record` discovers/opens `iceoryx2` `Slice<uint8_t>` + `vbi::MsgHeader` services without creating mismatched attributes ahead of publishers, reads `ServiceDescriptor` (`vbi.encoding`, `vbi.schema`, `vbi.schema_hash`) from native `AttributeSet`, validates `MsgHeader`, and tracks per-stream sequence gaps.
- **Timestamps**: `log_time = now_boottime_ns()`, `publish_time = sensor_ts_ns` (or `pub_ts_ns` if zero, or `now_boottime_ns()`).
- **Bounded queue & split rollover**: Continuous mode decouples IPC polling from disk I/O via a `--max-queue-bytes` FIFO (default 64 MiB) and rolls parts (`_0.mcap`, `_1.mcap`, ...) when `--split-bytes N` is set.

## Atomic Commit & Event Window Model

1. **Atomic `.partial` commit**: `vbi::mcap::Writer` streams records to `<output>.partial`, appends `DataEnd` (IEEE CRC-32 over data section), `Summary` (`Schema`, `Channel`, `Statistics`), `SummaryOffset`, `Footer` (IEEE CRC-32 over summary section), flushes and `fsync()`s, verifies readability/CRCs via `vbi::mcap::Reader`, and atomically `rename()`s to `<output>`. Aborted or crashed runs never leave half-written `.mcap` files.
2. **Event pre/post window (`--event-before`, `--event-after`)**:
   - Subscribes to required topics and prints `event armed` to `stderr`.
   - Holds only the trailing `--event-before` seconds (capped by `--max-queue-bytes`) in RAM—no disk writes until triggered.
   - Triggered by `SIGUSR1` or a sample on `--trigger-topic`: freezes the pre-window, continues recording for `--event-after` seconds, sorts stably by `log_time`, and atomically commits `.mcap`.
   - Stopping via `SIGINT`/`SIGTERM` before trigger exits cleanly (`0`) with JSON `"status": "not_triggered"` and no output file.

## CLI Quick Reference

```bash
# Continuous recording by topic or YAML profile (supports --root-path for isolated IPC)
vbi-bag record --topic /vbi/ball_obs --topic /vbi/stereo_rgb --output run.mcap --duration 10
vbi-bag record --profile capture.yaml --output ./bags --split-bytes 268435456

# Event-triggered pre/post ring buffer (2s before, 3s after SIGUSR1 or trigger topic)
vbi-bag record --topic /vbi/ball_obs --event-before 2.0 --event-after 3.0 \
  --max-queue-bytes 67108864 --output event.mcap
vbi-bag record --topic /vbi/ball_obs --trigger-topic /vbi/rally_end \
  --event-before 5.0 --event-after 1.0 --output rally.mcap

# Inspect metadata, timestamps, channels, and sequence gaps
vbi-bag info run.mcap --json

# Replay onto native iceoryx2 services with rate scaling and topic remap
vbi-bag play run.mcap --rate 1.0 --remap /vbi/ball_obs:=/replay/ball_obs

# Slice, combine, or split MCAP files
vbi-bag extract --output slice.mcap --topic /vbi/ball_obs --start-nsec 1000 --end-nsec 2000 run.mcap
vbi-bag split --output ./parts/run --split-bytes 104857600 run.mcap
vbi-bag merge --output merged.mcap ./parts/run_0.mcap ./parts/run_1.mcap

# Export tabular CSV (decodes BallObservation3D / BallObservation256) and PPM/PGM images
vbi-bag export-csv --output ./csv_out run.mcap
vbi-bag export-image --output ./frames --topic /vbi/stereo_rgb run.mcap
```

### Profile YAML Subset (`--profile`)

```yaml
max_queue_bytes: 67108864
split_bytes: 0
event_before_sec: 2.0
event_after_sec: 3.0
trigger_topic: /vbi/trigger
topics:
  - name: /vbi/ball_obs
    required: true
    schema: vbi.control.BallObservation3D
    encoding: pod
  - {name: /vbi/stereo_rgb, required: false, schema: raw_image, encoding: rgb8}
```
