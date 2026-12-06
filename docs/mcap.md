# `vbi::mcap` & `vbi-bag` — MCAP v0 Recording, Replay & Export

`vbi::mcap` ([CMakeLists.txt](../libs/vbi_mcap/CMakeLists.txt)) is a C++17 chunked MCAP v0 library (`\x89MCAP0\r\n` framing, `Chunk`/`MessageIndex`/`ChunkIndex`, optional ZSTD compression via `VBI_MCAP_ENABLE_ZSTD=ON`, IEEE CRC-32, `Statistics`, `SummaryOffset`, `Footer`, and YAML profile parser) powering `vbi-bag` ([main.cpp](../tools/vbi_bag/src/main.cpp)).

## Design Overview

- **Zero-pollution native subscription**: `vbi-bag record` discovers/opens `iceoryx2` `Slice<uint8_t>` + `vbi::MsgHeader` services, reads `ServiceDescriptor` (`vbi.encoding`, `vbi.schema`, `vbi.schema_hash`), auto-embeds concatenated `ros2msg` schemas via `vbi::cdr::schema_text()`, and tracks sequence gaps per `(topic, source_hash)` stream (recording `vbi.source_hash` in MCAP channel metadata).
- **Timestamps (format v2)**: `log_time = now_boottime_ns()`, `publish_time = pub_ts_ns` (fallback `log_time` if `0`), while `sensor_ts_ns` and `trace_id` are preserved independently in the `vbi.msg_meta.v1` MCAP `Attachment` alongside `vbi.bag.format` (`format_version: "2"`) MCAP `Metadata`. Legacy v1 bags (missing `vbi.bag.format`) fall back to `msg.publish_time` for `sensor_ts_ns`.
- **Bounded queue, ZSTD chunks & split rollover**: Decouples IPC polling from disk I/O via a `--max-queue-bytes` FIFO (default 64 MiB), buffers records into `--chunk-size-bytes` chunks (`--compression none|zstd`, or `--unchunked`), and rolls parts (`_0.mcap`, ...) at `--split-bytes N`.

## Atomic Commit & Event Window Model

1. **Atomic `.partial` commit**: `vbi::mcap::Writer` streams records to `<output>.partial`, flushes `Chunk` + `MessageIndex` records, appends `DataEnd` (CRC-32 over `[0, data_end_offset)`), `Summary` (`Schema`, `Channel`, `ChunkIndex`, `Statistics`), `SummaryOffset`, `Footer`, `fsync()`s (with optional `--verify-on-close` full readback check), and atomically `rename()`s to `<output>`.
2. **Event pre/post window (`--event-before`, `--event-after`)**:
   - Subscribes to required topics and prints `event armed` to `stderr`.
   - Holds only the trailing `--event-before` seconds (capped by `--max-queue-bytes`) in RAM—no disk writes until triggered.
   - Triggered by `SIGUSR1` or a sample on `--trigger-topic`: freezes the pre-window, continues recording for `--event-after` seconds, sorts stably by `log_time`, and atomically commits `.mcap`.
   - Stopping via `SIGINT`/`SIGTERM` before trigger exits cleanly (`0`) with JSON `"status": "not_triggered"` and no output file.

## CLI Quick Reference

```bash
# Continuous recording by topic or YAML profile (supports --root-path, ZSTD chunks, & verify)
vbi-bag record --topic /vbi/ball_obs --topic /vbi/stereo_rgb --compression zstd --output run.mcap --duration 10
vbi-bag record --profile capture.yaml --chunk-size-bytes 4194304 --verify-on-close --output ./bags --split-bytes 268435456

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
