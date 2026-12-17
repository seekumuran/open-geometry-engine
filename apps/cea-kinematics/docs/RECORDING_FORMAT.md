# CEAREC v1: recording format, storage decision and playback model

This is CEA-Kinematics-SWE's own format. It is **not** ROS bag, MCAP or any other existing format, and no compatibility
with them is claimed or implemented.

## Storage decision

Recordings are written through CloudCaisson's `storage::lsm::FileSystem` abstraction (`DirectoryFileSystem` on disk,
`MemoryFileSystem` in tests, which supports a write budget and crash snapshots for fault injection) and checksummed with
CloudCaisson's `wire::crc32c`. One session is one append-only file `<session-id>.cear`.

Why not the LSM engine or `LogStorage` directly: telemetry is append-only, read back by time, and needs a per-message time index
and recoverable truncation; an LSM key space adds compaction write amplification for no benefit. We reuse the
filesystem, locking and checksum layers and add a purpose-built record format on top. Trade-off: the format is ours to maintain
and version, and the index is held in memory while a session is open (about 0.1 MB for 4.6k messages).

## File layout (little-endian)

```
header   16 B  "CEAREC" 0x1A 0x0A | u16 version(=1) | u16 flags | u32 reserved
records  ...   u32 payload_len | u8 type | payload | u32 crc32c(type || payload)
summary  1 rec type 5: topic table + totals          } written on a clean stop
index    1 rec type 6: (timeline_ns, offset, topic)  } one entry per message
footer   32 B  "CEAEND01" | u64 summary_offset | u64 index_offset | u32 crc32c(first 24 B) | u32 0
```

Record types: 1 session (id, label, tenant, wall-clock start), 2 topic definition (topic, schema, device id, frame id),
3 message (topic index, receive/device timestamps, sequence, metadata, binary payload), 4 gap (count of messages the recorder had
to drop and when), 5 summary, 6 index. Payloads are the existing binary telemetry encoding (point clouds are not re-encoded).
Records larger than 80 MiB are refused. Unknown versions are refused with a distinct error.

## Timeline

Every message is placed on a monotonic timeline: its receive timestamp, clamped so it never decreases. Device timestamps
are preserved in the payload but are never used for ordering (devices disagree and drift). Playback therefore replays
the order and spacing in which the gateway saw the data.

## Integrity and recovery

* Every record carries a CRC32C; the footer carries its own CRC.
* A finalized file is opened through the footer and index (fast). A bad footer or index falls back to a scan.
* A file with no valid footer (crash, power loss, disk full) is **recovered** by scanning records from the start and
  stopping at the first truncated or corrupt record. Everything before it is kept; the session is listed as `recovered`
  and a warning shows in the Studio. Recovered files are never silently presented as complete.
* A file that is empty, has a bad header or contains no usable records is refused (`corrupt`/`empty`) without crashing.

## Recorder behaviour

`Recorder::offer()` is called from the robotics-bus tap on the pump thread. It copies into a bounded queue and returns; it never
blocks on disk. A writer thread batches records, writes with `write_at`, and syncs periodically. When the queue is full the
message is **dropped and counted**; the writer later emits a gap record, so drops are visible in the file, the status and the UI
(`degraded`). A disk error moves the recorder to `failed` with the error text; the pump keeps running and live data is unaffected.
`stop()` drains the queue, writes summary/index/footer and syncs.

## Playback model

`Player` is a virtual playhead advanced by `tick(dt)` (no wall-clock reads, so it is deterministic and testable). It supports
play, pause, stop, seek, speeds 0.1x to 16x, step back/forward by message time, jump to begin/end, and end-of-recording. A
seek increments an **epoch** and emits a snapshot: the latest messages per topic at or before the target time (up to 60 for an ordinary
topic, exactly 1 for a *bulky* schema: `PointCloud`, `CameraFrame` and, since M6, `TriangleMesh`; a static environment mesh is republished
every 10 s, so a seek anywhere in a recording restores exactly the latest mesh). The sink may
refuse a message (backpressure); the player then holds its position and retries, and never skips.

Playback is per client session. Messages replayed to a client are tagged `source=recorded`, keep the original in
`origin_source`, and carry the session id and epoch. While a client is in playback the gateway withholds live data from it.
A `state` frame announcing a new epoch always precedes that epoch's data, and the UI discards any frame whose recording or
epoch does not match, so switching live/playback/seek cannot show stale or duplicated messages.

## Wire frames (gateway types 16 to 23)

recordStart, recordStop, listRecordings, recordings, openRecording, closeRecording, playback, state. 64-bit nanosecond
values travel as decimal strings in JSON. Session ids must match `rec-YYYYMMDD-HHMMSS-mmm`; anything else is refused before
any filesystem access (no path separators, no `..`). Clients never see server filesystem paths.

## Security

Policy actions `recording.manage` (start/stop; operator only), `recording.read` (list/open) and `recording.play` are checked on
every frame; start, stop and open are written to the audit ledger; sessions are tenant-scoped. Limitations: recordings are
not encrypted at rest; a user with filesystem access can read or alter them (CRC detects accidental corruption, not tampering);
there is no retention or quota policy beyond free disk space.

## Measured performance (`cea-recording-bench`)

Hardware: Intel Core i5-12450H (12 threads), 15.7 GB RAM, Windows 11, internal SSD (model not recorded).
Build: **Debug (`-g`) with ASan, LLVM-MinGW**. These numbers are pessimistic; no Release run was made.

| Metric | Result |
|---|---|
| Unthrottled overload (20,000 scalar + 300 clouds of 224 kB offered in 7.1 s) | 4,653 written, 15,647 dropped and counted |
| Sustained write throughput | 239 msg/s, 3.4 MB/s (file 65.3 MB) |
| `offer()` latency (pump-thread cost) | p50 1.3 us, p99 79.2 us, max 975 us |
| Disk `write_at` latency | max 7.76 ms; queue peaked at 4096/4096 (full) |
| Paced 10 Hz x 2 topics for 10 s | 200 written, 0 dropped |
| Open finalized session (4,653 msgs) | 14.8 ms |
| Replay throughput | 868 msg/s, 12.0 MB/s |
| Seek (index lookup + snapshot of every topic) | p50 31 ms, p95 38 ms, max 58 ms (200 seeks) |
| Peak working set | 350 MB (unchanged by opening a session) |

The overload row deliberately exceeds capacity to show that drops are reported, not hidden. It does not mean 239 msg/s is the
ceiling of a Release build on realistic loads. Replay was run against an in-process sink, not through a browser.

## M6 note: geometry in recordings

Imported environment geometry (schema `TriangleMesh`, topic `/<device>/environment`, see [GEOMETRY_INTEGRATION.md](GEOMETRY_INTEGRATION.md)) is an
ordinary topic of an ordinary recording: no format change, `kFormatVersion` is still 1, and the recorder sources were not touched in M6. The
only recording-side change is one schema name added to the player's "bulky" rule above. Recordings made before M6 contain no such topic and
open exactly as before (covered by `MeshRecording.RecordingsWithAndWithoutGeometryUseTheSameFormatAndBothOpen`).
