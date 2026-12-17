# Intelligence: data science and engineering diagnostics (Milestone 7)

CEA-Kinematics-SWE can analyse its own telemetry, live or from a stored `.cear` recording: statistics, explainable anomaly detection and
engineering reliability metrics, shown in a compact **Intelligence** panel in the Studio. Nothing here is a new platform: it is a pure fold over
the existing `robotics::Message`, reading the existing bus and the existing recording format, behind the existing policy and audit boundary.

## 1. Boundaries

| Owner | Responsibility |
|---|---|
| CloudCaisson (reused) | `TopicBus` subscriptions and tenant filtering, `PolicyEngine` / `AccessControl` / `AuditLedger` (`recording.read`, `topic.subscribe`), the recording store |
| CEA `bb-analysis` (new, `src/analysis`) | statistics, detectors, engineering metrics, the JSON report |
| CEA gateway / Studio | frames `analyze` (28) / `analysis` (29); the Intelligence panel |

Not added: no database, no recording format, no message bus, no backend, no model, no cloud call. Results are computed on request and not stored.
Python is not used: the engine is C++20 like the rest of the tree.

## 2. Data flow

* **Recording analysis** (`analysis::analyze_recording`): the gateway opens the session through `RecordingService::open(principal, id)`, which already
  enforces `recording.read`, the tenant boundary and the audit entry, and reads messages in index order with `RecordingReader::read`. The file is only
  read (checksum-verified); nothing is written. Limits: 2 000 000 messages and a 20 s time budget; a report that hit one says so (`recording.truncated`).
* **Live analysis** (`analysis::LiveAnalysis`): subscribes to the topics the caller may see, as the caller (`TopicBus::subscribe`, `drop_oldest`, queue 256,
  at most 48 topics), so another tenant's devices are invisible by construction. It keeps rolling windows of the newest 4096 samples per channel, is drained by the
  connection thread (`Session::analyze` and `Session::drain`), and never runs on the pump thread.
* **Isolation:** analysis of a stored session runs outside the session lock, so a long analysis does not stall that client's live stream. Live and recording results
  are separate reports with `mode` `live` / `recording`; live analysis keeps showing live data while the same client replays a recording. A failure inside analysis
  becomes an `error` frame; it cannot reach the recorder, the player or the pump.

## 3. What is computed

**Statistics** (`stats.hpp`, deterministic, ignore non-finite values and report how many): mean, median, variance and standard deviation (Welford), min, max, p05 to p99,
moving average, covariance, Pearson correlation (nearest-time alignment for channels sampled at different rates), least-squares trend and standard error (centred time,
exact at epoch-scale timestamps), sampling rate and jitter, gap and missing-data analysis (`rate_stats`: missing, out-of-order and gap counts).

**Channels** are extracted from the schemas: `imu.ax..gz`; `gps.hdop`, `gps.satellites`, `gps.fix_type`, `gps.alt_m`, `gps.east_m`/`gps.north_m` (relative to the first fix);
`value` for scalars; `lidar.points`, `lidar.mean_range`, `lidar.min_range` for point clouds.

**Anomalies** (`Config` holds every threshold; the defaults are conservative engineering values, not tuned to a device). Each carries device, sensor (channel), device
timestamp, category, severity, measured value, expected range or threshold, a one-sentence explanation, and the number of consecutive samples of the episode.

| Category | Rule |
|---|---|
| `sudden_deviation` | modified z-score against the median / MAD of the preceding 64 samples exceeds 6 (floored so constant signals do not alarm) |
| `lidar_distribution` | the same on `lidar.mean_range`, threshold 10 |
| `persistent_bias` | mean of the newest 50 samples differs from the oldest 50 by at least 5 standard errors **and** 1 baseline sigma (IMU axes, scalars) |
| `imu_stuck` / `sensor_stuck` | 30 identical consecutive readings |
| `imu_saturation` | reading at or beyond the configured limit (16 g, 2000 deg/s) |
| `gps_degradation` | no fix, HDOP above 2.5, fewer than 6 satellites |
| `gps_jump` | consecutive fixes more than 50 m apart |
| `lidar_dropout` | a scan with fewer than half the recent median number of valid returns |
| `abnormal_latency` | receive time minus device timestamp above 250 ms |
| `message_loss` | gaps in the per-topic sequence numbers |
| `telemetry_gap` | no message for more than 5x the recent median period (and 0.5 s) |
| `device_health` / `device_restart` | health leaves `ok`; restart counter rises |

Consecutive samples of one condition are one **episode** (one record with `samples = n`), not n records; at most 1 000 episodes are listed (live: 200) and the rest are counted
in `anomaly_counts` and `anomalies_dropped`. Severity is `warning` or `critical` by how far past the threshold the value is; the rules are in `analyzer.cpp`.

**Engineering metrics:** telemetry rate, jitter and latency per topic; delivery ratio; per device: availability (share of the observed time the status said `ok` and running),
fault events with start, duration and recovery time (open faults are reported as open), restarts, the vehicle model's own collision counter, close-range LiDAR episodes (minimum
range below 1.5 m), delay-queue maxima; environment geometry present (name, triangles, hash) when the recording carries a `TriangleMesh`; recording quality (state, messages read
against expected, unreadable messages, messages dropped when it was recorded, recorder gaps).

## 4. Measured versus estimated

Every number is a direct measurement of the analysed messages, except those whose JSON name ends in `_estimate`, which the panel marks *est.*:
`drift_per_hour_estimate` (slope of the least-squares trend times 3600; meaningful only for a quantity that should be constant, so it is not reported for the vehicle's own
GPS position), `delivery_ratio_estimate` (messages seen against the number the median period predicts), and `sensor_stability_estimate` (one minus the share of samples inside
sudden, stuck or saturation episodes). The report says in its `basis` field that simulated telemetry says nothing about real-world sensor accuracy; no accuracy claim is made.

## 5. Determinism and bounds

The analyzer is a deterministic fold: the same messages in the same order give byte-identical JSON (tested, including across two reads of one recording and through the
WebSocket). Ordered containers and explicit sort keys are used throughout; `report()` has no side effects. Bounds: 200 000 samples per channel (recording) or 4 096 (live,
rolling), 512 channels, 256 topics, 1 000 anomaly episodes. A message that cannot be analysed is counted, never thrown.

## 6. Studio

`panels/IntelligencePanel.tsx`, available from the *Panels* menu (the default layout is unchanged). Sources: **Live** (auto-refreshing every 3 s, or on demand) and
**Recording** (pick a stored session, press Analyze). Sections: Summary, Anomalies, Channels (statistics, drift estimate, sparkline), Reliability, Telemetry, and Compare
(two recordings, with the change in every measured metric; estimates are flagged). The parser (`lib/analysis.ts`) refuses a malformed report whole.

## 7. Measured performance (`cea-analysis-bench`, Release -O3, 12 hardware threads)

| Measurement | Result |
|---|---|
| `Analyzer::feed`, per message | status 7 us, scalar 7 us, GPS 12 us, IMU 35 us, 14.5k-point LiDAR cloud 151 us (single thread) |
| `report()` for 1 290 messages and 16 channels | 3.7 ms; JSON 22 KB |
| Analysing a 60 s simulated recording of the real fleet (2 580 messages, 134 MB file) | 0.34 s (about 7 500 msg/s, 390 MB/s read); a repeat 0.32 s; identical JSON; working set 7 to 75 MB peak |
| Pump latency (3-device fleet, recorder attached) | p50 12.3 ms (baseline, first run), 9.7 ms with live analysis in a tight loop, 9.8 ms with recording analysis in a tight loop; recorder drops 0 in every case |

The pump numbers show no measurable slowdown from analysis; the baseline ran first and was slower, so the differences are noise, not a speedup. Analysis ran on another
thread, as in the server. These are one run on one machine.

## 8. Known limitations

* Detection rules are per-channel statistics. They find deviations from a signal's own recent behaviour; they cannot know whether a deviation is physically plausible, and a legitimate
  manoeuvre can look like a sudden deviation. `persistent_bias` suits stationary sensors; on a manoeuvring vehicle's IMU a sustained change in motion reads as bias.
* Status-based metrics (availability, fault duration, recovery) have the 1 Hz resolution of the status topic.
* `abnormal_latency` compares receive time with the device timestamp; the simulators share the host clock, so it measures pump and queue delay, not a network. On a heavily loaded
  or sanitizer build it correctly reports latency above 250 ms.
* Live analysis keeps only the newest window and its subscription queue holds 256 messages per topic; a client that never asks for a snapshot is drained by the connection thread.
* Recording analysis runs on the requesting connection's thread and is bounded by a message limit and a time budget, not run in a worker pool.
* Comparison is between two reports; there is no statistical test of whether a difference is significant.
* Not hardware validated: everything above was exercised on simulated devices and synthetic signals only.
