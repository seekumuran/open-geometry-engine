# Reliability, security and performance hardening (Milestone 8)

Targeted fixes for demonstrated defects, plus measurements. No redesign, no new dependency, no new authentication, policy or audit system. Everything was exercised on simulated
devices only; no physical hardware is involved anywhere.

## 1. Defects found and fixed

| # | Finding | Evidence | Fix |
|---|---|---|---|
| 1 | **The intermittent M4 UI test `survives a server restart` was a test synchronisation defect**, not a lifecycle defect. After `playback('end')` the server sends the new epoch's `state` frame first (so the client drops stale data) and the snapshot data frames after it; the test asserted the data the moment the state arrived. | Reproduced 2 times in 6 full runs (`Cannot read properties of undefined (reading 'messages')` at the last assertion); never in the file run alone; the server ordering is by design and documented in `recording_channel.cpp`. | The test now waits for the condition it asserts (the snapshot is in the store), with no sleep. Server unchanged. |
| 2 | `InspectorPanel` started a 1.2 s "copied" timer that was never cancelled: a setState after unmount, which surfaced as `ReferenceError: window is not defined` once the test environment was torn down. | 1 in 6 full runs, "Unhandled Errors" with 170/170 passing. | The timer is held in a ref and cleared on unmount. |
| 3 | The WebSocket transport had **no limit on connections**: every connection costs a socket, a sender thread and a session. The 5 s authentication timeout bounds how long, not how many. | Code review; `WsOptions` had no cap. | `max_connections` (default 64); further connections are closed at once with 1013. Test: `StudioWs.ConnectionsBeyondTheLimitAreRefusedAndCapacityIsReleasedOnClose`. |
| 4 | Live-analysis subscriptions are drained by the connection's sender loop, which skips draining while the client's socket is backed up. A slow client could therefore leave each live-analysis queue (256 deep) full of shared LiDAR blobs. | By construction: 256 x 230 KB ~ 59 MB per LiDAR topic per session. | Queue depth 64 (~15 MB per topic worst case) and `Session::pump_analysis()` keeps them drained even when the socket is throttled. Test: `Reliability.LiveAnalysisQueuesAreBoundedWhileNobodyDrainsThem`. |
| 5 | A recording analysis could not be cancelled: a server shutdown or a closed session had to wait for its message limit or 20 s time budget. | Code review. | `RecordingAnalysisOptions::cancel`; `Session::close()` sets it. A cancelled report says `truncation_reason: "cancelled"`. Test: `AnalysisRecording.CancellationStopsTheReadPromptlyAndSaysSo`. |
| 6 | **OGEN adapter misreported a cancelled call as a crash.** `Rpc::call` checked the cancel flag when a read found the pipe closed, but not when a write failed; a cancel (service shutdown) that terminated the child while a request was being written was reported as `ogen.crashed`. | `OgenService.ShutdownCancelsTheRunningCallAndSatisfiesEveryFuture` failed once in the full `ctest -j4` run and reproduced under load (12 parallel loops: several failures in ~100 s, `Which is: "ogen.crashed"`). | A failed write now reports `ogen.cancelled` when the call was cancelled (`ogen_pai.cpp`). Same load afterwards: 0 failures in 300 runs. |

Checked and left alone because the evidence says they are sound: pump / remove races (M6 fix, `AStalePollOfARemovedDeviceNeverFaultsOrFeedsItsReplacement`), bounded queues and drop
accounting, abrupt disconnects while streaming, server shutdown with live clients, authentication timeout, malformed and oversized frames, foreign origins, recording recovery, OGEN crash / hang /
flood / cancel handling (`OgenProcess.*`, `OgenAdapter.*`), geometry path confinement and tenant isolation (`GeometryLibrary.*`).

## 2. Security review

Reviewed: authentication, tenant isolation, policy and audit, WebSocket origin, token handling, geometry path confinement, OGEN invocation, resource limits, recording and analysis access.

* **Authentication / policy / audit:** every request goes through the existing `CredentialAuthenticator`, `PolicyEngine`, `AccessControl` and `AuditLedger`. Recording analysis uses `RecordingService::open`
  (`recording.read`, tenant check, audit); live analysis uses `TopicBus::subscribe` as the caller, so it sees exactly what that caller may subscribe to. Tested for another tenant, a role without grants,
  malformed ids and path-like ids (`IntelligenceGateway.*`, `Intelligence end to end`).
* **Origin:** an exact-match allow-list; a missing or foreign `Origin` closes the socket before any frame is honoured (`StudioWs.ForeignOriginIsRefused`). Non-browser clients must send an allowed `Origin`.
* **Limits:** inbound frames 1 MB, three malformed frames close the socket, text frames are refused, authentication within 5 s, now at most 64 connections, at most 32 devices per tenant, 48 live-analysis
  subscriptions per session.
* **Geometry / OGEN:** names are bare identifiers, paths are canonicalised under the geometry directory and symlinks refused; the OGEN executable comes only from configuration (never from a request) and is run
  with deadlines, output limits and a Job Object (unchanged).
* **Known limitations (not fixed, not new):**
  * **No TLS / Noise.** The server listens on 127.0.0.1 only and tokens travel in clear on the loopback interface. Do not expose it beyond the local machine.
  * **Bearer tokens** are printed to the server's standard output at start-up and carried in the URL fragment; they are signed with a per-process random key, expire (default 1 h) and cannot be revoked
    before expiry other than by restarting the server. Treat the server's console output as a secret.
  * The connection cap is global, not per source: a local process can occupy the 64 slots for the 5 s authentication window each. This is a denial of service by a process that already runs on the machine.
  * Analysis of a recording runs on the requesting connection's receive thread, bounded by 2 M messages and 20 s; it blocks that connection only.

## 3. Performance (Release -O3, 12 hardware threads, one machine; `cea-virtual-bench`, `cea-analysis-bench`, `cea-geometry-bench`)

**Measured bottleneck.** The pump thread is dominated by LiDAR scans: 10.5 ms per default 32 x 480 scan (15 360 rays), so 8 rovers use the whole 100 ms pump period (RTF 1.0). Drone / sensor fleets are
cheap (64 drones: p50 3.3 ms; 26 mixed devices: p50 23 ms). Recording adds no measurable pump cost and dropped 0 messages in every run. The recorder, the bus and analysis are not bottlenecks.

**Change.** `Environment::raycast` tested every shape for every ray, including divisions and square roots for shapes the ray never comes near. A conservative bounding-box pre-filter (reciprocal multiply,
bounds widened by 1e-7) now skips only shapes the ray cannot reach; shapes that pass use the unchanged exact tests. It is proven bit-identical to testing every shape
(`RaycastPrefilter.*`: 60 000 random, axis-parallel, almost-parallel and boundary rays on all presets, compared with `memcmp`).

| Measurement | Before | After |
|---|---|---|
| Street scene ray cast, controlled A/B in one process, alternating blocks (`RAYCAST` line of the bench; 3 runs) | 819 / 679 / 698 ns per ray (every shape) | 598 / 490 / 557 ns per ray (pre-filter): **1.25x to 1.39x faster** |
| Default LiDAR scan, separate runs | 10.5 ms | 8.2 ms in one quiet run; 10.2 to 14.3 ms in later runs |

The separate-run scan times are **not** a reliable improvement figure: the machine's load changed between runs (p99 pump spikes of 150 ms appeared in a contended run), which is why the in-process A/B
is the number to trust. The scan is still dominated by the per-shape loop; a real speed-up beyond ~1.3x needs a spatial index over the analytic shapes, which was not attempted.

Other measurements (unchanged code, for the record): imported meshes up to 100 008 triangles scan in 38 to 49 ms (`cea-geometry-bench`); analysis feeds 7 to 151 us per message and analyses a 134 MB recording in 0.34 s with
no measurable effect on the pump or the recorder (`cea-analysis-bench`). **Not measured:** Studio rendering frame rate (needs a real GPU browser session; headless software GL was only used for correctness checks).

## 4. Stress and fault tests added

`tests/robotics/reliability_test.cpp`: repeated device create / remove under a concurrently running pump (ids reused, registry and topics return to baseline, a stable device's sequence has no gap);
queue saturation with a never-draining `drop_oldest` and `reject` subscriber (bounded at every pump, every eviction counted, the fast subscriber loses nothing); a 4-minute simulated run (2 400 pumps,
~7 000 messages) that stays bounded, contiguous and byte-reproducible across two runs (the digest of every message); bounded live-analysis queues. Plus: connection cap, analysis cancellation (before, never, and
during), the existing M5/M6 failure tests, and the committed M5 `.cear` fixture. Fault injection is deterministic (seeded, schedule-driven); the churn test asserts invariants, never an interleaving.

## 5. Platforms, toolchain, sanitizers

| | |
|---|---|
| Built and tested here | Windows 11, LLVM-MinGW 20261117 (clang 23.1.6, UCRT), CMake 4.5.0-rc1, Ninja. `build/` Debug with **AddressSanitizer + UndefinedBehaviorSanitizer** (`-fsanitize=address,undefined`); `build-release/` `-O3 -DNDEBUG`. All targets compile with `-Werror` and a long warning list. |
| ThreadSanitizer | Not available with this toolchain (`BLACKBOX_ENABLE_TSAN=OFF`). The repository's CI defines a Linux clang TSan job; it was **not run** here. Concurrency tests were run under ASan/UBSan only. |
| Linux / macOS | The CloudCaisson repository's `ci.yml` (not part of this repository) has ubuntu-24.04 and macos-latest jobs; **no Linux or macOS environment is available here** (no WSL, no Docker), so Linux and macOS support of the CEA code is **not demonstrated**. The OGEN process adapter is Windows-only (Job Object); other platforms compile a stub that reports the adapter unsupported. |
| Missing / optional | OGEN 1.1.0 (optional; `OgenReal` runs only when `CEA_OGEN_EXE` is set, and needs an OpenGL-capable desktop session). IXWebSocket is fetched at configure time (or taken from `FETCHCONTENT_SOURCE_DIR_IXWEBSOCKET`). |

## 6. Known test flakes and operational recommendations

* The UI suite runs the C++ server (a sanitizer build) from vitest: under CPU contention a fixed-time expectation can fail. Fixed here: the M4 restart test and the Intelligence live test now wait for conditions.
  `FailoverRto` and `Scheduler.DecisionsStayFastAtScale` (CloudCaisson) are known to be sensitive to `ctest -j` load and pass alone.
* Run `ctest -j4`, not `-j8` (memory pressure). Treat sanitizer-build timings (latency, rates) as relative only; the server in a Debug build publishes well below its nominal rate.
* Keep the server on loopback; keep its console output private; restart it to revoke tokens.
* Budget about one pump-thread core per two default LiDARs at 10 Hz for a mixed fleet in a Release build; reduce LiDAR rays (`lidar.rings`, `lidar.h_res_deg`) before adding devices.
