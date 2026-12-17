# CEA-Kinematics-SWE 0.1.0 (local release)

The robotics application layer of CloudCaisson: a software-simulated robotics workspace with a browser Studio. It runs entirely on one machine
with **no physical hardware**. The version is CloudCaisson's project version (`blackbox::kVersionString`); `cea-studio-server --version` reports it.

## What is in this release

| Milestone | Capability |
|---|---|
| M2 | device model, registry, telemetry schemas, topic bus, HAL, simulators, gateway contracts (all on CloudCaisson's policy engine and audit ledger) |
| M3 | `cea-studio-server` (loopback WebSocket) and the React / TypeScript / Three.js Studio: 3D point cloud, map, plots, raw messages, diagnostics, fault injection |
| M4 | persistent `.cear` telemetry recording and playback (format v1) |
| M5 | virtual hardware: rover, quadcopter and generic-sensor devices with LiDAR, GPS and IMU models, deterministic fault injection, device creation, configuration, restart and removal |
| M6 | geometry: validated STL import, BVH triangle meshes in the simulation, `TriangleMesh` telemetry, optional OGEN 1.1.0 process adapter (Windows) |
| M7 | Intelligence: statistics, explainable anomaly detection, reliability metrics over live telemetry and stored recordings, Studio Intelligence panel |
| M8 | reliability, security and performance hardening (connection cap, bounded queues, analysis cancellation, ray-cast pre-filter, OGEN cancellation fix) |
| M9 | this packaging: install rules, a launcher, package / smoke-test / uninstall scripts, deployment guide |

## Compatibility

* `.cear` recordings keep **format version 1**. Recordings written by the M5 commit open and replay unchanged (`MeshRecording.ARecordingWrittenByTheM5CommitOpensAndPlaysBackExactlyAsItDidThen`,
  `AnalysisRecording.ARecordingWrittenByTheM5CommitIsAnalysable`, with the committed fixture `tests/recording/fixtures/m5_2585a27.cear`).
* The WebSocket frame types 1 to 29 are unchanged in meaning since they were introduced; 26 and 27 (geometry) arrived with M6, 28 and 29 (analysis) with M7.

## Security boundary (read this before deploying)

* **Local use only.** There is no TLS and no Noise. The server binds `127.0.0.1` and accepts only allow-listed web origins; the launcher serves the UI on `127.0.0.1` too.
  Do not expose either port to a network, a container host network or a port forward. **Remote or multi-user deployment is not supported by this release** and would need transport security that does not exist yet.
* Bearer tokens (viewer and operator) are printed on the server's console, signed with a per-process random key, expire (default 1 hour, maximum 24) and cannot be revoked other than by restarting the server.
* The connection limit (64) is global, not per client.
* Everything is software simulation; nothing in this release has been validated against physical devices or real-world sensor accuracy.

## Known limitations

* Verified on **Windows 11 with LLVM-MinGW only** (see `docs/DEPLOYMENT.md` for the verification matrix). Linux and macOS builds are defined in the repository's CI but were **not** run for this release; ThreadSanitizer was not run.
* The OGEN adapter is Windows-only and needs an OpenGL-capable desktop session; other platforms keep the stub that reports it unsupported. OGEN is optional: everything else works without it.
* Packaged binaries are built without sanitizers; the test suites were run on both a sanitizer build and a Release build.
* Bit-for-bit reproducible builds are not claimed: the package manifest lists the SHA-256 of every shipped file so an installation can be verified, and dependencies are pinned and hash-verified.
* **Fixed in this release: IXWebSocket Windows request stall.** With two or more streaming clients, a Release-built server intermittently left a request unanswered for 5 s or more (the connection's read thread stayed blocked
  with the request bytes queued unread). Cause: the pinned IXWebSocket 11.4.6 makes server-side sends blocking, which makes our sender thread poll the same socket as the read thread. The fix is a one-line patch applied to the
  pinned source at configure time (`cmake/patch_ixwebsocket.cmake`; the archive and its checksum are unchanged; a different IXWebSocket version stops the build). Evidence: same-binary A/B, harness stalls 8 of 8 runs
  vs 0 of 8, UI integration suites 7-8 of 19 failing vs 19 / 19; regression test `ui/tests/ws-request-latency.integration.test.ts` (meaningful only against a Release server) and `scripts/ws_stall_harness.mjs`. The exact
  internal interleaving was not reconstructed, and only Windows was verified. Details: `docs/DEPLOYMENT.md` section 9.
* Known test flakes (CloudCaisson, unrelated to this application): `FailoverRto`, `Scheduler.DecisionsStayFastAtScale`, and several MVCC / deadlock stress tests in Release builds under load; they pass alone. See `docs/HARDENING.md` and `docs/DEPLOYMENT.md` section 8.
