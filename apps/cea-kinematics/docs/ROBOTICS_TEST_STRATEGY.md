# Robotics Studio: Test Strategy

## Validation classes
- **Software validation (possible now):** logic, protocols, parsing, math, UI behavior against simulators and recorded/synthetic data. Proves correctness against *our model* of the sensors only.
- **Hardware validation (blocked):** real LiDAR/GPS formats, noise, timing, drift, RF. Nothing may be reported as hardware-verified; hardware adapters ship flagged "unverified on hardware" until run on devices.

## Layers (GoogleTest, existing CMake/ctest, sanitizer presets apply)
1. **Unit:** geodetic<->ENU round trips, frame-tree transforms (known poses), point-cloud decode and limits, GPS sentence parse + checksum, time-sync estimator, log container read/write/index.
2. **Malformed-input/fuzz:** bad LiDAR/GPS packets yield `Issues`, never crash (mirrors the adapters bad-row contract); decoder size-limit tests.
3. **Simulators (seeded, deterministic):** rover on a known path with synthetic LiDAR (planes, cylinders, noise, dropouts); drone with synthetic GPS (circle, figure-8, fix loss, jumps). Ground truth enables error-bound assertions (e.g. trajectory within X m).
4. **Mock device comms:** loopback `wire` connections with injected latency, loss, reordering, disconnects (`chaos`/failpoint style).
5. **Record/replay:** record sim -> replay -> identical stream; seek correctness; golden files in `tests/robotics/fixtures`.
6. **Integration:** sim -> ingest -> bus -> recorder -> gateway -> test WebSocket client; authz denial paths; commands via saga/hitl.
7. **UI:** component tests plus headless-browser E2E on recorded data; screenshot comparison against the Foxglove reference once supplied; layout persist/restore.
8. **Performance:** point-cloud throughput/latency benchmarks in `bench/`.
9. **Security:** extend `redteam` with malformed-device and unauthorized-command cases.

## Exit criteria per milestone
Focused tests during development; full `ctest` on dev and tsan presets at milestone end; no existing test regresses.

## Milestone 3 addendum: what exists

* C++: `tests/robotics/*` (registry, telemetry, bus, simulators, manager, gateway frames/auth/commands) and
  `tests/studio/ws_integration_test.cpp` (real WebSocket client against the real transport: auth, streaming
  of LiDAR/GPS, policy denial, origin refusal, malformed/oversized/text frames, auth timeout, disconnect
  cleanup, shutdown with a live client).
* Frontend: vitest unit/component tests (protocol golden bytes and corruption, store/playback, connection with a
  fake socket incl. reconnect/backoff/timeouts, every panel, layout persistence) and an end-to-end suite
  (`ui/tests/server.integration.test.ts`) driving the real C++ server through the real TypeScript client stack.
* Not covered: a real browser's WebGL/canvas rendering in CI (checked manually with headless Chrome screenshots),
  TSan, Linux/macOS, any physical hardware.

## Milestone 4 tests

`tests/recording/` (recorder, player, service, gateway) use `MemoryFileSystem` fault injection (write budget, crash snapshots) and a
virtual playhead (`Player::tick(dt)`), so no assertion depends on sleeping. `StudioWs` adds record/list/open/replay and live-isolation tests
over a real socket. `ui/src/net/recording.test.tsx` covers parsing, store isolation, connection and components;
`ui/tests/recording.integration.test.ts` records to a real directory, restarts the server and replays (waits are poll-until, capped).

## Milestone 5 tests: virtual hardware

All deterministic: time moves only when a test passes a timestamp to `poll()`/`pump()` or steps the simulation; no assertion
sleeps. Sensor noise is a hash of (seed, sensor, timestamp), so repeated runs are byte-identical.

| Area | File | What it proves |
|---|---|---|
| Environment | `tests/robotics/virtual_sensor_test.cpp` | exact ray ranges, ground bands, all shape kinds, moving objects as a pure function of time, collision/world-bound queries, atomic object-spec validation |
| Vehicles | same | rover ramps, turns (v*omega), stops before obstacles and latches `blocked`; drone mode machine, orbit radius/speed |
| LiDAR | same | exact point positions on a known wall, horizontal/vertical FOV, range min/max, intensity range and scale, noise sigma, dropout rate, determinism per seed/timestamp, vehicle pose and moving-object effect, atomic config rejection |
| GPS / IMU | same | circle radius and period, noise sigma and mean, fix type/hdop/satellites, no-fix and invalid fixes, specific-force convention, centripetal acceleration, bias, linear drift, saturation, stuck sensor |
| Device framework | `tests/robotics/virtual_device_test.cpp` | factory rejects 26 invalid/incompatible/immutable specs with the right code; describe() identity/capabilities/config; atomic runtime config; time scale and pause; catalog discovery and registration; a custom sensor plugs in with no framework change; restart/remove lifecycle with subscriptions and audit; disconnect/reconnect without stale state; 6 devices pumped while being commanded from another thread |
| Fault injection | same | every fault kind's exact window, target and health; delay keeps timestamps/order and is bounded; loss is reproducible; **a fault never changes the noise of other samples**; status topic reports fault and recovery; 40 repeated fault/restart cycles leave no residue; schedule bound; command validation table (39 cases, every outcome acknowledged with text) |
| Communication | same | bounded queues under `reject` and `drop_oldest`; Studio create/configure/inject/restart/remove frames with policy, tenant isolation, strict config parsing, device limit and audit entries; malformed and spoofed messages refused |
| Recording | `tests/recording/virtual_recording_test.cpp` | several devices recorded at once and replayed byte for byte (LiDAR blobs, GPS, IMU, status), identity and sensor configuration in metadata, ordering/timestamps, faults + disconnect + delay + restart during recording replayed faithfully, live/playback switching in a session, tenant isolation |
| Studio over a socket | `tests/studio/ws_integration_test.cpp` | create, stream, fault, restart, remove and re-create a device over the real WebSocket; viewer refusals audited |
| UI | `ui/src/panels/DevicesPanel.test.tsx`, `net/connection.test.ts`, `store/telemetryStore.test.ts`, `protocol/protocol.test.ts` | panel behaviour and refusals, create/remove frames, resubscribe after re-create, no stale telemetry after removal, frame type numbers |

Mutation checks run for this milestone (nine deliberate, compiling breaks restored afterwards; each made a specific test fail): stale-subscription reuse in the
gateway, loss-decision direction, fault-target filter, delay ordering, backlog discard on reconnect, non-atomic config commit,
LiDAR FOV origin, IMU gravity sign, moving-object time.

Still not covered: a real browser's rendering/FPS, TSan, Linux/macOS, any physical hardware (virtual-device results say nothing about real sensors).

## Milestone 6 tests: geometry integration

Deterministic, no assertion on sleeping. Where a wait is unavoidable (a child process, a deadline) it is a condition-variable wait with an explicit bound.

| Area | File | What it proves |
|---|---|---|
| Mesh and BVH | `tests/geometry/mesh_test.cpp` | exact ray distances on a known box; edge, corner and near-vertex rays do not leak; **BVH == brute-force reference, bit for bit, on random scenes of 1-3000 triangles**; ties go to the lowest triangle; `blocked_xy` height band and plan distance (including a leaf mixing a floor and a wall triangle); `distance_to_point` exact and equal to brute force; content hash stable, sensitive, and equal to an independent Python implementation; repeated builds identical; every invalid-mesh code |
| STL | `stl_test.cpp` | binary and ASCII give the same mesh; unit conversion exact; the y-up frame is a proper rotation and z-up the identity; malformed binary and ASCII cases; 300 random corruptions never crash; limits apply to both encodings; **a real OGEN 1.1.0 export** (checked-in fixture) matches the document it was made from (bounds, volume, ray distance) |
| Manifest and library | `library_test.cpp` | round trip; 24 ambiguous, unsupported or malformed declarations refused (a scale that disagrees with the unit, axes that disagree with the frame, a missing frame, duplicate keys ...); every traversal, separator, drive-letter, long or empty name refused for both name and tenant; tenants isolated; a changed, truncated, missing or corrupted file refused (hash re-verified); a refused import writes nothing |
| Environment | `tests/robotics/geometry_integration_test.cpp` | a LiDAR on a mesh wall equals the same LiDAR on the same analytic box (also a full 32x480 scan over three boxes); mesh and analytic shapes coexist; a moving mesh follows its closed-form motion; a rover stops before a mesh wall and a low kerb is driven over; a mesh never changes a neighbouring sensor's samples (byte-identical GPS/IMU, byte-identical LiDAR with the mesh out of range) |
| Telemetry | same | `TriangleMesh` validation (tampering cases) and round trip, a hash lie rejected by the decoder; published at 0 s / 10 s / 20 s and again after restart and reconnect; a mesh above 200 000 triangles still serves sensing but is never published |
| Governance | same | load and list through the existing policy engine and audit ledger; viewer denied; other tenant sees nothing; refused traversal attempts audited; gateway create / list frames |
| OGEN adapter | `tests/geometry/ogen_test.cpp` | against a scripted peer: the exact PAI call sequence, request validation (no process started), about 28 malformed or lying responses, hang and crash at every step, oversize, cancellation, bounded queue and honest status; against a **real child process** (a fake `Ogen.exe`): success, silence, hang, crash, garbage, wrong id, flooding, cancel, and the child is gone afterwards |
| Real OGEN 1.1.0 | `OgenReal.*` (needs `CEA_OGEN_EXE`) | the SHA-verified released binary: create, parameter change, document, STL export (byte-identical to the fixture), import, ray, refusals, a 1 ms deadline killing the process, the service |
| Recording | `tests/recording/virtual_recording_test.cpp` | mesh topics replay byte for byte; a seek to any position restores exactly the latest mesh; recordings with and without geometry share one format |
| Socket and UI | `tests/studio/ws_integration_test.cpp`, `ui/src/**`, `ui/tests/geometry.integration.test.ts` | geometry over the real WebSocket and through the real `cea-geometry` tool; mesh decode, placement and toggle; strictly validated listing |

Mutation checks (12 deliberate, compiling breaks, restored afterwards; two survived the first round and were closed with new tests): an edge leak in the
ray test, BVH over-pruning, a reflected y-up mapping, a wrong inch factor, no hash verification, dots allowed in names, no height band, no OGEN version
gate, an inverted export-path check, no governed resolver in the gateway, no republishing, and a mesh that is not "bulky" for seeks.

Found by the end-to-end tests: **a pump iteration that outlives a device removal could fault the replacement device with the same id and feed it the old device's messages**
(`DeviceManager::pump`); fixed, with a deterministic regression test (`VirtualDevice.AStalePollOfARemovedDeviceNeverFaultsOrFeedsItsReplacement`).

## Intelligence (M7)

* `tests/analysis/analysis_test.cpp` (`blackbox_analysis_test`): statistics against hand-computed values, irregular and missing samples, trend and drift, correlation, every anomaly category with its explained fields, fault / recovery / availability, bounds, byte-identical repeat results, read-only recording analysis (including the committed M5 `.cear` fixture).
* `tests/recording/virtual_recording_test.cpp` (`IntelligenceGateway.*`): tenant-isolated live analysis, `recording.read` and tenant enforcement for recording analysis, byte-identical recordings with analysis running beside them, live analysis during playback.
* UI: `lib/analysis.test.ts`, `panels/IntelligencePanel.test.tsx`, and `tests/analysis.integration.test.ts` against the real server.
* `cea-analysis-bench`: engine cost, recording-analysis throughput and memory, impact on the pump and the recorder.
