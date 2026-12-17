# Robotics Studio: Architecture Audit (Milestone 1)

Status: audit only, no source modified. **[V]** = verified in repo (file cited); **[A]** = assumption.

## 1. Current CloudCaisson architecture [V]
- Strict C++20, CMake presets + Ninja, GoogleTest (`tests/*`), ASan/UBSan/TSan CI (`.github/workflows/ci.yml`). Python 3.10+ only for `bb_lm`, chaos, tools (`python/`). No runtime deps by design (README, ARCHITECTURE.md "Principles").
- Modules (`src/`, `include/blackbox/`): contracts, wire, control (Raft/SWIM), sched, storage (WAL, MVCC, LSM, SQL, CDC, Parquet, Iceberg), saga, workflow, adapters, policy, nl2sql, hitl, ledger, runtime, agent, chaos, redteam, finops, cli.
- Wire: CloudCaisson-RPC, 24-byte header, CRC32C, multiplexed streams, credit flow control, heartbeat, goaway (`include/blackbox/wire/frame.hpp`); async reactor `net_iocp.cpp` / `net_posix.cpp`; `wire::Server` in `connection.hpp`.
- Ingestion seam: `adapters::Adapter` -> `Record` (flat name/value map) + `Issues` (`source.hpp`); `sensor.hpp` (CSV telemetry, exact Decimal) already conforms; `workflow::ComputedMetricWorkflow` is generic over `Adapter`.
- Governance: `policy` (`Principal`, RBAC+ABAC, `RpcGuard` on every RPC, `sql_guard`), `hitl` (Ed25519 approvals), `ledger` (Merkle audit).
- Storage outputs: CDC (`cdc.hpp`), Parquet writer/reader, Iceberg snapshots.
- CLI: `blackbox` (`src/cli`: plan, validate, inspect, metrics, nse).
- Transport security: Noise XX **design** in `docs/design/transport-security.md`; ARCHITECTURE.md "External dependencies" says TLS "not yet integrated". Noise implementation status not verified [A: unimplemented].

## 2. Not present [V by search]
- **No frontend of any kind**: no html/js/ts/css/tsx tracked files (`git ls-files`). No HTTP/WebSocket layer found.
- No mentions of Foxglove, OGEN, LiDAR, MCAP, ROS, GPS, point cloud or coordinate frames in the repo.
- **The Foxglove Studio reference was not supplied in the repo or this session**; "closely reproduce" cannot be scoped until it is (screenshots/video).
- **OGEN is not in this repo**; its export formats/interfaces are unknown.
- No device registry, command channel, time-sync, recording/playback, or binary-blob message types.

## 3. Reuse map
| Need | Reuse | Gap |
|---|---|---|
| Hardware/telemetry transport | `wire` streams, flow control, heartbeat | Needs message schema + topic layer; a browser can't speak raw RPC |
| Ingestion/validation | `Adapter`/`Record`/`Issues`, sensor adapter pattern | `Record` is flat scalars: no arrays/blobs (point clouds) |
| Scalar telemetry storage | SQL engine, LSM, Parquet export, CDC | Not suited to multi-MB point clouds or time-seek |
| Device registry/config | `contracts` (strict JSON/YAML), `sched`, SWIM membership | Device-type contract schema |
| Commands | `saga` (idempotent, replayable), `hitl` approval | Command semantics |
| AuthN/Z, audit | `policy` RpcGuard, `ledger` | Per-device/topic attributes |
| Recording/playback | WAL/LSM concepts; `chaos` determinism style | New indexed log container + reader |
| Diagnostics/metrics | `finops` metering, SWIM telemetry | Domain diagnostics (GPS fix, LiDAR rate) |
| UI/visualization | none | Entire frontend |
| Test infra | GoogleTest, fixtures, `chaos` simulators | Robot simulators |

## 4. Missing capabilities
- Rover: LiDAR packet/PointCloud decode, point-cloud storage/downsampling, TF-style frame tree, sensor diagnostics (rate, dropouts, range stats).
- Drone: NMEA/UBX or MAVLink GPS ingest, geodetic<->local ENU conversion, trajectory reconstruction, fix/HDOP/satellite diagnostics.
- Shared: device registration, timestamp sync (clock offset/drift), recording/playback with seek, config/program upload, simulated devices, HTTP/WebSocket gateway.

## 5. Unresolved questions
1. Foxglove reference assets? 2. OGEN output formats; can it emit sim data? 3. Actual LiDAR model and GPS protocol? 4. Browser UI vs desktop shell? 5. Is a JS/TS toolchain approved (first non-C++/Python stack)? 6. Is Noise/TLS implemented (needed before remote devices)? 7. Windows UCRT MinGW dev environment limits native deps.

## Milestone 5 addendum: virtual hardware layering (implemented)

The HAL (`DeviceAdapter`) is unchanged in shape; `SimulatedDevice` now composes `Environment` (world state), `Vehicle` (device state),
`SensorModel`s (measurement) and `Faults` (deterministic windows), and the `DeviceManager` gained `restart()`/`remove()`. The telemetry
schemas, recorder, gateway transport, policy and ledger are the existing CloudCaisson-side components, reused unchanged except for the small
additions listed in [VIRTUAL_DEVICES.md](VIRTUAL_DEVICES.md) (bus `remove_device_topics`, gateway `create_device`/`remove_device`, `SensorKind::status`).
Nothing in this layer is validated against physical hardware; a future physical adapter would implement the same `DeviceAdapter` interface.
