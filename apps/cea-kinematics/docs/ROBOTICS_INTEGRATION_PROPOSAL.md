# Robotics Studio: Integration Proposal (for approval)

Principle: additive modules; no change to existing module behavior. New code sits beside `adapters`, `wire`, `storage` and reuses them. Dependencies point one way: robotics -> core, never reverse.

## New components
| Component | Location | Notes |
|---|---|---|
| `bb-robotics` core | `src/robotics`, `include/blackbox/robotics` | Message types (PointCloud, GpsFix, Pose, Transform), frame tree, geodetic math, time-sync. No new deps. |
| Device registry | `bb-robotics` + `contracts` schema | Device type/ID/topics; persisted in existing SQL engine. |
| Robot adapters | adapters-style (`lidar`, `gps`) | Conform to `Adapter` for scalar/diagnostic fields; large payloads use a separate binary message path (do **not** widen `Record`). |
| Recorder/Player | `bb-robotics` | Append-only chunked log with time index (MCAP-like, own simple format; optional MCAP import/export later for Foxglove-tool interop). Scalars also exported via existing Parquet. |
| Gateway | `bb-gateway` | HTTP + WebSocket over the existing socket layer; serves UI assets and streams topics; authenticates via `policy` Principals. RFC 6455 + SHA-1 would be written in-tree (no-deps principle) [decision needed]. |
| Simulators | `src/robotics/sim` | Rover+LiDAR, drone+GPS, seeded/deterministic; use the same ingest path as hardware. |
| Studio UI | `ui/` (new) | See below. |
| CLI | `blackbox robotics ...` | register, record, play, sim, inspect. |

## Data flow
```
Device | Simulator --wire/serial--> Device adapter --> Ingest (validate, time-sync)
   --> Topic bus --+--> Recorder --> log files (+ Parquet for scalars)
                   +--> Gateway (WS, authz) --> Studio UI panels
Studio UI --command--> Gateway --> policy/hitl --> saga(command) --> Device
Playback: log --> Player (clock, seek) --> Topic bus   (same path as live)
```

## UI architecture
- Dockable, resizable, tabbed panel tree with JSON layout save/load; top nav + toolbar; one shared playback clock driving a global timeline.
- Panels: 3D (point cloud, frames, trajectory, GPS track), Camera, Diagnostics, Plot, Raw Message Inspector, Playback.
- Recommended stack (**needs approval**, first JS stack in repo): TypeScript + React, Three.js, a docking library (flexlayout-react or rc-dock), uPlot; all vendored/bundled. Alternative: C++ ImGui desktop app (no web deps, weaker Foxglove fidelity).
- Fidelity to Foxglove cannot be verified until the reference is supplied.

## Security
Per-device Ed25519 identities (`hitl`/`credentials`); Noise XX transport before any non-localhost exposure (design exists, implementation unverified); topic-level RBAC/ABAC; commands and program uploads gated by `hitl` and recorded in `ledger`; bounded decoders (max message/point counts, like `frame_decoder`); strict CSP, no third-party CDNs; recordings contain location data and are sensitive.

## Phasing
M2 core types, frame tree, geodetic math, time-sync. M3 simulators. M4 recorder/player + CLI. M5 gateway. M6 UI shell (layout, timeline). M7 panels. M8 registry/config/commands. M9 hardware adapters (unverified until hardware exists).

## Risks
1. No reference UI supplied: fidelity unmeasurable. 2. Foxglove-parity UI is the largest effort and a new stack. 3. In-tree WebSocket/SHA-1 vs "no deps". 4. Point-cloud bandwidth (e.g. 100k pts x 10 Hz) needs binary frames and downsampling. 5. Real LiDAR/GPS formats unknown; simulators may diverge from hardware. 6. Time sync and drift untestable without hardware. 7. Windows UCRT toolchain limits native libs. 8. Scope creep into core.

## Milestone 5 addendum: what was integrated

Reused: PolicyEngine (every create/configure/command/remove is authorized and audited), AuditLedger, TopicBus bounded queues and taps, the `.cear`
recorder/player, the gateway and WebSocket transport, the parent CMake/ctest. Added inside `software/` only: virtual environment, sensors,
vehicles, faults, device factory/catalog, Studio Devices panel, tests and benchmark. No second transport, recorder or registry was created.
