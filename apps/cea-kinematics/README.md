# CEA-Kinematics-SWE

CloudCaisson Robotics Studio: the robotics extension of CloudCaisson for an agricultural rover (LiDAR)
and a drone (GPS), plus **CEA-Kinematics Studio**, a dockable web workspace over it. It is an extension,
not a fork: CloudCaisson stays the parent build and this project reuses its `adapters`, `policy` and
`ledger` modules.

![CEA-Kinematics Studio at 1600x900](assets/studio-1600x900.png)

The workspace keeps the structure and visual language of a Foxglove Studio reference session (a third-party screenshot
that is not distributed in this repository): compact toolbar, edge-to-edge panels without tab strips, a full-width playback
bar. The camera panel was removed; the freed space goes to a larger 3D viewport. Captures at both sizes:
`assets/studio-1000x655.png`, `assets/studio-1600x900.png`.

*Everything in these screenshots is simulated. This software has **not** been connected to or validated against the physical
rover and quadcopter prototypes documented in [`../hardware/`](../hardware/), and no real hardware protocol is assumed.*

> **Build requirement.** This directory is an extension of [CloudCaisson](https://github.com/seekumuran/cloudcaisson) and
> builds only as part of a CloudCaisson checkout: see [`../docs/CLOUDCAISSON_INTEGRATION.md`](../docs/CLOUDCAISSON_INTEGRATION.md).
> The milestone numbers below come from the project's development history in that repository.

## Status

| Milestone | Content | State |
|---|---|---|
| 2 | device model, registry, telemetry, topic bus, HAL, simulators, gateway contracts | done |
| 3 | WebSocket Studio server, React/TypeScript/Three.js Studio UI, fault injection, reference-driven visual rework, camera panel removed, street-scene LiDAR, typography/appearance pass | done |
| 4 | persistent `.cear` telemetry recording and playback | done |
| 5 | **virtual hardware**: reusable environment, configurable LiDAR/GPS/IMU models, rover/drone vehicles, deterministic fault injection and recovery, device creation/configuration/restart/removal, Studio *Devices* panel | done |
| 6 | **OGEN geometry integration**: validated STL import with an explicit unit / frame manifest, BVH triangle meshes in the robotics environment (LiDAR, vehicles), `TriangleMesh` telemetry in the Studio, governed through CloudCaisson policy and audit, and an optional OGEN PAI process adapter | implemented and tested |
| 7 | **Intelligence**: statistics engine, explainable anomaly detection, reliability metrics over live telemetry and stored `.cear` recordings (read-only), Studio *Intelligence* panel (`docs/INTELLIGENCE.md`) | implemented and tested |
| 9 | **Release & deployment**: install rules, `cea_launch.py` / `package.py` / `smoke_install.py` / `uninstall.py`, static MinGW runtime, `--version`, deployment guide (`docs/DEPLOYMENT.md`), release notes (`RELEASE_NOTES.md`) | implemented and tested |
| 8 | **Reliability and security hardening**: stress and fault tests, sanitizer runs, security review, IXWebSocket non-blocking-send patch with a Release regression test (`docs/DEPLOYMENT.md` section 9) | implemented and tested |
| later | real hardware adapters, TLS/Noise transport | not started; nothing is validated on physical hardware |

## Layout

| Path | Contents |
| :--- | :--- |
| `include/blackbox/robotics/`, `src/robotics/` | device model, access (policy + audit seam), registry, telemetry, bus, HAL, manager, simulators |
| `include/blackbox/gateway/`, `src/gateway/` | frame contract, authenticator, session, gateway |
| `src/studio/` | `cea-studio-server`: dev stack + WebSocket transport (IXWebSocket) |
| `ui/` | the Studio web app (React, TypeScript, Three.js, uPlot, flexlayout) |
| `tests/robotics/`, `tests/studio/`, `ui/src/**/*.test.*`, `ui/tests/` | C++ unit/integration tests; frontend unit and end-to-end tests |
| `docs/` | audit, integration proposal, test strategy, `UI_ARCHITECTURE.md`, `RECORDING_FORMAT.md`, **`VIRTUAL_DEVICES.md`** (virtual device architecture, configuration, fault injection, performance), **`GEOMETRY_INTEGRATION.md`** (OGEN geometry: contract, manifest, adapter, security, performance) |
| `include/blackbox/geometry/`, `src/geometry/` | triangle meshes + BVH, STL reader, geometry manifest and confined geometry directory, the optional OGEN PAI adapter, the `cea-geometry` tool |
| `include/blackbox/analysis/`, `src/analysis/` | the Intelligence engine (`bb-analysis`): statistics, anomaly detectors, engineering metrics, live and recording sources |
| `bench/` | `cea-recording-bench`, `cea-virtual-bench`, `cea-geometry-bench`, `cea-analysis-bench` |
| `scripts/` | release tooling: `cea_launch.py` (run), `package.py` (zip + manifest), `smoke_install.py` (clean-install test), `uninstall.py`, `ws_stall_harness.mjs` (WebSocket request-latency diagnostic) |
| `assets/` | captures of the running Studio (simulated data) |
| `cmake/` | pinned IXWebSocket dependency and its patch, `cloudcaisson-hook.patch` (connects this directory to a CloudCaisson checkout) |

## Build

From a **CloudCaisson checkout** that has this repository attached (one-time hook and exact steps: [`../docs/CLOUDCAISSON_INTEGRATION.md`](../docs/CLOUDCAISSON_INTEGRATION.md)). There is no separate configure step for this directory:

```sh
cmake --preset dev -DCEA_KINEMATICS_DIR=<path to cea-kinematics>   # ASan + UBSan; fetches IXWebSocket (hash-pinned)
cmake --build build --target cea-studio-server blackbox_robotics_test cea_studio_integration_test
cd <cea-kinematics>/software/ui && npm ci && npm run build   # type-check + production bundle
```

`-DCEA_BUILD_STUDIO_SERVER=OFF` skips the server (and the IXWebSocket download); the robotics libraries and their tests
still build. Node 20+ is needed for the UI (developed on Node 24).

## Run the Studio locally

```sh
# 1. server (loopback only). Prints one JSON line with the port and the two tokens.
./build/CEA-Kinematics-SWE/src/studio/cea-studio-server --port 8765

# 2. UI
cd software/ui && npm run dev          # http://127.0.0.1:5173

# 3. open (token = "operator_token" or "viewer_token" from step 1; the fragment never reaches a server)
http://127.0.0.1:5173/#token=<TOKEN>&url=ws%3A%2F%2F127.0.0.1%3A8765%2F
```

Or open `http://127.0.0.1:5173/` and paste the URL and token into the Connect dialog. The server starts the
simulators itself: `rover-1` (LiDAR), `drone-1` (GPS + IMU) and `sensor-1` (scalar).
Use an **operator** token to try the Diagnostics fault-injection buttons; a **viewer** token is refused (and
audited). `cea-studio-server --origin <url>` allows another web origin; `--token-ttl-seconds N` sets expiry.
Running the simulators without the UI is just the server; there is no separate simulator process.

## Recording and playback

Operators press **Rec** in the toolbar to record all live topics to `<recordings-dir>/<session>.cear` (server flag
`--recordings-dir`, default `cea-recordings` in the server working directory), **Stop** to finalize. **Recordings** lists stored sessions (duration,
messages, size, drops, `recovered` flag) and **Open** switches only this client to playback: PLAYBACK chip, play/pause/stop,
step, jump, 0.1x-16x speed, seek slider, recorded timestamp and duration; **LIVE** returns to live. Format, recovery rules,
isolation model, security and measured performance: [docs/RECORDING_FORMAT.md](docs/RECORDING_FORMAT.md).
Screenshots: `assets/studio-recording.png`, `assets/studio-recordings-menu.png`, `assets/studio-playback.png`.
Benchmark: `build/CEA-Kinematics-SWE/cea-recording-bench`.

## Test

```sh
ctest --test-dir build -R "Robotics|Virtual|Gateway|StudioWs|Recording" --output-on-failure   # C++: 88 robotics/gateway/virtual + 46 recording + 17 Studio socket tests
cd software/ui
npm run typecheck && npm test                      # frontend unit + component tests (jsdom), 128 tests
npm run test:integration                           # 13 tests (incl. record/restart/replay): TS client stack against the real C++ server binary
```

The integration suite looks for the server at a path from the old single-repository layout: set
`CEA_STUDIO_SERVER=<cloudcaisson>/build/CEA-Kinematics-SWE/src/studio/cea-studio-server` (and `CEA_GEOMETRY_TOOL`) and **skips with a warning if it is not built**. TSan is Linux/macOS only and has
not been run on this Windows machine.

## Virtual hardware (Milestone 5)

An engineer can create virtual devices, configure their sensors, operate them in a simulated environment, inspect telemetry,
inject faults, recover devices, record sessions and replay them in the Studio, **with no physical hardware**. Full
description, configuration reference and measured performance: [docs/VIRTUAL_DEVICES.md](docs/VIRTUAL_DEVICES.md).

* **Devices**: a virtual rover (LiDAR, vehicle that drives and refuses to enter obstacles) and a virtual drone (GPS + IMU,
  flight modes landed/takeoff/orbit/hover/landing), plus a scalar sensor. Created through one validated factory (`create_virtual_device`);
  bad, incompatible or creation-only-at-runtime configuration is rejected explicitly and applies nothing. Up to 32 per tenant.
* **Environment**: `street` (the original scene), `open_field`, `obstacle_course`, `empty`, plus custom boxes/cylinders/spheres;
  moving objects; the LiDAR is ray-cast from the rover's pose into it, nothing is drawn by the frontend.
* **Sensors** (modular `SensorModel`s, pure and seeded): LiDAR (FOV, resolution, rings, range limits, intensity, noise, dropout),
  GPS (rate, noise, accuracy, fix type, loss/invalid fixes), IMU (specific force and rate, noise, bias, drift, saturation, stuck).
  Existing telemetry schemas and the xyzi point-cloud format are unchanged.
* **Faults** (deterministic, reproducible): sensor dropout, GPS signal loss, LiDAR interruption, IMU failure, invalid readings,
  telemetry delay and loss, link drop, restart; they show in device health, telemetry, the per-device `/status` topic,
  recordings, playback and the Studio.
* **Studio**: Panels > **Devices** (list with VIRTUAL badge, capabilities with measured rates, device-reported status, start/stop/restart/reconnect/remove,
  fault injection, sensor configuration, create form). The default layout is unchanged.
* **Recording**: the existing `.cear` recorder and player, unchanged; the new tests record several devices, faults and recoveries and replay them.

```sh
./build/CEA-Kinematics-SWE/src/studio/cea-studio-server --port 8765      # rover-1, drone-1, sensor-1 are virtual devices
./build-release/CEA-Kinematics-SWE/cea-virtual-bench                      # sensor, fleet and recording benchmark (release preset for numbers)
```

Screenshots: `assets/studio-devices.png`, `assets/studio-devices-fault.png`.

**Not done / not claimed**: no physical hardware was used, no hardware protocol is assumed, the sensor models are idealised, and rendering was measured only in headless Chrome.

## Geometry integration (Milestone 6)

[OGEN](https://github.com/seekumuran/open-geometry-engine) (audited at v1.1.0, commit `47e427c`; PAI behaviour verified against the SHA-checked **released** 1.1.0 binary)
builds the CAD geometry. CEA-Kinematics-SWE consumes it: robotics environments, triangle-mesh collision and ray casting, LiDAR, vehicles, telemetry, the Studio,
recording and playback stay here, and CloudCaisson stays the authority for policy, audit, storage and transport. CEA depends on OGEN; OGEN knows nothing about CEA.
OGEN is **not linked** (its release is an MSVC C++ ABI and this build is LLVM-MinGW), **not vendored** and **not required**.
Full description, the coordinate contract, the manifest, the adapter's safety properties, measurements and limits: [docs/GEOMETRY_INTEGRATION.md](docs/GEOMETRY_INTEGRATION.md).

* **Stage 1, files (works without OGEN):** `cea-geometry import` validates an STL (binary or ASCII), requires an explicit `--unit` and `--frame` (nothing is guessed),
  converts to metres / ENU, and writes `<name>.stl` + a manifest with the declared conversion, the OGEN document reference and a content hash into a confined, per-tenant
  geometry directory (`cea-studio-server --geometry-dir`). A device is created with `environment.mesh=<name>`; its LiDAR and its rover then interact with the mesh through the
  existing `Environment` interface (BVH, deterministic). The mesh is streamed as a `TriangleMesh` topic and drawn in the 3D panel (toggleable); recordings replay it, and a seek restores it.
* **Stage 2, optional OGEN adapter:** `cea-geometry ogen-build` (or `geometry::OgenService` in the server, `--ogen-exe` / `CEA_OGEN_EXE`) starts the released `Ogen.exe` per request through its
  documented PAI protocol (JSON-RPC over stdio), builds a part from an `ogen-cad` document, exports STL and imports it through the same Stage 1 path. Workers, deadlines, size limits,
  response validation, process containment and cleanup are in place; the Studio shows OGEN as "not configured / executable present, not running / failed", never as "running".
* **Governance:** every load and listing goes through the existing policy engine and audit ledger (`geometry.load`, `geometry.read`), the tenant comes from the authenticated principal, names are bare identifiers, and the geometry directory is the only place files are resolved.

```sh
./build/CEA-Kinematics-SWE/src/geometry/cea-geometry import walls.stl --geometry-dir cea-geometry --tenant studio --name walls --unit mm --frame z-up
./build/CEA-Kinematics-SWE/src/studio/cea-studio-server --port 8765 --geometry-dir cea-geometry [--ogen-exe C:/path/to/Ogen.exe]
# Studio: Panels > Devices > + Virtual device > geometry: walls
```

**Not claimed:** no physical hardware; OGEN support is Windows-only and was verified on OGEN 1.1.0 only; the sensors still model our assumptions; the large-scene numbers in the document are the measured ones, not extrapolations.

## What is simulated

Generated by `include/blackbox/robotics/sim.hpp` from `environment.hpp`, `vehicle.hpp` and `sensors.hpp`: by default a deterministic ray-cast scan
(32 rings x 480 steps, about 14k returns per scan, with per-point intensity) of a made-up street (road with dashed lane paint, pavement, grass,
buildings, parked cars, trees, poles and a moving lead car; not a model of any real LiDAR or place), a GPS circle with
optional signal loss and an IMU consistent with it (body-frame specific force), and a sine-wave sensor. Every message is tagged `source=simulated` and
the UI shows that tag. Generic `CameraFrame` telemetry (validation, constructors) is still supported in the library for
future devices, but nothing produces or displays camera frames today.
There is no "mock", "recorded" or "hardware" data yet; the badges exist so those sources can never be mistaken
for each other.

## Known limitations and outstanding work

* **Virtual-device limits (M5)**: the LiDAR scan runs on the single pump thread (about 10 ms per default scan in Release, so roughly 7-8 default LiDAR rovers
  at 10 Hz per pump thread; no parallel polling). One recorded mixed-fleet benchmark run showed a 126 ms max pump time that was **not repeated**, so it is an
  observation, not a conclusion. Rendering was measured once in headless Chrome. Details: [docs/VIRTUAL_DEVICES.md](docs/VIRTUAL_DEVICES.md).
* **Vite dev-server token hand-off**: with `npm run dev`, React StrictMode runs the settings initializer twice and the first run strips `#token=...` from the URL, so the
  link does not connect; paste the token into the Connect dialog, or use the production build (`npm run build && npx vite preview`). Pre-existing, not fixed.

* **Visual differences from the reference:** the reference shows a real drive with a camera view; this workspace has no
  camera panel by request, has four panels instead of five, and its LiDAR is a synthetic street. It has no desktop window
  chrome, and its 3D strip offers only zoom, reset and 3D/top-down. Typography: Inter is **not installed** on this machine
  and not bundled, so the stack falls back to Segoe UI Variable/Segoe UI (`--font` in `styles.css` lists Inter first and
  will use it where installed). No pixel-level comparison was computed.
* **Live playback bar is a client-side buffer** (about 12 s), not a recording. Real recording and replay are server-side (see
  "Recording and playback"); recordings are not encrypted, have no retention/quota policy, and the recorder drops (and reports)
  messages when the disk cannot keep up. Benchmarks were run in a Debug+ASan build only.
* **No TLS / Noise**: the server binds 127.0.0.1 only and speaks plain `ws://`; the UI refuses non-loopback server URLs (so a link
  or stored setting can never send a token to another host). Remote use needs the transport-security work. Security model of the
  dev server: per-process random signing key, 1 h tokens for two principals (viewer, operator), tokens handed over in the URL
  fragment and kept in `sessionStorage`, an Origin allow-list on the WebSocket handshake (a foreign Origin is closed and its
  frames ignored), authentication required within 5 s, per-frame policy checks, and bounded inbound size/strikes/subscriptions.
  Any local process of the same user can still read the printed tokens or connect with an allowed Origin header.
* Audit ledger is in-memory (a restart loses it) and unbounded for the life of the process: every refused or mutating operation adds
  an entry, so a misbehaving authenticated client could grow it. The policy audit log is a bounded ring (8192 decisions).
* The LiDAR is generated per poll on the single pump thread (about 14k ray casts x ~25 tests); in the Debug+ASan build that costs
  a noticeable part of each 100 ms period. Simulated rates are nominal 10 Hz; the Debug+ASan build delivers less (Diagnostics shows actual vs nominal).
* Map has no tiles by design (no external requests); GPS is shown in a local east/north frame.
* Cross-platform: built and tested on Windows (LLVM-MinGW) only. Linux/macOS/TSan runs are pending.
* Hardware: nothing here is validated against real devices; real adapters, protocols, clock sync and drift
  are still future work.
* **Bug found by running the real UI:** a killed browser could crash the server (the Close event arrived on a
  per-connection sender thread that then destroyed its own joinable `std::thread`). Fixed in `ws_transport.cpp`; the
  in-process smoke test `RepeatedAbruptDisconnects...` does **not** fail when the fix is reverted, so the fix is
  verified only by repeated real-browser kills.
* Windows lets two processes share a listening port (IXWebSocket binds with SO_REUSEADDR); the server now refuses to
  start if something already listens on the port.
* Screenshots were taken with headless Chrome on this machine's GPU (D3D11); with a software GL renderer the main
  thread is slow enough that the Diagnostics panel reports a low frequency (real measurement of that situation).
* Pre-existing, unrelated: `FailoverRto.NodeFailureIsRescheduledInUnderOneSecond` (scheduler) is intermittent on
  this Windows ASan+UBSan build. It does not use robotics code and was not modified.
