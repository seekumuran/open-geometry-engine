# CEA-Kinematics Studio: UI architecture (Milestone 3)

Reference: a Foxglove Studio session (a third-party screenshot, not distributed in this repository). Milestone 3.2 reworked the visual design to follow it
(compact 32 px toolbar, no tab strips so panels run edge to edge, a 48 px full-width playback bar on the bottom edge, no status
bar, the reference's density). Milestone 3.3 removed the camera panel and reorganised the workspace:

```
+----------------------+----------------------+
| Diagnostics          | Plot                 |   upper row, 42 % of the height
+---------------+------+----------------------+
| Raw Messages  | 3D LiDAR viewport           |   lower row, 58 %: 37 % | 63 % of the width
+---------------+-----------------------------+
| playback bar (full width)                   |
```

No Foxglove branding, icons or assets are used. Design tokens (surfaces, text, muted data/status colours, heights, the type
scale and the three font weights) are CSS variables at the top of `ui/src/styles.css`. Typography: one sans family
(`Inter`, then Segoe UI Variable/Segoe UI/system fonts; Inter is used only where installed), tabular figures, and a monospace stack
for topic names, timestamps, message payloads and telemetry values.

## Stack

| Layer | Choice | Why |
|---|---|---|
| UI | React 18 + TypeScript (strict) + Vite | requested; small, standard |
| Docking | `flexlayout-react` (MIT, maintained) | dockable, resizable, tabbed panels and a JSON layout model; no need to write a docking engine |
| 3D | `three` (direct, no wrapper) | requested; one controller class owns all GPU resources |
| Plot | `uplot` | tiny canvas time-series library built for streaming data |
| WebSocket server | IXWebSocket 11.4.6 (BSD-3, fetched by CMake, hash-pinned, TLS and zlib off) | maintained library; the handshake, framing and masking are not hand-rolled |
| Tests | vitest + jsdom + Testing Library | |

No map-tile library or external network resource is used (CSP: `connect-src` loopback WebSockets only).

## Process and trust boundaries

```
Browser tab (Studio UI) --ws://127.0.0.1--> cea-studio-server (C++)
                                              WsTransport  (IXWebSocket: origin check, auth timeout, size/strike limits)
                                              gateway::Gateway/Session  (frames, per-frame policy)
                                              robotics: DeviceManager, TopicBus, DeviceRegistry, simulators
                                              policy::PolicyEngine + ledger::AuditLedger  (every decision)
```

* `ws_transport.cpp` is transport only. Everything that decides anything (who may subscribe, command, list)
  is `gateway::Session::handle` -> `TopicBus` / `DeviceRegistry` / `DeviceManager` -> `AccessControl` ->
  the existing `PolicyEngine`. There is no second registry, bus or auth system.
* Authentication: the first frame must be `auth` carrying a `policy::CredentialAuthority` token, within 5 s.
  A rejected token closes the socket and the UI never retries it.
* The dev server binds **127.0.0.1 only** (no TLS; a remote deployment needs the Noise/TLS transport that is
  still only a design) and requires an `Origin` of `http://localhost:5173` or `http://127.0.0.1:5173`
  (`--origin` adds more), so other web pages in the user's browser cannot drive it.
* Dev tokens are minted per process (random key) for two principals: `user:viewer` (read, subscribe) and
  `user:operator` (also commands). They are printed once on stdout as JSON, and handed to the UI through a
  URL *fragment* (`#token=...`), which browsers never send to servers and the app strips immediately. The
  token is kept in `sessionStorage` only.

## Wire contract

Binary WebSocket messages only. One message = one `gateway::Frame` (`GW` magic, v1). Telemetry frames carry
`robotics::Message` (`RM` magic, v1) as their body, so the C++ and TypeScript decoders implement exactly the
formats in `gateway.cpp` / `telemetry.cpp` (golden bytes are asserted on the TypeScript side, and the real
server is the other side in the integration tests). Frame types: `auth`, `subscribe`, `unsubscribe`,
`publish`, `list_topics`, `list_devices`, `command`, `data`, `devices`, `topics`, `ack`, `error`.
Strict decoding on both sides: truncation, trailing bytes, bad magic/version/type, invalid UTF-8, duplicate
keys and oversized lengths are rejected, never partially applied.

## Client structure (`ui/src`)

| Path | Role |
|---|---|
| `protocol/` | `frame.ts`, `message.ts`: encode/decode |
| `net/connection.ts` | `StudioConnection`: auth, device list (polled), auto-subscribe to every advertised topic, commands with timeouts, exponential-backoff reconnect (not after a rejected token), counts and drops malformed input |
| `store/telemetryStore.ts` | one external store: bounded ring buffer per topic (120 for PointCloud, 1200 otherwise), bounded GPS track (5000), devices, connection status, rates/ages, and the **single playback cursor**; notifications are coalesced (50 ms) so high-rate data never goes through React state |
| `store/useStore.ts` | `useSyncExternalStore` bindings, `useTick` for age displays |
| `panels/*` | one component per panel; all read the store at the cursor |
| `lib/scene3d.ts` | Three.js controller: preallocated growable point buffer + `drawRange`, render-on-demand, full disposal |
| `lib/{geo,pointcloud,series}.ts` | pure, unit-tested helpers (ENU conversion, point-cloud decode/colour, series alignment) |
| `layout/` | default layout, panel registry, visibility toggling, persistence (`localStorage`, validated on load) |
| `components/` | toolbar, playback bar, connect dialog |

## Panels and where their data comes from

| Panel | Shows | Data source today |
|---|---|---|
| Diagnostics (top left) | device -> topic hierarchy: each device with lifecycle state and health, its topics with actual / nominal rate and age; select a topic for a key/value table (events in window / since startup, window duration, actual vs target vs acceptable frequency, receive delays, late updates, age, schema, source); fault injection | measured from what arrives plus the device registry. The acceptable band is nominal rate +-10 % (a Studio default, stated on screen), not a device-reported limit |
| Plot (top right) | multi-series time series with point markers, fine grid, legend overlay; hover to add/remove series or change the 10-120 s window | all topics; seeded with the drone IMU x/y/z on first data |
| Raw Messages (bottom left) | topic bar, summary line (schema, device time, Copy msg), expandable tree with guide lines: header {seq, stamp {device, receive, device_utc}, frame_id, device_id, schema}, payload fields, metadata, blob; keys/numbers/strings coloured | all topics |
| 3D (bottom right) | the rover's LiDAR point cloud from the telemetry pipeline (stride-16 x y z intensity, decoded in the browser); colour by range + intensity (default), intensity, range, height or flat; point size; orbit (drag), pan (right-drag), zoom (wheel, towards the cursor, or the +/- buttons), double-click or the reset button, 3D/top-down toggle; optional grid, axes and drone trail | simulated rover LiDAR: a ray-cast street scene |
| Map (GPS) | local east/north trajectory, scale bar, coordinates, fix state | **not in the default layout**; available from the toolbar's Panels menu |
| Playback bar | Receive/Device time, speed, loop, play/pause, seek, LIVE, time (TOD or SEC), previous/next message | client **live buffer** |

Every message carries `metadata.source`; badges (`SIMULATED`, `MOCK`, `RECORDED`, `HARDWARE`, `UNLABELLED`)
are derived from it, never assumed. Only `simulated` is produced today.

## Playback semantics (what is and is not implemented)

Playback operates on the most recent data buffered in the browser tab (about 12 s of 10 Hz telemetry; less for
point clouds). It is lost on reload and is **not a recording**. Server-side recording, indexed
storage and replay of stored data are **not implemented** (the proposed recorder/player is still future work);
the bar says so (tooltip on the seek control). Seeking pauses; playing from the past advances at the chosen
speed and returns to LIVE at the head, or wraps to the oldest buffered message when Loop is on. "Receive time"
places messages by host arrival time, "Device time" by the device's own timestamp; switching returns to LIVE.
Previous/next message step across every topic.

## Fault injection

Diagnostics buttons send real `command` frames: `gps_dropout` (10 s), `drop_link`, `reconnect`. The server
policy decides: a viewer token is refused, an operator token is allowed, and both outcomes are audited in the
ledger. The simulator turns them into visible effects (fix type 0 / warning health; faulted state and stale
topics until reconnect).

## Known limitations

See `software/README.md`.

## Recording and playback (Milestone 4)

The store has a server mode: `applyServerState` (from `state` frames) switches between live and playback, clears every buffer when the
mode, recording or epoch changes, and `acceptsFrame(tag, epoch)` rejects data frames that do not belong to the current mode (counted in
`staleDropped`). `PlaybackBar` renders `RecordingPlaybackBar` (every control is a server command via `RecordingContext`) when in
playback, otherwise the live-buffer bar. Toolbar `RecordControls` and `RecordingsMenu` use the same context. Diagnostics suppresses
"stale" and age during playback. No camera panel is involved.

## Devices panel (Milestone 5)

`panels/DevicesPanel.tsx`, optional like the Map (Panels menu; the default layout is unchanged). It reads devices and measured topic rates
from the store and sends everything through the existing `CommandApi` (`send`, plus `createDevice`/`removeDevice` frames 24/25), so the
server stays the only authority: policy, validation and audit happen there and the panel just shows the answer. Virtual devices are
badged `VIRTUAL` from `metadata.virtual`; anything else is `UNVERIFIED`. Controls are disabled during playback. Removing a device prunes its
buffers (`TelemetryStore.setDevices`, never while a recording is being played) and the connection re-subscribes if the same id is re-created.
Details: [VIRTUAL_DEVICES.md](VIRTUAL_DEVICES.md).

## Environment geometry layer (Milestone 6)

The 3D panel draws the imported environment mesh (`TriangleMesh` messages, decoded and validated by `lib/mesh.ts`) of the device whose point cloud is
on screen, as a translucent surface plus an edge overlay (the overlay only for <= 20 000 triangles). Meshes are in the world (ENU) frame while point
clouds are in the LiDAR frame, so the group is placed by the *inverse of the transform the simulator's LiDAR applies*, `worldToSensor(pose, mountHeight)`, with the pose
taken from the device's `/status` message: the wall and the returns that hit it coincide (a unit test checks that identity). Geometry is rebuilt only when
a mesh's content hash is new; a moving rover costs one matrix update. The layer has its own toggle (Layers menu > *Environment geometry*, on by default) and
is not part of the default layout. The Devices panel's create form lists the geometry the server offers (`list_geometry`, frame 26) with the unit and
frame each declares, and shows OGEN's status without implying it is running ("executable present, not running").

## Intelligence panel (M7)

`panels/IntelligencePanel.tsx` (Panels menu; the default layout is unchanged) shows analysis summaries, per-channel statistics, explainable anomalies, device reliability, telemetry delivery and a two-recording comparison.
Data comes from `StudioConnection.analyze('live' | 'recording', id)` (frames 28 / 29); `lib/analysis.ts` parses the report strictly and compares reports. Live and recording results are separate state and are labelled. See `INTELLIGENCE.md`.
