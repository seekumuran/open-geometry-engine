# Virtual devices (Milestone 5)

CEA-Kinematics-SWE can create, configure, operate, fault, recover, record and replay **software-defined robotic devices**
with no physical hardware. Everything described here is *simulation*: the data models our assumptions about a rover
LiDAR and a drone GPS/IMU. **Nothing has been run against, or validated with, physical hardware**, and no hardware
protocol is assumed. Every message carries `source=simulated`, `virtual=true`, and the Studio labels virtual devices
`VIRTUAL`.

It is an application-layer extension of CloudCaisson, not a second platform: authorization is the existing
`policy` engine, audit is the existing `ledger`, recording is the existing `.cear` recorder, transport is the existing
gateway/WebSocket path, and the build/test machinery is the parent's CMake/ctest.

## 1. Architecture

```
 Environment            geometry, reflectivity, moving objects          environment.hpp   (pure function of time)
     │ raycast / blocked
 Vehicle                pose, velocity, acceleration, mode              vehicle.hpp       (RoverVehicle, DroneVehicle)
     │ VehicleState
 SensorModel            one measurement per call, no state, no clock    sensors.hpp       (LidarModel, GpsModel, ImuModel)
     │ Message (existing telemetry schemas)
 SimulatedDevice        schedule, faults, lifecycle, commands, config   sim.hpp           (a DeviceAdapter)
     │ poll() / execute() / apply_config()                  ▲ FaultSpec windows    faults.hpp
 DeviceManager ─ DeviceRegistry ─ TopicBus ─ recorder tap ─ Gateway ─ Studio        (existing CloudCaisson-side pieces)
```

Boundaries that are enforced by construction:

| Layer | Owns | Does not know about |
|---|---|---|
| `Environment` | shapes, ground bands, motion functions | devices, sensors, telemetry |
| `Vehicle` | the device's own state | sensors, environment queries other than `blocked()` |
| `SensorModel` | one measurement function + its parameters | scheduling, faults, topics, the bus |
| `SimulatedDevice` | clock, schedule, fault windows, counters, lifecycle | the bus, policy, principals |
| `DeviceManager` | registry/bus/policy/audit integration | how a device produces data |

What was **reused unchanged**: `DeviceRegistry` (registration, lifecycle state machine, health), `TopicBus` (bounded
queues, backpressure, taps), `DeviceAdapter`/HAL interfaces, `AccessControl` (policy + ledger), `RecordingService`/`Player`,
`Gateway`/`Session`, the WebSocket transport, every telemetry schema (`PointCloud` xyzi stride 16, `GpsFix`, `Imu`).

What was **extended**: `DeviceManager` gained `restart()` and `remove()`; `TopicBus` gained `remove_device_topics()`;
the HAL's `DeviceAdapter` gained a default-implemented `id()`; `SensorKind` gained `status`; the gateway frame contract
gained `create_device` (24) and `remove_device` (25) plus the `restart`/`configure` commands.

### Determinism

Sensor noise is a hash of `(device seed, sensor name, measurement timestamp)` (splitmix64), not a running generator. The
consequences are tested: the same inputs give byte-identical messages; the order and number of other polls does not
matter; **injecting a fault never changes the noise of the samples around it**. Vehicles integrate in sub-steps of at most
50 ms, so their state depends on the sequence of poll timestamps but never on wall-clock time. Moving objects are
closed-form functions of simulation time.

### Lifecycle

`registered → connected → active`, `active → faulted` (link lost), `faulted → connected → active` (reconnect),
`any → retired`. A device is **created** (validated factory), **attached** (`DeviceManager::attach`: registered, topics
created, connected, active), **restarted** (soft reset + link cycle, same topics and subscribers), **detached**
(back to `registered`) and **removed** (detached + its topics unregistered and their subscriptions closed + registry
entry deleted). Health is reported from the device (`ok/warning/error` + message) on every pump.

## 2. Creating and configuring a device

`create_virtual_device(spec)` is the single validated path used by the Studio's *Create virtual device*, the catalog
and the tests. A spec is `{id, tenant, type, config}`; `config` is a flat `key=value` map. Every problem is reported as
an `Issue` with the key's path, and **nothing is created when any key is rejected**. Rejections are explicit:

| Code | Meaning | Example |
|---|---|---|
| `config.unknown` | no such key | `lidar.nonsense`, `nonsense` |
| `config.value` | not a number / out of range / wrong enum | `lidar.rings=0`, `environment=moon` |
| `config.incompatible` | valid key, wrong device or inconsistent combination | `gps.rate_hz` on a rover; `v_min_deg > v_max_deg`; too many rays |
| `config.immutable` | creation-only key sent at runtime | `seed`, `environment`, `flight.radius_m` |

At runtime `apply_config` (Studio *Sensor configuration*, `configure` command) is **atomic**: all keys are validated
against copies, and one bad key means nothing changes. Config bodies are parsed strictly: a line without `=`, a
duplicate key, or more than 128 keys is refused (the gateway never silently drops lines of a configuration).

### Creation-only keys

| Key | Values | Default |
|---|---|---|
| `seed` | integer ≥ 0 | 1 |
| `environment` | `street`, `open_field`, `obstacle_course`, `empty` | `street` |
| `environment.objects` | `box:x0,y0,z0,x1,y1,z1,refl; cyl:cx,cy,r,h,refl; sphere:cx,cy,cz,r,refl` | none |
| `status_topic` | `true`/`false` | `true` (factory) |
| `flight.trajectory` | `circle`, `line`, `hover` (quadcopter) | `circle` |
| `flight.radius_m` / `flight.period_s` / `flight.altitude_m` | 1..5000 / 5..3600 / 1..500 | 25 / 60 / 30 |
| `flight.start_flying` | `true`/`false` | `true` |
| `rover.start_x`, `rover.start_y`, `rover.start_yaw` | -1000..1000 | 0 |

### Runtime keys (all sensors)

| Key | Range | Default |
|---|---|---|
| `rate_hz` | applies `<sensor>.rate_hz` to every sensor | |
| `time_scale` | 0.1..10 (simulation seconds per poll second) | 1 |
| `rover.max_speed_mps` / `rover.max_yaw_rate` / `rover.accel_mps2` / `rover.radius_m` | (0,10] / (0,3] / (0,10] / [0.05,5] | 3 / 1 / 2 / 0.6 |
| `flight.speed_mps` / `flight.climb_mps` | 0.1..30 / 0.1..20 | 5 / 2.5 |

## 3. Sensor models

All sensors: frame x forward, y left, z up (FLU); metres, seconds, radians, m/s². Each model is a pure function; a new
sensor type is a class implementing `SensorModel` (see the thermometer in `tests/robotics/virtual_device_test.cpp`):
no framework file changes, its name becomes its config prefix, topic suffix and fault target.

### LiDAR (`lidar.*`, rover) → `PointCloud` xyzi, frame `rover_lidar`, stride 16 (unchanged format)

| Key | Range | Default | Meaning |
|---|---|---|---|
| `rate_hz` | (0,1000] | 10 | scan frequency |
| `h_fov_deg` | (0,360] | 360 | horizontal FOV, centred on +x |
| `h_res_deg` | [0.01,90] | 0.75 | angular resolution (azimuth step); steps = round(fov/res) |
| `rings` | 1..512 | 32 | vertical channels (limit: steps × rings ≤ 200 000) |
| `v_min_deg`, `v_max_deg` | -90..90, min ≤ max | -24, 10 | vertical FOV |
| `range_min_m`, `range_max_m` | min < max ≤ 1000 | 0.1, 80 | returns outside are dropped |
| `range_noise_m` | 0..10 | 0.02 | Gaussian σ on range |
| `intensity_noise`, `intensity_scale` | 0..1, 0..10 | 0.03, 1 | σ before scaling; result clamped to [0,1] |
| `dropout_prob` | [0,0.99] | 0 | per-return missing-point probability |
| `mount_height_m` | 0..100 | 1.8 | above the vehicle origin |

The cloud comes from **ray casts into the `Environment`** from the rover's pose; intensity is the material's reflectivity.
No frontend scene is drawn separately. Because the rover is a vehicle, `drive` moves the sensor through the world and
the scan changes accordingly.

### GPS (`gps.*`, quadcopter) → `GpsFix`, frame `wgs84`

`rate_hz`; `base_lat_deg/base_lon_deg` (origin of the local ENU frame); `noise_m` (σ east/north, default 0);
`alt_noise_m` (default 0.05); `fix_type` 1..4 (default 3); `satellites` 0..64 (14); `hdop` 0..99 (0.8). Position comes from
the drone's trajectory. Faults: `gps_loss` ⇒ `fix_type 0, satellites 0, hdop 99` (last horizontal position kept);
`invalid_readings` ⇒ a ~55 km jump while still claiming a fix.

### IMU (`imu.*`, quadcopter) → `Imu`, frame `drone_body`

Accelerometer = **specific force** in the body frame (a stationary level IMU reads +9.81 on z); gyroscope = body rate.
`rate_hz`; `accel_noise` (0.2 m/s²), `gyro_noise` (0.005 rad/s) σ; `accel_bias`, `gyro_bias` as `"x,y,z"`; `accel_drift`
(m/s² per second) and `gyro_drift` (rad/s per second) grow linearly with simulation time since (re)start;
`accel_range` 156.9 / `gyro_range` 34.9 (readings saturate). Circular flight reads `a_y = ω²R` (centripetal, to the left)
and `g_z = ω`.

## 4. Environment

`Environment` (static shapes: box, vertical cylinder, sphere; analytic ray intersection; a ground plane with painted
bands) answers `raycast(origin, dir, max_range, t)` and `blocked(x, y, radius, t)`. Moving objects (`Motion`: sine or
triangle-wave offsets) are closed-form in `t`, so queries are repeatable. Presets: `street` (the original scene, with the
lead car), `open_field`, `obstacle_course`, `empty`. This is not a physics engine; there is no dynamics, friction,
occlusion by transparency, multipath, rain or any sensor optics.

Since M6 an `Environment` can also hold an imported **triangle mesh** (a BVH-backed `Shape` of kind `mesh`, in metres / ENU, translated by an
offset and movable by the same `Motion`), added with the creation-only keys `environment.mesh=<name>`, `environment.mesh_offset="x,y,z"` and
`environment.mesh_reflectivity` (see [GEOMETRY_INTEGRATION.md](GEOMETRY_INTEGRATION.md)). The existing box / cylinder / sphere shapes are unchanged.
For a mesh, `blocked()` tests triangles whose height range intersects the vehicle band [clearance, clearance + 2 m]. A device with a mesh also
publishes it on `/<id>/environment` (0.1 Hz, at most 200 000 triangles).

Vehicles: `RoverVehicle` (speed ramps at bounded acceleration, yaw rate, **refuses motions into obstacles** and latches
mode `blocked` until the next `drive`), `DroneVehicle` (modes `landed → takeoff → orbit/hover → landing`, circle / line / hover
trajectories).

## 5. Fault injection

A fault is a window on the device's poll clock: `{kind, target, from, to, param}`. Commands (`inject_fault`):
`kind`, `seconds` (0.1..3600), optional `target` (sensor name; default every sensor it applies to), `start_in`, `param`.

| Kind | Effect | Health |
|---|---|---|
| `sensor_dropout` | sensor produces nothing | warning |
| `gps_loss` | GPS publishes "no fix" | warning |
| `lidar_interrupt` | LiDAR stops scanning | **error** |
| `imu_failure` | IMU stops | **error** |
| `invalid_readings` | readings flagged `quality=invalid` (GPS jump, IMU stuck at full scale, LiDAR returns beyond range) | warning |
| `telemetry_delay` (`param` s, ≤ 30) | messages held back; timestamps stay the measurement time; **order preserved**; held queue bounded at 256 (oldest dropped and counted) | warning |
| `telemetry_loss` (`param` p) | each message lost with probability p by a hash of (seed, topic, timestamp): reproducible | warning |
| `drop_link` (command) | link lost; the manager marks the device `faulted` | error |
| `restart` (command) | clears faults, simulation clock and vehicle; keeps configuration | |

`clear_fault id=<n>|all` clears faults; at most 64 are scheduled at once. Kinds that do not apply to a device are refused
(`lidar_interrupt` on a drone). **Recovery** is automatic when a window ends; a reconnect discards anything held back
before the outage (never replayed late); a restart keeps the same topics, so existing subscribers continue without
re-subscribing and there are no duplicate deliveries. Faults reach: device **state/health** (registry), **telemetry**
(`quality` metadata, no-fix messages, gaps), the **`/<id>/status` topic** (active faults, per-sensor status and counters,
restarts/reconnects, simulation time, vehicle pose, and the sensor configuration in metadata), the **recording**
(status and data topics are ordinary topics) and therefore **playback and the Studio**.

## 6. Device management in the Studio

Panels → **Devices** (not in the default layout, which is unchanged). Device list with `VIRTUAL`/`UNVERIFIED` badge,
state and health; details: capabilities with *measured* rate and stale/streaming state (never assumed), what the
device itself reports (mode, active faults, per-sensor status/sent/suppressed/lost, restarts, reconnects, simulation
time); controls Start/Stop/Restart/Reconnect/Remove (two-step); fault injection (only kinds that apply, target
selector, duration, parameter); sensor configuration (only runtime-changeable keys; the server's rejection text is shown);
*+ Virtual device* form (id, type, environment, seed, extra `key=value` lines). Controls are disabled during playback
(commands act on live devices). A viewer's attempts are refused by the server and audited.

## 7. Recording and playback

No new recorder. Virtual devices publish to the same topics, so the existing `.cear` recorder stores LiDAR blobs,
GPS/IMU messages, and each device's `/status` topic (identity: device id, type, seed, environment, and the full sensor
configuration in metadata). Tested end to end: several devices recorded at once; byte-identical replay (timestamps,
sequence numbers, order); faults, disconnects, delays, reconnects and restarts *during* recording replayed with the status
channel telling the story; Studio sessions switching between live and playback with a recorded fault; tenant isolation.

## 8. Run it

```sh
cmake --preset dev && cmake --build build --target cea-studio-server
./build/CEA-Kinematics-SWE/src/studio/cea-studio-server --port 8765      # starts rover-1, drone-1, sensor-1 (status topics on)
cd software/ui && npm run dev                                    # then Panels → Devices
```

Programmatic use (tests, tools): `create_virtual_device({id, tenant, type, config})`, then `DeviceManager::attach`;
`VirtualDeviceCatalog` lists what *could* be instantiated (`DeviceDiscovery`), e.g. for `register_discovered`.

## 9. Known limitations

* Software validation only. The LiDAR is an idealised ray-cast model (no beam divergence, multipath, motion distortion,
  weather, or real intensity physics); GPS has no atmospheric/multipath/RTK model; the IMU has constant bias + linear drift
  + white noise (no temperature, scale-factor, cross-axis or random-walk drift). No real device's timing, clock drift or
  protocol is modelled. **No physical hardware has been used.**
* Faults are windows on the *poll clock*, not on the (scaled) simulation clock.
* One pump thread drives all devices; the LiDAR scan is computed on it (see the measured costs).
* `restart` power-cycles the link too, so the device's `reconnects` counter also increments.
* The vehicle is level (yaw only); no roll/pitch, no wind, no battery, no collisions between vehicles (a moving object is
  an obstacle only through `blocked()`).
* The device limit (32 per tenant) and per-device limits (64 faults, 256 held messages, 200 000 rays) are fixed constants.
* Studio rendering was measured once in headless Chrome only (see the performance section); no real-GPU or multi-browser testing.

## 10. Measured performance

Tool: `cea-virtual-bench` (one pump thread; 100 ms of simulated time per pump with no sleeping, so *RTF* = simulated time /
wall time; every publish goes through the real `DeviceManager`, `TopicBus`, `PolicyEngine` and audit ledger; one draining
subscriber per topic plus one deliberately slow subscriber (queue 32, drop-oldest) per topic; the recorder, when on, is the
existing `.cear` recorder writing to a real directory).

**Machine/build**: Windows 11, Intel Core i5-12450H (8 cores / 12 threads), 15.7 GB RAM; LLVM-MinGW clang 23.1.6.
**Release** = `cmake --preset release` (`-O3 -DNDEBUG`, `build-release/`), 100 pumps per scenario, a single run each (no
repetition, so differences of a few percent are noise). **Debug+ASan+UBSan** = the `dev` preset used by the test suite; it is
roughly 15-20x slower and is quoted only to show why tests use small scenes. Neither is a production benchmark: one machine,
a development laptop, no tuning, no repeated trials, no comparison against any real device or required rate.

Sensor models, single thread, no bus (Release):

| Model | Rays | Time | Throughput |
|---|---|---|---|
| LiDAR default (32 rings x 480, street) | 15 360 | 9.9 ms/scan | 101 scans/s, 1.47 M points/s |
| LiDAR 16 rings | 7 680 | 5.4 ms | 186 scans/s |
| LiDAR 64 rings x 0.4 deg | 57 600 | 28.0 ms | 35.7 scans/s |
| LiDAR default, `open_field` (4 shapes) | 15 360 | 11.1 ms | 90 scans/s |
| GPS | | | 974 000 samples/s |
| IMU | | | 909 000 samples/s |

Fleet through the full stack (Release; CPU = process CPU / wall; "queue max" = fullest draining subscriber, 256 slots):

| Devices | Topics | Pump p50 / p99 / max | RTF | Messages/s | Payload | CPU | Slow-subscriber drops |
|---|---|---|---|---|---|---|---|
| 1 rover | 2 | 9.3 / 20.9 / 23.7 ms | 9.7x | 106 | 22.5 MB/s | 88% | 68 |
| 1 rover + 1 drone | 5 | 9.7 / 15.9 / 19.6 ms | 9.6x | 308 | 22.4 MB/s | 98% | 204 |
| 4 rovers | 8 | 38.6 / 60.3 / 74.8 ms | 2.5x | 110 | 23.3 MB/s | 92% | 272 |
| **8 rovers** | 16 | 78.4 / **103.9** / 108.8 ms | **1.2x** | 109 | 23.1 MB/s | 94% | 544 |
| 16 drones (GPS+IMU+status) | 48 | 0.5 / 1.4 / 1.5 ms | 163x | 54 896 | 3.5 MB/s | 100% | 2 176 |
| 64 drones | 192 | 2.6 / 8.7 / 8.8 ms | 30.5x | 40 988 | 2.6 MB/s | 95% | 8 704 |
| 2 rovers + 8 drones + 16 sensors | 60 | 19.9 / 31.7 / 33.5 ms | 4.7x | 1 715 | 21.9 MB/s | 97% | 2 312 |
| 4 rovers, recording | 8 | 43.0 / 60.8 / 64.8 ms | 2.3x | 101 | 21.4 MB/s | 100% | 272 |
| 2r + 8d + 16s, recording | 60 | 22.0 / 77.8 / 126.3 ms | 3.8x | 1 394 | 17.8 MB/s | 88% | 2 312 |

Reading the table:

* **The LiDAR is the cost**: about 10 ms per default scan, on the pump thread. With the 100 ms period of 10 Hz that is
  roughly **7-8 default LiDAR rovers per pump thread**; 8 rovers already have p99 pump time at the 100 ms budget (RTF 1.2x). Scaling
  beyond that needs fewer rays (the cost is linear in `rings x steps`), a lower `rate_hz`, or more than one pump thread; not
  done. Non-LiDAR devices are cheap: 64 drones (192 topics, ~41 k msg/s) still pump in 2.6 ms.
* **No message loss attributable to the devices or the recorder**: the draining subscribers never exceeded 1 % queue
  fill (the benchmark prints 0 %, measured once per pump just before draining); the recorder wrote everything with 0 drops (max recorder queue depth 2 and 42 messages, max disk write 2.6 ms); the only drops
  are the deliberately slow subscribers' (counted per subscription, bounded queue, never blocking the pump).
* **Recording cost on the pump thread** is within noise for the rover fleet (p99 60.3 vs 60.8 ms) because the recorder only enqueues.
  The mixed-fleet max pump time rose from 33.5 to 126 ms in the one recorded run; with a single run per scenario this
  is an observation to repeat, not a conclusion.
* **Memory**: peak working set of the whole benchmark process (all scenarios, including 88.9 MB of recorded point clouds
  buffered/written) was 69 MB Release; 740 MB under Debug+ASan.
* **Debug+ASan** (same machine, `dev` preset): LiDAR 172 ms per default scan (5.8 scans/s) and 1 rover pumped at RTF 0.3x. Use Release for any
  sizing conversation.

Client side (Studio, node 24, no GPU, one LiDAR frame of 15 360 points = 245 955 wire bytes): wire decode 0.03 ms, store push
0.001 ms, point-cloud decode 0.44 ms, colorize 1.56 ms: **about 2 ms of main-thread CPU per frame**, i.e. 2 % of a 10 Hz
budget.

Browser (headless Chrome 'new' headless mode driven over the DevTools protocol, 1600x900, production UI build, Release server, rover LiDAR 10 Hz ~14.5k points rendered in the 3D panel plus Devices/Diagnostics/Plot/Raw panels, 5 s window): **60.4 fps** (requestAnimationFrame), worst frame 17.3 ms, main thread busy 16.5 % (script 8.8 %), JS heap 11 MB. One run, headless, on this laptop's GPU/driver; it shows the panels keep up with a live fleet, not a rendering benchmark. Screenshots: `assets/studio-devices.png`, `assets/studio-devices-fault.png` (GPS loss and LiDAR interruption active).

Reproduce: `cmake --preset release && cmake --build build-release --target cea-virtual-bench && ./build-release/CEA-Kinematics-SWE/cea-virtual-bench --pumps 100`.
