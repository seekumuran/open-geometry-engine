# OGEN geometry integration (Milestone 6)

## 1. Boundaries

| Owner | Responsibility |
|---|---|
| OGEN (v1.1.0, commit `47e427c`) | parametric CAD, sketches, B-rep, booleans, fillets, measurement, tessellation, STEP / IGES / STL / BREP |
| CEA-Kinematics-SWE | environments, triangle-mesh collision and ray casting, LiDAR and vehicles, sensors, telemetry, Studio visualisation, deterministic simulation, recording and playback |
| CloudCaisson | storage, transport, policy, audit, workflows (reused, not duplicated) |

CEA depends on OGEN; OGEN never depends on CEA. OGEN is not vendored, not modified and not linked: the released build uses the MSVC C++ ABI and this
tree builds with LLVM-MinGW, so integration is by **file exchange** (Stage 1) and an **optional process adapter** (Stage 2). Everything runs without OGEN.

## 2. Stage 1: file exchange

`cea-geometry import <file.stl> --geometry-dir D --tenant T --name N --unit {mm|cm|m|in} --frame {z-up|y-up}` validates and stores a mesh.

* Reader: binary and ASCII STL; rejects non-finite coordinates, degenerate triangles, invalid bounds and excess triangles; limits are configurable. Meshes are immutable and shared; the
  content hash (SHA-256 over a canonical little-endian encoding, via CloudCaisson's `saga::Sha256`) is stable and was cross-checked against an independent Python implementation.
* Manifest (`<name>.manifest.json`, strict JSON through CloudCaisson's parser): source frame and unit, destination frame `cea-enu` and unit `m`, the conversion actually applied, the OGEN document
  reference (if any) and the content hash. Ambiguous or unsupported declarations are refused; the hash is re-verified on every load.
* **Coordinate contract.** CEA is Z-up ENU in metres. Source frame `z-up` is the identity; `y-up` maps (x, y, z) to (x, -z, y), a proper rotation (no reflection). Units mm / cm / m / in use exact factors.
  Nothing is guessed: the CLI requires `--unit` and `--frame`. A wrong unit declaration cannot be detected from the file alone; the manifest and hash are the protection (the extent limit catches only gross errors).
  OGEN's STL export is always millimetres and its scene is Y-up, so OGEN-sourced meshes are imported with `--unit mm` and the frame the document was authored in.
* `Environment` gains a mesh shape (deterministic BVH, double-sided Moller-Trumbore, index tie-breaks), usable by `raycast`, `blocked` and `Motion`; analytic shapes are unchanged.
  `blocked` tests triangles whose height range meets the vehicle band [clearance, clearance + 2 m].

## 3. Stage 2: optional OGEN PAI adapter

Verified first against the SHA-256-checked **released** OGEN 1.1.0 binary: `Ogen --pai --pai-write --hidden --project <dir>`, JSON-RPC 2.0, newline-delimited, over stdio. It needs a GL
context (no `--headless`), so it is a desktop-session feature.

* One process per request, on a worker thread (never the pump thread); bounded queue; per-step and total deadlines; output-size limits; strict validation of every response (ids, shapes, version gate 1.1.x,
  export path cross-checked against the app-owned working directory); crash, hang and malformed output become errors; the process tree is killed through a Job Object and the project directory removed.
* The executable path comes from configuration only (`--ogen-exe` / `CEA_OGEN_EXE`), never from a request.
* Studio status is honest: *not configured*, *executable present, not running*, *busy*, *failed*.

## 4. Governance and security

Geometry goes through CloudCaisson's `PolicyEngine`, `AccessControl` and `AuditLedger` (actions `geometry.load`, `geometry.read`); the tenant comes from the authenticated principal; names are bare identifiers
(no separators, dots, drive letters); paths are canonicalised under the geometry directory and symlinks are refused; viewers may list but not load; refused attempts are audited; resource limits apply to size, triangles and publication.

## 5. Telemetry, Studio, recording

`TriangleMesh` schema on `/<device>/environment`, republished at 0.1 Hz on the poll clock and after restart or reconnect, never above 200 000 triangles. Gateway frames 26 (list geometry) and 27 (reply); the
create form offers `environment.mesh`. The 3D panel has a toggleable environment layer (default layout unchanged). Recordings use the unchanged v1 format; the player treats `TriangleMesh` as bulky so a seek restores exactly the latest mesh.

## 6. Measured performance (`cea-geometry-bench`, Release -O3, i5-12450H)

| Scene | Build | BVH ray | Brute force ray | `blocked_xy` | 32x480 LiDAR scan (mesh) | Same scene as analytic boxes |
|---|---|---|---|---|---|---|
| 1 008 triangles | 1.4 ms | 648 ns | 60.9 us | 427 ns | 11.6 ms | 18.3 ms |
| 10 008 triangles | 16 ms | 1.0 us | 607 us | 1.0 us | 17.8 ms | 276 ms |
| 100 008 triangles | 240 ms | 3.6 us | not run | 4.3 us | **49 ms** | 2 719 ms |

Peak working set 26 MB. A 100k-triangle scan costs about half of a 10 Hz pump period on one thread, so only about two such LiDARs fit; LiDAR polling remains single-threaded.

## 7. Known limitations

* Not linked to OGEN; the adapter is Windows-only, verified on OGEN 1.1.0 only, needs a GL-capable session; the real-OGEN test runs only when `CEA_OGEN_EXE` is set.
* Static meshes only change position through `Motion`; no deformation, no dynamics. STEP output is not deterministic in OGEN (STL and BREP are).
* Unit mis-declaration is undetectable from the file alone.
* Cross-machine bit-determinism of the physics is not claimed. The single-threaded LiDAR and the unrepeated 126 ms mixed-fleet pump measurement from M5 still apply.
* Vite dev-server StrictMode strips the `#token` fragment (use a production build / `vite preview`); TLS/Noise transport is still absent.
* The headless-browser visual check of the 3D layer was **not** performed; the layer is covered by unit tests (placement identity, toggle, caching) and the WebSocket integration test.
* No physical hardware is involved anywhere.
