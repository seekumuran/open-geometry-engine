# Deployment guide (Milestone 9)

How to build, package, install, run, verify and remove CEA-Kinematics-SWE 0.1.0. The results in section 2 were recorded in the project's original single-repository layout (CloudCaisson with this
directory inside it) on the platform in the matrix; where a step could not be run, it says so. After the code was moved into the standalone `cea-kinematics` repository, the build, C++ tests, UI build and packaging were
re-run in the split layout: see [`../../docs/CLOUDCAISSON_INTEGRATION.md`](../../docs/CLOUDCAISSON_INTEGRATION.md) for what was re-verified. Paths below that start with `software/` are inside the cea-kinematics repository; `build-release/`
is the CloudCaisson build tree.

## 1. What this release is, and is not

A **local, single-user, software-simulated** robotics workspace: `cea-studio-server` (WebSocket server with simulated rovers, drones and sensors, recording, geometry, analysis) and the
browser Studio UI. No physical device is involved or supported.

**It is not for remote, multi-user or untrusted-network use.** There is no TLS and no Noise. The server binds `127.0.0.1`, accepts only allow-listed web origins, and prints bearer tokens on
its console; tokens cannot be revoked before they expire. If a deployment target needs remote access, that is a **release blocker** (it needs transport security that does not exist in this project);
do not tunnel, proxy or port-forward the server to work around it.

## 2. Verification matrix (what was actually run)

| Check | Result |
|---|---|
| Platform / toolchain | Windows 11 x64; LLVM-MinGW 20261117 (clang 23.1.6, UCRT); CMake 4.5.0-rc1; Ninja; Python 3.10; Node.js 24 |
| Clean Release configure + build (`build-m9c`, fresh directory, fresh dependency cache with SHA-256-verified downloads) | 505 targets built, 0 errors. The IXWebSocket patch was applied during the configure; configuring again leaves the patched tree as it is. |
| IXWebSocket pin | the cached archive's SHA-256 still equals the pinned `c024334f...`; only the extracted source is patched (section 9) |
| Full CTest, Release (no sanitizers), `ctest -j4 --repeat until-pass:3` | **1501 / 1501 passed** (94 s), `CEA_OGEN_EXE` set so the real-OGEN test ran. One test, `MvccHistories.SnapshotIsolationHistoriesSatisfySI`, failed its first attempt and passed on the retry. Plain `ctest -j4` runs on this tree failed 1 or 2 CloudCaisson MVCC / deadlock stress tests each time (a different one each run; each passes alone 5 of 5 or 6 of 6; none involves IXWebSocket); earlier Release trees passed 1501 / 1501 without retries. See section 8. |
| Full CTest, Debug + AddressSanitizer + UBSan, `ctest -j4` | **1501 / 1501 passed** (432 s), no retries, on the patched tree |
| `.cear` compatibility (committed M5 fixture, M5-written, opened by today's player and analyser) | passed inside every full CTest run |
| Package (`scripts/package.py`) | 3.2 MB zip, static C++ runtime: the binaries import only Windows system DLLs (`KERNEL32`, `WSOCK32`, `WS2_32` and the `api-ms-win-crt-*` forwarders) |
| Clean-install smoke test (`scripts/smoke_install.py`) | 16 / 16 checks passed: checksum, manifest hashes, no toolchain runtime DLL, `--version`, `--help`, offline STL import, launcher `--check`, ports not reachable on this machine's LAN address, launcher stop stops its server, uninstall leaves the data directory |
| UI: `tsc --noEmit`, `vitest run` (unit + integration), `vite build` | `tsc` clean; **171 / 171** (16 files) in three runs against the sanitizer-build server and in three runs against the **packaged Release server**; production build OK |
| New regression test `tests/ws-request-latency.integration.test.ts` | passes 3 / 3 against the packaged patched Release server; **fails 2 of 3 runs against the earlier unpatched Release package** (3 unanswered requests, with diagnostics) |
| Diagnostic harness `scripts/ws_stall_harness.mjs` (2 clients, 8 s, default fleet) | unpatched package: exit status 1 in **5 of 8** runs; patched package: **0 of 8** |
| Real browser (headless Chrome, packaged **patched** Release server, 8 rounds of Record / Stop / Recordings) | every action completed within 255 ms (the earlier unpatched package showed two actions of 1.4 s and 2.0 s) |
| Linux, macOS, ThreadSanitizer | **not run** (no such environment here). The CloudCaisson repository's CI workflow (not part of this repository) targets them; this repository defines no CI of its own. |
| OGEN integration | optional; Windows only; the real-OGEN test passed with OGEN 1.1.0 installed |

## 3. Requirements

* **Run** (packaged): Windows x64. Python 3 only for `cea_launch.py` and `uninstall.py` (tested with 3.10; standard library only); no other runtime, no compiler runtime DLLs, no administrator rights. A modern Chromium-based browser for the UI (Chrome was used).
* **Build**: CMake 3.25+, Ninja, a C++20 compiler (verified: LLVM-MinGW 20261117), Python 3 (CloudCaisson's own tests), Node.js and npm (UI bundle; verified Node 24, `package-lock.json` present, `npm ci`).
* **Network at configure time**: GoogleTest, Google Benchmark and IXWebSocket are downloaded from pinned URLs and verified against SHA-256. Set `BLACKBOX_DEPS_CACHE=<dir>` (environment or `-D`) to keep the archives for offline rebuilds.
* **Optional**: OGEN 1.1.0 (Windows, OpenGL-capable desktop session). Everything except OGEN-driven CAD builds works without it.

## 4. Build from source

Run from a **CloudCaisson checkout** with this repository attached through the one-time hook (`../../docs/CLOUDCAISSON_INTEGRATION.md`); `<cea>` is the path of the cea-kinematics checkout.

```
(cd <cea>/software/ui && npm ci && npm run build)
cmake -S . -B build-release -G Ninja -DCMAKE_BUILD_TYPE=Release -DBLACKBOX_ENABLE_ASAN=OFF -DBLACKBOX_ENABLE_UBSAN=OFF -DBLACKBOX_ENABLE_TSAN=OFF -DCEA_KINEMATICS_DIR=<cea>
cmake --build build-release
```

`cmake --preset release` is the same configuration (binary directory `build-release`); put the intended compiler first on `PATH`, or pass `-DCMAKE_C_COMPILER=... -DCMAKE_CXX_COMPILER=...`.
Run `npm run build` **before** configuring: CMake installs `ui/dist` only if it exists when it configures. `-DCEA_STATIC_RUNTIME=ON` is the default for MinGW builds without sanitizers; it links
`libc++`/`libunwind` statically so the binaries run on a machine without the toolchain.

Tests on that tree: `ctest -j4 --test-dir build-release --timeout 300` (use `-j4`, not `-j8`). The sanitizer tree is `cmake --preset dev` (`build/`).

The pinned IXWebSocket source is patched during configuration (one line; section 9). A configure prints no error when the patch applies or is already applied, and **stops with an explicit error**
if the IXWebSocket version is not 11.4.6 or the expected line is missing, so a server can never be built silently without the fix.

## 5. Package, verify, install, run, uninstall

```
python <cea>/software/scripts/package.py --build-dir build-release
#   -> build-release/package/cea-kinematics-swe-0.1.0-win32-amd64.zip and .sha256
python <cea>/software/scripts/smoke_install.py --package build-release/package/cea-kinematics-swe-0.1.0-win32-amd64.zip
```

`package.py` refuses a Debug or sanitizer tree, a missing UI bundle, and binaries that need a toolchain runtime the package does not ship. The manifest (`share/cea-kinematics/MANIFEST.json`) records
the SHA-256 of every file, the version, build configuration, platform, compiler and git commit (and whether the tree had uncommitted changes). Bit-for-bit reproducible builds are **not** claimed: the
manifest makes an installation verifiable, and the dependencies are pinned.

**Install**: unzip anywhere (a per-user directory is fine; nothing is written outside it and the data directory). PowerShell: `Expand-Archive <zip> <dir>`.

**Run** (starts the server and serves the UI, both on 127.0.0.1):

```
python <dir>/cea-kinematics-swe-0.1.0/bin/cea_launch.py
```

It prints the UI address and two token URLs (operator: may inject faults, record, create devices; viewer: read-only) and stops on Ctrl-C. Open the operator URL in a browser. The two programs can also be
started by hand: `cea-studio-server --port 8765 --recordings-dir D\recordings --geometry-dir D\geometry` and any static file server for `share/cea-kinematics/ui` on port 5173 (the server's default allowed origin).

**Stop**: Ctrl-C in the launcher's console (it stops the server too), or send SIGTERM / Ctrl-Break to the launcher.

**Uninstall**: `python <dir>/cea-kinematics-swe-0.1.0/bin/uninstall.py` removes exactly the files listed in the manifest (and then the empty directories), keeps any file you modified, never leaves the
prefix, and **never touches the data directory** (recordings, imported geometry). If the server is running it reports the file as in use. `--dry-run` shows what would go. Then delete the data
directory yourself if you want the recordings gone.

## 6. Runtime configuration

| Item | Default | Notes |
|---|---|---|
| Server port | `8765` on `127.0.0.1` | `--port N` (`0` = any free port; the chosen port is in the server's first output line). IPv4 loopback only; not configurable to another address. |
| UI port | `5173` on `127.0.0.1` | launcher `--ui-port N`. The server's default origin allow-list is `http://localhost:5173` and `http://127.0.0.1:5173`; the launcher adds the origin for any other UI port; for your own static server use `--origin URL`. |
| Token lifetime | 3600 s | `--token-ttl-seconds N` (maximum 86400). Tokens are signed with a per-process random key: restarting the server invalidates all of them. |
| Data directory | `%LOCALAPPDATA%\CEA-Kinematics` (Windows); `$XDG_DATA_HOME/cea-kinematics` or `~/.local/share/cea-kinematics` elsewhere (not verified) | launcher `--data-dir` or environment `CEA_DATA_DIR`. Contains `recordings/` and `geometry/`. |
| Recordings | `<data>/recordings/<id>.cear`, format version 1 | one session per file; plan for about 2.3 MB/s with the default fleet (measured: a 2.5 s recording with a 15k-point LiDAR was 5.8 MB). Recordings are never deleted by the application. |
| Geometry | `<data>/geometry/<tenant>/<name>.stl` + manifest | tenant is `studio`. Import with `cea-geometry import <file.stl> --geometry-dir <data>/geometry --tenant studio --name N --unit mm|cm|m|in --frame z-up|y-up` (units and frame are mandatory). |
| OGEN | not configured | `--ogen-exe PATH` or environment `CEA_OGEN_EXE`; Windows only; needs an OpenGL-capable desktop session; work files under `<geometry>/.ogen-work`. On other platforms the adapter reports itself unsupported. |
| Running the server directly | recordings in `./cea-recordings`, geometry in `./cea-geometry` relative to the working directory | the launcher always sets both explicitly |
| Connection limit | 64, global | fixed in this release |
| Logging | standard output / error only | no log files are written; the first output line is JSON and contains the tokens |
| Build-time only | `BLACKBOX_DEPS_CACHE`, `CEA_STATIC_RUNTIME` | |
| Test-time only | `CEA_STUDIO_SERVER`, `CEA_GEOMETRY_TOOL`, `CEA_OGEN_EXE` | point the UI end-to-end tests at another build or at an installed package |

## 7. Clean-start verification procedure

1. Check the zip against its `.sha256`.
2. `python software/scripts/smoke_install.py --package <zip>`: it extracts into a new temporary directory with the toolchain removed from `PATH`, verifies every file, runs the programs, imports a
   generated STL, starts the Studio headlessly (`cea_launch.py --check`), proves the ports are not reachable on the machine's LAN address, uninstalls, and confirms the data directory survived. It must end with `smoke test passed`.
3. Manually: run the launcher, open the operator URL, expect the status `connected`, the 3D panel showing a LiDAR point cloud, `Rec` / `Stop` producing an entry in `Recordings`, and the Panels menu offering
   *Intelligence*. Stop, start again, and confirm the recording is still listed (it is read from the data directory).
4. From a source checkout (optional): `CEA_STUDIO_SERVER=<dir>/bin/cea-studio-server.exe CEA_GEOMETRY_TOOL=<dir>/bin/cea-geometry.exe npx vitest run` in `software/ui` runs every UI suite (171 tests) against the
   installed binaries. The request-latency regression test is the part that matters for the Release server (section 9). To investigate a suspected stall:
   `node software/scripts/ws_stall_harness.mjs --server <dir>/bin/cea-studio-server.exe --clients 2 --secs 15 [--proxy --dump timeline.txt]` (exit status 0 = every request answered within 2 s).

## 8. Operations and test-suite notes

* **Backup / move**: copy the data directory while the server is stopped. **Upgrade**: unzip the new package into a new directory (or uninstall the old one), start it with the same data directory; `.cear` format version 1 is unchanged.
* **Disk**: recordings grow fast with LiDAR; there is no retention policy. Watch the data directory.
* **Capacity**: one default LiDAR costs about 10 ms of the 100 ms pump period in a Release build; a mixed fleet of a few rovers is the practical limit (see `HARDENING.md`).
* **Known flakes in the test suites** are listed in section 8 and `HARDENING.md`.

### Test-suite notes

* The CloudCaisson MVCC / deadlock stress tests (`MvccConcurrency.*`, `Deadlock.Mvcc*`, `MvccHistories.*`) are intermittent under load in **Release** builds: they assert that contention happened ("retries > 0",
  "dirty write-backs > 100") or that no update was lost, and failed in under 0.2 s in several full parallel runs while passing every time when run alone. They are CloudCaisson code, unrelated to the IXWebSocket patch;
  they were not investigated here. `FailoverRto` and `Scheduler.DecisionsStayFastAtScale` are the other known load-sensitive tests (`HARDENING.md`).
* Use `ctest -j4`, not `-j8`; on a busy machine add `--repeat until-pass:3` and read which tests needed a retry (the log shows each failed attempt).

## 9. Known issues, the IXWebSocket stall, and release blockers

1. **Fixed in M9: IXWebSocket Windows read-thread stall (verified on Windows only).**
   * *Symptom.* Against a Release-built `cea-studio-server`, with two or more clients streaming the default fleet, a request intermittently got no reply for 5 s or more (Node.js clients; a browser saw 1.4 to 2 s delays). The
     UI end-to-end suites failed 5 to 8 of 19 tests against a Release server.
   * *Where the stall is.* After the request's bytes reach the server's socket and before IXWebSocket calls our callback. A logging TCP proxy showed the client's 30-byte request flushed to the server socket while the server's
     receive callback never ran; the connection's sender thread kept sending telemetry normally (empty send buffer) and the other connection kept working; a watchdog reported the stalled connection's read thread **still waiting
     after 1.5 s with 30 unread bytes queued on its socket**.
   * *Cause.* IXWebSocket 11.4.6 sets `_blockingSend = true` for every server connection (`ixwebsocket/IXWebSocketTransport.cpp`, `connectToSocket`). With that setting, `sendBinary` called from a thread other than the connection's
     read thread (our per-connection sender thread) also flushes the send buffer on the calling thread, which runs a second poll on the same socket; on Windows that poll uses `WSAEventSelect` and waits on the same interrupt event
     as the read thread. **The exact internal event-registration interleaving was not reconstructed**; what was established is that the read thread stays blocked with request bytes queued and that turning blocking sends off
     removes the stall.
   * *Controlled A/B (same binary, only blocking sends switched).* Harness, 2 clients: stalls in **8 of 8** runs with blocking sends, **0 of 8** without. UI integration suites against the Release server: **7, 7 and 8 of 19** failed with
     blocking sends, **19 / 19** in three runs without. The sanitizer build publishes about three times slower and did not stall in 12 runs, nor with extra drones raising its rate above Release's, so the race is
     timing-dependent; the sanitizer build is not shown to be immune.
   * *Correction.* `_blockingSend = false;` for server connections, applied as a one-line patch to the pinned source: `software/cmake/CeaStudioDeps.cmake` passes
     `PATCH_COMMAND ${CMAKE_COMMAND} -P cmake/patch_ixwebsocket.cmake` to `FetchContent_Declare`. The script is deterministic (one fixed replacement), idempotent (an already patched tree is accepted), and strict (a version other
     than 11.4.6, a missing line or a duplicated line stops the configure with an error). The downloaded archive and its SHA-256 pin are unchanged; nothing in our transport or gateway code changed. Sends now only queue data and
     wake the connection's read thread, which flushes; memory per connection stays bounded by our existing `bufferedAmount()` gate (4 MB), and the slow-client, abrupt-disconnect and shutdown tests (`StudioWs.*`) pass in both the
     Release and the sanitizer full runs.
   * *Regression coverage.* `ui/tests/ws-request-latency.integration.test.ts`: two clients, all seven default topics, `list_recordings` every 100 ms for 15 s; fails on any request unanswered after 5 s or slower than 2 s and prints
     which request, when, the telemetry frames received and the server's stderr. **It only means something against a Release-built server** (`CEA_STUDIO_SERVER=<Release cea-studio-server>`; it prints a warning otherwise): the
     sanitizer build passes it with or without the patch. It passes against the patched packaged server and failed 2 of 3 runs against the unpatched package. `scripts/ws_stall_harness.mjs` is the retained diagnostic
     (`--proxy` shows whether request bytes reached the server socket; `--dump` writes the merged timeline; exit status 1 on a slow or lost request).
   * *Not verified.* Linux and macOS (the source line is the same, but the analysis and the fix were only exercised on Windows).
2. **No TLS / Noise; tokens are printed on the console and cannot be revoked** (section 1). Remote deployment is a blocker.
3. **Connection limit is global** (64): a local process can occupy it. Analysis of a recording runs on the requesting connection and is bounded by 2 M messages / 20 s.
4. **Platforms**: only Windows + LLVM-MinGW was built and tested. Linux and macOS builds and ThreadSanitizer are defined in CI but unverified; the OGEN adapter is Windows-only.
5. Release binaries contain no sanitizers; the sanitizer test run and the Release test run are separate evidence, not the same binaries.
6. Intermittent CloudCaisson stress tests in Release builds (section 8).
7. Everything is simulated: no result says anything about physical sensors or vehicles.
