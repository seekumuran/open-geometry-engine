# OGEN 2.0.0 release notes

## New in 2.0.0

**CEA-Kinematics (`apps/cea-kinematics`)** is now part of the OGEN tree: the robotics workspace
(virtual rover and quadcopter, LiDAR / GPS / IMU models, fault injection, `.cear` recording and
playback, an Intelligence panel and the browser-based CEA-Kinematics Studio). Its geometry
integration (milestone 6) uses OGEN through the optional PAI process adapter.

- Imported as source from the standalone project; see `apps/cea-kinematics/README.md` and
  `apps/cea-kinematics/RELEASE_NOTES.md` (its own version, 0.1.0).
- **Not wired into the OGEN CMake build.** It is an extension of CloudCaisson and builds only inside
  a CloudCaisson checkout (`apps/cea-kinematics/docs/CLOUDCAISSON_INTEGRATION.md`). Building OGEN
  does not build it and does not need it.
- Simulation only: nothing has been validated against physical hardware. Verified on Windows 11
  with LLVM-MinGW only; local use only (no TLS).
- Version bump 1.1.0 -> 2.0.0 (`Ogen/Version.h`: 20000). No OGEN engine API change is part of this
  import.

---

# OGEN 1.1.0 release notes

**OGEN (Open Geometry Engine)** is the new name of PHISIKS. 1.1.0 is the first release under it; code
and files written for PHISIKS keep working (see the README, "Renamed from PHISIKS").

OGEN is a modular, resource-aware 3D engineering visualisation and simulation engine with an
integrated editor, CAD modelling capabilities, a reusable C++ SDK and controlled external-agent
integration. It is written in C++20 on OpenGL (4.6, with a 4.1 tier for older GPUs and macOS),
runs on integrated GPUs, needs no cloud service and contains no AI.

1.1.0 is the planned final feature release. It turns the 1.0 demo collection into a product: the
`Ogen` editor opens an empty document, and the samples and showcases are separate programs.

## New in 1.1.0

**Editor**
- **Undo / redo** for every edit made in edit mode (inspector values, gizmo transforms, create /
  delete / duplicate, re-parenting, components, materials, asset assignments, CAD edits, agent
  edits). A continuous interaction is one step; the history keeps 256 steps or 64 MiB.
- **Edit / play separation:** Play captures the authored scene, Stop restores it exactly; saving,
  undo and CAD editing are disabled while playing.
- **Scene format 2:** every component is stored (joints, scripts, terrain, ... were dropped before),
  entities have stable ids, version-1 files are migrated, saves are atomic and a damaged or newer
  file never replaces the open scene.

**Asset pipeline**
- Projects (`assets/` + `scenes/`) with an asset database: stable ids in `.meta` files, import,
  duplicate detection, rename / move tracking (in the editor or outside it), missing-asset
  reports, reimport on change, `asset:<id>/<name>` references in scenes.
- An ASSETS browser: folders, search, type filter, metadata, import, assign, add to scene.
- STL meshes (binary and ASCII) join OBJ, glTF / GLB, PNG / JPG / TGA / BMP and WAV.

**CAD modelling** ([docs/CAD.md](docs/CAD.md))
- Constrained 2D sketches (points, lines, circles, arcs; 21 geometric constraints and dimensions)
  with a numerical solver that reports degrees of freedom and conflicting constraints.
- Parametric parts: named parameters and expressions, and a feature history (extrude, revolve,
  box / cylinder / sphere, fillet, chamfer, booleans, linear / circular patterns, mirror, import)
  with dependency checks, suppress, roll back and per-feature errors.
- Exact B-rep geometry, measurement and STEP / IGES / STL / BREP exchange through
  **Open CASCADE Technology 7.9.3**, behind an OGEN-owned interface in a shared library
  (`OgenCad`). Built from source by `tools/build_occt.py`; LGPL-2.1 with the OCCT exception,
  linked dynamically (see THIRD_PARTY_NOTICES.md).
- An editor workspace: sketch editing in the viewport, face / edge picking, inspection, export, and
  STEP / IGES / `.ogcad` assets as parts. CAD parts are saved with scenes and are undoable.

**SDK** ([SDK.md](SDK.md))
- `cmake --install ... --component sdk` installs headers, libraries and a CMake package:
  `find_package(OGEN)` with `Ogen::Core`, `Ogen::Cad`, `Ogen::Editor`, `Ogen::PAI`.
- `examples/sdk_consumer` builds out of tree against the installed package (ctest `SdkConsumer`).
- `Ogen/Version.h` is generated from the project version.

**PAI, the OGEN Agent Interface** ([docs/PAI.md](docs/PAI.md))
- JSON-RPC 2.0 over the editor's stdin / stdout for an external program you start (an agent's tool
  layer, a script, a test tool). Off unless the editor is started with `--pai`.
- 35 methods: inspection, editing (one undo step each), simulation control and CAD parts, with
  separate read / write / simulate permissions, no file paths, no code execution and request limits.
- `examples/pai_client/pai_client.py`: client library, demo and protocol checks (ctest `PaiProtocol`).

**Packaging**
- Release archives are built only by the `release` workflow with released toolchains; each
  contains `BUILD_INFO.txt` (commit, CI run, compiler, toolchain) and the release has
  `SHA256SUMS.txt`. Configure refuses to package with preview toolchains.

## Verification

| Check | Where | Result |
|---|---|---|
| Unit tests (175 cases, 13 for CAD) | Windows, local | pass |
| Runtime tests on the real renderer: OpenGL 4.6 / 4.1 (editor, undo, edit / play, assets, CAD workflow, samples, showcases) | Windows, Intel UHD, local | all checks pass on both tiers |
| CAD workspace driven by real UI input (sketch, constrain, extrude) at 9 resolution / scale combinations | Windows, local | pass |
| PAI protocol, permission and safety checks | Windows, local | pass |
| SDK install + out-of-tree consumer build and run | Windows, local | pass |
| Linux (GCC) and macOS (Apple Clang) builds, headless tests, Linux runtime tests on Mesa llvmpipe | GitHub Actions | see the CI run for the release commit |
| Release archives | GitHub Actions `release` workflow | see the release page (BUILD_INFO.txt, SHA256SUMS.txt) |

Not verified: macOS rendering (no OpenGL-capable runner or Mac was available; macOS is
experimental), Linux on a hardware GPU, AMD / NVIDIA GPUs on Windows, the CAD UI on a touch or pen
device. See [KNOWN_ISSUES.md](KNOWN_ISSUES.md).

## Compatibility

- Scene files: format 2; version-1 files load and are migrated. CAD documents: `ogen-cad` 1.
- Programs from 1.0 renamed: `PhisiksLab` is now `Ogen` (the editor) and `OgenSamples` (the samples).
- The product is renamed OGEN (was PHISIKS): deprecated aliases keep PHISIKS-era code, CMake projects and files working (README, "Renamed from PHISIKS").
- The SDK is new: there is no 1.0 SDK to stay compatible with.
