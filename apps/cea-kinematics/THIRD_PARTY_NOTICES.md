# Third-party notices

This repository does not vendor third-party source code. The components below are fetched or required when the software
is built or run, and remain under their own licences. Versions are the ones pinned in the repository.

| Component | Version | Licence | How it is used |
| :--- | :--- | :--- | :--- |
| [CloudCaisson](https://github.com/seekumuran/cloudcaisson) | see `docs/CLOUDCAISSON_INTEGRATION.md` | Apache-2.0 | Parent build and infrastructure dependency; **not included** in this repository |
| [IXWebSocket](https://github.com/machinezone/IXWebSocket) | 11.4.6 (SHA-256 pinned in `software/cmake/CeaStudioDeps.cmake`) | BSD-3-Clause | WebSocket transport of `cea-studio-server`, fetched at configure time; one line is patched by `software/cmake/patch_ixwebsocket.cmake` (server sends become non-blocking). The patch is applied to the downloaded copy only; no IXWebSocket source is stored here. |
| GoogleTest | pinned by CloudCaisson | BSD-3-Clause | C++ unit tests (fetched by CloudCaisson) |
| [React](https://react.dev/) / react-dom | 18.3.1 | MIT | Studio UI, bundled by Vite |
| [Three.js](https://threejs.org/) | 0.170.0 | MIT | Studio 3D viewport, bundled |
| [uPlot](https://github.com/leeoniya/uPlot) | 1.6.32 | MIT | Studio plots, bundled |
| [FlexLayout](https://github.com/caldera/FlexLayout) (`flexlayout-react`) | 0.8.19 | ISC | Studio docking layout, bundled |
| [OGEN (open-geometry-engine)](https://github.com/seekumuran/open-geometry-engine) | 1.1.0 | MIT | Optional external geometry engine and the source of the STL/CAD test fixtures; the simulation models in `hardware/simulation/` are made with it but are CC0, created by Kumaran (see `LICENSING.md`) |

Development-only tools (TypeScript, Vite, Vitest, Testing Library, jsdom) are used to build and test the UI and are not
distributed in the packaged release. Exact transitive dependency versions are in `software/ui/package-lock.json`.

The Studio screenshots in `software/assets/` show the CEA-Kinematics UI only. A third-party Foxglove Studio screenshot
that the original project used as a design reference is **not** distributed here.
