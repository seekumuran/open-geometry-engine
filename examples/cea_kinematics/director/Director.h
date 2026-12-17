#pragma once
// CeaKinematics video director: see Director.cpp.
#include <string>

namespace CeaVideo {
    struct Options {
        std::string clip;            // rover | drone | field
        std::string output;          // folder for <clip>.mp4, <clip>.shots.txt (or PNG stills with --preview)
        std::string assets;          // the example's asset folder (meshes/cea, meshes/kit)
        std::string engineAssets;    // the engine's asset folder (shaders/cad_edges.frag.glsl)
        bool clean = false;          // true: 3D view only (no editor UI)
        bool preview = false;
        int previewEvery = 30;
        int from = 0;                // preview: first frame written
        int stop = -1;               // preview: last frame (-1 = the whole clip)
        float missionSpeed = 1.0f;   // field clip: extra multiplier on the per-phase time-scales (FieldScene::PhaseScale)
        int maxSeconds = 150;        // field clip safety cap
        bool realtime = false;       // field clip: every phase at 1.0x (mission time = video time) instead of the time-lapse scales
        int frames = 0;              // field clip: clip length in frames (0 = 45 s); with realtime the mission need not dock inside it
        std::string track;           // field clip: write the deterministic simulation track (see Director.cpp) to this file
    };
    int Record(const Options& options);
}
