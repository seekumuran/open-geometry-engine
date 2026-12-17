// CeaKinematics --clip rover|drone|field [--out dir] [--clean] [--preview [--every N] [--from F] [--stop F]] [--speed X] [--max-seconds N]
// Records the CEA build-and-showcase clips (see Director.cpp). ffmpeg must be on PATH.
#include "Director.h"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <string>

#ifndef CEA_ASSETS
#define CEA_ASSETS "assets"
#endif
#ifndef OGEN_ENGINE_ASSETS
#define OGEN_ENGINE_ASSETS "assets"
#endif

int main(int argc, char** argv) {
    CeaVideo::Options o;
    o.assets = CEA_ASSETS;
    o.engineAssets = OGEN_ENGINE_ASSETS;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        const bool v = i + 1 < argc;
        if (a == "--clip" && v) o.clip = argv[++i];
        else if (a == "--out" && v) o.output = argv[++i];
        else if (a == "--preview") o.preview = true;
        else if (a == "--clean") o.clean = true;
        else if (a == "--every" && v) o.previewEvery = std::max(1, std::atoi(argv[++i]));
        else if (a == "--from" && v) o.from = std::max(0, std::atoi(argv[++i]));
        else if (a == "--stop" && v) o.stop = std::atoi(argv[++i]);
        else if (a == "--speed" && v) o.missionSpeed = float(std::atof(argv[++i]));
        else if (a == "--max-seconds" && v) o.maxSeconds = std::atoi(argv[++i]);
        else if (a == "--realtime") o.realtime = true;
        else if (a == "--frames" && v) o.frames = std::max(1, std::atoi(argv[++i]));
        else if (a == "--track" && v) o.track = argv[++i];
        else if (a == "--assets" && v) o.assets = argv[++i];
        else {
            std::fprintf(stderr, "usage: CeaKinematics --clip rover|drone|field [--out dir] [--clean] [--preview [--every N] [--from F] [--stop F]] [--speed X] [--max-seconds N]\n");
            return a == "--help" || a == "-h" ? 0 : 64;
        }
    }
    if (o.clip != "rover" && o.clip != "drone" && o.clip != "field") { std::fprintf(stderr, "--clip rover|drone|field\n"); return 64; }
    if (o.output.empty()) { std::fprintf(stderr, "--out <dir> is required\n"); return 64; }
    return CeaVideo::Record(o);
}
