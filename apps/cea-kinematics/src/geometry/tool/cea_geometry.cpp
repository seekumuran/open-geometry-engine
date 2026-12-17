// cea-geometry: offline geometry import for CEA-Kinematics-SWE. It is a thin shell over geometry::GeometryLibrary and (optionally)
// geometry::OgenAdapter; it contains no geometry logic of its own and needs no OGEN unless `ogen-build` is used.
//
//   cea-geometry inspect <file.stl> --unit mm|cm|m|in --frame z-up|y-up
//   cea-geometry import  <file.stl> --geometry-dir D --tenant T --name N --unit U --frame F
//                        [--origin external-stl|ogen-cad-document] [--document REF] [--force]
//   cea-geometry ogen-build <document.json> --ogen-exe Ogen.exe --geometry-dir D --tenant T --name N --frame F
//                        [--param name=expr]... [--force]
//
// --unit and --frame are REQUIRED for inspect/import: nothing about a file's units or axes is ever guessed. (OGEN's STL export is always
// millimetres, so `ogen-build` records mm itself; --frame is still required because OGEN does not declare which of its axes is up.)

#include "blackbox/geometry/library.hpp"
#include "blackbox/geometry/ogen.hpp"
#include "blackbox/saga/idempotency.hpp"
#include "blackbox/version.hpp"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <map>
#include <string>
#include <vector>

using namespace blackbox::geometry;
namespace fs = std::filesystem;

namespace {

struct Args {
    std::string command;
    std::vector<std::string> positional;
    std::map<std::string, std::string> opt;
    std::vector<std::string> params;
    bool force{false};
};

bool parse(int argc, char** argv, Args& a, std::string& why) {
    if (argc < 2) {
        why = "missing command";
        return false;
    }
    a.command = argv[1];
    for (int i = 2; i < argc; ++i) {
        const std::string s = argv[i];
        if (s == "--force") a.force = true;
        else if (s.rfind("--", 0) == 0) {
            if (i + 1 >= argc) {
                why = s + " needs a value";
                return false;
            }
            if (s == "--param") a.params.emplace_back(argv[++i]);
            else a.opt[s.substr(2)] = argv[++i];
        } else {
            a.positional.push_back(s);
        }
    }
    return true;
}

bool read_file(const fs::path& p, std::vector<std::byte>& out, std::string& why) {
    std::ifstream f(p, std::ios::binary);
    if (!f) {
        why = "cannot open " + p.string();
        return false;
    }
    std::vector<char> c((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    out.resize(c.size());
    if (!c.empty()) std::memcpy(out.data(), c.data(), c.size());
    return true;
}

int usage(const std::string& why) {
    std::fprintf(stderr, "cea-geometry: %s\nusage:\n  cea-geometry inspect <file.stl> --unit mm|cm|m|in --frame z-up|y-up\n"
                         "  cea-geometry import <file.stl> --geometry-dir D --tenant T --name N --unit U --frame F [--origin external-stl|ogen-cad-document] [--document REF] [--force]\n"
                         "  cea-geometry ogen-build <document.json> --ogen-exe Ogen.exe --geometry-dir D --tenant T --name N --frame F [--param name=expr]...\n",
                 why.c_str());
    return 2;
}

bool unit_frame(const Args& a, Unit& u, SourceFrame& f, std::string& why) {
    const auto uo = a.opt.find("unit"), fo = a.opt.find("frame");
    if (fo == a.opt.end() || !parse_frame(fo->second)) {
        why = "--frame z-up|y-up is required (the frame of the file's coordinates is never guessed)";
        return false;
    }
    f = *parse_frame(fo->second);
    if (uo == a.opt.end() || !parse_unit(uo->second)) {
        why = "--unit mm|cm|m|in is required (the unit of the file's coordinates is never guessed)";
        return false;
    }
    u = *parse_unit(uo->second);
    return true;
}

std::string need(const Args& a, const char* k) {
    const auto it = a.opt.find(k);
    return it == a.opt.end() ? std::string() : it->second;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "--version") == 0) {
        std::puts((std::string("cea-geometry ") + std::string(blackbox::kVersionString) + " (" + CEA_BUILD_CONFIG + ")").c_str());
        return 0;
    }
    Args a;
    std::string why;
    if (!parse(argc, argv, a, why)) return usage(why);
    if (a.positional.size() != 1) return usage("exactly one input file is required");

    if (a.command == "inspect" || a.command == "import") {
        Unit unit{};
        SourceFrame frame{};
        if (!unit_frame(a, unit, frame, why)) return usage(why);
        std::vector<std::byte> bytes;
        if (!read_file(a.positional[0], bytes, why)) {
            std::fprintf(stderr, "cea-geometry: %s\n", why.c_str());
            return 1;
        }
        if (a.command == "inspect") {
            StlOptions o;
            o.unit = unit;
            o.frame = frame;
            const MeshResult r = read_stl(bytes, o);
            if (!r.ok()) {
                std::fprintf(stderr, "refused: %s: %s\n", r.error.code.c_str(), r.error.message.c_str());
                return 1;
            }
            const Aabb& b = r.mesh->bounds();
            std::printf("encoding   %s\ntriangles  %zu\nvertices   %zu\nbounds (m, ENU)  x [%.4f, %.4f]  y [%.4f, %.4f]  z [%.4f, %.4f]\ncontent_hash %s\n", std::string(detect_stl(bytes)).c_str(), r.mesh->triangle_count(),
                        r.mesh->vertex_count(), b.lo.x, b.hi.x, b.lo.y, b.hi.y, b.lo.z, b.hi.z, r.mesh->content_hash().c_str());
            return 0;
        }
        const std::string dir = need(a, "geometry-dir"), tenant = need(a, "tenant"), name = need(a, "name");
        if (dir.empty() || tenant.empty() || name.empty()) return usage("--geometry-dir, --tenant and --name are required");
        GeometryLibrary lib(fs::absolute(dir));
        const std::string origin = a.opt.contains("origin") ? a.opt.at("origin") : "external-stl";
        std::string hash;
        const MeshError e = lib.import_stl(tenant, name, bytes, unit, frame, origin, need(a, "document"), need(a, "ogen-release"), need(a, "ogen-commit"), a.force, &hash);
        if (!e.ok()) {
            std::fprintf(stderr, "refused: %s: %s\n", e.code.c_str(), e.message.c_str());
            return 1;
        }
        std::printf("imported %s/%s (content_hash %s)\n", tenant.c_str(), name.c_str(), hash.c_str());
        return 0;
    }

    if (a.command == "ogen-build") {
        const auto fo = a.opt.find("frame");
        if (fo == a.opt.end() || !parse_frame(fo->second)) return usage("--frame z-up|y-up is required (OGEN does not declare which of its axes is up)");
        const std::string dir = need(a, "geometry-dir"), tenant = need(a, "tenant"), name = need(a, "name"), exe = need(a, "ogen-exe");
        if (dir.empty() || tenant.empty() || name.empty() || exe.empty()) return usage("--ogen-exe, --geometry-dir, --tenant and --name are required");
        std::vector<std::byte> doc;
        if (!read_file(a.positional[0], doc, why)) {
            std::fprintf(stderr, "cea-geometry: %s\n", why.c_str());
            return 1;
        }
        CadPartRequest req;
        req.name = name;
        req.document_json.assign(reinterpret_cast<const char*>(doc.data()), doc.size());
        for (const std::string& p : a.params) {
            const auto eq = p.find('=');
            if (eq == std::string::npos || eq == 0) return usage("--param needs name=expression");
            req.parameters.emplace_back(p.substr(0, eq), p.substr(eq + 1));
        }
        OgenConfig cfg;
        cfg.executable = fs::absolute(exe);
        cfg.work_dir = fs::absolute(dir) / ".ogen-work";
        OgenAdapter adapter(cfg);
        const CadPartResult r = adapter.build_part(req);
        if (!r.ok()) {
            std::fprintf(stderr, "OGEN: %s: %s\n", r.error.code.c_str(), r.error.message.c_str());
            return 1;
        }
        std::printf("OGEN %s built '%s': volume %.6g %s^3, bounds (%.4g, %.4g, %.4g)..(%.4g, %.4g, %.4g), kernel %s\n", r.engine_version.c_str(), name.c_str(), r.report.volume, r.report.unit.c_str(),
                    r.report.bounds_min.x, r.report.bounds_min.y, r.report.bounds_min.z, r.report.bounds_max.x, r.report.bounds_max.y, r.report.bounds_max.z, r.report.kernel.c_str());
        // The document reference ties the geometry to the exact document OGEN built it from.
        const auto digest = blackbox::saga::sha256(std::as_bytes(std::span(r.document_json.data(), r.document_json.size())));
        const std::string ref = "pai:cad.create:" + name + ":" + blackbox::saga::to_hex(digest).substr(0, 16);
        GeometryLibrary lib(fs::absolute(dir));
        std::string hash;
        const MeshError e = lib.import_stl(tenant, name, r.stl, Unit::millimetre, *parse_frame(fo->second), "ogen-cad-document", ref, r.engine_version, "", a.force, &hash);
        if (!e.ok()) {
            std::fprintf(stderr, "refused: %s: %s\n", e.code.c_str(), e.message.c_str());
            return 1;
        }
        std::ofstream(fs::absolute(dir) / tenant / (name + ".ogcad.json")) << r.document_json << "\n";   // the document OGEN holds, kept beside the mesh
        std::printf("imported %s/%s from OGEN (content_hash %s, document %s)\n", tenant.c_str(), name.c_str(), hash.c_str(), ref.c_str());
        return 0;
    }
    return usage("unknown command '" + a.command + "'");
}
