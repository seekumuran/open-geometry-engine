// cea-geometry-bench: measures triangle-mesh geometry on the machine it runs on.
//   BUILD    TriangleMesh construction (weld + validate + content hash + BVH) at ~1k / ~10k / ~100k triangles, and its memory
//   RAYCAST  single-ray latency through the BVH (and, for the 1k scene, through the brute-force reference)
//   QUERY    blocked_xy and distance_to_point latency
//   LIDAR    one default 32 x 480 scan (15 360 rays) of the same scene as a TriangleMesh and as analytic boxes (the existing
//            Environment shapes, tested one by one): this is the number that decides how many rovers one pump thread can drive
// The scene is a deterministic "city": N boxes (12 triangles each) of random footprint and height scattered over 400 x 400 m, none within 5 m
// of the sensor at the origin. It is synthetic; real CAD meshes have different triangle shapes and clustering.
// Usage: cea-geometry-bench [--scans N]. Quote numbers only with the BUILD line (Debug/sanitizer builds are for relative use).

#include "blackbox/geometry/mesh.hpp"
#include "blackbox/robotics/environment.hpp"
#include "blackbox/robotics/sensors.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>

#if defined(_WIN32)
#include <windows.h>
#include <psapi.h>
#endif

using namespace blackbox;
using Clock = std::chrono::steady_clock;

namespace {

double ms(Clock::duration d) { return std::chrono::duration<double, std::milli>(d).count(); }
double percentile(std::vector<double> v, double p) {
    std::sort(v.begin(), v.end());
    return v.empty() ? 0 : v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))];
}

struct Box {
    double x0, y0, x1, y1, h;
};

std::vector<Box> city(std::size_t n) {
    std::mt19937 g(2024);
    std::uniform_real_distribution<double> pos(-200, 200), size(2, 14), height(3, 30);
    std::vector<Box> boxes;
    while (boxes.size() < n) {
        const double x = pos(g), y = pos(g), w = size(g), d = size(g);
        if (std::abs(x) < 5 + w && std::abs(y) < 5 + d) continue;   // keep the sensor's surroundings clear
        boxes.push_back({x, y, x + w, y + d, height(g)});
    }
    return boxes;
}

std::vector<float> soup_of(const std::vector<Box>& boxes) {
    std::vector<float> s;
    const int tri[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    for (const Box& b : boxes) {
        const float p[8][3] = {{float(b.x0), float(b.y0), 0}, {float(b.x1), float(b.y0), 0}, {float(b.x1), float(b.y1), 0}, {float(b.x0), float(b.y1), 0},
                               {float(b.x0), float(b.y0), float(b.h)}, {float(b.x1), float(b.y0), float(b.h)}, {float(b.x1), float(b.y1), float(b.h)}, {float(b.x0), float(b.y1), float(b.h)}};
        for (const auto& t : tri)
            for (const int v : t)
                for (int a = 0; a < 3; ++a) s.push_back(p[v][a]);
    }
    return s;
}

double rss_mb() {
#if defined(_WIN32)
    PROCESS_MEMORY_COUNTERS pmc{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &pmc, sizeof pmc)) return static_cast<double>(pmc.PeakWorkingSetSize) / (1 << 20);
#endif
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    int scans = 5;
    for (int i = 1; i + 1 < argc; i += 2)
        if (std::string(argv[i]) == "--scans") scans = std::atoi(argv[i + 1]);
#ifdef NDEBUG
    std::printf("BUILD: NDEBUG defined (optimised, no assertions)\n");
#else
    std::printf("BUILD: NDEBUG not defined (Debug and/or sanitizers): relative numbers only, not performance\n");
#endif
    for (const std::size_t boxes : {84u, 834u, 8334u}) {
        const auto layout = city(boxes);
        const auto soup = soup_of(layout);
        const auto t0 = Clock::now();
        const geometry::MeshResult built = geometry::TriangleMesh::build_from_soup(soup);
        const double build_ms = ms(Clock::now() - t0);
        if (!built.ok()) {
            std::fprintf(stderr, "build failed: %s\n", built.error.message.c_str());
            return 1;
        }
        const auto& mesh = built.mesh;
        std::printf("\nSCENE %zu triangles (%zu vertices after welding): BUILD %.2f ms, mesh %.2f MB, hash %.12s...\n", mesh->triangle_count(), mesh->vertex_count(), build_ms,
                    static_cast<double>(mesh->memory_bytes()) / (1 << 20), mesh->content_hash().c_str());

        // ---- single-ray latency
        std::mt19937 g(5);
        std::uniform_real_distribution<double> angle(0, 6.283185307179586), el(-0.4, 0.15);
        constexpr int kRays = 200'000;
        std::vector<geometry::Vec3> dirs(kRays);
        for (auto& d : dirs) {
            const double a = angle(g), e = el(g);
            d = {std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
        }
        std::size_t hits = 0;
        const auto r0 = Clock::now();
        for (const auto& d : dirs) {
            geometry::RayHit h;
            hits += mesh->raycast({0, 0, 1.8}, d, 80.0, h) ? 1 : 0;
        }
        const double ray_ns = ms(Clock::now() - r0) * 1e6 / kRays;
        std::printf("RAYCAST bvh: %.0f ns/ray (%.1f%% of rays hit within 80 m)", ray_ns, 100.0 * static_cast<double>(hits) / kRays);
        if (mesh->triangle_count() <= 12'000) {
            const int n = 20'000;
            const auto b0 = Clock::now();
            for (int i = 0; i < n; ++i) {
                geometry::RayHit h;
                (void)mesh->raycast_reference({0, 0, 1.8}, dirs[static_cast<std::size_t>(i)], 80.0, h);
            }
            const double ref_ns = ms(Clock::now() - b0) * 1e6 / n;
            std::printf("   brute force: %.0f ns/ray (BVH is %.0fx faster)", ref_ns, ref_ns / ray_ns);
        }
        std::printf("\n");

        // ---- other queries
        std::uniform_real_distribution<double> p(-150, 150);
        const auto q0 = Clock::now();
        std::size_t blocked = 0;
        for (int i = 0; i < 100'000; ++i) blocked += mesh->blocked_xy(p(g), p(g), 0.6, 0.3, 2.3) ? 1 : 0;
        const double blocked_ns = ms(Clock::now() - q0) * 1e6 / 100'000;
        const auto d0 = Clock::now();
        double acc = 0;
        for (int i = 0; i < 100'000; ++i) acc += mesh->distance_to_point({p(g), p(g), 1.0});
        const double dist_ns = ms(Clock::now() - d0) * 1e6 / 100'000;
        std::printf("QUERY   blocked_xy %.0f ns (%zu of 100000 blocked)   distance_to_point %.0f ns (checksum %.1f)\n", blocked_ns, blocked, dist_ns, acc);

        // ---- a full LiDAR scan, mesh vs the same boxes as analytic shapes
        robotics::Environment mesh_env = robotics::Environment::preset("empty").value(), box_env = robotics::Environment::preset("empty").value();
        (void)mesh_env.add_mesh(mesh, {}, "city", 0.4f);
        for (const Box& b : layout) {
            robotics::Shape s;
            s.kind = robotics::ShapeKind::box;
            s.lo = {b.x0, b.y0, 0};
            s.hi = {b.x1, b.y1, b.h};
            s.reflectivity = 0.4f;
            box_env.add(std::move(s));
        }
        robotics::LidarModel lidar;
        robotics::VehicleState v;
        const auto scan = [&](const robotics::Environment& env, int n) {
            robotics::SampleContext c;
            c.env = &env;
            c.vehicle = &v;
            c.now_ns = 1'800'000'000'000'000'000;
            std::size_t points = 0;
            std::vector<double> each;
            for (int i = 0; i < n; ++i) {
                c.now_ns += 100'000'000;
                const auto s0 = Clock::now();
                points = static_cast<std::size_t>(std::get<std::int64_t>(lidar.sample(c, robotics::SampleMode::normal).fields.at("point_count")));
                each.push_back(ms(Clock::now() - s0));
            }
            return std::pair{percentile(each, 0.5), points};
        };
        const auto [mesh_ms, mesh_pts] = scan(mesh_env, scans);
        const auto [box_ms, box_pts] = scan(box_env, std::max(1, scans / 2));
        std::printf("LIDAR   default 32x480 scan: mesh %.2f ms (%zu returns) | %zu analytic boxes %.2f ms (%zu returns) | mesh/analytic %.2fx\n", mesh_ms, mesh_pts, layout.size(), box_ms, box_pts,
                    mesh_ms / box_ms);
        std::printf("        => at 10 Hz one pump thread (100 ms) fits about %.0f such LiDARs on this scene (mesh)\n", 100.0 / mesh_ms);
    }
    std::printf("\nPEAK working set: %.0f MB\n", rss_mb());
    return 0;
}
