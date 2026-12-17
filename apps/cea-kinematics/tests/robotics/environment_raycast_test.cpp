// The ray-cast bounding-box pre-filter (M8 performance work) may only ever SKIP shapes the ray cannot hit. This differential test proves
// that on every preset and on random, grazing and axis-parallel rays: raycast() and raycast_reference() agree bit for bit.

#include "blackbox/robotics/environment.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <cstring>

namespace blackbox::robotics {
namespace {

struct Lcg {  // deterministic, platform independent
    std::uint64_t s{0x9E3779B97F4A7C15ull};
    double next() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<double>(s >> 11) / 9007199254740992.0;
    }
    double in(double lo, double hi) { return lo + (hi - lo) * next(); }
};

bool same(const std::optional<RayHit>& a, const std::optional<RayHit>& b) {
    if (a.has_value() != b.has_value()) return false;
    if (!a) return true;
    return std::memcmp(&a->range, &b->range, sizeof(double)) == 0 && a->reflectivity == b->reflectivity && a->object == b->object;
}

Vec3 unit(double x, double y, double z) {
    const double n = std::sqrt(x * x + y * y + z * z);
    return {x / n, y / n, z / n};
}

}  // namespace

TEST(RaycastPrefilter, IsBitIdenticalToTestingEveryShapeOnEveryPreset) {
    Lcg rng;
    std::size_t hits = 0, rays = 0;
    for (const std::string& name : Environment::preset_names()) {
        const Environment env = *Environment::preset(name);
        for (int i = 0; i < 20000; ++i) {
            const Vec3 o{rng.in(-60, 60), rng.in(-30, 30), rng.in(0.2, 6.0)};
            Vec3 d = unit(rng.in(-1, 1), rng.in(-1, 1), rng.in(-0.6, 0.4));
            if (i % 7 == 0) d = unit(1, 0, 0);                         // axis parallel
            if (i % 11 == 0) d = unit(0, rng.in(-1, 1) < 0 ? -1 : 1, 0);
            if (i % 13 == 0) d = unit(rng.in(-1, 1), 1e-13, rng.in(-0.3, 0.3));  // almost parallel to a slab
            const double t = rng.in(0, 30);  // moving shapes at various times
            const auto a = env.raycast(o, d, 80.0, t);
            const auto b = env.raycast_reference(o, d, 80.0, t);
            ASSERT_TRUE(same(a, b)) << name << " ray " << i;
            ++rays;
            hits += a.has_value();
        }
    }
    EXPECT_GT(hits, rays / 4);  // the test really exercises hits, not just misses
}

TEST(RaycastPrefilter, GrazingEdgesAndOriginsOnBoundariesAgreeToo) {
    Environment env;
    Shape box;
    box.kind = ShapeKind::box;
    box.lo = {5, -1, 0};
    box.hi = {6, 1, 2};
    env.add(box);
    Shape cyl;
    cyl.kind = ShapeKind::cylinder;
    cyl.lo = {10, 3, 0};
    cyl.hi = {10, 3, 2};
    cyl.radius = 1.0;
    env.add(cyl);
    Shape sph;
    sph.kind = ShapeKind::sphere;
    sph.lo = {8, -4, 1};
    sph.radius = 1.0;
    env.add(sph);
    Lcg rng;
    for (int i = 0; i < 20000; ++i) {
        // origins exactly on faces / tangent planes, directions through corners and tangents
        const double ox = (i % 3 == 0) ? 5.0 : rng.in(0, 4), oy = (i % 5 == 0) ? 1.0 : rng.in(-2, 2), oz = (i % 2 == 0) ? 2.0 : rng.in(0, 3);
        const Vec3 d = unit(1, (i % 4 == 0) ? 0.0 : rng.in(-0.7, 0.7), (i % 6 == 0) ? 0.0 : rng.in(-0.3, 0.3));
        ASSERT_TRUE(same(env.raycast({ox, oy, oz}, d, 50.0, 0.0), env.raycast_reference({ox, oy, oz}, d, 50.0, 0.0))) << i;
    }
}

}  // namespace blackbox::robotics
