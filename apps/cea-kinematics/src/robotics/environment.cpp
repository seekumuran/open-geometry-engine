#include "blackbox/robotics/environment.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <numbers>

namespace blackbox::robotics {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();

Shape make_box(std::string name, Vec3 lo, Vec3 hi, float refl) {
    Shape s;
    s.kind = ShapeKind::box;
    s.name = std::move(name);
    s.lo = lo;
    s.hi = hi;
    s.reflectivity = refl;
    return s;
}
Shape make_cylinder(std::string name, double cx, double cy, double r, double h, float refl) {
    Shape s;
    s.kind = ShapeKind::cylinder;
    s.name = std::move(name);
    s.lo = {cx, cy, 0};
    s.hi = {cx, cy, h};
    s.radius = r;
    s.reflectivity = refl;
    return s;
}
Shape make_sphere(std::string name, Vec3 c, double r, float refl) {
    Shape s;
    s.kind = ShapeKind::sphere;
    s.name = std::move(name);
    s.lo = c;
    s.radius = r;
    s.reflectivity = refl;
    return s;
}

double hit_box(const Vec3& o, const Vec3& d, const Vec3& lo, const Vec3& hi, double limit) {
    double t0 = 0, t1 = limit;
    const std::array<double, 3> oo{o.x, o.y, o.z}, dd{d.x, d.y, d.z}, l{lo.x, lo.y, lo.z}, h{hi.x, hi.y, hi.z};
    for (std::size_t i = 0; i < 3; ++i) {
        if (std::abs(dd[i]) < 1e-12) {
            if (oo[i] < l[i] || oo[i] > h[i]) return kInf;
            continue;
        }
        double a = (l[i] - oo[i]) / dd[i], b = (h[i] - oo[i]) / dd[i];
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a);
        t1 = std::min(t1, b);
        if (t0 > t1) return kInf;
    }
    return t0 > 0 ? t0 : kInf;
}

double hit_cylinder(const Vec3& o, const Vec3& d, double cx, double cy, double r, double z0, double z1) {
    const double ox = o.x - cx, oy = o.y - cy;
    const double a = d.x * d.x + d.y * d.y;
    if (a < 1e-12) return kInf;
    const double b = ox * d.x + oy * d.y;
    const double k = ox * ox + oy * oy - r * r;
    const double disc = b * b - a * k;
    if (disc < 0) return kInf;
    const double t = (-b - std::sqrt(disc)) / a;
    if (t <= 0) return kInf;
    const double z = o.z + t * d.z;
    return (z >= z0 && z <= z1) ? t : kInf;
}

double hit_sphere(const Vec3& o, const Vec3& d, const Vec3& c, double r) {
    const double ox = o.x - c.x, oy = o.y - c.y, oz = o.z - c.z;
    const double b = ox * d.x + oy * d.y + oz * d.z;
    const double k = ox * ox + oy * oy + oz * oz - r * r;
    const double disc = b * b - k;
    if (disc < 0) return kInf;
    const double t = -b - std::sqrt(disc);
    return t > 0 ? t : kInf;
}

Vec3 shifted(const Vec3& v, const Vec3& off) { return {v.x + off.x, v.y + off.y, v.z + off.z}; }

bool parse_numbers(std::string_view text, std::size_t count, std::vector<double>& out) {
    out.clear();
    const std::string s(text);
    std::size_t pos = 0;
    while (pos <= s.size()) {
        const std::size_t comma = s.find(',', pos);
        const std::string tok = s.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos);
        char* end = nullptr;
        const double v = std::strtod(tok.c_str(), &end);
        if (tok.empty() || *end != '\0' || !std::isfinite(v)) return false;
        out.push_back(v);
        if (comma == std::string::npos) break;
        pos = comma + 1;
    }
    return out.size() == count;
}

}  // namespace

Vec3 Motion::offset(double t) const noexcept {
    double k = 0;
    if (kind == Kind::sine) {
        k = amplitude * std::sin(omega * t + phase);
    } else if (kind == Kind::linear && amplitude > 0) {
        const double span = 4.0 * amplitude, u = std::fmod(std::abs(omega) * t, span);
        k = (u < span / 2 ? u : span - u) - amplitude;
    }
    return {axis.x * k, axis.y * k, axis.z * k};
}

float Environment::ground_reflectivity_at(double x, double y) const noexcept {
    for (const GroundBand& b : bands_) {
        const double ay = b.mirror ? std::abs(y) : y;
        if (ay < b.y_lo || ay >= b.y_hi) continue;
        if (b.dash_period > 0 && std::fmod(std::fmod(x, b.dash_period) + b.dash_period, b.dash_period) >= b.dash_on) continue;
        return b.reflectivity;
    }
    return ground_reflectivity_;
}

namespace {

/// Conservative ray / axis-aligned-box overlap test used only to SKIP shapes the ray cannot reach: it multiplies by a precomputed
/// reciprocal (no divisions) and widens every bound by kPad, so it can never reject a shape the exact test would hit. Shapes that
/// pass still go through the exact hit_* functions, so results are bit-identical to testing every shape.
struct RayInv {
    double ox, oy, oz;
    double ix, iy, iz;
    bool px, py, pz;  // direction component (almost) zero: the ray is parallel to that slab
};
constexpr double kPad = 1e-7;

bool may_hit(const RayInv& r, double lx, double ly, double lz, double hx, double hy, double hz, double limit) {
    double t0 = 0, t1 = limit + kPad;
    const auto slab = [&](bool parallel, double o, double inv, double lo, double hi) {
        if (parallel) return o >= lo - kPad && o <= hi + kPad;
        double a = (lo - kPad - o) * inv, b = (hi + kPad - o) * inv;
        if (a > b) std::swap(a, b);
        t0 = std::max(t0, a);
        t1 = std::min(t1, b);
        return t0 <= t1;
    };
    return slab(r.px, r.ox, r.ix, lx, hx) && slab(r.py, r.oy, r.iy, ly, hy) && slab(r.pz, r.oz, r.iz, lz, hz);
}

}  // namespace

template <bool Prefilter>
std::optional<RayHit> Environment::raycast_impl(const Vec3& o, const Vec3& d, double max_range, double t) const noexcept {
    double best = kInf;
    float refl = 0;
    int object = -1;
    if (d.z < -1e-9) {  // ground plane z = 0
        const double tg = -o.z / d.z;
        if (tg > 0) best = tg;
    }
    const bool ground = best < kInf;
    RayInv ri{o.x, o.y, o.z, 0, 0, 0, std::abs(d.x) < 1e-12, std::abs(d.y) < 1e-12, std::abs(d.z) < 1e-12};
    if constexpr (Prefilter) {
        if (!ri.px) ri.ix = 1.0 / d.x;
        if (!ri.py) ri.iy = 1.0 / d.y;
        if (!ri.pz) ri.iz = 1.0 / d.z;
    }
    for (std::size_t i = 0; i < shapes_.size(); ++i) {
        const Shape& s = shapes_[i];
        const Vec3 off = s.is_static() ? Vec3{} : s.motion.offset(t);
        if constexpr (Prefilter) {
            const double limit = std::min(best, max_range);
            bool reach = true;
            switch (s.kind) {
                case ShapeKind::box: reach = may_hit(ri, s.lo.x + off.x, s.lo.y + off.y, s.lo.z + off.z, s.hi.x + off.x, s.hi.y + off.y, s.hi.z + off.z, limit); break;
                case ShapeKind::cylinder:
                    reach = may_hit(ri, s.lo.x + off.x - s.radius, s.lo.y + off.y - s.radius, s.lo.z + off.z, s.lo.x + off.x + s.radius, s.lo.y + off.y + s.radius, s.hi.z + off.z, limit);
                    break;
                case ShapeKind::sphere:
                    reach = may_hit(ri, s.lo.x + off.x - s.radius, s.lo.y + off.y - s.radius, s.lo.z + off.z - s.radius, s.lo.x + off.x + s.radius, s.lo.y + off.y + s.radius, s.lo.z + off.z + s.radius, limit);
                    break;
                case ShapeKind::mesh: break;  // the mesh has its own BVH and root-box test
            }
            if (!reach) continue;
        }
        double th = kInf;
        switch (s.kind) {
            case ShapeKind::box: th = hit_box(o, d, shifted(s.lo, off), shifted(s.hi, off), std::min(best, max_range)); break;
            case ShapeKind::cylinder: th = hit_cylinder(o, d, s.lo.x + off.x, s.lo.y + off.y, s.radius, s.lo.z + off.z, s.hi.z + off.z); break;
            case ShapeKind::sphere: th = hit_sphere(o, d, shifted(s.lo, off), s.radius); break;
            case ShapeKind::mesh: {
                if (!s.mesh) break;
                const Vec3 tr = shifted(s.lo, off);
                geometry::RayHit mh;
                if (s.mesh->raycast({o.x - tr.x, o.y - tr.y, o.z - tr.z}, d, std::min(best, max_range), mh)) th = mh.t;
                break;
            }
        }
        if (th < best) {
            best = th;
            refl = s.reflectivity;
            object = static_cast<int>(i);
        }
    }
    if (!(best > 0.0) || best > max_range) return std::nullopt;
    if (object < 0) {
        if (!ground) return std::nullopt;
        refl = ground_reflectivity_at(o.x + best * d.x, o.y + best * d.y);
    }
    return RayHit{best, refl, object};
}

std::optional<RayHit> Environment::raycast(const Vec3& o, const Vec3& d, double max_range, double t) const noexcept { return raycast_impl<true>(o, d, max_range, t); }
std::optional<RayHit> Environment::raycast_reference(const Vec3& o, const Vec3& d, double max_range, double t) const noexcept { return raycast_impl<false>(o, d, max_range, t); }

bool Environment::blocked(double x, double y, double radius, double t, double clearance_z) const noexcept {
    if (std::abs(x) + radius > half_extent_ || std::abs(y) + radius > half_extent_) return true;
    for (const Shape& s : shapes_) {
        const Vec3 off = s.is_static() ? Vec3{} : s.motion.offset(t);
        switch (s.kind) {
            case ShapeKind::box: {
                const Vec3 lo = shifted(s.lo, off), hi = shifted(s.hi, off);
                if (hi.z <= clearance_z) break;
                const double nx = std::clamp(x, lo.x, hi.x), ny = std::clamp(y, lo.y, hi.y);
                if ((x - nx) * (x - nx) + (y - ny) * (y - ny) < radius * radius) return true;
                break;
            }
            case ShapeKind::cylinder: {
                if (s.hi.z + off.z <= clearance_z) break;
                const double dx = x - (s.lo.x + off.x), dy = y - (s.lo.y + off.y), rr = radius + s.radius;
                if (dx * dx + dy * dy < rr * rr) return true;
                break;
            }
            case ShapeKind::mesh: {
                if (!s.mesh) break;
                const Vec3 tr = shifted(s.lo, off);
                if (s.mesh->blocked_xy(x - tr.x, y - tr.y, radius, clearance_z - tr.z, clearance_z + kMeshObstacleHeight - tr.z)) return true;
                break;
            }
            case ShapeKind::sphere: {
                const Vec3 c = shifted(s.lo, off);
                if (c.z - s.radius > 2.0 || c.z + s.radius <= clearance_z) break;  // canopies above vehicle height
                const double dx = x - c.x, dy = y - c.y, rr = radius + s.radius;
                if (dx * dx + dy * dy < rr * rr) return true;
                break;
            }
        }
    }
    return false;
}

bool Environment::add_mesh(std::shared_ptr<const geometry::TriangleMesh> mesh, const Vec3& translation, std::string name, float reflectivity, Motion motion) {
    if (!mesh || !(reflectivity >= 0.0f && reflectivity <= 1.0f)) return false;
    Shape s;
    s.kind = ShapeKind::mesh;
    s.name = std::move(name);
    s.lo = translation;
    s.reflectivity = reflectivity;
    s.motion = motion;
    s.mesh = std::move(mesh);
    shapes_.push_back(std::move(s));
    return true;
}

Environment Environment::street() {
    Environment e;
    e.set_half_extent(500);
    e.set_ground_reflectivity(0.08f);                  // grass
    e.add_band({0.0, 0.1, 0.85f, true, 8.0, 4.0});     // dashed centre line
    e.add_band({3.17, 3.33, 0.80f, true, 0, 0});       // edge lines
    e.add_band({0.0, 3.5, 0.12f, true, 0, 0});         // asphalt
    e.add_band({3.5, 5.5, 0.30f, true, 0, 0});         // pavement
    struct B {
        double x0, y0, x1, y1, h;
        float r;
    };
    constexpr std::array<B, 8> buildings{{
        {-45, 11, -20, 21, 8, 0.35f}, {-14, 11, 6, 21, 12, 0.30f}, {12, 11, 38, 21, 7, 0.40f}, {44, 11, 75, 21, 15, 0.33f},
        {-40, -21, -24, -11, 10, 0.32f}, {-18, -21, 2, -11, 6, 0.38f}, {8, -21, 30, -11, 13, 0.30f}, {38, -21, 70, -11, 9, 0.36f},
    }};
    int n = 0;
    for (const B& b : buildings) e.add(make_box("building-" + std::to_string(n++), {b.x0, b.y0, 0}, {b.x1, b.y1, b.h}, b.r));
    constexpr std::array<B, 4> parked{{{8, 4.0, 12.4, 5.9, 1.5, 0.62f}, {22, 4.0, 26.4, 5.9, 1.4, 0.55f},
                                       {-8, -5.9, -3.6, -4.0, 1.5, 0.60f}, {16, -5.9, 20.4, -4.0, 1.6, 0.58f}}};
    n = 0;
    for (const B& b : parked) e.add(make_box("parked-" + std::to_string(n++), {b.x0, b.y0, 0}, {b.x1, b.y1, b.h}, b.r));
    for (const double x : {-30.0, -15.0, 0.0, 15.0, 30.0, 45.0, 60.0})
        for (const double side : {1.0, -1.0}) e.add(make_cylinder("pole", x, 6.2 * side, 0.12, 7.5, 0.5f));
    for (const double x : {-25.0, 5.0, 25.0, 50.0})
        for (const double side : {1.0, -1.0}) {
            e.add(make_cylinder("trunk", x, 8.5 * side, 0.25, 3.5, 0.2f));
            e.add(make_sphere("canopy", {x, 8.5 * side, 5.0}, 2.2, 0.15f));
        }
    Shape lead = make_box("lead-car", {22.0, 0.8, 0}, {26.4, 2.6, 1.5}, 0.65f);
    lead.motion = {Motion::Kind::sine, {1, 0, 0}, 6.0, 0.2, 0.0};  // slowly changes its gap to the origin
    e.add(std::move(lead));
    return e;
}

Environment Environment::open_field() {
    Environment e;
    e.set_half_extent(200);
    e.set_ground_reflectivity(0.10f);
    e.add(make_cylinder("tree-a", 14, 6, 0.3, 4, 0.2f));
    e.add(make_cylinder("tree-b", -9, 18, 0.3, 4, 0.2f));
    e.add(make_box("shed", {25, -20, 0}, {33, -12, 3.2}, 0.4f));
    e.add(make_box("hay-bale", {6, -7, 0}, {8, -5, 1.4}, 0.3f));
    return e;
}

Environment Environment::obstacle_course() {
    Environment e;
    e.set_half_extent(100);
    e.set_ground_reflectivity(0.12f);
    constexpr int pillars = 12;
    for (int i = 0; i < pillars; ++i) {
        const double a = 2.0 * std::numbers::pi * i / pillars;
        e.add(make_cylinder("pillar-" + std::to_string(i), 20.0 * std::cos(a), 20.0 * std::sin(a), 0.5, 3.0, 0.6f));
    }
    for (int i = 0; i < 4; ++i) {
        const double y0 = (i % 2) ? 1.0 : -3.0;
        e.add(make_box("slalom-" + std::to_string(i), {6.0 + 5.0 * i, y0, 0}, {8.0 + 5.0 * i, y0 + 2.0, 1.2}, 0.5f));
    }
    return e;
}

std::optional<Environment> Environment::preset(std::string_view name) {
    if (name == "street") return street();
    if (name == "open_field") return open_field();
    if (name == "obstacle_course") return obstacle_course();
    if (name == "empty") return Environment{};
    return std::nullopt;
}

std::vector<std::string> Environment::preset_names() { return {"street", "open_field", "obstacle_course", "empty"}; }

adapters::Issues Environment::add_from_spec(std::string_view spec) {
    adapters::Issues issues;
    std::vector<Shape> parsed;
    std::size_t pos = 0;
    const std::string s(spec);
    while (pos < s.size()) {
        const std::size_t semi = s.find(';', pos);
        const std::string item = s.substr(pos, semi == std::string::npos ? std::string::npos : semi - pos);
        pos = semi == std::string::npos ? s.size() : semi + 1;
        if (item.empty()) continue;
        const std::size_t colon = item.find(':');
        const std::string kind = item.substr(0, colon);
        std::vector<double> v;
        const auto bad = [&](const char* why) { adapters::add_error(issues, "environment.object", "environment.objects", item + ": " + why); };
        if (colon == std::string::npos) {
            bad("expected kind:numbers");
            continue;
        }
        const std::string args = item.substr(colon + 1);
        if (kind == "box") {
            if (!parse_numbers(args, 7, v)) { bad("box needs 7 numbers x0,y0,z0,x1,y1,z1,refl"); continue; }
            if (!(v[0] < v[3] && v[1] < v[4] && v[2] < v[5]) || v[6] < 0 || v[6] > 1) { bad("box corners must be ordered and refl in [0,1]"); continue; }
            parsed.push_back(make_box("box", {v[0], v[1], v[2]}, {v[3], v[4], v[5]}, static_cast<float>(v[6])));
        } else if (kind == "cyl") {
            if (!parse_numbers(args, 5, v)) { bad("cyl needs 5 numbers cx,cy,radius,height,refl"); continue; }
            if (v[2] <= 0 || v[3] <= 0 || v[4] < 0 || v[4] > 1) { bad("radius/height must be > 0 and refl in [0,1]"); continue; }
            parsed.push_back(make_cylinder("cyl", v[0], v[1], v[2], v[3], static_cast<float>(v[4])));
        } else if (kind == "sphere") {
            if (!parse_numbers(args, 5, v)) { bad("sphere needs 5 numbers cx,cy,cz,radius,refl"); continue; }
            if (v[3] <= 0 || v[4] < 0 || v[4] > 1) { bad("radius must be > 0 and refl in [0,1]"); continue; }
            parsed.push_back(make_sphere("sphere", {v[0], v[1], v[2]}, v[3], static_cast<float>(v[4])));
        } else {
            bad("unknown object kind (box, cyl, sphere)");
        }
    }
    if (shapes_.size() + parsed.size() > 4096) adapters::add_error(issues, "environment.too_many", "environment.objects", "at most 4096 objects");
    if (!adapters::has_errors(issues))
        for (Shape& sh : parsed) shapes_.push_back(std::move(sh));
    return issues;
}

}  // namespace blackbox::robotics
