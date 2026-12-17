#include "blackbox/geometry/mesh.hpp"

#include "blackbox/saga/idempotency.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <unordered_map>

namespace blackbox::geometry {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kEps = 1e-9;
constexpr std::size_t kLeafSize = 4;

Vec3 sub(const Vec3& a, const Vec3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 cross(const Vec3& a, const Vec3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

struct Key {
    std::uint32_t v[3];
    bool operator==(const Key& o) const noexcept { return v[0] == o.v[0] && v[1] == o.v[1] && v[2] == o.v[2]; }
};
struct KeyHash {
    std::size_t operator()(const Key& k) const noexcept {
        std::uint64_t h = 1469598103934665603ull;
        for (const std::uint32_t x : k.v) h = (h ^ x) * 1099511628211ull;
        return static_cast<std::size_t>(h);
    }
};

std::uint32_t bits_of(float f) {
    f += 0.0f;  // -0.0f becomes +0.0f so both weld to one vertex
    std::uint32_t b;
    std::memcpy(&b, &f, sizeof b);
    return b;
}

Vec3 vertex(const std::vector<float>& p, std::uint32_t i) {
    return {static_cast<double>(p[3ull * i]), static_cast<double>(p[3ull * i + 1]), static_cast<double>(p[3ull * i + 2])};
}

double plan_dist2_point_segment(double px, double py, double ax, double ay, double bx, double by) {
    const double dx = bx - ax, dy = by - ay;
    const double len2 = dx * dx + dy * dy;
    double t = len2 > 0 ? ((px - ax) * dx + (py - ay) * dy) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    const double cx = ax + t * dx - px, cy = ay + t * dy - py;
    return cx * cx + cy * cy;
}

/// Squared plan-view distance from (x, y) to the projection of triangle abc onto the xy plane.
double plan_dist2_triangle(double x, double y, const Vec3& a, const Vec3& b, const Vec3& c) {
    const double area2 = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    if (area2 != 0.0) {
        const double s0 = (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x);
        const double s1 = (c.x - b.x) * (y - b.y) - (c.y - b.y) * (x - b.x);
        const double s2 = (a.x - c.x) * (y - c.y) - (a.y - c.y) * (x - c.x);
        const bool all_pos = s0 >= 0 && s1 >= 0 && s2 >= 0, all_neg = s0 <= 0 && s1 <= 0 && s2 <= 0;
        if (all_pos || all_neg) return 0.0;
    }
    return std::min({plan_dist2_point_segment(x, y, a.x, a.y, b.x, b.y), plan_dist2_point_segment(x, y, b.x, b.y, c.x, c.y),
                     plan_dist2_point_segment(x, y, c.x, c.y, a.x, a.y)});
}

}  // namespace

bool ray_triangle(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b, const Vec3& c, double& t) noexcept {
    const Vec3 e1 = sub(b, a), e2 = sub(c, a);
    const Vec3 p = cross(d, e2);
    const double det = dot(e1, p);
    if (std::abs(det) < 1e-14) return false;  // parallel to the triangle's plane
    const double inv = 1.0 / det;
    const Vec3 s = sub(o, a);
    const double u = dot(s, p) * inv;
    if (u < -kEps || u > 1.0 + kEps) return false;
    const Vec3 q = cross(s, e1);
    const double v = dot(d, q) * inv;
    if (v < -kEps || u + v > 1.0 + kEps) return false;
    const double tt = dot(e2, q) * inv;
    if (!(tt > kEps)) return false;
    t = tt;
    return true;
}

Vec3 closest_point_on_triangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) noexcept {
    const Vec3 ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const Vec3 bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
        const double v = d1 / (d1 - d3);
        return {a.x + v * ab.x, a.y + v * ab.y, a.z + v * ab.z};
    }
    const Vec3 cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
        const double w = d2 / (d2 - d6);
        return {a.x + w * ac.x, a.y + w * ac.y, a.z + w * ac.z};
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return {b.x + w * (c.x - b.x), b.y + w * (c.y - b.y), b.z + w * (c.z - b.z)};
    }
    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom, w = vc * denom;
    return {a.x + ab.x * v + ac.x * w, a.y + ab.y * v + ac.y * w, a.z + ab.z * v + ac.z * w};
}

// --- construction -----------------------------------------------------------------------------------------------------
namespace {

MeshResult fail(std::string code, std::string message) {
    MeshResult r;
    r.error = {std::move(code), std::move(message)};
    return r;
}

}  // namespace

MeshResult TriangleMesh::build_from_soup(std::span<const float> soup, const MeshLimits& limits) {
    if (soup.size() % 9 != 0) return fail("mesh.shape", "triangle soup size is not a multiple of 9 floats");
    const std::size_t n = soup.size() / 9;
    if (n == 0) return fail("mesh.empty", "the mesh has no triangles");
    if (n > limits.max_triangles) return fail("mesh.too_many_triangles", std::to_string(n) + " triangles exceed the limit of " + std::to_string(limits.max_triangles));
    std::vector<float> positions;
    std::vector<std::uint32_t> indices;
    indices.reserve(soup.size() / 3);
    std::unordered_map<Key, std::uint32_t, KeyHash> weld;
    weld.reserve(n * 2);
    for (std::size_t i = 0; i < soup.size(); i += 3) {
        const float x = soup[i], y = soup[i + 1], z = soup[i + 2];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return fail("mesh.non_finite", "a vertex coordinate is not finite (vertex " + std::to_string(i / 3) + ")");
        if (std::abs(static_cast<double>(x)) > limits.max_extent_m || std::abs(static_cast<double>(y)) > limits.max_extent_m ||
            std::abs(static_cast<double>(z)) > limits.max_extent_m)
            return fail("mesh.bounds", "a coordinate exceeds the limit of " + std::to_string(limits.max_extent_m) + " m");
        const Key k{{bits_of(x), bits_of(y), bits_of(z)}};
        const auto [it, inserted] = weld.try_emplace(k, static_cast<std::uint32_t>(positions.size() / 3));
        if (inserted) {
            positions.push_back(x + 0.0f);
            positions.push_back(y + 0.0f);
            positions.push_back(z + 0.0f);
        }
        indices.push_back(it->second);
    }
    return build_indexed(positions, indices, limits);
}

MeshResult TriangleMesh::build_indexed(std::span<const float> positions, std::span<const std::uint32_t> indices, const MeshLimits& limits) {
    if (positions.size() % 3 != 0 || indices.size() % 3 != 0) return fail("mesh.shape", "positions/indices are not multiples of 3");
    const std::size_t n = indices.size() / 3, v = positions.size() / 3;
    if (n == 0 || v == 0) return fail("mesh.empty", "the mesh has no triangles");
    if (n > limits.max_triangles) return fail("mesh.too_many_triangles", std::to_string(n) + " triangles exceed the limit of " + std::to_string(limits.max_triangles));
    if (v > 0xFFFFFFFFull / 3) return fail("mesh.too_many_triangles", "too many vertices");
    for (const float f : positions) {
        if (!std::isfinite(f)) return fail("mesh.non_finite", "a vertex coordinate is not finite");
        if (std::abs(static_cast<double>(f)) > limits.max_extent_m) return fail("mesh.bounds", "a coordinate exceeds the limit of " + std::to_string(limits.max_extent_m) + " m");
    }
    for (const std::uint32_t i : indices)
        if (i >= v) return fail("mesh.index", "a triangle index is out of range");
    auto mesh = std::shared_ptr<TriangleMesh>(new TriangleMesh());
    mesh->positions_.assign(positions.begin(), positions.end());
    mesh->indices_.assign(indices.begin(), indices.end());
    if (limits.reject_degenerate) {
        for (std::size_t t = 0; t < n; ++t) {
            const Vec3 a = vertex(mesh->positions_, mesh->indices_[3 * t]), b = vertex(mesh->positions_, mesh->indices_[3 * t + 1]),
                       c = vertex(mesh->positions_, mesh->indices_[3 * t + 2]);
            const Vec3 cr = cross(sub(b, a), sub(c, a));
            const double area = 0.5 * std::sqrt(dot(cr, cr));
            if (!(area >= limits.min_triangle_area_m2)) return fail("mesh.degenerate", "triangle " + std::to_string(t) + " is degenerate (area " + std::to_string(area) + " m^2)");
        }
    }
    mesh->finalize();
    MeshResult r;
    r.mesh = std::move(mesh);
    return r;
}

void TriangleMesh::finalize() {
    Vec3 lo{kInf, kInf, kInf}, hi{-kInf, -kInf, -kInf};
    for (std::size_t i = 0; i < positions_.size(); i += 3) {
        lo = {std::min(lo.x, static_cast<double>(positions_[i])), std::min(lo.y, static_cast<double>(positions_[i + 1])), std::min(lo.z, static_cast<double>(positions_[i + 2]))};
        hi = {std::max(hi.x, static_cast<double>(positions_[i])), std::max(hi.y, static_cast<double>(positions_[i + 1])), std::max(hi.z, static_cast<double>(positions_[i + 2]))};
    }
    bounds_ = {lo, hi};
    // canonical hash input: "CEAMESH1", u32 vertices, u32 triangles, float32 positions, u32 indices (little-endian)
    saga::Sha256 h;
    std::vector<std::byte> buf;
    buf.reserve(16 + positions_.size() * 4 + indices_.size() * 4);
    const auto put32 = [&](std::uint32_t v) {
        for (int s = 0; s < 32; s += 8) buf.push_back(static_cast<std::byte>((v >> s) & 0xFF));
    };
    for (const char c : std::string_view("CEAMESH1")) buf.push_back(static_cast<std::byte>(c));
    put32(static_cast<std::uint32_t>(vertex_count()));
    put32(static_cast<std::uint32_t>(triangle_count()));
    for (const float f : positions_) {
        std::uint32_t b;
        std::memcpy(&b, &f, sizeof b);
        put32(b);
    }
    for (const std::uint32_t i : indices_) put32(i);
    h.update(buf);
    const auto digest = h.finish();
    hash_ = saga::to_hex(digest);
    build_bvh();
}

std::size_t TriangleMesh::memory_bytes() const noexcept {
    return positions_.capacity() * sizeof(float) + indices_.capacity() * sizeof(std::uint32_t) + nodes_.capacity() * sizeof(Node) + order_.capacity() * sizeof(std::uint32_t);
}

void TriangleMesh::build_bvh() {
    const std::size_t n = triangle_count();
    order_.resize(n);
    for (std::size_t i = 0; i < n; ++i) order_[i] = static_cast<std::uint32_t>(i);
    std::vector<float> cx(n), cy(n), cz(n), tlo(3 * n), thi(3 * n);
    for (std::size_t t = 0; t < n; ++t) {
        float lo[3] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
        float hi[3] = {std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest()};
        for (int k = 0; k < 3; ++k) {
            const std::uint32_t vi = indices_[3 * t + static_cast<std::size_t>(k)];
            for (int a = 0; a < 3; ++a) {
                const float f = positions_[3ull * vi + static_cast<std::size_t>(a)];
                lo[a] = std::min(lo[a], f);
                hi[a] = std::max(hi[a], f);
            }
        }
        for (int a = 0; a < 3; ++a) {
            tlo[3 * t + static_cast<std::size_t>(a)] = lo[a];
            thi[3 * t + static_cast<std::size_t>(a)] = hi[a];
        }
        cx[t] = 0.5f * (lo[0] + hi[0]);
        cy[t] = 0.5f * (lo[1] + hi[1]);
        cz[t] = 0.5f * (lo[2] + hi[2]);
    }
    nodes_.clear();
    nodes_.reserve(2 * n / kLeafSize + 2);
    struct Task {
        std::uint32_t node, b, e;
    };
    nodes_.push_back({});
    std::vector<Task> stack{{0, 0, static_cast<std::uint32_t>(n)}};
    while (!stack.empty()) {
        const Task task = stack.back();
        stack.pop_back();
        float lo[3] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
        float hi[3] = {std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest()};
        float clo[3] = {lo[0], lo[1], lo[2]}, chi[3] = {hi[0], hi[1], hi[2]};
        for (std::uint32_t s = task.b; s < task.e; ++s) {
            const std::uint32_t t = order_[s];
            const float c[3] = {cx[t], cy[t], cz[t]};
            for (int a = 0; a < 3; ++a) {
                lo[a] = std::min(lo[a], tlo[3ull * t + static_cast<std::size_t>(a)]);
                hi[a] = std::max(hi[a], thi[3ull * t + static_cast<std::size_t>(a)]);
                clo[a] = std::min(clo[a], c[a]);
                chi[a] = std::max(chi[a], c[a]);
            }
        }
        Node node{};
        for (int a = 0; a < 3; ++a) {
            node.lo[a] = lo[a];
            node.hi[a] = hi[a];
        }
        const std::uint32_t count = task.e - task.b;
        if (count <= kLeafSize) {
            node.first = task.b;
            node.count = count;
            nodes_[task.node] = node;
            continue;
        }
        int axis = 0;
        float best = chi[0] - clo[0];
        for (int a = 1; a < 3; ++a)
            if (chi[a] - clo[a] > best) {
                best = chi[a] - clo[a];
                axis = a;
            }
        const std::vector<float>& cc = axis == 0 ? cx : axis == 1 ? cy : cz;
        std::sort(order_.begin() + task.b, order_.begin() + task.e, [&](std::uint32_t l, std::uint32_t r) { return cc[l] != cc[r] ? cc[l] < cc[r] : l < r; });
        const std::uint32_t mid = task.b + count / 2;
        node.first = static_cast<std::uint32_t>(nodes_.size());
        node.count = 0;
        node.axis = static_cast<std::uint8_t>(axis);
        node.right = node.first + 1;
        nodes_.push_back({});
        nodes_.push_back({});
        nodes_[task.node] = node;
        stack.push_back({node.first + 1, mid, task.e});
        stack.push_back({node.first, task.b, mid});
    }
}

// --- queries --------------------------------------------------------------------------------------------------------------
namespace {

/// Per-ray constants for the slab test: the inverse direction is computed once, not per node.
struct RayCtx {
    double o[3], d[3], inv[3];
    bool parallel[3];
    explicit RayCtx(const Vec3& origin, const Vec3& dir) : o{origin.x, origin.y, origin.z}, d{dir.x, dir.y, dir.z} {
        for (int a = 0; a < 3; ++a) {
            parallel[a] = std::abs(d[a]) < 1e-300;
            inv[a] = parallel[a] ? 0.0 : 1.0 / d[a];
        }
    }
};

bool slab(const float* lo, const float* hi, const RayCtx& r, double& tmin, double& tmax) {
    for (int a = 0; a < 3; ++a) {
        if (r.parallel[a]) {
            if (r.o[a] < static_cast<double>(lo[a]) || r.o[a] > static_cast<double>(hi[a])) return false;
            continue;
        }
        double t0 = (static_cast<double>(lo[a]) - r.o[a]) * r.inv[a], t1 = (static_cast<double>(hi[a]) - r.o[a]) * r.inv[a];
        if (t0 > t1) std::swap(t0, t1);
        tmin = std::max(tmin, t0);
        tmax = std::min(tmax, t1);
        if (tmin > tmax) return false;
    }
    return true;
}

}  // namespace

bool TriangleMesh::raycast(const Vec3& o, const Vec3& d, double max_t, RayHit& hit) const noexcept {
    if (nodes_.empty()) return false;
    bool found = false;
    double best = max_t;
    std::uint32_t best_tri = 0;
    const RayCtx rc(o, d);
    std::uint32_t stack[96];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const Node& n = nodes_[stack[--sp]];
        double tmin = 0.0, tmax = best + kEps;
        if (!slab(n.lo, n.hi, rc, tmin, tmax)) continue;
        if (n.count > 0) {
            for (std::uint32_t s = n.first; s < n.first + n.count; ++s) {
                const std::uint32_t t = order_[s];
                double tt;
                if (!ray_triangle(o, d, vertex(positions_, indices_[3ull * t]), vertex(positions_, indices_[3ull * t + 1]), vertex(positions_, indices_[3ull * t + 2]), tt)) continue;
                if (tt > max_t) continue;
                if (!found || tt < best || (tt == best && t < best_tri)) {
                    found = true;
                    best = tt;
                    best_tri = t;
                }
            }
        } else if (sp + 2 <= 96) {
            const bool left_first = rc.d[n.axis] >= 0;   // visit the child the ray enters first: a closer hit prunes the other sooner
            stack[sp++] = left_first ? n.right : n.first;
            stack[sp++] = left_first ? n.first : n.right;
        }
    }
    if (found) hit = {best, best_tri};
    return found;
}

bool TriangleMesh::raycast_reference(const Vec3& o, const Vec3& d, double max_t, RayHit& hit) const noexcept {
    bool found = false;
    double best = max_t;
    std::uint32_t best_tri = 0;
    for (std::uint32_t t = 0; t < triangle_count(); ++t) {
        double tt;
        if (!ray_triangle(o, d, vertex(positions_, indices_[3ull * t]), vertex(positions_, indices_[3ull * t + 1]), vertex(positions_, indices_[3ull * t + 2]), tt)) continue;
        if (tt > max_t) continue;
        if (!found || tt < best || (tt == best && t < best_tri)) {
            found = true;
            best = tt;
            best_tri = t;
        }
    }
    if (found) hit = {best, best_tri};
    return found;
}

bool TriangleMesh::blocked_xy(double x, double y, double radius, double z_lo, double z_hi) const noexcept {
    if (nodes_.empty()) return false;
    const double r2 = radius * radius;
    std::uint32_t stack[96];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const Node& n = nodes_[stack[--sp]];
        if (static_cast<double>(n.hi[2]) < z_lo || static_cast<double>(n.lo[2]) > z_hi) continue;
        const double dx = std::max({static_cast<double>(n.lo[0]) - x, 0.0, x - static_cast<double>(n.hi[0])});
        const double dy = std::max({static_cast<double>(n.lo[1]) - y, 0.0, y - static_cast<double>(n.hi[1])});
        if (dx * dx + dy * dy >= r2 && !(radius == 0 && dx == 0 && dy == 0)) continue;
        if (n.count > 0) {
            for (std::uint32_t s = n.first; s < n.first + n.count; ++s) {
                const std::uint32_t t = order_[s];
                const Vec3 a = vertex(positions_, indices_[3ull * t]), b = vertex(positions_, indices_[3ull * t + 1]), c = vertex(positions_, indices_[3ull * t + 2]);
                if (std::max({a.z, b.z, c.z}) < z_lo || std::min({a.z, b.z, c.z}) > z_hi) continue;
                const double d2 = plan_dist2_triangle(x, y, a, b, c);
                if (d2 < r2 || (radius == 0 && d2 == 0)) return true;
            }
        } else if (sp + 2 <= 96) {
            stack[sp++] = n.right;
            stack[sp++] = n.first;
        }
    }
    return false;
}

double TriangleMesh::distance_to_point(const Vec3& p, Vec3* closest) const noexcept {
    if (nodes_.empty()) return kInf;
    double best2 = kInf;
    Vec3 best_pt{};
    std::uint32_t stack[96];
    int sp = 0;
    stack[sp++] = 0;
    const auto box_d2 = [&](const Node& n) {
        const double dx = std::max({static_cast<double>(n.lo[0]) - p.x, 0.0, p.x - static_cast<double>(n.hi[0])});
        const double dy = std::max({static_cast<double>(n.lo[1]) - p.y, 0.0, p.y - static_cast<double>(n.hi[1])});
        const double dz = std::max({static_cast<double>(n.lo[2]) - p.z, 0.0, p.z - static_cast<double>(n.hi[2])});
        return dx * dx + dy * dy + dz * dz;
    };
    while (sp > 0) {
        const Node& n = nodes_[stack[--sp]];
        if (box_d2(n) > best2) continue;
        if (n.count > 0) {
            for (std::uint32_t s = n.first; s < n.first + n.count; ++s) {
                const std::uint32_t t = order_[s];
                const Vec3 q = closest_point_on_triangle(p, vertex(positions_, indices_[3ull * t]), vertex(positions_, indices_[3ull * t + 1]), vertex(positions_, indices_[3ull * t + 2]));
                const Vec3 dv = sub(q, p);
                const double d2 = dot(dv, dv);
                if (d2 < best2) {
                    best2 = d2;
                    best_pt = q;
                }
            }
        } else if (sp + 2 <= 96) {
            const Node& l = nodes_[n.first];
            const Node& r = nodes_[n.right];
            if (box_d2(l) <= box_d2(r)) {
                stack[sp++] = n.right;
                stack[sp++] = n.first;
            } else {
                stack[sp++] = n.first;
                stack[sp++] = n.right;
            }
        }
    }
    if (closest) *closest = best_pt;
    return std::sqrt(best2);
}

}  // namespace blackbox::geometry
