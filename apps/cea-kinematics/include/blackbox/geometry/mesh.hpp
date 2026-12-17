#pragma once

// bb-geometry / mesh: the robotics side of geometry. An immutable, shared triangle mesh in metres, expressed in the
// CEA frame (ENU: x east, y north, z up), with a deterministic BVH for ray, plan-view collision and distance queries.
//
// What lives here and why: CAD modelling, B-rep operations, tessellation and STEP/IGES/STL production belong to OGEN.
// *Sensing and collision against the result* belong to the robotics application, so the queries OGEN's game engine
// offers (a PhysX/native raycast that needs a running engine) are deliberately not used: these queries are pure
// functions of the mesh, so the same mesh and the same query always give the same answer.
//
// Determinism: building sorts with explicit tie-breaks (never std::nth_element or hash order), vertex welding assigns
// indices in first-occurrence order, ties between equally distant hits go to the lowest triangle index, and the content
// hash is computed over a canonical byte layout (little-endian float32 / uint32), so it is identical on every machine.

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace blackbox::geometry {

struct Vec3 {
    double x{0}, y{0}, z{0};
};

/// Limits applied to every imported mesh. Defaults are deliberately finite: a mesh is untrusted input.
struct MeshLimits {
    std::size_t max_triangles{500'000};
    std::size_t max_file_bytes{64u << 20};
    double max_extent_m{10'000.0};         ///< |coordinate| bound after conversion to metres
    double min_triangle_area_m2{1e-10};    ///< smaller (or non-finite) triangles are degenerate
    bool reject_degenerate{true};
};

struct MeshError {
    std::string code;     ///< stable: mesh.* / stl.*
    std::string message;
    [[nodiscard]] bool ok() const noexcept { return code.empty(); }
};

struct Aabb {
    Vec3 lo, hi;
};

struct RayHit {
    double t{0};              ///< distance along the (unit) direction
    std::uint32_t triangle{0};
};

class TriangleMesh;
struct MeshResult {
    std::shared_ptr<const TriangleMesh> mesh;  ///< null on error
    MeshError error;
    [[nodiscard]] bool ok() const noexcept { return mesh != nullptr && error.ok(); }
};

class TriangleMesh {
public:
    /// Builds from a triangle soup of `9 * n` floats (three xyz vertices per triangle), already in metres / ENU.
    /// Identical vertices are welded. Validates against `limits`.
    [[nodiscard]] static MeshResult build_from_soup(std::span<const float> soup, const MeshLimits& limits = {});
    /// Builds from an indexed mesh (telemetry decode, tests). Indices must be < vertex count.
    [[nodiscard]] static MeshResult build_indexed(std::span<const float> positions, std::span<const std::uint32_t> indices,
                                                  const MeshLimits& limits = {});

    [[nodiscard]] std::size_t vertex_count() const noexcept { return positions_.size() / 3; }
    [[nodiscard]] std::size_t triangle_count() const noexcept { return indices_.size() / 3; }
    [[nodiscard]] const std::vector<float>& positions() const noexcept { return positions_; }
    [[nodiscard]] const std::vector<std::uint32_t>& indices() const noexcept { return indices_; }
    [[nodiscard]] const Aabb& bounds() const noexcept { return bounds_; }
    /// Lowercase hex SHA-256 of the canonical encoding ("CEAMESH1", counts, float32 positions, uint32 indices; little-endian).
    [[nodiscard]] const std::string& content_hash() const noexcept { return hash_; }
    [[nodiscard]] std::size_t memory_bytes() const noexcept;

    /// Nearest intersection with the ray in (0, max_t], both faces. `dir` must be a unit vector.
    [[nodiscard]] bool raycast(const Vec3& origin, const Vec3& dir, double max_t, RayHit& hit) const noexcept;
    /// The same query without the BVH (test oracle; O(n)).
    [[nodiscard]] bool raycast_reference(const Vec3& origin, const Vec3& dir, double max_t, RayHit& hit) const noexcept;

    /// True when a vertical cylinder footprint of `radius` centred at (x, y) overlaps any triangle whose z extent
    /// intersects [z_lo, z_hi] (plan-view distance < radius). Horizontal floors below z_lo never block.
    [[nodiscard]] bool blocked_xy(double x, double y, double radius, double z_lo, double z_hi) const noexcept;
    /// Distance from `p` to the nearest point of the surface (exact), with that point.
    [[nodiscard]] double distance_to_point(const Vec3& p, Vec3* closest = nullptr) const noexcept;

    TriangleMesh(const TriangleMesh&) = delete;
    TriangleMesh& operator=(const TriangleMesh&) = delete;

private:
    TriangleMesh() = default;
    struct Node {
        float lo[3], hi[3];
        std::uint32_t first{0};   ///< leaf: first slot in order_; inner: left child (right child = left + 1 is NOT assumed)
        std::uint32_t count{0};   ///< leaf: triangles; inner: 0
        std::uint32_t right{0};   ///< inner: right child
        std::uint8_t axis{0};     ///< inner: the axis the children were split on (for near-first traversal)
    };
    void build_bvh();
    void finalize();
    std::vector<float> positions_;
    std::vector<std::uint32_t> indices_;
    std::vector<Node> nodes_;
    std::vector<std::uint32_t> order_;   ///< triangle indices in leaf order
    Aabb bounds_;
    std::string hash_;
};

/// Pure triangle routines (exposed for tests).
[[nodiscard]] bool ray_triangle(const Vec3& o, const Vec3& d, const Vec3& a, const Vec3& b, const Vec3& c, double& t) noexcept;
[[nodiscard]] Vec3 closest_point_on_triangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) noexcept;

}  // namespace blackbox::geometry
