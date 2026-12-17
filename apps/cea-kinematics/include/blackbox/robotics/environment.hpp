#pragma once

// bb-robotics / environment: the virtual world the simulated devices live in. It owns *environment
// state only* (geometry, reflectivity, moving objects); it knows nothing about devices, sensor models
// or telemetry. Sensors query it (raycast), vehicles ask it about collisions (blocked). Everything is a
// pure function of (geometry, simulation time): no hidden state, so the same query at the same time
// always returns the same answer, regardless of how often or in what order it was asked.
//
// Not a physics engine: static shapes (box, vertical cylinder, sphere), analytic ray intersection,
// objects that follow a closed-form motion, and a ground plane at z = 0 with painted bands.

#include "blackbox/adapters/types.hpp"
#include "blackbox/geometry/mesh.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace blackbox::robotics {

using Vec3 = geometry::Vec3;

/// Closed-form offset from an object's rest position. sine: amplitude * sin(omega*t + phase) along `axis`.
/// linear: a triangle wave between -amplitude and +amplitude travelled at |omega| m/s.
struct Motion {
    enum class Kind : std::uint8_t { none, sine, linear } kind{Kind::none};
    Vec3 axis{1, 0, 0};
    double amplitude{0};  ///< metres
    double omega{0};      ///< rad/s (sine) or m/s (linear)
    double phase{0};      ///< radians (sine)
    [[nodiscard]] Vec3 offset(double t) const noexcept;
};

enum class ShapeKind : std::uint8_t { box = 1, cylinder, sphere, mesh };

/// box: lo/hi corners. cylinder: vertical, centre (lo.x, lo.y), radius `radius`, z from lo.z to hi.z.
/// sphere: centre `lo`, radius `radius`.
/// mesh: an immutable triangle mesh (metres, ENU) translated by `lo`; `hi` and `radius` are unused. Motion translates it.
struct Shape {
    ShapeKind kind{ShapeKind::box};
    Vec3 lo, hi;
    double radius{0};
    float reflectivity{0.3f};  ///< [0,1]
    std::string name;
    Motion motion;             ///< kind none = static
    std::shared_ptr<const geometry::TriangleMesh> mesh;   ///< kind mesh only
    [[nodiscard]] bool is_static() const noexcept { return motion.kind == Motion::Kind::none; }
};

/// A painted strip on the ground: matches y in [y_lo, y_hi) (|y| when `mirror`) and, if dash_period > 0,
/// only where fmod(x, dash_period) < dash_on. First matching band wins.
struct GroundBand {
    double y_lo{0}, y_hi{0};
    float reflectivity{0.1f};
    bool mirror{true};
    double dash_period{0}, dash_on{0};
};

struct RayHit {
    double range{0};       ///< distance along the (unit) direction
    float reflectivity{0};
    int object{-1};        ///< index into shapes(), -1 = ground
};

inline constexpr double kMeshObstacleHeight = 2.0;   ///< metres above the clearance that a mesh can block a vehicle

class Environment {
public:
    Environment() = default;

    /// The made-up street used by the rover LiDAR: road with lane paint, pavement, grass, buildings,
    /// parked cars, poles, trees and a car driving ahead. Reflectivities are assumptions, not measurements.
    [[nodiscard]] static Environment street();
    /// Flat field with a handful of scattered obstacles (no road, no buildings).
    [[nodiscard]] static Environment open_field();
    /// Ground plus a ring of pillars and a slalom of boxes: useful for collision and FOV tests.
    [[nodiscard]] static Environment obstacle_course();
    /// "street" | "open_field" | "obstacle_course" | "empty"; nullopt for anything else.
    [[nodiscard]] static std::optional<Environment> preset(std::string_view name);
    [[nodiscard]] static std::vector<std::string> preset_names();
    /// Adds shapes from a spec, items separated by ';':
    ///   box:x0,y0,z0,x1,y1,z1,refl   cyl:cx,cy,radius,height,refl   sphere:cx,cy,cz,radius,refl
    /// Every problem is an Issue (path "environment.objects"); nothing is added when there is an error.
    [[nodiscard]] adapters::Issues add_from_spec(std::string_view spec);

    void add(Shape shape) { shapes_.push_back(std::move(shape)); }
    /// Adds an imported triangle mesh (already in metres / ENU) placed at `translation`. Null meshes are ignored (returns false).
    bool add_mesh(std::shared_ptr<const geometry::TriangleMesh> mesh, const Vec3& translation, std::string name, float reflectivity, Motion motion = {});
    void add_band(GroundBand band) { bands_.push_back(band); }
    void set_ground_reflectivity(float r) { ground_reflectivity_ = r; }
    void set_half_extent(double metres) { half_extent_ = metres; }

    [[nodiscard]] const std::vector<Shape>& shapes() const noexcept { return shapes_; }
    [[nodiscard]] double half_extent() const noexcept { return half_extent_; }
    [[nodiscard]] float ground_reflectivity_at(double x, double y) const noexcept;

    /// Nearest hit of the ray (origin, unit direction) within (0, max_range] at simulation time `t`.
    [[nodiscard]] std::optional<RayHit> raycast(const Vec3& origin, const Vec3& dir, double max_range, double t) const noexcept;
    /// The same query testing every shape exactly, with no bounding-box pre-filter. Bit-identical to raycast() by construction and by test;
    /// kept as the reference for those tests and for benchmarks.
    [[nodiscard]] std::optional<RayHit> raycast_reference(const Vec3& origin, const Vec3& dir, double max_range, double t) const noexcept;
    /// True when a vertical cylinder (a vehicle footprint) of `radius` centred at (x, y) overlaps any shape that
    /// rises above `clearance_z`, or leaves the world (|x|,|y| > half_extent). For a mesh, a triangle counts when its z
    /// extent intersects [clearance_z, clearance_z + kMeshObstacleHeight] (a vehicle-height band) and it comes within `radius`
    /// in plan view: floors at or below the clearance never block, ceilings above the band never block.
    [[nodiscard]] bool blocked(double x, double y, double radius, double t, double clearance_z = 0.3) const noexcept;

private:
    template <bool Prefilter>
    [[nodiscard]] std::optional<RayHit> raycast_impl(const Vec3& origin, const Vec3& dir, double max_range, double t) const noexcept;
    std::vector<Shape> shapes_;
    std::vector<GroundBand> bands_;
    float ground_reflectivity_{0.08f};
    double half_extent_{500.0};
};

}  // namespace blackbox::robotics
