#pragma once

// bb-geometry / stl: a validated reader for binary and ASCII STL (the format OGEN's CAD kernel exports), converting
// into the CEA frame while it reads. Reading is the only place source units and source axes exist; everything after
// it is metres and ENU.
//
//   source unit   mm | cm | m | in  -> metres (exact factors 0.001, 0.01, 1, 0.0254)
//   source frame  z-up (x east, y north, z up)               -> unchanged
//                 y-up (x east, y up, z south; right-handed)  -> (x, -z, y), a proper rotation (+90 deg about x)
// There is no default: callers (and the manifest) must declare both. Nothing is guessed from the file.

#include "blackbox/geometry/mesh.hpp"

#include <optional>
#include <span>
#include <string_view>

namespace blackbox::geometry {

enum class Unit : std::uint8_t { millimetre, centimetre, metre, inch };
enum class SourceFrame : std::uint8_t { z_up, y_up };

[[nodiscard]] double metres_per_unit(Unit u) noexcept;
[[nodiscard]] std::string_view to_string(Unit u) noexcept;
[[nodiscard]] std::string_view to_string(SourceFrame f) noexcept;
[[nodiscard]] std::optional<Unit> parse_unit(std::string_view text) noexcept;           ///< "mm" "cm" "m" "in"
[[nodiscard]] std::optional<SourceFrame> parse_frame(std::string_view text) noexcept;   ///< "z-up" "y-up"
/// Maps a source-frame vector to ENU (unit-less).
[[nodiscard]] Vec3 to_enu(SourceFrame frame, const Vec3& v) noexcept;

struct StlOptions {
    Unit unit{Unit::millimetre};
    SourceFrame frame{SourceFrame::z_up};
    MeshLimits limits;
};

/// Reads binary or ASCII STL. A file is binary when its size is exactly 84 + 50 * (triangle count at byte 80),
/// otherwise it must start with `solid` and parse as ASCII; anything else is `stl.format`. Facet normals are ignored
/// (orientation comes from vertex winding, and the queries are double-sided).
/// Error codes: stl.format, stl.truncated, stl.syntax, stl.too_large, plus the mesh.* codes of TriangleMesh.
[[nodiscard]] MeshResult read_stl(std::span<const std::byte> data, const StlOptions& options);

/// Which encoding `read_stl` would use ("binary", "ascii", or "" if neither).
[[nodiscard]] std::string_view detect_stl(std::span<const std::byte> data) noexcept;

}  // namespace blackbox::geometry
