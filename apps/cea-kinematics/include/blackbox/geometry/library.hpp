#pragma once

// bb-geometry / library: the geometry manifest and the confined geometry directory.
//
// A geometry is two files in <root>/<tenant>/ :
//     <name>.cea-geometry.json   the manifest (below)
//     <name>.stl                 the mesh (binary or ASCII STL)
// The manifest is the *contract* between OGEN (or any STL producer) and the robotics application. It declares, explicitly and
// with no defaults, where the numbers came from and how they were converted:
//
// {
//   "format": "cea-geometry", "version": 1,
//   "mesh":        { "file": "walls.stl" },
//   "source":      { "origin": "ogen-cad-document" | "external-stl", "unit": "mm|cm|m|in", "frame": "z-up|y-up" },
//   "destination": { "unit": "m", "frame": "cea-enu" },
//   "conversion":  { "scale_to_metres": 0.001, "axes": "identity" | "y-up-to-z-up" },
//   "ogen":        { "document": "<reference>", "release": "1.1.0", "commit": "47e427c" },   // document required for ogen-cad-document
//   "content_hash": "<sha256 of the converted mesh, see TriangleMesh::content_hash>"
// }
//
// The declared conversion must agree with the declared source unit/frame (otherwise the manifest is ambiguous and refused),
// unknown fields are refused, and the content hash is re-verified on every load (a changed or corrupted STL is refused).
// File names are bare identifiers; tenant and name never contain separators, so nothing outside the geometry directory
// can be named. This library does no authorization: robotics::GeometryService wraps it with CloudCaisson policy and audit.

#include "blackbox/geometry/stl.hpp"

#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace blackbox::geometry {

struct Manifest {
    std::string mesh_file;                    ///< "<name>.stl"
    std::string origin{"external-stl"};       ///< "ogen-cad-document" | "external-stl"
    Unit unit{Unit::millimetre};
    SourceFrame frame{SourceFrame::z_up};
    std::string document;                     ///< OGEN document reference (required for ogen-cad-document)
    std::string ogen_release, ogen_commit;    ///< optional provenance
    std::string content_hash;                 ///< hash of the converted mesh
    friend bool operator==(const Manifest&, const Manifest&) = default;
};

struct ManifestResult {
    std::optional<Manifest> manifest;
    MeshError error;
    [[nodiscard]] bool ok() const noexcept { return manifest.has_value() && error.ok(); }
};
/// Strict parse + validation (codes manifest.*).
[[nodiscard]] ManifestResult parse_manifest(std::string_view json);
[[nodiscard]] std::string serialize_manifest(const Manifest& manifest);

/// Bare identifier [A-Za-z0-9_-]{1,64}: the only form tenant and geometry names can take.
[[nodiscard]] bool valid_geometry_name(std::string_view text) noexcept;

struct LoadedGeometry {
    std::string name;
    std::shared_ptr<const TriangleMesh> mesh;
    Manifest manifest;
};
struct LoadResult {
    std::optional<LoadedGeometry> geometry;
    MeshError error;
    [[nodiscard]] bool ok() const noexcept { return geometry.has_value() && error.ok(); }
};
struct GeometrySummary {
    std::string name;
    Manifest manifest;
    std::uint64_t mesh_bytes{0};
};

class GeometryLibrary {
public:
    static constexpr std::size_t kMaxListed = 256;
    static constexpr std::size_t kMaxManifestBytes = 64u << 10;

    explicit GeometryLibrary(std::filesystem::path root, MeshLimits limits = {}) : root_(std::move(root)), limits_(limits) {}

    [[nodiscard]] LoadResult load(std::string_view tenant, std::string_view name) const;
    /// Manifests of the tenant's geometries (cheap: meshes are not read). Unreadable or invalid ones are skipped.
    [[nodiscard]] std::vector<GeometrySummary> list(std::string_view tenant) const;
    /// Validates `stl` with the declared unit/frame, then writes <name>.stl and the manifest (temporary file + rename).
    /// Refuses to replace an existing geometry unless `overwrite`. On success `hash_out` receives the content hash.
    [[nodiscard]] MeshError import_stl(std::string_view tenant, std::string_view name, std::span<const std::byte> stl, Unit unit,
                                       SourceFrame frame, const std::string& origin, const std::string& document, const std::string& ogen_release,
                                       const std::string& ogen_commit, bool overwrite, std::string* hash_out = nullptr);
    [[nodiscard]] const MeshLimits& limits() const noexcept { return limits_; }
    [[nodiscard]] const std::filesystem::path& root() const noexcept { return root_; }

private:
    [[nodiscard]] std::filesystem::path tenant_dir(std::string_view tenant, MeshError& err) const;
    std::filesystem::path root_;
    MeshLimits limits_;
    mutable std::mutex mutex_;
    mutable std::map<std::string, std::weak_ptr<const TriangleMesh>> interned_;
};

}  // namespace blackbox::geometry
