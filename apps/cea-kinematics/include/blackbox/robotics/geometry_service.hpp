#pragma once

// bb-robotics / geometry_service: geometry imports through the EXISTING CloudCaisson policy engine and audit ledger.
//
// geometry::GeometryLibrary knows files and confinement; it knows nothing about principals. This wrapper adds what CloudCaisson
// already provides and nothing else: every load is authorized (policy action "geometry.load", resource robotics/geometry/<name>,
// the caller's tenant) and audited through AccessControl, listing needs "geometry.read", and the tenant directory is derived from
// the *authenticated principal's tenant*, never from the request. A caller cannot name another tenant's geometry, a path, or a
// file outside the configured geometry directory.

#include "blackbox/geometry/library.hpp"
#include "blackbox/robotics/access.hpp"
#include "blackbox/robotics/sim.hpp"

#include <functional>
#include <string>
#include <vector>

namespace blackbox::robotics {

class GeometryService {
public:
    GeometryService(AccessControl& access, geometry::GeometryLibrary& library) : access_(access), library_(library) {}

    /// error_code: geometry.denied, geometry.name, geometry.not_found, manifest.invalid, geometry.hash_mismatch, stl.*, mesh.* ...
    [[nodiscard]] ResolvedGeometry load(const policy::Principal& caller, const std::string& name) const;
    /// Empty (and audited) when the caller lacks "geometry.read".
    [[nodiscard]] std::vector<geometry::GeometrySummary> list(const policy::Principal& caller) const;
    /// A resolver bound to `caller`, for VirtualDeviceSpec::geometry.
    [[nodiscard]] GeometryResolver resolver_for(const policy::Principal& caller) const;

    /// Optional provider of the OGEN adapter's status as a JSON object (see geometry::OgenService). Never spawns anything itself.
    void set_ogen_status(std::function<std::string()> json) { ogen_status_ = std::move(json); }
    /// {"meshes":[{"name","origin","unit","frame","document","hash","bytes"}...],"ogen":{...}}  (tenant-filtered, policy-checked)
    [[nodiscard]] std::string list_json(const policy::Principal& caller) const;

private:
    AccessControl& access_;
    geometry::GeometryLibrary& library_;
    std::function<std::string()> ogen_status_;
};

}  // namespace blackbox::robotics
