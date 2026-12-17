#include "blackbox/robotics/geometry_service.hpp"

namespace blackbox::robotics {
namespace {

std::string json_string(std::string_view s) {
    std::string o = "\"";
    for (const char c : s) {
        switch (c) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            default:
                if (static_cast<unsigned char>(c) < 0x20) continue;
                o += c;
        }
    }
    return o + "\"";
}

}  // namespace

ResolvedGeometry GeometryService::load(const policy::Principal& caller, const std::string& name) const {
    ResolvedGeometry r;
    r.name = name;
    // The resource id is the *requested* name even when it is invalid: a refused traversal attempt is audited under what was asked.
    const std::string target = "geometry/" + name.substr(0, 64);
    if (auto ec = access_.authorize(caller, "geometry.load", target, caller.tenant)) {
        r.error_code = "geometry.denied";
        r.error = "not permitted to load geometry";
        return r;
    }
    geometry::LoadResult loaded = library_.load(caller.tenant, name);
    if (!loaded.ok()) {
        access_.audit(caller, "geometry.load", target, "failed:" + loaded.error.code);
        r.error_code = loaded.error.code;
        r.error = loaded.error.message;
        return r;
    }
    access_.audit(caller, "geometry.load", target, "ok:" + loaded.geometry->mesh->content_hash().substr(0, 16));
    r.mesh = std::move(loaded.geometry->mesh);
    return r;
}

std::vector<geometry::GeometrySummary> GeometryService::list(const policy::Principal& caller) const {
    if (auto ec = access_.authorize(caller, "geometry.read", "geometry/*", caller.tenant)) return {};
    return library_.list(caller.tenant);
}

GeometryResolver GeometryService::resolver_for(const policy::Principal& caller) const {
    return [this, caller](const std::string& name) { return load(caller, name); };
}

std::string GeometryService::list_json(const policy::Principal& caller) const {
    std::string o = "{\"meshes\":[";
    bool first = true;
    for (const geometry::GeometrySummary& g : list(caller)) {
        if (!first) o += ',';
        first = false;
        o += "{\"name\":" + json_string(g.name) + ",\"origin\":" + json_string(g.manifest.origin) + ",\"unit\":" + json_string(geometry::to_string(g.manifest.unit)) +
             ",\"frame\":" + json_string(geometry::to_string(g.manifest.frame)) + ",\"document\":" + json_string(g.manifest.document) +
             ",\"hash\":" + json_string(g.manifest.content_hash) + ",\"bytes\":" + std::to_string(g.mesh_bytes) + "}";
    }
    o += "],\"ogen\":" + (ogen_status_ ? ogen_status_() : std::string("{\"state\":\"not-configured\",\"detail\":\"no OGEN executable configured\"}")) + "}";
    return o;
}

}  // namespace blackbox::robotics
