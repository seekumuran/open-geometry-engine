#include "blackbox/geometry/library.hpp"

#include "blackbox/contracts/document.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <set>

namespace blackbox::geometry {
namespace fs = std::filesystem;
namespace ct = blackbox::contracts;

namespace {

MeshError err(std::string code, std::string message) { return {std::move(code), std::move(message)}; }

ManifestResult mfail(std::string message) {
    ManifestResult r;
    r.error = err("manifest.invalid", std::move(message));
    return r;
}

bool valid_file(std::string_view f) {
    if (f.size() < 5 || f.size() > 69 || f.substr(f.size() - 4) != ".stl") return false;
    return valid_geometry_name(f.substr(0, f.size() - 4));
}

const ct::Node* member(const ct::Node& n, std::string_view k) { return n.find(k); }

/// Every key of `n` must be in `allowed`.
bool only_keys(const ct::Node& n, std::initializer_list<std::string_view> allowed, std::string& bad) {
    for (const auto& m : n.members())
        if (std::find(allowed.begin(), allowed.end(), std::string_view(m.key)) == allowed.end()) {
            bad = m.key;
            return false;
        }
    return true;
}

bool str(const ct::Node* n, std::string& out, std::size_t max) {
    if (n == nullptr || !n->is(ct::NodeKind::string) || n->as_string().size() > max) return false;
    out = n->as_string();
    return true;
}

double number(const ct::Node* n) {
    if (n == nullptr) return std::nan("");
    if (n->is(ct::NodeKind::integer)) return static_cast<double>(n->as_integer());
    if (n->is(ct::NodeKind::floating)) return n->as_float();
    return std::nan("");
}

bool read_file(const fs::path& p, std::uint64_t max_bytes, std::vector<std::byte>& out, MeshError& e) {
    std::error_code ec;
    const auto size = fs::file_size(p, ec);
    if (ec) {
        e = err("geometry.not_found", "cannot read " + p.filename().string());
        return false;
    }
    if (size > max_bytes) {
        e = err("stl.too_large", p.filename().string() + " is " + std::to_string(size) + " bytes, limit " + std::to_string(max_bytes));
        return false;
    }
    std::ifstream f(p, std::ios::binary);
    out.resize(static_cast<std::size_t>(size));
    if (size != 0 && !f.read(reinterpret_cast<char*>(out.data()), static_cast<std::streamsize>(size))) {
        e = err("geometry.io", "read failed: " + p.filename().string());
        return false;
    }
    return true;
}

bool within(const fs::path& child, const fs::path& parent) {
    std::error_code ec;
    const fs::path c = fs::weakly_canonical(child, ec), p = fs::weakly_canonical(parent, ec);
    if (ec) return false;
    auto ci = c.begin();
    for (auto pi = p.begin(); pi != p.end(); ++pi, ++ci)
        if (ci == c.end() || *ci != *pi) return false;
    return true;
}

}  // namespace

bool valid_geometry_name(std::string_view t) noexcept {
    if (t.empty() || t.size() > 64) return false;
    return std::all_of(t.begin(), t.end(), [](char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-'; });
}

ManifestResult parse_manifest(std::string_view json) {
    if (json.size() > GeometryLibrary::kMaxManifestBytes) return mfail("manifest is too large");
    ct::DocumentResult doc = ct::parse_json(json);
    if (!doc.root) return mfail("not valid JSON");
    const ct::Node& root = *doc.root;
    if (!root.is(ct::NodeKind::mapping)) return mfail("the manifest must be an object");
    std::string bad;
    if (!only_keys(root, {"format", "version", "mesh", "source", "destination", "conversion", "ogen", "content_hash"}, bad)) return mfail("unknown field '" + bad + "'");
    std::string text;
    if (!str(member(root, "format"), text, 32) || text != "cea-geometry") return mfail("format must be \"cea-geometry\"");
    const ct::Node* version = member(root, "version");
    if (version == nullptr || !version->is(ct::NodeKind::integer) || version->as_integer() != 1) return mfail("unsupported manifest version (only 1)");

    Manifest m;
    const ct::Node* mesh = member(root, "mesh");
    if (mesh == nullptr || !mesh->is(ct::NodeKind::mapping) || !only_keys(*mesh, {"file"}, bad) || !str(member(*mesh, "file"), m.mesh_file, 80) || !valid_file(m.mesh_file))
        return mfail("mesh.file must be a bare name like walls.stl");

    const ct::Node* src = member(root, "source");
    if (src == nullptr || !src->is(ct::NodeKind::mapping) || !only_keys(*src, {"origin", "unit", "frame"}, bad)) return mfail("source must declare origin, unit and frame");
    if (!str(member(*src, "origin"), m.origin, 32) || (m.origin != "ogen-cad-document" && m.origin != "external-stl")) return mfail("source.origin must be ogen-cad-document or external-stl");
    if (!str(member(*src, "unit"), text, 8)) return mfail("source.unit is required");
    const auto unit = parse_unit(text);
    if (!unit) return mfail("source.unit must be one of mm, cm, m, in");
    m.unit = *unit;
    if (!str(member(*src, "frame"), text, 16)) return mfail("source.frame is required (z-up or y-up)");
    const auto frame = parse_frame(text);
    if (!frame) return mfail("source.frame must be z-up or y-up; any other declaration is ambiguous or unsupported");
    m.frame = *frame;

    const ct::Node* dst = member(root, "destination");
    if (dst == nullptr || !dst->is(ct::NodeKind::mapping) || !only_keys(*dst, {"unit", "frame"}, bad)) return mfail("destination must declare unit and frame");
    if (!str(member(*dst, "unit"), text, 8) || text != "m") return mfail("destination.unit must be m");
    if (!str(member(*dst, "frame"), text, 16) || text != "cea-enu") return mfail("destination.frame must be cea-enu");

    const ct::Node* conv = member(root, "conversion");
    if (conv == nullptr || !conv->is(ct::NodeKind::mapping) || !only_keys(*conv, {"scale_to_metres", "axes"}, bad)) return mfail("conversion must declare scale_to_metres and axes");
    if (number(member(*conv, "scale_to_metres")) != metres_per_unit(m.unit)) return mfail("conversion.scale_to_metres does not match source.unit (ambiguous conversion)");
    if (!str(member(*conv, "axes"), text, 24)) return mfail("conversion.axes is required");
    const std::string want_axes = m.frame == SourceFrame::z_up ? "identity" : "y-up-to-z-up";
    if (text != want_axes) return mfail("conversion.axes '" + text + "' does not match source.frame " + std::string(to_string(m.frame)) + " (expected " + want_axes + ")");

    const ct::Node* ogen = member(root, "ogen");
    if (ogen != nullptr) {
        if (!ogen->is(ct::NodeKind::mapping) || !only_keys(*ogen, {"document", "release", "commit"}, bad)) return mfail("ogen has unknown fields");
        if (member(*ogen, "document") != nullptr && !str(member(*ogen, "document"), m.document, 256)) return mfail("ogen.document must be a string of at most 256 characters");
        if (member(*ogen, "release") != nullptr && !str(member(*ogen, "release"), m.ogen_release, 32)) return mfail("ogen.release must be a short string");
        if (member(*ogen, "commit") != nullptr && !str(member(*ogen, "commit"), m.ogen_commit, 64)) return mfail("ogen.commit must be a short string");
    }
    if (m.origin == "ogen-cad-document" && m.document.empty()) return mfail("an ogen-cad-document geometry must reference its OGEN document (ogen.document)");
    if (!str(member(root, "content_hash"), m.content_hash, 64) || m.content_hash.size() != 64 ||
        !std::all_of(m.content_hash.begin(), m.content_hash.end(), [](char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'); }))
        return mfail("content_hash must be 64 lowercase hex characters");
    ManifestResult r;
    r.manifest = std::move(m);
    return r;
}

namespace {
std::string quote(const std::string& s) {
    std::string o = "\"";
    for (const char c : s) {
        if (c == '"' || c == '\\') o += '\\';
        if (static_cast<unsigned char>(c) < 0x20) continue;
        o += c;
    }
    return o + "\"";
}
}  // namespace

std::string serialize_manifest(const Manifest& m) {
    char scale[32];
    std::snprintf(scale, sizeof scale, "%.10g", metres_per_unit(m.unit));
    std::string o = "{\n  \"format\": \"cea-geometry\",\n  \"version\": 1,\n  \"mesh\": {\"file\": " + quote(m.mesh_file) + "},\n";
    o += "  \"source\": {\"origin\": " + quote(m.origin) + ", \"unit\": " + quote(std::string(to_string(m.unit))) + ", \"frame\": " + quote(std::string(to_string(m.frame))) + "},\n";
    o += "  \"destination\": {\"unit\": \"m\", \"frame\": \"cea-enu\"},\n";
    o += std::string("  \"conversion\": {\"scale_to_metres\": ") + scale + ", \"axes\": " + (m.frame == SourceFrame::z_up ? "\"identity\"" : "\"y-up-to-z-up\"") + "},\n";
    if (!m.document.empty() || !m.ogen_release.empty() || !m.ogen_commit.empty()) {
        o += "  \"ogen\": {";
        bool first = true;
        const auto add = [&](const char* k, const std::string& v) {
            if (v.empty()) return;
            o += std::string(first ? "" : ", ") + "\"" + k + "\": " + quote(v);
            first = false;
        };
        add("document", m.document);
        add("release", m.ogen_release);
        add("commit", m.ogen_commit);
        o += "},\n";
    }
    o += "  \"content_hash\": " + quote(m.content_hash) + "\n}\n";
    return o;
}

fs::path GeometryLibrary::tenant_dir(std::string_view tenant, MeshError& e) const {
    if (!valid_geometry_name(tenant)) {
        e = err("geometry.tenant", "tenant name is not a bare identifier");
        return {};
    }
    const fs::path dir = root_ / std::string(tenant);
    if (!within(dir, root_)) {
        e = err("geometry.path", "tenant directory escapes the geometry directory");
        return {};
    }
    return dir;
}

LoadResult GeometryLibrary::load(std::string_view tenant, std::string_view name) const {
    LoadResult r;
    if (!valid_geometry_name(name)) {
        r.error = err("geometry.name", "geometry names are bare identifiers ([A-Za-z0-9_-]{1,64}); paths are never accepted");
        return r;
    }
    MeshError e;
    const fs::path dir = tenant_dir(tenant, e);
    if (!e.ok()) {
        r.error = e;
        return r;
    }
    const fs::path mpath = dir / (std::string(name) + ".cea-geometry.json");
    std::vector<std::byte> bytes;
    if (!within(mpath, dir) || !read_file(mpath, kMaxManifestBytes, bytes, e)) {
        r.error = e.ok() ? err("geometry.path", "path escapes the geometry directory") : (e.code == "geometry.not_found" ? err("geometry.not_found", "no geometry named '" + std::string(name) + "'") : e);
        return r;
    }
    const ManifestResult mr = parse_manifest(std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()));
    if (!mr.ok()) {
        r.error = mr.error;
        return r;
    }
    const fs::path spath = dir / mr.manifest->mesh_file;
    if (!within(spath, dir)) {
        r.error = err("geometry.path", "mesh file escapes the geometry directory");
        return r;
    }
    std::error_code ec;
    if (fs::is_symlink(spath, ec)) {
        r.error = err("geometry.path", "mesh file is a symbolic link");
        return r;
    }
    std::vector<std::byte> stl;
    if (!read_file(spath, limits_.max_file_bytes, stl, e)) {
        r.error = e;
        return r;
    }
    StlOptions opt;
    opt.unit = mr.manifest->unit;
    opt.frame = mr.manifest->frame;
    opt.limits = limits_;
    MeshResult mesh = read_stl(stl, opt);
    if (!mesh.ok()) {
        r.error = mesh.error;
        return r;
    }
    if (mesh.mesh->content_hash() != mr.manifest->content_hash) {
        r.error = err("geometry.hash_mismatch", "the mesh does not match the manifest's content_hash (changed or corrupted file)");
        return r;
    }
    {
        const std::lock_guard lock(mutex_);
        auto& slot = interned_[mesh.mesh->content_hash()];
        if (auto existing = slot.lock()) mesh.mesh = std::move(existing);   // identical geometry is shared, not duplicated
        else slot = mesh.mesh;
        if (interned_.size() > 64)
            for (auto it = interned_.begin(); it != interned_.end();) it = it->second.expired() ? interned_.erase(it) : std::next(it);
    }
    r.geometry = LoadedGeometry{std::string(name), std::move(mesh.mesh), *mr.manifest};
    return r;
}

std::vector<GeometrySummary> GeometryLibrary::list(std::string_view tenant) const {
    std::vector<GeometrySummary> out;
    MeshError e;
    const fs::path dir = tenant_dir(tenant, e);
    std::error_code ec;
    if (!e.ok() || !fs::is_directory(dir, ec)) return out;
    std::vector<std::string> names;
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        const std::string f = entry.path().filename().string();
        const std::string suffix = ".cea-geometry.json";
        if (f.size() > suffix.size() && f.compare(f.size() - suffix.size(), suffix.size(), suffix) == 0) {
            const std::string n = f.substr(0, f.size() - suffix.size());
            if (valid_geometry_name(n)) names.push_back(n);
        }
        if (names.size() >= kMaxListed) break;
    }
    std::sort(names.begin(), names.end());
    for (const std::string& n : names) {
        std::vector<std::byte> bytes;
        MeshError re;
        if (!read_file(dir / (n + ".cea-geometry.json"), kMaxManifestBytes, bytes, re)) continue;
        const ManifestResult mr = parse_manifest(std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size()));
        if (!mr.ok()) continue;
        std::error_code sec;
        const auto sz = fs::file_size(dir / mr.manifest->mesh_file, sec);
        out.push_back({n, *mr.manifest, sec ? 0 : static_cast<std::uint64_t>(sz)});
    }
    return out;
}

MeshError GeometryLibrary::import_stl(std::string_view tenant, std::string_view name, std::span<const std::byte> stl, Unit unit, SourceFrame frame, const std::string& origin,
                                      const std::string& document, const std::string& ogen_release, const std::string& ogen_commit, bool overwrite, std::string* hash_out) {
    if (!valid_geometry_name(name)) return err("geometry.name", "geometry names are bare identifiers ([A-Za-z0-9_-]{1,64})");
    MeshError e;
    const fs::path dir = tenant_dir(tenant, e);
    if (!e.ok()) return e;
    StlOptions opt;
    opt.unit = unit;
    opt.frame = frame;
    opt.limits = limits_;
    const MeshResult mesh = read_stl(stl, opt);
    if (!mesh.ok()) return mesh.error;
    Manifest m;
    m.mesh_file = std::string(name) + ".stl";
    m.origin = origin;
    m.unit = unit;
    m.frame = frame;
    m.document = document;
    m.ogen_release = ogen_release;
    m.ogen_commit = ogen_commit;
    m.content_hash = mesh.mesh->content_hash();
    const std::string manifest_text = serialize_manifest(m);
    if (const ManifestResult check = parse_manifest(manifest_text); !check.ok()) return check.error;   // never write what we would refuse to read
    std::error_code ec;
    fs::create_directories(dir, ec);
    const fs::path mpath = dir / (std::string(name) + ".cea-geometry.json"), spath = dir / m.mesh_file;
    if (!overwrite && (fs::exists(mpath, ec) || fs::exists(spath, ec))) return err("geometry.exists", "a geometry named '" + std::string(name) + "' already exists");
    const auto write_atomic = [&](const fs::path& target, const char* data, std::size_t size) {
        const fs::path tmp = target.string() + ".tmp";
        {
            std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
            f.write(data, static_cast<std::streamsize>(size));
            if (!f) return false;
        }
        std::error_code rec;
        fs::rename(tmp, target, rec);
        if (rec) {
            fs::remove(target, rec);
            fs::rename(tmp, target, rec);
        }
        return !rec;
    };
    if (!write_atomic(spath, reinterpret_cast<const char*>(stl.data()), stl.size()) || !write_atomic(mpath, manifest_text.data(), manifest_text.size()))
        return err("geometry.io", "could not write the geometry files");
    if (hash_out) *hash_out = m.content_hash;
    return {};
}

}  // namespace blackbox::geometry
