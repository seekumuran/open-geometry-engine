#include "blackbox/geometry/stl.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>

namespace blackbox::geometry {

double metres_per_unit(Unit u) noexcept {
    switch (u) {
        case Unit::millimetre: return 0.001;
        case Unit::centimetre: return 0.01;
        case Unit::metre: return 1.0;
        case Unit::inch: return 0.0254;
    }
    return 0.0;
}
std::string_view to_string(Unit u) noexcept {
    switch (u) {
        case Unit::millimetre: return "mm";
        case Unit::centimetre: return "cm";
        case Unit::metre: return "m";
        case Unit::inch: return "in";
    }
    return "?";
}
std::string_view to_string(SourceFrame f) noexcept { return f == SourceFrame::z_up ? "z-up" : "y-up"; }
std::optional<Unit> parse_unit(std::string_view t) noexcept {
    for (const Unit u : {Unit::millimetre, Unit::centimetre, Unit::metre, Unit::inch})
        if (to_string(u) == t) return u;
    return std::nullopt;
}
std::optional<SourceFrame> parse_frame(std::string_view t) noexcept {
    if (t == "z-up") return SourceFrame::z_up;
    if (t == "y-up") return SourceFrame::y_up;
    return std::nullopt;
}
Vec3 to_enu(SourceFrame f, const Vec3& v) noexcept {
    if (f == SourceFrame::z_up) return v;
    return {v.x, -v.z, v.y};
}

namespace {

MeshResult fail(std::string code, std::string message) {
    MeshResult r;
    r.error = {std::move(code), std::move(message)};
    return r;
}

std::uint32_t u32le(const std::byte* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) | (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}
float f32le(const std::byte* p) {
    const std::uint32_t b = u32le(p);
    float f;
    std::memcpy(&f, &b, sizeof f);
    return f;
}

/// Converts one source vertex to metres/ENU in double, then rounds once to float.
void convert(const StlOptions& o, double x, double y, double z, std::vector<float>& soup) {
    const double s = metres_per_unit(o.unit);
    const Vec3 e = to_enu(o.frame, {x * s, y * s, z * s});
    soup.push_back(static_cast<float>(e.x));
    soup.push_back(static_cast<float>(e.y));
    soup.push_back(static_cast<float>(e.z));
}

bool is_space(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\f' || c == '\v'; }

}  // namespace

std::string_view detect_stl(std::span<const std::byte> data) noexcept {
    if (data.size() >= 84) {
        const std::uint64_t n = u32le(data.data() + 80);
        if (84 + 50 * n == data.size()) return "binary";
    }
    std::size_t i = 0;
    while (i < data.size() && is_space(static_cast<char>(data[i]))) ++i;
    if (data.size() - i >= 5 && std::memcmp(data.data() + i, "solid", 5) == 0) return "ascii";
    return "";
}

MeshResult read_stl(std::span<const std::byte> data, const StlOptions& o) {
    if (data.size() > o.limits.max_file_bytes) return fail("stl.too_large", "file is " + std::to_string(data.size()) + " bytes, limit " + std::to_string(o.limits.max_file_bytes));
    const std::string_view kind = detect_stl(data);
    if (kind.empty()) {
        if (data.size() >= 84) return fail("stl.truncated", "neither a complete binary STL (size does not match its triangle count) nor an ASCII STL");
        return fail("stl.format", "not an STL file");
    }
    std::vector<float> soup;
    if (kind == "binary") {
        const std::size_t n = u32le(data.data() + 80);
        if (n == 0) return fail("mesh.empty", "the STL has no triangles");
        if (n > o.limits.max_triangles) return fail("mesh.too_many_triangles", std::to_string(n) + " triangles exceed the limit of " + std::to_string(o.limits.max_triangles));
        soup.reserve(n * 9);
        for (std::size_t t = 0; t < n; ++t) {
            const std::byte* rec = data.data() + 84 + 50 * t;
            for (int v = 0; v < 3; ++v) {
                const double x = static_cast<double>(f32le(rec + 12 + 12 * v)), y = static_cast<double>(f32le(rec + 16 + 12 * v)), z = static_cast<double>(f32le(rec + 20 + 12 * v));
                if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return fail("mesh.non_finite", "triangle " + std::to_string(t) + " has a non-finite coordinate");
                convert(o, x, y, z, soup);
            }
        }
        return TriangleMesh::build_from_soup(soup, o.limits);
    }
    // ASCII: token stream  solid [name] { facet normal nx ny nz outer loop (vertex x y z){3} endloop endfacet } endsolid [name]
    const std::string text(reinterpret_cast<const char*>(data.data()), data.size());
    std::size_t pos = 0;
    const auto next = [&]() -> std::string_view {
        while (pos < text.size() && is_space(text[pos])) ++pos;
        const std::size_t b = pos;
        while (pos < text.size() && !is_space(text[pos])) ++pos;
        return std::string_view(text).substr(b, pos - b);
    };
    const auto number = [&](double& out) {
        const std::string_view t = next();
        if (t.empty()) return false;
        const std::string tmp(t);
        char* end = nullptr;
        out = std::strtod(tmp.c_str(), &end);
        return *end == '\0' && std::isfinite(out);
    };
    std::string_view tok = next();
    if (tok != "solid") return fail("stl.format", "ASCII STL must start with 'solid'");
    // skip the optional solid name: everything up to the first 'facet' / 'endsolid'
    std::size_t triangles = 0;
    for (;;) {
        tok = next();
        if (tok.empty()) return fail("stl.truncated", "ASCII STL ended without 'endsolid'");
        if (tok == "endsolid") break;
        if (tok != "facet") continue;  // part of the solid name
        // facet
        if (next() != "normal") return fail("stl.syntax", "expected 'normal' in facet " + std::to_string(triangles));
        double dummy;
        for (int k = 0; k < 3; ++k)
            if (!number(dummy)) return fail("stl.syntax", "bad normal in facet " + std::to_string(triangles));
        if (next() != "outer" || next() != "loop") return fail("stl.syntax", "expected 'outer loop' in facet " + std::to_string(triangles));
        for (int v = 0; v < 3; ++v) {
            if (next() != "vertex") return fail("stl.syntax", "expected 'vertex' in facet " + std::to_string(triangles));
            double x, y, z;
            if (!number(x) || !number(y) || !number(z)) return fail("stl.syntax", "bad or non-finite vertex in facet " + std::to_string(triangles));
            convert(o, x, y, z, soup);
        }
        if (next() != "endloop" || next() != "endfacet") return fail("stl.syntax", "expected 'endloop endfacet' in facet " + std::to_string(triangles));
        if (++triangles > o.limits.max_triangles) return fail("mesh.too_many_triangles", "more than " + std::to_string(o.limits.max_triangles) + " triangles");
    }
    if (triangles == 0) return fail("mesh.empty", "the STL has no triangles");
    return TriangleMesh::build_from_soup(soup, o.limits);
}

}  // namespace blackbox::geometry
