#pragma once

#include "blackbox/geometry/library.hpp"
#include "blackbox/geometry/mesh.hpp"
#include "blackbox/geometry/stl.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <random>
#include <sstream>

namespace blackbox::geometry::testing {

namespace fs = std::filesystem;

/// 12 outward-wound triangles of an axis-aligned box (9 floats each).
inline std::vector<float> box_soup(double x0, double y0, double z0, double x1, double y1, double z1) {
    const float p[8][3] = {{float(x0), float(y0), float(z0)}, {float(x1), float(y0), float(z0)}, {float(x1), float(y1), float(z0)}, {float(x0), float(y1), float(z0)},
                           {float(x0), float(y0), float(z1)}, {float(x1), float(y0), float(z1)}, {float(x1), float(y1), float(z1)}, {float(x0), float(y1), float(z1)}};
    const int tri[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    std::vector<float> s;
    for (const auto& t : tri)
        for (const int v : t)
            for (int a = 0; a < 3; ++a) s.push_back(p[v][a]);
    return s;
}

inline std::shared_ptr<const TriangleMesh> mesh_of(std::span<const float> soup, const MeshLimits& l = {}) {
    MeshResult r = TriangleMesh::build_from_soup(soup, l);
    EXPECT_TRUE(r.ok()) << r.error.code << ": " << r.error.message;
    return r.mesh;
}

inline std::shared_ptr<const TriangleMesh> box_mesh(double x0, double y0, double z0, double x1, double y1, double z1) {
    const auto s = box_soup(x0, y0, z0, x1, y1, z1);
    return mesh_of(s);
}

inline void put32(std::vector<std::byte>& b, std::uint32_t v) {
    for (int s = 0; s < 32; s += 8) b.push_back(static_cast<std::byte>((v >> s) & 0xFF));
}
inline void putf(std::vector<std::byte>& b, float f) {
    std::uint32_t v;
    std::memcpy(&v, &f, sizeof v);
    put32(b, v);
}

/// Binary STL (80-byte header, count, 50-byte records) of a soup.
inline std::vector<std::byte> binary_stl(std::span<const float> soup, const char* header = "test stl") {
    std::vector<std::byte> b(80, std::byte{0});
    for (std::size_t i = 0; header[i] != '\0' && i < 80; ++i) b[i] = static_cast<std::byte>(header[i]);
    const std::size_t n = soup.size() / 9;
    put32(b, static_cast<std::uint32_t>(n));
    for (std::size_t t = 0; t < n; ++t) {
        for (int k = 0; k < 3; ++k) putf(b, 0.0f);   // normal (ignored by the reader)
        for (int k = 0; k < 9; ++k) putf(b, soup[9 * t + static_cast<std::size_t>(k)]);
        b.push_back(std::byte{0});
        b.push_back(std::byte{0});
    }
    return b;
}

inline std::vector<std::byte> ascii_stl(std::span<const float> soup, const std::string& name = "part one") {
    std::ostringstream o;
    o.precision(9);
    o << "solid " << name << "\n";
    for (std::size_t t = 0; t < soup.size() / 9; ++t) {
        o << "  facet normal 0 0 1\n    outer loop\n";
        for (int v = 0; v < 3; ++v) o << "      vertex " << soup[9 * t + 3 * static_cast<std::size_t>(v)] << " " << soup[9 * t + 3 * static_cast<std::size_t>(v) + 1] << " " << soup[9 * t + 3 * static_cast<std::size_t>(v) + 2] << "\n";
        o << "    endloop\n  endfacet\n";
    }
    o << "endsolid " << name << "\n";
    const std::string s = o.str();
    std::vector<std::byte> b(s.size());
    std::memcpy(b.data(), s.data(), s.size());
    return b;
}

inline std::vector<std::byte> bytes_of(const std::string& s) {
    std::vector<std::byte> b(s.size());
    std::memcpy(b.data(), s.data(), s.size());
    return b;
}

/// Deterministic pseudo-random scene of `n` small triangles inside a 40 m cube.
inline std::vector<float> random_soup(std::size_t n, std::uint32_t seed = 7) {
    std::mt19937 g(seed);
    std::uniform_real_distribution<float> pos(-20.0f, 20.0f), jit(-1.5f, 1.5f);
    std::vector<float> s;
    s.reserve(n * 9);
    for (std::size_t i = 0; i < n; ++i) {
        const float cx = pos(g), cy = pos(g), cz = pos(g) * 0.25f;
        for (int v = 0; v < 3; ++v) {
            s.push_back(cx + jit(g));
            s.push_back(cy + jit(g));
            s.push_back(cz + jit(g));
        }
    }
    return s;
}

/// A fresh empty directory under the system temp dir, removed on destruction.
struct TempDir {
    fs::path path;
    TempDir() {
        static std::atomic<int> counter{0};
        path = fs::temp_directory_path() / ("cea-geometry-test-" + std::to_string(std::random_device{}()) + "-" + std::to_string(counter++));
        fs::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        fs::remove_all(path, ec);
    }
};

inline std::vector<std::byte> read_all(const fs::path& p) {
    std::ifstream f(p, std::ios::binary);
    std::vector<char> c((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::vector<std::byte> b(c.size());
    std::memcpy(b.data(), c.data(), c.size());
    return b;
}
inline void write_all(const fs::path& p, const std::string& text) {
    fs::create_directories(p.parent_path());
    std::ofstream f(p, std::ios::binary | std::ios::trunc);
    f << text;
}

}  // namespace blackbox::geometry::testing
