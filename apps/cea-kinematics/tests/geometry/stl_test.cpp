// STL reading: formats, units, coordinate frames, and every way a file can be wrong.

#include "geometry_test_support.hpp"

namespace blackbox::geometry {
using namespace testing;

#ifndef CEA_GEOMETRY_FIXTURES
#define CEA_GEOMETRY_FIXTURES "."
#endif

namespace {
StlOptions opt(Unit u = Unit::metre, SourceFrame f = SourceFrame::z_up) {
    StlOptions o;
    o.unit = u;
    o.frame = f;
    return o;
}
MeshResult read(const std::vector<std::byte>& b, const StlOptions& o = opt()) { return read_stl(b, o); }
double volume(const TriangleMesh& m) {  // divergence theorem over the closed surface
    double v = 0;
    for (std::size_t t = 0; t < m.triangle_count(); ++t) {
        const auto p = [&](int k) { const auto i = 3ull * m.indices()[3 * t + static_cast<std::size_t>(k)]; return Vec3{static_cast<double>(m.positions()[i]), static_cast<double>(m.positions()[i + 1]), static_cast<double>(m.positions()[i + 2])}; };
        const Vec3 a = p(0), b = p(1), c = p(2);
        v += (a.x * (b.y * c.z - b.z * c.y) - a.y * (b.x * c.z - b.z * c.x) + a.z * (b.x * c.y - b.y * c.x)) / 6.0;
    }
    return v;
}
}  // namespace

TEST(GeometryStl, BinaryAndAsciiProduceTheSameMesh) {
    const auto soup = box_soup(2, -1, 0, 4, 1, 2);
    const auto bin = read(binary_stl(soup));
    const auto asc = read(ascii_stl(soup));
    ASSERT_TRUE(bin.ok()) << bin.error.message;
    ASSERT_TRUE(asc.ok()) << asc.error.message;
    EXPECT_EQ(bin.mesh->content_hash(), asc.mesh->content_hash());
    EXPECT_EQ(bin.mesh->triangle_count(), 12u);
    EXPECT_EQ(detect_stl(binary_stl(soup)), "binary");
    EXPECT_EQ(detect_stl(ascii_stl(soup)), "ascii");
    EXPECT_EQ(detect_stl(bytes_of("hello")), "");
    // a binary file whose 80-byte header happens to start with "solid" is still binary (sizes decide, not the text)
    EXPECT_EQ(detect_stl(binary_stl(soup, "solid exported by something")), "binary");
    EXPECT_TRUE(read(binary_stl(soup, "solid exported by something")).ok());
}

TEST(GeometryStl, UnitsConvertToMetresExactly) {
    const auto soup = box_soup(0, 0, 0, 1000, 2000, 3000);
    for (const auto& [unit, sx] : std::vector<std::pair<Unit, double>>{{Unit::millimetre, 1.0}, {Unit::centimetre, 10.0}, {Unit::metre, 1000.0}, {Unit::inch, 25.4}}) {
        const auto r = read(binary_stl(soup), opt(unit));
        ASSERT_TRUE(r.ok()) << to_string(unit);
        EXPECT_NEAR(r.mesh->bounds().hi.x, 1000.0 * metres_per_unit(unit), 1e-3 * std::max(1.0, sx));
        EXPECT_NEAR(r.mesh->bounds().hi.z, 3000.0 * metres_per_unit(unit), 1e-2 * std::max(1.0, sx));
    }
    EXPECT_EQ(metres_per_unit(Unit::millimetre), 0.001);
    EXPECT_EQ(metres_per_unit(Unit::inch), 0.0254);
    EXPECT_EQ(parse_unit("mm"), Unit::millimetre);
    EXPECT_FALSE(parse_unit("MM").has_value());
    EXPECT_FALSE(parse_unit("furlong").has_value());
    EXPECT_FALSE(parse_unit("").has_value());
    // a coordinate that is fine in millimetres is out of bounds when read as metres
    EXPECT_EQ(read(binary_stl(box_soup(0, 0, 0, 1.0e6, 1, 1)), opt(Unit::metre)).error.code, "mesh.bounds");
    EXPECT_TRUE(read(binary_stl(box_soup(0, 0, 0, 1.0e6, 1, 1)), opt(Unit::millimetre)).ok());
}

TEST(GeometryStl, FrameConversionIsAnExplicitProperRotation) {
    // z-up is the identity; y-up (x east, y up, z south) maps to ENU as (x, -z, y)
    const Vec3 v{1, 2, 3};
    EXPECT_EQ(to_enu(SourceFrame::z_up, v).y, 2.0);
    const Vec3 e = to_enu(SourceFrame::y_up, v);
    EXPECT_EQ(e.x, 1.0);
    EXPECT_EQ(e.y, -3.0);
    EXPECT_EQ(e.z, 2.0);
    // proper rotation: preserves length, and the basis maps to a right-handed basis (det = +1)
    const Vec3 ex = to_enu(SourceFrame::y_up, {1, 0, 0}), ey = to_enu(SourceFrame::y_up, {0, 1, 0}), ez = to_enu(SourceFrame::y_up, {0, 0, 1});
    const double det = ex.x * (ey.y * ez.z - ey.z * ez.y) - ex.y * (ey.x * ez.z - ey.z * ez.x) + ex.z * (ey.x * ez.y - ey.y * ez.x);
    EXPECT_EQ(det, 1.0);
    EXPECT_EQ(ey.z, 1.0);                      // the source's "up" becomes ENU up
    // a y-up box 4 high stands 4 high (in z) after reading, and its depth (source z) points south (negative north)
    const auto up = read(binary_stl(box_soup(0, 0, 0, 1, 4, 2)), opt(Unit::metre, SourceFrame::y_up));
    ASSERT_TRUE(up.ok());
    EXPECT_NEAR(up.mesh->bounds().hi.z, 4.0, 1e-6);
    EXPECT_NEAR(up.mesh->bounds().lo.y, -2.0, 1e-6);
    EXPECT_NEAR(up.mesh->bounds().hi.y, 0.0, 1e-6);
    // the same file read as z-up is simply not the same geometry: the declaration decides, nothing is guessed
    const auto flat = read(binary_stl(box_soup(0, 0, 0, 1, 4, 2)), opt(Unit::metre, SourceFrame::z_up));
    EXPECT_NEAR(flat.mesh->bounds().hi.z, 2.0, 1e-6);
    EXPECT_NE(up.mesh->content_hash(), flat.mesh->content_hash());
    EXPECT_EQ(parse_frame("z-up"), SourceFrame::z_up);
    EXPECT_EQ(parse_frame("y-up"), SourceFrame::y_up);
    for (const char* bad : {"x-up", "Z-up", "zup", "left-handed", "", "enu"}) EXPECT_FALSE(parse_frame(bad).has_value()) << bad;
}

TEST(GeometryStl, MalformedBinaryFilesAreRefused) {
    const auto good = binary_stl(box_soup(0, 0, 0, 1, 1, 1));
    auto truncated = good;
    truncated.resize(good.size() - 7);
    EXPECT_EQ(read(truncated).error.code, "stl.truncated");
    auto extra = good;
    extra.push_back(std::byte{1});
    EXPECT_EQ(read(extra).error.code, "stl.truncated");               // trailing bytes: the size no longer matches the count
    auto header_only = std::vector<std::byte>(84, std::byte{0});
    EXPECT_EQ(read(header_only).error.code, "mesh.empty");            // count 0 and size 84 => a binary STL with no triangles
    EXPECT_EQ(read(std::vector<std::byte>{}).error.code, "stl.format");
    EXPECT_EQ(read(bytes_of("not an stl at all")).error.code, "stl.format");
    std::vector<std::byte> noise(1000);
    for (std::size_t i = 0; i < noise.size(); ++i) noise[i] = static_cast<std::byte>((i * 131 + 7) & 0xFF);
    EXPECT_FALSE(read(noise).ok());
    // a header that claims an enormous triangle count cannot make the reader allocate: the size check fails first
    auto huge = std::vector<std::byte>(84, std::byte{0});
    huge[80] = huge[81] = huge[82] = huge[83] = std::byte{0xFF};
    EXPECT_FALSE(read(huge).ok());
    // non-finite coordinates
    auto nan = binary_stl(box_soup(0, 0, 0, 1, 1, 1));
    const float f = std::nanf("");
    std::memcpy(&nan[84 + 12], &f, 4);
    EXPECT_EQ(read(nan).error.code, "mesh.non_finite");
    // random corruption never crashes (every outcome is a valid mesh or an error)
    std::mt19937 g(5);
    for (int i = 0; i < 300; ++i) {
        auto c = good;
        c[g() % c.size()] = static_cast<std::byte>(g() & 0xFF);
        c.resize(std::max<std::size_t>(1, c.size() - (g() % 3 == 0 ? g() % 60 : 0)));
        const auto r = read(c);
        EXPECT_TRUE(r.ok() || !r.error.code.empty());
    }
}

TEST(GeometryStl, MalformedAsciiFilesAreRefused) {
    const auto code = [](const std::string& s) { return read(bytes_of(s)).error.code; };
    const std::string facet = "facet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\n";
    EXPECT_EQ(code("solid t\n" + facet + "endsolid t\n"), "");
    EXPECT_EQ(code("solid t\n" + facet), "stl.truncated");                                                    // no endsolid
    EXPECT_EQ(code("solid t\nendsolid t\n"), "mesh.empty");
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nendloop\nendfacet\nendsolid\n"), "stl.syntax");   // two vertices
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 abc\nendloop\nendfacet\nendsolid\n"), "stl.syntax");
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 nan\nendloop\nendfacet\nendsolid\n"), "stl.syntax");
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 inf\nendloop\nendfacet\nendsolid\n"), "stl.syntax");
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendfacet\nendsolid\n"), "stl.syntax");     // missing endloop
    EXPECT_EQ(code("solid t\nfacet 0 0 1\nouter loop\nendsolid\n"), "stl.syntax");
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 2 0 0\nendloop\nendfacet\nendsolid\n"), "mesh.degenerate");
    EXPECT_EQ(code("solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1e400 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid\n"), "stl.syntax");   // overflows to inf
    EXPECT_EQ(code("   solid t\n" + facet + "endsolid"), "");                                                  // leading whitespace, no name after endsolid
    EXPECT_EQ(code("solid t\n" + facet + facet + "endsolid t\n"), "");                                          // the same triangle twice is allowed
}

TEST(GeometryStl, LimitsApplyToEveryEncoding) {
    const auto soup = box_soup(0, 0, 0, 1, 1, 1);
    StlOptions o = opt();
    o.limits.max_triangles = 11;
    EXPECT_EQ(read(binary_stl(soup), o).error.code, "mesh.too_many_triangles");
    EXPECT_EQ(read(ascii_stl(soup), o).error.code, "mesh.too_many_triangles");
    o.limits.max_triangles = 12;
    EXPECT_TRUE(read(binary_stl(soup), o).ok());
    o.limits.max_file_bytes = 100;
    EXPECT_EQ(read(binary_stl(soup), o).error.code, "stl.too_large");
    EXPECT_EQ(read(ascii_stl(soup), o).error.code, "stl.too_large");
    StlOptions tight = opt();
    tight.limits.max_extent_m = 0.5;
    EXPECT_EQ(read(binary_stl(soup), tight).error.code, "mesh.bounds");
    StlOptions area = opt();
    area.limits.min_triangle_area_m2 = 10.0;
    EXPECT_EQ(read(binary_stl(soup), area).error.code, "mesh.degenerate");
}

TEST(GeometryStl, ReadsARealOgen110ExportAndMatchesTheDocumentItWasMadeFrom) {
    // tests/geometry/fixtures/ogen_1_1_0_obstacles_mm.stl was produced by the released OGEN 1.1.0 (PAI cad.create + cad.export stl)
    // from a metre document: a box 4 x 0.5 x 3 at (2,-3,0) and a cylinder r 0.4, h 2.5 at (-3, 2, 0). OGEN writes STL in millimetres.
    const auto bytes = read_all(std::string(CEA_GEOMETRY_FIXTURES) + "/ogen_1_1_0_obstacles_mm.stl");
    ASSERT_FALSE(bytes.empty());
    EXPECT_EQ(detect_stl(bytes), "binary");
    StlOptions o = opt(Unit::millimetre, SourceFrame::z_up);
    const auto r = read(bytes, o);
    ASSERT_TRUE(r.ok()) << r.error.code << ": " << r.error.message;
    const Aabb& b = r.mesh->bounds();
    EXPECT_NEAR(b.lo.x, -3.4, 1e-4);
    EXPECT_NEAR(b.lo.y, -3.0, 1e-4);
    EXPECT_NEAR(b.lo.z, 0.0, 1e-4);
    EXPECT_NEAR(b.hi.x, 6.0, 1e-4);
    EXPECT_NEAR(b.hi.y, 2.4, 1e-4);
    EXPECT_NEAR(b.hi.z, 3.0, 1e-4);
    EXPECT_EQ(r.mesh->triangle_count(), 152u);
    EXPECT_NEAR(volume(*r.mesh), 4.0 * 0.5 * 3.0 + 3.14159265358979 * 0.16 * 2.5, 0.02);   // 7.2566 m^3 (the cylinder is faceted)
    RayHit h;
    ASSERT_TRUE(r.mesh->raycast({0, -2.75, 1.5}, {1, 0, 0}, 50, h));                           // through the wall's mid-height
    EXPECT_NEAR(h.t, 2.0, 1e-4);                                                                // its west face is at x = 2 m
    // Read with the wrong declared unit the same file is simply 1000 times too big: 6 km is inside the 10 km limit, so no check can
    // catch it. That is why the unit is never guessed and lives in the manifest. A tighter extent limit does refuse it.
    const auto wrong = read(bytes, opt(Unit::metre));
    ASSERT_TRUE(wrong.ok());
    EXPECT_NEAR(wrong.mesh->bounds().hi.x, 6000.0, 1e-3);
    EXPECT_NE(wrong.mesh->content_hash(), r.mesh->content_hash());
    StlOptions limited = opt(Unit::metre);
    limited.limits.max_extent_m = 1000.0;
    EXPECT_EQ(read(bytes, limited).error.code, "mesh.bounds");
    // and an ASCII re-encoding of the same triangles gives the same mesh
    std::vector<float> soup;
    for (std::size_t t = 0; t < 152; ++t)
        for (int k = 0; k < 9; ++k) {
            float f;
            std::memcpy(&f, &bytes[84 + 50 * t + 12 + 4 * static_cast<std::size_t>(k)], 4);
            soup.push_back(f);
        }
    const auto again = read(ascii_stl(soup), o);
    ASSERT_TRUE(again.ok()) << again.error.message;
    EXPECT_EQ(again.mesh->content_hash(), r.mesh->content_hash());
}

}  // namespace blackbox::geometry
