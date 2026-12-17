// Triangle mesh, BVH, content hash and queries. Everything is a pure function of the mesh: no clocks, no threads.

#include "geometry_test_support.hpp"

#include <numbers>

namespace blackbox::geometry {
using namespace testing;

TEST(GeometryMesh, BuildWeldsVerticesAndReportsBounds) {
    const auto m = box_mesh(2, -1, 0, 4, 1, 2);
    EXPECT_EQ(m->triangle_count(), 12u);
    EXPECT_EQ(m->vertex_count(), 8u);   // 36 soup vertices welded to the 8 corners
    EXPECT_EQ(m->bounds().lo.x, 2.0);
    EXPECT_EQ(m->bounds().hi.z, 2.0);
    EXPECT_GT(m->memory_bytes(), 0u);
}

TEST(GeometryMesh, RaysHitAnalyticallyKnownDistances) {
    const auto m = box_mesh(2, -1, 0, 4, 1, 2);
    RayHit h;
    ASSERT_TRUE(m->raycast({0, 0, 1}, {1, 0, 0}, 100, h));
    EXPECT_NEAR(h.t, 2.0, 1e-12);                                     // front face x = 2
    ASSERT_TRUE(m->raycast({6, 0, 1}, {-1, 0, 0}, 100, h));
    EXPECT_NEAR(h.t, 2.0, 1e-12);                                     // from behind: double sided
    ASSERT_TRUE(m->raycast({3, 0, 1}, {1, 0, 0}, 100, h));
    EXPECT_NEAR(h.t, 1.0, 1e-12);                                     // from inside: the exit face
    const double s = std::sqrt(0.5);
    ASSERT_TRUE(m->raycast({3, 0, 5}, {0, 0, -1}, 100, h));
    EXPECT_NEAR(h.t, 3.0, 1e-12);                                     // down onto the top
    ASSERT_TRUE(m->raycast({0, 0, 4}, {s, 0, -s}, 100, h));
    EXPECT_NEAR(h.t, 2.0 * std::numbers::sqrt2, 1e-9);                // 45 degrees onto the top edge region (x = 2, z = 2)
    EXPECT_FALSE(m->raycast({0, 0, 1}, {1, 0, 0}, 1.9, h));           // beyond max_t
    EXPECT_FALSE(m->raycast({0, 0, 1}, {-1, 0, 0}, 100, h));          // pointing away
    EXPECT_FALSE(m->raycast({0, 5, 1}, {1, 0, 0}, 100, h));           // passes beside
    EXPECT_FALSE(m->raycast({0, 0, 1}, {0, 1, 0}, 100, h));           // parallel to the faces, outside the slab
    ASSERT_TRUE(m->raycast({0, 0, 1}, {1, 0, 0}, 100, h));
    EXPECT_LT(h.triangle, 12u);
}

TEST(GeometryMesh, RaysThroughEdgesAndCornersDoNotLeak) {
    const auto m = box_mesh(2, -1, 0, 4, 1, 2);
    RayHit h;
    ASSERT_TRUE(m->raycast({0, 0, 1}, {1, 0, 0}, 100, h));            // (2,0,1) lies on the face diagonal shared by two triangles
    EXPECT_NEAR(h.t, 2.0, 1e-9);
    ASSERT_TRUE(m->raycast({0, -1, 1}, {1, 0, 0}, 100, h));           // exactly on a vertical edge
    EXPECT_NEAR(h.t, 2.0, 1e-9);
    const double len = std::sqrt(11.0);
    ASSERT_TRUE(m->raycast({-1, -2, -1}, {3 / len, 1 / len, 1 / len}, 100, h));   // straight at the corner vertex (2,-1,0)
    EXPECT_NEAR(h.t, len, 1e-9);
    // a ray that lands a hair inside a triangle's edge, right next to a vertex, must still hit (no shrinking of triangles)
    const auto tri = mesh_of(std::vector<float>{0, 0, 0, 4, 0, 0, 0, 4, 0});
    ASSERT_TRUE(tri->raycast({3.9996, 0.0002, 5}, {0, 0, -1}, 10, h));
    EXPECT_NEAR(h.t, 5.0, 1e-9);
    ASSERT_TRUE(tri->raycast({0.0002, 3.9996, 5}, {0, 0, -1}, 10, h));
    EXPECT_FALSE(tri->raycast({4.001, 0.0, 5}, {0, 0, -1}, 10, h));                  // and just outside it must not
}

TEST(GeometryMesh, BvhMatchesTheBruteForceReferenceOnRandomScenes) {
    for (const std::size_t n : {1u, 3u, 4u, 5u, 17u, 500u, 3000u}) {
        const auto soup = random_soup(n, static_cast<std::uint32_t>(n));
        MeshLimits lim;
        lim.reject_degenerate = false;
        const auto m = mesh_of(soup, lim);
        std::mt19937 g(99);
        std::uniform_real_distribution<double> p(-25, 25), a(-1, 1);
        int hits = 0;
        for (int i = 0; i < 1500; ++i) {
            const Vec3 o{p(g), p(g), p(g) * 0.3};
            Vec3 d{a(g), a(g), a(g) * 0.5};
            const double len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
            if (len < 1e-6) continue;
            d = {d.x / len, d.y / len, d.z / len};
            RayHit fast{}, ref{};
            const bool f = m->raycast(o, d, 80, fast), r = m->raycast_reference(o, d, 80, ref);
            ASSERT_EQ(f, r) << "n=" << n << " ray " << i;
            if (f) {
                ++hits;
                ASSERT_EQ(fast.t, ref.t) << "n=" << n << " ray " << i;       // the same triangle test, so bit-identical
                ASSERT_EQ(fast.triangle, ref.triangle);
            }
        }
        if (n >= 500) EXPECT_GT(hits, 50) << n;
    }
}

TEST(GeometryMesh, CoincidentTrianglesResolveToTheLowestIndex) {
    std::vector<float> soup = {0, -1, -1, 0, 1, -1, 0, 0, 1, /* same plane, same triangle again */ 0, -1, -1, 0, 1, -1, 0, 0, 1};
    MeshLimits lim;
    const auto m = mesh_of(soup, lim);
    RayHit h;
    ASSERT_TRUE(m->raycast({-3, 0, 0}, {1, 0, 0}, 10, h));
    EXPECT_EQ(h.triangle, 0u);
    EXPECT_EQ(h.t, 3.0);
}

TEST(GeometryMesh, BlockedUsesAVehicleHeightBandAndPlanDistance) {
    // a wall x in [10, 10.5], y in [-2, 2], z in [0, 3]
    const auto wall = box_mesh(10, -2, 0, 10.5, 2, 3);
    EXPECT_FALSE(wall->blocked_xy(0, 0, 0.6, 0.3, 2.3));
    EXPECT_FALSE(wall->blocked_xy(9.3, 0, 0.6, 0.3, 2.3));    // 0.7 m from the face: clear
    EXPECT_TRUE(wall->blocked_xy(9.5, 0, 0.6, 0.3, 2.3));     // 0.5 m: overlaps
    EXPECT_TRUE(wall->blocked_xy(10.2, 0, 0.6, 0.3, 2.3));    // inside the footprint of the wall
    EXPECT_TRUE(wall->blocked_xy(9.5, 2.3, 0.6, 0.3, 2.3));   // near the end of the wall: distance to the corner edge is 0.58
    EXPECT_FALSE(wall->blocked_xy(9.5, 2.7, 0.6, 0.3, 2.3));  // beyond the end
    // a flat floor at z = 0 never blocks a vehicle whose clearance is 0.3; a ceiling above the band never blocks either
    const auto floor = mesh_of(std::vector<float>{-5, -5, 0, 5, -5, 0, 5, 5, 0, -5, -5, 0, 5, 5, 0, -5, 5, 0});
    EXPECT_FALSE(floor->blocked_xy(0, 0, 0.6, 0.3, 2.3));
    const auto ceiling = mesh_of(std::vector<float>{-5, -5, 5, 5, -5, 5, 5, 5, 5});
    EXPECT_FALSE(ceiling->blocked_xy(0, 0, 0.6, 0.3, 2.3));
    // a triangle that shares a leaf (and so a bounding box) with a tall one is still judged on its own height: the huge floor must not
    // block over its whole extent merely because the wall triangle next to it rises into the vehicle band
    const auto mixed = mesh_of(std::vector<float>{-50, -50, 0, 50, -50, 0, 0, 50, 0, 10, -2, 0, 10.5f, -2, 0, 10, -2, 3});
    EXPECT_FALSE(mixed->blocked_xy(0, 0, 0.6, 0.3, 2.3));
    EXPECT_TRUE(mixed->blocked_xy(10.2, -1.5, 0.6, 0.3, 2.3));
    // a low kerb below the clearance does not block; one above it does
    EXPECT_FALSE(box_mesh(0, -1, 0, 1, 1, 0.2)->blocked_xy(0.5, 0, 0.6, 0.3, 2.3));
    EXPECT_TRUE(box_mesh(0, -1, 0, 1, 1, 0.5)->blocked_xy(0.5, 0, 0.6, 0.3, 2.3));
}

TEST(GeometryMesh, DistanceToPointIsExactAndMatchesBruteForce) {
    const auto m = box_mesh(2, -1, 0, 4, 1, 2);
    Vec3 c;
    EXPECT_NEAR(m->distance_to_point({0, 0, 1}, &c), 2.0, 1e-12);
    EXPECT_NEAR(c.x, 2.0, 1e-12);
    EXPECT_NEAR(m->distance_to_point({3, 0, 1}), 1.0, 1e-12);                   // inside: nearest face (y or z) is 1 m away
    EXPECT_NEAR(m->distance_to_point({0, -3, -1}), std::sqrt(4 + 4 + 1), 1e-12);   // nearest feature is the corner (2,-1,0)
    EXPECT_EQ(m->distance_to_point({3, 0, 2}), 0.0);                            // on the surface
    const auto soup = random_soup(800, 5);
    MeshLimits lim;
    lim.reject_degenerate = false;
    const auto r = mesh_of(soup, lim);
    std::mt19937 g(4);
    std::uniform_real_distribution<double> p(-25, 25);
    for (int i = 0; i < 300; ++i) {
        const Vec3 q{p(g), p(g), p(g) * 0.3};
        double brute = 1e300;
        for (std::uint32_t t = 0; t < r->triangle_count(); ++t) {
            const auto v = [&](int k) { const auto i3 = 3ull * r->indices()[3ull * t + static_cast<std::size_t>(k)]; return Vec3{static_cast<double>(r->positions()[i3]), static_cast<double>(r->positions()[i3 + 1]), static_cast<double>(r->positions()[i3 + 2])}; };
            const Vec3 c2 = closest_point_on_triangle(q, v(0), v(1), v(2));
            brute = std::min(brute, std::sqrt((c2.x - q.x) * (c2.x - q.x) + (c2.y - q.y) * (c2.y - q.y) + (c2.z - q.z) * (c2.z - q.z)));
        }
        ASSERT_EQ(r->distance_to_point(q), brute) << i;
    }
}

TEST(GeometryMesh, ContentHashIsStableSensitiveAndWeldIndependent) {
    const auto a = box_mesh(2, -1, 0, 4, 1, 2);
    const auto b = box_mesh(2, -1, 0, 4, 1, 2);
    EXPECT_EQ(a->content_hash(), b->content_hash());
    EXPECT_EQ(a->content_hash().size(), 64u);
    EXPECT_NE(a->content_hash(), box_mesh(2, -1, 0, 4, 1, 2.001)->content_hash());       // one coordinate changes the hash
    // golden value: the canonical encoding must not drift between builds or machines (little-endian float32 / uint32, SHA-256).
    // It was also reproduced independently with a 10-line Python implementation of the documented layout.
    EXPECT_EQ(a->content_hash(), "ee2014b854acf2331e52a2ebdbd5b48cba1f094d1a7f8fd12b9ef211512ac01d");
}

TEST(GeometryMesh, BuildIsDeterministicAcrossRepeats) {
    const auto soup = random_soup(2000, 3);
    MeshLimits lim;
    lim.reject_degenerate = false;
    const auto a = mesh_of(soup, lim);
    const auto b = mesh_of(soup, lim);
    EXPECT_EQ(a->content_hash(), b->content_hash());
    EXPECT_EQ(a->positions(), b->positions());
    EXPECT_EQ(a->indices(), b->indices());
    std::mt19937 g(1);
    std::uniform_real_distribution<double> p(-25, 25);
    for (int i = 0; i < 200; ++i) {
        const Vec3 o{p(g), p(g), 0.5}, d{0.6, 0.8, 0.0};
        RayHit x{}, y{};
        ASSERT_EQ(a->raycast(o, d, 100, x), b->raycast(o, d, 100, y));
        ASSERT_EQ(x.t, y.t);
        ASSERT_EQ(x.triangle, y.triangle);
    }
}

TEST(GeometryMesh, InvalidMeshesAreRefusedWithStableCodes) {
    const auto code = [](std::span<const float> soup, MeshLimits l = {}) { return TriangleMesh::build_from_soup(soup, l).error.code; };
    EXPECT_EQ(code({}), "mesh.empty");
    EXPECT_EQ(code(std::vector<float>{1, 2, 3}), "mesh.shape");
    auto nan = box_soup(0, 0, 0, 1, 1, 1);
    nan[4] = std::nanf("");
    EXPECT_EQ(code(nan), "mesh.non_finite");
    nan[4] = INFINITY;
    EXPECT_EQ(code(nan), "mesh.non_finite");
    auto far = box_soup(0, 0, 0, 1, 1, 1);
    far[0] = 2.0e4f;
    EXPECT_EQ(code(far), "mesh.bounds");
    MeshLimits small;
    small.max_triangles = 11;
    EXPECT_EQ(code(box_soup(0, 0, 0, 1, 1, 1), small), "mesh.too_many_triangles");
    const std::vector<float> degenerate = {0, 0, 0, 1, 0, 0, 2, 0, 0};            // collinear: zero area
    EXPECT_EQ(code(degenerate), "mesh.degenerate");
    const std::vector<float> repeated = {0, 0, 0, 1, 0, 0, 1, 0, 0};              // repeated vertex
    EXPECT_EQ(code(repeated), "mesh.degenerate");
    MeshLimits lenient;
    lenient.reject_degenerate = false;
    EXPECT_EQ(code(degenerate, lenient), "");
    const std::vector<float> sliver = {0, 0, 0, 1, 0, 0, 0, 1e-6f, 0};              // area 5e-7 m^2: fine
    EXPECT_EQ(code(sliver), "");
    // indexed input
    const std::vector<float> pos = {0, 0, 0, 1, 0, 0, 0, 1, 0};
    EXPECT_EQ(TriangleMesh::build_indexed(pos, std::vector<std::uint32_t>{0, 1, 3}).error.code, "mesh.index");
    EXPECT_EQ(TriangleMesh::build_indexed(pos, std::vector<std::uint32_t>{0, 1}).error.code, "mesh.shape");
    EXPECT_TRUE(TriangleMesh::build_indexed(pos, std::vector<std::uint32_t>{0, 1, 2}).ok());
    const auto bad = TriangleMesh::build_from_soup(degenerate);
    EXPECT_FALSE(bad.ok());
    EXPECT_EQ(bad.mesh, nullptr);
}

TEST(GeometryMesh, TriangleRoutinesAreCorrect) {
    const Vec3 a{0, 0, 0}, b{4, 0, 0}, c{0, 4, 0};
    double t;
    EXPECT_TRUE(ray_triangle({1, 1, 5}, {0, 0, -1}, a, b, c, t));
    EXPECT_NEAR(t, 5.0, 1e-12);
    EXPECT_FALSE(ray_triangle({3, 3, 5}, {0, 0, -1}, a, b, c, t));                // outside the hypotenuse
    EXPECT_FALSE(ray_triangle({1, 1, -5}, {0, 0, -1}, a, b, c, t));               // behind the origin
    EXPECT_FALSE(ray_triangle({1, 1, 5}, {1, 0, 0}, a, b, c, t));                 // parallel
    const Vec3 inside = closest_point_on_triangle({1, 1, 3}, a, b, c);
    EXPECT_NEAR(inside.z, 0.0, 1e-12);
    EXPECT_NEAR(inside.x, 1.0, 1e-12);
    const Vec3 edge = closest_point_on_triangle({5, 5, 0}, a, b, c);               // nearest point is on the hypotenuse
    EXPECT_NEAR(edge.x + edge.y, 4.0, 1e-12);
    const Vec3 vtx = closest_point_on_triangle({-2, -2, 0}, a, b, c);
    EXPECT_EQ(vtx.x, 0.0);
}

}  // namespace blackbox::geometry
