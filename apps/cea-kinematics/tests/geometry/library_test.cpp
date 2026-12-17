// The geometry manifest and the confined geometry directory: the contract with OGEN (or any STL producer) and the
// guard against path traversal, ambiguous declarations and tampering.

#include "geometry_test_support.hpp"

namespace blackbox::geometry {
using namespace testing;

namespace {

std::string good_manifest(const std::string& hash = std::string(64, 'a')) {
    Manifest m;
    m.mesh_file = "wall.stl";
    m.origin = "ogen-cad-document";
    m.unit = Unit::millimetre;
    m.frame = SourceFrame::z_up;
    m.document = "ogen:obstacles";
    m.ogen_release = "1.1.0";
    m.ogen_commit = "47e427c";
    m.content_hash = hash;
    return serialize_manifest(m);
}

std::string replace(std::string s, const std::string& a, const std::string& b) {
    const auto i = s.find(a);
    EXPECT_NE(i, std::string::npos) << a;
    return i == std::string::npos ? s : s.replace(i, a.size(), b);
}

MeshError import_wall(GeometryLibrary& lib, const std::string& tenant, const std::string& name, Unit u = Unit::metre, SourceFrame f = SourceFrame::z_up,
                      const std::string& origin = "external-stl", bool overwrite = false, std::string* hash = nullptr) {
    return lib.import_stl(tenant, name, binary_stl(box_soup(10, -2, 0, 10.5, 2, 3)), u, f, origin, origin == "external-stl" ? "" : "ogen:wall", "1.1.0", "47e427c", overwrite, hash);
}

}  // namespace

TEST(GeometryManifest, ARoundTripPreservesEveryDeclaration) {
    const ManifestResult r = parse_manifest(good_manifest());
    ASSERT_TRUE(r.ok()) << r.error.message;
    EXPECT_EQ(r.manifest->unit, Unit::millimetre);
    EXPECT_EQ(r.manifest->frame, SourceFrame::z_up);
    EXPECT_EQ(r.manifest->document, "ogen:obstacles");
    EXPECT_EQ(r.manifest->ogen_commit, "47e427c");
    EXPECT_EQ(serialize_manifest(*r.manifest), good_manifest());
    Manifest y;
    y.mesh_file = "a.stl";
    y.unit = Unit::inch;
    y.frame = SourceFrame::y_up;
    y.content_hash = std::string(64, '0');
    const ManifestResult yr = parse_manifest(serialize_manifest(y));
    ASSERT_TRUE(yr.ok()) << yr.error.message;
    EXPECT_EQ(yr.manifest->frame, SourceFrame::y_up);
    EXPECT_NE(serialize_manifest(y).find("y-up-to-z-up"), std::string::npos);
    EXPECT_NE(serialize_manifest(y).find("0.0254"), std::string::npos);
}

TEST(GeometryManifest, AmbiguousUnsupportedAndMalformedDeclarationsAreRefused) {
    const std::string good = good_manifest();
    struct Case {
        std::string text;
        const char* why;
    };
    const std::vector<Case> bad = {
        {replace(good, "\"z-up\"", "\"x-up\""), "unsupported frame"},
        {replace(good, "\"unit\": \"mm\", \"frame\"", "\"unit\": \"furlong\", \"frame\""), "unknown unit"},
        {replace(good, "\"scale_to_metres\": 0.001", "\"scale_to_metres\": 1"), "scale disagrees with the unit"},
        {replace(good, "\"axes\": \"identity\"", "\"axes\": \"y-up-to-z-up\""), "axes disagree with the frame"},
        {replace(good, "\"frame\": \"cea-enu\"", "\"frame\": \"ogen-scene\""), "wrong destination frame"},
        {replace(good, "\"destination\": {\"unit\": \"m\"", "\"destination\": {\"unit\": \"mm\""), "wrong destination unit"},
        {replace(good, "\"version\": 1", "\"version\": 2"), "future version"},
        {replace(good, "cea-geometry", "something-else"), "wrong format"},
        {replace(good, "\"file\": \"wall.stl\"", "\"file\": \"../wall.stl\""), "path in mesh.file"},
        {replace(good, "\"file\": \"wall.stl\"", "\"file\": \"sub/wall.stl\""), "separator in mesh.file"},
        {replace(good, "\"file\": \"wall.stl\"", "\"file\": \"wall.obj\""), "not an stl"},
        {replace(good, "\"file\": \"wall.stl\"", "\"file\": \"C:\\\\x.stl\""), "drive path"},
        {replace(good, "\"ogen\": {\"document\": \"ogen:obstacles\", ", "\"ogen\": {"), "ogen origin without a document reference"},
        {replace(good, std::string(64, 'a'), "abc"), "short hash"},
        {replace(good, std::string(64, 'a'), std::string(64, 'A')), "uppercase hash"},
        {replace(good, "\"origin\": \"ogen-cad-document\"", "\"origin\": \"somewhere\""), "unknown origin"},
        {replace(good, "\"version\": 1,", "\"version\": 1, \"extra\": true,"), "unknown field"},
        {"{}", "empty object"},
        {"[]", "not an object"},
        {"", "empty"},
        {"{\"format\":", "truncated"},
        {replace(good, "\"unit\": \"mm\", \"frame\": \"z-up\"", "\"unit\": \"mm\""), "missing frame: no default is assumed"},
        {replace(good, "\"version\": 1", "\"version\": 1, \"version\": 1"), "duplicate key"},
        {std::string(70000, ' ') + good, "oversized"},
    };
    for (const Case& c : bad) {
        const ManifestResult r = parse_manifest(c.text);
        EXPECT_FALSE(r.ok()) << c.why;
        EXPECT_EQ(r.error.code, "manifest.invalid") << c.why;
    }
    // an external STL needs no OGEN reference
    Manifest ext;
    ext.mesh_file = "x.stl";
    ext.origin = "external-stl";
    ext.content_hash = std::string(64, 'b');
    EXPECT_TRUE(parse_manifest(serialize_manifest(ext)).ok());
}

TEST(GeometryLibrary, ImportThenLoadRoundTripsAndSharesIdenticalGeometry) {
    TempDir dir;
    GeometryLibrary lib(dir.path);
    std::string hash;
    const MeshError imported = import_wall(lib, "farm-a", "wall", Unit::metre, SourceFrame::z_up, "ogen-cad-document", false, &hash);
    ASSERT_TRUE(imported.ok()) << imported.code << ": " << imported.message;
    const LoadResult a = lib.load("farm-a", "wall");
    ASSERT_TRUE(a.ok()) << a.error.code << ": " << a.error.message;
    EXPECT_EQ(a.geometry->mesh->content_hash(), hash);
    EXPECT_EQ(a.geometry->manifest.document, "ogen:wall");
    EXPECT_EQ(a.geometry->manifest.origin, "ogen-cad-document");
    EXPECT_NEAR(a.geometry->mesh->bounds().hi.x, 10.5, 1e-6);
    const LoadResult b = lib.load("farm-a", "wall");
    ASSERT_TRUE(b.ok());
    EXPECT_EQ(a.geometry->mesh.get(), b.geometry->mesh.get());      // one object for identical content, not two copies
    EXPECT_EQ(import_wall(lib, "farm-a", "wall").code, "geometry.exists");   // no silent overwrite
    EXPECT_TRUE(import_wall(lib, "farm-a", "wall", Unit::metre, SourceFrame::z_up, "external-stl", true).ok());
    const auto listed = lib.list("farm-a");
    ASSERT_EQ(listed.size(), 1u);
    EXPECT_EQ(listed[0].name, "wall");
    EXPECT_GT(listed[0].mesh_bytes, 84u);
}

TEST(GeometryLibrary, UnitsAndFramesFromTheManifestAreAppliedOnLoad) {
    TempDir dir;
    GeometryLibrary lib(dir.path);
    ASSERT_TRUE(lib.import_stl("t", "mm_wall", binary_stl(box_soup(10000, -2000, 0, 10500, 2000, 3000)), Unit::millimetre, SourceFrame::z_up, "external-stl", "", "", "", false).ok());
    const auto mm = lib.load("t", "mm_wall");
    ASSERT_TRUE(mm.ok());
    EXPECT_NEAR(mm.geometry->mesh->bounds().hi.x, 10.5, 1e-6);
    EXPECT_NEAR(mm.geometry->mesh->bounds().hi.z, 3.0, 1e-6);
    ASSERT_TRUE(lib.import_stl("t", "yup_wall", binary_stl(box_soup(0, 0, 0, 1, 4, 2)), Unit::metre, SourceFrame::y_up, "external-stl", "", "", "", false).ok());
    const auto y = lib.load("t", "yup_wall");
    ASSERT_TRUE(y.ok());
    EXPECT_NEAR(y.geometry->mesh->bounds().hi.z, 4.0, 1e-6);          // the file's up axis is ENU up
    EXPECT_EQ(y.geometry->manifest.frame, SourceFrame::y_up);
}

TEST(GeometryLibrary, PathTraversalAndArbitraryPathsCanNeverBeNamed) {
    TempDir dir;
    GeometryLibrary lib(dir.path);
    ASSERT_TRUE(import_wall(lib, "farm-a", "wall").ok());
    // something outside the geometry directory that a traversal would reach
    write_all(dir.path.parent_path() / "cea-secret.stl", "secret");
    const std::string too_long(65, 'a');
    for (const std::string& name : std::vector<std::string>{"../wall", "..\\wall", "a/b", "a\\b", ".", "..", "", "wall.stl", "wall.cea-geometry.json", "C:wall", "C:/x", "/etc/passwd", "wall\n", "w ll", "wall%00", "~", too_long}) {
        const LoadResult r = lib.load("farm-a", name);
        EXPECT_FALSE(r.ok()) << "[" << name << "]";
        EXPECT_EQ(r.error.code, "geometry.name") << "[" << name << "]";
    }
    EXPECT_EQ(lib.load("farm-a", std::string("wall\0x", 6)).error.code, "geometry.name");
    for (const char* tenant : {"../farm-a", "farm-a/..", "..", "", "a/b", "a\\b", "farm a", "farm-a\n"}) {
        EXPECT_EQ(lib.load(tenant, "wall").error.code, "geometry.tenant") << "[" << tenant << "]";
        EXPECT_TRUE(lib.list(tenant).empty());
        EXPECT_EQ(import_wall(lib, tenant, "w").code, "geometry.tenant") << "[" << tenant << "]";
    }
    EXPECT_EQ(import_wall(lib, "farm-a", "../escape").code, "geometry.name");
    EXPECT_FALSE(fs::exists(dir.path.parent_path() / "escape.stl"));
    // a manifest that points its mesh outside is refused when the manifest is written by hand
    write_all(dir.path / "farm-a" / "evil.cea-geometry.json", replace(good_manifest(), "wall.stl", "../../cea-secret.stl"));
    EXPECT_FALSE(lib.load("farm-a", "evil").ok());
    std::error_code ec;
    fs::remove(dir.path.parent_path() / "cea-secret.stl", ec);
}

TEST(GeometryLibrary, TenantsAreIsolatedFromEachOther) {
    TempDir dir;
    GeometryLibrary lib(dir.path);
    ASSERT_TRUE(import_wall(lib, "farm-a", "wall").ok());
    EXPECT_TRUE(lib.load("farm-a", "wall").ok());
    EXPECT_EQ(lib.load("farm-b", "wall").error.code, "geometry.not_found");
    EXPECT_TRUE(lib.list("farm-b").empty());
    ASSERT_TRUE(import_wall(lib, "farm-b", "wall").ok());                // the same name in another tenant is a different file
    EXPECT_EQ(lib.list("farm-a").size(), 1u);
    EXPECT_EQ(lib.list("farm-b").size(), 1u);
}

TEST(GeometryLibrary, TamperedCorruptedAndOversizedFilesAreRefused) {
    TempDir dir;
    GeometryLibrary lib(dir.path);
    ASSERT_TRUE(import_wall(lib, "t", "wall").ok());
    const fs::path stl = dir.path / "t" / "wall.stl", man = dir.path / "t" / "wall.cea-geometry.json";
    const auto original = read_all(stl);
    // change one vertex: the manifest's content hash no longer matches
    auto tampered = original;
    tampered[84 + 12 + 3] ^= std::byte{0x40};
    { std::ofstream f(stl, std::ios::binary | std::ios::trunc); f.write(reinterpret_cast<const char*>(tampered.data()), static_cast<std::streamsize>(tampered.size())); }
    EXPECT_EQ(lib.load("t", "wall").error.code, "geometry.hash_mismatch");
    { std::ofstream f(stl, std::ios::binary | std::ios::trunc); f.write(reinterpret_cast<const char*>(original.data()), static_cast<std::streamsize>(original.size())); }
    EXPECT_TRUE(lib.load("t", "wall").ok());
    // truncated STL
    { std::ofstream f(stl, std::ios::binary | std::ios::trunc); f.write(reinterpret_cast<const char*>(original.data()), static_cast<std::streamsize>(original.size() - 9)); }
    EXPECT_EQ(lib.load("t", "wall").error.code, "stl.truncated");
    // missing STL
    fs::remove(stl);
    EXPECT_EQ(lib.load("t", "wall").error.code, "geometry.not_found");
    // corrupt manifest
    write_all(man, "{not json");
    EXPECT_EQ(lib.load("t", "wall").error.code, "manifest.invalid");
    EXPECT_TRUE(lib.list("t").empty());                                  // invalid manifests are skipped from listings
    // a limit tighter than the file
    ASSERT_TRUE(import_wall(lib, "t", "wall2").ok());
    MeshLimits tight;
    tight.max_triangles = 5;
    GeometryLibrary strict(dir.path, tight);
    EXPECT_EQ(strict.load("t", "wall2").error.code, "mesh.too_many_triangles");
    EXPECT_EQ(import_wall(strict, "t", "w3").code, "mesh.too_many_triangles");
    EXPECT_FALSE(fs::exists(dir.path / "t" / "w3.stl"));                 // nothing is written for a refused import
    EXPECT_FALSE(fs::exists(dir.path / "t" / "w3.cea-geometry.json"));
    // invalid content is refused at import
    EXPECT_EQ(lib.import_stl("t", "junk", bytes_of("garbage"), Unit::metre, SourceFrame::z_up, "external-stl", "", "", "", false).code, "stl.format");
    EXPECT_EQ(lib.import_stl("t", "doc", binary_stl(box_soup(0, 0, 0, 1, 1, 1)), Unit::metre, SourceFrame::z_up, "ogen-cad-document", "", "", "", false).code, "manifest.invalid");
}

}  // namespace blackbox::geometry
