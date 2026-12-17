// Imported geometry inside the robotics application: LiDAR and vehicles against triangle meshes, the TriangleMesh telemetry schema,
// bounded republishing, and the CloudCaisson policy / audit path (GeometryService, gateway frames). No sleeping anywhere.

#include "../geometry/geometry_test_support.hpp"
#include "robotics_test_support.hpp"

#include "blackbox/robotics/geometry_service.hpp"

#include <numbers>

namespace blackbox::robotics {
using namespace testing;
namespace gt = geometry::testing;

namespace {

std::int64_t at(int i, std::int64_t step = 100'000'000) { return kNowNs + i * step; }

std::vector<float> points_of(const Message& m) {
    const auto count = static_cast<std::size_t>(std::get<std::int64_t>(m.fields.at("point_count")));
    std::vector<float> f(count * 4);
    if (count != 0) std::memcpy(f.data(), m.blob->data(), m.blob->size());
    return f;
}

SampleContext ctx(const Environment& env, const VehicleState& v, double t = 0, std::uint64_t seed = 1) {
    SampleContext c;
    c.now_ns = kNowNs;
    c.sim_t = t;
    c.elapsed_s = t;
    c.env = &env;
    c.vehicle = &v;
    c.seed = seed;
    return c;
}

LidarModel narrow() {
    LidarModel l;
    EXPECT_FALSE(adapters::has_errors(l.configure({{"rings", "1"}, {"v_min_deg", "0"}, {"v_max_deg", "0"}, {"h_fov_deg", "20"}, {"h_res_deg", "1"}, {"range_noise_m", "0"}, {"intensity_noise", "0"}})));
    return l;
}

Shape analytic_box(double x0, double y0, double z0, double x1, double y1, double z1, float r) {
    Shape s;
    s.kind = ShapeKind::box;
    s.lo = {x0, y0, z0};
    s.hi = {x1, y1, z1};
    s.reflectivity = r;
    return s;
}

Message poll_one(SimulatedDevice& d, std::int64_t ts, const char* topic) {
    std::vector<Message> out;
    EXPECT_FALSE(d.poll(ts, out));
    for (Message& m : out)
        if (m.topic == topic) return std::move(m);
    return {};
}

std::vector<Message> run(SimulatedDevice& d, int steps, std::int64_t step_ns = 100'000'000, int first = 0) {
    std::vector<Message> out;
    for (int i = 0; i < steps; ++i) EXPECT_FALSE(d.poll(at(first + i, step_ns), out));
    return out;
}

ResolvedGeometry give(std::shared_ptr<const geometry::TriangleMesh> mesh, const std::string& name) {
    ResolvedGeometry g;
    g.mesh = std::move(mesh);
    g.name = name;
    return g;
}

std::shared_ptr<SimulatedDevice> make(DeviceType type, std::map<std::string, std::string> cfg, GeometryResolver resolver = {}, const std::string& id = "dev-1", bool connect = true, CreateResult* result = nullptr) {
    VirtualDeviceSpec spec{id, "farm-a", type, std::move(cfg), std::move(resolver)};
    CreateResult r = create_virtual_device(spec);
    if (result) *result = r;
    if (r.device && connect) EXPECT_FALSE(r.device->connect());
    return r.device;
}

}  // namespace

// --- sensing and vehicles against meshes ------------------------------------------------------------------------------------
TEST(GeometryEnvironment, LidarOnAMeshWallEqualsLidarOnTheSameAnalyticBox) {
    const VehicleState v;
    Environment box = Environment::preset("empty").value(), mesh = Environment::preset("empty").value();
    box.add(analytic_box(10, -2, 0, 10.5, 2, 3, 0.5f));
    ASSERT_TRUE(mesh.add_mesh(gt::box_mesh(10, -2, 0, 10.5, 2, 3), {}, "wall", 0.5f));
    const LidarModel l = narrow();
    const auto a = points_of(l.sample(ctx(box, v), SampleMode::normal)), b = points_of(l.sample(ctx(mesh, v), SampleMode::normal));
    ASSERT_EQ(a.size(), 20u * 4);
    ASSERT_EQ(b.size(), a.size());
    for (std::size_t i = 0; i < a.size(); ++i) EXPECT_NEAR(a[i], b[i], 1e-4) << i;     // positions and intensity agree
    EXPECT_NEAR(b[0], 10.0, 1e-4);                                                    // the wall's west face
    EXPECT_FLOAT_EQ(b[3], 0.5f);                                                      // the mesh's reflectivity becomes intensity
    // a full default scan over several boxes: same returns whichever representation they are in
    Environment boxes = Environment::preset("empty").value(), meshes = Environment::preset("empty").value();
    const double dims[3][6] = {{10, -2, 0, 12, 2, 3}, {-8, 4, 0, -5, 9, 2}, {3, -12, 0, 6, -9, 4}};
    for (const auto& d : dims) {
        boxes.add(analytic_box(d[0], d[1], d[2], d[3], d[4], d[5], 0.4f));
        ASSERT_TRUE(meshes.add_mesh(gt::box_mesh(d[0], d[1], d[2], d[3], d[4], d[5]), {}, "b", 0.4f));
    }
    LidarModel full;
    ASSERT_FALSE(adapters::has_errors(full.configure({{"range_noise_m", "0"}, {"intensity_noise", "0"}})));
    const auto fa = points_of(full.sample(ctx(boxes, v), SampleMode::normal)), fb = points_of(full.sample(ctx(meshes, v), SampleMode::normal));
    ASSERT_GT(fa.size(), 400u * 4);
    ASSERT_EQ(fa.size(), fb.size());
    for (std::size_t i = 0; i < fa.size(); ++i) ASSERT_NEAR(fa[i], fb[i], 2e-3) << i;
}

TEST(GeometryEnvironment, MeshesCoexistWithAnalyticShapesAndTheNearestSurfaceWins) {
    Environment e = Environment::preset("empty").value();
    e.add(analytic_box(20, -1, 0, 21, 1, 2, 0.3f));
    ASSERT_TRUE(e.add_mesh(gt::box_mesh(10, -1, 0, 11, 1, 2), {}, "near", 0.7f));
    auto hit = e.raycast({0, 0, 1}, {1, 0, 0}, 100, 0);
    ASSERT_TRUE(hit.has_value());
    EXPECT_NEAR(hit->range, 10.0, 1e-9);
    EXPECT_FLOAT_EQ(hit->reflectivity, 0.7f);
    EXPECT_EQ(hit->object, 1);                                       // the mesh is shape index 1
    hit = e.raycast({0, 0, 1}, {-1, 0, 0}, 100, 0);
    EXPECT_FALSE(hit.has_value());
    // the existing presets are untouched by the new shape kind
    const Environment street = Environment::street();
    const auto lead = street.raycast({0, 1.7, 0.8}, {1, 0, 0}, 100, 0);
    ASSERT_TRUE(lead.has_value());
    EXPECT_NEAR(lead->range, 22.0, 1e-9);
    EXPECT_FALSE(e.add_mesh(nullptr, {}, "x", 0.5f));                 // a null mesh is refused, not stored
    EXPECT_FALSE(e.add_mesh(gt::box_mesh(0, 0, 0, 1, 1, 1), {}, "x", 1.5f));
    EXPECT_EQ(e.shapes().size(), 2u);
}

TEST(GeometryEnvironment, AMovingMeshFollowsItsClosedFormMotionAndTranslation) {
    Environment e = Environment::preset("empty").value();
    Motion m;
    m.kind = Motion::Kind::sine;
    m.axis = {1, 0, 0};
    m.amplitude = 2.0;
    m.omega = 1.0;
    ASSERT_TRUE(e.add_mesh(gt::box_mesh(0, -1, 0, 1, 1, 2), {10, 0, 0}, "mover", 0.5f, m));   // rest position x in [10, 11]
    const auto range = [&](double t) { return e.raycast({0, 0, 1}, {1, 0, 0}, 100, t)->range; };
    EXPECT_NEAR(range(0.0), 10.0, 1e-9);
    EXPECT_NEAR(range(std::numbers::pi / 2), 12.0, 1e-9);
    EXPECT_NEAR(range(3 * std::numbers::pi / 2), 8.0, 1e-9);
    EXPECT_EQ(range(1.234), range(1.234));                                                      // a pure function of time
    EXPECT_FALSE(e.blocked(9.0, 0, 0.6, 0.0));                                                  // wall is 1.0 m away at t = 0
    EXPECT_TRUE(e.blocked(9.6, 0, 0.6, 0.0));
    EXPECT_FALSE(e.blocked(9.6, 0, 0.6, std::numbers::pi / 2));                                 // it has moved 2 m away
}

TEST(GeometryEnvironment, ARoverIsBlockedByAnImportedMeshWallAndStopsBeforeIt) {
    SimOptions o;
    o.id = "rover-m";
    o.tenant = "farm-a";
    o.type = DeviceType::rover;
    o.environment = "empty";
    o.environment_mesh = gt::box_mesh(10, -2, 0, 10.5, 2, 3);
    o.mesh_name = "wall";
    o.lidar_rings = 4;
    o.lidar_points = 90;
    SimulatedDevice d(o);
    ASSERT_FALSE(d.connect());
    std::vector<Message> sink;
    ASSERT_FALSE(d.poll(at(0), sink));
    ASSERT_TRUE(d.execute({"drive", {{"speed", "3"}, {"yaw_rate", "0"}}}).ok);
    for (int i = 1; i <= 120 && d.stats().vehicle.mode != "blocked"; ++i) ASSERT_FALSE(d.poll(at(i), sink));
    const VehicleState v = d.stats().vehicle;
    EXPECT_EQ(v.mode, "blocked");
    EXPECT_GT(v.collisions, 0u);
    EXPECT_LT(v.x, 10.0 - 0.6 + 1e-6);                          // never enters the wall (radius 0.6)
    EXPECT_GT(v.x, 8.0);                                        // and got close to it
    EXPECT_EQ(d.health(at(121)).level, HealthLevel::warning);
    EXPECT_EQ(d.health(at(121)).message, "blocked by obstacle");
    // a rover starting inside the wall is refused at creation, explicitly
    CreateResult r;
    (void)make(DeviceType::rover, {{"environment", "empty"}, {"environment.mesh", "wall"}, {"rover.start_x", "10.2"}}, [](const std::string&) { return give(gt::box_mesh(10, -2, 0, 10.5, 2, 3), "wall"); }, "r", true, &r);
    EXPECT_FALSE(r.ok());
    ASSERT_FALSE(r.issues.empty());
    EXPECT_EQ(r.issues.front().code, "config.incompatible");
    // a low kerb is driven over, a high one is not (clearance 0.3 m)
    SimOptions k = o;
    k.environment_mesh = gt::box_mesh(10, -2, 0, 10.5, 2, 0.2);
    SimulatedDevice over(k);
    ASSERT_FALSE(over.connect());
    ASSERT_FALSE(over.poll(at(0), sink));
    ASSERT_TRUE(over.execute({"drive", {{"speed", "3"}}}).ok);
    for (int i = 1; i <= 120; ++i) ASSERT_FALSE(over.poll(at(i), sink));
    EXPECT_NE(over.stats().vehicle.mode, "blocked");
    EXPECT_GT(over.stats().vehicle.x, 12.0);
}

TEST(GeometryEnvironment, LidarOfAMovingRoverTracksANearbyMeshWall) {
    SimOptions o;
    o.id = "rover-m";
    o.tenant = "farm-a";
    o.type = DeviceType::rover;
    o.environment = "empty";
    o.environment_mesh = gt::box_mesh(10, -20, 0, 10.5, 20, 3);
    o.mesh_name = "wall";
    SimulatedDevice d(o);
    ASSERT_FALSE(d.apply_config({{"lidar.h_fov_deg", "10"}, {"lidar.h_res_deg", "10"}, {"lidar.rings", "1"}, {"lidar.v_min_deg", "0"}, {"lidar.v_max_deg", "0"}, {"lidar.range_noise_m", "0"}}).size());
    ASSERT_FALSE(d.connect());
    std::vector<Message> out;
    ASSERT_FALSE(d.poll(at(0), out));
    const auto before = points_of(*std::find_if(out.begin(), out.end(), [](const Message& m) { return m.topic == "/rover-m/lidar"; }));
    ASSERT_EQ(before.size(), 4u);
    EXPECT_NEAR(before[0], 10.0, 1e-4);
    ASSERT_TRUE(d.execute({"drive", {{"speed", "2"}}}).ok);
    out.clear();
    for (int i = 1; i <= 20; ++i) ASSERT_FALSE(d.poll(at(i), out));
    const Message last = *std::find_if(out.rbegin(), out.rend(), [](const Message& m) { return m.topic == "/rover-m/lidar"; });
    const double x = d.stats().vehicle.x;
    EXPECT_GT(x, 2.0);
    EXPECT_NEAR(points_of(last)[0], 10.0 - x, 1e-3);            // the wall is (10 - x) ahead of the moved sensor
}

// --- isolation: a mesh must not change anything it does not touch -------------------------------------------------------------
TEST(GeometryEnvironment, AMeshNeverChangesNeighbouringSensorSamples) {
    const auto wall = gt::box_mesh(10, -2, 0, 10.5, 2, 3);
    const GeometryResolver r = [&](const std::string&) { return give(wall, "wall"); };
    const auto plain = make(DeviceType::quadcopter, {{"seed", "31"}, {"gps.noise_m", "1.5"}});
    const auto meshy = make(DeviceType::quadcopter, {{"seed", "31"}, {"gps.noise_m", "1.5"}, {"environment.mesh", "wall"}}, r);
    ASSERT_NE(plain, nullptr);
    ASSERT_NE(meshy, nullptr);
    const auto a = run(*plain, 30), b = run(*meshy, 30);
    int compared = 0;
    for (const char* topic : {"/dev-1/gps", "/dev-1/imu"}) {
        std::vector<const Message*> ma, mb;
        for (const Message& m : a) if (m.topic == topic) ma.push_back(&m);
        for (const Message& m : b) if (m.topic == topic) mb.push_back(&m);
        ASSERT_EQ(ma.size(), 30u);
        ASSERT_EQ(mb.size(), 30u);
        for (std::size_t i = 0; i < ma.size(); ++i) {
            EXPECT_EQ(encode(*ma[i]), encode(*mb[i])) << topic << " " << i;
            ++compared;
        }
    }
    EXPECT_EQ(compared, 60);
    // a LiDAR whose mesh is out of range returns byte-identical scans (same seed, same timestamps) to one with no mesh at all
    const GeometryResolver far_mesh = [&](const std::string&) { return give(gt::box_mesh(5000, -2, 0, 5000.5, 2, 3), "far"); };
    const auto lone = make(DeviceType::rover, {{"seed", "8"}, {"environment", "open_field"}});
    const auto withfar = make(DeviceType::rover, {{"seed", "8"}, {"environment", "open_field"}, {"environment.mesh", "far"}}, far_mesh);
    const Message sa = poll_one(*lone, at(0), "/dev-1/lidar"), sb = poll_one(*withfar, at(0), "/dev-1/lidar");
    ASSERT_FALSE(sa.topic.empty());
    EXPECT_EQ(encode(sa), encode(sb));
}

// --- the TriangleMesh message ---------------------------------------------------------------------------------------------------
TEST(GeometryTelemetry, TriangleMeshMessagesValidateRoundTripAndRefuseTampering) {
    const auto mesh = gt::box_mesh(2, -1, 0, 4, 1, 2);
    Message m = make_triangle_mesh("dev-1", "/dev-1/environment", kNowNs, *mesh, "wall");
    EXPECT_FALSE(adapters::has_errors(validate(m)));
    EXPECT_EQ(m.schema, "TriangleMesh");
    EXPECT_EQ(m.frame_id, "cea-enu");
    EXPECT_EQ(schema_for(SensorKind::geometry), "TriangleMesh");
    EXPECT_EQ(to_string(SensorKind::geometry), "geometry");
    const auto wire = decode_message(encode(m));                       // the existing binary format carries it unchanged
    ASSERT_TRUE(wire.has_value());
    const geometry::MeshResult back = decode_triangle_mesh(*wire);
    ASSERT_TRUE(back.ok()) << back.error.message;
    EXPECT_EQ(back.mesh->content_hash(), mesh->content_hash());
    EXPECT_EQ(back.mesh->triangle_count(), 12u);

    const auto broken = [&](auto&& mutate) {
        Message c = m;
        mutate(c);
        return adapters::has_errors(validate(c));
    };
    EXPECT_TRUE(broken([](Message& c) { c.frame_id = "wgs84"; }));
    EXPECT_TRUE(broken([](Message& c) { c.fields["vertex_count"] = std::int64_t{9}; }));
    EXPECT_TRUE(broken([](Message& c) { c.fields["triangle_count"] = std::int64_t{0}; }));
    EXPECT_TRUE(broken([](Message& c) { c.fields["triangle_count"] = std::int64_t{1'000'000'000}; }));
    EXPECT_TRUE(broken([](Message& c) { c.fields.erase("content_hash"); }));
    EXPECT_TRUE(broken([](Message& c) { c.fields["content_hash"] = std::string("short"); }));
    EXPECT_TRUE(broken([](Message& c) { c.blob = nullptr; }));
    EXPECT_TRUE(broken([](Message& c) {
        auto b = std::make_shared<std::vector<std::byte>>(*c.blob);
        b->pop_back();
        c.blob = b;
    }));
    EXPECT_TRUE(broken([](Message& c) {                                  // an index past the vertex count
        auto b = std::make_shared<std::vector<std::byte>>(*c.blob);
        const std::uint32_t bad = 9999;
        std::memcpy(b->data() + 8 * 12, &bad, 4);
        c.blob = b;
    }));
    // a message whose hash does not match its geometry is rejected by the decoder even though it is structurally valid
    Message liar = m;
    liar.fields["content_hash"] = std::string(64, 'f');
    EXPECT_FALSE(adapters::has_errors(validate(liar)));
    EXPECT_EQ(decode_triangle_mesh(liar).error.code, "mesh.hash_mismatch");
    Message other = make_point_cloud_xyzi("d", "/d/x", "f", kNowNs, std::vector<float>{});
    EXPECT_FALSE(decode_triangle_mesh(other).ok());
}

TEST(GeometryTelemetry, TheMeshIsPublishedBoundedlyAndAgainAfterRestartAndReconnect) {
    Env e;
    const auto mesh = gt::box_mesh(10, -2, 0, 10.5, 2, 3);
    CreateResult cr;
    auto d = make(DeviceType::rover, {{"environment", "empty"}, {"environment.mesh", "wall"}, {"lidar.rings", "1"}, {"lidar.h_res_deg", "90"}},
                  [&](const std::string&) { return give(mesh, "wall"); }, "rover-1", false, &cr);
    ASSERT_NE(d, nullptr) << (cr.issues.empty() ? "" : adapters::to_string(cr.issues.front()));
    const DeviceDefinition def = d->describe();
    ASSERT_EQ(def.capabilities.size(), 3u);                              // lidar, status, environment
    EXPECT_EQ(def.capabilities[2].kind, SensorKind::geometry);
    EXPECT_EQ(def.capabilities[2].name, "environment");
    EXPECT_EQ(def.capabilities[2].frame_id, "cea-enu");
    EXPECT_EQ(def.metadata.at("sim.mesh"), "wall");
    EXPECT_EQ(def.metadata.at("sim.mesh_hash"), mesh->content_hash());
    EXPECT_EQ(def.config.at("environment.mesh"), "wall");
    ASSERT_FALSE(e.manager->attach(e.op, d));
    auto sub = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/rover-1/environment", {64, OverflowPolicy::reject}));
    // 25 s of 100 ms polls: the mesh goes out at the first poll and then every 10 s (0.1 Hz), nothing more
    std::size_t published = 0, rejected = 0;
    for (int i = 0; i < 250; ++i) {
        const PumpStats st = e.manager->pump(e.op, at(i));
        rejected += st.rejected;
    }
    const auto msgs = sub->poll();
    published = msgs.size();
    EXPECT_EQ(rejected, 0u);                                             // the bus accepted every one: the schema is registered and valid
    ASSERT_EQ(published, 3u);
    EXPECT_EQ(msgs[1].timestamp_ns - msgs[0].timestamp_ns, 10'000'000'000);
    for (const Message& m : msgs) {
        EXPECT_EQ(m.metadata.at("source"), "simulated");
        EXPECT_EQ(std::get<std::string>(m.fields.at("content_hash")), mesh->content_hash());
    }
    EXPECT_EQ(d->stats().geometry_published, 3u);
    // a restart and a reconnect each publish it again at the next poll (a replay or a new subscriber is never left without it)
    ASSERT_FALSE(e.manager->restart(e.op, "rover-1"));
    (void)e.manager->pump(e.op, at(251));
    EXPECT_EQ(sub->poll().size(), 1u);
    ASSERT_TRUE(std::get<CommandResult>(e.manager->command(e.op, "rover-1", {"drop_link", {}})).ok);
    (void)e.manager->pump(e.op, at(252));
    ASSERT_FALSE(e.manager->reconnect(e.op, "rover-1"));
    (void)e.manager->pump(e.op, at(253));
    EXPECT_EQ(sub->poll().size(), 1u);
    // the status channel reports it
    std::vector<Message> sink;
    ASSERT_FALSE(d->poll(at(270), sink));
    for (const Message& m : sink)
        if (m.topic == "/rover-1/status") EXPECT_EQ(m.metadata.at("environment_mesh"), "wall:" + mesh->content_hash());
}

TEST(GeometryTelemetry, ATooLargeMeshStillServesSensingButIsNeverPublished) {
    const auto soup = gt::random_soup(kMaxPublishedTriangles + 1, 21);
    geometry::MeshLimits lim;
    lim.reject_degenerate = false;
    const auto big = gt::mesh_of(soup, lim);
    ASSERT_EQ(big->triangle_count(), kMaxPublishedTriangles + 1);
    auto d = make(DeviceType::rover, {{"environment", "empty"}, {"environment.mesh", "big"}, {"rover.start_x", "35"}, {"lidar.rings", "1"}, {"lidar.h_res_deg", "90"}}, [&](const std::string&) { return give(big, "big"); });
    ASSERT_NE(d, nullptr);
    for (const Capability& c : d->describe().capabilities) EXPECT_NE(c.kind, SensorKind::geometry);
    const auto out = run(*d, 120);
    for (const Message& m : out) EXPECT_NE(m.schema, "TriangleMesh");
    EXPECT_EQ(d->stats().geometry_published, 0u);
    ASSERT_EQ(d->environment().shapes().back().kind, ShapeKind::mesh);                           // the environment holds it, so it is queryable
    EXPECT_EQ(d->environment().shapes().back().mesh->triangle_count(), kMaxPublishedTriangles + 1);
}

// --- device creation with geometry -----------------------------------------------------------------------------------------------
TEST(GeometryDevice, FactoryResolvesRefusesAndRecordsTheMeshKeys) {
    const auto wall = gt::box_mesh(10, -2, 0, 10.5, 2, 3);
    const GeometryResolver ok = [&](const std::string& name) { return give(wall, name); };
    CreateResult r;
    auto d = make(DeviceType::rover, {{"environment", "empty"}, {"environment.mesh", "wall"}, {"environment.mesh_offset", "1,2,0"}, {"environment.mesh_reflectivity", "0.25"}}, ok, "r", true, &r);
    ASSERT_TRUE(r.ok()) << (r.issues.empty() ? "" : adapters::to_string(r.issues.front()));
    const auto cfg = d->describe().config;
    EXPECT_EQ(cfg.at("environment.mesh_offset"), "1,2,0");
    EXPECT_EQ(cfg.at("environment.mesh_reflectivity"), "0.25");
    // creation-only: refused at runtime, nothing applied
    for (const char* key : {"environment.mesh", "environment.mesh_offset", "environment.mesh_reflectivity"}) {
        const auto issues = d->apply_config({{key, "1"}});
        ASSERT_TRUE(adapters::has_errors(issues)) << key;
        EXPECT_EQ(issues.front().code, "config.immutable") << key;
    }
    struct Case {
        std::map<std::string, std::string> cfg;
        GeometryResolver resolver;
        const char* code;
    };
    const GeometryResolver fail = [](const std::string&) { ResolvedGeometry g; g.error_code = "geometry.not_found"; g.error = "no geometry named 'x'"; return g; };
    const std::vector<Case> cases = {
        {{{"environment.mesh", "wall"}}, {}, "config.geometry"},                                              // no geometry service on this server
        {{{"environment.mesh", "x"}}, fail, "geometry.not_found"},                                            // the service's code is preserved
        {{{"environment.mesh", "wall"}, {"environment.mesh_offset", "1,2"}}, ok, "config.value"},
        {{{"environment.mesh", "wall"}, {"environment.mesh_offset", "1,2,nan"}}, ok, "config.value"},
        {{{"environment.mesh", "wall"}, {"environment.mesh_offset", "99999,0,0"}}, ok, "config.value"},
        {{{"environment.mesh", "wall"}, {"environment.mesh_reflectivity", "2"}}, ok, "config.value"},
        {{{"environment.mesh_offset", "1,2,3"}}, ok, "config.incompatible"},                                  // offset without a mesh
        {{{"environment.mesh_reflectivity", "0.5"}}, ok, "config.incompatible"},
    };
    for (const Case& c : cases) {
        CreateResult cr;
        (void)make(DeviceType::rover, c.cfg, c.resolver, "x", false, &cr);
        EXPECT_FALSE(cr.ok()) << c.code;
        EXPECT_EQ(cr.device, nullptr);
        ASSERT_FALSE(cr.issues.empty());
        EXPECT_EQ(cr.issues.front().code, c.code) << adapters::to_string(cr.issues.front());
    }
    // a device that has no mesh describes none
    const auto none = make(DeviceType::rover, {});
    EXPECT_FALSE(none->describe().config.contains("environment.mesh"));
    EXPECT_FALSE(none->describe().metadata.contains("sim.mesh"));
}

// --- CloudCaisson policy, audit and tenant isolation --------------------------------------------------------------------------------
namespace {

constexpr const char* kGeoPolicy = R"({
  "version": "geometry-test",
  "roles": {
    "operator": {"grants": [{"actions": ["device.*", "topic.*", "geometry.*"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/geometry/*"]}]},
    "viewer": {"grants": [{"actions": ["device.read", "topic.subscribe", "geometry.read"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/geometry/*"]}]},
    "blind": {"grants": [{"actions": ["device.read"], "resources": ["robotics/device/*"]}]}
  }
})";

struct GeoEnv {
    std::int64_t now_ms{kNowMs};
    std::shared_ptr<const policy::PolicySet> policy_set;
    policy::AuditLog audit_log;
    std::unique_ptr<policy::PolicyEngine> engine;
    std::unique_ptr<ledger::AuditLedger> ledger;
    std::unique_ptr<AccessControl> access;
    std::unique_ptr<DeviceRegistry> registry;
    std::unique_ptr<TopicBus> bus;
    std::unique_ptr<DeviceManager> manager;
    gt::TempDir dir;
    std::unique_ptr<geometry::GeometryLibrary> library;
    std::unique_ptr<GeometryService> service;
    policy::Principal op = who("svc:operator", "farm-a", "operator");
    policy::Principal viewer = who("user:viewer", "farm-a", "viewer");
    policy::Principal blind = who("user:blind", "farm-a", "blind");
    policy::Principal stranger = who("svc:other", "farm-b", "operator");

    GeoEnv() {
        auto parsed = policy::PolicySet::parse_json(kGeoPolicy);
        EXPECT_TRUE(std::holds_alternative<std::shared_ptr<const policy::PolicySet>>(parsed));
        policy_set = std::get<std::shared_ptr<const policy::PolicySet>>(parsed);
        engine = std::make_unique<policy::PolicyEngine>(policy_set, &audit_log);
        hitl::ed25519::Seed seed{};
        seed.fill(std::byte{5});
        EXPECT_FALSE(ledger::AuditLedger::open(nullptr, seed, {}, [this] { return now_ms; }, ledger));
        access = std::make_unique<AccessControl>(engine.get(), ledger.get(), [this] { return now_ms; });
        registry = std::make_unique<DeviceRegistry>(*access);
        bus = std::make_unique<TopicBus>(*access, *registry, [this] { return now_ms * 1'000'000; });
        manager = std::make_unique<DeviceManager>(*access, *registry, *bus);
        library = std::make_unique<geometry::GeometryLibrary>(dir.path);
        service = std::make_unique<GeometryService>(*access, *library);
    }
    void put(const std::string& tenant, const std::string& name) {
        const auto e = library->import_stl(tenant, name, gt::binary_stl(gt::box_soup(10, -2, 0, 10.5, 2, 3)), geometry::Unit::metre, geometry::SourceFrame::z_up, "external-stl", "", "", "", false);
        ASSERT_TRUE(e.ok()) << e.message;
    }
    bool audited(const std::string& actor, const std::string& action, const std::string& outcome_prefix) {
        for (const auto& en : ledger->entries(0, 10000))
            if (en.actor == actor && en.action == action && en.outcome.rfind(outcome_prefix, 0) == 0) return true;
        return false;
    }
};

}  // namespace

TEST(GeometryService, LoadsGoThroughPolicyAndAuditAndNeverCrossTenants) {
    GeoEnv e;
    e.put("farm-a", "wall");
    const ResolvedGeometry ok = e.service->load(e.op, "wall");
    ASSERT_NE(ok.mesh, nullptr) << ok.error;
    EXPECT_TRUE(e.audited("svc:operator", "geometry.load", "ok:"));
    EXPECT_EQ(e.access->audit_failures(), 0u);
    // a role without geometry.load: denied by the existing policy engine and audited as such, nothing loaded
    const ResolvedGeometry denied = e.service->load(e.viewer, "wall");
    EXPECT_EQ(denied.mesh, nullptr);
    EXPECT_EQ(denied.error_code, "geometry.denied");
    EXPECT_TRUE(e.audited("user:viewer", "geometry.load", "denied"));
    // another tenant cannot see it: the tenant comes from the authenticated principal, not the request
    const ResolvedGeometry cross = e.service->load(e.stranger, "wall");
    EXPECT_EQ(cross.mesh, nullptr);
    EXPECT_EQ(cross.error_code, "geometry.not_found");
    EXPECT_TRUE(e.audited("svc:other", "geometry.load", "failed:geometry.not_found"));
    // names that are not bare identifiers never reach the file system, and the attempt is audited
    for (const char* name : {"../wall", "..\\wall", "a/b", "C:\\x", "", ".", "wall.stl"}) {
        const ResolvedGeometry r = e.service->load(e.op, name);
        EXPECT_EQ(r.mesh, nullptr) << name;
        EXPECT_EQ(r.error_code, "geometry.name") << name;
    }
    EXPECT_TRUE(e.audited("svc:operator", "geometry.load", "failed:geometry.name"));
    EXPECT_EQ(e.service->load(e.op, "missing").error_code, "geometry.not_found");
    // listing: a viewer may list its own tenant's geometry; a role without geometry.read, and another tenant, see nothing
    EXPECT_EQ(e.service->list(e.viewer).size(), 1u);
    EXPECT_TRUE(e.service->list(e.blind).empty());
    EXPECT_TRUE(e.service->list(e.stranger).empty());
    EXPECT_TRUE(e.audited("user:blind", "geometry.read", "denied"));
    const std::string json = e.service->list_json(e.viewer);
    EXPECT_NE(json.find("\"name\":\"wall\""), std::string::npos);
    EXPECT_NE(json.find("\"unit\":\"m\""), std::string::npos);
    EXPECT_NE(json.find("\"ogen\":{\"state\":\"not-configured\""), std::string::npos);   // OGEN is optional; absence is reported, not hidden
    EXPECT_EQ(e.service->list_json(e.stranger).find("wall"), std::string::npos);
    e.service->set_ogen_status([] { return std::string("{\"state\":\"available\"}"); });
    EXPECT_NE(e.service->list_json(e.op).find("\"state\":\"available\""), std::string::npos);
}

TEST(GeometryService, DevicesCreatedThroughTheGatewayUseGovernedGeometryOnly) {
    GeoEnv e;
    e.put("farm-a", "wall");
    e.put("farm-b", "secret");
    gateway::Session op(1, e.op, *e.bus, e.registry.get(), e.manager.get(), nullptr, e.service.get());
    gateway::Session viewer(2, e.viewer, *e.bus, e.registry.get(), e.manager.get(), nullptr, e.service.get());
    gateway::Session bare(3, e.op, *e.bus, e.registry.get(), e.manager.get());   // a server without a geometry service
    std::uint64_t rid = 0;
    using FT = gateway::FrameType;
    const auto send = [&](gateway::Session& s, FT t, std::string topic, std::string text = {}, const std::string& body = {}) {
        gateway::Frame f;
        f.type = t;
        f.request_id = ++rid;
        f.topic = std::move(topic);
        f.text = std::move(text);
        f.body = gt::bytes_of(body);
        return s.handle(f);
    };
    const auto list = send(viewer, FT::list_geometry, "");
    ASSERT_EQ(list.type, FT::geometry) << list.text;
    EXPECT_NE(list.text.find("\"wall\""), std::string::npos);
    EXPECT_EQ(list.text.find("secret"), std::string::npos);                       // the other tenant's geometry is invisible
    EXPECT_EQ(send(bare, FT::list_geometry, "").type, FT::error);
    // create with a governed mesh: it is loaded, the LiDAR sees the wall, and the device is described with the mesh
    const auto made = send(op, FT::create_device, "rover-w", "rover", "environment=empty\nenvironment.mesh=wall\nlidar.rings=1\nlidar.h_res_deg=90\n");
    ASSERT_EQ(made.type, FT::ack) << made.text;
    EXPECT_EQ(e.registry->peek("rover-w")->definition.metadata.at("sim.mesh"), "wall");
    (void)e.manager->pump(e.op, at(0));
    // refusals: each leaves nothing behind and says why
    for (const char* body : {"environment.mesh=secret\n", "environment.mesh=../wall\n", "environment.mesh=a/b\n", "environment.mesh=C:\\\\x\n", "environment.mesh=missing\n"}) {
        const auto r = send(op, FT::create_device, "rover-x", "rover", body);
        EXPECT_EQ(r.type, FT::error) << body;
        EXPECT_NE(r.text.find("environment.mesh"), std::string::npos) << r.text;
        EXPECT_FALSE(e.registry->peek("rover-x").has_value()) << body;
    }
    EXPECT_EQ(send(viewer, FT::create_device, "rover-v", "rover", "environment.mesh=wall\n").type, FT::error);   // viewers cannot create
    const auto no_service = send(bare, FT::create_device, "rover-y", "rover", "environment.mesh=wall\n");
    EXPECT_EQ(no_service.type, FT::error);
    EXPECT_NE(no_service.text.find("not available"), std::string::npos);
    EXPECT_TRUE(e.audited("svc:operator", "geometry.load", "ok:"));
    EXPECT_TRUE(e.audited("svc:operator", "geometry.load", "failed:geometry.name"));
    EXPECT_TRUE(e.audited("svc:operator", "geometry.load", "failed:geometry.not_found"));
}

}  // namespace blackbox::robotics
