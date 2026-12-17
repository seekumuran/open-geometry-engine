// Virtual environment, vehicle and sensor-model tests. Everything is a pure function of (config, seed, timestamp), so no
// assertion depends on wall-clock time, sleeping or thread scheduling.

#include "robotics_test_support.hpp"

#include <cstring>
#include <numbers>

namespace blackbox::robotics {
using namespace testing;

namespace {

constexpr double kDeg = std::numbers::pi / 180.0;

double D(const Message& m, const char* k) { return std::get<double>(m.fields.at(k)); }
std::int64_t I(const Message& m, const char* k) { return std::get<std::int64_t>(m.fields.at(k)); }

/// Sensors return unaddressed messages; the device adds identity. Validation needs it.
Message named(Message m) {
    m.device_id = "d";
    m.topic = "/d/x";
    return m;
}

std::vector<float> points_of(const Message& m) {
    const auto count = static_cast<std::size_t>(I(m, "point_count"));
    std::vector<float> f(count * 4);
    if (count != 0) std::memcpy(f.data(), m.blob->data(), m.blob->size());
    return f;
}

SampleContext ctx_for(const Environment& env, const VehicleState& v, std::int64_t now_ns = kNowNs, double t = 0, std::uint64_t seed = 1) {
    SampleContext c;
    c.now_ns = now_ns;
    c.sim_t = t;
    c.elapsed_s = t;
    c.env = &env;
    c.vehicle = &v;
    c.seed = seed;
    return c;
}

/// An empty world with one wall of known geometry in front of a sensor at height 1.8 m.
Environment wall_world() {
    Environment e = Environment::preset("empty").value();
    Shape wall;
    wall.kind = ShapeKind::box;
    wall.lo = {10, -5, 0};
    wall.hi = {12, 5, 5};
    wall.reflectivity = 0.5f;
    e.add(wall);
    return e;
}

LidarModel lidar(std::map<std::string, std::string> cfg) {
    LidarModel l;
    const auto issues = l.configure(cfg);
    EXPECT_FALSE(adapters::has_errors(issues)) << (issues.empty() ? "" : adapters::to_string(issues.front()));
    return l;
}

}  // namespace

// --- environment ---------------------------------------------------------------------------------------------------------
TEST(VirtualEnvironment, RaycastFindsGeometryAtTheExpectedRange) {
    const Environment e = wall_world();
    const auto front = e.raycast({0, 0, 1.8}, {1, 0, 0}, 100, 0);
    ASSERT_TRUE(front.has_value());
    EXPECT_NEAR(front->range, 10.0, 1e-9);
    EXPECT_EQ(front->object, 0);
    EXPECT_FLOAT_EQ(front->reflectivity, 0.5f);
    EXPECT_FALSE(e.raycast({0, 0, 1.8}, {1, 0, 0}, 9.9, 0).has_value());     // beyond max range
    EXPECT_FALSE(e.raycast({0, 0, 1.8}, {-1, 0, 0}, 100, 0).has_value());    // looking away
    EXPECT_FALSE(e.raycast({0, 0, 1.8}, {0, 0, 1}, 100, 0).has_value());     // sky
    const double s = std::sqrt(0.5);
    const auto ground = e.raycast({0, 0, 2}, {s, 0, -s}, 100, 0);            // 45 degrees down from 2 m
    ASSERT_TRUE(ground.has_value());
    EXPECT_NEAR(ground->range, 2.0 * std::numbers::sqrt2, 1e-9);
    EXPECT_EQ(ground->object, -1);
}

TEST(VirtualEnvironment, GroundBandsAndShapeKindsAreHit) {
    const Environment e = Environment::street();
    EXPECT_FLOAT_EQ(e.ground_reflectivity_at(1.0, 0.05), 0.85f);    // dashed centre line, on-dash
    EXPECT_FLOAT_EQ(e.ground_reflectivity_at(5.0, 0.05), 0.12f);    // gap in the dashes: asphalt
    EXPECT_FLOAT_EQ(e.ground_reflectivity_at(0.0, -3.25), 0.80f);   // mirrored edge line
    EXPECT_FLOAT_EQ(e.ground_reflectivity_at(0.0, 4.5), 0.30f);     // pavement
    EXPECT_FLOAT_EQ(e.ground_reflectivity_at(0.0, 50.0), 0.08f);    // grass
    bool box = false, cyl = false, sphere = false;
    for (const Shape& s : e.shapes()) {
        box |= s.kind == ShapeKind::box;
        cyl |= s.kind == ShapeKind::cylinder;
        sphere |= s.kind == ShapeKind::sphere;
    }
    EXPECT_TRUE(box && cyl && sphere);
    // a ray straight at the first pole (x = -30, y = 6.2) from a point on the same y at 1.8 m height hits its surface
    const auto pole = e.raycast({-40, 6.2, 1.8}, {1, 0, 0}, 100, 0);
    ASSERT_TRUE(pole.has_value());
    EXPECT_NEAR(pole->range, 9.88, 1e-6);
}

TEST(VirtualEnvironment, MovingObjectsAreAPureFunctionOfSimulationTime) {
    const Environment e = Environment::street();
    // the lead car oscillates 22 + 6 sin(0.2 t): look at it from y = 1.7 along +x at car height
    const auto range_at = [&](double t) { return e.raycast({0, 1.7, 0.8}, {1, 0, 0}, 100, t)->range; };
    EXPECT_NEAR(range_at(0.0), 22.0, 1e-9);
    EXPECT_NEAR(range_at(std::numbers::pi / 0.4), 28.0, 1e-9);   // sin = 1
    EXPECT_NEAR(range_at(3 * std::numbers::pi / 0.4), 16.0, 1e-9);
    EXPECT_EQ(range_at(12.34), range_at(12.34));                  // repeatable, order independent
    const double a = range_at(5.0), b = range_at(1.0);
    EXPECT_EQ(a, range_at(5.0));
    EXPECT_NE(a, b);
    Motion lin{Motion::Kind::linear, {1, 0, 0}, 2.0, 1.0, 0};     // triangle wave -2..+2 at 1 m/s
    EXPECT_NEAR(lin.offset(0).x, -2.0, 1e-12);
    EXPECT_NEAR(lin.offset(4).x, 2.0, 1e-12);
    EXPECT_NEAR(lin.offset(8).x, -2.0, 1e-12);
}

TEST(VirtualEnvironment, CollisionQueriesAndWorldBounds) {
    Environment e = wall_world();
    e.set_half_extent(50);
    EXPECT_FALSE(e.blocked(0, 0, 0.6, 0));
    EXPECT_TRUE(e.blocked(9.5, 0, 0.6, 0));        // footprint overlaps the wall face at x = 10
    EXPECT_FALSE(e.blocked(9.3, 0, 0.6, 0));
    EXPECT_TRUE(e.blocked(11, 0, 0.6, 0));         // inside
    EXPECT_TRUE(e.blocked(49.8, 0, 0.6, 0));       // leaves the world
    const Environment street = Environment::street();
    EXPECT_TRUE(street.blocked(-30, 6.2, 0.6, 0));   // a pole
    EXPECT_FALSE(street.blocked(-30, 0, 0.6, 0));
    EXPECT_TRUE(street.blocked(22, 1.7, 0.6, 0));    // the lead car at t = 0 ...
    EXPECT_FALSE(street.blocked(22, 1.7, 0.6, std::numbers::pi / 0.4 * 3));  // ... has moved away at another time
}

TEST(VirtualEnvironment, ObjectSpecIsValidatedAtomically) {
    Environment e = Environment::preset("empty").value();
    EXPECT_FALSE(adapters::has_errors(e.add_from_spec("box:1,1,0,2,2,1,0.5;cyl:5,5,0.5,2,0.4;sphere:0,0,5,1,0.2")));
    EXPECT_EQ(e.shapes().size(), 3u);
    for (const char* bad : {"box:1,1,0,0,2,1,0.5", "box:1,2,3", "cyl:0,0,-1,2,0.5", "sphere:0,0,0,1,1.5", "cone:1,2", "box", "box:a,b,c,d,e,f,g", "box:1,1,0,2,2,1,nan"}) {
        Environment copy = e;
        EXPECT_TRUE(adapters::has_errors(copy.add_from_spec(bad))) << bad;
        EXPECT_EQ(copy.shapes().size(), 3u) << bad;
    }
    Environment mixed = e;  // one good item next to a bad one: nothing is added
    EXPECT_TRUE(adapters::has_errors(mixed.add_from_spec("box:1,1,0,2,2,1,0.5;bogus:1")));
    EXPECT_EQ(mixed.shapes().size(), 3u);
    EXPECT_FALSE(Environment::preset("moon").has_value());
    for (const auto& n : Environment::preset_names()) EXPECT_TRUE(Environment::preset(n).has_value()) << n;
}

// --- vehicles ----------------------------------------------------------------------------------------------------------
TEST(VirtualVehicle, RoverAcceleratesTurnsAndStopsBeforeObstacles) {
    Environment e = Environment::preset("empty").value();
    ASSERT_FALSE(adapters::has_errors(e.add_from_spec("box:6,-2,0,7,2,2,0.5")));
    RoverVehicle r;
    EXPECT_FALSE(r.drive(std::nan(""), 0));
    ASSERT_TRUE(r.drive(1.0, 0.0));
    double t = 0;
    for (int i = 0; i < 20; ++i) { t += 0.1; r.advance(0.1, t, e); }   // 2 s: ramps to 1 m/s in 0.5 s
    EXPECT_NEAR(r.state().vx, 1.0, 1e-9);
    EXPECT_NEAR(r.state().x, 1.75, 0.05);                                // 0.25 (ramp) + 1.5 cruising
    EXPECT_EQ(r.state().mode, "driving");
    ASSERT_TRUE(r.drive(100.0, 0.0));                                    // clamped to max_speed 3
    for (int i = 0; i < 60; ++i) { t += 0.1; r.advance(0.1, t, e); }
    EXPECT_EQ(r.state().mode, "blocked");
    EXPECT_GT(r.state().collisions, 0u);
    EXPECT_LT(r.state().x, 6.0 - r.params().radius_m + 1e-6);            // never enters the wall
    EXPECT_NEAR(r.state().vx, 0.0, 1e-9);
    // turning: constant yaw rate changes heading and produces centripetal acceleration
    RoverVehicle turner;
    Environment open = Environment::preset("empty").value();
    ASSERT_TRUE(turner.drive(2.0, 0.5));
    for (int i = 0; i < 30; ++i) turner.advance(0.1, 0.1 * (i + 1), open);
    EXPECT_NEAR(turner.state().yaw_rate, 0.5, 1e-12);
    EXPECT_NEAR(std::hypot(turner.state().ax, turner.state().ay), 2.0 * 0.5, 1e-6);  // v * omega
}

TEST(VirtualVehicle, DroneFlightModesFollowTheirRules) {
    DroneVehicle d;                                   // starts orbiting at 30 m
    EXPECT_EQ(d.state().mode, "orbit");
    EXPECT_NEAR(d.state().z, 30.0, 1e-12);
    EXPECT_FALSE(d.takeoff().empty());                // not landed
    EXPECT_FALSE(d.resume().empty());                 // not hovering
    for (int i = 0; i < 100; ++i) d.advance(0.1);
    const double r = std::hypot(d.state().x, d.state().y);
    EXPECT_NEAR(r, 25.0, 1e-9);                       // stays on the circle
    EXPECT_NEAR(std::hypot(d.state().vx, d.state().vy), 2.0 * std::numbers::pi / 60.0 * 25.0, 1e-9);
    ASSERT_TRUE(d.hover().empty());
    const double hx = d.state().x, hy = d.state().y;
    d.advance(5.0);
    EXPECT_EQ(d.state().x, hx);
    EXPECT_EQ(d.state().y, hy);
    ASSERT_TRUE(d.land().empty());
    for (int i = 0; i < 200 && d.state().mode != "landed"; ++i) d.advance(0.1);
    EXPECT_EQ(d.state().mode, "landed");
    EXPECT_EQ(d.state().z, 0.0);
    EXPECT_FALSE(d.land().empty());                   // already landed
    ASSERT_TRUE(d.takeoff().empty());
    for (int i = 0; i < 200 && d.state().mode == "takeoff"; ++i) d.advance(0.1);
    EXPECT_EQ(d.state().mode, "orbit");
    EXPECT_NEAR(d.state().z, 30.0, 1e-9);
    DroneParams grounded;
    grounded.start_flying = false;
    EXPECT_EQ(DroneVehicle(grounded).state().mode, "landed");
}

// --- LiDAR -------------------------------------------------------------------------------------------------------------
TEST(VirtualLidar, PointCloudStructureAndRangeGeometryAreExact) {
    const Environment world = wall_world();
    const VehicleState v;
    // one ring at horizontal, narrow forward fan, no noise: every return is on the wall plane x = 10
    const LidarModel l = lidar({{"rings", "1"}, {"v_min_deg", "0"}, {"v_max_deg", "0"}, {"h_fov_deg", "20"}, {"h_res_deg", "1"},
                                {"range_noise_m", "0"}, {"intensity_noise", "0"}});
    EXPECT_EQ(l.azimuth_steps(), 20u);
    const Message m = l.sample(ctx_for(world, v), SampleMode::normal);
    EXPECT_FALSE(adapters::has_errors(validate(named(m))));
    EXPECT_EQ(m.schema, "PointCloud");
    EXPECT_EQ(m.frame_id, "rover_lidar");
    EXPECT_EQ(I(m, "point_stride"), 16);
    const auto pts = points_of(m);
    ASSERT_EQ(pts.size(), 20u * 4);
    for (std::size_t i = 0; i < 20; ++i) {
        EXPECT_NEAR(pts[i * 4], 10.0, 1e-4) << i;                                  // on the wall plane
        EXPECT_NEAR(pts[i * 4 + 1], 10.0 * std::tan((-10.0 + static_cast<double>(i)) * kDeg), 1e-3) << i;  // azimuth grid
        EXPECT_NEAR(pts[i * 4 + 2], 0.0, 1e-4);                                    // horizontal ray: z is relative to the sensor
        EXPECT_FLOAT_EQ(pts[i * 4 + 3], 0.5f);                                     // wall reflectivity
    }
}

TEST(VirtualLidar, FieldOfViewRangeLimitsAndIntensityAreHonoured) {
    const Environment street = Environment::street();
    const VehicleState v;
    // horizontal FOV 90 degrees centred forward
    const LidarModel narrow = lidar({{"h_fov_deg", "90"}, {"h_res_deg", "0.75"}});
    EXPECT_EQ(narrow.azimuth_steps(), 120u);
    const auto p_narrow = points_of(narrow.sample(ctx_for(street, v), SampleMode::normal));
    for (std::size_t i = 0; i < p_narrow.size() / 4; ++i) {
        const double az = std::atan2(static_cast<double>(p_narrow[i * 4 + 1]), static_cast<double>(p_narrow[i * 4])) / kDeg;
        ASSERT_LE(std::abs(az), 45.0 + 1e-3) << i;
    }
    // vertical FOV: every point's elevation lies inside [v_min, v_max]
    const LidarModel vfov = lidar({{"v_min_deg", "-10"}, {"v_max_deg", "5"}, {"rings", "8"}});
    const auto p_vfov = points_of(vfov.sample(ctx_for(street, v), SampleMode::normal));
    for (std::size_t i = 0; i < p_vfov.size() / 4; ++i) {
        const double x = static_cast<double>(p_vfov[i * 4]), y = static_cast<double>(p_vfov[i * 4 + 1]), z = static_cast<double>(p_vfov[i * 4 + 2]);
        const double el = std::atan2(z, std::hypot(x, y)) / kDeg;
        ASSERT_GE(el, -10.0 - 1e-2);
        ASSERT_LE(el, 5.0 + 1e-2);
    }
    // range limits
    const LidarModel limited = lidar({{"range_min_m", "5"}, {"range_max_m", "30"}});
    const auto p_limited = points_of(limited.sample(ctx_for(street, v), SampleMode::normal));
    for (std::size_t i = 0; i < p_limited.size() / 4; ++i) {
        const double r = std::sqrt(std::pow(static_cast<double>(p_limited[i * 4]), 2) + std::pow(static_cast<double>(p_limited[i * 4 + 1]), 2) + std::pow(static_cast<double>(p_limited[i * 4 + 2]), 2));
        ASSERT_GE(r, 5.0 - 1e-3);
        ASSERT_LE(r, 30.0 + 1e-3);
    }
    // intensity: in [0,1]; scale 0 blanks it; scale 2 saturates the brighter materials
    const auto stats = [&](const char* scale) {
        const LidarModel l = lidar({{"intensity_scale", scale}});
        const auto p = points_of(l.sample(ctx_for(street, v), SampleMode::normal));
        float lo = 1, hi = 0;
        std::size_t at_one = 0;
        for (std::size_t i = 0; i < p.size() / 4; ++i) { lo = std::min(lo, p[i * 4 + 3]); hi = std::max(hi, p[i * 4 + 3]); at_one += p[i * 4 + 3] == 1.0f; }
        return std::tuple{lo, hi, at_one};
    };
    const auto [lo1, hi1, one1] = stats("1");
    const auto [lo0, hi0, one0] = stats("0");
    const auto [lo2, hi2, one2] = stats("2");
    EXPECT_GE(lo1, 0.0f); EXPECT_LE(hi1, 1.0f);
    EXPECT_EQ(hi0, 0.0f); EXPECT_EQ(lo0, 0.0f); EXPECT_EQ(one0, 0u);
    EXPECT_GT(one2, one1);
    EXPECT_LE(hi2, 1.0f); EXPECT_GE(lo2, 0.0f);
}

TEST(VirtualLidar, NoiseDropoutAndDeterminism) {
    const Environment street = Environment::street();
    const VehicleState v;
    const LidarModel base = lidar({});
    const auto a = base.sample(ctx_for(street, v), SampleMode::normal);
    const auto b = base.sample(ctx_for(street, v), SampleMode::normal);
    EXPECT_EQ(encode(a), encode(b));                                                                   // same inputs, same bytes
    EXPECT_NE(encode(a), encode(base.sample(ctx_for(street, v, kNowNs + 1), SampleMode::normal)));      // other timestamp: other noise
    EXPECT_NE(encode(a), encode(base.sample(ctx_for(street, v, kNowNs, 0, 2), SampleMode::normal)));   // other seed: other noise
    const LidarModel quiet = lidar({{"range_noise_m", "0"}, {"intensity_noise", "0"}});
    const auto q1 = points_of(quiet.sample(ctx_for(street, v, kNowNs), SampleMode::normal));
    const auto q2 = points_of(quiet.sample(ctx_for(street, v, kNowNs + 77, 0, 9), SampleMode::normal));
    EXPECT_EQ(q1, q2);                                                                                  // no noise: seed and time do not matter
    // dropout removes about the requested fraction, deterministically
    const LidarModel lossy = lidar({{"dropout_prob", "0.5"}});
    const std::size_t full = points_of(a).size() / 4;
    const std::size_t half = points_of(lossy.sample(ctx_for(street, v), SampleMode::normal)).size() / 4;
    EXPECT_GT(half, full * 40 / 100);
    EXPECT_LT(half, full * 60 / 100);
    EXPECT_EQ(half, points_of(lossy.sample(ctx_for(street, v), SampleMode::normal)).size() / 4);
    // range noise has the configured spread: wall at 10 m, sigma 0.1
    const Environment world = wall_world();
    const LidarModel noisy = lidar({{"rings", "1"}, {"v_min_deg", "0"}, {"v_max_deg", "0"}, {"h_fov_deg", "2"}, {"h_res_deg", "0.01"}, {"range_noise_m", "0.1"}});
    const auto pts = points_of(noisy.sample(ctx_for(world, v), SampleMode::normal));
    double mean = 0, sq = 0;
    const std::size_t n = pts.size() / 4;
    for (std::size_t i = 0; i < n; ++i) mean += static_cast<double>(pts[i * 4]);
    mean /= static_cast<double>(n);
    for (std::size_t i = 0; i < n; ++i) sq += std::pow(static_cast<double>(pts[i * 4]) - mean, 2);
    EXPECT_NEAR(mean, 10.0, 0.02);
    EXPECT_NEAR(std::sqrt(sq / static_cast<double>(n)), 0.1, 0.02);
}

TEST(VirtualLidar, SeesMovingObjectsAndFollowsTheVehicle) {
    const Environment street = Environment::street();
    VehicleState v;
    const LidarModel l = lidar({{"range_noise_m", "0"}, {"intensity_noise", "0"}});
    const auto at = [&](double t) { return encode(l.sample(ctx_for(street, v, kNowNs, t), SampleMode::normal)); };
    EXPECT_NE(at(0.0), at(5.0));          // the lead car moved between the scans
    EXPECT_EQ(at(5.0), at(5.0));
    // moving the vehicle 10 m forward brings the wall closer in a straight-ahead ray; yaw rotates the whole scan
    const Environment world = wall_world();
    const LidarModel one = lidar({{"rings", "1"}, {"v_min_deg", "0"}, {"v_max_deg", "0"}, {"h_fov_deg", "0.5"}, {"h_res_deg", "0.5"}, {"range_noise_m", "0"}});
    v.x = 4;
    EXPECT_NEAR(points_of(one.sample(ctx_for(world, v), SampleMode::normal))[0], 6.0, 1e-4);
    v.x = 0;
    v.yaw = std::numbers::pi / 2;         // facing +y: the wall (x in 10..12) is now to the right, so nothing straight ahead
    EXPECT_TRUE(points_of(one.sample(ctx_for(world, v), SampleMode::normal)).empty());
}

TEST(VirtualLidar, ConfigurationIsValidatedAndAtomic) {
    LidarModel l;
    const auto before = l.config();
    for (const auto& bad : std::vector<std::map<std::string, std::string>>{
             {{"h_fov_deg", "0"}}, {{"h_fov_deg", "361"}}, {{"h_res_deg", "0"}}, {{"rings", "0"}}, {{"rings", "1.5"}}, {{"rings", "513"}},
             {{"range_max_m", "-1"}}, {{"dropout_prob", "1"}}, {{"range_noise_m", "x"}}, {{"intensity_scale", "nan"}}, {{"rate_hz", "0"}},
             {{"rate_hz", "1001"}}, {{"bogus", "1"}}, {{"v_min_deg", "20"}, {"v_max_deg", "10"}}, {{"range_min_m", "90"}},
             {{"h_res_deg", "0.01"}, {"rings", "512"}},                                 // 36000 * 512 rays: over the limit
             {{"rate_hz", "20"}, {"rings", "nope"}}}) {                                   // one good + one bad: nothing applied
        EXPECT_TRUE(adapters::has_errors(l.configure(bad))) << bad.begin()->first << "=" << bad.begin()->second;
        EXPECT_EQ(l.config(), before) << bad.begin()->first;
    }
    EXPECT_FALSE(adapters::has_errors(l.configure(before)));   // the dump round-trips
    EXPECT_EQ(l.config(), before);
}

// --- GPS ---------------------------------------------------------------------------------------------------------------
namespace {
double metres_between(double lat0, double lon0, double lat1, double lon1) {
    const double dn = (lat1 - lat0) * 111'320.0, de = (lon1 - lon0) * 111'320.0 * std::cos(lat0 * kDeg);
    return std::hypot(dn, de);
}
}  // namespace

TEST(VirtualGps, TrajectoryFollowsTheVehicleAndSchemaIsPreserved) {
    const Environment env = Environment::street();
    const GpsModel gps;
    const auto fix_at = [&](double t) {
        DroneVehicle d;
        d.advance(t);
        VehicleState vs = d.state();
        return gps.sample(ctx_for(env, vs, kNowNs, t), SampleMode::normal);
    };
    const Message m0 = fix_at(0);
    EXPECT_FALSE(adapters::has_errors(validate(named(m0))));
    EXPECT_EQ(m0.schema, "GpsFix");
    EXPECT_EQ(m0.frame_id, "wgs84");
    for (const char* k : {"latitude_deg", "longitude_deg", "altitude_m", "fix_type", "satellites", "hdop"}) EXPECT_TRUE(m0.fields.contains(k)) << k;
    EXPECT_EQ(I(m0, "fix_type"), 3);
    for (const double t : {0.0, 7.0, 21.5, 45.0}) {
        const Message m = fix_at(t);
        EXPECT_NEAR(metres_between(12.9716, 77.5946, D(m, "latitude_deg"), D(m, "longitude_deg")), 25.0, 0.3) << t;  // on the 25 m circle
        EXPECT_NEAR(D(m, "altitude_m"), 30.0, 0.5);
    }
    // a full period returns to the start within integration error
    const Message end = fix_at(60.0);
    EXPECT_NEAR(D(end, "latitude_deg"), D(m0, "latitude_deg"), 3e-6);
    EXPECT_NEAR(D(end, "longitude_deg"), D(m0, "longitude_deg"), 3e-6);
}

TEST(VirtualGps, NoiseAccuracyAndInvalidFixes) {
    const Environment env = Environment::preset("empty").value();
    VehicleState v;
    GpsModel quiet;
    ASSERT_FALSE(adapters::has_errors(quiet.configure({{"noise_m", "0"}, {"alt_noise_m", "0"}})));
    const Message exact = quiet.sample(ctx_for(env, v), SampleMode::normal);
    EXPECT_DOUBLE_EQ(D(exact, "latitude_deg"), 12.9716);
    EXPECT_DOUBLE_EQ(D(exact, "longitude_deg"), 77.5946);
    // horizontal noise: sigma 3 m over many timestamps
    GpsModel noisy;
    ASSERT_FALSE(adapters::has_errors(noisy.configure({{"noise_m", "3"}, {"alt_noise_m", "0"}, {"hdop", "1.7"}, {"satellites", "9"}, {"fix_type", "1"}})));
    double sum = 0, sq = 0;
    constexpr int n = 4000;
    for (int i = 0; i < n; ++i) {
        const Message m = noisy.sample(ctx_for(env, v, kNowNs + i * 1000), SampleMode::normal);
        const double north = (D(m, "latitude_deg") - 12.9716) * 111'320.0;
        sum += north;
        sq += north * north;
        ASSERT_EQ(I(m, "satellites"), 9);
        ASSERT_EQ(I(m, "fix_type"), 1);
        ASSERT_DOUBLE_EQ(D(m, "hdop"), 1.7);
    }
    EXPECT_NEAR(sum / n, 0.0, 0.2);
    EXPECT_NEAR(std::sqrt(sq / n), 3.0, 0.2);
    const Message again = noisy.sample(ctx_for(env, v, kNowNs + 5 * 1000), SampleMode::normal);
    EXPECT_EQ(encode(again), encode(noisy.sample(ctx_for(env, v, kNowNs + 5 * 1000), SampleMode::normal)));   // deterministic
    // unavailable and invalid fixes
    const Message none = noisy.sample(ctx_for(env, v), SampleMode::no_fix);
    EXPECT_EQ(I(none, "fix_type"), 0);
    EXPECT_EQ(I(none, "satellites"), 0);
    EXPECT_GE(D(none, "hdop"), 99.0);
    EXPECT_FALSE(adapters::has_errors(validate(named(none))));
    const Message invalid = quiet.sample(ctx_for(env, v), SampleMode::invalid);
    EXPECT_GT(metres_between(12.9716, 77.5946, D(invalid, "latitude_deg"), D(invalid, "longitude_deg")), 10'000.0);  // a wild jump
    EXPECT_EQ(I(invalid, "fix_type"), 3);                                                                            // while still claiming a fix
    GpsModel g;
    for (const auto& bad : std::vector<std::map<std::string, std::string>>{{{"fix_type", "0"}}, {{"fix_type", "5"}}, {{"satellites", "-1"}}, {{"hdop", "100"}},
                                                                             {{"base_lat_deg", "90"}}, {{"noise_m", "-1"}}, {{"update_rate", "1"}}})
        EXPECT_TRUE(adapters::has_errors(g.configure(bad))) << bad.begin()->first;
}

// --- IMU ---------------------------------------------------------------------------------------------------------------
TEST(VirtualImu, SpecificForceGyroUnitsAndFrame) {
    const Environment env = Environment::preset("empty").value();
    ImuModel imu;
    ASSERT_FALSE(adapters::has_errors(imu.configure({{"accel_noise", "0"}, {"gyro_noise", "0"}})));
    VehicleState still;
    const Message s = imu.sample(ctx_for(env, still), SampleMode::normal);
    EXPECT_FALSE(adapters::has_errors(validate(named(s))));
    EXPECT_EQ(s.schema, "Imu");
    EXPECT_NEAR(D(s, "az"), 9.81, 1e-12);       // level and stationary: the accelerometer reads +g on z
    EXPECT_EQ(D(s, "ax"), 0.0);
    EXPECT_EQ(D(s, "ay"), 0.0);
    EXPECT_EQ(D(s, "gz"), 0.0);
    // circular flight: the centripetal acceleration points to the vehicle's left (+y body) and gz equals the orbit rate
    DroneVehicle drone;
    drone.advance(10.0);
    const VehicleState v = drone.state();
    const Message c = imu.sample(ctx_for(env, v), SampleMode::normal);
    const double w = 2.0 * std::numbers::pi / 60.0;
    EXPECT_NEAR(D(c, "ay"), w * w * 25.0, 1e-9);
    EXPECT_NEAR(D(c, "ax"), 0.0, 1e-9);
    EXPECT_NEAR(D(c, "az"), 9.81, 1e-12);
    EXPECT_NEAR(D(c, "gz"), w, 1e-12);
    // a yawed stationary vehicle changes nothing (gravity is along z)
    VehicleState yawed = still;
    yawed.yaw = 1.0;
    EXPECT_NEAR(D(imu.sample(ctx_for(env, yawed), SampleMode::normal), "az"), 9.81, 1e-12);
}

TEST(VirtualImu, NoiseBiasDriftAndSaturation) {
    const Environment env = Environment::preset("empty").value();
    const VehicleState v;
    ImuModel imu;
    ASSERT_FALSE(adapters::has_errors(imu.configure({{"accel_noise", "0.5"}, {"gyro_noise", "0.02"}, {"accel_bias", "0.1,-0.2,0.3"}, {"gyro_bias", "0.01,0.02,0.03"}})));
    double ax = 0, az = 0, gx = 0, ax2 = 0;
    constexpr int n = 4000;
    for (int i = 0; i < n; ++i) {
        const Message m = imu.sample(ctx_for(env, v, kNowNs + i * 777), SampleMode::normal);
        ax += D(m, "ax");
        ax2 += D(m, "ax") * D(m, "ax");
        az += D(m, "az");
        gx += D(m, "gx");
    }
    EXPECT_NEAR(ax / n, 0.1, 0.03);                                  // mean = bias
    EXPECT_NEAR(az / n, 9.81 + 0.3, 0.03);
    EXPECT_NEAR(gx / n, 0.01, 0.002);
    EXPECT_NEAR(std::sqrt(ax2 / n - std::pow(ax / n, 2)), 0.5, 0.03);   // spread = sigma
    EXPECT_EQ(encode(imu.sample(ctx_for(env, v, kNowNs + 5), SampleMode::normal)), encode(imu.sample(ctx_for(env, v, kNowNs + 5), SampleMode::normal)));
    // drift grows linearly with elapsed time and a restart (elapsed = 0) removes it
    ImuModel drifting;
    ASSERT_FALSE(adapters::has_errors(drifting.configure({{"accel_noise", "0"}, {"gyro_noise", "0"}, {"accel_drift", "0.01"}, {"gyro_drift", "-0.001"}})));
    const auto at = [&](double t) { return drifting.sample(ctx_for(env, v, kNowNs, t), SampleMode::normal); };
    EXPECT_NEAR(D(at(0), "ax"), 0.0, 1e-12);
    EXPECT_NEAR(D(at(100), "ax"), 1.0, 1e-9);
    EXPECT_NEAR(D(at(300), "ay"), 3.0, 1e-9);
    EXPECT_NEAR(D(at(100), "gz"), -0.1, 1e-9);
    // full-scale saturation and a failed (stuck) sensor
    ImuModel clipped;
    ASSERT_FALSE(adapters::has_errors(clipped.configure({{"accel_noise", "0"}, {"accel_bias", "50,0,0"}, {"accel_range", "20"}})));
    EXPECT_DOUBLE_EQ(D(clipped.sample(ctx_for(env, v), SampleMode::normal), "ax"), 20.0);
    const Message stuck = clipped.sample(ctx_for(env, v), SampleMode::invalid);
    EXPECT_DOUBLE_EQ(D(stuck, "ay"), 20.0);
    EXPECT_FALSE(adapters::has_errors(validate(named(stuck))));
    for (const auto& bad : std::vector<std::map<std::string, std::string>>{{{"accel_bias", "1,2"}}, {{"accel_bias", "1,2,x"}}, {{"gyro_bias", "1,2,3,4"}},
                                                                             {{"accel_bias", "1000,0,0"}}, {{"accel_noise", "-1"}}, {{"accel_range", "0"}}, {{"foo", "1"}}})
        EXPECT_TRUE(adapters::has_errors(imu.configure(bad))) << bad.begin()->first;
}

}  // namespace blackbox::robotics
