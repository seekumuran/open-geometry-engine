// Virtual device framework, fault injection, communication and device-management tests.
// Time only moves when a test passes a timestamp to poll()/pump(); nothing sleeps, so every assertion is deterministic
// (the one concurrency test asserts invariants only, never an interleaving).

#include "robotics_test_support.hpp"

#include <future>
#include <set>

namespace blackbox::robotics {
using namespace testing;

namespace {

constexpr std::int64_t kStepNs = 100'000'000;
std::int64_t at(int i, std::int64_t step = kStepNs) { return kNowNs + i * step; }

double D(const Message& m, const char* k) { return std::get<double>(m.fields.at(k)); }
std::int64_t I(const Message& m, const char* k) { return std::get<std::int64_t>(m.fields.at(k)); }
std::string S(const Message& m, const char* k) { return std::get<std::string>(m.fields.at(k)); }

std::shared_ptr<SimulatedDevice> make(DeviceType type, std::map<std::string, std::string> cfg = {}, const std::string& id = "dev-1", bool connect = true) {
    VirtualDeviceSpec spec;
    spec.id = id;
    spec.tenant = "farm-a";
    spec.type = type;
    spec.config = std::move(cfg);
    CreateResult r = create_virtual_device(spec);
    EXPECT_TRUE(r.ok()) << (r.issues.empty() ? "" : adapters::to_string(r.issues.front()));
    if (r.device && connect) EXPECT_FALSE(r.device->connect());
    return r.device;
}

/// Polls `steps` times, `step` ns apart starting at index `first`; returns everything produced.
/// A device for DeviceManager::attach, which makes the first connection itself.
std::shared_ptr<SimulatedDevice> make_detached(DeviceType type, std::map<std::string, std::string> cfg = {}, const std::string& id = "dev-1") {
    return make(type, std::move(cfg), id, false);
}

std::vector<Message> run(SimulatedDevice& d, int steps, int first = 0, std::int64_t step = kStepNs) {
    std::vector<Message> out;
    for (int i = 0; i < steps; ++i) EXPECT_FALSE(d.poll(at(first + i, step), out)) << i;
    return out;
}

std::vector<const Message*> on(const std::vector<Message>& v, std::string_view topic) {
    std::vector<const Message*> r;
    for (const Message& m : v)
        if (m.topic == topic) r.push_back(&m);
    return r;
}

Command cmd(std::string name, std::map<std::string, std::string> args = {}) { return Command{std::move(name), std::move(args)}; }

std::vector<std::byte> lines(std::string_view text) {
    std::vector<std::byte> b;
    for (const char c : text) b.push_back(static_cast<std::byte>(c));
    return b;
}

std::string errors(const CreateResult& r) {
    std::string s;
    for (const auto& i : r.issues) s += adapters::to_string(i) + " | ";
    return s;
}

}  // namespace

// --- creation and validation ---------------------------------------------------------------------------------------------
TEST(VirtualDevice, FactoryRejectsInvalidAndIncompatibleConfigurationExplicitly) {
    struct Case {
        DeviceType type;
        std::string id;
        std::map<std::string, std::string> cfg;
        std::string expect;  ///< substring of the first issue's code or path
    };
    const std::vector<Case> cases = {
        {DeviceType::rover, "bad id!", {}, "device.id"},
        {DeviceType::rover, "", {}, "device.id"},
        {DeviceType::rover, "r", {{"seed", "-1"}}, "config.seed"},
        {DeviceType::rover, "r", {{"seed", "abc"}}, "config.seed"},
        {DeviceType::rover, "r", {{"environment", "mars"}}, "config.environment"},
        {DeviceType::rover, "r", {{"environment.objects", "box:1,2"}}, "environment"},
        {DeviceType::rover, "r", {{"status_topic", "maybe"}}, "config.status_topic"},
        {DeviceType::rover, "r", {{"gps.rate_hz", "5"}}, "config.incompatible"},          // a rover has no GPS
        {DeviceType::rover, "r", {{"imu.accel_noise", "1"}}, "config.incompatible"},
        {DeviceType::rover, "r", {{"flight.speed_mps", "5"}}, "config.incompatible"},
        {DeviceType::rover, "r", {{"flight.altitude_m", "50"}}, "config.incompatible"},
        {DeviceType::quadcopter, "d", {{"lidar.rings", "4"}}, "config.incompatible"},     // a drone has no LiDAR
        {DeviceType::quadcopter, "d", {{"rover.max_speed_mps", "2"}}, "config.incompatible"},
        {DeviceType::quadcopter, "d", {{"rover.start_x", "2"}}, "config.incompatible"},
        {DeviceType::quadcopter, "d", {{"flight.trajectory", "figure8"}}, "config.flight.trajectory"},
        {DeviceType::quadcopter, "d", {{"flight.radius_m", "0"}}, "config.flight.radius_m"},
        {DeviceType::quadcopter, "d", {{"flight.altitude_m", "9999"}}, "config.flight.altitude_m"},
        {DeviceType::quadcopter, "d", {{"flight.start_flying", "yes"}}, "config.flight.start_flying"},
        {DeviceType::rover, "r", {{"lidar.rings", "0"}}, "config.lidar.rings"},
        {DeviceType::rover, "r", {{"lidar.nonsense", "1"}}, "config.unknown"},
        {DeviceType::rover, "r", {{"nonsense", "1"}}, "config.unknown"},
        {DeviceType::rover, "r", {{"time_scale", "0"}}, "config.value"},
        {DeviceType::rover, "r", {{"time_scale", "100"}}, "config.value"},
        {DeviceType::generic_sensor, "g", {{"sensor.amplitude", "-3"}}, "config.sensor.amplitude"},
        {DeviceType::rover, "r", {{"rover.start_x", "9999"}}, "config.value"},
        {DeviceType::rover, "r", {{"environment.objects", "box:-1,-1,0,1,1,2,0.5"}, {"rover.start_x", "0"}, {"rover.start_y", "0"}, {"rover.start_yaw", "0.1"}}, "config.incompatible"},  // starts inside a box
    };
    for (const Case& c : cases) {
        VirtualDeviceSpec spec;
        spec.id = c.id;
        spec.tenant = "farm-a";
        spec.type = c.type;
        spec.config = c.cfg;
        const CreateResult r = create_virtual_device(spec);
        EXPECT_FALSE(r.ok()) << c.id << " " << (c.cfg.empty() ? "" : c.cfg.begin()->first);
        EXPECT_EQ(r.device, nullptr);
        ASSERT_TRUE(adapters::has_errors(r.issues)) << c.id;
        EXPECT_NE(errors(r).find(c.expect), std::string::npos) << errors(r) << " (wanted " << c.expect << ")";
    }
    VirtualDeviceSpec no_tenant;
    no_tenant.id = "x";
    EXPECT_FALSE(create_virtual_device(no_tenant).ok());
    VirtualDeviceSpec huge;
    huge.id = "x";
    huge.tenant = "t";
    for (int i = 0; i < 300; ++i) huge.config["k" + std::to_string(i)] = "1";
    EXPECT_FALSE(create_virtual_device(huge).ok());
}

TEST(VirtualDevice, CreatedDevicesDescribeTheirIdentityCapabilitiesAndConfiguration) {
    const auto rover = make(DeviceType::rover, {{"seed", "42"}, {"environment", "obstacle_course"}, {"lidar.rings", "16"}});
    const DeviceDefinition r = rover->describe();
    EXPECT_FALSE(adapters::has_errors(validate(r)));
    EXPECT_EQ(r.id, "dev-1");
    EXPECT_EQ(r.type, DeviceType::rover);
    EXPECT_EQ(r.metadata.at("virtual"), "true");
    EXPECT_EQ(r.metadata.at("simulated"), "true");
    EXPECT_NE(r.metadata.at("hardware").find("not physical hardware"), std::string::npos);
    EXPECT_EQ(r.metadata.at("sim.seed"), "42");
    EXPECT_EQ(r.metadata.at("sim.environment"), "obstacle_course");
    ASSERT_EQ(r.capabilities.size(), 2u);
    EXPECT_EQ(r.capabilities[0].kind, SensorKind::lidar);
    EXPECT_EQ(r.capabilities[0].frame_id, "rover_lidar");
    EXPECT_EQ(r.capabilities[1].kind, SensorKind::status);
    EXPECT_EQ(schema_for(SensorKind::status), "Generic");
    EXPECT_EQ(r.config.at("lidar.rings"), "16");
    EXPECT_TRUE(r.config.contains("lidar.h_fov_deg") && r.config.contains("rover.max_speed_mps") && r.config.contains("time_scale"));

    const DeviceDefinition d = make(DeviceType::quadcopter, {{"flight.trajectory", "line"}, {"status_topic", "false"}})->describe();
    ASSERT_EQ(d.capabilities.size(), 2u);   // gps + imu, no status
    EXPECT_EQ(d.capabilities[0].name, "gps");
    EXPECT_EQ(d.capabilities[1].name, "imu");
    EXPECT_EQ(d.config.at("flight.trajectory"), "line");
    EXPECT_TRUE(d.config.contains("imu.accel_bias"));
    EXPECT_FALSE(d.config.contains("lidar.rings"));
    const DeviceDefinition g = make(DeviceType::generic_sensor)->describe();
    EXPECT_EQ(g.capabilities[0].kind, SensorKind::generic);
}

TEST(VirtualDevice, RuntimeConfigurationIsAtomicAndCreationOnlyKeysAreImmutable) {
    const auto d = make(DeviceType::quadcopter);
    const auto before = d->describe().config;
    for (const char* immutable : {"seed", "environment", "environment.objects", "status_topic", "flight.trajectory", "flight.radius_m", "flight.altitude_m", "flight.start_flying"}) {
        const auto issues = d->apply_config({{immutable, "1"}});
        ASSERT_TRUE(adapters::has_errors(issues)) << immutable;
        EXPECT_EQ(issues.front().code, "config.immutable") << immutable;
    }
    // one valid key next to one invalid key: nothing is applied, not even the valid one
    EXPECT_TRUE(adapters::has_errors(d->apply_config({{"gps.noise_m", "2"}, {"imu.accel_noise", "-5"}})));
    EXPECT_TRUE(adapters::has_errors(d->apply_config({{"gps.noise_m", "2"}, {"lidar.rings", "4"}})));
    EXPECT_TRUE(adapters::has_errors(d->apply_config({{"rate_hz", "50"}, {"flight.speed_mps", "0"}})));
    EXPECT_EQ(d->describe().config, before);
    // valid changes land in the next sample's behaviour and in describe()
    EXPECT_FALSE(adapters::has_errors(d->apply_config({{"gps.noise_m", "2"}, {"imu.accel_bias", "1,2,3"}, {"flight.speed_mps", "9"}})));
    EXPECT_EQ(d->describe().config.at("gps.noise_m"), "2");
    EXPECT_EQ(d->describe().config.at("imu.accel_bias"), "1,2,3");
    EXPECT_FALSE(adapters::has_errors(d->apply_config({{"rate_hz", "50"}})));   // applies to every sensor
    EXPECT_EQ(d->describe().config.at("gps.rate_hz"), "50");
    EXPECT_EQ(d->describe().config.at("imu.rate_hz"), "50");
}

TEST(VirtualDevice, ConfigurationChangesTakeEffectAndTimeScaleAcceleratesTheSimulation) {
    const auto rover = make(DeviceType::rover, {{"environment", "open_field"}, {"lidar.range_noise_m", "0"}});
    const auto count = [&](int step) {
        std::vector<Message> out;
        EXPECT_FALSE(rover->poll(at(step), out));
        const Message& m = *on(out, "/dev-1/lidar").front();
        return I(m, "point_count");
    };
    const std::int64_t before = count(0);
    ASSERT_FALSE(adapters::has_errors(rover->apply_config({{"lidar.rings", "4"}})));
    EXPECT_LT(count(1), before / 4);       // fewer rings -> fewer returns
    ASSERT_FALSE(adapters::has_errors(rover->apply_config({{"lidar.h_fov_deg", "30"}, {"lidar.h_res_deg", "1"}})));
    EXPECT_LE(count(2), 4 * 30);

    const auto normal = make(DeviceType::quadcopter);
    const auto fast = make(DeviceType::quadcopter, {{"time_scale", "2"}});
    (void)run(*normal, 11);
    (void)run(*fast, 11);
    EXPECT_NEAR(normal->stats().sim_time_s, 1.0, 1e-9);
    EXPECT_NEAR(fast->stats().sim_time_s, 2.0, 1e-9);
    // pausing freezes the simulation clock (and the vehicle) while polling continues
    ASSERT_TRUE(normal->execute(cmd("stop")).ok);
    const auto frozen = normal->stats().vehicle;
    (void)run(*normal, 5, 11);
    EXPECT_EQ(normal->stats().vehicle.x, frozen.x);
    EXPECT_NEAR(normal->stats().sim_time_s, 1.0, 1e-9);
    ASSERT_TRUE(normal->execute(cmd("start")).ok);
    (void)run(*normal, 3, 16);
    EXPECT_NEAR(normal->stats().sim_time_s, 1.3, 1e-9);   // resumes without a jump for the paused interval
}

// --- discovery and extensibility ---------------------------------------------------------------------------------------
TEST(VirtualDevice, CatalogDiscoversRegistersAndInstantiatesVirtualDevices) {
    Env e;
    VirtualDeviceCatalog catalog;
    VirtualDeviceSpec a{"rover-a", "farm-a", DeviceType::rover, {{"seed", "3"}}};
    VirtualDeviceSpec b{"drone-b", "farm-a", DeviceType::quadcopter, {}};
    ASSERT_FALSE(adapters::has_errors(catalog.add(a)));
    ASSERT_FALSE(adapters::has_errors(catalog.add(b)));
    EXPECT_TRUE(adapters::has_errors(catalog.add(a)));                                                          // duplicate id
    EXPECT_TRUE(adapters::has_errors(catalog.add({"bad", "farm-a", DeviceType::rover, {{"gps.rate_hz", "1"}}})));  // could never be created
    EXPECT_EQ(catalog.size(), 2u);
    const auto found = catalog.discover();
    ASSERT_EQ(found.size(), 2u);
    EXPECT_EQ(found[0].id, "drone-b");   // ordered by id
    EXPECT_EQ(e.registry->register_discovered(e.op, catalog), 2u);
    EXPECT_EQ(e.registry->peek("rover-a")->state, LifecycleState::registered);   // discovered, not yet attached
    EXPECT_EQ(e.registry->register_discovered(e.op, catalog), 0u);               // idempotent
    CreateResult r = catalog.instantiate("rover-a");
    ASSERT_TRUE(r.ok());
    EXPECT_FALSE(e.manager->attach(e.op, r.device));                            // attach reuses the discovered registration
    EXPECT_EQ(e.registry->peek("rover-a")->state, LifecycleState::active);
    EXPECT_FALSE(catalog.instantiate("ghost").ok());
}

namespace {
/// A sensor the framework has never heard of: a thermometer reporting 20 degrees plus a configurable offset.
class Thermometer final : public SensorModel {
public:
    Thermometer() { rate_hz_ = 5.0; }
    [[nodiscard]] SensorKind kind() const noexcept override { return SensorKind::generic; }
    [[nodiscard]] const std::string& name() const noexcept override { return name_; }
    [[nodiscard]] std::string frame_id() const override { return "thermo"; }
    [[nodiscard]] adapters::Issues configure(const std::map<std::string, std::string>& params) override {
        adapters::Issues issues;
        double off = offset_;
        for (const auto& [k, v] : params) {
            if (k == "offset" && detail::parse_double(v, off)) continue;
            adapters::add_error(issues, "config.value", "config.thermo." + k, "bad parameter");
        }
        if (!adapters::has_errors(issues)) offset_ = off;
        return issues;
    }
    [[nodiscard]] std::map<std::string, std::string> config() const override { return {{"offset", detail::format_double(offset_)}}; }
    [[nodiscard]] Message sample(const SampleContext& c, SampleMode) const override { return make_scalar({}, {}, "thermo", c.now_ns, 20.0 + offset_, "degC"); }
    [[nodiscard]] std::unique_ptr<SensorModel> clone() const override { return std::make_unique<Thermometer>(*this); }

private:
    std::string name_{"thermo"};
    double offset_{0};
};
}  // namespace

TEST(VirtualDevice, ANewSensorTypePlugsInWithoutChangingTheFramework) {
    Env e;
    auto d = make_detached(DeviceType::generic_sensor, {}, "gen-1");
    ASSERT_FALSE(adapters::has_errors(d->add_sensor(std::make_unique<Thermometer>())));
    EXPECT_TRUE(adapters::has_errors(d->add_sensor(std::make_unique<Thermometer>())));    // duplicate capability name
    ASSERT_FALSE(e.manager->attach(e.op, d));
    ASSERT_EQ(e.registry->peek("gen-1")->definition.capabilities.size(), 3u);             // sensor, thermo, status
    auto sub = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/gen-1/thermo"));
    ASSERT_FALSE(adapters::has_errors(std::get<adapters::Issues>(e.manager->configure(e.op, "gen-1", {{"thermo.offset", "1.5"}}))));
    (void)e.manager->pump(e.op, at(0));
    const auto msgs = sub->poll();
    ASSERT_EQ(msgs.size(), 1u);
    EXPECT_DOUBLE_EQ(D(msgs[0], "value"), 21.5);
    EXPECT_EQ(msgs[0].metadata.at("source"), "simulated");
    EXPECT_TRUE(adapters::has_errors(std::get<adapters::Issues>(e.manager->configure(e.op, "gen-1", {{"thermo.bogus", "1"}}))));
    // faults address it by capability name like any other sensor
    ASSERT_TRUE(d->execute(cmd("inject_fault", {{"kind", "sensor_dropout"}, {"target", "thermo"}, {"seconds", "5"}})).ok);
    (void)e.manager->pump(e.op, at(5));
    (void)e.manager->pump(e.op, at(6));
    EXPECT_TRUE(sub->poll().empty());
    EXPECT_EQ(d->stats().sensors.at("thermo").suppressed, 1u);   // the 5 Hz sensor was due once inside the window
}

// --- lifecycle through the manager ----------------------------------------------------------------------------------------
TEST(VirtualDevice, LifecycleCreateRestartAndRemoveKeepSubscriptionsAndRegistryConsistent) {
    Env e;
    auto drone = make_detached(DeviceType::quadcopter, {}, "drone-1");
    ASSERT_FALSE(e.manager->attach(e.op, drone));
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::active);
    auto gps = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/gps"));
    (void)e.manager->pump(e.op, at(0));
    (void)e.manager->pump(e.op, at(1));
    ASSERT_EQ(gps->poll().size(), 2u);

    ASSERT_TRUE(drone->execute(cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "100"}})).ok);
    (void)e.manager->pump(e.op, at(2));
    EXPECT_EQ(e.registry->peek("drone-1")->health.level, HealthLevel::warning);
    // restart: authorization first, then a power cycle that clears faults and simulated time, keeping topics and subscribers
    EXPECT_EQ(e.manager->restart(e.viewer, "drone-1"), RoboticsErrc::denied);
    EXPECT_EQ(e.manager->restart(e.stranger, "drone-1"), RoboticsErrc::denied);
    EXPECT_EQ(e.manager->restart(e.op, "ghost"), RoboticsErrc::not_found);
    ASSERT_FALSE(e.manager->restart(e.op, "drone-1"));
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::active);
    EXPECT_EQ(drone->stats().restarts, 1u);
    EXPECT_TRUE(drone->stats().faults.empty());
    EXPECT_EQ(e.registry->peek("drone-1")->health.level, HealthLevel::ok);
    (void)gps->poll();
    (void)e.manager->pump(e.op, at(3));
    (void)e.manager->pump(e.op, at(4));
    const auto after = gps->poll();
    ASSERT_EQ(after.size(), 2u);                                // exactly one copy per pump: no duplicate subscriptions
    EXPECT_EQ(after[1].sequence, after[0].sequence + 1);
    EXPECT_EQ(e.bus->topics(e.viewer).size(), 3u);             // gps, imu, status: nothing duplicated or lost
    EXPECT_FALSE(gps->closed());

    // removal: denied for the unauthorized, then everything goes away together
    EXPECT_EQ(e.manager->remove(e.viewer, "drone-1"), RoboticsErrc::denied);
    EXPECT_EQ(e.manager->remove(e.stranger, "drone-1"), RoboticsErrc::denied);
    EXPECT_TRUE(e.registry->peek("drone-1").has_value());
    ASSERT_FALSE(e.manager->remove(e.op, "drone-1"));
    EXPECT_FALSE(e.registry->peek("drone-1").has_value());
    EXPECT_FALSE(e.manager->attached("drone-1"));
    EXPECT_TRUE(e.bus->topics(e.viewer).empty());
    EXPECT_TRUE(gps->closed());                                // subscribers learn the device is gone
    EXPECT_EQ(e.manager->remove(e.op, "drone-1"), RoboticsErrc::not_found);
    // the same id can be created again from scratch
    ASSERT_FALSE(e.manager->attach(e.op, make_detached(DeviceType::quadcopter, {}, "drone-1")));
    auto fresh = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/gps"));
    (void)e.manager->pump(e.op, at(10));
    EXPECT_EQ(fresh->poll().size(), 1u);
    bool audited_restart = false, audited_remove = false;
    for (const auto& en : e.ledger->entries(0, 5000)) {
        audited_restart |= en.action == "device.restart" && en.outcome == "ok";
        audited_remove |= en.action == "device.remove" && en.outcome == "ok";
    }
    EXPECT_TRUE(audited_restart && audited_remove);
}

TEST(VirtualDevice, DisconnectAndReconnectResumeWithoutStaleState) {
    Env e;
    auto drone = make_detached(DeviceType::quadcopter, {}, "drone-1");
    ASSERT_FALSE(e.manager->attach(e.op, drone));
    auto gps = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/gps"));
    ASSERT_TRUE(drone->execute(cmd("inject_fault", {{"kind", "telemetry_delay"}, {"param", "5"}, {"seconds", "1"}, {"target", "gps"}})).ok);
    (void)e.manager->pump(e.op, at(0));
    (void)e.manager->pump(e.op, at(1));
    EXPECT_GT(drone->stats().delay_queue, 0u);
    EXPECT_TRUE(gps->poll().empty());                         // held back by the delay
    ASSERT_TRUE(drone->execute(cmd("drop_link")).ok);
    EXPECT_EQ(e.manager->pump(e.op, at(2)).faulted, 1u);
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::faulted);
    EXPECT_EQ(e.registry->peek("drone-1")->health.level, HealthLevel::error);
    EXPECT_FALSE(drone->execute(cmd("stop")).ok);              // commands refuse while disconnected
    EXPECT_EQ(e.manager->pump(e.op, at(3)).published, 0u);    // nothing published from a faulted device
    ASSERT_FALSE(e.manager->reconnect(e.op, "drone-1"));
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::active);
    EXPECT_EQ(drone->stats().reconnects, 1u);
    EXPECT_EQ(drone->stats().delay_queue, 0u);                // the pre-outage backlog is discarded, never replayed late
    (void)e.manager->pump(e.op, at(100));                      // long after the old messages would have been released
    const auto fresh = gps->poll();
    ASSERT_FALSE(fresh.empty());
    for (const Message& m : fresh) EXPECT_GE(m.timestamp_ns, at(100)) << "stale message delivered after reconnect";
    // reconnecting a healthy device is refused rather than silently duplicated
    EXPECT_EQ(e.manager->reconnect(e.op, "drone-1"), RoboticsErrc::invalid_transition);
}

TEST(VirtualDevice, ManyDevicesRunConcurrentlyWhileBeingCommandedAndConfigured) {
    Env e;
    const std::vector<std::pair<DeviceType, std::string>> fleet = {
        {DeviceType::rover, "r1"}, {DeviceType::rover, "r2"}, {DeviceType::quadcopter, "d1"},
        {DeviceType::quadcopter, "d2"}, {DeviceType::generic_sensor, "s1"}, {DeviceType::generic_sensor, "s2"}};
    for (const auto& [type, id] : fleet) {
        std::map<std::string, std::string> cfg;
        if (type == DeviceType::rover) cfg = {{"lidar.rings", "4"}, {"lidar.h_res_deg", "5"}};
        ASSERT_FALSE(e.manager->attach(e.op, make_detached(type, cfg, id)));
    }
    EXPECT_EQ(e.registry->list(e.op).size(), 6u);
    std::atomic<bool> stop{false};
    std::atomic<std::size_t> published{0};
    std::thread pump([&] {
        for (int i = 0; i < 150; ++i) published += e.manager->pump(e.op, at(i)).published;
        stop = true;
    });
    std::thread commander([&] {
        int n = 0;
        while (!stop) {
            for (const auto& [type, id] : fleet) {
                (void)e.manager->command(e.op, id, cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "0.2"}}));
                (void)e.manager->command(e.op, id, cmd("clear_fault", {{"id", "all"}}));
                (void)e.manager->configure(e.op, id, {{"rate_hz", n % 2 ? "10" : "20"}});
                (void)e.registry->list(e.op);
            }
            ++n;
        }
    });
    pump.join();
    commander.join();
    EXPECT_GT(published.load(), 100u);
    for (const auto& [type, id] : fleet) {
        EXPECT_EQ(e.registry->peek(id)->state, LifecycleState::active) << id;
        EXPECT_NE(e.registry->peek(id)->health.level, HealthLevel::error) << id;
    }
    EXPECT_EQ(e.access->audit_failures(), 0u);
}

// --- fault injection -----------------------------------------------------------------------------------------------------
namespace {
/// Runs 15 polls of `type` with `cfg`, injecting `args` just before poll 5 for 0.45 s (active at polls 5..9).
std::vector<Message> faulted_run(SimulatedDevice& d, std::map<std::string, std::string> args, Health* during = nullptr, Health* after = nullptr) {
    std::vector<Message> out = run(d, 5);
    args.emplace("seconds", "0.45");
    EXPECT_TRUE(d.execute(cmd("inject_fault", args)).ok);
    for (int i = 5; i < 15; ++i) {
        EXPECT_FALSE(d.poll(at(i), out));
        if (i == 7 && during != nullptr) *during = d.health(at(i));     // sampled while the fault is active
        if (i == 12 && after != nullptr) *after = d.health(at(i));
    }
    return out;
}
int count_in(const std::vector<Message>& v, std::string_view topic, int from, int to) {
    int n = 0;
    for (const Message& m : v)
        if (m.topic == topic && m.timestamp_ns >= at(from) && m.timestamp_ns < at(to)) ++n;
    return n;
}
}  // namespace

TEST(VirtualFaults, SensorDropoutSilencesOnlyTheTargetedSensorForExactlyItsWindow) {
    const auto d = make(DeviceType::quadcopter);
    Health during, after;
    const auto out = faulted_run(*d, {{"kind", "sensor_dropout"}, {"target", "gps"}}, &during, &after);
    EXPECT_EQ(count_in(out, "/dev-1/gps", 0, 5), 5);
    EXPECT_EQ(count_in(out, "/dev-1/gps", 5, 10), 0);
    EXPECT_EQ(count_in(out, "/dev-1/gps", 10, 15), 5);       // recovery: the stream resumes by itself
    EXPECT_EQ(count_in(out, "/dev-1/imu", 0, 15), 15);       // the other sensor never noticed
    EXPECT_EQ(d->stats().sensors.at("gps").suppressed, 5u);
    EXPECT_EQ(during.level, HealthLevel::warning);
    EXPECT_EQ(during.message, "gps dropout");
    EXPECT_EQ(after.level, HealthLevel::ok);
    EXPECT_TRUE(d->stats().faults.empty());                   // expired faults are pruned
}

TEST(VirtualFaults, DeviceWideDropoutSilencesEverySensorButNotTheStatusChannel) {
    const auto d = make(DeviceType::quadcopter);
    const auto out = faulted_run(*d, {{"kind", "sensor_dropout"}});
    EXPECT_EQ(count_in(out, "/dev-1/gps", 5, 10) + count_in(out, "/dev-1/imu", 5, 10), 0);
    EXPECT_GT(count_in(out, "/dev-1/status", 5, 10), 0);      // diagnostics keep flowing so the outage is visible
}

TEST(VirtualFaults, GpsLossReportsNoFixAndRecovers) {
    const auto d = make(DeviceType::quadcopter);
    Health during;
    const auto out = faulted_run(*d, {{"kind", "gps_loss"}}, &during);
    const auto gps = on(out, "/dev-1/gps");
    ASSERT_EQ(gps.size(), 15u);                               // GPS keeps publishing...
    for (std::size_t i = 0; i < gps.size(); ++i) {
        const bool lost = i >= 5 && i < 10;
        EXPECT_EQ(I(*gps[i], "fix_type"), lost ? 0 : 3) << i;    // ...but without a fix
        EXPECT_EQ(gps[i]->metadata.count("quality"), lost ? 1u : 0u) << i;
        EXPECT_FALSE(adapters::has_errors(validate(*gps[i])));
    }
    EXPECT_EQ(during.message, "gps fix lost");
    EXPECT_EQ(during.level, HealthLevel::warning);
}

TEST(VirtualFaults, LidarInterruptStopsScansAndRaisesAnError) {
    const auto d = make(DeviceType::rover, {{"environment", "open_field"}});
    Health during;
    const auto out = faulted_run(*d, {{"kind", "lidar_interrupt"}}, &during);
    EXPECT_EQ(count_in(out, "/dev-1/lidar", 5, 10), 0);
    EXPECT_EQ(count_in(out, "/dev-1/lidar", 10, 15), 5);
    EXPECT_EQ(during.level, HealthLevel::error);
    EXPECT_EQ(during.message, "lidar interrupted");
    // a kind that does not apply to this device is refused, not silently ignored
    EXPECT_FALSE(d->execute(cmd("inject_fault", {{"kind", "gps_loss"}, {"seconds", "1"}})).ok);
    EXPECT_FALSE(d->execute(cmd("inject_fault", {{"kind", "imu_failure"}, {"seconds", "1"}})).ok);
}

TEST(VirtualFaults, ImuFailureAndInvalidReadings) {
    const auto d = make(DeviceType::quadcopter);
    Health during;
    const auto out = faulted_run(*d, {{"kind", "imu_failure"}}, &during);
    EXPECT_EQ(count_in(out, "/dev-1/imu", 5, 10), 0);
    EXPECT_EQ(during.level, HealthLevel::error);
    const auto e = make(DeviceType::quadcopter);
    const auto bad = faulted_run(*e, {{"kind", "invalid_readings"}, {"target", "imu"}});
    const auto imu = on(bad, "/dev-1/imu");
    ASSERT_EQ(imu.size(), 15u);
    for (std::size_t i = 5; i < 10; ++i) {
        EXPECT_EQ(imu[i]->metadata.at("quality"), "invalid");
        EXPECT_DOUBLE_EQ(D(*imu[i], "az"), 156.9);              // stuck at full scale
    }
    EXPECT_EQ(imu[4]->metadata.count("quality"), 0u);
    EXPECT_NEAR(D(*imu[10], "az"), 9.81, 2.0);                   // and back to plausible values
    const auto r = make(DeviceType::rover, {{"environment", "open_field"}});
    const auto cloud = faulted_run(*r, {{"kind", "invalid_readings"}});
    const auto scans = on(cloud, "/dev-1/lidar");
    EXPECT_EQ(scans[6]->metadata.at("quality"), "invalid");
    EXPECT_EQ(I(*scans[6], "point_count"), 32 * 480);            // every ray reports a bogus return
}

TEST(VirtualFaults, TelemetryDelayKeepsMeasurementTimestampsAndOrderAndIsBounded) {
    const auto d = make(DeviceType::quadcopter);
    std::vector<Message> out = run(*d, 5);
    ASSERT_TRUE(d->execute(cmd("inject_fault", {{"kind", "telemetry_delay"}, {"target", "gps"}, {"param", "0.25"}, {"seconds", "0.45"}})).ok);
    std::vector<std::pair<int, std::int64_t>> arrivals;  // (poll index, message timestamp) of every gps message after poll 4
    for (int i = 5; i < 20; ++i) {
        std::vector<Message> step;
        ASSERT_FALSE(d->poll(at(i), step));
        for (const Message& m : step)
            if (m.topic == "/dev-1/gps") arrivals.emplace_back(i, m.timestamp_ns);
    }
    ASSERT_EQ(arrivals.size(), 15u);                          // nothing lost: 5 delayed + 10 normal
    for (std::size_t k = 1; k < arrivals.size(); ++k) EXPECT_GE(arrivals[k].second, arrivals[k - 1].second) << "order preserved";
    for (const auto& [poll, ts] : arrivals) {
        const int measured = static_cast<int>((ts - kNowNs) / kStepNs);
        EXPECT_GE(poll, measured);
        if (measured >= 5 && measured < 10) EXPECT_GE(poll, measured + 3) << "held back at least 250 ms";   // timestamp stays the measurement time
        if (measured >= 12) EXPECT_EQ(poll, measured);      // the backlog has drained: back to real time
    }
    EXPECT_GE(d->stats().sensors.at("gps").delayed, 5u);   // 5 by the fault, plus any newer message queued behind them
    EXPECT_EQ(d->stats().delay_queue, 0u);

    // the hold-back queue is bounded: a long delay at a high rate drops (and counts) the oldest held messages
    const auto fast = make(DeviceType::quadcopter, {{"gps.rate_hz", "1000"}});
    ASSERT_TRUE(fast->execute(cmd("inject_fault", {{"kind", "telemetry_delay"}, {"target", "gps"}, {"param", "30"}, {"seconds", "100"}})).ok);
    std::vector<Message> sink;
    for (int i = 0; i < 400; ++i) ASSERT_FALSE(fast->poll(kNowNs + i * 1'000'000, sink));
    EXPECT_EQ(fast->stats().delay_queue, SimulatedDevice::kMaxDelayQueue);
    EXPECT_EQ(fast->stats().delay_overflow, 400u - SimulatedDevice::kMaxDelayQueue);
}

TEST(VirtualFaults, TelemetryLossIsDeterministicAndPerMessage) {
    const auto run_once = [] {
        const auto d = make(DeviceType::quadcopter, {{"seed", "5"}});
        EXPECT_TRUE(d->execute(cmd("inject_fault", {{"kind", "telemetry_loss"}, {"target", "imu"}, {"param", "0.5"}, {"seconds", "100"}})).ok);
        const auto out = run(*d, 200);
        return std::pair{out, d->stats()};
    };
    const auto [a, sa] = run_once();
    const auto [b, sb] = run_once();
    ASSERT_EQ(a.size(), b.size());
    for (std::size_t i = 0; i < a.size(); ++i) EXPECT_EQ(encode(a[i]), encode(b[i])) << i;     // same schedule, same losses
    const auto lost = sa.sensors.at("imu").lost;
    EXPECT_GT(lost, 70u);
    EXPECT_LT(lost, 130u);
    EXPECT_EQ(sa.sensors.at("imu").emitted + lost, 200u);
    EXPECT_EQ(on(a, "/dev-1/imu").size(), sa.sensors.at("imu").emitted);
    EXPECT_EQ(on(a, "/dev-1/gps").size(), 200u);                                               // other topics untouched
    const auto all = make(DeviceType::quadcopter);
    ASSERT_TRUE(all->execute(cmd("inject_fault", {{"kind", "telemetry_loss"}, {"param", "1"}, {"seconds", "100"}})).ok);
    const auto none = run(*all, 20);
    EXPECT_TRUE(on(none, "/dev-1/gps").empty() && on(none, "/dev-1/imu").empty());
    EXPECT_FALSE(on(none, "/dev-1/status").empty());
}

TEST(VirtualFaults, InjectingAFaultNeverChangesTheNoiseOfOtherSamples) {
    const auto clean = make(DeviceType::quadcopter, {{"seed", "9"}, {"gps.noise_m", "2"}});
    const auto hit = make(DeviceType::quadcopter, {{"seed", "9"}, {"gps.noise_m", "2"}});
    const auto a = run(*clean, 15);
    const auto b = faulted_run(*hit, {{"kind", "sensor_dropout"}, {"target", "gps"}});
    for (const char* topic : {"/dev-1/imu"})
        for (const Message* m : on(b, topic))
            for (const Message* ref : on(a, topic))
                if (ref->timestamp_ns == m->timestamp_ns) EXPECT_EQ(encode(*ref), encode(*m)) << topic;
    for (const Message* m : on(b, "/dev-1/gps"))                   // GPS samples outside the window are byte-identical too
        for (const Message* ref : on(a, "/dev-1/gps"))
            if (ref->timestamp_ns == m->timestamp_ns) EXPECT_EQ(encode(*ref), encode(*m));
}

TEST(VirtualFaults, StatusTopicCarriesFaultsRecoveryAndSensorConfiguration) {
    const auto d = make(DeviceType::quadcopter, {{"seed", "11"}, {"gps.noise_m", "1.5"}});
    const auto out = faulted_run(*d, {{"kind", "gps_loss"}});
    const auto status = on(out, "/dev-1/status");
    ASSERT_GE(status.size(), 3u);                                        // start, fault opens, fault closes (plus the 1 Hz heartbeat)
    for (const Message* m : status) {
        EXPECT_EQ(m->schema, "Generic");
        EXPECT_FALSE(adapters::has_errors(validate(*m)));
        EXPECT_EQ(m->metadata.at("virtual"), "true");
        EXPECT_EQ(m->metadata.at("seed"), "11");
        EXPECT_NE(m->metadata.at("sensor_config").find("gps{"), std::string::npos);
        EXPECT_NE(m->metadata.at("sensor_config").find("noise_m=1.5"), std::string::npos);
    }
    const auto first_with = [&](const std::string& gps_status) -> const Message* {
        for (const Message* m : status)
            if (S(*m, "gps.status") == gps_status) return m;
        return nullptr;
    };
    const Message* during = first_with("no_fix");
    ASSERT_NE(during, nullptr);
    EXPECT_EQ(during->timestamp_ns, at(5));                              // reported at the poll that opened the window
    EXPECT_EQ(S(*during, "health"), "warning");
    EXPECT_EQ(I(*during, "faults_active_count"), 1);
    EXPECT_NE(S(*during, "faults_active").find("gps_loss"), std::string::npos);
    const Message& last = *status.back();
    EXPECT_EQ(S(last, "gps.status"), "ok");                              // recovery is reported as well
    EXPECT_EQ(I(last, "faults_active_count"), 0);
    EXPECT_EQ(S(last, "health"), "ok");
    EXPECT_GT(I(last, "gps.emitted"), 0);
}

TEST(VirtualFaults, RepeatedFaultCyclesAndRestartsLeaveNoResidue) {
    const auto d = make(DeviceType::quadcopter);
    int step = 0;
    std::vector<Message> sink;
    for (int cycle = 0; cycle < 40; ++cycle) {
        const char* kinds[] = {"sensor_dropout", "gps_loss", "telemetry_delay", "telemetry_loss", "invalid_readings"};
        std::map<std::string, std::string> a{{"kind", kinds[cycle % 5]}, {"seconds", "0.25"}};
        if (cycle % 5 == 2) a["param"] = "0.2";
        if (cycle % 5 == 3) a["param"] = "0.5";
        ASSERT_TRUE(d->execute(cmd("inject_fault", a)).ok) << cycle;
        for (int i = 0; i < 5; ++i) ASSERT_FALSE(d->poll(at(step++), sink));
        if (cycle % 7 == 0) ASSERT_TRUE(d->execute(cmd("restart")).ok);
        if (cycle % 11 == 0) ASSERT_TRUE(d->execute(cmd("clear_fault", {{"id", "all"}})).ok);
        sink.clear();
    }
    const auto st = d->stats();
    EXPECT_TRUE(st.faults.empty());
    EXPECT_EQ(st.delay_queue, 0u);
    EXPECT_EQ(st.delay_overflow, 0u);
    EXPECT_EQ(d->health(at(step)).level, HealthLevel::ok);
    std::vector<Message> out;                                           // normal operation: one message per sensor per poll
    for (int i = 0; i < 5; ++i) ASSERT_FALSE(d->poll(at(step + i), out));
    EXPECT_EQ(on(out, "/dev-1/gps").size(), 5u);
    EXPECT_EQ(on(out, "/dev-1/imu").size(), 5u);
    for (const Message* m : on(out, "/dev-1/gps")) EXPECT_EQ(I(*m, "fix_type"), 3);
    // the schedule itself is bounded
    const auto e = make(DeviceType::quadcopter);
    for (std::size_t i = 0; i < kMaxFaults; ++i) ASSERT_TRUE(e->execute(cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "5"}})).ok) << i;
    const auto refused = e->execute(cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "5"}}));
    EXPECT_FALSE(refused.ok);
    EXPECT_NE(refused.message.find("too many"), std::string::npos);
}

TEST(VirtualFaults, SameScheduleAndSeedReproduceTheSameBytesAndRestartResetsTheClock) {
    const auto run_once = [] {
        const auto d = make(DeviceType::rover, {{"seed", "77"}, {"environment", "obstacle_course"}});
        std::vector<Message> out = run(*d, 4);
        EXPECT_TRUE(d->execute(cmd("drive", {{"speed", "1.5"}, {"yaw_rate", "0.2"}})).ok);
        EXPECT_TRUE(d->execute(cmd("inject_fault", {{"kind", "telemetry_loss"}, {"param", "0.5"}, {"seconds", "1"}, {"start_in", "0.3"}})).ok);
        for (int i = 4; i < 20; ++i) EXPECT_FALSE(d->poll(at(i), out));
        std::vector<std::vector<std::byte>> bytes;
        for (const Message& m : out) bytes.push_back(encode(m));
        return bytes;
    };
    EXPECT_EQ(run_once(), run_once());
    const auto d = make(DeviceType::quadcopter);
    (void)run(*d, 30);
    EXPECT_GT(d->stats().sim_time_s, 2.0);
    ASSERT_TRUE(d->execute(cmd("restart")).ok);
    EXPECT_EQ(d->stats().sim_time_s, 0.0);
    EXPECT_EQ(d->stats().restarts, 1u);
    EXPECT_EQ(d->stats().vehicle.mode, "orbit");
    EXPECT_EQ(d->stats().sensors.at("gps").emitted, 0u);
}

// --- commands and communication ------------------------------------------------------------------------------------------
TEST(VirtualComms, CommandsAreValidatedAndAcknowledged) {
    const auto drone = make(DeviceType::quadcopter);
    const auto rover = make(DeviceType::rover);
    struct C {
        SimulatedDevice* dev;
        Command c;
        bool ok;
    };
    const std::vector<C> table = {
        {drone.get(), cmd("stop"), true}, {drone.get(), cmd("start"), true}, {drone.get(), cmd("stop", {{"junk", "1"}}), false},
        {drone.get(), cmd("fly_to_moon"), false}, {drone.get(), cmd("gps_dropout"), false}, {drone.get(), cmd("gps_dropout", {{"seconds", "0"}}), false},
        {drone.get(), cmd("gps_dropout", {{"seconds", "301"}}), false}, {drone.get(), cmd("gps_dropout", {{"seconds", "5"}}), true},
        {drone.get(), cmd("inject_fault"), false}, {drone.get(), cmd("inject_fault", {{"kind", "meteor"}, {"seconds", "1"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "0.01"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "1e9"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "1"}, {"target", "lidar"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "1"}, {"target", "bad name"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "1"}, {"extra", "1"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "sensor_dropout"}, {"seconds", "1"}, {"param", "1"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "telemetry_delay"}, {"seconds", "1"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "telemetry_delay"}, {"seconds", "1"}, {"param", "31"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "telemetry_loss"}, {"seconds", "1"}, {"param", "0"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "telemetry_loss"}, {"seconds", "1"}, {"param", "1.5"}}), false},
        {drone.get(), cmd("inject_fault", {{"kind", "telemetry_loss"}, {"seconds", "1"}, {"param", "nan"}}), false},
        {drone.get(), cmd("clear_fault"), false}, {drone.get(), cmd("clear_fault", {{"id", "abc"}}), false}, {drone.get(), cmd("clear_fault", {{"id", "999"}}), false},
        {drone.get(), cmd("clear_fault", {{"id", "all"}}), true},
        {drone.get(), cmd("drive", {{"speed", "1"}}), false},   // a drone cannot drive
        {drone.get(), cmd("land"), true}, {drone.get(), cmd("land"), false}, {drone.get(), cmd("takeoff"), false}, {drone.get(), cmd("hover"), false},
        {rover.get(), cmd("takeoff"), false},                    // a rover cannot fly
        {rover.get(), cmd("drive"), false}, {rover.get(), cmd("drive", {{"speed", "abc"}}), false}, {rover.get(), cmd("drive", {{"speed", "1"}, {"yaw_rate", "x"}}), false},
        {rover.get(), cmd("drive", {{"speed", "nan"}}), false}, {rover.get(), cmd("drive", {{"speed", "1"}, {"bogus", "1"}}), false},
        {rover.get(), cmd("drive", {{"speed", "1"}, {"yaw_rate", "0.1"}}), true}, {rover.get(), cmd("gps_dropout", {{"seconds", "5"}}), false},
    };
    for (const C& t : table) {
        const CommandResult r = t.dev->execute(t.c);
        EXPECT_EQ(r.ok, t.ok) << t.c.name << ": " << r.message;
        EXPECT_FALSE(r.message.empty()) << t.c.name;              // every outcome, accepted or refused, is acknowledged with text
    }
}

TEST(VirtualComms, SlowSubscribersCannotBlockDevicesAndDropsAreCounted) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, make_detached(DeviceType::rover, {{"lidar.rings", "4"}, {"lidar.h_res_deg", "5"}}, "rover-1")));
    auto strict = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/rover-1/lidar", {2, OverflowPolicy::reject}));
    auto lossy = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/rover-1/lidar", {2, OverflowPolicy::drop_oldest}));
    auto healthy = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/rover-1/lidar", {100, OverflowPolicy::reject}));
    std::size_t pressured = 0;
    for (int i = 0; i < 8; ++i) pressured += e.manager->pump(e.op, at(i)).backpressured;
    EXPECT_EQ(pressured, 6u);                                  // 8 scans, queue of 2, never drained
    EXPECT_EQ(strict->pending(), 2u);
    EXPECT_EQ(strict->rejected(), 6u);
    EXPECT_EQ(lossy->pending(), 2u);
    EXPECT_EQ(lossy->dropped(), 6u);
    EXPECT_EQ(lossy->poll().back().sequence, 8u);              // drop_oldest keeps the newest
    EXPECT_EQ(healthy->poll().size(), 8u);                     // other subscribers receive everything
    EXPECT_EQ(e.registry->peek("rover-1")->state, LifecycleState::active);
}

// --- device management over the Studio protocol --------------------------------------------------------------------------
TEST(VirtualComms, DeviceManagementFramesCreateConfigureFaultRestartAndRemove) {
    Env e;
    gateway::Session op(1, e.op, *e.bus, e.registry.get(), e.manager.get());
    gateway::Session viewer(2, e.viewer, *e.bus, e.registry.get(), e.manager.get());
    gateway::Session stranger(3, e.stranger, *e.bus, e.registry.get(), e.manager.get());
    std::uint64_t rid = 0;
    const auto send = [&](gateway::Session& s, gateway::FrameType t, std::string topic, std::string text = {}, std::string_view body = {}) {
        gateway::Frame f;
        f.type = t;
        f.request_id = ++rid;
        f.topic = std::move(topic);
        f.text = std::move(text);
        f.body = lines(body);
        return s.handle(f);
    };
    using FT = gateway::FrameType;

    // creation: validated, policy-checked, then really attached and streaming
    auto ok = send(op, FT::create_device, "rover-9", "rover", "seed=7\nlidar.rings=8\nenvironment=open_field\n");
    EXPECT_EQ(ok.type, FT::ack) << ok.text;
    EXPECT_EQ(e.registry->peek("rover-9")->state, LifecycleState::active);
    EXPECT_EQ(e.registry->peek("rover-9")->definition.config.at("lidar.rings"), "8");
    EXPECT_EQ(e.registry->peek("rover-9")->definition.metadata.at("virtual"), "true");
    EXPECT_EQ(e.registry->peek("rover-9")->definition.tenant, "farm-a");     // the caller's tenant, never client supplied
    EXPECT_EQ(send(op, FT::create_device, "rover-9", "rover").type, FT::error);   // already exists
    for (const char* bad : {"lidar.rings=0", "environment=moon", "gps.rate_hz=3", "flight.altitude_m=5", "lidar.nonsense=1", "seed=-4", "garbage-line-without-equals", "seed=1\nseed=2"}) {
        const auto r = send(op, FT::create_device, "rover-bad", "rover", std::string(bad) + "\n");
        EXPECT_EQ(r.type, FT::error) << bad;
        EXPECT_FALSE(r.text.empty()) << bad;
        EXPECT_FALSE(e.registry->peek("rover-bad").has_value()) << bad;      // a rejected config registers nothing
    }
    EXPECT_NE(send(op, FT::create_device, "rover-bad", "rover", "lidar.rings=0\n").text.find("lidar.rings"), std::string::npos);   // says which key
    EXPECT_EQ(send(op, FT::create_device, "x", "submarine").type, FT::error);
    EXPECT_EQ(send(op, FT::create_device, "bad id", "rover").type, FT::error);
    EXPECT_EQ(send(viewer, FT::create_device, "rover-v", "rover").type, FT::error);     // viewer: denied
    EXPECT_FALSE(e.registry->peek("rover-v").has_value());
    EXPECT_EQ(send(stranger, FT::create_device, "rover-9", "rover").type, FT::error);   // another tenant cannot take the id

    // configuration, faults, restart over `command` frames
    EXPECT_EQ(send(op, FT::command, "rover-9", "configure", "lidar.rings=4\n").type, FT::ack);
    EXPECT_EQ(e.registry->peek("rover-9")->definition.config.at("lidar.rings"), "4");
    const auto badcfg = send(op, FT::command, "rover-9", "configure", "lidar.rings=0\nseed=3\n");
    EXPECT_EQ(badcfg.type, FT::error);
    EXPECT_EQ(e.registry->peek("rover-9")->definition.config.at("lidar.rings"), "4");  // unchanged
    EXPECT_EQ(send(viewer, FT::command, "rover-9", "configure", "lidar.rings=2\n").type, FT::error);
    EXPECT_EQ(send(op, FT::command, "rover-9", "inject_fault", "kind=lidar_interrupt\nseconds=2\n").type, FT::ack);
    EXPECT_EQ(send(viewer, FT::command, "rover-9", "inject_fault", "kind=lidar_interrupt\nseconds=2\n").type, FT::error);
    (void)e.manager->pump(e.op, at(0));
    EXPECT_EQ(e.registry->peek("rover-9")->health.level, HealthLevel::error);
    EXPECT_EQ(send(op, FT::command, "rover-9", "clear_fault", "id=all\n").type, FT::ack);
    (void)e.manager->pump(e.op, at(1));
    EXPECT_EQ(e.registry->peek("rover-9")->health.level, HealthLevel::ok);
    EXPECT_EQ(send(op, FT::command, "rover-9", "restart").type, FT::ack);
    EXPECT_EQ(send(viewer, FT::command, "rover-9", "restart").type, FT::error);
    EXPECT_EQ(send(op, FT::command, "ghost", "restart").type, FT::error);

    // listing carries what the Studio needs to show a device
    const auto list = send(op, FT::list_devices, "");
    ASSERT_EQ(list.type, FT::devices);
    for (const char* needle : {"\"rover-9\"", "\"virtual\":\"true\"", "\"lidar.rings\":\"4\"", "\"kind\":\"status\"", "\"state\":\"active\""})
        EXPECT_NE(list.text.find(needle), std::string::npos) << needle << "\n" << list.text;
    EXPECT_EQ(send(stranger, FT::list_devices, "").text, "[]");   // tenant isolation

    // removal
    EXPECT_EQ(send(viewer, FT::remove_device, "rover-9").type, FT::error);
    EXPECT_EQ(send(stranger, FT::remove_device, "rover-9").type, FT::error);
    EXPECT_TRUE(e.registry->peek("rover-9").has_value());
    EXPECT_EQ(send(op, FT::remove_device, "rover-9").type, FT::ack);
    EXPECT_FALSE(e.registry->peek("rover-9").has_value());
    EXPECT_EQ(send(op, FT::remove_device, "rover-9").type, FT::error);
    EXPECT_EQ(send(op, FT::command, "rover-9", "stop").type, FT::error);

    // the device limit bounds what one tenant can create
    for (std::size_t i = 0; i < gateway::Session::kMaxDevicesPerTenant; ++i)
        EXPECT_EQ(send(op, FT::create_device, "g" + std::to_string(i), "generic_sensor").type, FT::ack) << i;
    EXPECT_EQ(send(op, FT::create_device, "one-too-many", "generic_sensor").type, FT::error);

    bool saw_denied_create = false, saw_create = false;
    for (const auto& en : e.ledger->entries(0, 20000)) {
        saw_denied_create |= en.actor == "user:viewer" && en.action == "device.register" && en.outcome.rfind("denied", 0) == 0;
        saw_create |= en.actor == "svc:operator" && en.action == "device.register" && en.outcome == "ok";
    }
    EXPECT_TRUE(saw_denied_create) << "a refused creation must be audited";
    EXPECT_TRUE(saw_create);
}

TEST(VirtualComms, MalformedMessagesAndFramesAreRefusedWithoutDisturbingDevices) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, make_detached(DeviceType::quadcopter, {}, "drone-1")));
    gateway::Session op(1, e.op, *e.bus, e.registry.get(), e.manager.get());
    gateway::Frame f;
    f.type = gateway::FrameType::publish;
    f.topic = "/drone-1/gps";
    f.body = lines("this is not an encoded message");
    EXPECT_EQ(op.handle(f).type, gateway::FrameType::error);                         // malformed
    Message spoof = make_gps("drone-1", "/drone-1/gps", "wgs84", at(0), GpsFix{200.0, 0, 0, 3, 4, 1});   // out-of-range latitude
    f.body = encode(spoof);
    EXPECT_EQ(op.handle(f).type, gateway::FrameType::error);                         // schema validation
    f.body = {};
    f.type = static_cast<gateway::FrameType>(28);                                    // unknown frame type
    EXPECT_EQ(op.handle(f).type, gateway::FrameType::error);
    std::vector<std::byte> truncated = gateway::encode(gateway::Frame{gateway::FrameType::create_device, 1, "x", "rover", lines("a=b")});
    for (std::size_t n = 0; n < truncated.size(); ++n) EXPECT_FALSE(gateway::decode_frame(std::span(truncated.data(), n)).has_value());
    EXPECT_TRUE(gateway::decode_frame(truncated).has_value());
    EXPECT_EQ(e.manager->pump(e.op, at(0)).published, 3u);                           // gps, imu, status are unaffected
}


// --- a pump that is mid-poll while its device is removed and created again ----------------------------------------------------------------
namespace {

/// An adapter whose poll() blocks until released, to hold a pump iteration open at exactly the interesting moment.
class GatedAdapter final : public DeviceAdapter {
public:
    GatedAdapter(std::string id, bool fail, bool gated) : id_(std::move(id)), fail_(fail), gated_(gated), gate_(release_.get_future().share()) {}
    [[nodiscard]] std::error_code connect() override { connected_ = true; return {}; }
    void disconnect() override { connected_ = false; }
    [[nodiscard]] bool connected() const override { return connected_; }
    [[nodiscard]] std::error_code poll(std::int64_t now_ns, std::vector<Message>& out) override {
        if (gated_) {
            entered_.set_value();
            gate_.wait();
        }
        if (fail_) return RoboticsErrc::not_active;
        out.push_back(make_scalar(id_, "/" + id_ + "/sensor", "sensor", now_ns, 42.0, "u"));
        return {};
    }
    [[nodiscard]] CommandResult execute(const Command&) override { return {true, "ok"}; }
    [[nodiscard]] adapters::Issues apply_config(const std::map<std::string, std::string>&) override { return {}; }
    [[nodiscard]] DeviceDefinition describe() const override {
        DeviceDefinition d = def(id_);
        return d;
    }
    [[nodiscard]] std::string id() const override { return id_; }
    [[nodiscard]] Health health(std::int64_t now) const override { return {HealthLevel::ok, "gated", now}; }
    std::future<void> entered() { return entered_.get_future(); }
    void release() { release_.set_value(); }

private:
    std::string id_;
    bool fail_, gated_, connected_{false};
    std::promise<void> entered_, release_;
    std::shared_future<void> gate_;
};

}  // namespace

TEST(VirtualDevice, AStalePollOfARemovedDeviceNeverFaultsOrFeedsItsReplacement) {
    for (const bool stale_fails : {true, false}) {
        Env e;
        auto old_adapter = std::make_shared<GatedAdapter>("dev-x", stale_fails, true);
        ASSERT_FALSE(e.manager->attach(e.op, old_adapter));
        auto entered = old_adapter->entered();
        PumpStats stale_stats;
        std::thread pump([&] { stale_stats = e.manager->pump(e.op, at(0)); });   // blocks inside the old adapter's poll()
        ASSERT_EQ(entered.wait_for(std::chrono::seconds(10)), std::future_status::ready);
        ASSERT_FALSE(e.manager->remove(e.op, "dev-x"));                           // the device goes away mid-pump ...
        auto fresh = std::make_shared<GatedAdapter>("dev-x", false, false);
        ASSERT_FALSE(e.manager->attach(e.op, fresh));                            // ... and comes back under the same id
        auto sub = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/dev-x/sensor"));
        old_adapter->release();                                                  // the stale poll now completes (failing, or with a message)
        pump.join();
        EXPECT_EQ(e.registry->peek("dev-x")->state, LifecycleState::active) << "the replacement must not inherit the removed device's fault";
        EXPECT_EQ(stale_stats.faulted, 0u);
        EXPECT_EQ(stale_stats.published, 0u);
        EXPECT_TRUE(sub->poll().empty()) << "a removed device's message must not appear on its replacement's topic";
        const PumpStats next = e.manager->pump(e.op, at(1));
        EXPECT_EQ(next.published, 1u);                                           // the replacement works normally
        const auto got = sub->poll();
        ASSERT_EQ(got.size(), 1u);
        EXPECT_EQ(got[0].timestamp_ns, at(1));
    }
}

}  // namespace blackbox::robotics
