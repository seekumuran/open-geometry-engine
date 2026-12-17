#include "robotics_test_support.hpp"

#include <cstring>

namespace blackbox::robotics {
using namespace testing;

namespace {
SimOptions rover_opt(std::string id = "rover-1") {
    SimOptions o;
    o.id = std::move(id);
    o.tenant = "farm-a";
    o.type = DeviceType::rover;
    return o;
}
SimOptions drone_opt(std::string id = "drone-1") {
    SimOptions o;
    o.id = std::move(id);
    o.tenant = "farm-a";
    o.type = DeviceType::quadcopter;
    return o;
}
}  // namespace

TEST(RoboticsSim, SameSeedGivesIdenticalOutput) {
    auto run = [] {
        SimulatedDevice d(rover_opt());
        EXPECT_FALSE(d.connect());
        std::vector<Message> out;
        for (int i = 0; i < 3; ++i) EXPECT_FALSE(d.poll(kNowNs + i * 200'000'000ll, out));
        std::vector<std::vector<std::byte>> enc;
        for (auto& m : out) enc.push_back(encode(m));
        return enc;
    };
    EXPECT_EQ(run(), run());
}

TEST(RoboticsSim, RoverLidarIsAValidMultiRingScanOfTheStreet) {
    SimulatedDevice d(rover_opt());
    ASSERT_FALSE(d.connect());
    std::vector<Message> out;
    ASSERT_FALSE(d.poll(kNowNs, out));
    ASSERT_EQ(out.size(), 1u);  // the rover has a LiDAR only
    const Message& m = out[0];
    EXPECT_FALSE(adapters::has_errors(validate(m)));
    EXPECT_EQ(m.schema, "PointCloud");
    EXPECT_EQ(m.metadata.at("source"), "simulated");
    EXPECT_EQ(std::get<std::int64_t>(m.fields.at("point_stride")), 16);
    const auto count = static_cast<std::size_t>(std::get<std::int64_t>(m.fields.at("point_count")));
    ASSERT_GT(count, 6000u);              // dense: most rays hit something
    ASSERT_LE(count, 32u * 480u);
    ASSERT_EQ(m.blob->size(), count * 16u);
    std::vector<float> f(count * 4);
    std::memcpy(f.data(), m.blob->data(), m.blob->size());
    std::size_t ground = 0, marking = 0, building = 0, far = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const auto x = static_cast<double>(f[i * 4]), y = static_cast<double>(f[i * 4 + 1]), z = static_cast<double>(f[i * 4 + 2]);
        const auto inten = static_cast<double>(f[i * 4 + 3]);
        EXPECT_LT(std::sqrt(x * x + y * y + z * z), 80.5);
        EXPECT_GT(z, -1.9);               // nothing below the ground plane (sensor is 1.8 m up)
        EXPECT_GE(inten, 0.0);
        EXPECT_LE(inten, 1.0);
        if (std::abs(z + 1.8) < 0.1) {
            ++ground;
            if (inten > 0.7) ++marking;   // retro-reflective lane paint
        }
        if (std::abs(y) > 10.0 && z > 1.0) ++building;
        if (std::sqrt(x * x + y * y) > 40.0) ++far;
    }
    EXPECT_GT(ground, 3000u);
    EXPECT_GT(marking, 20u);              // dashed centre line and edge lines are visible
    EXPECT_GT(building, 500u);            // facades on both sides
    EXPECT_GT(far, 100u);                 // varied depth, not a single ring
}

TEST(RoboticsSim, DroneGpsFollowsCircleAndDropoutIsReported) {
    SimulatedDevice d(drone_opt());
    ASSERT_FALSE(d.connect());
    d.set_gps_dropout(kNowNs + 10'000'000'000, kNowNs + 20'000'000'000);
    std::vector<Message> out;
    ASSERT_FALSE(d.poll(kNowNs, out));
    ASSERT_FALSE(d.poll(kNowNs + 15'000'000'000, out));
    ASSERT_EQ(out.size(), 4u);  // gps + imu per poll
    for (const auto& m : out) EXPECT_FALSE(adapters::has_errors(validate(m))) << m.schema;
    EXPECT_EQ(std::get<std::int64_t>(out[0].fields["fix_type"]), 3);
    EXPECT_EQ(std::get<std::int64_t>(out[2].fields["fix_type"]), 0);  // in dropout window
    EXPECT_EQ(d.health(kNowNs + 15'000'000'000).level, HealthLevel::warning);
    EXPECT_NEAR(std::get<double>(out[0].fields["latitude_deg"]), 12.9716, 0.001);
}

TEST(RoboticsSim, RateLimitConfigAndCommands) {
    SimulatedDevice d(rover_opt());
    std::vector<Message> out;
    EXPECT_TRUE(d.poll(kNowNs, out));  // not connected -> error
    EXPECT_FALSE(d.execute({"stop", {}}).ok);
    ASSERT_FALSE(d.connect());
    EXPECT_FALSE(d.poll(kNowNs, out));
    EXPECT_FALSE(d.poll(kNowNs + 50'000'000, out));  // 10 Hz: too soon
    EXPECT_EQ(out.size(), 1u);
    EXPECT_FALSE(adapters::has_errors(d.apply_config({{"rate_hz", "100"}})));
    EXPECT_FALSE(d.poll(kNowNs + 60'000'000, out));
    EXPECT_EQ(out.size(), 2u);
    EXPECT_TRUE(adapters::has_errors(d.apply_config({{"rate_hz", "-3"}})));
    EXPECT_TRUE(adapters::has_errors(d.apply_config({{"rate_hz", "abc"}})));
    EXPECT_TRUE(adapters::has_errors(d.apply_config({{"bogus", "1"}})));
    EXPECT_TRUE(d.execute({"stop", {}}).ok);
    EXPECT_FALSE(d.poll(kNowNs + 10'000'000'000, out));
    EXPECT_EQ(out.size(), 2u);  // paused
    EXPECT_FALSE(d.execute({"fly_to_moon", {}}).ok);
}

TEST(RoboticsManager, SimulatedDevicesCommunicateEndToEnd) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, std::make_shared<SimulatedDevice>(rover_opt())));
    ASSERT_FALSE(e.manager->attach(e.op, std::make_shared<SimulatedDevice>(drone_opt())));
    EXPECT_EQ(e.registry->peek("rover-1")->state, LifecycleState::active);
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::active);
    EXPECT_EQ(e.bus->topics(e.viewer).size(), 3u);  // lidar, gps, imu

    auto lidar = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/rover-1/lidar"));
    auto gps = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/gps"));
    const PumpStats st = e.manager->pump(e.op, kNowNs);
    EXPECT_EQ(st.published, 3u);
    EXPECT_EQ(st.rejected, 0u);
    ASSERT_EQ(lidar->poll().size(), 1u);
    const auto fixes = gps->poll();
    ASSERT_EQ(fixes.size(), 1u);
    EXPECT_EQ(fixes[0].timestamp_ns, kNowNs);
    EXPECT_EQ(e.registry->peek("rover-1")->health.level, HealthLevel::ok);
}

TEST(RoboticsSim, FaultCommandsAreValidated) {
    SimulatedDevice drone(drone_opt());
    ASSERT_FALSE(drone.connect());
    std::vector<Message> out;
    ASSERT_FALSE(drone.poll(kNowNs, out));
    EXPECT_FALSE(drone.execute({"gps_dropout", {}}).ok);
    EXPECT_FALSE(drone.execute({"gps_dropout", {{"seconds", "0"}}}).ok);
    EXPECT_FALSE(drone.execute({"gps_dropout", {{"seconds", "abc"}}}).ok);
    EXPECT_FALSE(drone.execute({"gps_dropout", {{"seconds", "301"}}}).ok);
    EXPECT_TRUE(drone.execute({"gps_dropout", {{"seconds", "5"}}}).ok);
    ASSERT_FALSE(drone.poll(kNowNs + 1'000'000'000, out));  // the dropout window opens at this poll
    EXPECT_EQ(drone.health(kNowNs + 2'000'000'000).level, HealthLevel::warning);
    EXPECT_EQ(drone.health(kNowNs + 7'000'000'000).level, HealthLevel::ok);
    SimulatedDevice rover(rover_opt());
    ASSERT_FALSE(rover.connect());
    EXPECT_FALSE(rover.execute({"gps_dropout", {{"seconds", "5"}}}).ok);  // no GPS on a rover
    EXPECT_TRUE(rover.execute({"drop_link", {}}).ok);
    EXPECT_FALSE(rover.connected());
}

TEST(RoboticsManager, DroppedLinkCanBeReconnectedWithPolicy) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, std::make_shared<SimulatedDevice>(drone_opt())));
    EXPECT_EQ(e.manager->reconnect(e.op, "drone-1"), RoboticsErrc::invalid_transition);  // not faulted
    auto r = e.manager->command(e.op, "drone-1", {"drop_link", {}});
    ASSERT_TRUE(std::get<CommandResult>(r).ok);
    EXPECT_EQ(e.manager->pump(e.op, kNowNs).faulted, 1u);
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::faulted);
    EXPECT_EQ(e.manager->reconnect(e.viewer, "drone-1"), RoboticsErrc::denied);
    EXPECT_EQ(e.manager->reconnect(e.stranger, "drone-1"), RoboticsErrc::denied);
    ASSERT_FALSE(e.manager->reconnect(e.op, "drone-1"));
    EXPECT_EQ(e.registry->peek("drone-1")->state, LifecycleState::active);
    EXPECT_EQ(e.manager->pump(e.op, kNowNs + 1).published, 2u);
}

TEST(RoboticsManager, TelemetryEntersExistingIngestionPipeline) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, std::make_shared<SimulatedDevice>(drone_opt())));
    auto gps = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/gps"));
    (void)e.manager->pump(e.op, kNowNs);
    const TelemetryAdapter adapter;
    for (const Message& m : gps->poll()) {
        const auto raw = encode(m);
        const auto res = adapter.ingest(std::string_view(reinterpret_cast<const char*>(raw.data()), raw.size()), "sim");
        ASSERT_TRUE(res.ok());
        ASSERT_EQ(res.records.size(), 1u);
        EXPECT_EQ(std::get<std::string>(res.records[0].at("schema")), "GpsFix");
    }
}

TEST(RoboticsManager, ConnectFailureLeavesDeviceRegisteredWithErrorHealth) {
    Env e;
    auto sim = std::make_shared<SimulatedDevice>(rover_opt());
    sim->set_fail_connect(true);
    EXPECT_EQ(e.manager->attach(e.op, sim), RoboticsErrc::device_error);
    const auto rec = e.registry->peek("rover-1");
    ASSERT_TRUE(rec.has_value());
    EXPECT_EQ(rec->state, LifecycleState::registered);
    EXPECT_EQ(rec->health.level, HealthLevel::error);
    sim->set_fail_connect(false);
    EXPECT_FALSE(e.manager->attach(e.op, sim));  // retry succeeds
    EXPECT_EQ(e.registry->peek("rover-1")->state, LifecycleState::active);
}

TEST(RoboticsManager, LinkDropFaultsDeviceAndDetachReturnsToRegistered) {
    Env e;
    auto sim = std::make_shared<SimulatedDevice>(rover_opt());
    ASSERT_FALSE(e.manager->attach(e.op, sim));
    sim->disconnect();
    const PumpStats st = e.manager->pump(e.op, kNowNs);
    EXPECT_EQ(st.faulted, 1u);
    EXPECT_EQ(e.registry->peek("rover-1")->state, LifecycleState::faulted);
    EXPECT_EQ(e.registry->peek("rover-1")->health.level, HealthLevel::error);
    ASSERT_FALSE(e.manager->detach(e.op, "rover-1"));
    EXPECT_EQ(e.registry->peek("rover-1")->state, LifecycleState::registered);
    EXPECT_EQ(e.manager->detach(e.op, "rover-1"), RoboticsErrc::not_found);
}

TEST(RoboticsManager, CommandsAndConfigAreAuthorizedAndAudited) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, std::make_shared<SimulatedDevice>(rover_opt())));
    auto denied = e.manager->command(e.viewer, "rover-1", {"stop", {}});
    ASSERT_TRUE(std::holds_alternative<std::error_code>(denied));
    EXPECT_EQ(std::get<std::error_code>(denied), RoboticsErrc::denied);
    auto cross = e.manager->command(e.stranger, "rover-1", {"stop", {}});
    EXPECT_EQ(std::get<std::error_code>(cross), RoboticsErrc::denied);
    auto ok = e.manager->command(e.op, "rover-1", {"stop", {}});
    ASSERT_TRUE(std::holds_alternative<CommandResult>(ok));
    EXPECT_TRUE(std::get<CommandResult>(ok).ok);
    EXPECT_EQ(e.manager->pump(e.op, kNowNs).published, 0u);  // really stopped

    auto bad = e.manager->configure(e.op, "rover-1", {{"rate_hz", "-1"}});
    ASSERT_TRUE(std::holds_alternative<adapters::Issues>(bad));
    EXPECT_TRUE(adapters::has_errors(std::get<adapters::Issues>(bad)));
    EXPECT_EQ(e.registry->peek("rover-1")->definition.config.at("rate_hz").substr(0, 2), "10");  // unchanged
    auto good = e.manager->configure(e.op, "rover-1", {{"rate_hz", "20"}});
    EXPECT_FALSE(adapters::has_errors(std::get<adapters::Issues>(good)));
    EXPECT_EQ(e.registry->peek("rover-1")->definition.config.at("rate_hz"), "20");

    bool saw_command = false;
    for (const auto& en : e.ledger->entries(0, 1000)) saw_command |= (en.action == "device.command" && en.outcome == "ok:stop");
    EXPECT_TRUE(saw_command);
    EXPECT_TRUE(std::holds_alternative<std::error_code>(e.manager->command(e.op, "ghost", {"stop", {}})));
}

}  // namespace blackbox::robotics
