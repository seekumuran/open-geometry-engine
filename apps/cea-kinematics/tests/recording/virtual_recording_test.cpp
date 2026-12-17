// Virtual devices through the EXISTING recording system (.cear): record several devices at once, inject faults while
// recording, replay, and switch between live telemetry and playback. No second recorder exists: this drives
// RecordingService / Player / Session exactly as the Studio does. Time moves only when a test steps the simulation.

#include "../geometry/geometry_test_support.hpp"
#include "../robotics/robotics_test_support.hpp"
#include "recording_test_support.hpp"

#include "blackbox/gateway/gateway.hpp"

#include <fstream>
#include <iterator>
#include <set>

namespace blackbox::recording {
using namespace testing;
namespace rt = robotics::testing;
namespace gw = gateway;

namespace {

constexpr const char* kPolicyJson = R"({
  "version": "virtual-recording-test",
  "roles": {
    "operator": {"grants": [
      {"actions": ["device.*", "topic.*", "recording.*"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]},
    "viewer": {"grants": [
      {"actions": ["device.read", "topic.subscribe", "recording.read", "recording.play"],
       "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]}
  }
})";

struct Fleet {
    std::int64_t now_ms{rt::kNowMs};
    policy::AuditLog audit;
    std::unique_ptr<policy::PolicyEngine> engine;
    std::unique_ptr<ledger::AuditLedger> ledger;
    std::unique_ptr<robotics::AccessControl> access;
    std::unique_ptr<robotics::DeviceRegistry> registry;
    std::unique_ptr<robotics::TopicBus> bus;
    std::unique_ptr<robotics::DeviceManager> manager;
    fs::MemoryFileSystem files;
    std::unique_ptr<RecordingService> service;
    policy::CredentialAuthority authority{"k1"};
    std::unique_ptr<gw::CredentialAuthenticator> auth;
    std::unique_ptr<gw::Gateway> gateway;
    policy::Principal op = rt::who("svc:operator", "farm-a", "operator");
    policy::Principal viewer = rt::who("user:viewer", "farm-a", "viewer");
    std::map<std::string, std::shared_ptr<robotics::SimulatedDevice>> devices;

    Fleet() {
        auto parsed = policy::PolicySet::parse_json(kPolicyJson);
        engine = std::make_unique<policy::PolicyEngine>(std::get<std::shared_ptr<const policy::PolicySet>>(parsed), &audit);
        hitl::ed25519::Seed seed{};
        seed.fill(std::byte{4});
        EXPECT_FALSE(ledger::AuditLedger::open(nullptr, seed, {}, [this] { return now_ms; }, ledger));
        access = std::make_unique<robotics::AccessControl>(engine.get(), ledger.get(), [this] { return now_ms; });
        registry = std::make_unique<robotics::DeviceRegistry>(*access);
        bus = std::make_unique<robotics::TopicBus>(*access, *registry, [this] { return now_ms * 1'000'000; });
        manager = std::make_unique<robotics::DeviceManager>(*access, *registry, *bus);
        service = std::make_unique<RecordingService>(files, *access, *bus);
        EXPECT_TRUE(authority.add_key("k1", std::vector<std::byte>(32, std::byte{5})));
        auth = std::make_unique<gw::CredentialAuthenticator>(authority, [] { return rt::kNowMs; });
        gateway = std::make_unique<gw::Gateway>(*auth, *bus, registry.get(), manager.get(), service.get());
    }
    void add(robotics::DeviceType type, const std::string& id, std::map<std::string, std::string> cfg = {}, robotics::GeometryResolver geometry = {}) {
        robotics::VirtualDeviceSpec spec{id, "farm-a", type, std::move(cfg), std::move(geometry)};
        auto r = robotics::create_virtual_device(spec);
        ASSERT_TRUE(r.ok());
        ASSERT_FALSE(manager->attach(op, r.device));
        devices[id] = r.device;
    }
    /// rover-1 (small, fast LiDAR), drone-1 (GPS + IMU, noisy GPS), sensor-1 (scalar).
    void standard_fleet() {
        add(robotics::DeviceType::rover, "rover-1", {{"seed", "21"}, {"lidar.rings", "8"}, {"lidar.h_res_deg", "3"}, {"environment", "street"}});
        add(robotics::DeviceType::quadcopter, "drone-1", {{"seed", "22"}, {"gps.noise_m", "1.5"}, {"imu.accel_bias", "0.1,0,0"}});
        add(robotics::DeviceType::generic_sensor, "sensor-1", {{"seed", "23"}});
    }
    void step() {
        now_ms += 100;
        (void)manager->pump(op, now_ms * 1'000'000);
    }
    std::shared_ptr<gw::Session> session(const policy::Principal& p) {
        auto t = authority.issue(p);
        auto s = gateway->open_session(std::get<std::string>(t));
        EXPECT_TRUE(std::holds_alternative<std::shared_ptr<gw::Session>>(s));
        return std::get<std::shared_ptr<gw::Session>>(s);
    }
    std::vector<std::shared_ptr<robotics::Subscription>> watch_everything() {
        std::vector<std::shared_ptr<robotics::Subscription>> subs;
        for (const auto& t : bus->topics(viewer)) {
            auto s = bus->subscribe(viewer, t.name, {100000, robotics::OverflowPolicy::reject});
            subs.push_back(std::get<std::shared_ptr<robotics::Subscription>>(s));
        }
        return subs;
    }
    std::string start(const char* label) {
        auto r = service->start(op, label);
        EXPECT_TRUE(std::holds_alternative<std::string>(r));
        return std::get<std::string>(r);
    }
    SessionInfo stop() {
        auto r = service->stop(op);
        EXPECT_TRUE(std::holds_alternative<SessionInfo>(r));
        return std::get<SessionInfo>(r);
    }
    robotics::CommandResult command(const std::string& id, const std::string& name, std::map<std::string, std::string> args = {}) {
        auto r = manager->command(op, id, robotics::Command{name, std::move(args)});
        EXPECT_TRUE(std::holds_alternative<robotics::CommandResult>(r));
        return std::get<robotics::CommandResult>(r);
    }
};

std::string normalized(Message m) {  // what must survive a round trip, minus the replay tags
    m.metadata.erase("source");
    m.metadata.erase("origin_source");
    m.metadata.erase("recording");
    const auto bytes = robotics::encode(m);
    return std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

std::vector<Message> replay_all(Fleet& f, const std::string& id) {
    auto opened = f.service->open(f.viewer, id);
    EXPECT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(opened));
    Player p(std::get<std::shared_ptr<RecordingReader>>(opened));
    Capture c;
    p.stop(c.sink());
    p.set_speed(16.0);
    p.play(c.sink());
    for (int k = 0; k < 400 && p.status().state != PlayState::ended; ++k) p.tick(100'000'000, c.sink());
    EXPECT_EQ(p.status().state, PlayState::ended);
    return std::move(c.messages);
}

using ByTopic = std::map<std::string, std::vector<Message>>;
ByTopic group(std::vector<Message> v) {
    ByTopic out;
    for (Message& m : v) out[m.topic].push_back(std::move(m));
    return out;
}
ByTopic live_of(std::vector<std::shared_ptr<robotics::Subscription>>& subs) {
    ByTopic out;
    for (auto& s : subs)
        for (Message& m : s->poll()) out[m.topic].push_back(std::move(m));
    return out;
}

double D(const Message& m, const char* k) { return std::get<double>(m.fields.at(k)); }
std::int64_t I(const Message& m, const char* k) { return std::get<std::int64_t>(m.fields.at(k)); }
std::string S(const Message& m, const char* k) { return std::get<std::string>(m.fields.at(k)); }

/// Replay must equal what live subscribers saw: same messages, same bytes, same order, per topic.
void expect_replay_matches_live(const ByTopic& live, const ByTopic& replay) {
    ASSERT_EQ(live.size(), replay.size());
    for (const auto& [topic, msgs] : live) {
        ASSERT_TRUE(replay.contains(topic)) << topic;
        const auto& r = replay.at(topic);
        ASSERT_EQ(msgs.size(), r.size()) << topic;
        for (std::size_t i = 0; i < msgs.size(); ++i) {
            EXPECT_EQ(normalized(msgs[i]), normalized(r[i])) << topic << " #" << i;
            EXPECT_EQ(r[i].metadata.at("source"), "recorded");
            EXPECT_EQ(r[i].metadata.at("origin_source"), "simulated");
        }
    }
}

}  // namespace

TEST(VirtualRecording, SeveralVirtualDevicesRoundTripThroughTheCearFileByteForByte) {
    Fleet f;
    f.standard_fleet();
    auto subs = f.watch_everything();
    ASSERT_EQ(subs.size(), 7u);  // rover: lidar+status, drone: gps+imu+status, sensor: sensor+status
    const std::string id = f.start("multi-device");
    for (int k = 0; k < 40; ++k) f.step();
    const SessionInfo info = f.stop();
    EXPECT_EQ(info.dropped, 0u);
    EXPECT_EQ(info.state, SessionState::finalized);

    const ByTopic live = live_of(subs);
    const std::vector<Message> flat = replay_all(f, id);
    const ByTopic replay = group(flat);
    expect_replay_matches_live(live, replay);

    // identity: every device and topic is in the recording with its device id and schema
    std::map<std::string, std::string> topic_device, topic_schema;
    for (const TopicDef& t : info.topics) {
        topic_device[t.topic] = t.device_id;
        topic_schema[t.topic] = t.schema;
    }
    EXPECT_EQ(topic_device.at("/rover-1/lidar"), "rover-1");
    EXPECT_EQ(topic_device.at("/drone-1/gps"), "drone-1");
    EXPECT_EQ(topic_device.at("/drone-1/imu"), "drone-1");
    EXPECT_EQ(topic_device.at("/sensor-1/status"), "sensor-1");
    EXPECT_EQ(topic_schema.at("/rover-1/lidar"), "PointCloud");
    EXPECT_EQ(topic_schema.at("/drone-1/gps"), "GpsFix");
    EXPECT_EQ(topic_schema.at("/drone-1/imu"), "Imu");
    EXPECT_EQ(topic_schema.at("/drone-1/status"), "Generic");

    // LiDAR binary payloads survive intact and are really point clouds
    const auto& scans = replay.at("/rover-1/lidar");
    ASSERT_EQ(scans.size(), 40u);
    for (const Message& m : scans) {
        const auto count = static_cast<std::size_t>(I(m, "point_count"));
        EXPECT_GT(count, 100u);
        ASSERT_NE(m.blob, nullptr);
        EXPECT_EQ(m.blob->size(), count * 16u);
        EXPECT_EQ(m.frame_id, "rover_lidar");
        EXPECT_EQ(m.device_id, "rover-1");
    }
    // timestamps and per-topic ordering preserved, no gaps and no duplicates
    for (const char* topic : {"/rover-1/lidar", "/drone-1/gps", "/drone-1/imu", "/sensor-1/sensor", "/drone-1/status"}) {
        const auto& r = replay.at(topic);
        const auto& l = live.at(topic);
        for (std::size_t i = 0; i < r.size(); ++i) {
            EXPECT_EQ(r[i].timestamp_ns, l[i].timestamp_ns) << topic;
            if (i > 0) {
                EXPECT_GT(r[i].timestamp_ns, r[i - 1].timestamp_ns) << topic;
                EXPECT_EQ(r[i].sequence, r[i - 1].sequence + 1) << topic << ": gap or duplicate";
            }
        }
    }
    EXPECT_NEAR(D(replay.at("/drone-1/gps").front(), "latitude_deg"), 12.9716, 0.001);
    EXPECT_NEAR(D(replay.at("/drone-1/imu").back(), "az"), 9.81, 2.0);
    // the whole stream (all devices interleaved) comes back in non-decreasing receive-time order
    for (std::size_t i = 1; i < flat.size(); ++i) ASSERT_GE(flat[i].receive_ns, flat[i - 1].receive_ns) << i;
    // device identity and sensor configuration travel with the recording (status channel)
    const Message& drone_status = replay.at("/drone-1/status").back();
    EXPECT_EQ(drone_status.metadata.at("device_type"), "quadcopter");
    EXPECT_EQ(drone_status.metadata.at("seed"), "22");
    EXPECT_NE(drone_status.metadata.at("sensor_config").find("noise_m=1.5"), std::string::npos);
    EXPECT_NE(drone_status.metadata.at("sensor_config").find("accel_bias=0.1,0,0"), std::string::npos);
    const Message& rover_status = replay.at("/rover-1/status").back();
    EXPECT_EQ(rover_status.metadata.at("environment"), "street");
    EXPECT_NE(rover_status.metadata.at("sensor_config").find("rings=8"), std::string::npos);
    EXPECT_EQ(S(rover_status, "lidar.status"), "ok");
}

TEST(VirtualRecording, FaultsDisconnectsAndRestartsDuringRecordingAreReplayedFaithfully) {
    Fleet f;
    f.standard_fleet();
    auto subs = f.watch_everything();
    const std::string id = f.start("faults");
    const auto T = [](int step) { return rt::kNowNs + (step + 1) * 100'000'000LL; };  // timestamp of simulation step `step`
    for (int k = 0; k < 40; ++k) {
        if (k == 10) EXPECT_TRUE(f.command("drone-1", "inject_fault", {{"kind", "gps_loss"}, {"seconds", "0.45"}}).ok);
        if (k == 15) EXPECT_TRUE(f.command("rover-1", "inject_fault", {{"kind", "lidar_interrupt"}, {"seconds", "0.45"}}).ok);
        if (k == 20) EXPECT_TRUE(f.command("drone-1", "inject_fault", {{"kind", "telemetry_delay"}, {"target", "imu"}, {"param", "0.25"}, {"seconds", "0.45"}}).ok);
        if (k == 25) EXPECT_TRUE(f.command("drone-1", "drop_link").ok);
        if (k == 28) EXPECT_FALSE(f.manager->reconnect(f.op, "drone-1"));
        if (k == 32) EXPECT_FALSE(f.manager->restart(f.op, "rover-1"));
        f.step();
        if (k == 25) EXPECT_EQ(f.registry->peek("drone-1")->state, robotics::LifecycleState::faulted);
    }
    const SessionInfo info = f.stop();
    EXPECT_EQ(info.dropped, 0u);

    const ByTopic live = live_of(subs);
    const ByTopic replay = group(replay_all(f, id));
    expect_replay_matches_live(live, replay);    // the fault-ridden stream is replayed message for message

    // GPS signal loss: 5 consecutive no-fix messages that say so, then fixes again
    int no_fix = 0;
    for (const Message& m : replay.at("/drone-1/gps")) {
        const bool lost = I(m, "fix_type") == 0;
        no_fix += lost;
        EXPECT_EQ(m.metadata.count("quality") != 0, lost);
        if (lost) {
            EXPECT_GE(m.timestamp_ns, T(10));
            EXPECT_LE(m.timestamp_ns, T(14));
        }
    }
    EXPECT_EQ(no_fix, 5);
    // LiDAR interruption: exactly steps 15..19 are missing from the recording
    std::set<std::int64_t> scan_times;
    for (const Message& m : replay.at("/rover-1/lidar")) scan_times.insert(m.timestamp_ns);
    for (int k = 0; k < 40; ++k) EXPECT_EQ(scan_times.contains(T(k)), k < 15 || k >= 20) << "step " << k;
    // device disconnection: nothing from the drone while its link was down (steps 25..27)...
    for (const char* topic : {"/drone-1/gps", "/drone-1/imu", "/drone-1/status"})
        for (const Message& m : replay.at(topic)) EXPECT_FALSE(m.timestamp_ns >= T(25) && m.timestamp_ns <= T(27)) << topic;
    EXPECT_EQ(f.registry->peek("drone-1")->state, robotics::LifecycleState::active);   // ... and it recovered
    // IMU delay: ordering intact, nothing replayed twice
    const auto& imu = replay.at("/drone-1/imu");
    for (std::size_t i = 1; i < imu.size(); ++i) {
        EXPECT_GT(imu[i].timestamp_ns, imu[i - 1].timestamp_ns);
        EXPECT_EQ(imu[i].sequence, imu[i - 1].sequence + 1);
    }
    bool saw_delayed = false;
    for (const Message& m : imu) saw_delayed |= m.metadata.count("delayed_s") != 0;
    EXPECT_TRUE(saw_delayed);
    EXPECT_GT(f.devices.at("drone-1")->stats().sensors.at("imu").delayed, 0u);
    // the status channel tells the whole story, in order: fault, recovery, outage, reconnect, restart
    std::vector<std::string> gps_status, lidar_status;
    for (const Message& m : replay.at("/drone-1/status"))
        if (gps_status.empty() || gps_status.back() != S(m, "gps.status")) gps_status.push_back(S(m, "gps.status"));
    for (const Message& m : replay.at("/rover-1/status"))
        if (lidar_status.empty() || lidar_status.back() != S(m, "lidar.status")) lidar_status.push_back(S(m, "lidar.status"));
    EXPECT_EQ(gps_status, (std::vector<std::string>{"ok", "no_fix", "ok"}));
    EXPECT_EQ(lidar_status, (std::vector<std::string>{"ok", "interrupted", "ok"}));
    const Message& drone_last = replay.at("/drone-1/status").back();
    EXPECT_GE(I(drone_last, "reconnects"), 1);
    EXPECT_EQ(S(drone_last, "health"), "ok");
    const auto& rover_status = replay.at("/rover-1/status");
    EXPECT_EQ(I(rover_status.back(), "restarts"), 1);
    double prev_time = 0;
    bool clock_reset = false;
    for (const Message& m : rover_status) {
        clock_reset |= D(m, "sim_time_s") < prev_time;       // the restart is visible as the simulation clock restarting
        prev_time = D(m, "sim_time_s");
    }
    EXPECT_TRUE(clock_reset);
    EXPECT_EQ(f.registry->peek("rover-1")->health.level, robotics::HealthLevel::ok);
}

TEST(VirtualRecording, StudioSessionsSwitchBetweenLiveSimulationAndRecordedPlaybackWithFaults) {
    Fleet f;
    f.standard_fleet();
    auto op = f.session(f.op);
    auto studio = f.session(f.viewer);
    const auto frame = [](gw::FrameType t, std::string topic = {}, std::string text = {}) {
        gw::Frame fr;
        fr.type = t;
        fr.request_id = 1;
        fr.topic = std::move(topic);
        fr.text = std::move(text);
        return fr;
    };
    const auto drain_data = [&](gw::Session& s) {
        std::vector<std::pair<gw::Frame, Message>> out;
        for (int k = 0; k < 50; ++k) {
            auto part = s.drain(256);
            if (part.empty()) break;
            for (auto& fr : part)
                if (fr.type == gw::FrameType::data) {
                    auto m = robotics::decode_message(fr.body);
                    EXPECT_TRUE(m.has_value());
                    if (m) out.emplace_back(std::move(fr), std::move(*m));
                }
        }
        return out;
    };
    for (const char* t : {"/drone-1/gps", "/drone-1/status", "/rover-1/lidar"}) ASSERT_EQ(studio->handle(frame(gw::FrameType::subscribe, t)).type, gw::FrameType::ack);

    // record a session containing a GPS loss and its recovery
    const auto started = op->handle(frame(gw::FrameType::record_start, {}, "fault demo"));
    ASSERT_EQ(started.type, gw::FrameType::ack) << started.text;
    const std::string id = started.text;
    for (int k = 0; k < 30; ++k) {
        if (k == 10) EXPECT_TRUE(f.command("drone-1", "gps_dropout", {{"seconds", "1"}}).ok);
        f.step();
    }
    ASSERT_EQ(op->handle(frame(gw::FrameType::record_stop)).type, gw::FrameType::ack);
    const auto live_before = drain_data(*studio);
    ASSERT_FALSE(live_before.empty());
    for (const auto& [fr, m] : live_before) {
        EXPECT_TRUE(fr.text.empty());                       // live frames carry no recording tag
        EXPECT_EQ(m.metadata.at("source"), "simulated");
    }

    // switch to playback: only recorded data arrives, including the recorded fault
    ASSERT_EQ(studio->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::ack);
    (void)drain_data(*studio);
    ASSERT_EQ(studio->handle(frame(gw::FrameType::playback, {}, "play")).type, gw::FrameType::ack);
    std::vector<Message> played;
    for (int k = 0; k < 80; ++k) {
        f.step();                                           // the live simulation keeps running underneath
        studio->tick_playback(100'000'000);
        for (auto& [fr, m] : drain_data(*studio)) {
            EXPECT_EQ(fr.text, id) << "a live frame leaked into playback";
            EXPECT_EQ(m.metadata.at("source"), "recorded");
            played.push_back(std::move(m));
        }
    }
    int no_fix = 0;
    std::set<std::string> gps_states;
    for (const Message& m : played) {
        if (m.topic == "/drone-1/gps" && I(m, "fix_type") == 0) {
            ++no_fix;
            EXPECT_EQ(m.metadata.at("quality"), "no_fix");
        }
        if (m.topic == "/drone-1/status") gps_states.insert(S(m, "gps.status"));
    }
    EXPECT_GE(no_fix, 8);                                   // 1 s of loss at 10 Hz
    EXPECT_TRUE(gps_states.contains("no_fix") && gps_states.contains("ok"));

    // back to live: playback data stops, live resumes and a fault injected NOW reaches the same client
    ASSERT_EQ(studio->handle(frame(gw::FrameType::close_recording)).type, gw::FrameType::ack);
    (void)drain_data(*studio);
    f.step();
    const auto resumed = drain_data(*studio);
    ASSERT_FALSE(resumed.empty());
    for (const auto& [fr, m] : resumed) {
        EXPECT_TRUE(fr.text.empty());
        EXPECT_EQ(m.metadata.at("source"), "simulated");
    }
    EXPECT_TRUE(f.command("drone-1", "gps_dropout", {{"seconds", "1"}}).ok);
    f.step();
    bool live_loss = false;
    for (const auto& [fr, m] : drain_data(*studio)) live_loss |= m.topic == "/drone-1/gps" && I(m, "fix_type") == 0;
    EXPECT_TRUE(live_loss);
}

TEST(VirtualRecording, RecordingTenantRulesApplyToVirtualDevicesToo) {
    Fleet f;
    f.standard_fleet();
    robotics::VirtualDeviceSpec other{"farm-b-rover", "farm-b", robotics::DeviceType::rover, {{"lidar.rings", "4"}, {"lidar.h_res_deg", "10"}}};
    auto made = robotics::create_virtual_device(other);
    ASSERT_TRUE(made.ok());
    const policy::Principal stranger = rt::who("svc:other", "farm-b", "operator");
    ASSERT_FALSE(f.manager->attach(stranger, made.device));
    const std::string id = f.start("tenant");
    for (int k = 0; k < 10; ++k) {
        f.now_ms += 100;
        (void)f.manager->pump(f.op, f.now_ms * 1'000'000);
        (void)f.manager->pump(stranger, f.now_ms * 1'000'000);
    }
    const SessionInfo info = f.stop();
    for (const TopicDef& t : info.topics) EXPECT_NE(t.device_id, "farm-b-rover") << "another tenant's virtual device leaked into the recording";
    EXPECT_TRUE(std::holds_alternative<std::error_code>(f.service->open(stranger, id)));
}

}  // namespace blackbox::recording

namespace blackbox::recording {
namespace gt = geometry::testing;

TEST(MeshRecording, ARoverWithImportedGeometryRecordsAndReplaysByteForByteAndTheMeshSurvivesAnySeek) {
    Fleet f;
    const auto wall = gt::box_mesh(10, -2, 0, 10.5, 2, 3);
    f.add(robotics::DeviceType::rover, "rover-1", {{"seed", "41"}, {"environment", "empty"}, {"environment.mesh", "wall"}, {"lidar.rings", "4"}, {"lidar.h_res_deg", "30"}},
          [&](const std::string& name) { robotics::ResolvedGeometry g; g.mesh = wall; g.name = name; return g; });
    f.add(robotics::DeviceType::quadcopter, "drone-1", {{"seed", "42"}});
    auto subs = f.watch_everything();
    const std::string id = f.start("mesh");
    for (int k = 0; k < 300; ++k) f.step();                                     // 30 s: the mesh goes out at 0 s, 10 s and 20 s
    const SessionInfo info = f.stop();
    EXPECT_EQ(info.dropped, 0u);
    const ByTopic live = live_of(subs);
    const ByTopic replay = group(replay_all(f, id));
    expect_replay_matches_live(live, replay);                                    // the mesh topic included, byte for byte
    ASSERT_TRUE(replay.contains("/rover-1/environment"));
    const auto& meshes = replay.at("/rover-1/environment");
    ASSERT_EQ(meshes.size(), 3u);
    std::string schema;
    for (const TopicDef& t : info.topics)
        if (t.topic == "/rover-1/environment") schema = t.schema;
    EXPECT_EQ(schema, "TriangleMesh");                                          // an ordinary topic of an ordinary recording: no new format
    for (const robotics::Message& m : meshes) {
        const auto decoded = robotics::decode_triangle_mesh(m);
        ASSERT_TRUE(decoded.ok()) << decoded.error.message;
        EXPECT_EQ(decoded.mesh->content_hash(), wall->content_hash());
    }
    EXPECT_EQ(I(replay.at("/rover-1/status").back(), "geometry_published"), 3);
    EXPECT_EQ(replay.at("/rover-1/status").back().metadata.at("environment_mesh"), "wall:" + wall->content_hash());

    // seeking: a viewer that jumps anywhere in the recording gets the mesh with the snapshot, never an empty scene
    auto opened = f.service->open(f.viewer, id);
    ASSERT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(opened));
    Player p(std::get<std::shared_ptr<RecordingReader>>(opened));
    const std::int64_t start = p.status().start_ns;
    for (const double seconds : {0.5, 5.0, 12.0, 25.0, 29.9}) {
        Capture c;
        p.seek(start + static_cast<std::int64_t>(seconds * 1e9), c.sink());
        int meshes_in_snapshot = 0;
        for (const robotics::Message& m : c.messages)
            if (m.topic == "/rover-1/environment") {
                ++meshes_in_snapshot;
                EXPECT_EQ(std::get<std::string>(m.fields.at("content_hash")), wall->content_hash()) << "seek " << seconds;
                EXPECT_LE(m.receive_ns, start + static_cast<std::int64_t>(seconds * 1e9)) << "the snapshot never shows the future";
            }
        EXPECT_EQ(meshes_in_snapshot, 1) << "seek to " << seconds << " s must restore exactly the latest mesh";
    }
    // seeking back and forth neither duplicates nor drops it (each seek is a fresh epoch)
    Capture again;
    p.seek(start + 12'000'000'000, again.sink());
    p.seek(start + 3'000'000'000, again.sink());
    EXPECT_GE(p.status().epoch, 2u);
}

TEST(MeshRecording, RecordingsWithAndWithoutGeometryUseTheSameFormatAndBothOpen) {
    // The recorder was not changed for geometry: format version 1, the same header, mesh topics are ordinary messages. Sessions recorded
    // by an application that has never heard of TriangleMesh (no mesh topic at all) open exactly as before, next to one that has.
    Fleet old_style;
    old_style.standard_fleet();                                                  // no geometry anywhere: what every M4/M5 recording looks like
    const std::string old_id = old_style.start("without mesh");
    for (int k = 0; k < 40; ++k) old_style.step();
    const SessionInfo old_info = old_style.stop();
    for (const TopicDef& t : old_info.topics) EXPECT_NE(t.schema, "TriangleMesh");
    const auto old_replay = group(replay_all(old_style, old_id));
    EXPECT_FALSE(old_replay.empty());
    EXPECT_FALSE(old_replay.contains("/rover-1/environment"));

    Fleet fresh;
    fresh.add(robotics::DeviceType::rover, "rover-1", {{"environment", "empty"}, {"environment.mesh", "wall"}, {"lidar.rings", "2"}, {"lidar.h_res_deg", "45"}},
              [&](const std::string&) { robotics::ResolvedGeometry g; g.mesh = gt::box_mesh(10, -2, 0, 10.5, 2, 3); g.name = "wall"; return g; });
    const std::string new_id = fresh.start("with mesh");
    for (int k = 0; k < 40; ++k) fresh.step();
    const SessionInfo new_info = fresh.stop();
    EXPECT_EQ(old_info.state, SessionState::finalized);
    EXPECT_EQ(new_info.state, SessionState::finalized);
    EXPECT_EQ(old_info.version, new_info.version);
    EXPECT_EQ(old_info.version, kFormatVersion);
    EXPECT_FALSE(group(replay_all(fresh, new_id)).empty());
}

}  // namespace blackbox::recording

namespace blackbox::recording {
using namespace testing;

// A genuine historical recording: tests/recording/fixtures/m5_2585a27.cear was written by the M5 commit (2585a27) -- the code
// before any geometry work existed -- from a rover (LiDAR 2 rings, 30 degree step, street) and a scalar sensor, 20 steps of 100 ms
// on the fixed test clock. The expectations below were produced by M5's own player from that same file, not by this tree.
TEST(MeshRecording, ARecordingWrittenByTheM5CommitOpensAndPlaysBackExactlyAsItDidThen) {
    constexpr const char* kName = "rec-20261204-100000-000.cear";
    std::vector<std::byte> bytes;
    {
        std::ifstream in(std::string(CEA_RECORDING_FIXTURES) + "/m5_2585a27.cear", std::ios::binary);
        ASSERT_TRUE(in.good()) << "missing fixture";
        const std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        for (char c : raw) bytes.push_back(static_cast<std::byte>(c));
    }
    ASSERT_EQ(bytes.size(), 20325u);

    Fleet f;
    std::shared_ptr<storage::LogStorage> file;
    ASSERT_FALSE(f.files.open(kName, true, file));
    ASSERT_FALSE(file->write_at(0, bytes));

    auto opened = f.service->open(f.viewer, "rec-20261204-100000-000");
    ASSERT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(opened));
    const SessionInfo info = std::get<std::shared_ptr<RecordingReader>>(opened)->info();
    EXPECT_EQ(info.version, 1);
    EXPECT_EQ(info.version, kFormatVersion);
    EXPECT_EQ(info.state, SessionState::finalized);
    EXPECT_EQ(info.start_ns, 1796378400100000000);
    EXPECT_EQ(info.end_ns, 1796378402000000000);
    for (const TopicDef& t : info.topics) EXPECT_NE(t.schema, "TriangleMesh");

    struct Expect { const char* topic; std::size_t count; std::int64_t first, last; std::uint64_t fnv; };
    const Expect expected[] = {
        {"/rover-1/lidar", 20, 1796378400100000000, 1796378402000000000, 13572868247327862136ull},
        {"/rover-1/status", 2, 1796378400100000000, 1796378401100000000, 7668360191370629728ull},
        {"/sensor-1/sensor", 20, 1796378400100000000, 1796378402000000000, 6328629937803940256ull},
        {"/sensor-1/status", 2, 1796378400100000000, 1796378401100000000, 4617527770577495180ull},
    };
    const ByTopic replay = group(replay_all(f, "rec-20261204-100000-000"));
    ASSERT_EQ(replay.size(), 4u);
    for (const Expect& e : expected) {
        ASSERT_TRUE(replay.contains(e.topic)) << e.topic;
        const auto& v = replay.at(e.topic);
        ASSERT_EQ(v.size(), e.count) << e.topic;
        EXPECT_EQ(v.front().receive_ns, e.first) << e.topic;
        EXPECT_EQ(v.back().receive_ns, e.last) << e.topic;
        std::uint64_t h = 1469598103934665603ull;  // FNV-1a over the normalised message bytes, as M5 computed it
        for (const Message& m : v)
            for (char c : normalized(m)) { h ^= static_cast<unsigned char>(c); h *= 1099511628211ull; }
        EXPECT_EQ(h, e.fnv) << e.topic << ": a message decodes differently from how M5 decoded it";
    }

    // seeking one second in restores the same snapshot M5's player produced (one bulky cloud, ordinary topics' history)
    auto again = f.service->open(f.viewer, "rec-20261204-100000-000");
    Player p(std::get<std::shared_ptr<RecordingReader>>(again));
    Capture c;
    p.seek(info.start_ns + 1'000'000'000, c.sink());
    std::map<std::string, std::pair<int, std::uint64_t>> snap;
    for (const Message& m : c.messages) { auto& e = snap[m.topic]; ++e.first; e.second = m.sequence; }
    ASSERT_EQ(snap.size(), 4u);
    EXPECT_EQ(snap["/rover-1/lidar"], (std::pair<int, std::uint64_t>{1, 11}));
    EXPECT_EQ(snap["/rover-1/status"], (std::pair<int, std::uint64_t>{2, 2}));
    EXPECT_EQ(snap["/sensor-1/sensor"], (std::pair<int, std::uint64_t>{11, 11}));
    EXPECT_EQ(snap["/sensor-1/status"], (std::pair<int, std::uint64_t>{2, 2}));
}

}  // namespace blackbox::recording

// ---- Intelligence through the existing gateway: tenant and policy boundaries, and no interference with recording / playback ----
namespace blackbox::recording {
using namespace testing;
namespace {
gw::Frame analyze_req(std::uint64_t id, std::string text, std::string topic = {}) {
    gw::Frame f;
    f.type = gw::FrameType::analyze;
    f.request_id = id;
    f.text = std::move(text);
    f.topic = std::move(topic);
    return f;
}
std::uint64_t first_u64(const std::string& json, const std::string& key) {
    const auto p = json.find("\"" + key + "\":");
    return p == std::string::npos ? ~0ull : std::stoull(json.substr(p + key.size() + 3));
}
}  // namespace

TEST(IntelligenceGateway, LiveAnalysisIsTenantIsolatedAndRecordingAnalysisEnforcesPolicyAndTenant) {
    Fleet f;
    f.standard_fleet();
    auto op = f.session(f.op);
    auto other = f.session(rt::who("svc:other", "farm-b", "operator"));
    ASSERT_EQ(op->handle(analyze_req(1, "live")).type, gw::FrameType::analysis);  // first call subscribes
    ASSERT_EQ(other->handle(analyze_req(1, "live")).type, gw::FrameType::analysis);
    for (int k = 0; k < 30; ++k) f.step();

    const gw::Frame mine = op->handle(analyze_req(2, "live"));
    ASSERT_EQ(mine.type, gw::FrameType::analysis);
    EXPECT_EQ(mine.request_id, 2u);
    EXPECT_NE(mine.text.find("\"mode\":\"live\""), std::string::npos);
    EXPECT_NE(mine.text.find("\"source\":\"farm-a\""), std::string::npos);
    EXPECT_NE(mine.text.find("/rover-1/lidar"), std::string::npos);
    EXPECT_NE(mine.text.find("lidar.points"), std::string::npos);
    EXPECT_GE(first_u64(mine.text, "messages"), 100u);

    const gw::Frame theirs = other->handle(analyze_req(2, "live"));  // another tenant: sees none of farm-a's devices
    ASSERT_EQ(theirs.type, gw::FrameType::analysis);
    EXPECT_EQ(theirs.text.find("rover-1"), std::string::npos);
    EXPECT_EQ(theirs.text.find("drone-1"), std::string::npos);
    EXPECT_EQ(first_u64(theirs.text, "messages"), 0u);

    const std::string id = f.start("analysis");
    for (int k = 0; k < 40; ++k) f.step();
    (void)f.stop();
    const gw::Frame rec = op->handle(analyze_req(3, "recording", id));
    ASSERT_EQ(rec.type, gw::FrameType::analysis);
    EXPECT_NE(rec.text.find("\"mode\":\"recording\""), std::string::npos);
    EXPECT_NE(rec.text.find("\"source\":\"" + id + "\""), std::string::npos);
    EXPECT_GE(first_u64(rec.text, "messages_read"), 150u);
    EXPECT_EQ(first_u64(rec.text, "read_errors"), 0u);
    EXPECT_EQ(f.session(f.viewer)->handle(analyze_req(4, "recording", id)).type, gw::FrameType::analysis);  // recording.read is enough

    EXPECT_EQ(other->handle(analyze_req(5, "recording", id)).type, gw::FrameType::error);  // farm-a's session does not exist for farm-b
    EXPECT_EQ(f.session(rt::who("user:nobody", "farm-a", "nobody"))->handle(analyze_req(6, "recording", id)).type, gw::FrameType::error);  // no grant
    EXPECT_EQ(op->handle(analyze_req(7, "recording", "../secret")).type, gw::FrameType::error);
    EXPECT_EQ(op->handle(analyze_req(8, "recording", "rec-does-not-exist")).type, gw::FrameType::error);
    EXPECT_EQ(op->handle(analyze_req(9, "sideways")).type, gw::FrameType::error);
}

TEST(IntelligenceGateway, AnalysisDoesNotChangeWhatIsRecordedAndLiveAnalysisIgnoresPlayback) {
    auto run = [](bool with_analysis, std::vector<std::string>& recorded_bytes, std::uint64_t& dropped, std::uint64_t& count) {
        Fleet f;
        f.standard_fleet();
        auto op = f.session(f.op);
        if (with_analysis) (void)op->handle(analyze_req(1, "live"));
        const std::string id = f.start("impact");
        for (int k = 0; k < 40; ++k) {
            f.step();
            if (with_analysis) {
                (void)op->handle(analyze_req(2, "live"));
                (void)op->drain();
            }
        }
        const SessionInfo info = f.stop();
        dropped = info.dropped;
        count = info.message_count;
        for (const Message& m : replay_all(f, id)) recorded_bytes.push_back(normalized(m));
    };
    std::vector<std::string> plain, analysed;
    std::uint64_t d1 = 0, d2 = 0, c1 = 0, c2 = 0;
    run(false, plain, d1, c1);
    run(true, analysed, d2, c2);
    EXPECT_EQ(d1, 0u);
    EXPECT_EQ(d2, 0u);
    EXPECT_EQ(c1, c2);
    EXPECT_EQ(plain, analysed);  // byte-identical recordings with and without analysis running beside them

    // while a session replays a recording, live analysis keeps reporting live data only
    Fleet f;
    f.standard_fleet();
    const std::string id = f.start("pb");
    for (int k = 0; k < 20; ++k) f.step();
    (void)f.stop();
    auto op = f.session(f.op);
    (void)op->handle(analyze_req(1, "live"));
    gw::Frame open;
    open.type = gw::FrameType::open_recording;
    open.request_id = 2;
    open.topic = id;
    ASSERT_EQ(op->handle(open).type, gw::FrameType::ack);
    const std::uint64_t before = first_u64(op->handle(analyze_req(3, "live")).text, "messages");
    for (int k = 0; k < 10; ++k) f.step();
    const gw::Frame during = op->handle(analyze_req(4, "live"));
    EXPECT_NE(during.text.find("\"mode\":\"live\""), std::string::npos);
    EXPECT_GT(first_u64(during.text, "messages"), before);
    EXPECT_EQ(op->handle(analyze_req(5, "recording", id)).type, gw::FrameType::analysis);  // analysing the replayed session works too
}

}  // namespace blackbox::recording
