// Integration tests: real simulators -> topic bus -> recorder -> storage -> reader -> player, with the real policy engine,
// audit ledger and gateway sessions. Deterministic: time only moves when a test advances it.

#include "../robotics/robotics_test_support.hpp"
#include "recording_test_support.hpp"

#include "blackbox/gateway/gateway.hpp"
#include "blackbox/recording/service.hpp"

namespace blackbox::recording {
using namespace testing;
namespace rt = robotics::testing;

namespace {

constexpr const char* kRecPolicy = R"({
  "version": "recording-test",
  "roles": {
    "operator": {"grants": [
      {"actions": ["device.*", "topic.*", "recording.*"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]},
    "viewer": {"grants": [
      {"actions": ["device.read", "topic.subscribe", "recording.read", "recording.play"],
       "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]},
    "nobody": {"grants": [{"actions": ["topic.subscribe"], "resources": ["robotics/topic/*"]}]}
  }
})";

struct RecEnv {
    std::int64_t now_ms{rt::kNowMs};
    std::shared_ptr<const policy::PolicySet> policy_set;
    policy::AuditLog audit_log;
    std::unique_ptr<policy::PolicyEngine> engine;
    std::unique_ptr<ledger::AuditLedger> ledger;
    std::unique_ptr<robotics::AccessControl> access;
    std::unique_ptr<robotics::DeviceRegistry> registry;
    std::unique_ptr<robotics::TopicBus> bus;
    std::unique_ptr<robotics::DeviceManager> manager;
    fs::MemoryFileSystem files;
    std::unique_ptr<RecordingService> service;
    policy::Principal op = rt::who("svc:operator", "farm-a", "operator");
    policy::Principal viewer = rt::who("user:viewer", "farm-a", "viewer");
    policy::Principal nobody = rt::who("user:nobody", "farm-a", "nobody");
    policy::Principal stranger = rt::who("svc:other", "farm-b", "operator");

    explicit RecEnv(RecorderOptions opt = {}) {
        auto parsed = policy::PolicySet::parse_json(kRecPolicy);
        EXPECT_TRUE(std::holds_alternative<std::shared_ptr<const policy::PolicySet>>(parsed));
        policy_set = std::get<std::shared_ptr<const policy::PolicySet>>(parsed);
        engine = std::make_unique<policy::PolicyEngine>(policy_set, &audit_log);
        hitl::ed25519::Seed seed{};
        seed.fill(std::byte{9});
        EXPECT_FALSE(ledger::AuditLedger::open(nullptr, seed, {}, [this] { return now_ms; }, ledger));
        access = std::make_unique<robotics::AccessControl>(engine.get(), ledger.get(), [this] { return now_ms; });
        registry = std::make_unique<robotics::DeviceRegistry>(*access);
        bus = std::make_unique<robotics::TopicBus>(*access, *registry, [this] { return now_ms * 1'000'000; });
        manager = std::make_unique<robotics::DeviceManager>(*access, *registry, *bus);
        service = std::make_unique<RecordingService>(files, *access, *bus, opt);
    }
    void attach(robotics::DeviceType type, const std::string& id, const std::string& tenant = "farm-a") {
        robotics::SimOptions o;
        o.id = id;
        o.tenant = tenant;
        o.type = type;
        const auto& who = tenant == "farm-a" ? op : stranger;
        ASSERT_FALSE(manager->attach(who, std::make_shared<robotics::SimulatedDevice>(o)));
    }
    /// One simulation step: advance the clock 100 ms and pump every device.
    void step(const policy::Principal& who) {
        now_ms += 100;
        (void)manager->pump(who, now_ms * 1'000'000);
    }
    std::vector<std::string> ledger_actions() {
        std::vector<std::string> v;
        for (const auto& e : ledger->entries(0, 100000)) v.push_back(e.actor + " " + e.action + " " + e.outcome);
        return v;
    }
};

std::string normalized(Message m) {  // what must survive a record/replay round trip, minus the replay tags
    m.metadata.erase("source");
    m.metadata.erase("origin_source");
    m.metadata.erase("recording");
    const auto bytes = robotics::encode(m);
    return std::string(reinterpret_cast<const char*>(bytes.data()), bytes.size());
}

}  // namespace

TEST(RecordingService, SimulatorsToDiskAndBackAreIdentical) {
    RecEnv e;
    e.attach(robotics::DeviceType::rover, "rover-1");
    e.attach(robotics::DeviceType::quadcopter, "drone-1");
    // a live subscriber on every topic sees what the recording must contain
    std::vector<std::shared_ptr<robotics::Subscription>> live;
    for (const char* t : {"/rover-1/lidar", "/drone-1/gps", "/drone-1/imu"}) {
        auto s = e.bus->subscribe(e.viewer, t, {10000, robotics::OverflowPolicy::reject});
        live.push_back(std::get<std::shared_ptr<robotics::Subscription>>(s));
    }
    auto started = e.service->start(e.op, "sim run");
    ASSERT_TRUE(std::holds_alternative<std::string>(started));
    const std::string id = std::get<std::string>(started);
    EXPECT_TRUE(valid_session_id(id));
    EXPECT_EQ(e.service->status().state, RecorderState::recording);
    for (int k = 0; k < 40; ++k) e.step(e.op);
    auto stopped = e.service->stop(e.op);
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(stopped));
    const SessionInfo info = std::get<SessionInfo>(stopped);
    EXPECT_EQ(info.dropped, 0u);
    EXPECT_EQ(info.state, SessionState::finalized);

    std::size_t total_live = 0;
    for (auto& s : live) total_live += s->pending();
    EXPECT_GT(total_live, 80u);
    EXPECT_EQ(info.message_count, total_live);  // the recording saw exactly what live clients saw

    auto opened = e.service->open(e.viewer, id);
    ASSERT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(opened));
    Player p(std::get<std::shared_ptr<RecordingReader>>(opened));
    Capture c;
    p.stop(c.sink());  // the first round arrives as the start-of-recording snapshot
    p.set_speed(16.0);
    p.play(c.sink());
    for (int k = 0; k < 400; ++k) p.tick(100'000'000, c.sink());
    EXPECT_EQ(p.status().state, PlayState::ended);
    // after the stop() snapshot, replay + snapshot together cover every message exactly once, in order
    std::map<std::string, std::vector<std::string>> by_topic;
    for (const Message& m : c.messages) {
        EXPECT_EQ(m.metadata.at("source"), "recorded");
        EXPECT_EQ(m.metadata.at("origin_source"), "simulated");
        by_topic[m.topic].push_back(normalized(m));
    }
    for (auto& s : live)
        for (Message& m : s->poll()) {
            auto& v = by_topic[m.topic];
            ASSERT_FALSE(v.empty()) << m.topic;
            // live messages carry source=simulated; compare against the recorded copy field for field
            const std::string want = normalized(m);
            const auto it = std::find(v.begin(), v.end(), want);
            EXPECT_NE(it, v.end()) << "message seq " << m.sequence << " on " << m.topic << " missing from the replay";
        }
}

TEST(RecordingService, OnlyAuthorizedPrincipalsRecordAndOnlyOwnTenantDataIsRecorded) {
    RecEnv e;
    e.attach(robotics::DeviceType::generic_sensor, "s-a");
    e.attach(robotics::DeviceType::generic_sensor, "s-b", "farm-b");
    auto denied = e.service->start(e.viewer, "nope");
    ASSERT_TRUE(std::holds_alternative<std::error_code>(denied));
    EXPECT_EQ(std::get<std::error_code>(denied), robotics::RoboticsErrc::denied);
    EXPECT_FALSE(std::holds_alternative<SessionInfo>(e.service->stop(e.viewer)));
    EXPECT_EQ(e.service->status().state, RecorderState::idle);
    EXPECT_TRUE(e.service->list(e.nobody).empty());  // no recording.read grant: sees nothing

    auto s = e.service->start(e.op, "mine");
    ASSERT_TRUE(std::holds_alternative<std::string>(s));
    e.step(e.op);
    e.step(e.stranger);
    e.step(e.op);
    EXPECT_FALSE(std::holds_alternative<SessionInfo>(e.service->stop(e.stranger)));  // another tenant cannot stop it
    auto done = e.service->stop(e.op);
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(done));
    const auto info = std::get<SessionInfo>(done);
    ASSERT_FALSE(info.topics.empty());
    for (const TopicDef& t : info.topics) EXPECT_EQ(t.device_id, "s-a") << "farm-b telemetry leaked into farm-a's recording";

    // the other tenant neither sees nor opens it
    EXPECT_TRUE(e.service->list(e.stranger).empty());
    auto other = e.service->open(e.stranger, std::get<std::string>(s));
    ASSERT_TRUE(std::holds_alternative<std::error_code>(other));
    EXPECT_EQ(std::get<std::error_code>(other), RecordingErrc::not_found);
    // a viewer may list and open
    EXPECT_EQ(e.service->list(e.viewer).size(), 1u);
    EXPECT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(e.service->open(e.viewer, std::get<std::string>(s))));
    EXPECT_FALSE(e.service->authorize_playback(e.viewer));
    EXPECT_TRUE(e.service->authorize_playback(e.nobody));
}

TEST(RecordingService, EveryMeaningfulOperationIsAudited) {
    RecEnv e;
    e.attach(robotics::DeviceType::generic_sensor, "s-a");
    (void)e.service->start(e.viewer, "x");  // denied: audited as a denial
    auto s = e.service->start(e.op, "x");
    ASSERT_TRUE(std::holds_alternative<std::string>(s));
    e.step(e.op);
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(e.service->stop(e.op)));
    ASSERT_TRUE(std::holds_alternative<std::shared_ptr<RecordingReader>>(e.service->open(e.viewer, std::get<std::string>(s))));
    const auto log = e.ledger_actions();
    const auto has = [&](const std::string& needle) { return std::any_of(log.begin(), log.end(), [&](const std::string& l) { return l.find(needle) != std::string::npos; }); };
    EXPECT_TRUE(has("user:viewer recording.manage denied"));
    EXPECT_TRUE(has("svc:operator recording.start ok"));
    EXPECT_TRUE(has("svc:operator recording.stop ok:"));
    EXPECT_TRUE(has("user:viewer recording.open ok"));
    EXPECT_EQ(e.access->audit_failures(), 0u);
}

TEST(RecordingService, SessionLifecycleRulesAndInputValidation) {
    RecEnv e;
    e.attach(robotics::DeviceType::generic_sensor, "s-a");
    EXPECT_EQ(std::get<std::error_code>(e.service->stop(e.op)), RecordingErrc::not_recording);
    auto s = e.service->start(e.op, std::string("lab\x01\x7f") + "el");
    ASSERT_TRUE(std::holds_alternative<std::string>(s));
    const std::string id = std::get<std::string>(s);
    EXPECT_EQ(std::get<std::error_code>(e.service->start(e.op, "again")), RecordingErrc::already_recording);
    EXPECT_EQ(std::get<std::error_code>(e.service->open(e.op, id)), RecordingErrc::busy);  // not while it is being written
    EXPECT_TRUE(e.service->list(e.op).empty());                                            // and not listed yet
    e.step(e.op);
    auto info = std::get<SessionInfo>(e.service->stop(e.op));
    EXPECT_EQ(info.label, "label");  // control characters stripped
    EXPECT_EQ(e.service->list(e.op).size(), 1u);
    for (const char* bad : {"../../etc/passwd", "a/b", "A", "", "x y", "..", "C:\\evil"})
        EXPECT_EQ(std::get<std::error_code>(e.service->open(e.op, bad)), RecordingErrc::invalid_argument) << bad;
    EXPECT_EQ(std::get<std::error_code>(e.service->open(e.op, "does-not-exist")), RecordingErrc::not_found);
    // two clients share one reader (a real file system holds an exclusive lock per open file)
    auto a = std::get<std::shared_ptr<RecordingReader>>(e.service->open(e.op, id));
    auto b = std::get<std::shared_ptr<RecordingReader>>(e.service->open(e.viewer, id));
    EXPECT_EQ(a.get(), b.get());
    // a second recording gets its own id
    auto s2 = e.service->start(e.op, "second");
    ASSERT_TRUE(std::holds_alternative<std::string>(s2));
    EXPECT_NE(std::get<std::string>(s2), id);
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(e.service->stop(e.op)));
    EXPECT_EQ(e.service->list(e.op).size(), 2u);
}

TEST(RecordingService, RecordingDoesNotBlockTheTelemetryPumpWhenTheDiskStalls) {
    GatedFileSystem gfs;
    RecorderOptions opt;
    opt.max_queue_messages = 8;
    robotics::testing::Env base;  // only for the principals/clock helpers
    policy::AuditLog audit;
    auto parsed = policy::PolicySet::parse_json(kRecPolicy);
    auto engine = std::make_unique<policy::PolicyEngine>(std::get<std::shared_ptr<const policy::PolicySet>>(parsed), &audit);
    std::int64_t now_ms = rt::kNowMs;
    robotics::AccessControl access(engine.get(), nullptr, [&] { return now_ms; });
    robotics::DeviceRegistry registry(access);
    robotics::TopicBus bus(access, registry, [&] { return now_ms * 1'000'000; });
    robotics::DeviceManager manager(access, registry, bus);
    RecordingService svc(gfs, access, bus, opt);
    robotics::SimOptions so;
    so.id = "s-a";
    so.tenant = "farm-a";
    so.type = robotics::DeviceType::generic_sensor;
    ASSERT_FALSE(manager.attach(base.op, std::make_shared<robotics::SimulatedDevice>(so)));
    ASSERT_TRUE(std::holds_alternative<std::string>(svc.start(base.op, "stall")));
    gfs.gate.close();
    robotics::PumpStats total;
    for (int k = 0; k < 60; ++k) {  // the pump keeps running at full speed while the disk is stuck
        now_ms += 100;
        const auto st = manager.pump(base.op, now_ms * 1'000'000);
        total.published += st.published;
    }
    EXPECT_GE(total.published, 50u);
    const RecorderStatus st = svc.status();
    EXPECT_EQ(st.state, RecorderState::degraded);
    EXPECT_GT(st.dropped, 30u);  // loud, not silent
    gfs.gate.open();
    auto done = svc.stop(base.op);
    ASSERT_TRUE(std::holds_alternative<SessionInfo>(done));
    EXPECT_EQ(std::get<SessionInfo>(done).message_count + std::get<SessionInfo>(done).dropped, total.published);
}

}  // namespace blackbox::recording
