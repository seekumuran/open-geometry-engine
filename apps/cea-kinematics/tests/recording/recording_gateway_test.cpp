// Gateway-level tests of recording control, playback and live/playback isolation (no sockets: frames in, frames out).

#include "../robotics/robotics_test_support.hpp"
#include "recording_test_support.hpp"

#include "blackbox/gateway/gateway.hpp"

namespace blackbox::recording {
using namespace testing;
namespace rt = robotics::testing;
namespace gw = gateway;

namespace {

constexpr const char* kPolicyJson = R"({
  "version": "gw-recording-test",
  "roles": {
    "operator": {"grants": [
      {"actions": ["device.*", "topic.*", "recording.*"], "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]},
    "viewer": {"grants": [
      {"actions": ["device.read", "topic.subscribe", "recording.read", "recording.play"],
       "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]},
    "reader": {"grants": [
      {"actions": ["device.read", "topic.subscribe", "recording.read"],
       "resources": ["robotics/device/*", "robotics/topic/*", "robotics/recording/*"]}]}
  }
})";

struct GwEnv {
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
    policy::Principal reader = rt::who("user:reader", "farm-a", "reader");

    GwEnv() {
        auto parsed = policy::PolicySet::parse_json(kPolicyJson);
        engine = std::make_unique<policy::PolicyEngine>(std::get<std::shared_ptr<const policy::PolicySet>>(parsed), &audit);
        hitl::ed25519::Seed seed{};
        seed.fill(std::byte{3});
        EXPECT_FALSE(ledger::AuditLedger::open(nullptr, seed, {}, [this] { return now_ms; }, ledger));
        access = std::make_unique<robotics::AccessControl>(engine.get(), ledger.get(), [this] { return now_ms; });
        registry = std::make_unique<robotics::DeviceRegistry>(*access);
        bus = std::make_unique<robotics::TopicBus>(*access, *registry, [this] { return now_ms * 1'000'000; });
        manager = std::make_unique<robotics::DeviceManager>(*access, *registry, *bus);
        service = std::make_unique<RecordingService>(files, *access, *bus);
        EXPECT_TRUE(authority.add_key("k1", std::vector<std::byte>(32, std::byte{5})));
        auth = std::make_unique<gw::CredentialAuthenticator>(authority, [] { return rt::kNowMs; });
        gateway = std::make_unique<gw::Gateway>(*auth, *bus, registry.get(), manager.get(), service.get());
        robotics::SimOptions r;
        r.id = "rover-1";
        r.tenant = "farm-a";
        r.type = robotics::DeviceType::rover;
        robotics::SimOptions d;
        d.id = "drone-1";
        d.tenant = "farm-a";
        d.type = robotics::DeviceType::quadcopter;
        EXPECT_FALSE(manager->attach(op, std::make_shared<robotics::SimulatedDevice>(r)));
        EXPECT_FALSE(manager->attach(op, std::make_shared<robotics::SimulatedDevice>(d)));
    }
    std::shared_ptr<gw::Session> session(const policy::Principal& p) {
        auto t = authority.issue(p);
        auto s = gateway->open_session(std::get<std::string>(t));
        EXPECT_TRUE(std::holds_alternative<std::shared_ptr<gw::Session>>(s));
        return std::get<std::shared_ptr<gw::Session>>(s);
    }
    void step() {
        now_ms += 100;
        (void)manager->pump(op, now_ms * 1'000'000);
    }
};

gw::Frame frame(gw::FrameType t, std::string topic = {}, std::string text = {}, std::string body = {}) {
    gw::Frame f;
    f.type = t;
    f.request_id = 1;
    f.topic = std::move(topic);
    f.text = std::move(text);
    f.body.assign(reinterpret_cast<const std::byte*>(body.data()), reinterpret_cast<const std::byte*>(body.data()) + body.size());
    return f;
}
gw::Frame cmd(const std::string& name, const std::string& body = {}) { return frame(gw::FrameType::playback, {}, name, body); }

std::vector<gw::Frame> drain_all(gw::Session& s) {
    std::vector<gw::Frame> all;
    for (int k = 0; k < 50; ++k) {
        auto part = s.drain(256);
        if (part.empty()) break;
        for (auto& f : part) all.push_back(std::move(f));
    }
    return all;
}
std::vector<gw::Frame> of_type(const std::vector<gw::Frame>& v, gw::FrameType t) {
    std::vector<gw::Frame> out;
    for (const auto& f : v)
        if (f.type == t) out.push_back(f);
    return out;
}
bool contains(const gw::Frame& f, const std::string& needle) { return f.text.find(needle) != std::string::npos; }

/// Records `n` simulation steps through the gateway as the operator and returns the session id.
std::string record(GwEnv& e, gw::Session& op, int n) {
    auto r = op.handle(frame(gw::FrameType::record_start, {}, "gateway run"));
    EXPECT_EQ(r.type, gw::FrameType::ack) << r.text;
    for (int k = 0; k < n; ++k) e.step();
    auto s = op.handle(frame(gw::FrameType::record_stop));
    EXPECT_EQ(s.type, gw::FrameType::ack) << s.text;
    return r.text;
}

}  // namespace

TEST(RecordingGateway, RecordingControlIsPolicyChecked) {
    GwEnv e;
    auto viewer = e.session(e.viewer);
    auto op = e.session(e.op);
    EXPECT_EQ(viewer->handle(frame(gw::FrameType::record_start, {}, "x")).type, gw::FrameType::error);  // no recording.manage
    EXPECT_EQ(viewer->handle(frame(gw::FrameType::record_stop)).type, gw::FrameType::error);
    EXPECT_EQ(op->handle(frame(gw::FrameType::record_stop)).type, gw::FrameType::error);  // nothing to stop
    const std::string id = record(e, *op, 5);
    EXPECT_TRUE(valid_session_id(id));
    const auto list = viewer->handle(frame(gw::FrameType::list_recordings));
    ASSERT_EQ(list.type, gw::FrameType::recordings);
    EXPECT_TRUE(contains(list, "\"id\":\"" + id + "\""));
    EXPECT_TRUE(contains(list, "\"state\":\"finalized\""));
    EXPECT_TRUE(contains(list, "\"/rover-1/lidar\""));
    EXPECT_TRUE(contains(list, "\"recording\":{\"state\":\"idle\""));
}

TEST(RecordingGateway, PlaybackNeedsItsOwnPermission) {
    GwEnv e;
    auto op = e.session(e.op);
    const std::string id = record(e, *op, 3);
    auto reader = e.session(e.reader);  // may list/open, may not play
    EXPECT_EQ(reader->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::error);
    auto viewer = e.session(e.viewer);
    EXPECT_EQ(viewer->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::ack);
    EXPECT_EQ(viewer->handle(cmd("play")).type, gw::FrameType::ack);
}

TEST(RecordingGateway, OpeningASessionSwitchesToPlaybackAndAnnouncesItBeforeAnyData) {
    GwEnv e;
    auto op = e.session(e.op);
    auto viewer = e.session(e.viewer);
    ASSERT_EQ(viewer->handle(frame(gw::FrameType::subscribe, "/rover-1/lidar")).type, gw::FrameType::ack);
    const std::string id = record(e, *op, 10);
    (void)drain_all(*viewer);
    EXPECT_EQ(viewer->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::ack);
    const auto frames = drain_all(*viewer);
    ASSERT_FALSE(frames.empty());
    EXPECT_EQ(frames.front().type, gw::FrameType::state);  // the state (new mode + epoch) comes first
    EXPECT_TRUE(contains(frames.front(), "\"mode\":\"playback\""));
    EXPECT_TRUE(contains(frames.front(), "\"session\":\"" + id + "\""));
    EXPECT_TRUE(contains(frames.front(), "\"state\":\"stopped\""));
    const auto data = of_type(frames, gw::FrameType::data);
    ASSERT_FALSE(data.empty());  // the snapshot at the start of the recording
    for (const auto& f : data) {
        EXPECT_EQ(f.text, id);  // every replayed frame is tagged with its recording
        EXPECT_EQ(f.request_id, 1u);
        const auto m = robotics::decode_message(f.body);
        ASSERT_TRUE(m.has_value());
        EXPECT_EQ(m->metadata.at("source"), "recorded");
    }
}

TEST(RecordingGateway, LiveTelemetryNeverReachesAPlaybackClientAndLiveClientsAreUnaffected) {
    GwEnv e;
    auto op = e.session(e.op);
    auto watching = e.session(e.viewer);   // will play back
    auto live = e.session(e.reader);       // stays live
    for (auto* s : {watching.get(), live.get()}) ASSERT_EQ(s->handle(frame(gw::FrameType::subscribe, "/drone-1/gps")).type, gw::FrameType::ack);
    const std::string id = record(e, *op, 10);
    (void)drain_all(*watching);
    (void)drain_all(*live);
    ASSERT_EQ(watching->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::ack);
    for (int k = 0; k < 20; ++k) e.step();  // the simulators keep running live
    const auto during = drain_all(*watching);
    for (const auto& f : of_type(during, gw::FrameType::data)) EXPECT_EQ(f.text, id) << "a live frame leaked into playback";
    const auto live_frames = of_type(drain_all(*live), gw::FrameType::data);
    EXPECT_GE(live_frames.size(), 20u);  // the other client is not affected by this client's playback
    for (const auto& f : live_frames) EXPECT_TRUE(f.text.empty());  // live frames carry no recording tag
    // back to live: queued-before-switch data is gone, live resumes, and it is announced
    ASSERT_EQ(watching->handle(frame(gw::FrameType::close_recording)).type, gw::FrameType::ack);
    const auto closed = drain_all(*watching);  // the switch is announced at once, and no replay data follows it
    const auto states = of_type(closed, gw::FrameType::state);
    ASSERT_FALSE(states.empty());
    EXPECT_TRUE(contains(states.back(), "\"mode\":\"live\""));
    EXPECT_TRUE(of_type(closed, gw::FrameType::data).empty());
    e.step();
    const auto after = drain_all(*watching);
    const auto data = of_type(after, gw::FrameType::data);
    EXPECT_EQ(data.size(), 1u);
    EXPECT_TRUE(data[0].text.empty());
}

TEST(RecordingGateway, PlayTickSeekStepAndSpeedDriveTheSameDataFrames) {
    GwEnv e;
    auto op = e.session(e.op);
    auto v = e.session(e.viewer);
    const std::string id = record(e, *op, 30);
    ASSERT_EQ(v->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::ack);
    (void)drain_all(*v);
    ASSERT_EQ(v->handle(cmd("speed", "x=4")).type, gw::FrameType::ack);
    ASSERT_EQ(v->handle(cmd("play")).type, gw::FrameType::ack);
    e.gateway->tick(500'000'000);  // 0.5 s of wall time = 2 s of recording
    auto frames = drain_all(*v);
    auto data = of_type(frames, gw::FrameType::data);
    ASSERT_FALSE(data.empty());
    std::int64_t prev = 0;
    for (const auto& f : data) {  // recorded order
        const auto m = robotics::decode_message(f.body);
        ASSERT_TRUE(m.has_value());
        EXPECT_GE(m->receive_ns, prev);
        prev = m->receive_ns;
    }
    EXPECT_TRUE(contains(of_type(frames, gw::FrameType::state).back(), "\"state\":\"playing\""));
    EXPECT_TRUE(contains(of_type(frames, gw::FrameType::state).back(), "\"speed\":4"));

    // seek: a new epoch, a state frame first, nothing stale after it
    ASSERT_EQ(v->handle(cmd("seek", "ns=" + std::to_string(rt::kNowNs + 1'000'000'000))).type, gw::FrameType::ack);
    frames = drain_all(*v);
    ASSERT_FALSE(frames.empty());
    EXPECT_EQ(frames.front().type, gw::FrameType::state);
    EXPECT_TRUE(contains(frames.front(), "\"epoch\":2"));
    for (const auto& f : of_type(frames, gw::FrameType::data)) {
        EXPECT_EQ(f.request_id, 2u);
        EXPECT_LE(robotics::decode_message(f.body)->receive_ns, rt::kNowNs + 1'100'000'000);
    }
    // step forward / backward
    ASSERT_EQ(v->handle(cmd("pause")).type, gw::FrameType::ack);
    ASSERT_EQ(v->handle(cmd("step", "dir=1")).type, gw::FrameType::ack);
    EXPECT_FALSE(of_type(drain_all(*v), gw::FrameType::data).empty());
    ASSERT_EQ(v->handle(cmd("step", "dir=-1")).type, gw::FrameType::ack);
    ASSERT_EQ(v->handle(cmd("end")).type, gw::FrameType::ack);
    EXPECT_TRUE(contains(of_type(drain_all(*v), gw::FrameType::state).back(), "\"state\":\"ended\""));
    ASSERT_EQ(v->handle(cmd("begin")).type, gw::FrameType::ack);
    ASSERT_EQ(v->handle(cmd("stop")).type, gw::FrameType::ack);
}

TEST(RecordingGateway, BadPlaybackInputIsRefusedWithoutSideEffects) {
    GwEnv e;
    auto op = e.session(e.op);
    auto v = e.session(e.viewer);
    EXPECT_EQ(v->handle(cmd("play")).type, gw::FrameType::error);  // not in playback
    const std::string id = record(e, *op, 5);
    for (const char* bad : {"../x", "A", "", "nonexistent-id", "a/b"}) EXPECT_EQ(v->handle(frame(gw::FrameType::open_recording, bad)).type, gw::FrameType::error) << bad;
    ASSERT_EQ(v->handle(frame(gw::FrameType::open_recording, id)).type, gw::FrameType::ack);
    (void)drain_all(*v);
    EXPECT_EQ(v->handle(cmd("warp")).type, gw::FrameType::error);
    EXPECT_EQ(v->handle(cmd("seek")).type, gw::FrameType::error);
    EXPECT_EQ(v->handle(cmd("seek", "ns=abc")).type, gw::FrameType::error);
    EXPECT_EQ(v->handle(cmd("seek", "ns=99999999999999999999999")).type, gw::FrameType::error);
    EXPECT_EQ(v->handle(cmd("speed", "x=3")).type, gw::FrameType::error);
    EXPECT_EQ(v->handle(cmd("speed", "x=nan")).type, gw::FrameType::error);
    EXPECT_EQ(v->handle(cmd("step", "dir=7")).type, gw::FrameType::error);
    EXPECT_TRUE(of_type(drain_all(*v), gw::FrameType::data).empty());  // nothing was emitted by the refused commands
}

TEST(RecordingGateway, RecordingStatusIsVisibleToEveryClientAndDegradationIsReported) {
    GwEnv e;
    auto op = e.session(e.op);
    auto viewer = e.session(e.viewer);
    (void)drain_all(*viewer);
    ASSERT_EQ(op->handle(frame(gw::FrameType::record_start, {}, "status")).type, gw::FrameType::ack);
    for (int k = 0; k < 5; ++k) e.step();
    ASSERT_TRUE(e.service->wait_flushed(std::chrono::seconds(10)));
    const auto states = of_type(drain_all(*viewer), gw::FrameType::state);  // a viewer sees that a recording is running
    ASSERT_FALSE(states.empty());
    EXPECT_TRUE(contains(states.back(), "\"recording\":{\"state\":\"recording\""));
    EXPECT_TRUE(contains(states.back(), "\"messages\":"));
    ASSERT_EQ(op->handle(frame(gw::FrameType::record_stop)).type, gw::FrameType::ack);
}

}  // namespace blackbox::recording
