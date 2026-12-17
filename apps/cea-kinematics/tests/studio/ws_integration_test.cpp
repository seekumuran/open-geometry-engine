// End-to-end tests of the Studio transport: a real IXWebSocket client talks to a real
// WsTransport over loopback, backed by the full DevStack (policy, ledger, registry, bus, simulators).
// Synchronisation is event-based (condition variable with a generous upper bound), not sleeps.

#include "dev_stack.hpp"
#include "ws_transport.hpp"

#include <gtest/gtest.h>
#include <ixwebsocket/IXNetSystem.h>
#include <ixwebsocket/IXWebSocket.h>

#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cstring>
#include <deque>
#include <filesystem>
#include <random>
#include <mutex>
#include <thread>

namespace {

using namespace std::chrono_literals;
namespace gw = blackbox::gateway;
namespace rb = blackbox::robotics;
constexpr const char* kOrigin = "http://localhost:5173";
constexpr auto kBound = 15s;

class Client {
public:
    Client(int port, const std::string& origin = kOrigin) {
        ws_.setUrl("ws://127.0.0.1:" + std::to_string(port) + "/");
        ws_.setExtraHeaders({{"Origin", origin}});
        ws_.disableAutomaticReconnection();
        ws_.setOnMessageCallback([this](const ix::WebSocketMessagePtr& m) {
            const std::lock_guard lock(mutex_);
            if (m->type == ix::WebSocketMessageType::Open) opened_ = true;
            if (m->type == ix::WebSocketMessageType::Close || m->type == ix::WebSocketMessageType::Error) closed_ = true;
            if (m->type == ix::WebSocketMessageType::Message && m->binary) {
                if (auto f = gw::decode_frame(std::as_bytes(std::span(m->str.data(), m->str.size())))) frames_.push_back(*f);
            }
            cv_.notify_all();
        });
        ws_.start();
    }
    ~Client() { ws_.stop(); }

    bool wait_open() { return wait([&] { return opened_ || closed_; }) && opened_; }
    bool wait_closed() { return wait([&] { return closed_; }); }
    void send(const gw::Frame& f) {
        const auto b = gw::encode(f);
        (void)ws_.sendBinary(std::string(reinterpret_cast<const char*>(b.data()), b.size()));
    }
    void send_raw_binary(const std::string& s) { (void)ws_.sendBinary(s); }
    void send_text(const std::string& s) { (void)ws_.sendText(s); }
    /// Next frame of any type, or nullopt on timeout/close.
    std::optional<gw::Frame> next() {
        std::unique_lock lock(mutex_);
        cv_.wait_for(lock, kBound, [&] { return !frames_.empty() || closed_; });
        if (frames_.empty()) return std::nullopt;
        auto f = frames_.front();
        frames_.pop_front();
        return f;
    }
    /// Skips frames until one of `type` arrives.
    std::optional<gw::Frame> next_of(gw::FrameType type) {
        const auto deadline = std::chrono::steady_clock::now() + kBound;  // periodic `state` frames must not keep this waiting forever
        while (std::chrono::steady_clock::now() < deadline) {
            auto f = next();
            if (!f) break;
            if (f->type == type) return f;
        }
        return std::nullopt;
    }
    std::optional<gw::Frame> request(gw::Frame f, std::uint64_t id) {
        f.request_id = id;
        send(f);
        std::unique_lock lock(mutex_);
        const auto is_reply = [&](const gw::Frame& r) { return r.request_id == id && r.type != gw::FrameType::data && r.type != gw::FrameType::state; };
        std::optional<gw::Frame> reply;
        cv_.wait_for(lock, kBound, [&] {
            for (auto it = frames_.begin(); it != frames_.end(); ++it)
                if (is_reply(*it)) {
                    reply = *it;
                    frames_.erase(it);  // only the reply is consumed: data and state frames stay queued for the caller
                    return true;
                }
            return closed_;
        });
        return reply;
    }
    bool authenticate(const std::string& token) {
        gw::Frame a;
        a.type = gw::FrameType::auth;
        a.text = token;
        const auto r = request(a, 1);
        return r && r->type == gw::FrameType::ack;
    }

private:
    template <typename P>
    bool wait(P p) {
        std::unique_lock lock(mutex_);
        return cv_.wait_for(lock, kBound, p);
    }
    ix::WebSocket ws_;
    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<gw::Frame> frames_;
    bool opened_{false}, closed_{false};
};

struct Server {
    cea::studio::DevStack stack;
    std::unique_ptr<cea::studio::WsTransport> transport;

    explicit Server(cea::studio::WsOptions opt = {}) {
        ix::initNetSystem();
        stack.attach_simulators();
        opt.port = 0;
        transport = std::make_unique<cea::studio::WsTransport>(stack.gateway(), opt);
        const std::string err = transport->start();
        EXPECT_EQ(err, "");
    }
    int port() const { return transport->port(); }
    std::string viewer() { return stack.issue_token("viewer", 600); }
    std::string op() { return stack.issue_token("operator", 600); }
    std::string operator_token_for_test() { return op(); }
    std::int64_t clock_ns{1'800'000'000'000'000'000};
    void pump() { (void)stack.pump_once(clock_ns += 1'000'000'000); }
};

gw::Frame subscribe(const std::string& topic) {
    gw::Frame f;
    f.type = gw::FrameType::subscribe;
    f.topic = topic;
    return f;
}

bool eventually(const std::function<bool()>& p) {
    const auto end = std::chrono::steady_clock::now() + kBound;
    while (std::chrono::steady_clock::now() < end) {
        if (p()) return true;
        std::this_thread::sleep_for(10ms);
    }
    return p();
}

}  // namespace

TEST(StudioWs, AuthenticatedClientReceivesSimulatedTelemetry) {
    Server s;
    Client c(s.port());
    ASSERT_TRUE(c.wait_open());
    ASSERT_TRUE(c.authenticate(s.viewer()));
    const auto ack = c.request(subscribe("/drone-1/gps"), 2);
    ASSERT_TRUE(ack && ack->type == gw::FrameType::ack);
    s.pump();
    const auto data = c.next_of(gw::FrameType::data);
    ASSERT_TRUE(data.has_value());
    EXPECT_EQ(data->topic, "/drone-1/gps");
    const auto m = rb::decode_message(data->body);
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(m->schema, "GpsFix");
    EXPECT_EQ(m->metadata.at("source"), "simulated");
    EXPECT_EQ(m->timestamp_ns, 1'800'000'001'000'000'000);  // device timestamp preserved end to end
    EXPECT_FALSE(rb::validate(*m).size());
}

TEST(StudioWs, LidarBinaryPayloadCrossesTheWireIntact) {
    Server s;
    Client c(s.port());
    ASSERT_TRUE(c.wait_open() && c.authenticate(s.viewer()));
    ASSERT_EQ(c.request(subscribe("/rover-1/lidar"), 2)->type, gw::FrameType::ack);
    s.pump();
    const auto m = rb::decode_message(c.next_of(gw::FrameType::data)->body);
    ASSERT_TRUE(m.has_value());
    ASSERT_EQ(m->schema, "PointCloud");
    const auto count = static_cast<std::size_t>(std::get<std::int64_t>(m->fields.at("point_count")));
    EXPECT_GT(count, 6000u);
    EXPECT_EQ(m->blob->size(), count * 16u);  // x, y, z, intensity float32
    EXPECT_FALSE(rb::validate(*m).size());
}

TEST(StudioWs, DeviceListShowsSimulatedFleet) {
    Server s;
    Client c(s.port());
    ASSERT_TRUE(c.wait_open() && c.authenticate(s.viewer()));
    gw::Frame l;
    l.type = gw::FrameType::list_devices;
    const auto r = c.request(l, 5);
    ASSERT_TRUE(r && r->type == gw::FrameType::devices);
    for (const char* id : {"rover-1", "drone-1", "sensor-1"}) EXPECT_NE(r->text.find(std::string("\"id\":\"") + id), std::string::npos);
    EXPECT_NE(r->text.find("\"simulated\":\"true\""), std::string::npos);
}

TEST(StudioWs, BadTokenIsRejectedAndSocketClosed) {
    Server s;
    Client c(s.port());
    ASSERT_TRUE(c.wait_open());
    EXPECT_FALSE(c.authenticate("garbage"));
    EXPECT_TRUE(c.wait_closed());
    EXPECT_TRUE(eventually([&] { return s.transport->connection_count() == 0; }));
    EXPECT_EQ(s.stack.gateway().session_count(), 0u);
}

TEST(StudioWs, FirstFrameMustBeAuth) {
    Server s;
    Client c(s.port());
    ASSERT_TRUE(c.wait_open());
    const auto r = c.request(subscribe("/drone-1/gps"), 9);
    ASSERT_TRUE(r.has_value());
    EXPECT_EQ(r->type, gw::FrameType::error);
    EXPECT_TRUE(c.wait_closed());
}

TEST(StudioWs, ForeignOriginIsRefused) {
    Server s;
    Client c(s.port(), "http://evil.example");
    if (c.wait_open()) c.authenticate(s.operator_token_for_test());  // a hijacking page would race its auth in
    EXPECT_TRUE(c.wait_closed());
    EXPECT_EQ(s.stack.gateway().session_count(), 0u);
    EXPECT_EQ(s.transport->authenticated_count(), 0u);
}

TEST(StudioWs, MalformedInputIsHandledSafely) {
    Server s;
    Client text(s.port());
    ASSERT_TRUE(text.wait_open() && text.authenticate(s.viewer()));
    text.send_text("hello");  // text frames are not part of the protocol
    EXPECT_TRUE(text.wait_closed());

    Client bad(s.port());
    ASSERT_TRUE(bad.wait_open() && bad.authenticate(s.viewer()));
    for (int i = 0; i < 3; ++i) {
        bad.send_raw_binary("\x01\x02garbage");
        const auto r = bad.next_of(gw::FrameType::error);  // `state` frames (recording status) may arrive in between
        (void)r;
    }
    EXPECT_TRUE(bad.wait_closed());  // three strikes

    Client big(s.port());
    ASSERT_TRUE(big.wait_open() && big.authenticate(s.viewer()));
    big.send_raw_binary(std::string(2u << 20, 'x'));  // > max_inbound_bytes
    EXPECT_TRUE(big.wait_closed());
    EXPECT_TRUE(eventually([&] { return s.transport->connection_count() == 0; }));
}

TEST(StudioWs, UnauthenticatedConnectionTimesOut) {
    cea::studio::WsOptions opt;
    opt.auth_timeout_ms = 150;
    Server s(opt);
    Client c(s.port());
    ASSERT_TRUE(c.wait_open());
    EXPECT_TRUE(c.wait_closed());
}

TEST(StudioWs, PolicyDecidesWhoMayInjectFaults) {
    Server s;
    Client viewer(s.port()), op(s.port());
    ASSERT_TRUE(viewer.wait_open() && viewer.authenticate(s.viewer()));
    ASSERT_TRUE(op.wait_open() && op.authenticate(s.op()));
    gw::Frame cmd;
    cmd.type = gw::FrameType::command;
    cmd.topic = "drone-1";
    cmd.text = "gps_dropout";
    const std::string args = "seconds=30\n";
    cmd.body.assign(reinterpret_cast<const std::byte*>(args.data()), reinterpret_cast<const std::byte*>(args.data()) + args.size());
    EXPECT_EQ(viewer.request(cmd, 7)->type, gw::FrameType::error);
    EXPECT_EQ(op.request(cmd, 7)->type, gw::FrameType::ack);
    // the fault is visible in the telemetry the operator then receives
    ASSERT_EQ(op.request(subscribe("/drone-1/gps"), 8)->type, gw::FrameType::ack);
    s.pump();  // the dropout window opens at the first poll after the command
    const auto m = rb::decode_message(op.next_of(gw::FrameType::data)->body);
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(std::get<std::int64_t>(m->fields.at("fix_type")), 0);
    // and every decision is in the audit ledger
    bool saw = false;
    for (const auto& e : s.stack.ledger().entries(0, 1000)) saw |= (e.action == "device.command" && e.actor == "user:operator");
    EXPECT_TRUE(saw);
}

TEST(StudioWs, DisconnectReleasesSessionAndSubscriptions) {
    Server s;
    {
        Client c(s.port());
        ASSERT_TRUE(c.wait_open() && c.authenticate(s.viewer()));
        ASSERT_EQ(c.request(subscribe("/sensor-1/sensor"), 2)->type, gw::FrameType::ack);
        EXPECT_EQ(s.transport->authenticated_count(), 1u);
    }  // client destroyed -> socket closed
    EXPECT_TRUE(eventually([&] { return s.transport->connection_count() == 0 && s.stack.gateway().session_count() == 0; }));
    s.pump();  // publishing after the subscriber vanished must not fail or leak
}

TEST(StudioWs, ConnectionsBeyondTheLimitAreRefusedAndCapacityIsReleasedOnClose) {
    cea::studio::WsOptions opt;
    opt.max_connections = 3;
    Server s(opt);
    std::vector<std::unique_ptr<Client>> held;
    for (int i = 0; i < 3; ++i) {
        held.push_back(std::make_unique<Client>(s.port()));
        ASSERT_TRUE(held.back()->wait_open() && held.back()->authenticate(s.viewer())) << i;
    }
    Client extra(s.port());  // the 4th: the socket may open but is closed at once, and no session is created
    EXPECT_TRUE(extra.wait_closed());
    EXPECT_EQ(s.transport->connection_count(), 3u);
    EXPECT_EQ(s.stack.gateway().session_count(), 3u);
    for (int i = 0; i < 5; ++i) {  // a flood of further attempts changes nothing and the admitted clients keep working
        Client more(s.port());
        EXPECT_TRUE(more.wait_closed());
    }
    EXPECT_EQ(s.transport->connection_count(), 3u);
    ASSERT_EQ(held[0]->request(subscribe("/drone-1/gps"), 2)->type, gw::FrameType::ack);
    held.pop_back();  // capacity is released when a client leaves
    ASSERT_TRUE(eventually([&] { return s.transport->connection_count() == 2u; }));
    Client again(s.port());
    ASSERT_TRUE(again.wait_open() && again.authenticate(s.viewer()));
}

TEST(StudioWs, ServerShutdownWithLiveClientIsClean) {
    auto s = std::make_unique<Server>();
    Client c(s->port());
    ASSERT_TRUE(c.wait_open() && c.authenticate(s->viewer()));
    s->transport->stop();
    EXPECT_TRUE(c.wait_closed());
    s.reset();
}

// Smoke test for connection teardown under load. The crash it is named after (the Close event arriving on the
// sender thread when a streaming peer is killed, destroying a joinable std::thread -> std::terminate) was found
// with a killed browser; this in-process loop did NOT reproduce it when the fix was reverted, so it does not
// prove that fix (see README, known limitations).
TEST(StudioWs, RepeatedAbruptDisconnectsWhileStreamingKeepTheServerAlive) {
    Server s;
    for (int round = 0; round < 25; ++round) {
        {
            Client c(s.port());
            ASSERT_TRUE(c.wait_open() && c.authenticate(s.viewer())) << "round " << round;
            ASSERT_EQ(c.request(subscribe("/rover-1/lidar"), 2)->type, gw::FrameType::ack);
            s.pump();  // large frames queued for the sender thread
            s.pump();
        }  // destroyed with data in flight
    }
    EXPECT_TRUE(eventually([&] { return s.transport->connection_count() == 0 && s.stack.gateway().session_count() == 0; }));
    Client again(s.port());  // and it still serves
    ASSERT_TRUE(again.wait_open() && again.authenticate(s.viewer()));
    ASSERT_EQ(again.request(subscribe("/drone-1/gps"), 2)->type, gw::FrameType::ack);
    s.pump();
    EXPECT_TRUE(again.next_of(gw::FrameType::data).has_value());
}

// ---- recording and playback over the real WebSocket transport -------------------------------------------------------------

namespace {
gw::Frame make(gw::FrameType t, std::string topic = {}, std::string text = {}, std::string body = {}) {
    gw::Frame f;
    f.type = t;
    f.topic = std::move(topic);
    f.text = std::move(text);
    f.body.assign(reinterpret_cast<const std::byte*>(body.data()), reinterpret_cast<const std::byte*>(body.data()) + body.size());
    return f;
}
/// Next frame of `type` whose text satisfies `pred`.
template <typename P>
std::optional<gw::Frame> next_matching(Client& c, gw::FrameType type, P pred) {
    const auto deadline = std::chrono::steady_clock::now() + kBound;
    while (std::chrono::steady_clock::now() < deadline) {
        auto f = c.next_of(type);
        if (!f) break;
        if (pred(*f)) return f;
    }
    return std::nullopt;
}
}  // namespace

TEST(StudioWs, RecordStopListOpenAndPlayBackThroughTheSameDataFrames) {
    Server s;
    Client op(s.port()), viewer(s.port());
    ASSERT_TRUE(op.wait_open() && op.authenticate(s.op()));
    ASSERT_TRUE(viewer.wait_open() && viewer.authenticate(s.viewer()));
    // authorization: a viewer may not record
    EXPECT_EQ(viewer.request(make(gw::FrameType::record_start, {}, "nope"), 20)->type, gw::FrameType::error);
    const auto started = op.request(make(gw::FrameType::record_start, {}, "ws run"), 21);
    ASSERT_TRUE(started && started->type == gw::FrameType::ack) << (started ? started->text : "");
    const std::string id = started->text;
    for (int k = 0; k < 12; ++k) s.pump();
    ASSERT_TRUE(s.stack.recordings().wait_flushed(std::chrono::seconds(15)));
    // every client is told a recording is running
    const auto rec_state = next_matching(viewer, gw::FrameType::state, [](const gw::Frame& f) { return f.text.find("\"state\":\"recording\"") != std::string::npos; });
    EXPECT_TRUE(rec_state.has_value());
    const auto stopped = op.request(make(gw::FrameType::record_stop), 22);
    ASSERT_TRUE(stopped && stopped->type == gw::FrameType::ack) << (stopped ? stopped->text : "");

    const auto list = viewer.request(make(gw::FrameType::list_recordings), 23);
    ASSERT_TRUE(list && list->type == gw::FrameType::recordings);
    EXPECT_NE(list->text.find("\"id\":\"" + id + "\""), std::string::npos);
    EXPECT_NE(list->text.find("\"label\":\"ws run\""), std::string::npos);

    ASSERT_EQ(viewer.request(make(gw::FrameType::open_recording, id), 24)->type, gw::FrameType::ack);
    ASSERT_EQ(viewer.request(make(gw::FrameType::playback, {}, "speed", "x=16"), 25)->type, gw::FrameType::ack);
    ASSERT_EQ(viewer.request(make(gw::FrameType::playback, {}, "play"), 26)->type, gw::FrameType::ack);
    for (int k = 0; k < 30; ++k) s.stack.gateway().tick(1'000'000'000);  // 16 s of recording per call
    std::size_t gps = 0, lidar = 0;
    while (auto f = next_matching(viewer, gw::FrameType::data, [&](const gw::Frame& fr) { return fr.text == id; })) {
        const auto m = rb::decode_message(f->body);
        ASSERT_TRUE(m.has_value());
        EXPECT_EQ(m->metadata.at("source"), "recorded");
        EXPECT_EQ(m->metadata.at("origin_source"), "simulated");
        gps += m->topic == "/drone-1/gps";
        lidar += m->topic == "/rover-1/lidar";
        if (gps >= 12 && lidar >= 12) break;
    }
    EXPECT_GE(gps, 12u);
    EXPECT_GE(lidar, 12u);
}

TEST(StudioWs, PlaybackClientNeverSeesLiveDataAndCanReturnToLive) {
    Server s;
    Client op(s.port()), watcher(s.port());
    ASSERT_TRUE(op.wait_open() && op.authenticate(s.op()));
    ASSERT_TRUE(watcher.wait_open() && watcher.authenticate(s.viewer()));
    ASSERT_EQ(watcher.request(subscribe("/drone-1/gps"), 30)->type, gw::FrameType::ack);
    const std::string id = op.request(make(gw::FrameType::record_start, {}, "iso"), 31)->text;
    for (int k = 0; k < 5; ++k) s.pump();
    ASSERT_TRUE(s.stack.recordings().wait_flushed(std::chrono::seconds(15)));
    ASSERT_EQ(op.request(make(gw::FrameType::record_stop), 32)->type, gw::FrameType::ack);
    ASSERT_EQ(watcher.request(make(gw::FrameType::open_recording, id), 33)->type, gw::FrameType::ack);
    // the first data the client sees after the mode switch announces playback
    const auto st = next_matching(watcher, gw::FrameType::state, [](const gw::Frame& f) { return f.text.find("\"mode\":\"playback\"") != std::string::npos; });
    ASSERT_TRUE(st.has_value());
    for (int k = 0; k < 10; ++k) s.pump();  // live keeps flowing for everyone else
    ASSERT_EQ(watcher.request(make(gw::FrameType::close_recording), 34)->type, gw::FrameType::ack);
    const auto live = next_matching(watcher, gw::FrameType::state, [](const gw::Frame& f) { return f.text.find("\"mode\":\"live\"") != std::string::npos; });
    ASSERT_TRUE(live.has_value());
    s.pump();
    const auto data = watcher.next_of(gw::FrameType::data);
    ASSERT_TRUE(data.has_value());
    EXPECT_TRUE(data->text.empty());  // live again: untagged frames
}

TEST(StudioWs, MalformedRecordingRequestsAreRefusedAndTheConnectionSurvives) {
    Server s;
    Client c(s.port());
    ASSERT_TRUE(c.wait_open() && c.authenticate(s.op()));
    for (const char* bad : {"../../secret", "..\\x", "A", "", "no-such-session", "a/b/c"})
        EXPECT_EQ(c.request(make(gw::FrameType::open_recording, bad), 40)->type, gw::FrameType::error) << bad;
    EXPECT_EQ(c.request(make(gw::FrameType::playback, {}, "play"), 41)->type, gw::FrameType::error);  // not in playback
    EXPECT_EQ(c.request(make(gw::FrameType::record_stop), 42)->type, gw::FrameType::error);            // nothing recording
    EXPECT_EQ(c.request(make(gw::FrameType::list_devices), 43)->type, gw::FrameType::devices);       // still healthy
}

// --- virtual device management over the real socket ---------------------------------------------------------------
namespace {
gw::Frame frame_of(gw::FrameType t, std::string topic = {}, std::string text = {}, std::string body = {}) {
    gw::Frame f;
    f.type = t;
    f.topic = std::move(topic);
    f.text = std::move(text);
    f.body.assign(reinterpret_cast<const std::byte*>(body.data()), reinterpret_cast<const std::byte*>(body.data()) + body.size());
    return f;
}
/// Waits for a data frame on `topic` and decodes it.
std::optional<rb::Message> data_on(Client& c, const std::string& topic) {
    for (int i = 0; i < 200; ++i) {
        const auto f = c.next_of(gw::FrameType::data);
        if (!f) return std::nullopt;
        if (f->topic == topic) return rb::decode_message(f->body);
    }
    return std::nullopt;
}
}  // namespace

TEST(StudioWs, VirtualDeviceLifecycleCreateFaultRestartRemoveRecreateOverTheWire) {
    Server s;
    Client op(s.port());
    ASSERT_TRUE(op.wait_open() && op.authenticate(s.op()));
    std::uint64_t id = 10;
    // a bad configuration is refused with the reason, and creates nothing
    const auto bad = op.request(frame_of(gw::FrameType::create_device, "rover-2", "rover", "lidar.rings=0\n"), ++id);
    ASSERT_TRUE(bad && bad->type == gw::FrameType::error);
    EXPECT_NE(bad->text.find("lidar.rings"), std::string::npos);
    EXPECT_FALSE(s.stack.registry().peek("rover-2").has_value());
    // create, subscribe, receive real telemetry from the new device
    const auto made = op.request(frame_of(gw::FrameType::create_device, "rover-2", "rover", "lidar.rings=4\nlidar.h_res_deg=5\nseed=9\n"), ++id);
    ASSERT_TRUE(made && made->type == gw::FrameType::ack) << (made ? made->text : "no reply");
    ASSERT_EQ(op.request(subscribe("/rover-2/lidar"), ++id)->type, gw::FrameType::ack);
    ASSERT_EQ(op.request(subscribe("/rover-2/status"), ++id)->type, gw::FrameType::ack);
    s.pump();
    const auto scan = data_on(op, "/rover-2/lidar");
    ASSERT_TRUE(scan.has_value());
    EXPECT_EQ(scan->metadata.at("virtual"), "true");
    EXPECT_EQ(std::get<std::int64_t>(scan->fields.at("point_stride")), 16);
    // fault injection reaches the status stream
    ASSERT_EQ(op.request(frame_of(gw::FrameType::command, "rover-2", "inject_fault", "kind=lidar_interrupt\nseconds=100\n"), ++id)->type, gw::FrameType::ack);
    s.pump();
    std::string seen;
    for (int i = 0; i < 20 && seen != "interrupted"; ++i) {
        const auto st = data_on(op, "/rover-2/status");
        ASSERT_TRUE(st.has_value());
        seen = std::get<std::string>(st->fields.at("lidar.status"));
    }
    EXPECT_EQ(seen, "interrupted");
    // restart clears it
    ASSERT_EQ(op.request(frame_of(gw::FrameType::command, "rover-2", "restart"), ++id)->type, gw::FrameType::ack);
    EXPECT_EQ(s.stack.registry().peek("rover-2")->state, rb::LifecycleState::active);
    s.pump();
    EXPECT_TRUE(data_on(op, "/rover-2/lidar").has_value());
    // removal tears everything down; the same id can be created again and the SAME connection receives its data again
    ASSERT_EQ(op.request(frame_of(gw::FrameType::remove_device, "rover-2"), ++id)->type, gw::FrameType::ack);
    EXPECT_FALSE(s.stack.registry().peek("rover-2").has_value());
    ASSERT_EQ(op.request(frame_of(gw::FrameType::create_device, "rover-2", "rover", "lidar.rings=4\nlidar.h_res_deg=5\n"), ++id)->type, gw::FrameType::ack);
    ASSERT_EQ(op.request(subscribe("/rover-2/lidar"), ++id)->type, gw::FrameType::ack);   // not "already subscribed": the old subscription was closed
    s.pump();
    EXPECT_TRUE(data_on(op, "/rover-2/lidar").has_value());
}

TEST(StudioWs, ViewersCannotCreateConfigureOrRemoveDevicesAndTheAttemptsAreAudited) {
    Server s;
    Client viewer(s.port());
    ASSERT_TRUE(viewer.wait_open() && viewer.authenticate(s.viewer()));
    std::uint64_t id = 10;
    EXPECT_EQ(viewer.request(frame_of(gw::FrameType::create_device, "rover-v", "rover"), ++id)->type, gw::FrameType::error);
    EXPECT_EQ(viewer.request(frame_of(gw::FrameType::command, "rover-1", "configure", "lidar.rings=2\n"), ++id)->type, gw::FrameType::error);
    EXPECT_EQ(viewer.request(frame_of(gw::FrameType::command, "rover-1", "restart"), ++id)->type, gw::FrameType::error);
    EXPECT_EQ(viewer.request(frame_of(gw::FrameType::remove_device, "rover-1"), ++id)->type, gw::FrameType::error);
    EXPECT_FALSE(s.stack.registry().peek("rover-v").has_value());
    ASSERT_TRUE(s.stack.registry().peek("rover-1").has_value());
    EXPECT_EQ(s.stack.registry().peek("rover-1")->definition.config.at("lidar.rings"), "32");
    std::size_t denied = 0;
    for (const auto& e : s.stack.ledger().entries(0, 10000))
        if (e.actor == "user:viewer" && e.outcome.rfind("denied", 0) == 0) ++denied;
    EXPECT_GE(denied, 4u);
}

// --- imported geometry over the real socket ------------------------------------------------------------------------------------------
namespace {
std::vector<std::byte> cube_stl(double x0, double y0, double z0, double x1, double y1, double z1) {
    const float p[8][3] = {{float(x0), float(y0), float(z0)}, {float(x1), float(y0), float(z0)}, {float(x1), float(y1), float(z0)}, {float(x0), float(y1), float(z0)},
                           {float(x0), float(y0), float(z1)}, {float(x1), float(y0), float(z1)}, {float(x1), float(y1), float(z1)}, {float(x0), float(y1), float(z1)}};
    const int t[12][3] = {{0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5}, {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}};
    std::vector<std::byte> b(80, std::byte{0});
    const auto put = [&](const void* d, std::size_t n) { const auto* c = static_cast<const std::byte*>(d); b.insert(b.end(), c, c + n); };
    const std::uint32_t n = 12;
    put(&n, 4);
    for (const auto& tri : t) {
        const float normal[3] = {0, 0, 0};
        put(normal, 12);
        for (const int v : tri) put(p[v], 12);
        const std::uint16_t attr = 0;
        put(&attr, 2);
    }
    return b;
}
}  // namespace

TEST(StudioWs, ImportedGeometryReachesTheLidarAndTheClientThroughPolicyAndAudit) {
    namespace fsys = std::filesystem;
    const fsys::path dir = fsys::temp_directory_path() / ("cea-ws-geometry-" + std::to_string(std::random_device{}()));
    struct Cleanup { fsys::path p; ~Cleanup() { std::error_code ec; fsys::remove_all(p, ec); } } cleanup{dir};
    {
        blackbox::geometry::GeometryLibrary lib(dir);
        const auto err = lib.import_stl("studio", "wall", cube_stl(10, -2, 0, 10.5, 2, 3), blackbox::geometry::Unit::metre, blackbox::geometry::SourceFrame::z_up, "external-stl", "", "", "", false);
        ASSERT_TRUE(err.ok()) << err.message;
    }
    ix::initNetSystem();
    cea::studio::DevStack stack(blackbox::policy::system_now_ms, nullptr, nullptr, {}, dir);
    stack.attach_simulators();
    cea::studio::WsOptions opt;
    opt.port = 0;
    cea::studio::WsTransport transport(stack.gateway(), opt);
    ASSERT_EQ(transport.start(), "");
    std::int64_t clock_ns = 1'800'000'000'000'000'000;
    const auto pump = [&] { (void)stack.pump_once(clock_ns += 1'000'000'000); };

    Client op(transport.port());
    ASSERT_TRUE(op.wait_open() && op.authenticate(stack.issue_token("operator", 600)));
    std::uint64_t id = 10;
    const auto listing = op.request(frame_of(gw::FrameType::list_geometry), ++id);
    ASSERT_TRUE(listing && listing->type == gw::FrameType::geometry);
    EXPECT_NE(listing->text.find("\"name\":\"wall\""), std::string::npos);
    EXPECT_NE(listing->text.find("\"ogen\":{\"state\":\"not-configured\""), std::string::npos);    // OGEN is optional and says it is absent

    const auto made = op.request(frame_of(gw::FrameType::create_device, "rover-m", "rover", "environment=empty\nenvironment.mesh=wall\nlidar.rings=1\nlidar.h_res_deg=90\nlidar.v_min_deg=0\nlidar.v_max_deg=0\nlidar.range_noise_m=0\n"), ++id);
    ASSERT_TRUE(made && made->type == gw::FrameType::ack) << (made ? made->text : "no reply");
    for (const char* t : {"/rover-m/environment", "/rover-m/lidar"}) ASSERT_EQ(op.request(subscribe(t), ++id)->type, gw::FrameType::ack);
    pump();
    const auto mesh_msg = data_on(op, "/rover-m/environment");
    ASSERT_TRUE(mesh_msg.has_value());
    EXPECT_EQ(mesh_msg->schema, "TriangleMesh");
    EXPECT_FALSE(rb::validate(*mesh_msg).size());
    const auto decoded = rb::decode_triangle_mesh(*mesh_msg);
    ASSERT_TRUE(decoded.ok()) << decoded.error.message;
    EXPECT_EQ(decoded.mesh->triangle_count(), 12u);
    EXPECT_NE(listing->text.find(decoded.mesh->content_hash()), std::string::npos);                // the listed hash is the streamed hash
    const auto scan = data_on(op, "/rover-m/lidar");
    ASSERT_TRUE(scan.has_value());
    bool at_wall = false;
    for (std::size_t i = 0; i + 16 <= scan->blob->size(); i += 16) {
        float x;
        std::memcpy(&x, scan->blob->data() + i, 4);
        at_wall |= std::abs(static_cast<double>(x) - 10.0) < 1e-3;
    }
    EXPECT_TRUE(at_wall) << "the LiDAR must see the imported wall at 10 m";

    // refusals: traversal, other names, unknown geometry - none create a device; the viewer may list but not load
    for (const char* body : {"environment.mesh=../wall\n", "environment.mesh=a/b\n", "environment.mesh=missing\n"}) {
        const auto r = op.request(frame_of(gw::FrameType::create_device, "rover-x", "rover", body), ++id);
        EXPECT_TRUE(r && r->type == gw::FrameType::error) << body;
        EXPECT_FALSE(stack.registry().peek("rover-x").has_value());
    }
    Client viewer(transport.port());
    ASSERT_TRUE(viewer.wait_open() && viewer.authenticate(stack.issue_token("viewer", 600)));
    const auto vl = viewer.request(frame_of(gw::FrameType::list_geometry), ++id);
    ASSERT_TRUE(vl && vl->type == gw::FrameType::geometry);
    EXPECT_NE(vl->text.find("\"wall\""), std::string::npos);
    EXPECT_EQ(viewer.request(frame_of(gw::FrameType::create_device, "rover-v", "rover", "environment.mesh=wall\n"), ++id)->type, gw::FrameType::error);
    std::size_t loads = 0, denied = 0;
    for (const auto& e : stack.ledger().entries(0, 10000)) {
        if (e.action == "geometry.load" && e.outcome.rfind("ok:", 0) == 0) ++loads;
        if (e.actor == "user:viewer" && e.action == "geometry.load" && e.outcome.rfind("denied", 0) == 0) ++denied;
    }
    EXPECT_GE(loads, 1u);
    EXPECT_GE(denied, 1u);
    transport.stop();
}
