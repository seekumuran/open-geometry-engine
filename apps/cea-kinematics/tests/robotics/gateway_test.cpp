#include "robotics_test_support.hpp"

namespace blackbox::gateway {
using namespace robotics;
using namespace robotics::testing;

namespace {
struct GwEnv {
    Env env;
    policy::CredentialAuthority authority{"k1"};
    std::unique_ptr<CredentialAuthenticator> auth;
    std::unique_ptr<Gateway> gw;

    GwEnv() {
        EXPECT_TRUE(authority.add_key("k1", std::vector<std::byte>(32, std::byte{5})));
        auth = std::make_unique<CredentialAuthenticator>(authority, [] { return kNowMs; });
        gw = std::make_unique<Gateway>(*auth, *env.bus);
    }
    std::string token(const policy::Principal& p) {
        auto t = authority.issue(p);
        EXPECT_TRUE(std::holds_alternative<std::string>(t));
        return std::get<std::string>(t);
    }
};
}  // namespace

TEST(Gateway, FrameRoundTripAndStrictDecode) {
    Frame f;
    f.type = FrameType::publish;
    f.request_id = 0x0102030405060708ull;
    f.topic = "/d/sensor";
    f.text = "t";
    f.body = {std::byte{1}, std::byte{2}};
    const auto bytes = encode(f);
    EXPECT_EQ(decode_frame(bytes), f);
    for (std::size_t n = 0; n < bytes.size(); ++n) EXPECT_FALSE(decode_frame(std::span(bytes.data(), n)).has_value()) << n;
    auto trailing = bytes;
    trailing.push_back(std::byte{0});
    EXPECT_FALSE(decode_frame(trailing).has_value());
    auto bad_type = bytes;
    bad_type[3] = std::byte{12};
    EXPECT_FALSE(decode_frame(bad_type).has_value());
    for (std::size_t i = 0; i < bytes.size(); ++i) {  // corruption never crashes
        auto c = bytes;
        c[i] ^= std::byte{0xFF};
        (void)decode_frame(c);
    }
}

TEST(Gateway, AuthenticationUsesExistingCredentials) {
    GwEnv g;
    auto ok = g.gw->open_session(g.token(g.env.viewer));
    ASSERT_TRUE(std::holds_alternative<std::shared_ptr<Session>>(ok));
    EXPECT_EQ(std::get<std::shared_ptr<Session>>(ok)->principal().subject, "user:viewer");
    EXPECT_EQ(g.gw->session_count(), 1u);
    auto forged = g.token(g.env.viewer);
    forged.back() = forged.back() == 'A' ? 'B' : 'A';
    EXPECT_TRUE(std::holds_alternative<std::error_code>(g.gw->open_session(forged)));
    EXPECT_TRUE(std::holds_alternative<std::error_code>(g.gw->open_session("garbage")));
    auto expired = g.env.viewer;
    expired.expires_ms = kNowMs - 1;
    EXPECT_TRUE(std::holds_alternative<std::error_code>(g.gw->open_session(g.token(expired))));
    EXPECT_EQ(g.gw->session_count(), 1u);
}

TEST(Gateway, SessionSubscribeReceivesPublishedTelemetry) {
    GwEnv g;
    ASSERT_FALSE(g.env.manager->attach(g.env.op, std::make_shared<SimulatedDevice>([] {
        SimOptions o;
        o.id = "drone-1"; o.tenant = "farm-a"; o.type = DeviceType::quadcopter;
        return o;
    }())));
    auto s = std::get<std::shared_ptr<Session>>(g.gw->open_session(g.token(g.env.viewer)));
    Frame sub;
    sub.type = FrameType::subscribe;
    sub.request_id = 7;
    sub.topic = "/drone-1/gps";
    const Frame ack = s->handle(sub);
    EXPECT_EQ(ack.type, FrameType::ack);
    EXPECT_EQ(ack.request_id, 7u);
    (void)g.env.manager->pump(g.env.op, kNowNs);
    const auto frames = s->drain();
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].type, FrameType::data);
    const auto m = decode_message(frames[0].body);
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(m->schema, "GpsFix");
    EXPECT_EQ(m->timestamp_ns, kNowNs);
    Frame list;
    list.type = FrameType::list_topics;
    EXPECT_NE(s->handle(list).text.find("/drone-1/imu"), std::string::npos);
    Frame unsub = sub;
    unsub.type = FrameType::unsubscribe;
    EXPECT_EQ(s->handle(unsub).type, FrameType::ack);
    EXPECT_EQ(s->handle(unsub).type, FrameType::error);
}

TEST(Gateway, PolicyIsEnforcedPerFrame) {
    GwEnv g;
    g.env.activate("d");
    auto viewer = std::get<std::shared_ptr<Session>>(g.gw->open_session(g.token(g.env.viewer)));
    auto stranger = std::get<std::shared_ptr<Session>>(g.gw->open_session(g.token(g.env.stranger)));

    Frame pub;
    pub.type = FrameType::publish;
    pub.body = encode(make_scalar("d", "/d/sensor", "f", kNowNs, 1, "u"));
    EXPECT_EQ(viewer->handle(pub).type, FrameType::error);    // no publish grant
    EXPECT_EQ(stranger->handle(pub).type, FrameType::error);  // wrong tenant
    Frame sub;
    sub.type = FrameType::subscribe;
    sub.topic = "/d/sensor";
    EXPECT_EQ(stranger->handle(sub).type, FrameType::error);
    EXPECT_EQ(viewer->handle(sub).type, FrameType::ack);
    Frame list;
    list.type = FrameType::list_topics;
    EXPECT_TRUE(stranger->handle(list).text.empty());  // cannot even see the topic exists

    auto op = std::get<std::shared_ptr<Session>>(g.gw->open_session(g.token(g.env.op)));
    EXPECT_EQ(op->handle(pub).type, FrameType::ack);
    EXPECT_EQ(viewer->drain().size(), 1u);
}

TEST(Gateway, MalformedAndUnsupportedFramesAreRefused) {
    GwEnv g;
    g.env.activate("d");
    auto op = std::get<std::shared_ptr<Session>>(g.gw->open_session(g.token(g.env.op)));
    Frame bad;
    bad.type = FrameType::publish;
    bad.body = {std::byte{1}, std::byte{2}, std::byte{3}};
    EXPECT_EQ(op->handle(bad).type, FrameType::error);
    Frame wrong_dir;
    wrong_dir.type = FrameType::data;
    EXPECT_EQ(op->handle(wrong_dir).type, FrameType::error);
    Frame missing;
    missing.type = FrameType::subscribe;
    missing.topic = "/nope";
    EXPECT_EQ(op->handle(missing).type, FrameType::error);
}

TEST(Gateway, ClosingSessionReleasesSubscriptions) {
    GwEnv g;
    g.env.activate("d");
    auto s = std::get<std::shared_ptr<Session>>(g.gw->open_session(g.token(g.env.op)));
    Frame sub;
    sub.type = FrameType::subscribe;
    sub.topic = "/d/sensor";
    ASSERT_EQ(s->handle(sub).type, FrameType::ack);
    g.gw->close_session(s->id());
    EXPECT_EQ(g.gw->session_count(), 0u);
    EXPECT_FALSE(g.env.bus->publish(g.env.op, make_scalar("d", "/d/sensor", "f", kNowNs, 1, "")));
    EXPECT_TRUE(s->drain().empty());
}

TEST(Gateway, AuthenticateAcceptsOnlyAnAuthFrameWithAValidToken) {
    GwEnv g;
    Frame notauth;
    notauth.type = FrameType::list_topics;
    auto r1 = g.gw->authenticate(notauth);
    EXPECT_EQ(r1.first.type, FrameType::error);
    EXPECT_EQ(r1.second, nullptr);
    Frame bad;
    bad.type = FrameType::auth;
    bad.request_id = 3;
    bad.text = "not-a-token";
    auto r2 = g.gw->authenticate(bad);
    EXPECT_EQ(r2.first.type, FrameType::error);
    EXPECT_EQ(r2.first.request_id, 3u);
    EXPECT_EQ(g.gw->session_count(), 0u);
    Frame good;
    good.type = FrameType::auth;
    good.text = g.token(g.env.viewer);
    auto r3 = g.gw->authenticate(good);
    EXPECT_EQ(r3.first.type, FrameType::ack);
    ASSERT_NE(r3.second, nullptr);
    EXPECT_EQ(r3.second->principal().subject, "user:viewer");
}

TEST(Gateway, ListDevicesIsPolicyFilteredJson) {
    GwEnv g;
    Gateway gw(*g.auth, *g.env.bus, g.env.registry.get(), g.env.manager.get());
    auto d = def("dev\"1");  // invalid id: must not register
    EXPECT_TRUE(g.env.registry->register_device(g.env.op, d));
    auto ok = def("sensor-9");
    ok.display_name = "quote\" back\\slash \x01 caf\xc3\xa9";
    ASSERT_FALSE(g.env.registry->register_device(g.env.op, ok));
    auto viewer = std::get<std::shared_ptr<Session>>(gw.open_session(g.token(g.env.viewer)));
    auto stranger = std::get<std::shared_ptr<Session>>(gw.open_session(g.token(g.env.stranger)));
    Frame list;
    list.type = FrameType::list_devices;
    const Frame reply = viewer->handle(list);
    ASSERT_EQ(reply.type, FrameType::devices);
    EXPECT_NE(reply.text.find("\"id\":\"sensor-9\""), std::string::npos);
    EXPECT_NE(reply.text.find("\"state\":\"registered\""), std::string::npos);
    EXPECT_NE(reply.text.find("quote\\\" back\\\\slash \\u0001 caf??"), std::string::npos);  // escaped, ASCII only
    EXPECT_EQ(stranger->handle(list).text, "[]");  // other tenant sees nothing
    Gateway bare(*g.auth, *g.env.bus);  // no registry wired
    auto s = std::get<std::shared_ptr<Session>>(bare.open_session(g.token(g.env.viewer)));
    EXPECT_EQ(s->handle(list).type, FrameType::error);
}

TEST(Gateway, CommandsRunThroughPolicyAndManager) {
    GwEnv g;
    Gateway gw(*g.auth, *g.env.bus, g.env.registry.get(), g.env.manager.get());
    SimOptions o;
    o.id = "drone-1"; o.tenant = "farm-a"; o.type = DeviceType::quadcopter;
    ASSERT_FALSE(g.env.manager->attach(g.env.op, std::make_shared<SimulatedDevice>(o)));
    auto op = std::get<std::shared_ptr<Session>>(gw.open_session(g.token(g.env.op)));
    auto viewer = std::get<std::shared_ptr<Session>>(gw.open_session(g.token(g.env.viewer)));
    auto stranger = std::get<std::shared_ptr<Session>>(gw.open_session(g.token(g.env.stranger)));
    Frame cmd;
    cmd.type = FrameType::command;
    cmd.topic = "drone-1";
    cmd.text = "gps_dropout";
    const std::string args = "seconds=5\nignored-line\n=bad\n";
    cmd.body.assign(reinterpret_cast<const std::byte*>(args.data()), reinterpret_cast<const std::byte*>(args.data()) + args.size());
    EXPECT_EQ(viewer->handle(cmd).type, FrameType::error);    // no device.command grant
    EXPECT_EQ(stranger->handle(cmd).type, FrameType::error);  // other tenant
    EXPECT_EQ(op->handle(cmd).type, FrameType::ack);
    Frame badargs = cmd;
    badargs.body.clear();
    EXPECT_EQ(op->handle(badargs).type, FrameType::error);  // missing seconds -> device refuses
    Frame unknown = cmd;
    unknown.text = "self_destruct";
    EXPECT_EQ(op->handle(unknown).type, FrameType::error);
    Frame ghost = cmd;
    ghost.topic = "ghost";
    EXPECT_EQ(op->handle(ghost).type, FrameType::error);

    Frame drop = cmd;
    drop.text = "drop_link";
    drop.body.clear();
    ASSERT_EQ(op->handle(drop).type, FrameType::ack);
    (void)g.env.manager->pump(g.env.op, kNowNs);  // link is down -> device faulted
    Frame reconnect = drop;
    reconnect.text = "reconnect";
    EXPECT_EQ(viewer->handle(reconnect).type, FrameType::error);
    EXPECT_EQ(op->handle(reconnect).type, FrameType::ack);
    EXPECT_EQ(g.env.registry->peek("drone-1")->state, LifecycleState::active);
}

}  // namespace blackbox::gateway
