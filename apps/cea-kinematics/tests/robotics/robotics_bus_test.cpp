#include "robotics_test_support.hpp"

namespace blackbox::robotics {
using namespace testing;

namespace {
Message scalar(const std::string& dev, std::int64_t ts, double v = 1.0) {
    return make_scalar(dev, "/" + dev + "/sensor", "sensor", ts, v, "u");
}
auto sub_of(Result<std::shared_ptr<Subscription>> r) {
    EXPECT_TRUE(std::holds_alternative<std::shared_ptr<Subscription>>(r));
    return std::get<std::shared_ptr<Subscription>>(std::move(r));
}
}  // namespace

TEST(RoboticsBus, TopicRegistrationRules) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("d")));
    EXPECT_FALSE(e.bus->register_topic(e.op, {"/d/sensor", "Scalar", "d", ""}));  // tenant defaults to device's
    EXPECT_EQ(e.bus->register_topic(e.op, {"/d/sensor", "Scalar", "d", ""}), RoboticsErrc::already_exists);
    EXPECT_EQ(e.bus->register_topic(e.op, {"/x/sensor", "Scalar", "ghost", ""}), RoboticsErrc::not_found);
    EXPECT_EQ(e.bus->register_topic(e.op, {"no-slash", "Scalar", "d", ""}), RoboticsErrc::invalid_argument);
    EXPECT_EQ(e.bus->register_topic(e.viewer, {"/d/other", "Scalar", "d", ""}), RoboticsErrc::denied);
    EXPECT_EQ(e.bus->register_topic(e.op, {"/d/t2", "Scalar", "d", "farm-b"}), RoboticsErrc::invalid_argument);
    EXPECT_EQ(e.bus->topics(e.viewer).size(), 1u);
    EXPECT_TRUE(e.bus->topics(e.stranger).empty());
}

TEST(RoboticsBus, PublishSubscribePreservesTimestampAndAssignsSequence) {
    Env e;
    e.activate("d");
    auto s = sub_of(e.bus->subscribe(e.viewer, "/d/sensor"));
    const std::int64_t device_ts = kNowNs - 5'000'000'000;  // device clock differs from host clock
    ASSERT_FALSE(e.bus->publish(e.op, scalar("d", device_ts, 1)));
    ASSERT_FALSE(e.bus->publish(e.op, scalar("d", device_ts + 1, 2)));
    const auto got = s->poll();
    ASSERT_EQ(got.size(), 2u);
    EXPECT_EQ(got[0].timestamp_ns, device_ts);  // never rewritten
    EXPECT_EQ(got[1].timestamp_ns, device_ts + 1);
    EXPECT_EQ(got[0].sequence, 1u);
    EXPECT_EQ(got[1].sequence, 2u);
    EXPECT_EQ(got[0].receive_ns, kNowNs);  // host arrival time set by the bus
    EXPECT_TRUE(s->poll().empty());
}

TEST(RoboticsBus, FanOutSharesBinaryPayload) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("l")));
    ASSERT_FALSE(e.bus->register_topic(e.op, {"/l/lidar", "PointCloud", "l", ""}));
    ASSERT_FALSE(e.registry->set_state(e.op, "l", LifecycleState::connected));
    auto a = sub_of(e.bus->subscribe(e.viewer, "/l/lidar"));
    auto b = sub_of(e.bus->subscribe(e.op, "/l/lidar"));
    ASSERT_FALSE(e.bus->publish(e.op, make_point_cloud("l", "/l/lidar", "lidar", kNowNs, std::vector<float>(3000, 1.0f))));
    const auto ma = a->poll(), mb = b->poll();
    ASSERT_EQ(ma.size(), 1u);
    ASSERT_EQ(mb.size(), 1u);
    EXPECT_EQ(ma[0].blob.get(), mb[0].blob.get());  // zero-copy fan-out
}

TEST(RoboticsBus, RejectsInvalidAndMismatchedMessages) {
    Env e;
    e.activate("d");
    EXPECT_EQ(e.bus->publish(e.op, make_scalar("d", "/nope", "f", kNowNs, 1, "")), RoboticsErrc::topic_unknown);
    EXPECT_EQ(e.bus->publish(e.op, make_gps("d", "/d/sensor", "f", kNowNs, {1, 1, 1, 1, 1, 1})), RoboticsErrc::schema_mismatch);
    EXPECT_EQ(e.bus->publish(e.op, scalar("d", 0)), RoboticsErrc::invalid_message);  // bad timestamp
    EXPECT_EQ(e.bus->publish(e.op, scalar("d", kNowNs, std::nan(""))), RoboticsErrc::invalid_message);
    Message spoof = scalar("other", kNowNs);
    spoof.topic = "/d/sensor";
    EXPECT_EQ(e.bus->publish(e.op, spoof), RoboticsErrc::invalid_message);  // wrong device for topic
    auto s = sub_of(e.bus->subscribe(e.op, "/d/sensor"));
    EXPECT_TRUE(s->poll().empty());  // nothing invalid was delivered
}

TEST(RoboticsBus, PublishRequiresConnectedDevice) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("d")));
    ASSERT_FALSE(e.bus->register_topic(e.op, {"/d/sensor", "Scalar", "d", ""}));
    EXPECT_EQ(e.bus->publish(e.op, scalar("d", kNowNs)), RoboticsErrc::not_active);  // still `registered`
    ASSERT_FALSE(e.registry->set_state(e.op, "d", LifecycleState::connected));
    EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs)));
    ASSERT_FALSE(e.registry->set_state(e.op, "d", LifecycleState::faulted));
    EXPECT_EQ(e.bus->publish(e.op, scalar("d", kNowNs)), RoboticsErrc::not_active);
}

TEST(RoboticsBus, AuthorizationFailures) {
    Env e;
    e.activate("d");
    EXPECT_EQ(e.bus->publish(e.viewer, scalar("d", kNowNs)), RoboticsErrc::denied);  // viewer cannot publish
    EXPECT_EQ(e.bus->publish(e.stranger, scalar("d", kNowNs)), RoboticsErrc::denied);  // other tenant
    auto r = e.bus->subscribe(e.stranger, "/d/sensor");
    ASSERT_TRUE(std::holds_alternative<std::error_code>(r));
    EXPECT_EQ(std::get<std::error_code>(r), RoboticsErrc::denied);
    auto none = e.bus->subscribe(e.op, "/missing");
    EXPECT_EQ(std::get<std::error_code>(none), RoboticsErrc::topic_unknown);
    EXPECT_EQ(std::get<std::error_code>(e.bus->subscribe(e.op, "/d/sensor", {0, OverflowPolicy::reject})),
              RoboticsErrc::invalid_argument);
}

TEST(RoboticsBus, BackpressureRejectPolicyIsolatesSlowSubscriber) {
    Env e;
    e.activate("d");
    auto slow = sub_of(e.bus->subscribe(e.op, "/d/sensor", {2, OverflowPolicy::reject}));
    auto fast = sub_of(e.bus->subscribe(e.op, "/d/sensor", {100, OverflowPolicy::reject}));
    EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs + 1)));
    EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs + 2)));
    EXPECT_EQ(e.bus->publish(e.op, scalar("d", kNowNs + 3)), RoboticsErrc::backpressure);
    EXPECT_EQ(slow->pending(), 2u);
    EXPECT_EQ(slow->rejected(), 1u);
    EXPECT_EQ(fast->pending(), 3u);  // healthy subscriber still got every message
    (void)slow->poll(1);
    EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs + 4)));  // recovers once drained
}

TEST(RoboticsBus, BackpressureDropOldestKeepsNewest) {
    Env e;
    e.activate("d");
    auto s = sub_of(e.bus->subscribe(e.op, "/d/sensor", {3, OverflowPolicy::drop_oldest}));
    for (int i = 1; i <= 10; ++i) EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs + i)));
    EXPECT_EQ(s->dropped(), 7u);
    const auto got = s->poll();
    ASSERT_EQ(got.size(), 3u);
    EXPECT_EQ(got[0].timestamp_ns, kNowNs + 8);
    EXPECT_EQ(got[2].timestamp_ns, kNowNs + 10);
}

TEST(RoboticsBus, ClosedSubscriptionStopsReceiving) {
    Env e;
    e.activate("d");
    auto s = sub_of(e.bus->subscribe(e.op, "/d/sensor"));
    s->close();
    EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs)));
    EXPECT_EQ(s->pending(), 0u);
}

TEST(RoboticsBus, ConcurrentPublishAndPollIsRaceFree) {
    Env e;
    e.activate("d");
    auto s = sub_of(e.bus->subscribe(e.op, "/d/sensor", {100000, OverflowPolicy::reject}));
    std::atomic<bool> stop{false};
    std::size_t consumed = 0;
    std::thread consumer([&] {
        while (!stop || s->pending() > 0) consumed += s->poll(50).size();
    });
    std::vector<std::thread> producers;
    for (int p = 0; p < 3; ++p)
        producers.emplace_back([&, p] {
            for (int i = 0; i < 200; ++i) EXPECT_FALSE(e.bus->publish(e.op, scalar("d", kNowNs + p * 1000 + i + 1)));
        });
    for (auto& t : producers) t.join();
    stop = true;
    consumer.join();
    EXPECT_EQ(consumed, 600u);
}

}  // namespace blackbox::robotics
