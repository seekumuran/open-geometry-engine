// M8 reliability tests: device churn while the pump runs, queue saturation, long-running stability and the bounds of live analysis.
// Deterministic where it can be: simulated time only moves when a test passes a timestamp; the one concurrent test asserts invariants,
// never an interleaving. No physical hardware is involved.

#include "robotics_test_support.hpp"

#include "blackbox/analysis/sources.hpp"

#include <atomic>
#include <thread>

namespace blackbox::robotics {
using namespace testing;

namespace {

constexpr std::int64_t kStepNs = 100'000'000;

std::shared_ptr<SimulatedDevice> device(DeviceType type, const std::string& id, std::map<std::string, std::string> cfg = {}) {
    VirtualDeviceSpec spec;
    spec.id = id;
    spec.tenant = "farm-a";
    spec.type = type;
    spec.config = std::move(cfg);
    CreateResult r = create_virtual_device(spec);
    EXPECT_TRUE(r.ok());
    return r.device;
}
const std::map<std::string, std::string> kTinyLidar{{"lidar.rings", "1"}, {"lidar.h_res_deg", "30"}, {"environment", "empty"}};

std::uint64_t fnv(std::uint64_t h, const std::vector<std::byte>& bytes) {
    for (const std::byte b : bytes) {
        h ^= static_cast<std::uint8_t>(b);
        h *= 1099511628211ull;
    }
    return h;
}

}  // namespace

TEST(Reliability, DeviceChurnWhilePollingLeavesNoResidueAndNeverDisturbsAStableDevice) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::quadcopter, "keep-1")));
    const std::size_t baseline_devices = e.registry->list(e.op).size();
    const std::size_t baseline_topics = e.bus->topics(e.op).size();
    auto sub = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/keep-1/gps", {1'000'000, OverflowPolicy::reject}));

    std::atomic<bool> stop{false};
    std::atomic<std::int64_t> now{kNowNs};
    std::atomic<std::uint64_t> pumps{0};
    std::thread pumper([&] {
        while (!stop.load()) {
            (void)e.manager->pump(e.op, now.fetch_add(kStepNs) + kStepNs);
            ++pumps;
        }
    });
    for (int i = 0; i < 120; ++i) {
        const std::string id = "churn-" + std::to_string(i % 7);  // ids are reused on purpose: remove-then-create under the same name
        auto dev = (i % 2 == 0) ? device(DeviceType::rover, id, kTinyLidar) : device(DeviceType::generic_sensor, id);
        if (e.manager->attach(e.op, dev)) continue;  // an earlier removal may still be completing: a refusal is fine, a crash is not
        const std::uint64_t seen = pumps.load();
        while (pumps.load() < seen + 2 && !stop.load()) std::this_thread::yield();  // let at least two pumps see it
        EXPECT_FALSE(e.manager->remove(e.op, id)) << id;
    }
    stop = true;
    pumper.join();

    EXPECT_EQ(e.registry->list(e.op).size(), baseline_devices) << "devices leaked";
    EXPECT_EQ(e.bus->topics(e.op).size(), baseline_topics) << "topics leaked";
    EXPECT_GT(pumps.load(), 100u);
    std::uint64_t last = 0, n = 0;
    for (const Message& m : sub->poll()) {  // the stable device published every sample exactly once, in order
        if (last != 0) EXPECT_EQ(m.sequence, last + 1);
        last = m.sequence;
        ++n;
    }
    EXPECT_GT(n, 100u);
    EXPECT_EQ(sub->dropped() + sub->rejected(), 0u);
}

TEST(Reliability, ASaturatedSlowSubscriberIsBoundedAndCountedAndCostsOthersNothing) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::rover, "rover-1", kTinyLidar)));
    ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::quadcopter, "drone-1")));
    constexpr std::size_t kCap = 32;
    auto slow_oldest = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/imu", {kCap, OverflowPolicy::drop_oldest}));
    auto slow_reject = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/imu", {kCap, OverflowPolicy::reject}));
    auto fast = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, "/drone-1/imu", {100'000, OverflowPolicy::drop_oldest}));
    std::vector<Message> got;
    constexpr int kPumps = 1000;
    for (int i = 0; i < kPumps; ++i) {
        (void)e.manager->pump(e.op, kNowNs + (i + 1) * kStepNs);
        for (Message& m : fast->poll()) got.push_back(std::move(m));
        ASSERT_LE(slow_oldest->pending(), kCap);  // never above its bound, at any moment
        ASSERT_LE(slow_reject->pending(), kCap);
    }
    ASSERT_GE(got.size(), static_cast<std::size_t>(kPumps) * 9 / 10);
    for (std::size_t i = 1; i < got.size(); ++i) ASSERT_EQ(got[i].sequence, got[i - 1].sequence + 1) << "the fast subscriber lost or reordered a message";
    EXPECT_EQ(slow_oldest->dropped(), got.size() - kCap);  // every eviction is counted
    EXPECT_EQ(slow_reject->rejected(), got.size() - kCap);
    const auto newest = slow_oldest->poll();
    ASSERT_EQ(newest.size(), kCap);
    EXPECT_EQ(newest.back().sequence, got.back().sequence);  // drop_oldest keeps the newest
    EXPECT_EQ(slow_reject->poll().front().sequence, got.front().sequence);  // reject keeps the oldest
}

TEST(Reliability, ALongSimulatedRunStaysBoundedContiguousAndReproducible) {
    auto run = [](std::uint64_t& digest, std::size_t& messages) {
        Env e;
        ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::rover, "rover-1", kTinyLidar)));
        ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::quadcopter, "drone-1")));
        ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::generic_sensor, "sensor-1")));
        std::map<std::string, std::shared_ptr<Subscription>> subs;
        for (const TopicInfo& t : e.bus->topics(e.op)) subs[t.name] = std::get<std::shared_ptr<Subscription>>(e.bus->subscribe(e.viewer, t.name, {256, OverflowPolicy::reject}));
        std::map<std::string, std::uint64_t> last;
        digest = 1469598103934665603ull;
        messages = 0;
        constexpr int kPumps = 2400;  // 4 simulated minutes at 10 Hz (sanitizer builds are ~25x slower than Release)
        for (int i = 0; i < kPumps; ++i) {
            (void)e.manager->pump(e.op, kNowNs + (i + 1) * kStepNs);
            for (auto& [topic, s] : subs) {
                ASSERT_LT(s->pending(), 256u) << topic << " at pump " << i;
                for (const Message& m : s->poll()) {
                    std::uint64_t& l = last[topic];
                    if (l != 0) ASSERT_EQ(m.sequence, l + 1) << topic << " at pump " << i;
                    l = m.sequence;
                    digest = fnv(digest, encode(m));
                    ++messages;
                }
            }
        }
        for (const auto& [topic, s] : subs) EXPECT_EQ(s->rejected(), 0u) << topic;
    };
    std::uint64_t d1 = 0, d2 = 0;
    std::size_t m1 = 0, m2 = 0;
    run(d1, m1);
    run(d2, m2);
    EXPECT_GT(m1, 6000u);
    EXPECT_EQ(m1, m2);
    EXPECT_EQ(d1, d2) << "the same seed and schedule must reproduce the same bytes";
}

TEST(Reliability, LiveAnalysisQueuesAreBoundedWhileNobodyDrainsThem) {
    Env e;
    ASSERT_FALSE(e.manager->attach(e.op, device(DeviceType::generic_sensor, "sensor-1")));
    analysis::LiveAnalysis live(*e.bus, e.op);
    live.pump();  // subscribes
    constexpr int kPumps = 800;
    for (int i = 0; i < kPumps; ++i) (void)e.manager->pump(e.op, kNowNs + (i + 1) * kStepNs);  // nobody drains the analyzer meanwhile
    const analysis::Report r = live.snapshot();
    EXPECT_LE(r.messages, 2 * analysis::LiveAnalysis::kQueue + 4) << "at most one bounded queue per topic (data and status) may be retained";
    EXPECT_GT(r.messages, 10u);
}

}  // namespace blackbox::robotics
