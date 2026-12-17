#include "robotics_test_support.hpp"

namespace blackbox::robotics {
using namespace testing;

TEST(RoboticsRegistry, RegisterLookupEnumerateRemove) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("b")));
    ASSERT_FALSE(e.registry->register_device(e.op, def("a")));
    auto r = e.registry->get(e.op, "a");
    ASSERT_TRUE(std::holds_alternative<DeviceRecord>(r));
    EXPECT_EQ(std::get<DeviceRecord>(r).state, LifecycleState::registered);
    const auto all = e.registry->list(e.op);
    ASSERT_EQ(all.size(), 2u);
    EXPECT_EQ(all[0].definition.id, "a");  // ordered
    EXPECT_FALSE(e.registry->remove(e.op, "a"));
    EXPECT_EQ(e.registry->remove(e.op, "a"), RoboticsErrc::not_found);
    EXPECT_TRUE(std::holds_alternative<std::error_code>(e.registry->get(e.op, "a")));
}

TEST(RoboticsRegistry, DuplicateRegistrationIsRejectedAndOriginalKept) {
    Env e;
    auto d = def("dup");
    d.display_name = "first";
    ASSERT_FALSE(e.registry->register_device(e.op, d));
    d.display_name = "second";
    EXPECT_EQ(e.registry->register_device(e.op, d), RoboticsErrc::already_exists);
    EXPECT_EQ(e.registry->peek("dup")->definition.display_name, "first");
}

TEST(RoboticsRegistry, ValidationRejectsBadDefinitions) {
    Env e;
    EXPECT_EQ(e.registry->register_device(e.op, def("has space")), RoboticsErrc::invalid_argument);
    EXPECT_EQ(e.registry->register_device(e.op, def("x", "")), RoboticsErrc::invalid_argument);
    auto dup_cap = def("y");
    dup_cap.capabilities.push_back(dup_cap.capabilities[0]);
    EXPECT_TRUE(adapters::has_errors(validate(dup_cap)));
    auto bad_rate = def("z");
    bad_rate.capabilities[0].rate_hz = -1;
    EXPECT_TRUE(adapters::has_errors(validate(bad_rate)));
    auto nan_rate = def("n");
    nan_rate.capabilities[0].rate_hz = std::nan("");
    EXPECT_TRUE(adapters::has_errors(validate(nan_rate)));
    EXPECT_TRUE(e.registry->list(e.op).empty());
}

TEST(RoboticsRegistry, MetadataUpdateIsValidatedAndBumpsRevision) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("m")));
    ASSERT_FALSE(e.registry->update_metadata(e.op, "m", {{"field", "north"}}, {}));
    const auto rec = *e.registry->peek("m");
    EXPECT_EQ(rec.definition.metadata.at("field"), "north");
    EXPECT_EQ(rec.revision, 2u);
    std::map<std::string, std::string> huge;
    for (int i = 0; i < 65; ++i) huge[std::to_string(i)] = "v";
    EXPECT_EQ(e.registry->update_metadata(e.op, "m", huge, {}), RoboticsErrc::invalid_argument);
    EXPECT_EQ(e.registry->peek("m")->definition.metadata.at("field"), "north");
}

TEST(RoboticsRegistry, LifecycleTransitions) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("l")));
    EXPECT_EQ(e.registry->set_state(e.op, "l", LifecycleState::active), RoboticsErrc::invalid_transition);
    EXPECT_FALSE(e.registry->set_state(e.op, "l", LifecycleState::connected));
    EXPECT_FALSE(e.registry->set_state(e.op, "l", LifecycleState::active));
    EXPECT_FALSE(e.registry->set_state(e.op, "l", LifecycleState::faulted));
    EXPECT_FALSE(e.registry->set_state(e.op, "l", LifecycleState::retired));
    EXPECT_EQ(e.registry->set_state(e.op, "l", LifecycleState::connected), RoboticsErrc::invalid_transition);
    EXPECT_EQ(e.registry->set_state(e.op, "nope", LifecycleState::connected), RoboticsErrc::not_found);
    for (auto s : {LifecycleState::registered, LifecycleState::connected, LifecycleState::active, LifecycleState::faulted})
        EXPECT_FALSE(can_transition(LifecycleState::retired, s));
}

TEST(RoboticsRegistry, HealthUpdate) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("h")));
    ASSERT_FALSE(e.registry->set_health(e.op, "h", {HealthLevel::warning, "hot", 5}));
    EXPECT_EQ(e.registry->peek("h")->health.level, HealthLevel::warning);
}

TEST(RoboticsRegistry, PolicyEnforced) {
    Env e;
    EXPECT_EQ(e.registry->register_device(e.viewer, def("v")), RoboticsErrc::denied);  // no grant
    ASSERT_FALSE(e.registry->register_device(e.op, def("v")));
    EXPECT_FALSE(std::holds_alternative<std::error_code>(e.registry->get(e.viewer, "v")));
    EXPECT_EQ(e.registry->remove(e.viewer, "v"), RoboticsErrc::denied);
    EXPECT_EQ(e.registry->set_state(e.viewer, "v", LifecycleState::connected), RoboticsErrc::denied);
    // tenant isolation
    auto g = e.registry->get(e.stranger, "v");
    ASSERT_TRUE(std::holds_alternative<std::error_code>(g));
    EXPECT_EQ(std::get<std::error_code>(g), RoboticsErrc::denied);
    EXPECT_TRUE(e.registry->list(e.stranger).empty());
    EXPECT_EQ(e.registry->remove(e.stranger, "v"), RoboticsErrc::denied);
    EXPECT_EQ(e.registry->register_device(e.stranger, def("w", "farm-a")), RoboticsErrc::denied);
    EXPECT_TRUE(e.registry->peek("v").has_value());
    EXPECT_GT(e.audit_log.total(), 0u);  // decisions reached the existing policy audit log
}

TEST(RoboticsRegistry, MutationsAndDenialsAreWrittenToAuditLedger) {
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("led")));
    ASSERT_FALSE(e.registry->remove(e.op, "led"));
    (void)e.registry->register_device(e.viewer, def("denied"));
    const auto entries = e.ledger->entries(0, 100);
    ASSERT_GE(entries.size(), 3u);
    EXPECT_EQ(entries[0].action, "device.register");
    EXPECT_EQ(entries[0].source, "bb-robotics");
    EXPECT_EQ(entries.back().outcome.rfind("denied:", 0), 0u);
    EXPECT_EQ(e.access->audit_failures(), 0u);
}

TEST(RoboticsRegistry, DiscoveryRegistersOnlyNewValidDevices) {
    struct Fleet : DeviceDiscovery {
        std::vector<DeviceDefinition> discover() override { return {def("d1"), def("d2"), def("bad id")}; }
    } fleet;
    Env e;
    ASSERT_FALSE(e.registry->register_device(e.op, def("d1")));
    EXPECT_EQ(e.registry->register_discovered(e.op, fleet), 1u);
    EXPECT_EQ(e.registry->list(e.op).size(), 2u);
}

TEST(RoboticsRegistry, ConcurrentRegistrationsAreSafe) {
    Env e;
    std::vector<std::thread> ts;
    std::atomic<int> ok{0};
    for (int t = 0; t < 4; ++t)
        ts.emplace_back([&] {
            for (int i = 0; i < 50; ++i)
                if (!e.registry->register_device(e.op, def("c" + std::to_string(i)))) ++ok;
        });
    for (auto& t : ts) t.join();
    EXPECT_EQ(ok.load(), 50);
    EXPECT_EQ(e.registry->list(e.op).size(), 50u);
}

}  // namespace blackbox::robotics
