#pragma once

#include "blackbox/gateway/gateway.hpp"
#include "blackbox/hitl/ed25519.hpp"
#include "blackbox/ledger/ledger.hpp"
#include "blackbox/policy/policy.hpp"
#include "blackbox/robotics/bus.hpp"
#include "blackbox/robotics/manager.hpp"
#include "blackbox/robotics/sim.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <thread>

namespace blackbox::robotics::testing {

inline constexpr std::int64_t kNowMs = 1'796'378'400'000;
inline constexpr std::int64_t kNowNs = kNowMs * 1'000'000;

inline constexpr const char* kPolicy = R"({
  "version": "robotics-test",
  "roles": {
    "operator": {"grants": [
      {"actions": ["device.*", "topic.*"], "resources": ["robotics/device/*", "robotics/topic/*"]}]},
    "viewer": {"grants": [
      {"actions": ["device.read", "topic.subscribe"], "resources": ["robotics/device/*", "robotics/topic/*"]}]}
  }
})";

inline policy::Principal who(std::string subject, std::string tenant, std::string role) {
    policy::Principal p;
    p.subject = std::move(subject);
    p.tenant = std::move(tenant);
    p.roles = {std::move(role)};
    p.clearance = policy::Sensitivity::confidential;
    p.mfa = true;
    p.not_before_ms = kNowMs - 3'600'000;
    p.expires_ms = kNowMs + 3'600'000;
    return p;
}

inline DeviceDefinition def(std::string id, std::string tenant = "farm-a") {
    DeviceDefinition d;
    d.id = std::move(id);
    d.tenant = std::move(tenant);
    d.type = DeviceType::generic_sensor;
    d.capabilities = {{SensorKind::generic, "sensor", 1.0, "sensor"}};
    return d;
}

/// Full stack with a real PolicyEngine + in-memory audit ledger.
struct Env {
    std::int64_t now_ms{kNowMs};
    std::shared_ptr<const policy::PolicySet> policy_set;
    policy::AuditLog audit_log;
    std::unique_ptr<policy::PolicyEngine> engine;
    std::unique_ptr<ledger::AuditLedger> ledger;
    std::unique_ptr<AccessControl> access;
    std::unique_ptr<DeviceRegistry> registry;
    std::unique_ptr<TopicBus> bus;
    std::unique_ptr<DeviceManager> manager;
    policy::Principal op = who("svc:operator", "farm-a", "operator");
    policy::Principal viewer = who("user:viewer", "farm-a", "viewer");
    policy::Principal stranger = who("svc:other", "farm-b", "operator");

    Env() {
        auto parsed = policy::PolicySet::parse_json(kPolicy);
        EXPECT_TRUE(std::holds_alternative<std::shared_ptr<const policy::PolicySet>>(parsed));
        policy_set = std::get<std::shared_ptr<const policy::PolicySet>>(parsed);
        engine = std::make_unique<policy::PolicyEngine>(policy_set, &audit_log);
        hitl::ed25519::Seed seed{};
        seed.fill(std::byte{7});
        EXPECT_FALSE(ledger::AuditLedger::open(nullptr, seed, {}, [this] { return now_ms; }, ledger));
        access = std::make_unique<AccessControl>(engine.get(), ledger.get(), [this] { return now_ms; });
        registry = std::make_unique<DeviceRegistry>(*access);
        bus = std::make_unique<TopicBus>(*access, *registry, [this] { return now_ms * 1'000'000; });
        manager = std::make_unique<DeviceManager>(*access, *registry, *bus);
    }

    /// Registers device + topic and moves the device to active (no hardware adapter).
    void activate(const std::string& id, const std::string& tenant = "farm-a") {
        ASSERT_FALSE(registry->register_device(op, def(id, tenant)));
        ASSERT_FALSE(bus->register_topic(op, {"/" + id + "/sensor", "Scalar", id, tenant}));
        ASSERT_FALSE(registry->set_state(op, id, LifecycleState::connected));
        ASSERT_FALSE(registry->set_state(op, id, LifecycleState::active));
    }
};

}  // namespace blackbox::robotics::testing
