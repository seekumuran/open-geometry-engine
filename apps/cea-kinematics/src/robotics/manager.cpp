#include "blackbox/robotics/manager.hpp"

namespace blackbox::robotics {

std::shared_ptr<DeviceAdapter> DeviceManager::find(std::string_view id) const {
    const std::lock_guard lock(mutex_);
    const auto it = adapters_.find(id);
    return it == adapters_.end() ? nullptr : it->second;
}

std::error_code DeviceManager::attach(const policy::Principal& caller, std::shared_ptr<DeviceAdapter> adapter) {
    if (!adapter) return RoboticsErrc::invalid_argument;
    const DeviceDefinition def = adapter->describe();
    if (find(def.id)) return RoboticsErrc::already_exists;
    if (!registry_.peek(def.id)) {
        if (auto ec = registry_.register_device(caller, def)) return ec;
    }
    for (const Capability& c : def.capabilities) {
        const std::error_code ec = bus_.register_topic(
            caller, TopicInfo{topic_name(def.id, c.name), std::string(schema_for(c.kind)), def.id, def.tenant});
        if (ec && ec != RoboticsErrc::already_exists) return ec;
    }
    if (auto ec = adapter->connect()) {
        (void)registry_.set_health(caller, def.id, Health{HealthLevel::error, "connect failed: " + ec.message(), 0});
        return ec;
    }
    for (LifecycleState s : {LifecycleState::connected, LifecycleState::active}) {
        if (auto ec = registry_.set_state(caller, def.id, s)) {
            adapter->disconnect();
            return ec;
        }
    }
    (void)registry_.set_health(caller, def.id, adapter->health(0));
    const std::lock_guard lock(mutex_);
    adapters_[def.id] = std::move(adapter);
    return {};
}

std::error_code DeviceManager::detach(const policy::Principal& caller, std::string_view id) {
    std::shared_ptr<DeviceAdapter> a;
    {
        const std::lock_guard lock(mutex_);
        const auto it = adapters_.find(id);
        if (it == adapters_.end()) return RoboticsErrc::not_found;
        a = std::move(it->second);
        adapters_.erase(it);
    }
    a->disconnect();
    // active -> connected -> registered
    for (LifecycleState s : {LifecycleState::connected, LifecycleState::registered}) {
        const auto rec = registry_.peek(id);
        if (rec && rec->state != s && can_transition(rec->state, s))
            if (auto ec = registry_.set_state(caller, id, s)) return ec;
    }
    return {};
}

PumpStats DeviceManager::pump(const policy::Principal& caller, std::int64_t now_ns) {
    std::vector<std::shared_ptr<DeviceAdapter>> list;
    {
        const std::lock_guard lock(mutex_);
        for (const auto& [id, a] : adapters_) list.push_back(a);
    }
    PumpStats stats;
    for (const auto& a : list) {
        const std::string id = a->id();
        std::vector<Message> out;
        const std::error_code poll_ec = a->poll(now_ns, out);
        // The list above was copied before polling, and polling can take long (a LiDAR scan). If the device was removed - or removed and
        // created again under the same id - in the meantime, this adapter is stale: its failure must not fault the new device and its
        // messages must not be published into the new device's topics.
        if (find(id) != a) continue;
        if (poll_ec) {
            const auto rec = registry_.peek(id);
            if (rec && can_transition(rec->state, LifecycleState::faulted) && !registry_.set_state(caller, id, LifecycleState::faulted)) ++stats.faulted;
            (void)registry_.set_health(caller, id, Health{HealthLevel::error, "poll failed", now_ns});
            continue;
        }
        for (Message& m : out) {
            const std::error_code ec = bus_.publish(caller, std::move(m));
            if (!ec) ++stats.published;
            else if (ec == RoboticsErrc::backpressure) { ++stats.published; ++stats.backpressured; }
            else ++stats.rejected;
        }
        (void)registry_.set_health(caller, id, a->health(now_ns));
    }
    return stats;
}

Result<CommandResult> DeviceManager::command(const policy::Principal& caller, std::string_view id, const Command& cmd,
                                             const policy::Principal* approver) {
    const auto rec = registry_.peek(id);
    if (!rec) return std::error_code(RoboticsErrc::not_found);
    const std::string target = "device/" + std::string(id);
    if (auto ec = access_.authorize(caller, "device.command", target, rec->definition.tenant, approver)) return ec;
    if (rec->state != LifecycleState::active) return std::error_code(RoboticsErrc::not_active);
    const auto a = find(id);
    if (!a) return std::error_code(RoboticsErrc::not_active);
    CommandResult r = a->execute(cmd);
    access_.audit(caller, "device.command", target, (r.ok ? "ok:" : "failed:") + cmd.name);
    return r;
}

std::error_code DeviceManager::reconnect(const policy::Principal& caller, std::string_view id) {
    const auto rec = registry_.peek(id);
    if (!rec) return RoboticsErrc::not_found;
    const std::string target = "device/" + std::string(id);
    if (auto ec = access_.authorize(caller, "device.command", target, rec->definition.tenant)) return ec;
    const auto a = find(id);
    if (!a || rec->state != LifecycleState::faulted) return RoboticsErrc::invalid_transition;
    if (auto ec = a->connect()) {
        access_.audit(caller, "device.reconnect", target, "failed:" + ec.message());
        return ec;
    }
    for (LifecycleState s : {LifecycleState::connected, LifecycleState::active})
        if (auto ec = registry_.set_state(caller, id, s)) return ec;
    (void)registry_.set_health(caller, id, a->health(0));
    access_.audit(caller, "device.reconnect", target, "ok");
    return {};
}

std::error_code DeviceManager::restart(const policy::Principal& caller, std::string_view id) {
    const auto rec = registry_.peek(id);
    if (!rec) return RoboticsErrc::not_found;
    const std::string target = "device/" + std::string(id);
    if (auto ec = access_.authorize(caller, "device.command", target, rec->definition.tenant)) return ec;
    const auto a = find(id);
    if (!a) return RoboticsErrc::not_active;
    if (rec->state == LifecycleState::faulted) return reconnect(caller, id);
    if (rec->state != LifecycleState::active) return RoboticsErrc::invalid_transition;
    const CommandResult soft = a->execute(Command{"restart", {}});
    if (!soft.ok) {
        access_.audit(caller, "device.restart", target, "failed:" + soft.message);
        return RoboticsErrc::device_error;
    }
    if (auto ec = registry_.set_state(caller, id, LifecycleState::connected)) return ec;
    a->disconnect();
    if (auto ec = a->connect()) {
        (void)registry_.set_state(caller, id, LifecycleState::faulted);
        (void)registry_.set_health(caller, id, Health{HealthLevel::error, "restart failed: " + ec.message(), 0});
        access_.audit(caller, "device.restart", target, "failed:" + ec.message());
        return ec;
    }
    if (auto ec = registry_.set_state(caller, id, LifecycleState::active)) return ec;
    (void)registry_.set_health(caller, id, a->health(0));
    access_.audit(caller, "device.restart", target, "ok");
    return {};
}

std::error_code DeviceManager::remove(const policy::Principal& caller, std::string_view id) {
    const auto rec = registry_.peek(id);
    if (!rec) return RoboticsErrc::not_found;
    if (auto ec = access_.authorize(caller, "device.remove", "device/" + std::string(id), rec->definition.tenant)) return ec;
    if (find(id)) {
        if (auto ec = detach(caller, id)) return ec;
    }
    (void)bus_.remove_device_topics(id);
    return registry_.remove(caller, id);
}

Result<adapters::Issues> DeviceManager::configure(const policy::Principal& caller, std::string_view id,
                                                  std::map<std::string, std::string> config) {
    const auto rec = registry_.peek(id);
    if (!rec) return std::error_code(RoboticsErrc::not_found);
    if (auto ec = access_.authorize(caller, "device.update", "device/" + std::string(id), rec->definition.tenant)) return ec;
    const auto a = find(id);
    if (!a) return std::error_code(RoboticsErrc::not_active);
    adapters::Issues issues = a->apply_config(config);
    if (!adapters::has_errors(issues)) {
        auto merged = rec->definition.config;
        for (auto& [k, v] : config) merged[k] = v;
        if (auto ec = registry_.update_metadata(caller, id, rec->definition.metadata, std::move(merged))) return ec;
    }
    return issues;
}

}  // namespace blackbox::robotics
