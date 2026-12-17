#include "blackbox/robotics/registry.hpp"

namespace blackbox::robotics {

std::error_code DeviceRegistry::register_device(const policy::Principal& caller, DeviceDefinition def) {
    if (adapters::has_errors(validate(def))) return RoboticsErrc::invalid_argument;
    const std::string target = "device/" + def.id;
    if (auto ec = access_.authorize(caller, "device.register", target, def.tenant)) return ec;
    {
        const std::lock_guard lock(mutex_);
        DeviceRecord rec;
        rec.definition = def;
        if (!devices_.try_emplace(def.id, std::move(rec)).second) return RoboticsErrc::already_exists;
    }
    access_.audit(caller, "device.register", target, "ok");
    return {};
}

Result<DeviceRecord> DeviceRegistry::get(const policy::Principal& caller, std::string_view id) const {
    std::optional<DeviceRecord> rec = peek(id);
    if (!rec) return std::error_code(RoboticsErrc::not_found);
    if (auto ec = access_.authorize(caller, "device.read", "device/" + std::string(id), rec->definition.tenant)) return ec;
    return *rec;
}

std::vector<DeviceRecord> DeviceRegistry::list(const policy::Principal& caller) const {
    std::vector<DeviceRecord> all;
    {
        const std::lock_guard lock(mutex_);
        for (const auto& [id, rec] : devices_) all.push_back(rec);
    }
    std::vector<DeviceRecord> out;
    for (auto& rec : all)
        if (!access_.authorize(caller, "device.read", "device/" + rec.definition.id, rec.definition.tenant))
            out.push_back(std::move(rec));
    return out;
}

std::error_code DeviceRegistry::update_metadata(const policy::Principal& caller, std::string_view id,
                                                std::map<std::string, std::string> metadata,
                                                std::map<std::string, std::string> config) {
    const std::string target = "device/" + std::string(id);
    std::optional<DeviceRecord> rec = peek(id);
    if (!rec) return RoboticsErrc::not_found;
    if (auto ec = access_.authorize(caller, "device.update", target, rec->definition.tenant)) return ec;
    DeviceDefinition candidate = rec->definition;
    candidate.metadata = std::move(metadata);
    candidate.config = std::move(config);
    if (adapters::has_errors(validate(candidate))) return RoboticsErrc::invalid_argument;
    {
        const std::lock_guard lock(mutex_);
        auto it = devices_.find(id);
        if (it == devices_.end()) return RoboticsErrc::not_found;
        it->second.definition = std::move(candidate);
        ++it->second.revision;
    }
    access_.audit(caller, "device.update", target, "ok");
    return {};
}

std::error_code DeviceRegistry::set_state(const policy::Principal& caller, std::string_view id, LifecycleState to) {
    const std::string target = "device/" + std::string(id);
    std::optional<DeviceRecord> rec = peek(id);
    if (!rec) return RoboticsErrc::not_found;
    if (auto ec = access_.authorize(caller, "device.update", target, rec->definition.tenant)) return ec;
    {
        const std::lock_guard lock(mutex_);
        auto it = devices_.find(id);
        if (it == devices_.end()) return RoboticsErrc::not_found;
        if (!can_transition(it->second.state, to)) return RoboticsErrc::invalid_transition;
        it->second.state = to;
        ++it->second.revision;
    }
    access_.audit(caller, "device.state", target, std::string(to_string(to)));
    return {};
}

std::error_code DeviceRegistry::set_health(const policy::Principal& caller, std::string_view id, Health health) {
    std::optional<DeviceRecord> rec = peek(id);
    if (!rec) return RoboticsErrc::not_found;
    if (auto ec = access_.authorize(caller, "device.update", "device/" + std::string(id), rec->definition.tenant)) return ec;
    const std::lock_guard lock(mutex_);
    auto it = devices_.find(id);
    if (it == devices_.end()) return RoboticsErrc::not_found;
    it->second.health = std::move(health);
    ++it->second.revision;
    return {};
}

std::error_code DeviceRegistry::remove(const policy::Principal& caller, std::string_view id) {
    const std::string target = "device/" + std::string(id);
    std::optional<DeviceRecord> rec = peek(id);
    if (!rec) return RoboticsErrc::not_found;
    if (auto ec = access_.authorize(caller, "device.remove", target, rec->definition.tenant)) return ec;
    {
        const std::lock_guard lock(mutex_);
        if (devices_.erase(std::string(id)) == 0) return RoboticsErrc::not_found;
    }
    access_.audit(caller, "device.remove", target, "ok");
    return {};
}

std::size_t DeviceRegistry::register_discovered(const policy::Principal& caller, DeviceDiscovery& discovery) {
    std::size_t added = 0;
    for (DeviceDefinition& d : discovery.discover())
        if (!register_device(caller, std::move(d))) ++added;
    return added;
}

std::optional<DeviceRecord> DeviceRegistry::peek(std::string_view id) const {
    const std::lock_guard lock(mutex_);
    const auto it = devices_.find(id);
    if (it == devices_.end()) return std::nullopt;
    return it->second;
}

}  // namespace blackbox::robotics
