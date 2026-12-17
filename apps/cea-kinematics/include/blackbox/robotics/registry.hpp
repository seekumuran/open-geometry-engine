#pragma once

// bb-robotics / registry: thread-safe in-memory device registry. Every operation takes the
// calling policy::Principal and is authorized through AccessControl (tenant isolation comes
// from the existing PolicyEngine). Reads of other tenants' devices are filtered out of list().

#include "blackbox/robotics/access.hpp"
#include "blackbox/robotics/device.hpp"

#include <map>
#include <mutex>
#include <vector>

namespace blackbox::robotics {

/// Source of candidate devices (a bus scan, a config file, a simulator fleet).
class DeviceDiscovery {
public:
    virtual ~DeviceDiscovery() = default;
    [[nodiscard]] virtual std::vector<DeviceDefinition> discover() = 0;
};

class DeviceRegistry {
public:
    explicit DeviceRegistry(AccessControl& access) : access_(access) {}

    /// invalid_argument (validation), already_exists, denied.
    [[nodiscard]] std::error_code register_device(const policy::Principal& caller, DeviceDefinition definition);
    [[nodiscard]] Result<DeviceRecord> get(const policy::Principal& caller, std::string_view id) const;
    /// Devices the caller may read, ordered by id.
    [[nodiscard]] std::vector<DeviceRecord> list(const policy::Principal& caller) const;
    /// Replaces metadata and config (id/type/tenant/capabilities are immutable).
    [[nodiscard]] std::error_code update_metadata(const policy::Principal& caller, std::string_view id,
                                                  std::map<std::string, std::string> metadata,
                                                  std::map<std::string, std::string> config);
    [[nodiscard]] std::error_code set_state(const policy::Principal& caller, std::string_view id, LifecycleState to);
    [[nodiscard]] std::error_code set_health(const policy::Principal& caller, std::string_view id, Health health);
    [[nodiscard]] std::error_code remove(const policy::Principal& caller, std::string_view id);
    /// Registers every discovered device not yet present; returns how many were added.
    [[nodiscard]] std::size_t register_discovered(const policy::Principal& caller, DeviceDiscovery& discovery);

    /// Unchecked snapshot for in-process components that have already authorized the caller.
    [[nodiscard]] std::optional<DeviceRecord> peek(std::string_view id) const;

private:
    AccessControl& access_;
    mutable std::mutex mutex_;
    std::map<std::string, DeviceRecord, std::less<>> devices_;
};

}  // namespace blackbox::robotics
