#pragma once

// bb-robotics / manager: drives DeviceAdapters against the registry (lifecycle + health), the
// topic bus (telemetry) and policy (commands). The only place hardware and platform meet.

#include "blackbox/robotics/bus.hpp"
#include "blackbox/robotics/hal.hpp"

#include <memory>
#include <mutex>

namespace blackbox::robotics {

struct PumpStats {
    std::size_t published{0};
    std::size_t backpressured{0};  ///< published, but at least one subscriber refused it
    std::size_t rejected{0};       ///< refused by validation/policy/state
    std::size_t faulted{0};        ///< devices moved to `faulted` because poll() failed
};

class DeviceManager {
public:
    DeviceManager(AccessControl& access, DeviceRegistry& registry, TopicBus& bus)
        : access_(access), registry_(registry), bus_(bus) {}

    /// Registers the device (if new) and one topic per capability, connects the adapter and
    /// moves it registered -> connected -> active. Any failure rolls back to `registered`.
    [[nodiscard]] std::error_code attach(const policy::Principal& caller, std::shared_ptr<DeviceAdapter> adapter);
    [[nodiscard]] std::error_code detach(const policy::Principal& caller, std::string_view id);

    /// Polls every attached adapter once and publishes the result as `caller`.
    PumpStats pump(const policy::Principal& caller, std::int64_t now_ns);

    /// Policy action "device.command" (pass the verified co-signer for dual-control rules).
    [[nodiscard]] Result<CommandResult> command(const policy::Principal& caller, std::string_view id, const Command& command,
                                                const policy::Principal* approver = nullptr);
    /// Re-establishes the link of an attached device that is `faulted` (policy action
    /// "device.command"): faulted -> connected -> active.
    [[nodiscard]] std::error_code reconnect(const policy::Principal& caller, std::string_view id);
    /// Power-cycles an attached device (policy action "device.command"): soft-resets its simulation/driver state, then
    /// cycles the link active -> connected -> (disconnect, connect) -> active. A faulted device is reconnected instead.
    /// Topics and subscriptions are untouched, so subscribers see the stream resume without re-subscribing.
    [[nodiscard]] std::error_code restart(const policy::Principal& caller, std::string_view id);
    /// Detaches (if attached), unregisters the device's topics (closing their subscriptions) and removes it from the
    /// registry (policy action "device.remove": checked before anything is changed).
    [[nodiscard]] std::error_code remove(const policy::Principal& caller, std::string_view id);
    [[nodiscard]] bool attached(std::string_view id) const { return find(id) != nullptr; }
    /// Applies config to the hardware first; only a clean result is stored in the registry.
    [[nodiscard]] Result<adapters::Issues> configure(const policy::Principal& caller, std::string_view id,
                                                     std::map<std::string, std::string> config);

private:
    [[nodiscard]] std::shared_ptr<DeviceAdapter> find(std::string_view id) const;

    AccessControl& access_;
    DeviceRegistry& registry_;
    TopicBus& bus_;
    mutable std::mutex mutex_;
    std::map<std::string, std::shared_ptr<DeviceAdapter>, std::less<>> adapters_;
};

}  // namespace blackbox::robotics
