#pragma once

// bb-robotics / hal: hardware abstraction layer. Five narrow interfaces, one per concern, so a
// real adapter (serial, CAN, UDP, ...) and a simulator are interchangeable and individually
// mockable. No concrete hardware protocol is assumed anywhere in this module; real adapters
// are future work and unverified until physical hardware exists.
//
//   DeviceLink      communication / lifecycle   connect, disconnect, connected
//   TelemetrySource telemetry ingestion         poll(now_ns) -> messages
//   CommandExecutor command execution           execute(Command) -> CommandResult
//   Configurable    configuration               apply_config(key/values) -> Issues
//   DeviceAdapter   = all of the above + describe() + health()
//
// DeviceManager (manager.hpp) is the only component that drives these against the registry,
// bus and policy; adapters never see principals, policy or the bus.

#include "blackbox/robotics/device.hpp"
#include "blackbox/robotics/telemetry.hpp"

#include <map>
#include <string>
#include <vector>

namespace blackbox::robotics {

struct Command {
    std::string name;                          ///< e.g. "start", "stop", "set_rate"
    std::map<std::string, std::string> args;
};

struct CommandResult {
    bool ok{false};
    std::string message;
};

class DeviceLink {
public:
    virtual ~DeviceLink() = default;
    [[nodiscard]] virtual std::error_code connect() = 0;
    virtual void disconnect() = 0;
    [[nodiscard]] virtual bool connected() const = 0;
};

class TelemetrySource {
public:
    virtual ~TelemetrySource() = default;
    /// Appends whatever the device produced up to `now_ns`. Messages must carry the device's
    /// own measurement timestamps; topics are filled by the manager if left empty.
    [[nodiscard]] virtual std::error_code poll(std::int64_t now_ns, std::vector<Message>& out) = 0;
};

class CommandExecutor {
public:
    virtual ~CommandExecutor() = default;
    [[nodiscard]] virtual CommandResult execute(const Command& command) = 0;
};

class Configurable {
public:
    virtual ~Configurable() = default;
    /// Validates and applies; a rejected key/value is an Issue and is not applied.
    [[nodiscard]] virtual adapters::Issues apply_config(const std::map<std::string, std::string>& config) = 0;
};

class DeviceAdapter : public DeviceLink, public TelemetrySource, public CommandExecutor, public Configurable {
public:
    [[nodiscard]] virtual DeviceDefinition describe() const = 0;
    /// Identity without building the full definition (the manager asks on every pump).
    [[nodiscard]] virtual std::string id() const { return describe().id; }
    [[nodiscard]] virtual Health health(std::int64_t now_ns) const = 0;
};

}  // namespace blackbox::robotics
