#pragma once

// bb-robotics / device: the robotics domain model (identity, type, lifecycle, health,
// capabilities, configuration) and the error vocabulary shared by the module.
// Pure value types: no I/O, no hardware assumptions. Hardware plugs in through hal.hpp.

#include "blackbox/adapters/types.hpp"

#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <system_error>
#include <variant>
#include <vector>

namespace blackbox::robotics {

enum class RoboticsErrc {
    invalid_argument = 1,
    already_exists,
    not_found,
    invalid_transition,
    denied,            ///< Refused by the policy engine.
    topic_unknown,
    not_active,        ///< Publishing device is not connected/active.
    schema_mismatch,
    invalid_message,
    backpressure,      ///< A subscriber with the `reject` policy had a full queue.
    closed,
    device_error,      ///< The hardware adapter reported a failure.
};

[[nodiscard]] const std::error_category& robotics_category() noexcept;
[[nodiscard]] std::error_code make_error_code(RoboticsErrc code) noexcept;

template <typename T>
using Result = std::variant<T, std::error_code>;

enum class DeviceType : std::uint8_t { rover = 1, quadcopter = 2, generic_sensor = 3 };
[[nodiscard]] std::string_view to_string(DeviceType type) noexcept;

enum class LifecycleState : std::uint8_t { registered = 0, connected, active, faulted, retired };
[[nodiscard]] std::string_view to_string(LifecycleState state) noexcept;
/// registered->connected; connected->active|registered|faulted; active->connected|faulted;
/// faulted->connected|registered; any non-retired->retired; retired is terminal.
[[nodiscard]] bool can_transition(LifecycleState from, LifecycleState to) noexcept;

enum class HealthLevel : std::uint8_t { unknown = 0, ok, warning, error };
[[nodiscard]] std::string_view to_string(HealthLevel level) noexcept;

struct Health {
    HealthLevel level{HealthLevel::unknown};
    std::string message;
    std::int64_t updated_ns{0};
    friend bool operator==(const Health&, const Health&) = default;
};

enum class SensorKind : std::uint8_t { lidar = 1, gps, imu, camera, generic, status, geometry };
[[nodiscard]] std::string_view to_string(SensorKind kind) noexcept;

/// One thing a device can produce. Each capability becomes one topic named
/// "/<device_id>/<name>" carrying the schema implied by `kind`.
struct Capability {
    SensorKind kind{SensorKind::generic};
    std::string name;      ///< Topic suffix: [A-Za-z0-9_.-]{1,64}
    double rate_hz{0};     ///< Nominal rate; 0 = unspecified.
    std::string frame_id;  ///< Coordinate frame the data is expressed in.
    friend bool operator==(const Capability&, const Capability&) = default;
};

/// The schema name messages of `kind` must carry ("PointCloud", "GpsFix", ...).
[[nodiscard]] std::string_view schema_for(SensorKind kind) noexcept;

struct DeviceDefinition {
    std::string id;            ///< [A-Za-z0-9_.-]{1,64}
    DeviceType type{DeviceType::generic_sensor};
    std::string tenant;        ///< Policy tenant that owns the device (required).
    std::string display_name;
    std::map<std::string, std::string> metadata;  ///< Free-form, bounded (<=64 entries).
    std::vector<Capability> capabilities;
    std::map<std::string, std::string> config;
    friend bool operator==(const DeviceDefinition&, const DeviceDefinition&) = default;
};

struct DeviceRecord {
    DeviceDefinition definition;
    LifecycleState state{LifecycleState::registered};
    Health health;
    std::uint64_t revision{1};  ///< Incremented on every change.
};

/// Validates a definition; every problem is an Issue (path "device.<field>").
[[nodiscard]] adapters::Issues validate(const DeviceDefinition& definition);
[[nodiscard]] bool valid_identifier(std::string_view text) noexcept;
[[nodiscard]] std::string topic_name(std::string_view device_id, std::string_view capability);

}  // namespace blackbox::robotics

template <>
struct std::is_error_code_enum<blackbox::robotics::RoboticsErrc> : std::true_type {};
