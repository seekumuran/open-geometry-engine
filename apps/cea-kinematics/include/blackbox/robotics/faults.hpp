#pragma once

// bb-robotics / faults: the deterministic fault vocabulary of the virtual devices. A fault is a
// scheduled window [from_ns, to_ns) on the device's poll clock, aimed at one sensor (target = its
// capability name) or at the whole device (empty target). Faults carry no randomness of their own:
// `telemetry_loss` decides per message with a hash of (seed, topic, timestamp), so the same schedule
// and the same poll times always lose the same messages.
//
//   sensor_dropout    the sensor produces nothing                          health: warning
//   gps_loss          GPS keeps publishing but reports "no fix"            health: warning   (gps only)
//   lidar_interrupt   the LiDAR stops scanning                             health: error     (lidar only)
//   imu_failure       the IMU stops producing samples                      health: error     (imu only)
//   invalid_readings  readings are published flagged quality=invalid       health: warning
//   telemetry_delay   messages are held back `param` seconds (timestamps stay the measurement time)
//   telemetry_loss    each message is dropped with probability `param`
// Device disconnection and restart are lifecycle operations (commands "drop_link", "restart"), not windows.

#include "blackbox/adapters/types.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>

namespace blackbox::robotics {

enum class FaultKind : std::uint8_t {
    sensor_dropout = 1,
    gps_loss,
    lidar_interrupt,
    imu_failure,
    invalid_readings,
    telemetry_delay,
    telemetry_loss,
};

[[nodiscard]] std::string_view to_string(FaultKind kind) noexcept;
[[nodiscard]] std::optional<FaultKind> parse_fault_kind(std::string_view name) noexcept;

struct FaultSpec {
    std::uint32_t id{0};
    FaultKind kind{FaultKind::sensor_dropout};
    std::string target;        ///< capability name, empty = every sensor of the device
    std::int64_t from_ns{0};
    std::int64_t to_ns{0};     ///< exclusive
    double param{0};           ///< delay seconds or loss probability, where applicable
    [[nodiscard]] bool active(std::int64_t now_ns) const noexcept { return now_ns >= from_ns && now_ns < to_ns; }
};

inline constexpr std::size_t kMaxFaults = 64;
inline constexpr double kMaxFaultSeconds = 3600.0;
inline constexpr double kMaxDelaySeconds = 30.0;

/// Parses "kind", "target", "seconds", "param" (as sent by the `inject_fault` command) into a spec whose window
/// is [0, seconds*1e9) relative; the device shifts it to its poll clock. Every problem is an Issue.
[[nodiscard]] adapters::Issues parse_fault(const std::map<std::string, std::string>& args, FaultSpec& out);

}  // namespace blackbox::robotics
