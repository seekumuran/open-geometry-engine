#include "blackbox/robotics/faults.hpp"

#include "blackbox/robotics/sensors.hpp"

#include <cmath>

namespace blackbox::robotics {

std::string_view to_string(FaultKind k) noexcept {
    switch (k) {
        case FaultKind::sensor_dropout: return "sensor_dropout";
        case FaultKind::gps_loss: return "gps_loss";
        case FaultKind::lidar_interrupt: return "lidar_interrupt";
        case FaultKind::imu_failure: return "imu_failure";
        case FaultKind::invalid_readings: return "invalid_readings";
        case FaultKind::telemetry_delay: return "telemetry_delay";
        case FaultKind::telemetry_loss: return "telemetry_loss";
    }
    return "?";
}

std::optional<FaultKind> parse_fault_kind(std::string_view n) noexcept {
    for (const FaultKind k : {FaultKind::sensor_dropout, FaultKind::gps_loss, FaultKind::lidar_interrupt, FaultKind::imu_failure,
                              FaultKind::invalid_readings, FaultKind::telemetry_delay, FaultKind::telemetry_loss})
        if (to_string(k) == n) return k;
    return std::nullopt;
}

adapters::Issues parse_fault(const std::map<std::string, std::string>& args, FaultSpec& out) {
    adapters::Issues issues;
    FaultSpec f;
    const auto get = [&](const char* k) -> const std::string* {
        const auto it = args.find(k);
        return it == args.end() ? nullptr : &it->second;
    };
    for (const auto& [k, v] : args)
        if (k != "kind" && k != "target" && k != "seconds" && k != "param" && k != "start_in")
            adapters::add_error(issues, "fault.unknown", "fault." + k, "unknown argument");
    const std::string* kind = get("kind");
    const auto parsed = kind ? parse_fault_kind(*kind) : std::nullopt;
    if (!parsed) {
        adapters::add_error(issues, "fault.kind", "fault.kind",
                            "must be one of sensor_dropout, gps_loss, lidar_interrupt, imu_failure, invalid_readings, telemetry_delay, telemetry_loss");
        return issues;
    }
    f.kind = *parsed;
    if (const std::string* t = get("target")) {
        if (!valid_identifier(*t)) adapters::add_error(issues, "fault.target", "fault.target", "not a valid capability name");
        f.target = *t;
    }
    double seconds = 0;
    const std::string* s = get("seconds");
    if (s == nullptr || !detail::parse_double(*s, seconds) || !(seconds >= 0.1 && seconds <= kMaxFaultSeconds))
        adapters::add_error(issues, "fault.seconds", "fault.seconds", "must be a number in [0.1, 3600]");
    double start_in = 0;
    if (const std::string* si = get("start_in"); si && (!detail::parse_double(*si, start_in) || !(start_in >= 0 && start_in <= kMaxFaultSeconds)))
        adapters::add_error(issues, "fault.start_in", "fault.start_in", "must be a number in [0, 3600]");
    double param = 0;
    const std::string* p = get("param");
    const bool has_param = p != nullptr;
    if (has_param && !detail::parse_double(*p, param)) adapters::add_error(issues, "fault.param", "fault.param", "must be a number");
    if (f.kind == FaultKind::telemetry_delay && !(has_param && param >= 0.01 && param <= kMaxDelaySeconds))
        adapters::add_error(issues, "fault.param", "fault.param", "telemetry_delay needs param = delay in seconds, [0.01, 30]");
    if (f.kind == FaultKind::telemetry_loss && !(has_param && param > 0 && param <= 1))
        adapters::add_error(issues, "fault.param", "fault.param", "telemetry_loss needs param = loss probability in (0, 1]");
    if (has_param && f.kind != FaultKind::telemetry_delay && f.kind != FaultKind::telemetry_loss)
        adapters::add_error(issues, "fault.param", "fault.param", "only telemetry_delay and telemetry_loss take param");
    f.from_ns = static_cast<std::int64_t>(start_in * 1e9);
    f.to_ns = f.from_ns + static_cast<std::int64_t>(seconds * 1e9);
    f.param = param;
    if (!adapters::has_errors(issues)) out = f;
    return issues;
}

}  // namespace blackbox::robotics
