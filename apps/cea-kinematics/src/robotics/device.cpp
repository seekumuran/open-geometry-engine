#include "blackbox/robotics/device.hpp"

#include <algorithm>
#include <set>

namespace blackbox::robotics {
namespace {

class Category final : public std::error_category {
public:
    [[nodiscard]] const char* name() const noexcept override { return "blackbox.robotics"; }
    [[nodiscard]] std::string message(int c) const override {
        switch (static_cast<RoboticsErrc>(c)) {
            case RoboticsErrc::invalid_argument: return "invalid argument";
            case RoboticsErrc::already_exists: return "already exists";
            case RoboticsErrc::not_found: return "not found";
            case RoboticsErrc::invalid_transition: return "invalid lifecycle transition";
            case RoboticsErrc::denied: return "denied by policy";
            case RoboticsErrc::topic_unknown: return "unknown topic";
            case RoboticsErrc::not_active: return "device is not connected";
            case RoboticsErrc::schema_mismatch: return "message schema does not match topic";
            case RoboticsErrc::invalid_message: return "invalid message";
            case RoboticsErrc::backpressure: return "subscriber queue full";
            case RoboticsErrc::closed: return "closed";
            case RoboticsErrc::device_error: return "device error";
        }
        return "unknown robotics error";
    }
};

}  // namespace

const std::error_category& robotics_category() noexcept {
    static const Category c;
    return c;
}
std::error_code make_error_code(RoboticsErrc code) noexcept { return {static_cast<int>(code), robotics_category()}; }

std::string_view to_string(DeviceType t) noexcept {
    switch (t) {
        case DeviceType::rover: return "rover";
        case DeviceType::quadcopter: return "quadcopter";
        case DeviceType::generic_sensor: return "generic_sensor";
    }
    return "?";
}
std::string_view to_string(LifecycleState s) noexcept {
    switch (s) {
        case LifecycleState::registered: return "registered";
        case LifecycleState::connected: return "connected";
        case LifecycleState::active: return "active";
        case LifecycleState::faulted: return "faulted";
        case LifecycleState::retired: return "retired";
    }
    return "?";
}
std::string_view to_string(HealthLevel l) noexcept {
    switch (l) {
        case HealthLevel::unknown: return "unknown";
        case HealthLevel::ok: return "ok";
        case HealthLevel::warning: return "warning";
        case HealthLevel::error: return "error";
    }
    return "?";
}
std::string_view to_string(SensorKind k) noexcept {
    switch (k) {
        case SensorKind::lidar: return "lidar";
        case SensorKind::gps: return "gps";
        case SensorKind::imu: return "imu";
        case SensorKind::camera: return "camera";
        case SensorKind::generic: return "generic";
        case SensorKind::status: return "status";
        case SensorKind::geometry: return "geometry";
    }
    return "?";
}
std::string_view schema_for(SensorKind k) noexcept {
    switch (k) {
        case SensorKind::lidar: return "PointCloud";
        case SensorKind::gps: return "GpsFix";
        case SensorKind::imu: return "Imu";
        case SensorKind::camera: return "CameraFrame";
        case SensorKind::generic: return "Scalar";
        case SensorKind::status: return "Generic";
        case SensorKind::geometry: return "TriangleMesh";
    }
    return "Generic";
}

bool can_transition(LifecycleState from, LifecycleState to) noexcept {
    using S = LifecycleState;
    if (from == S::retired) return false;
    if (to == S::retired) return true;
    switch (from) {
        case S::registered: return to == S::connected;
        case S::connected: return to == S::active || to == S::registered || to == S::faulted;
        case S::active: return to == S::connected || to == S::faulted;
        case S::faulted: return to == S::connected || to == S::registered;
        case S::retired: return false;
    }
    return false;
}

bool valid_identifier(std::string_view t) noexcept {
    if (t.empty() || t.size() > 64) return false;
    return std::all_of(t.begin(), t.end(), [](char c) {
        return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '-' ||
               c == '.';
    });
}

std::string topic_name(std::string_view device_id, std::string_view capability) {
    std::string s = "/";
    s += device_id;
    s += '/';
    s += capability;
    return s;
}

adapters::Issues validate(const DeviceDefinition& d) {
    adapters::Issues issues;
    if (!valid_identifier(d.id)) adapters::add_error(issues, "device.id", "device.id", "must be 1-64 chars of [A-Za-z0-9_.-]");
    if (d.tenant.empty()) adapters::add_error(issues, "device.tenant", "device.tenant", "tenant is required");
    if (d.display_name.size() > 256) adapters::add_error(issues, "device.name", "device.display_name", "longer than 256 bytes");
    if (d.metadata.size() > 64 || d.config.size() > 64)
        adapters::add_error(issues, "device.size", "device.metadata", "metadata/config limited to 64 entries");
    for (const auto* m : {&d.metadata, &d.config})
        for (const auto& [k, v] : *m)
            if (k.empty() || k.size() > 128 || v.size() > 1024)
                adapters::add_error(issues, "device.entry", "device.metadata", "empty/oversized key or value: '" + k + "'");
    if (d.capabilities.size() > 32) adapters::add_error(issues, "device.capabilities", "device.capabilities", "more than 32");
    std::set<std::string> names;
    for (std::size_t i = 0; i < d.capabilities.size(); ++i) {
        const Capability& c = d.capabilities[i];
        const std::string path = "device.capabilities[" + std::to_string(i) + "]";
        if (!valid_identifier(c.name)) adapters::add_error(issues, "capability.name", path, "invalid name");
        else if (!names.insert(c.name).second) adapters::add_error(issues, "capability.duplicate", path, "duplicate name '" + c.name + "'");
        if (!(c.rate_hz >= 0) || c.rate_hz > 1e6) adapters::add_error(issues, "capability.rate", path, "rate_hz out of range");
        if (c.frame_id.size() > 128) adapters::add_error(issues, "capability.frame", path, "frame_id too long");
    }
    return issues;
}

}  // namespace blackbox::robotics
