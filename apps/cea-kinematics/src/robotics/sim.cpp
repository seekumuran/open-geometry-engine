#include "blackbox/robotics/sim.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <set>

namespace blackbox::robotics {
namespace {

using detail::format_double;
using detail::parse_double;

constexpr std::int64_t kSecondNs = 1'000'000'000;

/// The generic scalar sensor: a seeded sine wave. Also the smallest example of a SensorModel.
class ScalarModel final : public SensorModel {
public:
    ScalarModel() { rate_hz_ = 10.0; }
    [[nodiscard]] SensorKind kind() const noexcept override { return SensorKind::generic; }
    [[nodiscard]] const std::string& name() const noexcept override { return name_; }
    [[nodiscard]] std::string frame_id() const override { return "sensor"; }
    [[nodiscard]] adapters::Issues configure(const std::map<std::string, std::string>& params) override {
        adapters::Issues issues;
        double rate = rate_hz_, amp = amplitude_, noise = noise_;
        for (const auto& [k, v] : params) {
            double x = 0;
            const bool ok = parse_double(v, x);
            if (k == "rate_hz" && ok && x > 0 && x <= 1000) rate = x;
            else if (k == "amplitude" && ok && x >= 0 && x <= 1e6) amp = x;
            else if (k == "noise" && ok && x >= 0 && x <= 1e6) noise = x;
            else if (k == "rate_hz" || k == "amplitude" || k == "noise")
                adapters::add_error(issues, "config.value", "config.sensor." + k, "number out of range");
            else adapters::add_error(issues, "config.unknown", "config.sensor." + k, "unknown parameter");
        }
        if (!adapters::has_errors(issues)) {
            rate_hz_ = rate;
            amplitude_ = amp;
            noise_ = noise;
        }
        return issues;
    }
    [[nodiscard]] std::map<std::string, std::string> config() const override {
        return {{"rate_hz", format_double(rate_hz_)}, {"amplitude", format_double(amplitude_)}, {"noise", format_double(noise_)}};
    }
    [[nodiscard]] Message sample(const SampleContext& ctx, SampleMode) const override {
        Rng rng(ctx.seed, hash_string(name_), ctx.now_ns);
        return make_scalar({}, {}, "sensor", ctx.now_ns, amplitude_ * std::sin(ctx.sim_t) + noise_ * rng.gauss(), "arb");
    }
    [[nodiscard]] std::unique_ptr<SensorModel> clone() const override { return std::make_unique<ScalarModel>(*this); }

private:
    std::string name_{"sensor"};
    double amplitude_{1.0}, noise_{0.01};
};

const VehicleState& static_state() {
    static const VehicleState s{};
    return s;
}

std::string describe_fault(const FaultSpec& f) {
    switch (f.kind) {
        case FaultKind::gps_loss: return "gps fix lost";
        case FaultKind::lidar_interrupt: return "lidar interrupted";
        case FaultKind::imu_failure: return "imu failed";
        case FaultKind::sensor_dropout: return (f.target.empty() ? std::string("all sensors") : f.target) + " dropout";
        case FaultKind::invalid_readings: return (f.target.empty() ? std::string("all sensors") : f.target) + " invalid readings";
        case FaultKind::telemetry_delay: return "telemetry delayed " + format_double(f.param) + " s";
        case FaultKind::telemetry_loss: return "telemetry loss p=" + format_double(f.param);
    }
    return "fault";
}

HealthLevel severity_of(FaultKind k) {
    return (k == FaultKind::lidar_interrupt || k == FaultKind::imu_failure) ? HealthLevel::error : HealthLevel::warning;
}

bool kind_applies(FaultKind k, SensorKind s) {
    switch (k) {
        case FaultKind::gps_loss: return s == SensorKind::gps;
        case FaultKind::lidar_interrupt: return s == SensorKind::lidar;
        case FaultKind::imu_failure: return s == SensorKind::imu;
        default: return true;
    }
}

}  // namespace

SimulatedDevice::SimulatedDevice(SimOptions o) : opt_(std::move(o)) {
    env_ = Environment::preset(opt_.environment).value_or(Environment::street());
    if (!opt_.environment_objects.empty()) (void)env_.add_from_spec(opt_.environment_objects);
    if (opt_.environment_mesh) (void)env_.add_mesh(opt_.environment_mesh, opt_.mesh_offset, opt_.mesh_name.empty() ? std::string("mesh") : opt_.mesh_name, opt_.mesh_reflectivity);
    DroneParams dp;
    dp.radius_m = opt_.circle_radius_m;
    dp.period_s = opt_.circle_period_s;
    dp.altitude_m = opt_.altitude_m;
    dp.trajectory = opt_.trajectory;
    dp.start_flying = opt_.start_flying;
    drone_ = DroneVehicle(dp);
    RoverParams rp;
    rp.start_x = opt_.rover_start_x;
    rp.start_y = opt_.rover_start_y;
    rp.start_yaw = opt_.rover_start_yaw;
    rover_ = RoverVehicle(rp);
    switch (opt_.type) {
        case DeviceType::rover: {
            LidarConfig lc;
            lc.rings = static_cast<int>(opt_.lidar_rings);
            lc.h_res_deg = 360.0 / static_cast<double>(std::max<std::size_t>(1, opt_.lidar_points));
            lc.mount_height_m = opt_.lidar_height_m;
            slots_.push_back({std::make_unique<LidarModel>(lc), 0, {}});
            break;
        }
        case DeviceType::quadcopter: {
            GpsConfig gc;
            gc.base_lat_deg = opt_.base_lat_deg;
            gc.base_lon_deg = opt_.base_lon_deg;
            slots_.push_back({std::make_unique<GpsModel>(gc), 0, {}});
            slots_.push_back({std::make_unique<ImuModel>(), 0, {}});
            break;
        }
        case DeviceType::generic_sensor: slots_.push_back({std::make_unique<ScalarModel>(), 0, {}}); break;
    }
}

const VehicleState& SimulatedDevice::vehicle_state() const {
    switch (opt_.type) {
        case DeviceType::rover: return rover_.state();
        case DeviceType::quadcopter: return drone_.state();
        default: return static_state();
    }
}

SimulatedDevice::Slot* SimulatedDevice::slot(std::string_view name) {
    for (Slot& s : slots_)
        if (s.sensor->name() == name) return &s;
    return nullptr;
}

bool SimulatedDevice::has_kind(SensorKind k) const {
    return std::any_of(slots_.begin(), slots_.end(), [k](const Slot& s) { return s.sensor->kind() == k; });
}

// --- link ------------------------------------------------------------------------------------------
std::error_code SimulatedDevice::connect() {
    const std::lock_guard lock(mu_);
    if (fail_connect_) return RoboticsErrc::device_error;
    if (ever_connected_) {  // a reconnect: whatever was in flight before the outage is stale
        ++reconnects_;
        last_geometry_ns_ = 0;   // the geometry is published again at the first poll after the outage
        delayed_.clear();
        last_release_.clear();
        for (Slot& s : slots_) s.next_due_ns = 0;
        last_poll_ns_ = -1;
    }
    ever_connected_ = true;
    connected_ = true;
    return {};
}
void SimulatedDevice::disconnect() {
    const std::lock_guard lock(mu_);
    connected_ = false;
}
bool SimulatedDevice::connected() const {
    const std::lock_guard lock(mu_);
    return connected_;
}
void SimulatedDevice::set_fail_connect(bool fail) {
    const std::lock_guard lock(mu_);
    fail_connect_ = fail;
}

// --- description ------------------------------------------------------------------------------------
std::map<std::string, std::string> SimulatedDevice::config_locked() const {
    std::map<std::string, std::string> c;
    c["rate_hz"] = slots_.empty() ? "0" : format_double(slots_.front().sensor->rate_hz());
    c["time_scale"] = format_double(time_scale_);
    c["seed"] = std::to_string(opt_.seed);
    c["environment"] = opt_.environment;
    if (opt_.environment_mesh) {
        c["environment.mesh"] = opt_.mesh_name;
        c["environment.mesh_offset"] = format_double(opt_.mesh_offset.x) + "," + format_double(opt_.mesh_offset.y) + "," + format_double(opt_.mesh_offset.z);
        c["environment.mesh_reflectivity"] = format_double(static_cast<double>(opt_.mesh_reflectivity));
    }
    for (const Slot& s : slots_)
        for (const auto& [k, v] : s.sensor->config()) c[s.sensor->name() + "." + k] = v;
    if (opt_.type == DeviceType::quadcopter) {
        const DroneParams& p = drone_.params();
        c["flight.trajectory"] = p.trajectory == DroneParams::Trajectory::circle ? "circle" : p.trajectory == DroneParams::Trajectory::line ? "line" : "hover";
        c["flight.radius_m"] = format_double(p.radius_m);
        c["flight.period_s"] = format_double(p.period_s);
        c["flight.altitude_m"] = format_double(p.altitude_m);
        c["flight.speed_mps"] = format_double(p.speed_mps);
        c["flight.climb_mps"] = format_double(p.climb_mps);
    } else if (opt_.type == DeviceType::rover) {
        const RoverParams& p = rover_.params();
        c["rover.radius_m"] = format_double(p.radius_m);
        c["rover.max_speed_mps"] = format_double(p.max_speed_mps);
        c["rover.max_yaw_rate"] = format_double(p.max_yaw_rate);
        c["rover.accel_mps2"] = format_double(p.accel_mps2);
    }
    return c;
}

DeviceDefinition SimulatedDevice::describe() const {
    const std::lock_guard lock(mu_);
    DeviceDefinition d;
    d.id = opt_.id;
    d.type = opt_.type;
    d.tenant = opt_.tenant;
    d.display_name = "simulated " + std::string(to_string(opt_.type));
    d.metadata["simulated"] = "true";
    d.metadata["virtual"] = "true";
    d.metadata["hardware"] = "none: software-defined device, not physical hardware";
    d.metadata["sim.seed"] = std::to_string(opt_.seed);
    d.metadata["sim.environment"] = opt_.environment;
    if (opt_.environment_mesh) {
        d.metadata["sim.mesh"] = opt_.mesh_name;
        d.metadata["sim.mesh_hash"] = opt_.environment_mesh->content_hash();
    }
    d.config = config_locked();
    for (const Slot& s : slots_) d.capabilities.push_back(s.sensor->capability());
    if (opt_.status_topic) d.capabilities.push_back({SensorKind::status, "status", 1.0, "device"});
    if (publishes_geometry()) d.capabilities.push_back({SensorKind::geometry, "environment", 0.1, "cea-enu"});
    return d;
}

Health SimulatedDevice::health_locked(std::int64_t now_ns) const {
    if (!connected_) return {HealthLevel::error, "disconnected", now_ns};
    HealthLevel level = HealthLevel::ok;
    std::string message;
    for (const FaultSpec& f : faults_) {
        if (!f.active(now_ns)) continue;
        level = std::max(level, severity_of(f.kind));
        if (!message.empty()) message += "; ";
        message += describe_fault(f);
    }
    if (vehicle_state().mode == "blocked") {
        level = std::max(level, HealthLevel::warning);
        message += (message.empty() ? "" : "; ") + std::string("blocked by obstacle");
    }
    if (message.empty()) message = running_ ? "streaming" : "paused";
    return {level, message, now_ns};
}

Health SimulatedDevice::health(std::int64_t now_ns) const {
    const std::lock_guard lock(mu_);
    return health_locked(now_ns);
}

// --- faults ------------------------------------------------------------------------------------------
adapters::Issues SimulatedDevice::check_fault_target(const FaultSpec& f) const {
    adapters::Issues issues;
    if (!f.target.empty()) {
        const auto it = std::find_if(slots_.begin(), slots_.end(), [&](const Slot& s) { return s.sensor->name() == f.target; });
        if (it == slots_.end())
            adapters::add_error(issues, "fault.target", "fault.target", "device has no sensor '" + f.target + "'");
        else if (!kind_applies(f.kind, it->sensor->kind()))
            adapters::add_error(issues, "fault.incompatible", "fault.kind", std::string(to_string(f.kind)) + " does not apply to sensor '" + f.target + "'");
    } else {
        const bool any = std::any_of(slots_.begin(), slots_.end(), [&](const Slot& s) { return kind_applies(f.kind, s.sensor->kind()); });
        if (!any) adapters::add_error(issues, "fault.incompatible", "fault.kind", std::string("device has no sensor that ") + std::string(to_string(f.kind)) + " applies to");
    }
    if (faults_.size() + pending_.size() >= kMaxFaults) adapters::add_error(issues, "fault.limit", "fault", "too many scheduled faults (limit 64)");
    return issues;
}

adapters::Issues SimulatedDevice::schedule_fault(FaultSpec f) {
    const std::lock_guard lock(mu_);
    adapters::Issues issues = check_fault_target(f);
    if (f.to_ns <= f.from_ns) adapters::add_error(issues, "fault.window", "fault", "empty window");
    if (adapters::has_errors(issues)) return issues;
    f.id = next_fault_id_++;
    faults_.push_back(std::move(f));
    return issues;
}

void SimulatedDevice::set_gps_dropout(std::int64_t from_ns, std::int64_t to_ns) {
    FaultSpec f;
    f.kind = FaultKind::gps_loss;
    f.target = "gps";
    f.from_ns = from_ns;
    f.to_ns = to_ns;
    (void)schedule_fault(f);
}

adapters::Issues SimulatedDevice::add_sensor(std::unique_ptr<SensorModel> sensor) {
    adapters::Issues issues;
    const std::lock_guard lock(mu_);
    if (!sensor || !valid_identifier(sensor->name())) adapters::add_error(issues, "sensor.name", "sensor", "invalid or missing sensor name");
    else if (slot(sensor->name()) != nullptr || sensor->name() == "status") adapters::add_error(issues, "sensor.duplicate", "sensor", "capability name already in use");
    else if (slots_.size() >= 16) adapters::add_error(issues, "sensor.limit", "sensor", "at most 16 sensors per device");
    if (!adapters::has_errors(issues)) slots_.push_back({std::move(sensor), 0, {}});
    return issues;
}

SimulatedDevice::Effect SimulatedDevice::effect_on(const SensorModel& sensor, std::int64_t now_ns) const {
    Effect e;
    for (const FaultSpec& f : faults_) {
        if (!f.active(now_ns)) continue;
        if (!f.target.empty() && f.target != sensor.name()) continue;
        if (!kind_applies(f.kind, sensor.kind())) continue;
        switch (f.kind) {
            case FaultKind::sensor_dropout:
                e.silent = true;
                e.why = "dropout";
                break;
            case FaultKind::lidar_interrupt:
                e.silent = true;
                e.why = "interrupted";
                break;
            case FaultKind::imu_failure:
                e.silent = true;
                e.why = "failed";
                break;
            case FaultKind::gps_loss: e.no_fix = true; break;
            case FaultKind::invalid_readings: e.invalid = true; break;
            case FaultKind::telemetry_delay: e.delay_s = std::max(e.delay_s, f.param); break;
            case FaultKind::telemetry_loss: e.loss = 1.0 - (1.0 - e.loss) * (1.0 - f.param); break;
        }
    }
    return e;
}

// --- configuration -----------------------------------------------------------------------------------
adapters::Issues SimulatedDevice::apply_config(const std::map<std::string, std::string>& config) {
    const std::lock_guard lock(mu_);
    return apply_config_locked(config);
}

adapters::Issues SimulatedDevice::apply_config_locked(const std::map<std::string, std::string>& config) {
    static const std::set<std::string, std::less<>> creation_only{"seed", "environment", "environment.objects", "environment.mesh", "environment.mesh_offset", "environment.mesh_reflectivity", "status_topic", "flight.trajectory",
                                                                 "flight.radius_m", "flight.period_s", "flight.altitude_m", "flight.start_flying",
                                                                 "rover.start_x", "rover.start_y", "rover.start_yaw"};
    adapters::Issues issues;
    if (config.size() > 256) {
        adapters::add_error(issues, "config.size", "config", "too many keys");
        return issues;
    }
    std::map<std::string, std::map<std::string, std::string>> per_sensor;
    RoverParams rp = rover_.params();
    DroneParams dp = drone_.params();
    double ts = time_scale_;
    const auto bad = [&](const std::string& key, const char* code, const std::string& why) { adapters::add_error(issues, code, "config." + key, why); };
    const auto num = [&](const std::string& key, const std::string& v, double lo, double hi, double& dst) {
        double x = 0;
        if (!parse_double(v, x) || x < lo || x > hi) bad(key, "config.value", "must be a number in [" + format_double(lo) + ", " + format_double(hi) + "]");
        else dst = x;
    };
    for (const auto& [k, v] : config) {
        if (k == "rate_hz") {
            for (const Slot& s : slots_) per_sensor[s.sensor->name()]["rate_hz"] = v;
        } else if (k == "time_scale") {
            num(k, v, 0.1, 10.0, ts);
        } else if (creation_only.contains(k)) {
            bad(k, "config.immutable", "can only be set when the device is created");
        } else if (k.rfind("flight.", 0) == 0) {
            if (opt_.type != DeviceType::quadcopter) bad(k, "config.incompatible", "only quadcopters have flight.* parameters");
            else if (k == "flight.speed_mps") num(k, v, 0.1, 30, dp.speed_mps);
            else if (k == "flight.climb_mps") num(k, v, 0.1, 20, dp.climb_mps);
            else bad(k, "config.unknown", "unknown parameter");
        } else if (k.rfind("rover.", 0) == 0) {
            if (opt_.type != DeviceType::rover) bad(k, "config.incompatible", "only rovers have rover.* parameters");
            else if (k == "rover.radius_m") num(k, v, 0.05, 5, rp.radius_m);
            else if (k == "rover.max_speed_mps") num(k, v, 0.1, 10, rp.max_speed_mps);
            else if (k == "rover.max_yaw_rate") num(k, v, 0.05, 3, rp.max_yaw_rate);
            else if (k == "rover.accel_mps2") num(k, v, 0.1, 10, rp.accel_mps2);
            else bad(k, "config.unknown", "unknown parameter");
        } else {
            const std::size_t dot = k.find('.');
            const std::string prefix = dot == std::string::npos ? k : k.substr(0, dot);
            if (dot != std::string::npos && slot(prefix) != nullptr) {
                per_sensor[prefix][k.substr(dot + 1)] = v;
            } else if (prefix == "lidar" || prefix == "gps" || prefix == "imu") {
                bad(k, "config.incompatible", "this device has no '" + prefix + "' sensor");
            } else {
                bad(k, "config.unknown", "unknown key");
            }
        }
    }
    std::vector<std::unique_ptr<SensorModel>> clones(slots_.size());
    std::vector<bool> touched(slots_.size(), false);
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        clones[i] = slots_[i].sensor->clone();
        const auto it = per_sensor.find(slots_[i].sensor->name());
        if (it == per_sensor.end()) continue;
        for (adapters::Issue& issue : clones[i]->configure(it->second)) issues.push_back(std::move(issue));
        touched[i] = true;
    }
    if (adapters::has_errors(issues)) return issues;
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        slots_[i].sensor = std::move(clones[i]);
        if (touched[i]) slots_[i].next_due_ns = 0;  // reschedule from the next poll
    }
    rover_.set_params(rp);
    drone_.set_params(dp);
    time_scale_ = ts;
    return issues;
}

// --- commands ----------------------------------------------------------------------------------------
void SimulatedDevice::reset_locked() {
    rover_.reset();
    drone_.reset();
    elapsed_s_ = 0;
    last_poll_ns_ = -1;
    last_status_ns_ = 0;
    last_geometry_ns_ = 0;
    geometry_published_ = 0;
    last_signature_.clear();
    faults_.clear();
    pending_.clear();
    delayed_.clear();
    last_release_.clear();
    running_ = true;
    for (Slot& s : slots_) {
        s.next_due_ns = 0;
        s.counters = {};
    }
    ++restarts_;
}

CommandResult SimulatedDevice::execute(const Command& c) {
    const std::lock_guard lock(mu_);
    if (!connected_) return {false, "not connected"};
    const auto arg = [&](const char* k) -> const std::string* {
        const auto it = c.args.find(k);
        return it == c.args.end() ? nullptr : &it->second;
    };
    const auto only = [&](std::initializer_list<const char*> allowed) {
        for (const auto& [k, v] : c.args)
            if (std::none_of(allowed.begin(), allowed.end(), [&](const char* a) { return k == a; })) return "unknown argument '" + k + "'";
        return std::string{};
    };
    if (c.name == "stop" || c.name == "start" || c.name == "drop_link" || c.name == "restart") {
        if (auto e = only({}); !e.empty()) return {false, e};
        if (c.name == "stop") { running_ = false; return {true, "stopped"}; }
        if (c.name == "start") { running_ = true; return {true, "started"}; }
        if (c.name == "drop_link") { connected_ = false; return {true, "link dropped"}; }
        reset_locked();
        return {true, "restarted"};
    }
    if (c.name == "gps_dropout") {
        if (!has_kind(SensorKind::gps)) return {false, "device has no GPS"};
        const std::string* s = arg("seconds");
        double sec = 0;
        if (s == nullptr || !parse_double(*s, sec) || !(sec >= 1 && sec <= 300)) return {false, "seconds must be in [1, 300]"};
        FaultSpec f;
        f.kind = FaultKind::gps_loss;
        f.target = "gps";
        f.to_ns = static_cast<std::int64_t>(sec * 1e9);  // relative; starts at the next poll()
        if (auto issues = check_fault_target(f); adapters::has_errors(issues)) return {false, adapters::to_string(issues.front())};
        pending_.push_back({f});
        return {true, "gps dropout injected"};
    }
    if (c.name == "inject_fault") {
        FaultSpec f;
        if (auto issues = parse_fault(c.args, f); adapters::has_errors(issues)) return {false, adapters::to_string(issues.front())};
        if (auto issues = check_fault_target(f); adapters::has_errors(issues)) return {false, adapters::to_string(issues.front())};
        pending_.push_back({f});
        return {true, std::string("fault ") + std::string(to_string(f.kind)) + " scheduled"};
    }
    if (c.name == "clear_fault") {
        if (auto e = only({"id"}); !e.empty()) return {false, e};
        const std::string* id = arg("id");
        if (id == nullptr) return {false, "id (a fault id or 'all') is required"};
        if (*id == "all") {
            const std::size_t n = faults_.size() + pending_.size();
            faults_.clear();
            pending_.clear();
            return {true, "cleared " + std::to_string(n) + " fault(s)"};
        }
        std::int64_t n = 0;
        if (!detail::parse_int(*id, n) || n <= 0) return {false, "id must be a fault id or 'all'"};
        const auto it = std::find_if(faults_.begin(), faults_.end(), [&](const FaultSpec& f) { return f.id == n; });
        if (it == faults_.end()) return {false, "no such fault " + *id};
        faults_.erase(it);
        return {true, "cleared fault " + *id};
    }
    if (c.name == "drive") {
        if (opt_.type != DeviceType::rover) return {false, "device cannot drive"};
        if (auto e = only({"speed", "yaw_rate"}); !e.empty()) return {false, e};
        const std::string* s = arg("speed");
        const std::string* w = arg("yaw_rate");
        double speed = 0, yaw = 0;
        if (s == nullptr || !parse_double(*s, speed)) return {false, "speed (m/s) is required"};
        if (w != nullptr && !parse_double(*w, yaw)) return {false, "yaw_rate must be a number (rad/s)"};
        if (!rover_.drive(speed, yaw)) return {false, "non-finite value"};
        return {true, "driving"};
    }
    if (c.name == "takeoff" || c.name == "land" || c.name == "hover" || c.name == "resume") {
        if (opt_.type != DeviceType::quadcopter) return {false, "device cannot fly"};
        if (auto e = only({}); !e.empty()) return {false, e};
        const std::string why = c.name == "takeoff" ? drone_.takeoff() : c.name == "land" ? drone_.land() : c.name == "hover" ? drone_.hover() : drone_.resume();
        return why.empty() ? CommandResult{true, c.name} : CommandResult{false, why};
    }
    return {false, "unknown command '" + c.name + "'"};
}

// --- telemetry ---------------------------------------------------------------------------------------
std::string SimulatedDevice::status_signature(std::int64_t now_ns) const {
    std::string s = running_ ? "R" : "P";
    s += vehicle_state().mode;
    s += '|' + std::to_string(restarts_) + '|' + std::to_string(reconnects_);
    for (const Slot& sl : slots_) {
        const Effect e = effect_on(*sl.sensor, now_ns);
        s += '|' + std::string(e.silent ? e.why : e.no_fix ? "no_fix" : e.invalid ? "invalid" : "ok") + std::to_string(e.delay_s > 0) + std::to_string(e.loss > 0);
    }
    return s;
}

Message SimulatedDevice::make_status(std::int64_t now_ns) const {
    Message m;
    m.device_id = opt_.id;
    m.topic = topic_name(opt_.id, "status");
    m.schema = "Generic";
    m.frame_id = "device";
    m.timestamp_ns = now_ns;
    const Health h = health_locked(now_ns);
    const VehicleState& v = vehicle_state();
    auto& f = m.fields;
    f["health"] = std::string(to_string(h.level));
    f["health_message"] = h.message;
    f["running"] = static_cast<std::int64_t>(running_ ? 1 : 0);
    f["mode"] = v.mode.empty() ? std::string("n/a") : v.mode;
    f["sim_time_s"] = elapsed_s_;
    f["time_scale"] = time_scale_;
    f["restarts"] = static_cast<std::int64_t>(restarts_);
    f["reconnects"] = static_cast<std::int64_t>(reconnects_);
    f["x_m"] = v.x;
    f["y_m"] = v.y;
    f["z_m"] = v.z;
    f["yaw_rad"] = v.yaw;
    f["speed_mps"] = std::hypot(v.vx, v.vy);
    f["collisions"] = static_cast<std::int64_t>(v.collisions);
    f["delay_queue"] = static_cast<std::int64_t>(delayed_.size());
    f["delay_overflow"] = static_cast<std::int64_t>(delay_overflow_);
    f["geometry_published"] = static_cast<std::int64_t>(geometry_published_);
    std::string active;
    std::int64_t n_active = 0;
    for (const FaultSpec& ft : faults_) {
        if (!ft.active(now_ns)) continue;
        ++n_active;
        active += (active.empty() ? "" : ",") + std::string(to_string(ft.kind)) + (ft.target.empty() ? "" : ":" + ft.target) + "#" + std::to_string(ft.id);
    }
    f["faults_active"] = active;
    f["faults_active_count"] = n_active;
    for (const Slot& s : slots_) {
        const Effect e = effect_on(*s.sensor, now_ns);
        const std::string p = s.sensor->name() + ".";
        f[p + "status"] = std::string(e.silent ? e.why : e.no_fix ? "no_fix" : e.invalid ? "invalid" : "ok");
        f[p + "emitted"] = static_cast<std::int64_t>(s.counters.emitted);
        f[p + "suppressed"] = static_cast<std::int64_t>(s.counters.suppressed);
        f[p + "lost"] = static_cast<std::int64_t>(s.counters.lost);
        f[p + "delayed"] = static_cast<std::int64_t>(s.counters.delayed);
    }
    m.metadata["source"] = "simulated";
    m.metadata["virtual"] = "true";
    m.metadata["device_type"] = std::string(to_string(opt_.type));
    m.metadata["seed"] = std::to_string(opt_.seed);
    m.metadata["environment"] = opt_.environment;
    if (opt_.environment_mesh) m.metadata["environment_mesh"] = opt_.mesh_name + ":" + opt_.environment_mesh->content_hash();
    std::string cfg;
    for (const Slot& s : slots_) {
        cfg += (cfg.empty() ? "" : ";") + s.sensor->name() + "{";
        bool first = true;
        for (const auto& [k, v2] : s.sensor->config()) {
            cfg += (first ? "" : ",") + k + "=" + v2;
            first = false;
        }
        cfg += "}";
    }
    m.metadata["sensor_config"] = cfg;
    return m;
}

std::error_code SimulatedDevice::poll(std::int64_t now_ns, std::vector<Message>& out) {
    const std::lock_guard lock(mu_);
    if (!connected_) return RoboticsErrc::not_active;

    // Requested faults open at the first poll after the request (relative windows -> poll clock).
    for (Pending& p : pending_) {
        p.fault.from_ns += now_ns;
        p.fault.to_ns += now_ns;
        p.fault.id = next_fault_id_++;
        if (faults_.size() < kMaxFaults) faults_.push_back(std::move(p.fault));
    }
    pending_.clear();
    std::erase_if(faults_, [&](const FaultSpec& f) { return f.to_ns <= now_ns; });

    // Simulation clock: advances only while running; the vehicle integrates over the same interval.
    const double dt = last_poll_ns_ < 0 ? 0.0 : std::max(0.0, static_cast<double>(now_ns - last_poll_ns_) * 1e-9);
    last_poll_ns_ = now_ns;
    if (running_ && dt > 0) {
        elapsed_s_ += dt * time_scale_;
        rover_.advance(dt * time_scale_, elapsed_s_, env_);
        drone_.advance(dt * time_scale_);
    }

    // Delayed messages whose time has come go first (their timestamps are old: measurement time is preserved).
    while (!delayed_.empty() && delayed_.begin()->first <= now_ns) {
        out.push_back(std::move(delayed_.begin()->second));
        delayed_.erase(delayed_.begin());
    }

    if (running_) {
        const VehicleState& vs = vehicle_state();
        for (Slot& s : slots_) {
            const auto period_ns = static_cast<std::int64_t>(1e9 / s.sensor->rate_hz());
            // Phase-locked schedule: a coarse poll tick delays one emission but does not lower the average rate.
            if (s.next_due_ns != 0 && now_ns < s.next_due_ns) continue;
            s.next_due_ns = (s.next_due_ns == 0 || now_ns - s.next_due_ns > period_ns) ? now_ns + period_ns : s.next_due_ns + period_ns;
            const Effect e = effect_on(*s.sensor, now_ns);
            if (e.silent) {
                ++s.counters.suppressed;
                continue;
            }
            SampleContext ctx;
            ctx.now_ns = now_ns;
            ctx.sim_t = elapsed_s_;
            ctx.elapsed_s = elapsed_s_;
            ctx.env = &env_;
            ctx.vehicle = &vs;
            ctx.seed = opt_.seed;
            Message m = s.sensor->sample(ctx, e.no_fix ? SampleMode::no_fix : e.invalid ? SampleMode::invalid : SampleMode::normal);
            m.device_id = opt_.id;
            m.topic = topic_name(opt_.id, s.sensor->name());
            m.metadata["source"] = "simulated";
            m.metadata["virtual"] = "true";
            if (e.no_fix || e.invalid) m.metadata["quality"] = e.no_fix ? "no_fix" : "invalid";
            if (e.loss > 0 && hash_unit(opt_.seed, hash_string(m.topic), now_ns) < e.loss) {
                ++s.counters.lost;
                continue;
            }
            ++s.counters.emitted;
            // Order is preserved: while older messages of this topic are still held, a newer one queues behind them.
            std::int64_t& newest_held = last_release_[m.topic];
            const std::int64_t release = std::max(now_ns + static_cast<std::int64_t>(e.delay_s * 1e9), newest_held > now_ns ? newest_held : now_ns);
            if (release > now_ns) {
                newest_held = release;
                ++s.counters.delayed;
                if (delayed_.size() >= kMaxDelayQueue) {  // bounded: the oldest held message is dropped and counted
                    delayed_.erase(delayed_.begin());
                    ++delay_overflow_;
                }
                m.metadata["delayed_s"] = format_double(static_cast<double>(release - now_ns) * 1e-9);
                delayed_.emplace(release, std::move(m));
                continue;
            }
            out.push_back(std::move(m));
        }
    }

    // The static environment mesh: first poll after (re)start, then every kGeometryPeriodNs of the poll clock. Bounded: at most
    // 0.1 Hz and never above kMaxPublishedTriangles; faults and delay do not touch it (it is not a measurement).
    if (publishes_geometry() && (last_geometry_ns_ == 0 || now_ns - last_geometry_ns_ >= kGeometryPeriodNs)) {
        last_geometry_ns_ = now_ns;
        Message gm = make_triangle_mesh(opt_.id, topic_name(opt_.id, "environment"), now_ns, *opt_.environment_mesh, opt_.mesh_name);
        gm.metadata["source"] = "simulated";
        gm.metadata["virtual"] = "true";
        out.push_back(std::move(gm));
        ++geometry_published_;
    }

    if (opt_.status_topic) {
        const std::string sig = status_signature(now_ns);
        if (sig != last_signature_ || now_ns - last_status_ns_ >= kSecondNs || last_status_ns_ == 0) {
            last_signature_ = sig;
            last_status_ns_ = now_ns;
            out.push_back(make_status(now_ns));
        }
    }
    return {};
}

SimulatedDevice::Stats SimulatedDevice::stats() const {
    const std::lock_guard lock(mu_);
    Stats st;
    for (const Slot& s : slots_) st.sensors[s.sensor->name()] = s.counters;
    st.restarts = restarts_;
    st.reconnects = reconnects_;
    st.delay_overflow = delay_overflow_;
    st.delay_queue = delayed_.size();
    st.geometry_published = geometry_published_;
    st.faults = faults_;
    st.sim_time_s = elapsed_s_;
    st.vehicle = vehicle_state();
    return st;
}

// --- factory and catalog -------------------------------------------------------------------------------
CreateResult create_virtual_device(const VirtualDeviceSpec& spec) {
    CreateResult r;
    const auto err = [&](const char* code, const std::string& path, const std::string& msg) { adapters::add_error(r.issues, code, path, msg); };
    if (!valid_identifier(spec.id)) err("device.id", "device.id", "must match [A-Za-z0-9_.-]{1,64}");
    if (spec.tenant.empty()) err("device.tenant", "device.tenant", "required");
    if (spec.config.size() > 256) err("config.size", "config", "too many keys");
    if (adapters::has_errors(r.issues)) return r;

    SimOptions o;
    o.id = spec.id;
    o.tenant = spec.tenant;
    o.type = spec.type;
    o.status_topic = true;
    std::map<std::string, std::string> rest;
    const auto number = [&](const std::string& k, const std::string& v, double lo, double hi, double& dst) {
        double x = 0;
        if (!parse_double(v, x) || x < lo || x > hi) err("config.value", "config." + k, "must be a number in [" + format_double(lo) + ", " + format_double(hi) + "]");
        else dst = x;
    };
    for (const auto& [k, v] : spec.config) {
        if (k == "seed") {
            std::int64_t s = 0;
            if (!detail::parse_int(v, s) || s < 0) err("config.value", "config.seed", "must be a non-negative integer");
            else o.seed = static_cast<std::uint64_t>(s);
        } else if (k == "environment") {
            if (!Environment::preset(v)) err("config.value", "config.environment", "unknown preset '" + v + "' (street, open_field, obstacle_course, empty)");
            else o.environment = v;
        } else if (k == "environment.objects") {
            Environment probe;
            for (adapters::Issue& i : probe.add_from_spec(v)) r.issues.push_back(std::move(i));
            o.environment_objects = v;
        } else if (k == "environment.mesh") {
            if (!spec.geometry) {
                err("config.geometry", "config.environment.mesh", "geometry import is not available on this server");
            } else {
                ResolvedGeometry g = spec.geometry(v);
                if (!g.mesh) err(g.error_code.empty() ? "config.geometry" : g.error_code.c_str(), "config.environment.mesh", g.error.empty() ? "geometry could not be loaded" : g.error);
                else {
                    o.environment_mesh = std::move(g.mesh);
                    o.mesh_name = g.name.empty() ? v : g.name;
                }
            }
        } else if (k == "environment.mesh_offset") {
            double t[3];
            if (!detail::parse_triplet(v, t) || std::abs(t[0]) > 10000 || std::abs(t[1]) > 10000 || std::abs(t[2]) > 10000) err("config.value", "config.environment.mesh_offset", "must be \"x,y,z\" metres, each |value| <= 10000");
            else o.mesh_offset = {t[0], t[1], t[2]};
        } else if (k == "environment.mesh_reflectivity") {
            double x = 0;
            if (!parse_double(v, x) || x < 0 || x > 1) err("config.value", "config.environment.mesh_reflectivity", "must be a number in [0, 1]");
            else o.mesh_reflectivity = static_cast<float>(x);
        } else if (k == "status_topic") {
            if (v != "true" && v != "false") err("config.value", "config.status_topic", "must be true or false");
            else o.status_topic = v == "true";
        } else if (k == "flight.trajectory" || k == "flight.radius_m" || k == "flight.period_s" || k == "flight.altitude_m" || k == "flight.start_flying") {
            if (spec.type != DeviceType::quadcopter) { err("config.incompatible", "config." + k, "only quadcopters have flight.* parameters"); continue; }
            if (k == "flight.trajectory") {
                if (v == "circle") o.trajectory = DroneParams::Trajectory::circle;
                else if (v == "line") o.trajectory = DroneParams::Trajectory::line;
                else if (v == "hover") o.trajectory = DroneParams::Trajectory::hover;
                else err("config.value", "config.flight.trajectory", "must be circle, line or hover");
            } else if (k == "flight.radius_m") number(k, v, 1, 5000, o.circle_radius_m);
            else if (k == "flight.period_s") number(k, v, 5, 3600, o.circle_period_s);
            else if (k == "flight.altitude_m") number(k, v, 1, 500, o.altitude_m);
            else if (v != "true" && v != "false") err("config.value", "config.flight.start_flying", "must be true or false");
            else o.start_flying = v == "true";
        } else if (k == "rover.start_x" || k == "rover.start_y" || k == "rover.start_yaw") {
            if (spec.type != DeviceType::rover) { err("config.incompatible", "config." + k, "only rovers have rover.* parameters"); continue; }
            double* dst = k == "rover.start_x" ? &o.rover_start_x : k == "rover.start_y" ? &o.rover_start_y : &o.rover_start_yaw;
            number(k, v, -1000, 1000, *dst);
        } else {
            rest[k] = v;
        }
    }
    if (!o.environment_mesh && (spec.config.contains("environment.mesh_offset") || spec.config.contains("environment.mesh_reflectivity")) && !spec.config.contains("environment.mesh"))
        err("config.incompatible", "config.environment.mesh_offset", "mesh_offset / mesh_reflectivity need environment.mesh");
    if (adapters::has_errors(r.issues)) return r;
    auto dev = std::make_shared<SimulatedDevice>(o);
    if (spec.type == DeviceType::rover && dev->environment().blocked(o.rover_start_x, o.rover_start_y, RoverParams{}.radius_m, 0))
        err("config.incompatible", "config.rover.start_x", "start pose is inside an obstacle or outside the world");
    for (adapters::Issue& i : dev->apply_config(rest)) r.issues.push_back(std::move(i));
    if (adapters::has_errors(r.issues)) return r;
    r.device = std::move(dev);
    return r;
}

adapters::Issues VirtualDeviceCatalog::add(VirtualDeviceSpec spec) {
    adapters::Issues issues;
    if (specs_.size() >= kMaxEntries) adapters::add_error(issues, "catalog.limit", "catalog", "catalog is full");
    else if (specs_.contains(spec.id)) adapters::add_error(issues, "catalog.duplicate", "device.id", "already in the catalog");
    else {
        CreateResult probe = create_virtual_device(spec);  // reject a spec that could never be instantiated
        issues = probe.issues;
        if (!adapters::has_errors(issues)) specs_[spec.id] = std::move(spec);
    }
    return issues;
}

std::vector<DeviceDefinition> VirtualDeviceCatalog::discover() {
    std::vector<DeviceDefinition> out;
    for (const auto& [id, spec] : specs_) {
        CreateResult r = create_virtual_device(spec);
        if (r.ok()) out.push_back(r.device->describe());
    }
    return out;
}

CreateResult VirtualDeviceCatalog::instantiate(std::string_view id) const {
    const auto it = specs_.find(id);
    if (it == specs_.end()) {
        CreateResult r;
        adapters::add_error(r.issues, "catalog.unknown", "device.id", "not in the catalog");
        return r;
    }
    return create_virtual_device(it->second);
}

}  // namespace blackbox::robotics
