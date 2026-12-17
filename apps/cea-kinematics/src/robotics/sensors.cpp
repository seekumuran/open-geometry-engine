#include "blackbox/robotics/sensors.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

namespace blackbox::robotics {
namespace {

constexpr double kDeg = std::numbers::pi / 180.0;
constexpr double kGravity = 9.81;

std::uint64_t mix(std::uint64_t z) noexcept {
    z += 0x9E3779B97F4A7C15ull;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

struct NumKey {
    const char* key;
    double* field;
    double lo, hi;       ///< inclusive bounds
    bool exclusive_lo;   ///< true: value must be > lo
};

/// Applies every numeric key it knows; returns true when `key` was consumed (accepted or reported).
bool apply_num(const std::string& name, const std::string& key, const std::string& value, std::initializer_list<NumKey> table,
               adapters::Issues& issues) {
    for (const NumKey& k : table) {
        if (key != k.key) continue;
        double v = 0;
        const bool ok = detail::parse_double(value, v) && (k.exclusive_lo ? v > k.lo : v >= k.lo) && v <= k.hi;
        if (!ok) {
            adapters::add_error(issues, "config.value", "config." + name + "." + key,
                                "must be a number in " + std::string(k.exclusive_lo ? "(" : "[") + detail::format_double(k.lo) + ", " +
                                    detail::format_double(k.hi) + "]");
        } else {
            *k.field = v;
        }
        return true;
    }
    return false;
}

void unknown_key(const std::string& name, const std::string& key, adapters::Issues& issues) {
    adapters::add_error(issues, "config.unknown", "config." + name + "." + key, "unknown parameter");
}

std::map<std::string, std::string> with(std::map<std::string, std::string> m, const char* k, double v) {
    m[k] = detail::format_double(v);
    return m;
}

}  // namespace

namespace detail {
bool parse_double(const std::string& text, double& out) noexcept {
    if (text.empty()) return false;
    char* end = nullptr;
    const double v = std::strtod(text.c_str(), &end);
    if (*end != '\0' || !std::isfinite(v)) return false;
    out = v;
    return true;
}
bool parse_int(const std::string& text, std::int64_t& out) noexcept {
    if (text.empty()) return false;
    char* end = nullptr;
    const long long v = std::strtoll(text.c_str(), &end, 10);
    if (*end != '\0') return false;
    out = v;
    return true;
}
bool parse_triplet(const std::string& text, double (&out)[3]) noexcept {
    double v[3];
    std::size_t pos = 0;
    for (int i = 0; i < 3; ++i) {
        const std::size_t comma = text.find(',', pos);
        if ((i < 2) != (comma != std::string::npos)) return false;
        if (!parse_double(text.substr(pos, comma == std::string::npos ? std::string::npos : comma - pos), v[i])) return false;
        pos = comma + 1;
    }
    std::copy(v, v + 3, out);
    return true;
}
std::string format_double(double v) {
    char buf[40];
    std::snprintf(buf, sizeof buf, "%.10g", v);
    return buf;
}
}  // namespace detail

// --- random -----------------------------------------------------------------------------------------
Rng::Rng(std::uint64_t seed, std::uint64_t salt, std::int64_t ts) : s_(mix(seed ^ mix(salt ^ mix(static_cast<std::uint64_t>(ts))))) {}
std::uint64_t Rng::next() noexcept {
    s_ += 0x9E3779B97F4A7C15ull;
    std::uint64_t z = s_;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}
double Rng::uniform() noexcept { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
double Rng::gauss() noexcept {
    if (have_spare_) {
        have_spare_ = false;
        return spare_;
    }
    double u = uniform();
    if (u < 1e-300) u = 1e-300;
    const double r = std::sqrt(-2.0 * std::log(u)), a = 2.0 * std::numbers::pi * uniform();
    spare_ = r * std::sin(a);
    have_spare_ = true;
    return r * std::cos(a);
}
double hash_unit(std::uint64_t seed, std::uint64_t salt, std::int64_t ts) noexcept {
    return static_cast<double>(mix(seed ^ mix(salt ^ mix(static_cast<std::uint64_t>(ts) + 0x5151))) >> 11) * (1.0 / 9007199254740992.0);
}
std::uint64_t hash_string(std::string_view text) noexcept {
    std::uint64_t h = 1469598103934665603ull;
    for (const char c : text) h = (h ^ static_cast<unsigned char>(c)) * 1099511628211ull;
    return h;
}

// --- LiDAR ------------------------------------------------------------------------------------------
std::size_t LidarModel::azimuth_steps() const noexcept {
    return static_cast<std::size_t>(std::max(1.0, std::round(c_.h_fov_deg / c_.h_res_deg)));
}

adapters::Issues LidarModel::configure(const std::map<std::string, std::string>& params) {
    adapters::Issues issues;
    LidarConfig n = c_;
    for (const auto& [k, v] : params) {
        if (apply_num(name_, k, v, {{"rate_hz", &n.rate_hz, 0, 1000, true},
                                    {"h_fov_deg", &n.h_fov_deg, 0, 360, true},
                                    {"h_res_deg", &n.h_res_deg, 0.01, 90, false},
                                    {"v_min_deg", &n.v_min_deg, -90, 90, false},
                                    {"v_max_deg", &n.v_max_deg, -90, 90, false},
                                    {"range_min_m", &n.range_min_m, 0, 1000, false},
                                    {"range_max_m", &n.range_max_m, 0, 1000, true},
                                    {"range_noise_m", &n.range_noise_m, 0, 10, false},
                                    {"intensity_noise", &n.intensity_noise, 0, 1, false},
                                    {"intensity_scale", &n.intensity_scale, 0, 10, false},
                                    {"dropout_prob", &n.dropout_prob, 0, 0.99, false},
                                    {"mount_height_m", &n.mount_height_m, 0, 100, false}},
                      issues))
            continue;
        if (k == "rings") {
            std::int64_t r = 0;
            if (!detail::parse_int(v, r) || r < 1 || r > 512) adapters::add_error(issues, "config.value", "config." + name_ + ".rings", "must be an integer in [1, 512]");
            else n.rings = static_cast<int>(r);
        } else {
            unknown_key(name_, k, issues);
        }
    }
    if (!adapters::has_errors(issues)) {
        if (n.v_min_deg > n.v_max_deg) adapters::add_error(issues, "config.incompatible", "config." + name_ + ".v_min_deg", "v_min_deg must not exceed v_max_deg");
        if (n.range_min_m >= n.range_max_m) adapters::add_error(issues, "config.incompatible", "config." + name_ + ".range_min_m", "range_min_m must be below range_max_m");
        const double steps = std::max(1.0, std::round(n.h_fov_deg / n.h_res_deg));
        if (steps * n.rings > static_cast<double>(kMaxRays))
            adapters::add_error(issues, "config.incompatible", "config." + name_ + ".rings",
                                "h_fov_deg / h_res_deg * rings = " + detail::format_double(steps * n.rings) + " rays exceeds the limit of " + std::to_string(kMaxRays));
    }
    if (!adapters::has_errors(issues)) {
        c_ = n;
        rate_hz_ = n.rate_hz;
    }
    return issues;
}

std::map<std::string, std::string> LidarModel::config() const {
    std::map<std::string, std::string> m;
    for (const auto& [k, v] : std::initializer_list<std::pair<const char*, double>>{
             {"rate_hz", c_.rate_hz}, {"h_fov_deg", c_.h_fov_deg}, {"h_res_deg", c_.h_res_deg}, {"v_min_deg", c_.v_min_deg}, {"v_max_deg", c_.v_max_deg},
             {"range_min_m", c_.range_min_m}, {"range_max_m", c_.range_max_m}, {"range_noise_m", c_.range_noise_m},
             {"intensity_noise", c_.intensity_noise}, {"intensity_scale", c_.intensity_scale}, {"dropout_prob", c_.dropout_prob},
             {"mount_height_m", c_.mount_height_m}})
        m = with(std::move(m), k, v);
    m["rings"] = std::to_string(c_.rings);
    return m;
}

Message LidarModel::sample(const SampleContext& ctx, SampleMode mode) const {
    const std::size_t steps = azimuth_steps();
    std::vector<float> xyzi;
    xyzi.reserve(steps * static_cast<std::size_t>(c_.rings) * 3);
    const VehicleState& v = *ctx.vehicle;
    const double cy = std::cos(v.yaw), sy = std::sin(v.yaw);
    const Vec3 origin{v.x, v.y, v.z + c_.mount_height_m};
    Rng rng(ctx.seed, hash_string(name_), ctx.now_ns);
    const double az0 = -0.5 * c_.h_fov_deg;
    for (int r = 0; r < c_.rings; ++r) {
        const double u = c_.rings > 1 ? static_cast<double>(r) / (c_.rings - 1) : 0.0;
        const double pitch = (c_.v_min_deg + (c_.v_max_deg - c_.v_min_deg) * u) * kDeg;
        const double cp = std::cos(pitch), sp = std::sin(pitch);
        for (std::size_t a = 0; a < steps; ++a) {
            if (c_.dropout_prob > 0 && rng.uniform() < c_.dropout_prob) continue;
            const double az = (az0 + static_cast<double>(a) * c_.h_res_deg) * kDeg;
            const double lx = cp * std::cos(az), ly = cp * std::sin(az), lz = sp;
            if (mode == SampleMode::invalid) {  // saturated garbage: every return far beyond the declared range
                const double bad = c_.range_max_m * 1.5;
                xyzi.insert(xyzi.end(), {static_cast<float>(bad * lx), static_cast<float>(bad * ly), static_cast<float>(bad * lz), 0.0f});
                continue;
            }
            const Vec3 wd{lx * cy - ly * sy, lx * sy + ly * cy, lz};
            const auto hit = ctx.env->raycast(origin, wd, c_.range_max_m, ctx.sim_t);
            if (!hit) continue;
            const double range = hit->range + (c_.range_noise_m > 0 ? c_.range_noise_m * rng.gauss() : 0.0);
            if (range < c_.range_min_m || range > c_.range_max_m) continue;
            const double inten = std::clamp((static_cast<double>(hit->reflectivity) + (c_.intensity_noise > 0 ? c_.intensity_noise * rng.gauss() : 0.0)) * c_.intensity_scale, 0.0, 1.0);
            xyzi.insert(xyzi.end(), {static_cast<float>(range * lx), static_cast<float>(range * ly), static_cast<float>(range * lz), static_cast<float>(inten)});
        }
    }
    return make_point_cloud_xyzi({}, {}, frame_id(), ctx.now_ns, xyzi);
}

// --- GPS --------------------------------------------------------------------------------------------
adapters::Issues GpsModel::configure(const std::map<std::string, std::string>& params) {
    adapters::Issues issues;
    GpsConfig n = c_;
    for (const auto& [k, v] : params) {
        if (apply_num(name_, k, v, {{"rate_hz", &n.rate_hz, 0, 1000, true},
                                    {"base_lat_deg", &n.base_lat_deg, -85, 85, false},
                                    {"base_lon_deg", &n.base_lon_deg, -180, 180, false},
                                    {"noise_m", &n.noise_m, 0, 1000, false},
                                    {"alt_noise_m", &n.alt_noise_m, 0, 1000, false},
                                    {"hdop", &n.hdop, 0, 99, false}},
                      issues))
            continue;
        std::int64_t i = 0;
        if (k == "fix_type") {
            if (!detail::parse_int(v, i) || i < 1 || i > 4) adapters::add_error(issues, "config.value", "config." + name_ + ".fix_type", "must be an integer in [1, 4]");
            else n.fix_type = i;
        } else if (k == "satellites") {
            if (!detail::parse_int(v, i) || i < 0 || i > 64) adapters::add_error(issues, "config.value", "config." + name_ + ".satellites", "must be an integer in [0, 64]");
            else n.satellites = i;
        } else {
            unknown_key(name_, k, issues);
        }
    }
    if (!adapters::has_errors(issues)) {
        c_ = n;
        rate_hz_ = n.rate_hz;
    }
    return issues;
}

std::map<std::string, std::string> GpsModel::config() const {
    std::map<std::string, std::string> m;
    for (const auto& [k, v] : std::initializer_list<std::pair<const char*, double>>{
             {"rate_hz", c_.rate_hz}, {"base_lat_deg", c_.base_lat_deg}, {"base_lon_deg", c_.base_lon_deg}, {"noise_m", c_.noise_m},
             {"alt_noise_m", c_.alt_noise_m}, {"hdop", c_.hdop}})
        m = with(std::move(m), k, v);
    m["fix_type"] = std::to_string(c_.fix_type);
    m["satellites"] = std::to_string(c_.satellites);
    return m;
}

Message GpsModel::sample(const SampleContext& ctx, SampleMode mode) const {
    const VehicleState& v = *ctx.vehicle;
    Rng rng(ctx.seed, hash_string(name_), ctx.now_ns);
    const double east = v.x + (c_.noise_m > 0 ? c_.noise_m * rng.gauss() : 0.0);
    const double north = v.y + (c_.noise_m > 0 ? c_.noise_m * rng.gauss() : 0.0);
    const double alt = v.z + (c_.alt_noise_m > 0 ? c_.alt_noise_m * rng.gauss() : 0.0);
    double lat = c_.base_lat_deg + north / 111'320.0;
    double lon = c_.base_lon_deg + east / (111'320.0 * std::cos(lat * kDeg));
    GpsFix fix{lat, lon, alt, c_.fix_type, c_.satellites, c_.hdop};
    if (mode == SampleMode::no_fix) {
        fix = GpsFix{lat, lon, 0.0, 0, 0, 99.0};  // last known horizontal position, no usable fix
    } else if (mode == SampleMode::invalid) {
        // A position jump of roughly 55 km while still claiming a good fix: wrong but schema-valid.
        fix = GpsFix{std::clamp(lat + 0.5, -89.0, 89.0), lon, alt + 1000.0, c_.fix_type, c_.satellites, c_.hdop};
    }
    return make_gps({}, {}, frame_id(), ctx.now_ns, fix);
}

// --- IMU --------------------------------------------------------------------------------------------
adapters::Issues ImuModel::configure(const std::map<std::string, std::string>& params) {
    adapters::Issues issues;
    ImuConfig n = c_;
    for (const auto& [k, v] : params) {
        if (apply_num(name_, k, v, {{"rate_hz", &n.rate_hz, 0, 1000, true},
                                    {"accel_noise", &n.accel_noise, 0, 100, false},
                                    {"gyro_noise", &n.gyro_noise, 0, 100, false},
                                    {"accel_drift", &n.accel_drift, -10, 10, false},
                                    {"gyro_drift", &n.gyro_drift, -10, 10, false},
                                    {"accel_range", &n.accel_range, 0, 2000, true},
                                    {"gyro_range", &n.gyro_range, 0, 1000, true}},
                      issues))
            continue;
        if (k == "accel_bias" || k == "gyro_bias") {
            double t[3];
            if (!detail::parse_triplet(v, t) || std::abs(t[0]) > 100 || std::abs(t[1]) > 100 || std::abs(t[2]) > 100)
                adapters::add_error(issues, "config.value", "config." + name_ + "." + k, "must be \"x,y,z\" with each |value| <= 100");
            else std::copy(t, t + 3, k == "accel_bias" ? n.accel_bias : n.gyro_bias);
        } else {
            unknown_key(name_, k, issues);
        }
    }
    if (!adapters::has_errors(issues)) {
        c_ = n;
        rate_hz_ = n.rate_hz;
    }
    return issues;
}

std::map<std::string, std::string> ImuModel::config() const {
    std::map<std::string, std::string> m;
    for (const auto& [k, v] : std::initializer_list<std::pair<const char*, double>>{
             {"rate_hz", c_.rate_hz}, {"accel_noise", c_.accel_noise}, {"gyro_noise", c_.gyro_noise}, {"accel_drift", c_.accel_drift},
             {"gyro_drift", c_.gyro_drift}, {"accel_range", c_.accel_range}, {"gyro_range", c_.gyro_range}})
        m = with(std::move(m), k, v);
    const auto trip = [](const double (&t)[3]) { return detail::format_double(t[0]) + "," + detail::format_double(t[1]) + "," + detail::format_double(t[2]); };
    m["accel_bias"] = trip(c_.accel_bias);
    m["gyro_bias"] = trip(c_.gyro_bias);
    return m;
}

Message ImuModel::sample(const SampleContext& ctx, SampleMode mode) const {
    const VehicleState& v = *ctx.vehicle;
    const double cy = std::cos(v.yaw), sy = std::sin(v.yaw);
    // World kinematic acceleration -> body frame (yaw only: the vehicles are level), plus the reaction to gravity.
    double a[3] = {v.ax * cy + v.ay * sy, -v.ax * sy + v.ay * cy, v.az + kGravity};
    double g[3] = {0, 0, v.yaw_rate};
    Rng rng(ctx.seed, hash_string(name_), ctx.now_ns);
    for (int i = 0; i < 3; ++i) a[i] += c_.accel_bias[i] + c_.accel_drift * ctx.elapsed_s + c_.accel_noise * rng.gauss();
    for (int i = 0; i < 3; ++i) g[i] += c_.gyro_bias[i] + c_.gyro_drift * ctx.elapsed_s + c_.gyro_noise * rng.gauss();
    for (double& x : a) x = std::clamp(x, -c_.accel_range, c_.accel_range);
    for (double& x : g) x = std::clamp(x, -c_.gyro_range, c_.gyro_range);
    if (mode == SampleMode::invalid) {  // stuck at full scale
        for (double& x : a) x = c_.accel_range;
        for (double& x : g) x = c_.gyro_range;
    }
    return make_imu({}, {}, frame_id(), ctx.now_ns, {a[0], a[1], a[2], g[0], g[1], g[2]});
}

}  // namespace blackbox::robotics
