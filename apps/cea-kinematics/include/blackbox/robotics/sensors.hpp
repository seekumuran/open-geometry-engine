#pragma once

// bb-robotics / sensors: virtual sensor models. A sensor model is a *pure function* of
// (configuration, SampleContext): it reads the environment and the vehicle state it is mounted on and
// returns one telemetry Message. It owns no clock, no queue and no random state: its noise comes from a
// hash of (device seed, sensor, timestamp), so the same inputs always give byte-identical output and
// injecting a fault (which skips or alters samples) never shifts the noise of the other samples.
//
// Boundaries:  Environment (geometry) -> SensorModel (measurement) -> Message (telemetry schema).
// The device (sim.hpp) schedules sensors, applies faults and publishes; sensors never see either.
//
// Adding a sensor type: derive from SensorModel, give it a capability name (the config key prefix) and
// a schema the validator already knows (or "Generic"), implement configure()/config()/sample()/clone().
// Nothing in the device framework changes; see tests/robotics/virtual_device_test.cpp (custom sensor).
//
// Units and frames: metres, seconds, radians, m/s^2. Sensor frames are x forward, y left, z up (FLU).
// Only the characteristics listed per sensor are modelled; none claims to match a physical product.

#include "blackbox/robotics/device.hpp"
#include "blackbox/robotics/environment.hpp"
#include "blackbox/robotics/telemetry.hpp"
#include "blackbox/robotics/vehicle.hpp"

#include <map>
#include <memory>
#include <string>

namespace blackbox::robotics {

/// How the device asks a sensor to behave for one sample (decided from the active faults).
enum class SampleMode : std::uint8_t { normal, no_fix, invalid };

struct SampleContext {
    std::int64_t now_ns{0};     ///< device poll time = measurement timestamp
    double sim_t{0};            ///< simulation time in seconds (drives moving objects)
    double elapsed_s{0};        ///< simulation seconds since the device (re)started: drift is measured from here
    const Environment* env{nullptr};
    const VehicleState* vehicle{nullptr};
    std::uint64_t seed{1};
};

/// Deterministic, hash-seeded random numbers (splitmix64): no hidden global state.
class Rng {
public:
    Rng(std::uint64_t seed, std::uint64_t salt, std::int64_t timestamp_ns);
    [[nodiscard]] std::uint64_t next() noexcept;
    [[nodiscard]] double uniform() noexcept;   ///< [0, 1)
    [[nodiscard]] double gauss() noexcept;     ///< mean 0, sigma 1
private:
    std::uint64_t s_;
    double spare_{0};
    bool have_spare_{false};
};
/// Hash of three values onto [0, 1): the loss decision of the fault model.
[[nodiscard]] double hash_unit(std::uint64_t seed, std::uint64_t salt, std::int64_t timestamp_ns) noexcept;
[[nodiscard]] std::uint64_t hash_string(std::string_view text) noexcept;

class SensorModel {
public:
    virtual ~SensorModel() = default;
    [[nodiscard]] virtual SensorKind kind() const noexcept = 0;
    /// Capability name; also the prefix of its configuration keys ("lidar.range_max_m").
    [[nodiscard]] virtual const std::string& name() const noexcept = 0;
    [[nodiscard]] virtual std::string frame_id() const = 0;
    [[nodiscard]] double rate_hz() const noexcept { return rate_hz_; }
    [[nodiscard]] Capability capability() const { return {kind(), name(), rate_hz_, frame_id()}; }

    /// Applies parameters (keys WITHOUT the "<name>." prefix) atomically: on any error nothing changes.
    /// Issues have path "config.<name>.<key>"; codes config.unknown / config.value.
    [[nodiscard]] virtual adapters::Issues configure(const std::map<std::string, std::string>& params) = 0;
    /// Every parameter with its current value, keys WITHOUT the prefix (round-trips through configure()).
    [[nodiscard]] virtual std::map<std::string, std::string> config() const = 0;
    [[nodiscard]] virtual Message sample(const SampleContext& ctx, SampleMode mode) const = 0;
    [[nodiscard]] virtual std::unique_ptr<SensorModel> clone() const = 0;

protected:
    double rate_hz_{10.0};
};

// --- LiDAR -----------------------------------------------------------------------------------------
struct LidarConfig {
    double rate_hz{10.0};
    double h_fov_deg{360.0};        ///< horizontal field of view, centred on the sensor's +x axis
    double h_res_deg{0.75};         ///< angular resolution (azimuth step)
    int rings{32};                  ///< vertical channels
    double v_min_deg{-24.0}, v_max_deg{10.0};  ///< vertical field of view (a single ring uses v_min)
    double range_min_m{0.1}, range_max_m{80.0};
    double range_noise_m{0.02};     ///< sigma of Gaussian range noise
    double intensity_noise{0.03};   ///< sigma of Gaussian intensity noise (before scaling)
    double intensity_scale{1.0};    ///< multiplies reflectivity; result clamped to [0, 1]
    double dropout_prob{0.0};       ///< per-return probability of a missing point
    double mount_height_m{1.8};     ///< sensor height above the vehicle origin
};

class LidarModel final : public SensorModel {
public:
    explicit LidarModel(LidarConfig c = {}, std::string name = "lidar") : c_(c), name_(std::move(name)) { rate_hz_ = c.rate_hz; }
    [[nodiscard]] SensorKind kind() const noexcept override { return SensorKind::lidar; }
    [[nodiscard]] const std::string& name() const noexcept override { return name_; }
    [[nodiscard]] std::string frame_id() const override { return "rover_lidar"; }
    [[nodiscard]] adapters::Issues configure(const std::map<std::string, std::string>& params) override;
    [[nodiscard]] std::map<std::string, std::string> config() const override;
    [[nodiscard]] Message sample(const SampleContext& ctx, SampleMode mode) const override;
    [[nodiscard]] std::unique_ptr<SensorModel> clone() const override { return std::make_unique<LidarModel>(*this); }
    [[nodiscard]] const LidarConfig& settings() const noexcept { return c_; }
    [[nodiscard]] std::size_t azimuth_steps() const noexcept;
    [[nodiscard]] std::size_t ray_count() const noexcept { return azimuth_steps() * static_cast<std::size_t>(c_.rings); }
    static constexpr std::size_t kMaxRays = 200'000;

private:
    LidarConfig c_;
    std::string name_;
};

// --- GPS -------------------------------------------------------------------------------------------
struct GpsConfig {
    double rate_hz{10.0};
    double base_lat_deg{12.9716}, base_lon_deg{77.5946};  ///< arbitrary fixed origin of the local frame
    double noise_m{0.0};            ///< sigma of horizontal position noise (east/north)
    double alt_noise_m{0.05};       ///< sigma of altitude noise
    std::int64_t fix_type{3};       ///< reported fix quality when healthy (1..4)
    std::int64_t satellites{14};
    double hdop{0.8};
};

class GpsModel final : public SensorModel {
public:
    explicit GpsModel(GpsConfig c = {}, std::string name = "gps") : c_(c), name_(std::move(name)) { rate_hz_ = c.rate_hz; }
    [[nodiscard]] SensorKind kind() const noexcept override { return SensorKind::gps; }
    [[nodiscard]] const std::string& name() const noexcept override { return name_; }
    [[nodiscard]] std::string frame_id() const override { return "wgs84"; }
    [[nodiscard]] adapters::Issues configure(const std::map<std::string, std::string>& params) override;
    [[nodiscard]] std::map<std::string, std::string> config() const override;
    [[nodiscard]] Message sample(const SampleContext& ctx, SampleMode mode) const override;
    [[nodiscard]] std::unique_ptr<SensorModel> clone() const override { return std::make_unique<GpsModel>(*this); }
    [[nodiscard]] const GpsConfig& settings() const noexcept { return c_; }

private:
    GpsConfig c_;
    std::string name_;
};

// --- IMU -------------------------------------------------------------------------------------------
struct ImuConfig {
    double rate_hz{10.0};
    double accel_noise{0.2};        ///< m/s^2, sigma per axis
    double gyro_noise{0.005};       ///< rad/s, sigma per axis
    double accel_bias[3]{0, 0, 0};  ///< m/s^2, constant offset per axis (body frame)
    double gyro_bias[3]{0, 0, 0};   ///< rad/s
    double accel_drift{0};          ///< m/s^2 per second: bias grows linearly with elapsed time (all axes)
    double gyro_drift{0};           ///< rad/s per second
    double accel_range{156.9};      ///< m/s^2 full scale (readings saturate); about 16 g
    double gyro_range{34.9};        ///< rad/s full scale; about 2000 deg/s
};

/// Accelerometer output is specific force (what an accelerometer measures: acceleration minus gravity) in the
/// body frame, so a level, stationary IMU reads (0, 0, +9.81). Gyroscope output is the body angular rate.
class ImuModel final : public SensorModel {
public:
    explicit ImuModel(ImuConfig c = {}, std::string name = "imu") : c_(c), name_(std::move(name)) { rate_hz_ = c.rate_hz; }
    [[nodiscard]] SensorKind kind() const noexcept override { return SensorKind::imu; }
    [[nodiscard]] const std::string& name() const noexcept override { return name_; }
    [[nodiscard]] std::string frame_id() const override { return "drone_body"; }
    [[nodiscard]] adapters::Issues configure(const std::map<std::string, std::string>& params) override;
    [[nodiscard]] std::map<std::string, std::string> config() const override;
    [[nodiscard]] Message sample(const SampleContext& ctx, SampleMode mode) const override;
    [[nodiscard]] std::unique_ptr<SensorModel> clone() const override { return std::make_unique<ImuModel>(*this); }
    [[nodiscard]] const ImuConfig& settings() const noexcept { return c_; }

private:
    ImuConfig c_;
    std::string name_;
};

namespace detail {
/// Strict number parsing used by every configuration path ("1.5" ok; "1.5x", "", "nan", "inf" are not).
[[nodiscard]] bool parse_double(const std::string& text, double& out) noexcept;
[[nodiscard]] bool parse_int(const std::string& text, std::int64_t& out) noexcept;
[[nodiscard]] bool parse_triplet(const std::string& text, double (&out)[3]) noexcept;  ///< "x,y,z"
[[nodiscard]] std::string format_double(double v);
}  // namespace detail

}  // namespace blackbox::robotics
