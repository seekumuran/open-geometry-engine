#pragma once

// bb-robotics / vehicle: simple kinematic vehicle models (no dynamics engine) that carry the
// *device state* the sensors observe: pose, velocity, acceleration, yaw rate and an operating mode.
// Frames: local ENU (x east, y north, z up), yaw counter-clockwise from +x in radians.
//
//   RoverVehicle : ground vehicle driven by (speed, yaw_rate) commands, speed ramps at a bounded
//                  acceleration, stops (mode "blocked") instead of entering an obstacle.
//   DroneVehicle : mode machine landed -> takeoff -> orbit|hover -> landing -> landed following a
//                  configurable trajectory (circle, line, hover). Orbit is a closed-form circle.
//
// advance() integrates in sub-steps of at most 50 ms of simulated time (and at most 200 steps per call),
// so the result depends on the sequence of poll timestamps but not on wall-clock time.

#include "blackbox/robotics/environment.hpp"

#include <cstdint>
#include <string>

namespace blackbox::robotics {

struct VehicleState {
    double x{0}, y{0}, z{0};           ///< m (z = height above ground)
    double yaw{0};                     ///< rad
    double vx{0}, vy{0}, vz{0};        ///< m/s
    double ax{0}, ay{0}, az{0};        ///< m/s^2 (kinematic acceleration, gravity excluded)
    double yaw_rate{0};                ///< rad/s
    std::string mode;
    std::uint32_t collisions{0};       ///< times a motion was refused because it would enter an obstacle
};

struct RoverParams {
    double radius_m{0.6};
    double max_speed_mps{3.0};
    double max_yaw_rate{1.0};
    double accel_mps2{2.0};
    double start_x{0}, start_y{0}, start_yaw{0};
};

class RoverVehicle {
public:
    explicit RoverVehicle(RoverParams params = {}) : p_(params) { reset(); }
    void reset();
    /// Sets the targets; values are clamped to the limits in RoverParams. Non-finite input is rejected (false).
    bool drive(double speed_mps, double yaw_rate);
    void advance(double dt_s, double sim_t, const Environment& env);
    [[nodiscard]] const VehicleState& state() const noexcept { return s_; }
    [[nodiscard]] const RoverParams& params() const noexcept { return p_; }
    void set_params(const RoverParams& p) { p_ = p; }

private:
    RoverParams p_;
    VehicleState s_;
    double target_speed_{0}, target_yaw_rate_{0}, speed_{0};
    bool blocked_{false};  ///< latched by an emergency stop, cleared by the next drive()
};

struct DroneParams {
    enum class Trajectory : std::uint8_t { circle, line, hover } trajectory{Trajectory::circle};
    double radius_m{25.0};      ///< circle radius, or line half-length
    double period_s{60.0};      ///< circle period
    double altitude_m{30.0};
    double speed_mps{5.0};      ///< line speed
    double climb_mps{2.5};
    bool start_flying{true};
};

class DroneVehicle {
public:
    explicit DroneVehicle(DroneParams params = {}) : p_(params) { reset(); }
    void reset();
    void advance(double dt_s);
    /// Mode commands. Each returns an empty string on success or the reason it was refused.
    [[nodiscard]] std::string takeoff();   ///< landed -> takeoff
    [[nodiscard]] std::string land();      ///< takeoff|orbit|hover -> landing
    [[nodiscard]] std::string hover();     ///< orbit -> hover
    [[nodiscard]] std::string resume();    ///< hover -> orbit
    [[nodiscard]] const VehicleState& state() const noexcept { return s_; }
    [[nodiscard]] const DroneParams& params() const noexcept { return p_; }
    void set_params(const DroneParams& p) { p_ = p; }

private:
    void settle_derivatives();
    DroneParams p_;
    VehicleState s_;
    double theta_{0};
    double line_dir_{1};
};

}  // namespace blackbox::robotics
