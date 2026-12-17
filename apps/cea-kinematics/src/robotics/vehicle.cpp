#include "blackbox/robotics/vehicle.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace blackbox::robotics {
namespace {

constexpr double kMaxStep = 0.05;
constexpr int kMaxSteps = 200;

struct Stepping {
    int n;
    double h;
};
Stepping plan(double dt) {
    if (!(dt > 0)) return {0, 0};
    const int n = std::clamp(static_cast<int>(std::ceil(dt / kMaxStep)), 1, kMaxSteps);
    return {n, dt / n};
}

}  // namespace

// --- rover -----------------------------------------------------------------------------------------
void RoverVehicle::reset() {
    s_ = {};
    s_.x = p_.start_x;
    s_.y = p_.start_y;
    s_.yaw = p_.start_yaw;
    s_.mode = "stopped";
    target_speed_ = target_yaw_rate_ = speed_ = 0;
    blocked_ = false;
}

bool RoverVehicle::drive(double speed, double yaw_rate) {
    if (!std::isfinite(speed) || !std::isfinite(yaw_rate)) return false;
    blocked_ = false;
    target_speed_ = std::clamp(speed, -p_.max_speed_mps, p_.max_speed_mps);
    target_yaw_rate_ = std::clamp(yaw_rate, -p_.max_yaw_rate, p_.max_yaw_rate);
    return true;
}

void RoverVehicle::advance(double dt_s, double sim_t, const Environment& env) {
    const auto [n, h] = plan(dt_s);
    if (n == 0) return;
    double a_long = 0;
    for (int i = 0; i < n; ++i) {
        const double t = sim_t - dt_s + h * (i + 1);
        const double dv = std::clamp(target_speed_ - speed_, -p_.accel_mps2 * h, p_.accel_mps2 * h);
        const double v_new = speed_ + dv;
        const double yaw_new = s_.yaw + target_yaw_rate_ * h;
        const double nx = s_.x + v_new * std::cos(yaw_new) * h, ny = s_.y + v_new * std::sin(yaw_new) * h;
        if (v_new != 0 && env.blocked(nx, ny, p_.radius_m, t)) {
            ++s_.collisions;  // refuse the motion: an emergency stop
            speed_ = 0;
            target_speed_ = 0;
            a_long = 0;
            blocked_ = true;
            continue;
        }
        a_long = dv / h;
        speed_ = v_new;
        s_.yaw = yaw_new;
        s_.x = nx;
        s_.y = ny;
    }
    s_.yaw = std::remainder(s_.yaw, 2.0 * std::numbers::pi);
    s_.yaw_rate = target_yaw_rate_;
    s_.vx = speed_ * std::cos(s_.yaw);
    s_.vy = speed_ * std::sin(s_.yaw);
    s_.ax = a_long * std::cos(s_.yaw) - speed_ * s_.yaw_rate * std::sin(s_.yaw);
    s_.ay = a_long * std::sin(s_.yaw) + speed_ * s_.yaw_rate * std::cos(s_.yaw);
    s_.mode = blocked_ ? "blocked" : (speed_ == 0 && target_speed_ == 0 ? "stopped" : "driving");
}

// --- drone -----------------------------------------------------------------------------------------
void DroneVehicle::reset() {
    s_ = {};
    theta_ = 0;
    line_dir_ = 1;
    if (p_.start_flying) {
        s_.z = p_.altitude_m;
        s_.mode = p_.trajectory == DroneParams::Trajectory::hover ? "hover" : "orbit";
    } else {
        s_.mode = "landed";
    }
    settle_derivatives();
}

void DroneVehicle::settle_derivatives() {
    const double w = 2.0 * std::numbers::pi / p_.period_s;
    s_.vx = s_.vy = s_.vz = s_.ax = s_.ay = s_.az = s_.yaw_rate = 0;
    if (s_.mode == "orbit" && p_.trajectory == DroneParams::Trajectory::circle) {
        s_.x = p_.radius_m * std::cos(theta_);
        s_.y = p_.radius_m * std::sin(theta_);
        s_.vx = -w * p_.radius_m * std::sin(theta_);
        s_.vy = w * p_.radius_m * std::cos(theta_);
        s_.ax = -w * w * p_.radius_m * std::cos(theta_);
        s_.ay = -w * w * p_.radius_m * std::sin(theta_);
        s_.yaw = theta_ + std::numbers::pi / 2;
        s_.yaw_rate = w;
    } else if (s_.mode == "orbit" && p_.trajectory == DroneParams::Trajectory::line) {
        s_.vy = line_dir_ * p_.speed_mps;
        s_.yaw = line_dir_ > 0 ? std::numbers::pi / 2 : -std::numbers::pi / 2;
    } else if (s_.mode == "takeoff") {
        s_.vz = p_.climb_mps;
    } else if (s_.mode == "landing") {
        s_.vz = -p_.climb_mps;
    }
    if (s_.mode == "orbit" && p_.trajectory == DroneParams::Trajectory::circle) s_.yaw = std::remainder(s_.yaw, 2.0 * std::numbers::pi);
}

void DroneVehicle::advance(double dt_s) {
    const auto [n, h] = plan(dt_s);
    if (n == 0) return;
    const double w = 2.0 * std::numbers::pi / p_.period_s;
    for (int i = 0; i < n; ++i) {
        if (s_.mode == "takeoff") {
            s_.z = std::min(p_.altitude_m, s_.z + p_.climb_mps * h);
            if (s_.z >= p_.altitude_m) s_.mode = p_.trajectory == DroneParams::Trajectory::hover ? "hover" : "orbit";
        } else if (s_.mode == "landing") {
            s_.z = std::max(0.0, s_.z - p_.climb_mps * h);
            if (s_.z <= 0.0) s_.mode = "landed";
        } else if (s_.mode == "orbit") {
            if (p_.trajectory == DroneParams::Trajectory::circle) {
                theta_ = std::fmod(theta_ + w * h, 2.0 * std::numbers::pi);
                s_.x = p_.radius_m * std::cos(theta_);
                s_.y = p_.radius_m * std::sin(theta_);
            } else if (p_.trajectory == DroneParams::Trajectory::line) {
                s_.y += line_dir_ * p_.speed_mps * h;
                if (std::abs(s_.y) >= p_.radius_m) {
                    s_.y = std::clamp(s_.y, -p_.radius_m, p_.radius_m);
                    line_dir_ = -line_dir_;
                }
            }
        }
    }
    settle_derivatives();
}

std::string DroneVehicle::takeoff() {
    if (s_.mode != "landed") return "takeoff needs mode landed (is " + s_.mode + ")";
    s_.mode = "takeoff";
    settle_derivatives();
    return {};
}
std::string DroneVehicle::land() {
    if (s_.mode == "landed" || s_.mode == "landing") return "already " + s_.mode;
    s_.mode = "landing";
    settle_derivatives();
    return {};
}
std::string DroneVehicle::hover() {
    if (s_.mode != "orbit") return "hover needs mode orbit (is " + s_.mode + ")";
    s_.mode = "hover";
    settle_derivatives();
    return {};
}
std::string DroneVehicle::resume() {
    if (s_.mode != "hover") return "resume needs mode hover (is " + s_.mode + ")";
    s_.mode = "orbit";
    settle_derivatives();
    return {};
}

}  // namespace blackbox::robotics
