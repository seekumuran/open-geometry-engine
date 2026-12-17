#pragma once
// CEA Kinematics: the live-motion part of the clips. Everything here is kinematic and scripted
// (no flight controller, no tyre model); what is computed is stated per function.
#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include <vector>

namespace Cea::Motion {
    float Smooth(float t);     // smoothstep
    float Smoother(float t);   // smootherstep
    glm::quat Yaw(float a);    // +X -> (cos a, 0, -sin a)

    // Rover lane change on the studio floor: x 0 .. length, z(x) = zEnd * S(x / length) + bump *
    // sin^2(pi x / length); heading 0 at both ends. Arc-length parameterised.
    class RoverPath {
    public:
        RoverPath(const glm::vec3& start, float length, float zEnd, float bump);
        float Length() const { return m_s.back(); }
        void At(float s, glm::vec3& position, float& heading) const;   // s = distance along the path
    private:
        glm::vec3 m_start;
        float m_length, m_zEnd, m_bump;
        std::vector<float> m_s;   // arc length at x = i / (n - 1) * length
    };

    // Distance travelled under a smooth trapezoidal speed profile (accelerate, cruise, brake).
    struct SpeedProfile {
        float length = 1.0f, vmax = 0.3f, ramp = 1.2f;   // ramp = seconds to reach vmax
        float Duration() const;
        float Distance(float t) const;
    };

    // Skid steer: wheel roll angles (rad) from the travelled distance of each side. Computed from the
    // path: v_side = v -/+ omega * track / 2, roll = distance / radius.
    struct SkidSteer {
        float track = 0.43f, radius = 0.07f;
        float left = 0.0f, right = 0.0f;   // accumulated side distances (m)
        void Advance(float ds, float dHeading) { left += ds - 0.5f * track * dHeading; right += ds + 0.5f * track * dHeading; }
        void Roll(float out[4]) const { out[0] = out[2] = left / radius; out[1] = out[3] = right / radius; }   // FL FR RL RR
    };

    // Drone studio flight: hover take-off, a figure eight, hover, yaw turn, landing. Scripted path;
    // the attitude is the tilt a multirotor needs for the path's acceleration (thrust along
    // a + g up), so it banks into the turns.
    class DroneFlight {
    public:
        static constexpr float SPINUP = 1.6f, TAKEOFF = 2.4f, EIGHT = 6.5f, HOVER = 3.0f, TURN = 2.2f, LAND = 3.2f, SPINDOWN = 2.0f;
        static constexpr float HEIGHT = 0.95f;
        float Duration() const { return SPINUP + TAKEOFF + EIGHT + HOVER + TURN + LAND + SPINDOWN; }
        glm::vec3 Position(float t) const;
        float Heading(float t) const;
        glm::quat Attitude(float t) const;     // tilt from acceleration, then heading
        float RotorSpeed(float t) const;       // rev/s
        bool Hovering(float t) const { return t >= SPINUP + TAKEOFF + EIGHT && t < SPINUP + TAKEOFF + EIGHT + HOVER; }
    };
}
