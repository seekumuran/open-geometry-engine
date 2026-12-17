#include "Motion.h"

#include <algorithm>
#include <cmath>

namespace Cea::Motion {
    namespace {
        constexpr float PI = 3.14159265358979f;
        constexpr float G = 9.81f;
    }

    float Smooth(float t) { t = std::clamp(t, 0.0f, 1.0f); return t * t * (3.0f - 2.0f * t); }
    float Smoother(float t) { t = std::clamp(t, 0.0f, 1.0f); return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f); }
    glm::quat Yaw(float a) { return glm::angleAxis(a, glm::vec3(0, 1, 0)); }

    // ------------------------------------------------------------------ rover path
    RoverPath::RoverPath(const glm::vec3& start, float length, float zEnd, float bump) : m_start(start), m_length(length), m_zEnd(zEnd), m_bump(bump) {
        const int n = 801;
        m_s.resize(n, 0.0f);
        auto z = [&](float x) { const float u = x / m_length; return m_zEnd * Smooth(u) + m_bump * std::pow(std::sin(PI * u), 2.0f); };
        for (int i = 1; i < n; ++i) {
            const float x0 = m_length * float(i - 1) / float(n - 1), x1 = m_length * float(i) / float(n - 1);
            m_s[size_t(i)] = m_s[size_t(i - 1)] + std::hypot(x1 - x0, z(x1) - z(x0));
        }
    }

    void RoverPath::At(float s, glm::vec3& position, float& heading) const {
        s = std::clamp(s, 0.0f, Length());
        const auto it = std::lower_bound(m_s.begin(), m_s.end(), s);
        const size_t i = size_t(std::max<std::ptrdiff_t>(1, it - m_s.begin()));
        const float k = (s - m_s[i - 1]) / std::max(1e-6f, m_s[i] - m_s[i - 1]);
        const float n = float(m_s.size() - 1);
        const float x = m_length * (float(i - 1) + k) / n;
        const float u = x / m_length;
        const float z = m_zEnd * Smooth(u) + m_bump * std::pow(std::sin(PI * u), 2.0f);
        const float dzdx = (m_zEnd * 6.0f * u * (1.0f - u) + m_bump * PI * std::sin(2.0f * PI * u)) / m_length;
        position = m_start + glm::vec3(x, 0.0f, z);
        heading = std::atan2(-dzdx, 1.0f);
    }

    // ------------------------------------------------------------------ speed profile
    // v(t) = vmax * smoothstep(t / ramp) up, cruise, mirrored down; the ramp distance is vmax * ramp / 2.
    float SpeedProfile::Duration() const {
        const float rampDist = vmax * ramp * 0.5f;
        if (2.0f * rampDist >= length) return 2.0f * std::sqrt(length / vmax * ramp);   // short path: no cruise (approximate)
        return 2.0f * ramp + (length - 2.0f * rampDist) / vmax;
    }
    float SpeedProfile::Distance(float t) const {
        const float T = Duration();
        t = std::clamp(t, 0.0f, T);
        auto rampIntegral = [&](float tau) { const float u = std::clamp(tau / ramp, 0.0f, 1.0f); return vmax * ramp * (u * u * u - 0.5f * u * u * u * u); };   // integral of smoothstep
        const float rampDist = rampIntegral(ramp);
        if (t <= ramp) return rampIntegral(t);
        if (t >= T - ramp) return length - rampIntegral(T - t);
        return rampDist + vmax * (t - ramp);
    }

    // ------------------------------------------------------------------ drone flight
    glm::vec3 DroneFlight::Position(float t) const {
        const float t1 = SPINUP, t2 = t1 + TAKEOFF, t3 = t2 + EIGHT, t4 = t3 + HOVER + TURN, t5 = t4 + LAND;
        if (t < t1) return glm::vec3(0.0f);
        if (t < t2) return glm::vec3(0.0f, HEIGHT * Smoother((t - t1) / TAKEOFF), 0.0f);
        if (t < t3) {   // figure eight through the origin; the phase eases in and out so it starts and ends in a hover
            const float tau = 2.0f * PI * Smoother((t - t2) / EIGHT);
            return glm::vec3(0.95f * std::sin(tau), HEIGHT + 0.10f * std::sin(tau) * std::sin(tau), 0.62f * std::sin(2.0f * tau));
        }
        if (t < t4) return glm::vec3(0.0f, HEIGHT, 0.0f);
        if (t < t5) return glm::vec3(0.0f, HEIGHT * (1.0f - Smoother((t - t4) / LAND)), 0.0f);
        return glm::vec3(0.0f);
    }

    float DroneFlight::Heading(float t) const {
        const float t2 = SPINUP + TAKEOFF, t3 = t2 + EIGHT, t4 = t3 + HOVER, t5 = t4 + TURN;
        auto travel = [&](float at) {   // heading along the horizontal velocity, blended in with the speed
            const glm::vec3 v = (Position(at + 0.02f) - Position(at - 0.02f)) / 0.04f;
            const float speed = std::hypot(v.x, v.z);
            const float a = std::atan2(-v.z, v.x);
            return std::pair<float, float>(a, std::clamp(speed / 0.35f, 0.0f, 1.0f));
        };
        if (t < t2) return 0.0f;
        if (t < t3) {
            // unwrap continuously from the start of the eight
            float h = 0.0f, prev = 0.0f;
            const int steps = 120;
            for (int i = 0; i <= steps; ++i) {
                const float at = t2 + (t - t2) * float(i) / float(steps);
                auto [a, w] = travel(at);
                float d = std::remainder(a - prev, 2.0f * PI);
                prev = a;
                h += i == 0 ? 0.0f : d * w;
            }
            return h;
        }
        const float end = Heading(t3 - 1e-3f);
        if (t < t4) return end;
        if (t < t5) return end + PI * Smoother((t - t4) / TURN);
        return end + PI;
    }

    glm::quat DroneFlight::Attitude(float t) const {
        const float h = 1.0f / 60.0f;
        const glm::vec3 a = (Position(t + h) - 2.0f * Position(t) + Position(t - h)) / (h * h);
        const glm::vec3 thrust = glm::normalize(a + glm::vec3(0.0f, G, 0.0f));
        const glm::vec3 up(0, 1, 0);
        const float c = glm::dot(up, thrust);
        glm::quat tilt(1, 0, 0, 0);
        if (c < 0.99999f) tilt = glm::angleAxis(std::acos(std::clamp(c, -1.0f, 1.0f)), glm::normalize(glm::cross(up, thrust)));
        return tilt * Yaw(Heading(t));
    }

    float DroneFlight::RotorSpeed(float t) const {
        const float hover = 9.0f;   // rev/s, visual rate (sampled at 60 fps it reads as a fast blur, not a wagon wheel)
        const float t1 = SPINUP, end = Duration();
        if (t < t1) return hover * 0.85f * Smooth(t / t1);
        if (t > end - SPINDOWN) return hover * 0.85f * (1.0f - Smooth((t - (end - SPINDOWN)) / SPINDOWN));
        const float h = 1.0f / 60.0f;
        const glm::vec3 a = (Position(t + h) - 2.0f * Position(t) + Position(t - h)) / (h * h);
        return hover * std::sqrt(glm::length(a + glm::vec3(0.0f, G, 0.0f)) / G);   // thrust ~ rotor speed squared
    }
}
