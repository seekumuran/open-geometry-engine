#pragma once
// CEA mapping drone assembly (ported from the Old-McDonald drone; cea-kinematics photos 6-12):
// F450-class quad in X configuration, Pixhawk 2.4.8 flight controller on blue foam dampers,
// ReadyToSky GPS on a mast, I2C splitter, buzzer, four ESCs, red-band brushless motors, 10 inch
// props, LiPo under the frame, four landing legs. No exploded-view offsets.
#include "Ogen/Scene/Scene.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include <string>

namespace Cea::DroneAssembly {
    inline constexpr const char* FRAME = "Frame (F450 class)";
    inline constexpr const char* PROPULSION = "Propulsion";
    inline constexpr const char* PROPELLERS = "Propellers";
    inline constexpr const char* ELECTRONICS = "Electronics";
    inline constexpr const char* FC = "Flight controller - Pixhawk 2.4.8";
    inline constexpr const char* GPS = "GPS - ReadyToSky";
    inline constexpr const char* BATTERY = "Battery - LiPo";
    inline constexpr const char* GEAR = "Landing gear";
    inline constexpr const char* WIRING = "Drone wiring";

    // Builds `name` under `parent`; frame centre over the origin, +X forward, feet on y = 0.
    Ogen::Entity Build(Ogen::Scene& scene, Ogen::Entity parent, const std::string& name, const glm::vec3& position,
                       const glm::quat& rotation);

    // Rotor visuals: `angle[i]` is propeller i's spin angle (radians), `disc` 0 .. 1 the swept-disc opacity.
    void SetRotors(Ogen::Scene& scene, const float angle[4], float disc);
}
