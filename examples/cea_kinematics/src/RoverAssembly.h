#pragma once
// CEA soil rover assembly, built from ordinary scene entities (ported from the Old-McDonald rover;
// cea-kinematics photos 1-5 and 13-21). Geometry: assets/meshes/cea (tools/CeaMeshes.cpp);
// dimensions: CeaSpec.h. No exploded-view offsets: the build director places every part from a
// short approach along its own mating axis (BuildSequence.cpp).
#include "Ogen/Scene/Scene.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include <string>

namespace Cea::RoverAssembly {
    inline constexpr const char* BODY = "Rover body";
    inline constexpr const char* ARM = "Sensor-positioning arm";
    inline constexpr const char* LIDAR = "LiDAR";
    inline constexpr const char* LIDAR_HEAD = "LiDAR head";
    inline constexpr const char* SENSORS = "Soil sensor head";
    inline constexpr const char* WIRING = "Rover wiring";
    inline constexpr const char* JOINTS[4] = { "J1 Base yaw", "J2 Shoulder", "J3 Elbow", "J4 Wrist" };
    inline constexpr const char* WHEELS[4] = { "Wheel FL", "Wheel FR", "Wheel RL", "Wheel RR" };     // L = -Z side, R = +Z side
    inline constexpr const char* MOTORS[4] = { "Gearmotor FL", "Gearmotor FR", "Gearmotor RL", "Gearmotor RR" };

    struct Result { Ogen::Entity root, body; };

    // Builds `name` under `parent` at `position` / `rotation`, with the rover body (+X forward, ground
    // contact at y = 0, local `bodyRotation`) as its child.
    Result Build(Ogen::Scene& scene, Ogen::Entity parent, const std::string& name, const glm::vec3& position,
                 const glm::quat& rotation, const glm::quat& bodyRotation);

    // Arm joint angles (J1 yaw about Y, J2-J4 about Z, radians).
    struct ArmPose { float q[4]; };
    ArmPose StowPose();
    ArmPose Lerp(const ArmPose& a, const ArmPose& b, float t);
    void SetArm(Ogen::Scene& scene, const ArmPose& pose);
    ArmPose GetArm(Ogen::Scene& scene);
    // Analytic IK: J1 yaw towards the target, J2 / J3 planar two-link (elbow up) to the wrist point
    // RV_HEAD above the probe tips, J4 keeps the sensor head vertical.
    bool SolveArm(Ogen::Scene& scene, const glm::vec3& tipWorld, ArmPose& out);

    // Wheel spin (radians about each wheel's axle, positive = rolling forward).
    void SetWheelRoll(Ogen::Scene& scene, const float roll[4]);
}
