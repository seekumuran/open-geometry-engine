#include "RoverAssembly.h"
#include "CeaKit.h"
#include "CeaSpec.h"

#include "Ogen/Scene/Components.h"

#include <cmath>
#include <string>

using namespace Ogen;
namespace S = Cea::Spec;

namespace Cea::RoverAssembly {
    namespace {
        constexpr float PI = Kit::PI;
        Entity Part(Scene& s, const std::string& name, Entity parent, const std::string& file, const std::string& material,
                    const glm::vec3& position = glm::vec3(0.0f), bool castShadows = true) {
            return Kit::Part(s, name, parent, std::string(Kit::MESH) + file, material, position, castShadows);
        }
        glm::quat Yaw(float a) { return glm::angleAxis(a, glm::vec3(0, 1, 0)); }
        const glm::vec3 AXES[4] = { { 0, 1, 0 }, { 0, 0, 1 }, { 0, 0, 1 }, { 0, 0, 1 } };
    }

    Result Build(Scene& s, Entity parent, const std::string& name, const glm::vec3& position, const glm::quat& rotation,
                 const glm::quat& bodyRotation) {
        Result out;
        auto wire = [](float od, const char* material) { return Kit::RunStyle{ od, material }; };

        Entity rover = Kit::Group(s, name, parent, position);
        rover.Get<Transform>().rotation = rotation;
        Entity body = Kit::Group(s, BODY, rover);
        body.Get<Transform>().rotation = bodyRotation;
        out.root = rover;
        out.body = body;

        // ---- chassis: open black tub, standoffs, black top plate, raised arm platform
        Entity chassis = Kit::Group(s, "Chassis", body);
        Part(s, "Chassis tub", chassis, "rover_chassis.obj", "CEA/Anodised");
        Part(s, "Bumpers", chassis, "rover_bumpers.obj", "CEA/Anodised");
        Part(s, "Deck standoffs", chassis, "rover_standoffs.obj", "CEA/Aluminium");
        Part(s, "Equipment deck", chassis, "rover_deck.obj", "CEA/Anodised");
        Part(s, "Deck holes", chassis, "rover_deck_holes.obj", "CEA/Hole", glm::vec3(0.0f), false);
        Part(s, "Deck fasteners", chassis, "rover_fasteners.obj", "CEA/Stainless");
        Part(s, "Arm mounting platform", chassis, "rover_arm_platform.obj", "CEA/Anodised");
        Part(s, "Side service panel", chassis, "rover_side_panel.obj", "CEA/Anodised");

        // ---- bodywork: yellow fenders on brackets, yellow front panel (the -Z parts are the +Z parts mirrored)
        Entity bodywork = Kit::Group(s, "Bodywork", body);
        Part(s, "Fender brackets L", bodywork, "rover_fender_bracket.obj", "CEA/Anodised").Get<Transform>().scale = glm::vec3(1.0f, 1.0f, -1.0f);
        Part(s, "Fender brackets R", bodywork, "rover_fender_bracket.obj", "CEA/Anodised");
        Part(s, "Fender L", bodywork, "rover_fender.obj", "CEA/RoverYellow").Get<Transform>().scale = glm::vec3(1.0f, 1.0f, -1.0f);
        Part(s, "Fender R", bodywork, "rover_fender.obj", "CEA/RoverYellow");
        Part(s, "Front panel", bodywork, "rover_front_panel.obj", "CEA/RoverYellow");

        // ---- drive: four gearmotors, four wheels (block-tread tyre, Y-spoke rim, hub)
        Entity drive = Kit::Group(s, "Drive system", body);
        const glm::vec3 wheelPos[4] = { { S::RV_WHEEL_X, S::RV_WHEEL_R, -S::RV_WHEEL_Z }, { S::RV_WHEEL_X, S::RV_WHEEL_R, S::RV_WHEEL_Z },
                                       { -S::RV_WHEEL_X, S::RV_WHEEL_R, -S::RV_WHEEL_Z }, { -S::RV_WHEEL_X, S::RV_WHEEL_R, S::RV_WHEEL_Z } };
        for (int w = 0; w < 4; ++w) {
            const bool right = wheelPos[w].z > 0.0f;
            Entity motor = Part(s, MOTORS[w], drive, "rover_gearmotor.obj", "CEA/MotorBlack", { wheelPos[w].x, wheelPos[w].y, 0.0f });
            if (!right) motor.Get<Transform>().scale = glm::vec3(1.0f, 1.0f, -1.0f);
            Entity wheel = Kit::Group(s, WHEELS[w], drive, wheelPos[w]);
            if (right) wheel.Get<Transform>().rotation = Yaw(PI);   // rim face outwards
            Part(s, "Tyre", wheel, "rover_tyre.obj", "CEA/Rubber");
            Part(s, "Rim", wheel, "rover_rim.obj", "CEA/RimBlue");
            Part(s, "Hub", wheel, "rover_hub.obj", "CEA/Anodised");
        }

        // ---- electronics: inside the tub (photos 18-21), the top plate is the lid
        Entity elec = Kit::Group(s, "Electronics", body);
        Part(s, "Battery pack", elec, "rover_battery.obj", "CEA/Battery");
        auto driver = [&](const char* dn, const glm::vec3& at, float yaw) {
            Entity d = Kit::Group(s, dn, elec, at);
            d.Get<Transform>().rotation = Yaw(yaw);
            Part(s, "Driver board", d, "driver_board.obj", "CEA/DriverBlue");
            Part(s, "Capacitors", d, "driver_caps.obj", "CEA/CapOrange");
            Part(s, "Power strip", d, "driver_terminals.obj", "CEA/Amber");
            Part(s, "Signal terminals", d, "driver_green.obj", "CEA/TerminalGreen");
            Part(s, "MOSFETs and ICs", d, "driver_chips.obj", "CEA/ICBlack");
            return d;
        };
        driver("Motor driver A", S::RV_DRIVER_A, 0.0f);
        driver("Motor driver B", S::RV_DRIVER_B, PI);
        Entity esp = Kit::Group(s, "ESP32-S3 controller", elec, S::RV_ESP);
        Part(s, "ESP32-S3 board", esp, "esp32_pcb.obj", "CEA/BoardGreen");
        Part(s, "Headers, antenna, buttons", esp, "esp32_parts.obj", "CEA/ICBlack");
        Part(s, "Module shield and USB-C", esp, "esp32_metal.obj", "CEA/Tin");
        Entity bb = Kit::Group(s, "Breadboard", elec);
        Part(s, "Breadboard body", bb, "breadboard.obj", "CEA/Breadboard");
        Part(s, "Breadboard channel", bb, "breadboard_grooves.obj", "CEA/Hole", glm::vec3(0.0f), false);
        Entity pca = Kit::Group(s, "PCA9685 servo driver", elec, S::RV_PCA);
        pca.Get<Transform>().rotation = Yaw(-0.5f * PI);   // long axis along Z, servo headers facing the arm
        Part(s, "PCA9685 board", pca, "pca_board.obj", "CEA/PCABlue");
        Part(s, "PCA9685 headers", pca, "pca_headers.obj", "CEA/ICBlack");
        Part(s, "PCA9685 terminal", pca, "pca_terminal.obj", "CEA/TerminalGreen");
        Part(s, "PCA9685 capacitor", pca, "pca_cap.obj", "CEA/Tin");

        // ---- LiDAR (RPLIDAR-class 2D scanner on a mast)
        Entity lidar = Kit::Group(s, LIDAR, body, S::RV_LIDAR);
        Part(s, "LiDAR mast", lidar, "lidar_mast.obj", "CEA/Aluminium");
        Part(s, "LiDAR base", lidar, "lidar_base.obj", "CEA/LidarBody", { 0.0f, S::RV_LIDAR_MAST, 0.0f });
        Entity head = Kit::Group(s, LIDAR_HEAD, lidar, { 0.0f, S::RV_LIDAR_MAST + 0.022f, 0.0f });
        Part(s, "Rotor housing", head, "lidar_head.obj", "CEA/LidarBody");
        Part(s, "Optical window", head, "lidar_window.obj", "CEA/LidarWindow");

        // ---- arm: J1 yaw -> J2 shoulder -> J3 elbow -> J4 wrist -> end effector + sensor head (joint
        // frames, links along +X). Each servo body sits in the link before the joint it drives, its horn
        // in the driven link. The IK chain is J1-J4; wrist-rotate and gripper servos are not articulated.
        Entity arm = Kit::Group(s, ARM, body, S::RV_ARM_BASE);
        const float shaft = S::RV_BASE_SERVO_TOP - 0.002f - S::SERVO_HZ;
        Part(s, "Base servo mount", arm, "arm_base.obj", "CEA/Anodised");
        Entity baseServo = Part(s, "Base servo", arm, "arm_servo.obj", "CEA/ServoBlue", { 0.0f, shaft, 0.0f });
        baseServo.Get<Transform>().rotation = glm::angleAxis(-0.5f * PI, glm::vec3(1, 0, 0));
        Entity j1 = Kit::Group(s, JOINTS[0], arm);
        Part(s, "Base turntable", j1, "arm_turntable.obj", "CEA/HornOrange");
        Part(s, "Shoulder cradle", j1, "arm_cradle.obj", "CEA/Anodised");
        Entity shoulderServo = Part(s, "Shoulder actuator", j1, "arm_servo.obj", "CEA/ServoBlue", { 0.0f, S::RV_SHOULDER_H, 0.0f });
        shoulderServo.Get<Transform>().rotation = glm::angleAxis(0.5f * PI, glm::vec3(0, 0, 1));
        Entity j2 = Kit::Group(s, JOINTS[1], j1, { 0.0f, S::RV_SHOULDER_H, 0.0f });
        Part(s, "Shoulder horn", j2, "arm_horn.obj", "CEA/HornOrange");
        Part(s, "Upper link", j2, "arm_upper.obj", "CEA/Anodised");
        Part(s, "Upper arm cable wrap", j2, "arm_cable_upper.obj", "CEA/Strap");
        Part(s, "Elbow actuator", j2, "arm_servo.obj", "CEA/ServoBlue", { S::RV_L2, 0.0f, 0.0f });
        Entity j3 = Kit::Group(s, JOINTS[2], j2, { S::RV_L2, 0.0f, 0.0f });
        Part(s, "Elbow horn", j3, "arm_horn.obj", "CEA/HornOrange");
        Part(s, "Forearm link", j3, "arm_fore.obj", "CEA/Anodised");
        Part(s, "Forearm tube", j3, "arm_tube.obj", "CEA/Aluminium");
        Part(s, "Forearm cable wrap", j3, "arm_cable_fore.obj", "CEA/Strap");
        Part(s, "Wrist actuator", j3, "arm_servo.obj", "CEA/ServoBlue", { S::RV_L3, 0.0f, 0.0f });
        Entity j4 = Kit::Group(s, JOINTS[3], j3, { S::RV_L3, 0.0f, 0.0f });
        Part(s, "Wrist horn", j4, "arm_horn.obj", "CEA/HornOrange");
        Part(s, "Wrist bracket", j4, "arm_wrist.obj", "CEA/Anodised");
        Entity effector = Kit::Group(s, "End effector", j4);
        Entity rotServo = Part(s, "Wrist rotate servo", effector, "arm_servo.obj", "CEA/ServoBlue", { 0.0f, -0.053f, 0.0f });
        rotServo.Get<Transform>().rotation = glm::angleAxis(0.5f * PI, glm::vec3(1, 0, 0));
        Entity rotHorn = Part(s, "Rotate horn", effector, "arm_horn_disc.obj", "CEA/HornOrange", { 0.0f, -0.053f, 0.0f });
        rotHorn.Get<Transform>().rotation = rotServo.Get<Transform>().rotation;
        Part(s, "Claw gripper", effector, "arm_gripper.obj", "CEA/Anodised");
        Entity gripServo = Part(s, "Gripper servo", effector, "arm_servo.obj", "CEA/ServoBlue", { -0.005f, -0.066f, 0.040f });
        gripServo.Get<Transform>().rotation = Yaw(PI);
        Entity headGroup = Kit::Group(s, SENSORS, j4);
        Part(s, "Head bracket", headGroup, "sensor_head.obj", "CEA/Aluminium");
        const float plate = -S::RV_HEAD_PLATE;
        Entity moist = Kit::Group(s, "Soil moisture sensor", headGroup, { -S::PROBE_SPACING, plate, 0.0f });
        Part(s, "Moisture probe housing", moist, "probe_moisture_body.obj", "CEA/DarkPlastic");
        Part(s, "Moisture probe blade", moist, "probe_moisture_blade.obj", "CEA/PCBDark");
        Entity temp = Kit::Group(s, "Soil temperature sensor", headGroup, { 0.0f, plate, 0.0f });
        Part(s, "Temperature probe", temp, "probe_temperature.obj", "CEA/Stainless");
        Entity ph = Kit::Group(s, "Soil pH sensor", headGroup, { S::PROBE_SPACING, plate, 0.0f });
        Part(s, "pH electrode body", ph, "probe_ph_body.obj", "CEA/DarkPlastic");
        Part(s, "pH glass tip", ph, "probe_ph_tip.obj", "CEA/PHGlass", glm::vec3(0.0f), false);

        // ---- wiring (rover frame, axis-aligned runs): ESP32-S3 -> both motor drivers (logic), LiPo ->
        // driver power strips, PCA9685 -> base servo (arm bus), LiDAR USB cable down through the deck hole
        Entity rw = Kit::Group(s, WIRING, body);
        const char* logic[4] = { "CEA/Wire/Yellow", "CEA/Wire/Green", "CEA/Wire/Blue", "CEA/Wire/White" };
        const float strip = S::RV_FLOOR_TOP + 0.0196f + 0.001f, packTop = S::RV_BATTERY.y + S::RV_BATTERY_HALF.y;
        for (int k = 0; k < 2; ++k) {   // power first (named so they sort before the signal runs)
            const char* mat = k ? "CEA/Wire/Black" : "CEA/Wire/Red";
            const float yh = 0.094f - 0.006f * float(k), xa = 0.054f + 0.008f * float(k), xb = -0.062f - 0.008f * float(k);
            Kit::BuildRun(s, rw, k ? "1 Power A -" : "1 Power A +", { { xa, packTop, 0.018f }, { xa, yh, 0.018f },
                          { xa, yh, S::RV_DRIVER_A.z + 0.021f }, { xa, strip, S::RV_DRIVER_A.z + 0.021f } }, wire(0.003f, mat));
            Kit::BuildRun(s, rw, k ? "1 Power B -" : "1 Power B +", { { xb, packTop, -0.018f }, { xb, yh, -0.018f },
                          { xb, yh, S::RV_DRIVER_B.z - 0.021f }, { xb, strip, S::RV_DRIVER_B.z - 0.021f } }, wire(0.003f, mat));
        }
        const float espPin = S::RV_ESP.y + 0.0016f + 0.0085f, drvPin = S::RV_FLOOR_TOP + 0.014f + 0.001f;
        const float xe[4] = { -0.012f, -0.004f, 0.004f, 0.012f };
        const float xdA[4] = { 0.058f, 0.066f, 0.078f, 0.086f };
        for (int k = 0; k < 4; ++k) {
            const float yh = 0.112f - 0.006f * float(k);
            Kit::BuildRun(s, rw, "2 Signal A " + std::to_string(k + 1), { { S::RV_ESP.x + xe[k], espPin, 0.0136f }, { S::RV_ESP.x + xe[k], yh, 0.0136f },
                          { xdA[k], yh, 0.0136f }, { xdA[k], yh, S::RV_DRIVER_A.z - 0.030f }, { xdA[k], drvPin, S::RV_DRIVER_A.z - 0.030f } }, wire(0.0015f, logic[k]));
            Kit::BuildRun(s, rw, "2 Signal B " + std::to_string(k + 1), { { S::RV_ESP.x + xe[k], espPin, -0.0136f }, { S::RV_ESP.x + xe[k], yh - 0.003f, -0.0136f },
                          { -xdA[k], yh - 0.003f, -0.0136f }, { -xdA[k], yh - 0.003f, S::RV_DRIVER_B.z + 0.030f }, { -xdA[k], drvPin, S::RV_DRIVER_B.z + 0.030f } }, wire(0.0015f, logic[3 - k]));
        }
        const glm::vec3 ab = S::RV_ARM_BASE;
        const float hdr = S::RV_DECK_TOP + 0.0066f + 0.0085f + 0.001f;
        Kit::BuildRun(s, rw, "3 Arm actuator bus", { { ab.x + S::SERVO_FRONT + 0.0005f, ab.y + 0.012f, 0.0f }, { ab.x + 0.060f, ab.y + 0.012f, 0.0f },
                                                   { ab.x + 0.060f, S::RV_DECK_TOP + 0.004f, 0.0f }, { ab.x + 0.060f, S::RV_DECK_TOP + 0.004f, 0.100f },
                                                   { S::RV_PCA.x + 0.008f, S::RV_DECK_TOP + 0.004f, 0.100f }, { S::RV_PCA.x + 0.008f, hdr, 0.100f } }, wire(0.003f, "CEA/Cable"));
        const float lx = S::RV_LIDAR.x, ly = S::RV_LIDAR.y + S::RV_LIDAR_MAST + 0.011f;
        Kit::BuildRun(s, rw, "3 LiDAR USB cable", { { lx - 0.029f, ly, 0.0f }, { 0.085f, ly, 0.0f }, { 0.085f, S::RV_DECK - 0.012f, 0.0f } }, wire(0.0025f, "CEA/Cable"));
        return out;
    }

    ArmPose StowPose() {
        const float d = PI / 180.0f;
        return ArmPose{ { 0.0f, 100.0f * d, -135.0f * d, 35.0f * d } };   // folded, probe tips clear of the deck wiring
    }
    ArmPose Lerp(const ArmPose& a, const ArmPose& b, float t) {
        ArmPose p{};
        for (int i = 0; i < 4; ++i) p.q[i] = a.q[i] + std::remainder(b.q[i] - a.q[i], 2.0f * PI) * t;
        return p;
    }
    void SetArm(Scene& s, const ArmPose& pose) {
        for (int i = 0; i < 4; ++i) if (Entity j = s.FindByName(JOINTS[i])) j.LocalTransform().rotation = glm::angleAxis(pose.q[i], AXES[i]);
    }
    ArmPose GetArm(Scene& s) {
        ArmPose p{};
        for (int i = 0; i < 4; ++i) {
            if (Entity j = s.FindByName(JOINTS[i])) {
                const glm::quat q = j.LocalTransform().rotation;
                const float angle = 2.0f * std::atan2(glm::length(glm::vec3(q.x, q.y, q.z)), q.w);
                const float sign = glm::dot(glm::vec3(q.x, q.y, q.z), AXES[i]) < 0.0f ? -1.0f : 1.0f;
                p.q[i] = std::remainder(angle * sign, 2.0f * PI);
            }
        }
        return p;
    }
    bool SolveArm(Scene& s, const glm::vec3& tipWorld, ArmPose& out) {
        Entity arm = s.FindByName(ARM);
        if (!arm) return false;
        const glm::vec3 p = glm::vec3(glm::inverse(arm.WorldMatrix()) * glm::vec4(tipWorld, 1.0f));
        const float r = std::sqrt(p.x * p.x + p.z * p.z);
        const float dy = p.y + S::RV_HEAD - S::RV_SHOULDER_H;
        const float L2 = S::RV_L2, L3 = S::RV_L3;
        const float c3 = (r * r + dy * dy - L2 * L2 - L3 * L3) / (2.0f * L2 * L3);
        if (c3 < -1.0f || c3 > 1.0f) return false;
        out.q[0] = std::atan2(-p.z, p.x);
        out.q[2] = -std::acos(c3);
        out.q[1] = std::atan2(dy, r) - std::atan2(L3 * std::sin(out.q[2]), L2 + L3 * std::cos(out.q[2]));
        out.q[3] = -(out.q[1] + out.q[2]);
        return true;
    }
    void SetWheelRoll(Scene& s, const float roll[4]) {
        for (int w = 0; w < 4; ++w) {
            Entity wheel = s.FindByName(WHEELS[w]);
            if (!wheel) continue;
            const bool right = (w % 2) == 1;
            // the right wheels are yawed 180 degrees, so their local +Z is the rover's -Z
            const glm::quat base = right ? Yaw(PI) : glm::quat(1, 0, 0, 0);
            wheel.LocalTransform().rotation = base * glm::angleAxis((right ? 1.0f : -1.0f) * roll[w], glm::vec3(0, 0, 1));
        }
    }
}
