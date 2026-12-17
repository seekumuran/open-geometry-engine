#include "DroneAssembly.h"
#include "CeaKit.h"
#include "CeaSpec.h"

#include "Ogen/Render/Renderer.h"
#include "Ogen/Scene/Components.h"

#include <cmath>
#include <string>

using namespace Ogen;
namespace S = Cea::Spec;

namespace Cea::DroneAssembly {
    namespace {
        constexpr float PI = Kit::PI;
        Entity Part(Scene& s, const std::string& name, Entity parent, const std::string& file, const std::string& material,
                    const glm::vec3& position = glm::vec3(0.0f), bool castShadows = true) {
            return Kit::Part(s, name, parent, std::string(Kit::MESH) + file, material, position, castShadows);
        }
        glm::quat Yaw(float a) { return glm::angleAxis(a, glm::vec3(0, 1, 0)); }   // +X -> (cos a, 0, -sin a)
        float ArmAngle(int i) { return PI * 0.25f + PI * 0.5f * float(i); }      // 1 front-left, 2 rear-left, 3 rear-right, 4 front-right
    }

    Entity Build(Scene& s, Entity parent, const std::string& name, const glm::vec3& position, const glm::quat& rotation) {
        auto wire = [](float od, const char* material) { return Kit::RunStyle{ od, material }; };
        Entity drone = Kit::Group(s, name, parent, position);
        drone.Get<Transform>().rotation = rotation;

        // ---- frame: power distribution bottom plate, four lattice arms (X), slotted top plate
        Entity frame = Kit::Group(s, FRAME, drone);
        Part(s, "Power distribution board", frame, "drone_pdb.obj", "CEA/PCBDark");
        Part(s, "PDB pads", frame, "drone_pdb_pads.obj", "CEA/Copper");
        Part(s, "Top plate", frame, "drone_top_plate.obj", "CEA/Carbon");
        Part(s, "Frame screws", frame, "drone_frame_screws.obj", "CEA/Stainless");

        Entity gear = Kit::Group(s, GEAR, drone);
        Entity propulsion = Kit::Group(s, PROPULSION, drone);
        Entity props = Kit::Group(s, PROPELLERS, drone);
        Entity elec = Kit::Group(s, ELECTRONICS, drone);
        Entity dw = Kit::Group(s, WIRING, drone);

        for (int i = 0; i < 4; ++i) {
            const std::string n = std::to_string(i + 1);
            const glm::quat r = Yaw(ArmAngle(i));
            auto at = [&](const glm::vec3& armLocal) { return r * armLocal; };   // arm frame -> drone frame

            Part(s, "Arm beam " + n, frame, "drone_arm.obj", "CEA/FrameBlack").Get<Transform>().rotation = r;
            Part(s, "Motor mount " + n, frame, "drone_motor_mount.obj", "CEA/Anodised", at({ S::DR_MOTOR_R, S::DR_ARM_Y0 + S::DR_ARM_H, 0.0f })).Get<Transform>().rotation = r;
            Part(s, "Cable tie " + n, frame, "drone_cable_tie.obj", "CEA/CableTie").Get<Transform>().rotation = r;
            Part(s, "Landing leg " + n, gear, "drone_leg.obj", "CEA/DarkPlastic").Get<Transform>().rotation = r;

            Entity motor = Kit::Group(s, "Motor " + n, propulsion, at({ S::DR_MOTOR_R, S::DR_MOTOR_Y, 0.0f }));
            motor.Get<Transform>().rotation = r;
            Part(s, "Motor body " + n, motor, "drone_motor.obj", "CEA/MotorBlack");
            Part(s, "Motor band " + n, motor, "drone_motor_band.obj", "CEA/MotorRed");

            Entity prop = Kit::Group(s, "Propeller " + n, props, at({ S::DR_MOTOR_R, S::DR_PROP_Y, 0.0f }));
            prop.Get<Transform>().rotation = r;
            Entity blades = Part(s, "Blades " + n, prop, "drone_prop.obj", "CEA/Prop");
            if (i % 2) blades.Get<Transform>().scale = glm::vec3(1.0f, 1.0f, -1.0f);   // counter-rotating pitch
            Part(s, "Prop nut " + n, prop, "drone_prop_nut.obj", "CEA/Stainless");
            Part(s, "Rotor disc " + n, prop, "drone_prop_disc.obj", "CEA/PropDisc", glm::vec3(0.0f), false).Get<MeshRenderer>().visible = false;

            Part(s, "ESC " + n, elec, "drone_esc.obj", "CEA/ESC", at({ S::DR_ESC_R, S::DR_ARM_Y0 - 0.0045f, 0.0f })).Get<Transform>().rotation = r;

            // ESC leads (arm frame): power to the PDB pads, three phases up to the motor
            Entity leads = Kit::Group(s, "ESC leads " + n, dw);
            leads.Get<Transform>().rotation = r;
            const float yE = S::DR_ARM_Y0 - 0.0045f, yP = S::DR_GEAR + S::DR_PLATE_T + 0.0008f;
            for (int k = 0; k < 2; ++k) {
                const float z = k ? 0.007f : -0.007f;
                Kit::BuildRun(s, leads, std::string(k ? "ESC power - " : "ESC power + ") + n,
                              { { S::DR_ESC_R - 0.022f, yE, z }, { 0.068f, yE, z }, { 0.068f, yP, z }, { 0.045f, yP, z } },
                              wire(0.0016f, k ? "CEA/Wire/Black" : "CEA/Wire/Red"));
            }
            for (int k = 0; k < 3; ++k) {
                const float z = -0.004f + 0.004f * float(k);
                Kit::BuildRun(s, leads, "Motor phase " + n + "-" + std::to_string(k + 1),
                              { { S::DR_ESC_R + 0.022f, yE, z }, { 0.198f, yE, z }, { 0.198f, S::DR_MOTOR_Y + 0.004f, z }, { 0.2105f, S::DR_MOTOR_Y + 0.004f, z } },
                              wire(0.0012f, "CEA/Wire/Blue"));
            }
        }

        // ---- flight controller (Pixhawk 2.4.8) on its damping mount, buzzer, I2C splitter
        Entity fc = Kit::Group(s, FC, elec);
        Part(s, "Mounting plate", fc, "drone_fc_mount.obj", "CEA/DarkPlastic");
        Part(s, "Blue foam dampers", fc, "drone_fc_dampers.obj", "CEA/FoamCyan");
        Entity fcCase = Kit::Group(s, "Pixhawk 2.4.8", fc);
        Part(s, "Pixhawk 2.4.8 case", fcCase, "drone_fc.obj", "CEA/FCCase");
        Part(s, "FC connectors", fcCase, "drone_fc_ports.obj", "CEA/DarkPlastic");
        Part(s, "Buzzer", elec, "drone_buzzer.obj", "CEA/BuzzerBlack");
        Part(s, "I2C splitter", elec, "drone_i2c_splitter.obj", "CEA/SplitterPCB");

        // ---- GPS (ReadyToSky) on its mast
        Entity gps = Kit::Group(s, GPS, drone, S::DR_GPS_MAST);
        Part(s, "GPS mast", gps, "drone_gps_mast.obj", "CEA/Carbon");
        Part(s, "GPS puck", gps, "drone_gps.obj", "CEA/GPS", { 0.0f, S::DR_GPS_MAST_H, 0.0f });

        // ---- battery under the frame
        Entity bat = Kit::Group(s, BATTERY, drone);
        Part(s, "Battery tray", bat, "drone_tray.obj", "CEA/Carbon");
        Part(s, "LiPo pack", bat, "drone_battery.obj", "CEA/LipoBlue");
        Part(s, "Battery straps", bat, "drone_strap.obj", "CEA/Strap");

        // ---- drone wiring (frame frame): GPS cable down the mast to the FC, battery lead to the PDB
        const float fcPortY = S::DR_FC.y + S::DR_FC_HALF.y, plateTop = S::DR_TOP + S::DR_PLATE_T;
        for (int k = 0; k < 2; ++k) {
            const float z = k ? 0.004f : -0.004f, yb = S::DR_BATTERY_Y, yp = S::DR_GEAR + S::DR_PLATE_T + 0.0016f;
            Kit::BuildRun(s, dw, k ? "Battery lead -" : "Battery lead +",
                          { { S::DR_BATTERY_HALF.x, yb, z }, { 0.088f, yb, z }, { 0.088f, yp, z }, { 0.058f, yp, z } }, wire(0.003f, k ? "CEA/Wire/Black" : "CEA/Wire/Red"));
        }
        Kit::BuildRun(s, dw, "GPS cable", { { S::DR_GPS_MAST.x + 0.006f, plateTop + S::DR_GPS_MAST_H - 0.006f, 0.0f }, { S::DR_GPS_MAST.x + 0.006f, fcPortY, 0.0f },
                                           { -S::DR_FC_HALF.x - 0.003f, fcPortY, 0.0f } }, wire(0.0015f, "CEA/Cable"));
        return drone;
    }

    void SetRotors(Scene& s, const float angle[4], float disc) {
        Render::MaterialDesc d;
        if (const Render::MaterialDesc* m = Render::FindMaterial("CEA/PropDisc")) d = *m;
        d.opacity = 0.09f * disc;
        Render::RegisterMaterial("CEA/PropDisc", d);
        for (int i = 0; i < 4; ++i) {
            const std::string n = std::to_string(i + 1);
            if (Entity p = s.FindByName("Propeller " + n)) p.LocalTransform().rotation = Yaw(ArmAngle(i)) * glm::angleAxis(angle[i], glm::vec3(0, 1, 0));
            if (Entity r = s.FindByName("Rotor disc " + n)) r.Get<MeshRenderer>().visible = disc > 0.01f;
        }
    }
}
