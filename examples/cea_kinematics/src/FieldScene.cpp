#include "FieldScene.h"
#include "CadInk.h"
#include "CeaKit.h"
#include "CeaMaterials.h"
#include "CeaSpec.h"
#include "DroneAssembly.h"
#include "Motion.h"

#include "Ogen/AI/Navigation.h"
#include "Ogen/Animation/Animation.h"
#include "Ogen/Core/Log.h"
#include "Ogen/Framework/GameContext.h"
#include "Ogen/Framework/SceneManager.h"
#include "Ogen/Scene/Components.h"

#include <glm/gtc/quaternion.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

using namespace Ogen;
namespace S = Cea::Spec;
namespace RA = Cea::RoverAssembly;
using Cea::Motion::Smooth;
using Cea::Motion::Yaw;

namespace Cea {
    namespace {
        constexpr float PI = Kit::PI;
        const char* const NAV = "Navigation surface";
        uint32_t Hash(uint32_t x) { x ^= x >> 16; x *= 0x7feb352dU; x ^= x >> 15; x *= 0x846ca68bU; x ^= x >> 16; return x; }
        float Rand01(uint32_t seed) { return float(Hash(seed) & 0xFFFFFF) / float(0xFFFFFF); }
        Entity Part(Scene& s, const std::string& name, Entity parent, const std::string& file, const std::string& material,
                    const glm::vec3& position = glm::vec3(0.0f), bool castShadows = true) {
            return Kit::Part(s, name, parent, std::string(Kit::MESH) + file, material, position, castShadows);
        }
        Entity BoxCollider(Scene& s, const std::string& name, Entity parent, const glm::vec3& position, const glm::vec3& half, const glm::vec3& offset = glm::vec3(0.0f)) {
            Entity e = Kit::Group(s, name, parent, position);
            Collider c;
            c.shape.shape = Physics::ShapeType::Box;
            c.shape.halfExtents = half;
            c.shape.localPosition = offset;
            e.Add<Collider>(c);
            return e;
        }
    }

    void FieldScene::OnEnter(GameContext& ctx) {
        m_saved = Render::Settings();
        ctx.camera.Settings().verticalFovRadians = 0.66f;
        ctx.camera.Settings().orbitMinDistance = 0.1f;
        ctx.overlayVisible = false;
        ctx.crosshairVisible = false;
        ctx.physicsDebugDraw = false;
        Materials::RegisterAll();
        ApplyEnvironment();
        Build();
        RA::SetArm(*this, RA::StowPose());
        m_roverPos = S::DOCK;
        m_roverHeading = 0.0f;   // facing +X in its bay
        SetCadInk(true, 0.30f, 1.0f);
        m_cameraNearSet = false;
        ctx.camera.SetOrbit({ -1.5f, 0.3f, 0.6f }, 3.0f, 0.6f, -0.35f);
    }

    void FieldScene::OnExit(GameContext& ctx) {
        SetCadInk(false);
        Render::Settings() = m_saved;
        ctx.overlayVisible = true;
        ctx.crosshairVisible = true;
    }

    void FieldScene::ApplyEnvironment() {   // the OGEN dev viewport sky outside the glazing
        Render::RenderSettings& r = Render::Settings();
        const Render::RenderSettings dev{};
        r.skyColorZenith = dev.skyColorZenith;
        r.skyColorHorizon = dev.skyColorHorizon;
        r.groundColor = dev.groundColor;
        r.clearColor = dev.clearColor;
        r.ambientUp = { 0.10f, 0.105f, 0.115f };
        r.ambientDown = { 0.03f, 0.03f, 0.03f };
        r.ambientIntensity = 1.0f;
        r.rimColor = { 0.85f, 0.90f, 1.0f };
        r.rimIntensity = 0.10f;
        r.fog.enabled = false;
        r.exposure = 1.0f;
        r.bloom.threshold = 1.6f;
        r.bloom.intensity = 0.03f;
        r.ssao.radius = 0.10f;
        r.ssao.bias = 0.01f;
        r.shadowsEnabled = true;
        r.shadowDistance = 14.0f;
    }

    void FieldScene::Build() {
        Scene& s = *this;
        Entity studio = Kit::Group(s, "Lights", Entity());
        auto light = [&](const char* name, glm::vec3 position, glm::vec3 color, float intensity, bool shadows) {
            Entity e = Kit::Group(s, name, studio, position);
            e.Get<Transform>().rotation = glm::quatLookAt(glm::normalize(-position), glm::vec3(0, 1, 0));
            Light l;
            l.type = LightType::Directional;
            l.color = color;
            l.intensity = intensity;
            l.castShadows = shadows;
            e.Add<Light>(l);
        };
        light("Grow lights", { 1.5f, 6.0f, 2.5f }, { 1.0f, 0.95f, 0.88f }, 2.4f, true);
        light("Fill", { -4.0f, 3.0f, -3.0f }, { 0.75f, 0.82f, 1.0f }, 0.45f, false);
        light("Rim", { -3.0f, 2.5f, 4.0f }, { 0.90f, 0.94f, 1.0f }, 0.6f, false);

        // the editor's dev ground grid around the greenhouse (just under the slab)
        Materials::RegisterDevGrid();
        Entity ground = Kit::Group(s, "Ground", studio, { 0.0f, -0.121f, 0.0f });
        ground.Get<Transform>().scale = glm::vec3(40.0f, 1.0f, 40.0f);
        MeshRenderer plane{ "Plane", Materials::DEV_GRID };
        plane.uvScale = glm::vec2(0.5f);
        plane.castShadows = false;
        ground.Add<MeshRenderer>(plane);

        // greenhouse: slab, frame, glazing, pad mat (+ static colliders for the navigation grid)
        Entity gh = Kit::Group(s, "Greenhouse", Entity());
        Entity slab = Part(s, "Floor slab", gh, "gh_slab.obj", "CEA/Concrete");
        {
            Collider c;
            c.shape.halfExtents = glm::vec3(S::GH_HALF_X + S::SLAB_MARGIN, 0.06f, S::GH_HALF_Z + S::SLAB_MARGIN);
            c.shape.localPosition = glm::vec3(0.0f, -0.06f, 0.0f);
            slab.Add<Collider>(c);
        }
        Part(s, "Frame", gh, "gh_frame.obj", "CEA/Aluminium");
        Part(s, "Wall glazing", gh, "gh_glass_walls.obj", "CEA/Glass", glm::vec3(0.0f), false);
        Part(s, "Roof glazing", gh, "gh_glass_roof.obj", "CEA/Glass", glm::vec3(0.0f), false);
        Entity walls = Kit::Group(s, "Wall colliders", gh);
        BoxCollider(s, "North wall", walls, { 0.0f, 0.5f, -S::GH_HALF_Z }, { S::GH_HALF_X, 0.5f, 0.05f });
        BoxCollider(s, "South wall", walls, { 0.0f, 0.5f, S::GH_HALF_Z }, { S::GH_HALF_X, 0.5f, 0.05f });
        BoxCollider(s, "West wall", walls, { -S::GH_HALF_X, 0.5f, 0.0f }, { 0.05f, 0.5f, S::GH_HALF_Z });
        BoxCollider(s, "East wall", walls, { S::GH_HALF_X, 0.5f, 0.0f }, { 0.05f, 0.5f, S::GH_HALF_Z });
        Part(s, "Pad mat", gh, "pad_mat.obj", "CEA/PadMat", S::PAD, false);

        // raised beds and crops
        Entity beds = Kit::Group(s, "Growing beds", Entity());
        for (int b = 0; b < S::BEDS; ++b) {
            Entity bed = Kit::Group(s, "Bed " + std::to_string(b + 1), beds, { S::BED_CX, 0.0f, S::BED_Z[b] });
            Collider c;
            c.shape.halfExtents = glm::vec3(S::BED_HALF_X, 0.5f * S::BED_HEIGHT, S::BED_HALF_Z);
            c.shape.localPosition = glm::vec3(0.0f, 0.5f * S::BED_HEIGHT, 0.0f);
            bed.Add<Collider>(c);
            Part(s, "Timber frame", bed, "bed_frame.obj", "CEA/Timber");
            Part(s, "Soil", bed, "bed_soil.obj", "CEA/Soil");
            for (int row = 0; row < 2; ++row) for (int k = 0; k < S::PLANTS_PER_ROW; ++k) {
                char name[32];
                std::snprintf(name, sizeof(name), "Crop %d-%d-%02d", b + 1, row + 1, k + 1);
                const glm::vec3 local(S::PLANT_X0 + S::PLANT_DX * float(k) - S::BED_CX, S::SOIL_TOP, (row ? 1.0f : -1.0f) * S::PLANT_ROW_DZ);
                const uint32_t seed = uint32_t(b * 100 + row * 20 + k);
                Entity plant = Part(s, name, bed, Rand01(seed) < 0.5f ? "plant_a.obj" : "plant_b.obj", Rand01(seed + 7) < 0.5f ? "CEA/LeafA" : "CEA/LeafB", local);
                plant.Get<Transform>().rotation = Yaw(Rand01(seed + 3) * 2.0f * PI);
                plant.Get<Transform>().scale = glm::vec3(0.85f + 0.3f * Rand01(seed + 5));
            }
        }


        // greenhouse equipment. Every solid item has a static collider so the rover's 2D LiDAR (scan plane ~0.25 m) returns it;
        // all of it stays clear of the rover lanes, the docking bay and the drone pad. Crops get small colliders too.
        {
            Entity equip = Kit::Group(s, "Equipment", Entity());
            const std::string rod = std::string(Kit::KIT) + "rod.obj";
            auto solid = [&](const char* name, const std::string& mesh, const char* mat, glm::vec3 pos, glm::vec3 size, float yaw = 0.0f, bool collide = true) {
                Entity e = Kit::Part(s, name, equip, mesh, mat, pos);
                e.Get<Transform>().scale = size;
                e.Get<Transform>().rotation = Yaw(yaw);
                if (collide) BoxCollider(s, std::string(name) + " collider", equip, pos, 0.5f * size);
                return e;
            };
            // east end: water barrels, crates, nutrient tank
            solid("Water barrel 1", rod, "CEA/Barrel", { 2.65f, 0.31f, -1.45f }, { 0.42f, 0.62f, 0.42f });
            solid("Water barrel 2", rod, "CEA/Barrel", { 2.65f, 0.31f, -0.95f }, { 0.42f, 0.62f, 0.42f });
            solid("Crate 1", "Cube", "CEA/CrateGreen", { 2.62f, 0.15f, 0.35f }, { 0.46f, 0.30f, 0.40f });
            solid("Crate 2", "Cube", "CEA/CrateGreen", { 2.62f, 0.15f, 0.85f }, { 0.46f, 0.30f, 0.40f });
            solid("Crate 3", "Cube", "CEA/Timber", { 2.60f, 0.45f, 0.38f }, { 0.40f, 0.30f, 0.36f }, 0.25f, false);
            solid("Nutrient tank", rod, "CEA/TankWhite", { 2.65f, 0.50f, 1.52f }, { 0.50f, 1.00f, 0.50f });
            solid("Tank cap", rod, "CEA/Stainless", { 2.65f, 1.03f, 1.52f }, { 0.20f, 0.06f, 0.20f }, 0.0f, false);
            // west end: irrigation controller cabinet beside the bay
            solid("Controller cabinet", "Cube", "CEA/Cabinet", { -2.72f, 0.45f, 0.0f }, { 0.34f, 0.90f, 0.40f });
            solid("Controller lamp", "Cube", "CEA/GrowLamp", { -2.54f, 0.75f, 0.0f }, { 0.02f, 0.04f, 0.04f }, 0.0f, false);
            // wall storage cabinets
            solid("Storage cabinet N", "Cube", "CEA/Cabinet", { -0.6f, 0.45f, -1.92f }, { 1.20f, 0.90f, 0.14f });
            solid("Storage cabinet S", "Cube", "CEA/Cabinet", { 1.2f, 0.45f, 1.92f }, { 1.20f, 0.90f, 0.14f });
            // wall shelving with pots, stacked pot towers and corner posts (all against the walls, clear of the aisles)
            solid("Shelf unit N1", "Cube", "CEA/Cabinet", { 1.55f, 0.60f, -1.80f }, { 0.90f, 1.20f, 0.30f });
            solid("Shelf unit N2", "Cube", "CEA/Cabinet", { -2.10f, 0.60f, -1.80f }, { 0.80f, 1.20f, 0.30f });
            solid("Shelf unit S1", "Cube", "CEA/Cabinet", { -0.35f, 0.60f, 1.80f }, { 0.90f, 1.20f, 0.30f });
            solid("Shelf unit S2", "Cube", "CEA/Cabinet", { -2.10f, 0.60f, 1.80f }, { 0.80f, 1.20f, 0.30f });
            for (int i = 0; i < 4; ++i) {
                solid(("Pot tower N" + std::to_string(i)).c_str(), rod, "CEA/Barrel", { 0.75f + 0.28f * float(i), 0.16f, -1.78f }, { 0.24f, 0.32f + 0.10f * float(i % 2), 0.24f });
                solid(("Pot tower S" + std::to_string(i)).c_str(), rod, "CEA/CrateGreen", { 0.75f + 0.28f * float(i), 0.14f, 1.78f }, { 0.24f, 0.28f, 0.24f });
            }
            solid("Corner post NW", rod, "CEA/PipeBlue", { -2.80f, 0.60f, -1.88f }, { 0.12f, 1.20f, 0.12f });
            solid("Corner post SE", rod, "CEA/PipeBlue", { 2.80f, 0.60f, 1.88f }, { 0.12f, 1.20f, 0.12f });
            solid("Corner post NE", rod, "CEA/PipeBlue", { 2.80f, 0.60f, -1.88f }, { 0.12f, 1.20f, 0.12f });
            solid("Wheeled cart", "Cube", "CEA/Cabinet", { -2.65f, 0.25f, 1.20f }, { 0.40f, 0.50f, 0.55f });
            // irrigation lines along the beds and grow lamps above them (above the scan plane: no colliders)
            for (int b = 0; b < S::BEDS; ++b) {
                Entity pipe = Kit::Part(s, "Irrigation line " + std::to_string(b + 1), equip, rod, "CEA/PipeBlue", { S::BED_CX, 0.05f, S::BED_Z[b] - 0.41f });
                pipe.Get<Transform>().rotation = Kit::FromY({ 1.0f, 0.0f, 0.0f });
                pipe.Get<Transform>().scale = glm::vec3(0.04f, 4.2f, 0.04f);
                Entity lamp = Kit::Part(s, "Grow lamp " + std::to_string(b + 1), equip, "Cube", "CEA/GrowLamp", { S::BED_CX, 1.40f, S::BED_Z[b] }, false);
                lamp.Get<Transform>().scale = glm::vec3(3.8f, 0.025f, 0.07f);
            }
            // crop colliders (one small box per plant)
            for (int b = 0; b < S::BEDS; ++b) for (int row = 0; row < 2; ++row) for (int k = 0; k < S::PLANTS_PER_ROW; ++k) {
                char name[40];
                std::snprintf(name, sizeof(name), "Crop collider %d-%d-%02d", b + 1, row + 1, k + 1);
                BoxCollider(s, name, equip, { S::PLANT_X0 + S::PLANT_DX * float(k), S::SOIL_TOP + 0.10f, S::BED_Z[b] + (row ? 1.0f : -1.0f) * S::PLANT_ROW_DZ }, { 0.09f, 0.10f, 0.09f });
            }
        }

        // vehicles: the same assemblies as the studio builds (final materials)
        DroneAssembly::Build(s, Entity(), DRONE, S::PAD + glm::vec3(0.0f, 0.012f, 0.0f), glm::quat(1, 0, 0, 0));
        RA::Build(s, Entity(), ROVER, S::DOCK, Yaw(-0.5f * PI), Yaw(0.5f * PI));   // root frame -Z = travel; body +X forward

        // drone survey: lawn-mower passes along the beds with straight lead-ins
        const float H = S::SURVEY_HEIGHT;
        m_survey = { { S::PAD.x, H, S::PAD.z }, { -2.45f, H, -1.4f }, { -2.15f, H, -1.4f }, { 2.25f, H, -1.4f }, { 2.55f, H, -1.4f },
                     { 2.55f, H, 0.0f }, { 2.25f, H, 0.0f }, { -2.15f, H, 0.0f }, { -2.45f, H, 0.0f },
                     { -2.45f, H, 1.4f }, { -2.15f, H, 1.4f }, { 2.25f, H, 1.4f }, { 2.55f, H, 1.4f },
                     { 2.55f, H, 1.82f }, { S::PAD.x, H, 1.82f }, { S::PAD.x, H, S::PAD.z } };
        Animation::Spline spline;
        spline.Build(Animation::SplineType::CatmullRom, m_survey, false, 24);
        m_surveyLength = std::max(1.0f, spline.Length());

        Kit::Group(s, NAV, Entity());
        EnsureRuntime();

        // rover stops: aisle A eastbound, first two sampling columns (rows A and B from each stop)
        m_stops.clear();
        for (int c = 0; c < 2; ++c) {
            Stop stop;
            stop.position = glm::vec3(S::SAMPLE_X[c] - S::RV_ARM_BASE.x, 0.0f, S::AISLE_Z[0]);
            for (int r = 0; r < S::GRID_ROWS; ++r) if (S::ROW_AISLE[r] == 0) stop.samples.push_back({ S::SAMPLE_X[c], S::SOIL_TOP, S::SAMPLE_Z[r] });
            m_stops.push_back(stop);
        }
    }

    void FieldScene::EnsureRuntime() {
        if (Entity nav = FindByName(NAV); nav && !nav.Has<NavigationSurface>()) {
            NavigationSurface& surface = nav.Add<NavigationSurface>();
            surface.desc.boundsMin = glm::vec3(-S::GH_HALF_X, -0.3f, -S::GH_HALF_Z);
            surface.desc.boundsMax = glm::vec3(S::GH_HALF_X, 1.0f, S::GH_HALF_Z);
            surface.desc.cellSize = 0.05f;
            surface.desc.agentRadius = 0.27f;
            surface.desc.agentHeight = 0.45f;
            surface.desc.maxStepHeight = 0.05f;
            surface.desc.maxSlopeDegrees = 20.0f;
        }
    }

    // The engine's navigation grid (A*), built here from the scene's static colliders so the mission
    // also runs in the editor's edit mode (the engine builds it lazily only while simulating).
    AI::NavGrid* FieldScene::Grid() {
        Entity nav = FindByName(NAV);
        NavigationSurface* surface = nav ? nav.TryGet<NavigationSurface>() : nullptr;
        if (!surface) return nullptr;
        if (!surface->grid || !surface->grid->Valid()) {
            surface->grid = std::make_shared<AI::NavGrid>();
            if (surface->grid->Build(surface->desc))
                Log::Info() << "Navigation: grid " << surface->grid->Width() << "x" << surface->grid->Depth() << " (" << surface->grid->WalkableCells() << " walkable cells)";
        }
        return surface->grid->Valid() ? surface->grid.get() : nullptr;
    }

    void FieldScene::GoTo(const glm::vec3& goal) {
        m_path.clear();
        m_pathIndex = 1;
        const glm::vec3 from(m_roverPos.x, 0.0f, m_roverPos.z);
        if (AI::NavGrid* grid = Grid()) {
            const AI::PathResult r = grid->FindPath(from, goal);
            if (r.found && r.points.size() >= 2) m_path = r.points;
            else ++m_pathFailures;
        } else ++m_pathFailures;
        if (m_path.empty()) m_path = { from, goal };   // no plan: straight line (counted as a path failure)
        m_path.back() = glm::vec3(goal.x, 0.0f, goal.z);
    }

    // Skid-steer path follower: turn in place towards the next path point when it is off to the side,
    // otherwise drive at up to vmax with gentle steering, braking to stop on the last point.
    bool FieldScene::Drive(float dt) {
        const float vmax = 0.25f, accel = 0.8f, turn = 1.6f;   // real rover limits (m/s, m/s^2, rad/s); dt is mission time
        if (m_pathIndex >= m_path.size()) { m_speed = 0.0f; return true; }
        glm::vec3 to = m_path[m_pathIndex] - glm::vec3(m_roverPos.x, 0.0f, m_roverPos.z);
        to.y = 0.0f;
        float dist = glm::length(to);
        if (dist < 0.004f) { ++m_pathIndex; return m_pathIndex >= m_path.size(); }
        float remaining = dist;
        for (size_t i = m_pathIndex + 1; i < m_path.size(); ++i) remaining += glm::length(m_path[i] - m_path[i - 1]);
        const float want = std::atan2(-to.z, to.x);
        const float err = std::remainder(want - m_roverHeading, 2.0f * PI);
        float dHeading = 0.0f, ds = 0.0f;
        if (std::abs(err) > 0.35f || (m_speed < 0.02f && std::abs(err) > 0.06f)) {   // brake, then turn in place
            m_speed = std::max(0.0f, m_speed - accel * dt);
            if (m_speed <= 0.0f) dHeading = glm::clamp(err, -turn * dt, turn * dt);
        } else {
            dHeading = glm::clamp(err, -0.6f * turn * dt, 0.6f * turn * dt);
            const float brake = std::sqrt(2.0f * accel * remaining);
            m_speed = std::min({ m_speed + accel * dt, vmax, brake });
        }
        if (m_speed > 0.0f) ds = std::min(m_speed * dt, dist);
        m_roverHeading += dHeading;
        if (ds > 0.0f) m_roverPos += glm::normalize(to) * ds;
        m_skid.Advance(ds, dHeading);
        return false;
    }

    // Playback time-scale per phase (mission seconds per video second): the whole mission is kept,
    // the long travel stretches play faster than the short ones.
    float FieldScene::PhaseScale() const {
        float s = 1.0f;
        switch (m_phase) {
            case Phase::Takeoff: case Phase::Land: s = takeoffScale; break;
            case Phase::Survey: s = surveyScale; break;
            case Phase::Handoff: s = handoffScale; break;
            case Phase::Idle: case Phase::Docked: s = 1.0f; break;
            default: s = roverScale; break;   // drives, arm cycles, return, park
        }
        return s * timeScale;
    }

    void FieldScene::Tick(float frameDt) {
        const float dt = frameDt * PhaseScale();   // mission time this frame
        if (m_playing) Step(dt);
        Entity rover = FindByName(ROVER);
        if (rover) {
            rover.LocalTransform().position = m_roverPos;
            rover.LocalTransform().rotation = Yaw(m_roverHeading - 0.5f * PI);   // root frame: the body inside it is +X forward
        }
        // rotors: spin up for take-off, down after landing (visual rate; real props are far faster)
        const bool flying = m_phase == Phase::Takeoff || m_phase == Phase::Survey || m_phase == Phase::Land;
        const float want = flying ? 9.0f : 0.0f;
        m_rotor += (want - m_rotor) * std::min(1.0f, frameDt * 2.5f);
        for (int i = 0; i < 4; ++i) m_rotorAngle[i] += (i % 2 ? 1.0f : -1.0f) * m_rotor * 2.0f * PI * frameDt;
        DroneAssembly::SetRotors(*this, m_rotorAngle, Smooth((m_rotor - 5.0f) / 4.0f));
        // rover: LiDAR spins while it is out; wheels roll with each side's travelled distance
        const bool roving = m_phase >= Phase::Depart && m_phase <= Phase::Return;
        if (roving) if (Entity h = FindByName(RA::LIDAR_HEAD)) {
            Transform& t = h.LocalTransform();
            t.rotation = glm::normalize(t.rotation * glm::angleAxis(frameDt * 2.0f * PI * 1.5f, glm::vec3(0, 1, 0)));
        }
        float roll[4];
        m_skid.Roll(roll);
        RA::SetWheelRoll(*this, roll);
    }

    void FieldScene::Step(float dt) {
        m_phaseTime += dt;
        m_missionTime += dt;
        Entity drone = FindByName(DRONE);
        if (!drone) return;
        const glm::vec3 padTop = S::PAD + glm::vec3(0.0f, 0.012f, 0.0f);
        const float H = S::SURVEY_HEIGHT;
        auto beginSample = [&] {
            m_armFrom = RA::GetArm(*this);
            if (!RA::SolveArm(*this, m_stops[m_stop].samples[m_sample] + glm::vec3(0.0f, 0.05f, 0.0f), m_armTo)) m_armTo = m_armFrom;
            SetPhase(Phase::Deploy);
        };
        glm::vec3 dronePos = drone.LocalTransform().position;
        switch (m_phase) {
            case Phase::Takeoff:
                dronePos = glm::mix(padTop, m_survey.front(), Motion::Smoother(m_phaseTime / 3.0f));
                if (m_phaseTime >= 3.0f) { m_flyVel = glm::vec3(0.0f); SetPhase(Phase::Survey); }
                break;
            case Phase::Survey: {
                Animation::Spline spline;
                spline.Build(Animation::SplineType::CatmullRom, m_survey, false, 24);
                // Smooth flight: speed is acceleration-limited (it starts from rest, where the take-off ended),
                // slows for the lawn-mower corners (lateral acceleration limit) and eases to a stop over the pad.
                {
                    const float remaining = (1.0f - m_surveyU) * m_surveyLength;
                    float target = std::min(0.7f, std::sqrt(2.0f * 0.30f * remaining));
                    const float du = 0.012f;
                    const glm::vec3 p0 = spline.Evaluate(std::max(0.0f, m_surveyU - du)), p1 = spline.Evaluate(m_surveyU), p2 = spline.Evaluate(std::min(1.0f, m_surveyU + du));
                    glm::vec3 t0 = p1 - p0, t1 = p2 - p1;
                    t0.y = t1.y = 0.0f;
                    if (glm::length(t0) > 1e-4f && glm::length(t1) > 1e-4f) {
                        const float ang = std::acos(std::clamp(glm::dot(glm::normalize(t0), glm::normalize(t1)), -1.0f, 1.0f));
                        const float kappa = ang / std::max(0.5f * (glm::length(t0) + glm::length(t1)), 1e-3f);
                        target = std::min(target, std::max(0.22f, std::sqrt(0.35f / std::max(kappa, 1e-3f))));
                    }
                    target = std::max(target, 0.05f);
                    m_surveySpeed += glm::clamp(target - m_surveySpeed, -0.45f * dt, 0.30f * dt);
                    m_surveySpeed = std::max(m_surveySpeed, 0.03f);
                }
                {   // advance by arc length: u moves so the drone covers exactly speed * dt metres along the spline
                    const float du = 0.006f;
                    const float dpdu = glm::length(spline.Evaluate(std::min(1.0f, m_surveyU + du)) - spline.Evaluate(std::max(0.0f, m_surveyU - du))) / (std::min(1.0f, m_surveyU + du) - std::max(0.0f, m_surveyU - du));
                    m_surveyU = std::min(1.0f, m_surveyU + dt * m_surveySpeed / std::max(dpdu, 1e-2f));
                }
                {   // the drone follows the path point like a critically damped spring: bounded acceleration and jerk, corners are rounded
                    const glm::vec3 carrot = spline.Evaluate(m_surveyU);
                    const float w = 3.2f;
                    m_flyVel += (w * w * (carrot - dronePos) - 2.0f * w * m_flyVel) * dt;
                    dronePos += m_flyVel * dt;
                    if (m_surveyU >= 1.0f && glm::length(dronePos - carrot) < 0.02f && glm::length(m_flyVel) < 0.04f) { m_landFrom = dronePos; SetPhase(Phase::Land); }
                }
                break;
            }
            case Phase::Land:
                dronePos = glm::mix(m_landFrom, padTop, Motion::Smoother(m_phaseTime / 3.0f));
                if (m_phaseTime >= 3.0f) SetPhase(Phase::Handoff);
                break;
            case Phase::Handoff:   // rotors wind down, then the rover leaves its bay
                if (m_phaseTime >= 1.5f) { m_stop = 0; m_sample = 0; GoTo(m_stops[0].position); SetPhase(Phase::Depart); }
                break;
            case Phase::Depart:
            case Phase::Drive:
                if (m_phase == Phase::Depart && glm::length(m_roverPos - S::DOCK) > 0.35f) SetPhase(Phase::Drive);
                if (Drive(dt)) { m_sample = 0; beginSample(); }
                break;
            case Phase::Deploy:
                RA::SetArm(*this, RA::Lerp(m_armFrom, m_armTo, Smooth(m_phaseTime / 1.4f)));
                if (m_phaseTime >= 1.4f) SetPhase(Phase::Measure);
                break;
            case Phase::Measure: {   // probes down into the soil 0.6 s, hold 1.2 s, up 0.6 s
                const float t = m_phaseTime;
                const float depth = t < 0.6f ? Smooth(t / 0.6f) : t < 1.8f ? 1.0f : 1.0f - Smooth((t - 1.8f) / 0.6f);
                RA::ArmPose pose;
                if (RA::SolveArm(*this, m_stops[m_stop].samples[m_sample] + glm::vec3(0.0f, 0.05f - (0.05f + S::PROBE_DEPTH) * depth, 0.0f), pose)) RA::SetArm(*this, pose);
                if (t >= 1.8f && t - dt < 1.8f) ++m_samplesTaken;
                if (t >= 2.4f) {
                    if (++m_sample < m_stops[m_stop].samples.size()) beginSample();
                    else { m_armFrom = RA::GetArm(*this); m_armTo = RA::StowPose(); SetPhase(Phase::Stow); }
                }
                break;
            }
            case Phase::Stow:
                RA::SetArm(*this, RA::Lerp(m_armFrom, m_armTo, Smooth(m_phaseTime / 1.2f)));
                if (m_phaseTime >= 1.2f) {
                    if (++m_stop < m_stops.size()) { GoTo(m_stops[m_stop].position); SetPhase(Phase::Drive); }
                    else { GoTo(S::DOCK); SetPhase(Phase::Return); }
                }
                break;
            case Phase::Return:
                if (Drive(dt)) SetPhase(Phase::Park);
                break;
            case Phase::Park: {   // square up in the bay, facing +X as it started
                const float err = std::remainder(0.0f - m_roverHeading, 2.0f * PI);
                const float d = glm::clamp(err, -1.6f * dt, 1.6f * dt);
                m_roverHeading += d;
                m_skid.Advance(0.0f, d);
                if (std::abs(err) < 0.01f) { SetPhase(Phase::Docked); m_playing = false; }
                break;
            }
            default: break;
        }

        // drone attitude: tilt for the path's acceleration (mission time), heading along the travel
        const bool flying = m_phase == Phase::Takeoff || m_phase == Phase::Survey || m_phase == Phase::Land;
        if (flying) {
            if (!m_flightInit) { m_prevPos = dronePos; m_prevVel = glm::vec3(0.0f); m_acc = glm::vec3(0.0f); m_flightInit = true; }
            const glm::vec3 vel = (dronePos - m_prevPos) / std::max(dt, 1e-4f);
            const glm::vec3 acc = (vel - m_prevVel) / std::max(dt, 1e-4f);
            m_acc = glm::mix(m_acc, acc, 0.04f);
            m_prevPos = dronePos;
            m_prevVel = vel;
            const glm::vec3 thrust = m_acc + glm::vec3(0.0f, 9.81f, 0.0f);
            const float maxTilt = glm::radians(14.0f);
            const float c = glm::dot(glm::normalize(thrust), glm::vec3(0, 1, 0));
            glm::quat tilt(1, 0, 0, 0);
            if (c < 0.99999f) tilt = glm::angleAxis(std::min(std::acos(std::clamp(c, -1.0f, 1.0f)), maxTilt), glm::normalize(glm::cross(glm::vec3(0, 1, 0), thrust)));
            float heading = m_lastHeading;
            if (std::hypot(vel.x, vel.z) > 0.15f) {
                const float want = std::atan2(-vel.z, vel.x);
                heading = m_lastHeading + std::remainder(want - m_lastHeading, 2.0f * PI) * std::min(1.0f, dt * 1.4f);
            }
            m_lastHeading = heading;
            drone.LocalTransform().position = dronePos;
            drone.LocalTransform().rotation = tilt * Yaw(heading);
        } else if (m_phase == Phase::Handoff) {
            drone.LocalTransform().rotation = glm::slerp(drone.LocalTransform().rotation, Yaw(m_lastHeading), std::min(1.0f, dt * 4.0f));
        }
    }

    void FieldScene::Update(GameContext&, float) {
        EnsureRuntime();
        if (!m_cameraNearSet) if (Entity camera = FindByName("MainCamera")) if (Camera* cam = camera.TryGet<Camera>()) {
            cam->nearPlane = 0.02f;
            cam->farPlane = 120.0f;
            m_cameraNearSet = true;
        }
    }

    void RegisterFieldScene(SceneManager& scenes) {
        scenes.Register("Field", [] { return std::make_unique<FieldScene>(); });
    }
}
