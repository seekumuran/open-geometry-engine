#include "BuildSequence.h"
#include "CeaKit.h"
#include "CeaMaterials.h"
#include "DroneAssembly.h"
#include "RoverAssembly.h"

#include "Ogen/Core/Log.h"
#include "Ogen/Scene/Components.h"

#include <glm/mat3x3.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <map>
#include <set>

using namespace Ogen;

namespace Cea::Build {
    namespace {
        constexpr float PI = Kit::PI;
        float Smoother(float t) { t = std::clamp(t, 0.0f, 1.0f); return t * t * t * (t * (t * 6.0f - 15.0f) + 10.0f); }
        float SmoothStep(float t) { t = std::clamp(t, 0.0f, 1.0f); return t * t * (3.0f - 2.0f * t); }
        glm::vec3 N(glm::vec3 v) { return glm::normalize(v); }

        bool IsUnder(Entity e, Entity ancestor) { return e == ancestor || e.IsDescendantOf(ancestor); }
        int CountNamed(Entity root, const std::string& name) {
            int n = root.GetName() == name ? 1 : 0;
            for (Entity c : root.GetChildren()) n += CountNamed(c, name);
            return n;
        }
        Entity FindUnder(Entity root, const std::string& name) {
            if (root.GetName() == name) return root;
            for (Entity c : root.GetChildren()) if (Entity f = FindUnder(c, name)) return f;
            return Entity();
        }
        bool MotionOnly(const Entity& e) { return e.GetName().rfind("Rotor disc ", 0) == 0; }   // shown in flight only

        // ---- step helpers
        Step Place(std::vector<std::string> names, glm::vec3 dir, float distance, int frames = 30) {
            Step s;
            s.kind = Step::Place;
            s.names = std::move(names);
            s.dir = N(dir);
            s.distance = distance;
            s.frames = frames;
            s.label = s.names.front();
            return s;
        }
        Step Twist(Step s, glm::vec3 axis, float radians) { s.twistAxis = N(axis); s.twist = radians; return s; }
        Step Cam(Step s, glm::vec3 target, float distance, float yaw, float pitch) { s.hasCam = true; s.cam = { target, distance, yaw, pitch }; return s; }
        Step Wires(std::vector<std::string> runs, int framesPerRun) {
            Step s;
            s.kind = Step::Wire;
            s.names = std::move(runs);
            s.frames = framesPerRun;
            s.after = 10;
            s.label = "wiring: " + s.names.front() + (s.names.size() > 1 ? " .. " + s.names.back() : "");
            return s;
        }
        Step Ghosting(Step::Kind kind, std::vector<std::string> names, int frames, float opacity = 0.22f) {
            Step s;
            s.kind = kind;
            s.names = std::move(names);
            s.frames = frames;
            s.opacity = opacity;
            s.after = 0;
            s.label = std::string(kind == Step::Ghost ? "ghost " : "unghost ") + s.names.front();
            return s;
        }
        Step Pause(int frames) { Step s; s.kind = Step::Pause; s.frames = frames; s.after = 0; s.label = "hold"; return s; }
        Step Sink(const std::string& stand, float depth, int frames) {
            Step s;
            s.kind = Step::Sink;
            s.names = { stand };
            s.dir = glm::vec3(0.0f, -1.0f, 0.0f);
            s.distance = depth;
            s.frames = frames;
            s.after = 10;
            s.label = "build stand lowered";
            return s;
        }
    }

    // ====================================================================== rover
    // Assembly frame: +X forward, +Y up, +Z right. Camera yaw 0 looks from +Z, pi/2 from the front.
    std::vector<Step> RoverSteps() {
        namespace RA = RoverAssembly;
        const glm::vec3 up(0, 1, 0), L(0, 0, -1), R(0, 0, 1), F(1, 0, 0);
        const glm::vec3 armIn = N({ 0.55f, 1.0f, -0.45f });   // arm parts arrive from the upper right of the arm camera
        const glm::vec3 c0(0.0f, 0.10f, 0.0f);
        std::vector<Step> s;
        // chassis on the build stand
        s.push_back(Cam(Place({ "Chassis tub" }, up, 0.26f, 40), c0, 1.40f, 0.95f, -0.42f));
        s.push_back(Place({ "Bumpers" }, up, 0.16f));
        // drive motors along their axles
        s.push_back(Cam(Place({ RA::MOTORS[0] }, L, 0.20f), c0, 1.30f, 2.05f, -0.42f));
        s.push_back(Place({ RA::MOTORS[2] }, L, 0.20f));
        s.push_back(Cam(Place({ RA::MOTORS[1] }, R, 0.20f), c0, 1.30f, 1.05f, -0.48f));
        s.push_back(Place({ RA::MOTORS[3] }, R, 0.20f));
        s.push_back(Place({ "Deck standoffs" }, up, 0.20f));
        // electronics into the tub (camera high, looking in)
        s.push_back(Cam(Place({ "Battery pack" }, up, 0.22f), { 0.0f, 0.06f, 0.0f }, 1.00f, 0.80f, -0.82f));
        s.push_back(Place({ "Motor driver A" }, up, 0.20f));
        s.push_back(Place({ "Motor driver B" }, up, 0.20f));
        s.push_back(Place({ "ESP32-S3 controller" }, up, 0.20f));
        s.push_back(Place({ "Breadboard" }, up, 0.20f));
        // wiring draws itself in: power, then logic
        s.push_back(Cam(Wires({ "1 Power A +", "1 Power A -", "1 Power B +", "1 Power B -",
                                "2 Signal A 1", "2 Signal B 1", "2 Signal A 2", "2 Signal B 2",
                                "2 Signal A 3", "2 Signal B 3", "2 Signal A 4", "2 Signal B 4" }, 16), { 0.0f, 0.07f, 0.0f }, 0.86f, 0.45f, -0.95f));
        // pull back, then the lid lands as a ghost so the wiring stays readable, and turns solid
        s.push_back(Cam(Pause(40), { 0.0f, 0.12f, 0.0f }, 1.30f, 0.75f, -0.60f));
        { Step d = Place({ "Equipment deck", "Deck holes" }, up, 0.24f, 36); d.ghostLanding = true; d.opacity = 0.22f; s.push_back(d); }
        s.push_back(Pause(36));
        s.push_back(Ghosting(Step::Unghost, { "Equipment deck", "Deck holes" }, 40));
        s.push_back(Twist(Place({ "Deck fasteners" }, up, 0.08f), up, PI));
        s.push_back(Cam(Place({ "Side service panel" }, R, 0.16f), c0, 1.25f, 0.30f, -0.30f));
        s.push_back(Cam(Place({ "Front panel" }, F, 0.18f), c0, 1.30f, 1.20f, -0.30f));
        // bodywork
        s.push_back(Place({ "Fender brackets R" }, R, 0.14f));
        s.push_back(Place({ "Fender R" }, N({ 0.0f, 1.0f, 0.5f }), 0.20f));
        s.push_back(Cam(Place({ "Fender brackets L" }, L, 0.14f), c0, 1.35f, 2.20f, -0.34f));
        s.push_back(Place({ "Fender L" }, N({ 0.0f, 1.0f, -0.5f }), 0.20f));
        // wheels thread onto the motor shafts
        s.push_back(Twist(Place({ RA::WHEELS[0] }, L, 0.22f, 34), R, 0.5f * PI));
        s.push_back(Twist(Place({ RA::WHEELS[2] }, L, 0.22f, 34), R, 0.5f * PI));
        s.push_back(Cam(Twist(Place({ RA::WHEELS[1] }, R, 0.22f, 34), R, -0.5f * PI), c0, 1.35f, 0.55f, -0.30f));
        s.push_back(Twist(Place({ RA::WHEELS[3] }, R, 0.22f, 34), R, -0.5f * PI));
        s.push_back(Sink("Build stand", 0.036f, 40));
        // deck equipment: arm platform, servo driver, LiDAR
        s.push_back(Cam(Place({ "Arm mounting platform" }, up, 0.20f), { 0.0f, 0.20f, 0.0f }, 1.25f, 0.85f, -0.46f));
        s.push_back(Place({ "PCA9685 servo driver" }, up, 0.20f));
        s.push_back(Place({ "LiDAR mast" }, up, 0.20f));
        s.push_back(Place({ "LiDAR base" }, up, 0.14f));
        s.push_back(Twist(Place({ RA::LIDAR_HEAD }, up, 0.12f), up, 0.66f * PI));
        s.push_back(Wires({ "3 LiDAR USB cable" }, 24));
        // the arm, joint by joint, in its stowed pose
        s.push_back(Cam(Place({ "Base servo mount" }, up, 0.20f), { -0.06f, 0.36f, 0.0f }, 1.45f, 0.80f, -0.26f));
        s.push_back(Place({ "Base servo" }, up, 0.20f));
        s.push_back(Wires({ "3 Arm actuator bus" }, 28));
        s.push_back(Twist(Place({ "Base turntable" }, up, 0.12f), up, 0.5f * PI));
        s.push_back(Place({ "Shoulder cradle" }, armIn, 0.20f));
        s.push_back(Place({ "Shoulder actuator" }, armIn, 0.20f));
        s.push_back(Place({ "Shoulder horn" }, R, 0.12f));
        s.push_back(Place({ "Upper link", "Upper arm cable wrap" }, armIn, 0.24f, 34));
        s.push_back(Place({ "Elbow actuator" }, armIn, 0.20f));
        s.push_back(Place({ "Elbow horn" }, R, 0.12f));
        s.push_back(Cam(Place({ "Forearm link", "Forearm tube", "Forearm cable wrap" }, armIn, 0.24f, 34), { -0.04f, 0.40f, 0.0f }, 1.50f, 0.62f, -0.24f));
        s.push_back(Place({ "Wrist actuator" }, armIn, 0.20f));
        s.push_back(Place({ "Wrist horn" }, R, 0.12f));
        s.push_back(Place({ "Wrist bracket" }, armIn, 0.20f));
        s.push_back(Place({ "End effector" }, armIn, 0.22f, 34));
        s.push_back(Place({ RA::SENSORS }, armIn, 0.22f, 34));
        return s;
    }

    // ====================================================================== drone
    std::vector<Step> DroneSteps() {
        namespace DA = DroneAssembly;
        const glm::vec3 up(0, 1, 0), back(-1, 0, 0);
        auto radial = [](int i) { const float a = PI * 0.25f + PI * 0.5f * float(i); return glm::vec3(std::cos(a), 0.0f, -std::sin(a)); };
        auto n = [](const char* base, int i) { return std::string(base) + std::to_string(i + 1); };
        const glm::vec3 c0(0.0f, 0.10f, 0.0f);
        const int order[4] = { 0, 3, 2, 1 };   // front-left, front-right, rear-right, rear-left: one turn around the frame
        std::vector<Step> s;
        s.push_back(Cam(Place({ "Power distribution board", "PDB pads" }, up, 0.22f, 40), c0, 1.25f, 0.95f, -0.46f));
        for (int k = 0; k < 4; ++k) {
            Step st = Place({ n("Arm beam ", order[k]) }, radial(order[k]), 0.22f);
            if (k == 0) st = Cam(st, c0, 1.05f, 1.10f, -0.52f);
            if (k == 2) st = Cam(st, c0, 1.05f, -0.40f, -0.52f);
            s.push_back(st);
        }
        s.push_back(Cam(Place({ "Top plate" }, up, 0.20f), c0, 1.05f, 0.30f, -0.55f));
        s.push_back(Twist(Place({ "Frame screws" }, up, 0.06f), up, PI));
        for (int k = 0; k < 4; ++k) {
            Step st = Place({ n("Landing leg ", order[k]) }, radial(order[k]), 0.16f);
            if (k == 0) st = Cam(st, { 0.0f, 0.07f, 0.0f }, 1.10f, 0.60f, -0.22f);
            s.push_back(st);
        }
        s.push_back(Sink("Build stand", 0.101f, 40));
        for (int k = 0; k < 4; ++k) {
            Step st = Place({ n("Motor mount ", order[k]) }, up, 0.12f, 24);
            if (k == 0) st = Cam(st, { 0.0f, 0.10f, 0.0f }, 1.05f, 1.00f, -0.50f);
            s.push_back(st);
        }
        for (int k = 0; k < 4; ++k) s.push_back(Place({ n("Motor ", order[k]) }, up, 0.15f));
        for (int k = 0; k < 4; ++k) {
            Step st = Place({ n("ESC ", order[k]) }, radial(order[k]), 0.14f, 24);
            if (k == 0) st = Cam(st, { 0.0f, 0.08f, 0.0f }, 0.95f, 2.20f, -0.20f);
            s.push_back(st);
        }
        for (int k = 0; k < 4; ++k) s.push_back(Place({ n("Cable tie ", order[k]) }, radial(order[k]), 0.10f, 22));
        s.push_back(Cam(Place({ "Mounting plate" }, up, 0.16f), { 0.0f, 0.14f, 0.0f }, 0.72f, 0.85f, -0.62f));
        s.push_back(Place({ "Blue foam dampers" }, up, 0.10f));
        s.push_back(Place({ "Pixhawk 2.4.8" }, up, 0.18f, 34));
        s.push_back(Place({ "Buzzer" }, up, 0.12f, 24));
        s.push_back(Place({ "I2C splitter" }, up, 0.12f, 24));
        s.push_back(Cam(Place({ "GPS mast" }, up, 0.20f), { 0.0f, 0.16f, 0.0f }, 0.95f, 0.10f, -0.40f));
        s.push_back(Place({ "GPS puck" }, up, 0.12f));
        s.push_back(Cam(Place({ "Battery tray" }, back, 0.18f), { 0.0f, 0.08f, 0.0f }, 1.00f, -1.05f, -0.20f));
        s.push_back(Place({ "LiPo pack" }, back, 0.26f, 36));
        s.push_back(Place({ "Battery straps" }, back, 0.10f));
        std::vector<std::string> runs = { "Battery lead +", "Battery lead -" };
        for (int k = 0; k < 4; ++k) {
            const std::string i = std::to_string(order[k] + 1);
            for (const char* r : { "ESC power + ", "ESC power - " }) runs.push_back(r + i);
            for (int p = 1; p <= 3; ++p) runs.push_back("Motor phase " + i + "-" + std::to_string(p));
        }
        runs.push_back("GPS cable");
        s.push_back(Cam(Wires(runs, 10), { 0.0f, 0.10f, 0.0f }, 0.95f, 0.70f, -0.70f));
        for (int k = 0; k < 4; ++k) {
            Step st = Twist(Place({ n("Propeller ", order[k]) }, up, 0.15f), up, PI);
            if (k == 0) st = Cam(st, { 0.0f, 0.12f, 0.0f }, 1.20f, 0.95f, -0.42f);
            s.push_back(st);
        }
        (void)DA::FRAME;
        return s;
    }

    std::vector<Step> Paced(std::vector<Step> steps, float pace) {
        for (Step& s : steps) {
            const int minimum = s.kind == Step::Pause ? 4 : 8;
            s.frames = std::max(minimum, int(std::lround(float(s.frames) * pace)));
            s.after = std::max(0, int(std::lround(float(s.after) * pace)));
        }
        return steps;
    }

    int ScheduleFrames(const std::vector<Step>& steps) {
        int f = 0;
        for (const Step& s : steps) f += (s.kind == Step::Wire ? s.frames * int(s.names.size()) : s.frames) + s.after;
        return f;
    }

    // ====================================================================== runtime
    bool Builder::Prepare(Scene& scene, Entity root, Entity stand, std::vector<Step> steps, int startFrame, std::string& error) {
        m_scene = &scene;
        m_stand = stand;
        m_focus = Entity();
        m_rootRot = root.WorldRotation();
        m_steps = std::move(steps);
        m_start.clear();
        m_nodes.clear();
        m_live.clear();
        m_meshes.clear();
        m_movers.clear();
        m_pieces.clear();
        m_checks = Checks{};

        int f = startFrame;
        for (const Step& s : m_steps) {
            m_start.push_back(f);
            f += (s.kind == Step::Wire ? s.frames * int(s.names.size()) : s.frames) + s.after;
        }
        m_end = f;
        m_announced.assign(m_steps.size(), 0);

        // ---- blueprint: every entity of the assembly, parents before children
        std::map<uint32_t, int> nodeOf;
        std::function<void(Entity, int)> record = [&](Entity e, int parent) {
            Node n;
            n.name = e.GetName();
            n.parent = parent;
            const Transform& t = e.LocalTransform();
            n.position = t.position;
            n.rotation = t.rotation;
            n.scale = t.scale;
            if (const MeshRenderer* r = e.TryGet<MeshRenderer>()) { n.hasMesh = true; n.mesh = r->mesh; n.material = r->material; n.castShadows = r->castShadows; }
            const int index = int(m_nodes.size());
            m_nodes.push_back(n);
            nodeOf[e.Id()] = index;
            for (Entity c : e.GetChildren()) record(c, index);
        };
        record(root, -1);
        m_live.assign(m_nodes.size(), Entity());
        m_meshOfNode.assign(m_nodes.size(), -1);

        std::map<int, int> stepOf;   // node -> Place / Wire step
        std::vector<std::vector<int>> stepNodes(m_steps.size());
        for (size_t i = 0; i < m_steps.size(); ++i) {
            const Step& s = m_steps[i];
            if (s.kind == Step::Pause) continue;
            if ((s.kind == Step::Place || s.kind == Step::Sink) && (s.distance <= 0.0f || s.distance > MAX_APPROACH)) {
                error = "step '" + s.label + "': approach " + std::to_string(s.distance) + " m outside (0, 0.30]";
                return false;
            }
            if (s.kind == Step::Place || s.kind == Step::Sink) m_checks.maxApproach = std::max(m_checks.maxApproach, s.distance);
            for (size_t k = 0; k < s.names.size(); ++k) {
                const std::string& name = s.names[k];
                if (s.kind == Step::Sink) {
                    if (!stand || stand.GetName() != name) { error = "sink step needs the build stand '" + name + "'"; return false; }
                    const Transform& t = stand.LocalTransform();
                    Mover m;
                    m.fixed = stand;
                    m.step = int(i);
                    m.homePos = t.position;
                    m.homeRot = t.rotation;
                    m.homeScale = t.scale;
                    m_movers.push_back(m);
                    continue;
                }
                if (CountNamed(root, name) != 1) { error = "step '" + s.label + "': '" + name + "' must name exactly one entity of the assembly"; return false; }
                const Entity e = FindUnder(root, name);
                const int node = nodeOf[e.Id()];
                stepNodes[i].push_back(node);
                if (s.kind == Step::Place || s.kind == Step::Wire) {
                    if (stepOf.count(node)) { error = "'" + name + "' is placed by two steps"; return false; }
                    stepOf[node] = int(i);
                }
                if (s.kind == Step::Place) {
                    Mover m;
                    m.node = node;
                    m.step = int(i);
                    m.homePos = m_nodes[size_t(node)].position;
                    m.homeRot = m_nodes[size_t(node)].rotation;
                    m.homeScale = m_nodes[size_t(node)].scale;
                    m_movers.push_back(m);
                }
                if (s.kind == Step::Wire) {   // pieces in path order with their arc-length span
                    std::vector<Entity> pieces = Kit::SortedChildren(e);
                    std::vector<float> len;
                    float total = 0.0f;
                    for (Entity p : pieces) {
                        const Transform& t = p.LocalTransform();
                        const bool straight = p.GetName().find("Wire") != std::string::npos;
                        len.push_back(straight ? t.scale.y : 0.5f * PI * Kit::BEND_RATIO * t.scale.x);
                        total += len.back();
                    }
                    float s0 = 0.0f;
                    for (size_t q = 0; q < pieces.size(); ++q) {
                        const Transform& t = pieces[q].LocalTransform();
                        Piece pc;
                        pc.node = nodeOf[pieces[q].Id()];
                        pc.step = int(i);
                        pc.run = int(k);
                        pc.s0 = s0 / total;
                        s0 += len[q];
                        pc.s1 = s0 / total;
                        pc.straight = pieces[q].GetName().find("Wire") != std::string::npos;
                        pc.homePos = t.position;
                        pc.homeScale = t.scale;
                        pc.homeRot = t.rotation;
                        m_pieces.push_back(pc);
                    }
                    ++m_checks.wires;
                }
            }
        }
        // a part must not be placed before an ancestor that is still on its way in
        for (const Mover& m : m_movers) {
            if (m.node < 0) continue;
            for (int a = m_nodes[size_t(m.node)].parent; a >= 0; a = m_nodes[size_t(a)].parent) {
                auto it = stepOf.find(a);
                if (it != stepOf.end() && it->second > m.step) { error = "'" + m_nodes[size_t(m.node)].name + "' is placed before its parent '" + m_nodes[size_t(a)].name + "'"; return false; }
            }
        }
        // every mesh is spawned by exactly one step: its nearest placed ancestor-or-self
        auto isUnderNode = [&](int n, int ancestor) { for (int a = n; a >= 0; a = m_nodes[size_t(a)].parent) if (a == ancestor) return true; return false; };
        for (size_t n = 0; n < m_nodes.size(); ++n) {
            if (!m_nodes[n].hasMesh) continue;
            Mesh m;
            m.node = int(n);
            m.finalMaterial = m_nodes[n].material;
            int owner = -1;
            for (int a = int(n); a >= 0; a = m_nodes[size_t(a)].parent) {
                auto it = stepOf.find(a);
                if (it != stepOf.end()) { owner = it->second; break; }
            }
            if (owner < 0) { error = "'" + m_nodes[n].name + "' (under '" + m_nodes[size_t(m_nodes[n].parent)].name + "') is not placed by any step"; return false; }
            m.spawnStep = owner;
            m.owner = m_nodes[n].name.rfind("Rotor disc ", 0) == 0 ? -2 : owner;   // flight visual: spawned hidden
            m.wirePiece = m.owner >= 0 && m_steps[size_t(owner)].kind == Step::Wire;
            m.base = (m.wirePiece || m.owner == -2) ? m.finalMaterial : Materials::CLAY;   // wires keep their colours (the x-ray beat); flight visuals keep theirs
            for (size_t i = 0; i < m_steps.size(); ++i) {
                const Step& s = m_steps[i];
                const bool ghostStep = s.kind == Step::Ghost || s.kind == Step::Unghost || (s.kind == Step::Place && s.ghostLanding);
                if (!ghostStep) continue;
                for (int sn : stepNodes[i]) if (isUnderNode(int(n), sn)) { m.ghostSteps.push_back(int(i)); break; }
            }
            m_meshOfNode[n] = int(m_meshes.size());
            m_meshes.push_back(m);
        }
        m_checks.meshes = int(m_meshes.size());
        m_checks.steps = int(m_steps.size());

        // the vehicle does not exist yet: remove the built assembly, keep the blueprint
        scene.DestroyImmediate(root);
        if (stand) Kit::SetVisible(stand, true);
        return true;
    }

    Entity Builder::Spawn(int node) {
        if (Entity e = m_live[size_t(node)]) return e;
        const Node& n = m_nodes[size_t(node)];
        Entity parent = n.parent >= 0 ? Spawn(n.parent) : Entity();
        Entity e = m_scene->CreateEntity(n.name);
        if (parent) e.SetParent(parent, false);
        Transform& t = e.LocalTransform();
        t.position = n.position;
        t.rotation = n.rotation;
        t.scale = n.scale;
        if (n.hasMesh) {
            MeshRenderer r{ n.mesh, n.material };
            r.castShadows = n.castShadows;
            const int mi = m_meshOfNode[size_t(node)];
            if (mi >= 0) {
                r.material = m_meshes[size_t(mi)].base;
                r.visible = m_meshes[size_t(mi)].owner != -2 && !m_meshes[size_t(mi)].wirePiece;
            }
            e.Add<MeshRenderer>(r);
        }
        m_live[size_t(node)] = e;
        return e;
    }

    int Builder::SpawnedMeshes() const {
        int n = 0;
        for (const Mesh& m : m_meshes) if (Live(m.node)) ++n;
        return n;
    }

    void Builder::ApplyMaterial(Mesh& m) {
        Entity e = Live(m.node);
        if (!e) return;
        MeshRenderer& r = e.Get<MeshRenderer>();
        if (m.pulse > 0.0f) r.material = Materials::PULSE;
        else if (m.ghost < 0.999f) r.material = Materials::Ghost(m.base, m.ghost);
        else r.material = m.base;
    }

    void Builder::Apply(int f) {
        // ---- spawn: a step creates its entities (and any parent group not there yet) on its first frame
        for (size_t i = 0; i < m_steps.size(); ++i) {
            if (m_announced[i] || f < m_start[i]) continue;
            m_announced[i] = 1;
            const Step& s = m_steps[i];
            for (const Mesh& m : m_meshes) if (m.spawnStep == int(i) && !m.wirePiece) Spawn(m.node);
            for (const Mover& m : m_movers) if (m.step == int(i) && m.node >= 0) Spawn(m.node);
            if (s.kind == Step::Place) {
                for (const Mover& m : m_movers) if (m.step == int(i) && m.node >= 0) { m_focus = Live(m.node); break; }
            } else if (s.kind == Step::Wire) {
                for (const Piece& p : m_pieces) if (p.step == int(i)) { m_focus = Spawn(m_nodes[size_t(p.node)].parent); break; }
            }
            if (s.kind != Step::Pause) ::Ogen::Log::Info() << "[director] step " << (i + 1) << "/" << m_steps.size() << "  " << s.label;
        }
        // ---- movers
        int movers = 0;
        for (size_t i = 0; i < m_steps.size(); ++i) {
            const Step& s = m_steps[i];
            if ((s.kind == Step::Place || s.kind == Step::Sink) && f >= m_start[i] && f < m_start[i] + s.frames) ++movers;
        }
        m_checks.maxMovers = std::max(m_checks.maxMovers, movers);
        for (Mover& m : m_movers) {
            const Step& s = m_steps[size_t(m.step)];
            if (f < m_start[size_t(m.step)]) continue;
            const float u = std::clamp(float(f - m_start[size_t(m.step)]) / float(std::max(1, s.frames)), 0.0f, 1.0f);
            const float e = Smoother(u);
            if (s.kind == Step::Sink) {
                if (m.removed || !m.fixed) continue;
                m.fixed.LocalTransform().position = m.homePos + glm::vec3(0.0f, -s.distance * e, 0.0f);
                if (u >= 1.0f) { m.fixed.Destroy(); m.removed = true; m_stand = Entity(); }   // the stand leaves the scene
                continue;
            }
            Entity ent = Live(m.node);
            if (!ent) continue;
            Transform& t = ent.LocalTransform();
            Entity parent = ent.GetParent();
            const glm::mat3 toLocal = parent ? glm::inverse(glm::mat3(parent.WorldMatrix())) : glm::mat3(1.0f);
            const glm::vec3 dirLocal = toLocal * (m_rootRot * s.dir);
            t.position = m.homePos + dirLocal * (s.distance * (1.0f - e));
            if (s.twist != 0.0f) {
                const glm::vec3 axisLocal = glm::normalize(toLocal * (m_rootRot * s.twistAxis));
                t.rotation = glm::angleAxis(s.twist * (1.0f - e), axisLocal) * m.homeRot;
            } else t.rotation = m.homeRot;
            if (u >= 1.0f) { t.position = m.homePos; t.rotation = m.homeRot; }
        }
        // ---- wire pieces: spawned and drawn along the run
        for (Piece& p : m_pieces) {
            const Step& s = m_steps[size_t(p.step)];
            const int runStart = m_start[size_t(p.step)] + p.run * s.frames;
            const float g = SmoothStep(float(f - runStart) / float(std::max(1, s.frames)));
            const float local = p.s1 > p.s0 ? std::clamp((g - p.s0) / (p.s1 - p.s0), 0.0f, 1.0f) : (g >= p.s1 ? 1.0f : 0.0f);
            if (local <= 0.0f) continue;
            Entity e = Spawn(p.node);
            e.Get<MeshRenderer>().visible = true;
            Transform& t = e.LocalTransform();
            if (p.straight) {
                const glm::vec3 d = p.homeRot * glm::vec3(0, 1, 0);
                const float len = p.homeScale.y;
                const glm::vec3 a = p.homePos - d * (0.5f * len);
                t.position = a + d * (0.5f * len * local);
                t.scale = glm::vec3(p.homeScale.x, std::max(1e-5f, len * local), p.homeScale.z);
            }
            if (local >= 1.0f) { t.position = p.homePos; t.scale = p.homeScale; }
        }
        // ---- dock pulse and ghosts of the placed parts
        float pulse = 0.0f;
        for (Mesh& m : m_meshes) {
            if (!Live(m.node) || m.owner < 0 || m.wirePiece) continue;
            const Step& own = m_steps[size_t(m.owner)];
            const int start = m_start[size_t(m.owner)];
            m.pulse = 0.0f;
            const int since = f - (start + own.frames);
            if (!own.ghostLanding && since >= 0 && since < 12) m.pulse = 1.0f - float(since) / 12.0f;
            pulse = std::max(pulse, m.pulse);
            m.ghost = 1.0f;
            for (int i : m.ghostSteps) {
                if (m_start[size_t(i)] > f) break;
                const Step& s = m_steps[size_t(i)];
                const float u = Smoother(float(f - m_start[size_t(i)]) / float(std::max(1, s.frames)));
                if (s.kind == Step::Place) m.ghost = s.opacity;
                else if (s.kind == Step::Ghost) m.ghost = glm::mix(1.0f, s.opacity, u);
                else m.ghost = glm::mix(m.ghost, 1.0f, u);
            }
            ApplyMaterial(m);
        }
        Materials::SetPulse(pulse);
        if (f == 0 && m_checks.visibleAtStart < 0) m_checks.visibleAtStart = SpawnedMeshes();
    }

    void Builder::MaterialPass(float u) {
        float x0 = 1e9f, x1 = -1e9f;
        for (const Mesh& m : m_meshes) if (Entity e = Live(m.node)) { const float x = e.WorldPosition().x; x0 = std::min(x0, x); x1 = std::max(x1, x); }
        for (Mesh& m : m_meshes) {
            Entity e = Live(m.node);
            if (!e || m.owner < 0 || m.wirePiece) continue;
            const float k = x1 > x0 ? (x1 - e.WorldPosition().x) / (x1 - x0) : 0.0f;   // front first
            m.pulse = 0.0f;
            m.ghost = 1.0f;
            m.base = u >= 0.15f + 0.7f * k ? m.finalMaterial : Materials::CLAY;
            ApplyMaterial(m);
        }
        Materials::SetPulse(0.0f);
    }

    void Builder::SetGhost(const std::vector<std::string>& names, float opacity) {
        for (Mesh& m : m_meshes) {
            Entity e = Live(m.node);
            if (!e || m.owner < 0) continue;
            for (const std::string& name : names) if (Entity a = m_scene->FindByName(name); a && IsUnder(e, a)) m.ghost = opacity;
            ApplyMaterial(m);
        }
    }

    void Builder::Verify(Checks& c) const {
        c = m_checks;
        for (const Mover& m : m_movers) {
            if (m.node < 0) continue;
            Entity e = Live(m.node);
            if (!e) continue;
            const Transform& t = e.LocalTransform();
            c.worstPosition = std::max(c.worstPosition, glm::length(t.position - m.homePos));
            c.worstRotation = std::max(c.worstRotation, 2.0f * std::acos(std::clamp(std::abs(glm::dot(t.rotation, m.homeRot)), 0.0f, 1.0f)));
        }
        for (const Piece& p : m_pieces) {
            Entity e = Live(p.node);
            if (!e) continue;
            const Transform& t = e.LocalTransform();
            c.worstPosition = std::max(c.worstPosition, std::max(glm::length(t.position - p.homePos), glm::length(t.scale - p.homeScale)));
        }
        c.unplaced = 0;
        for (const Mesh& m : m_meshes) {
            if (m.owner < 0) continue;
            Entity e = Live(m.node);
            if (!e || !e.Get<MeshRenderer>().visible) ++c.unplaced;
        }
    }

    std::vector<std::pair<int, CamKey>> Builder::CameraKeys() const {
        std::vector<std::pair<int, CamKey>> keys;
        for (size_t i = 0; i < m_steps.size(); ++i) if (m_steps[i].hasCam) keys.push_back({ m_start[i], m_steps[i].cam });
        return keys;
    }

    std::vector<std::string> Builder::Log() const {
        std::vector<std::string> out;
        for (size_t i = 0; i < m_steps.size(); ++i) {
            char line[256];
            std::snprintf(line, sizeof(line), "%6d  step %2zu  %s", m_start[i], i + 1, m_steps[i].label.c_str());
            out.push_back(line);
        }
        return out;
    }
}
