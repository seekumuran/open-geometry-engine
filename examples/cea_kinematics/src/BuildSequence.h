#pragma once
// CEA Kinematics: the piece-by-piece build as data, and the runtime that plays it frame by frame.
//
// Rules the runtime enforces (Builder::Prepare refuses a sequence that breaks them, the checks
// report what actually happened):
//   - no part of the assembly exists before its step: the assembly is recorded as a blueprint and
//     destroyed, every step spawns its own entities, frame 0 shows an empty studio;
//   - one mover at a time: steps run strictly one after another;
//   - a part (or a pre-joined sub-assembly) enters from a staging pose at most 0.30 m along its own
//     mating direction, eases in and lands exactly on the pose the assembly builder gave it;
//   - no physics, no scatter, no exploded view;
//   - wires draw themselves in, connector to connector, one run after another;
//   - the only "inspector" accents are a short accent-green dock pulse on the part that just landed and
//     the ghost (x-ray) steps.
#include "Ogen/Scene/Scene.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include <string>
#include <vector>

namespace Cea::Build {
    inline constexpr float MAX_APPROACH = 0.30f;   // m

    struct CamKey {
        glm::vec3 target{ 0.0f };
        float distance = 1.5f, yaw = 0.8f, pitch = -0.4f;
    };

    struct Step {
        enum Kind { Place, Wire, Ghost, Unghost, Sink, Pause };
        Kind kind = Place;
        std::vector<std::string> names;          // Place: entities that move together; Wire: run groups; Ghost / Unghost: entities
        glm::vec3 dir{ 0.0f, 1.0f, 0.0f };      // approach direction in the assembly frame (home -> staging)
        float distance = 0.20f;                  // approach length (<= MAX_APPROACH)
        glm::vec3 twistAxis{ 0.0f, 1.0f, 0.0f }; // assembly frame
        float twist = 0.0f;                      // radians removed during the approach (screw in / thread on)
        int frames = 30;                         // move (Place / Sink / Ghost / Unghost / Pause), or per run (Wire)
        int after = 6;                           // gap after the step
        bool ghostLanding = false;               // Place: arrives as a ghost (opacity below), cleared by a later Unghost
        float opacity = 0.22f;                   // Ghost / ghostLanding target opacity
        bool hasCam = false;
        CamKey cam;                              // camera key that starts with this step
        std::string label;                       // log only (never drawn)
    };

    std::vector<Step> RoverSteps();
    std::vector<Step> DroneSteps();
    // Pace: every step's move, gap and wire-run length scaled by `pace` (minimum 8 frames per move), so a
    // build fits a time budget while staying one part at a time. ScheduleFrames = frames the build takes.
    std::vector<Step> Paced(std::vector<Step> steps, float pace);
    int ScheduleFrames(const std::vector<Step>& steps);

    struct Checks {
        int visibleAtStart = -1;      // vehicle meshes that exist on the first frame (must be 0)
        int maxMovers = 0;            // most parts moving on one frame (must be <= 1)
        float maxApproach = 0.0f;     // longest approach (m)
        float worstPosition = 0.0f;   // final pose error over every placed part and wire piece (m)
        float worstRotation = 0.0f;   // rad
        int unplaced = 0;             // meshes left hidden at the end (must be 0)
        int meshes = 0, steps = 0, wires = 0;
        bool Passed() const { return visibleAtStart == 0 && maxMovers <= 1 && maxApproach <= MAX_APPROACH + 1e-6f && worstPosition <= 1e-4f && worstRotation <= 1e-3f && unplaced == 0; }
    };

    class Builder {
    public:
        // `root` is the fully built assembly (its frame is the assembly frame). Prepare records it as a
        // blueprint (names, hierarchy, local poses, meshes, materials) and DESTROYS it: nothing of the
        // vehicle exists on the first frame. Each step then spawns its own entities (parents on demand),
        // so the scene hierarchy grows part by part. `stand` (optional) is the build stand a Sink step
        // lowers into the floor and removes. Steps start at `startFrame`.
        bool Prepare(Ogen::Scene& scene, Ogen::Entity root, Ogen::Entity stand, std::vector<Step> steps, int startFrame, std::string& error);
        void Apply(int frame);                 // spawns, poses, visibility and materials for this frame
        void MaterialPass(float u);            // 0 .. 1: clay -> final materials, front to back
        void SetGhost(const std::vector<std::string>& names, float opacity);   // live x-ray (motion phase)
        void Verify(Checks& c) const;          // final poses (call after the last step)
        int EndFrame() const { return m_end; }
        const Checks& Running() const { return m_checks; }
        std::vector<std::pair<int, CamKey>> CameraKeys() const;
        std::vector<std::string> Log() const;  // "frame  step  label" lines
        Ogen::Entity Focus() const { return m_focus; }   // the entity of the step in progress (selected in the editor)
        int SpawnedMeshes() const;

    private:
        struct Node {                          // blueprint of one assembly entity
            std::string name;
            int parent = -1;
            glm::vec3 position{ 0.0f }, scale{ 1.0f };
            glm::quat rotation{ 1, 0, 0, 0 };
            bool hasMesh = false;
            std::string mesh, material;
            bool castShadows = true;
        };
        struct Mesh {
            int node = -1;
            int owner = -1;                    // step that spawns it (-2: motion-only visual, spawned hidden with its parent step)
            int spawnStep = -1;
            std::string finalMaterial, base;   // base = clay until the material pass
            float ghost = 1.0f, pulse = 0.0f;
            bool wirePiece = false;
            std::vector<int> ghostSteps;       // ghost / unghost / ghost-landing steps that cover it
        };
        struct Mover {                         // what a Place / Sink step moves
            int node = -1;                     // blueprint node (Place) ...
            Ogen::Entity fixed;                // ... or the build stand (Sink)
            int step = -1;
            bool removed = false;
            glm::vec3 homePos{ 0.0f }, homeScale{ 1.0f };
            glm::quat homeRot{ 1, 0, 0, 0 };
        };
        struct Piece {                         // one straight / bend of a wire run, in path order
            int node = -1;
            int step = -1, run = 0;
            float s0 = 0.0f, s1 = 0.0f;        // arc-length span along its run (normalised 0..1)
            bool straight = false;
            glm::vec3 homePos{ 0.0f }, homeScale{ 1.0f };
            glm::quat homeRot{ 1, 0, 0, 0 };
        };
        Ogen::Entity Spawn(int node);
        Ogen::Entity Live(int node) const { return node >= 0 ? m_live[size_t(node)] : Ogen::Entity(); }
        void ApplyMaterial(Mesh& m);

        Ogen::Scene* m_scene = nullptr;
        Ogen::Entity m_stand, m_focus;
        glm::quat m_rootRot{ 1, 0, 0, 0 };
        std::vector<Step> m_steps;
        std::vector<int> m_start;             // first frame of each step
        std::vector<char> m_announced;
        std::vector<Node> m_nodes;
        std::vector<Ogen::Entity> m_live;     // spawned entity per node
        std::vector<int> m_meshOfNode;        // node -> index in m_meshes (-1)
        std::vector<Mesh> m_meshes;
        std::vector<Mover> m_movers;
        std::vector<Piece> m_pieces;
        int m_end = 0;
        Checks m_checks;
    };
}
