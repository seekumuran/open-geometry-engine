#pragma once
// CEA field mission in a greenhouse (ported from the Old-McDonald mission scene, decluttered):
// greenhouse, three raised beds with crops, the drone on its pad mat and the rover in its bay.
// Nothing is drawn on top of the scene: no debug lines, no route or survey-path markers, no
// sampling-grid discs, stakes, flags or crop rings, no floor markings.
//
//   drone   take-off, lawn-mower survey over the beds, landing (scripted spline; the attitude is the
//           tilt the path's acceleration needs, so it banks into the turns)
//   rover   engine A* route (NavGrid::FindPath) on the navigation grid built from the scene's static
//           colliders, followed by a skid-steer path follower (turn in place, drive, brake); wheel roll
//           from each side's travelled distance;
//           LiDAR head spinning; at each stop the arm pose comes from inverse kinematics (probe
//           down into the soil, hold, up, stow); then back to its bay.
#include "Motion.h"
#include "RoverAssembly.h"

#include "Ogen/Render/Renderer.h"
#include "Ogen/Scene/Scene.h"

#include <glm/vec3.hpp>

#include <vector>

namespace Ogen { class SceneManager; namespace AI { class NavGrid; } }

namespace Cea {
    class FieldScene : public Ogen::Scene {
    public:
        static constexpr const char* DRONE = "Mapping drone";
        static constexpr const char* ROVER = "Soil rover";

        FieldScene() : Scene("Field") {}
        void OnEnter(Ogen::GameContext& ctx) override;
        void OnExit(Ogen::GameContext& ctx) override;
        void Update(Ogen::GameContext& ctx, float dt) override;
        bool RunsWhilePaused() const override { return true; }

        enum class Phase { Idle, Takeoff, Survey, Land, Handoff, Depart, Drive, Deploy, Measure, Stow, Return, Park, Docked };
        // Advances the mission by one frame (the director's clock; works in the editor's edit mode,
        // nothing here needs the simulation to be playing).
        void Tick(float frameDt);
        void Play() { if (m_phase == Phase::Idle) SetPhase(Phase::Takeoff); m_playing = true; }
        Phase GetPhase() const { return m_phase; }
        bool Done() const { return m_phase == Phase::Docked; }
        int SamplesTaken() const { return m_samplesTaken; }
        int PathFailures() const { return m_pathFailures; }
        // playback time-scales (mission seconds per video second), see PhaseScale()
        float takeoffScale = 1.5f, surveyScale = 3.2f, handoffScale = 1.5f, roverScale = 1.8f, timeScale = 1.0f;
        float PhaseScale() const;
        // Read-only state for the telemetry track export (Director --track). MissionTime() is the
        // accumulated mission clock (seconds of simulated time, i.e. frame time times PhaseScale()).
        double MissionTime() const { return m_missionTime; }
        float RoverSpeed() const { return m_speed; }
        float RoverHeading() const { return m_roverHeading; }
        float WheelLeftDistance() const { return m_skid.left; }
        float WheelRightDistance() const { return m_skid.right; }

    private:
        struct Stop { glm::vec3 position; std::vector<glm::vec3> samples; };
        void Build();
        void ApplyEnvironment();
        void EnsureRuntime();
        Ogen::AI::NavGrid* Grid();
        void GoTo(const glm::vec3& goal);   // A* plan from the rover to goal
        bool Drive(float dt);               // follow the plan; true on arrival
        void Step(float dt);
        void SetPhase(Phase p) { m_phase = p; m_phaseTime = 0.0f; }

        Phase m_phase = Phase::Idle;
        bool m_playing = false, m_cameraNearSet = false;
        float m_phaseTime = 0.0f, m_surveyU = 0.0f, m_surveyLength = 1.0f, m_surveySpeed = 0.0f;
        std::vector<glm::vec3> m_survey;
        std::vector<Stop> m_stops;
        size_t m_stop = 0, m_sample = 0;
        RoverAssembly::ArmPose m_armFrom{}, m_armTo{};
        int m_samplesTaken = 0, m_pathFailures = 0;
        double m_missionTime = 0.0;
        float m_lastTravelled = 0.0f, m_lastHeading = 0.0f, m_rotor = 0.0f;
        float m_rotorAngle[4] = { 0, 0, 0, 0 };
        glm::vec3 m_roverPos{ 0.0f };
        float m_roverHeading = 0.0f, m_speed = 0.0f;   // body heading: forward = (cos, 0, -sin)
        std::vector<glm::vec3> m_path;
        size_t m_pathIndex = 0;
        Motion::SkidSteer m_skid;
        glm::vec3 m_prevPos{ 0.0f }, m_prevVel{ 0.0f }, m_acc{ 0.0f }, m_flyVel{ 0.0f }, m_landFrom{ 0.0f };
        bool m_flightInit = false;
        Ogen::Render::RenderSettings m_saved;
    };

    void RegisterFieldScene(Ogen::SceneManager& scenes);
}
