#pragma once
// CEA Kinematics studio: the OGEN dev viewport (the editor's empty-scene grid ground, the engine's
// default sky), key + fill + rim lights, a build stand, and one vehicle assembly (rover or drone)
// built at the origin. The director hides every vehicle part before the first frame and reveals the
// build step by step (BuildSequence.h); nothing here draws text, lines or panels.
#include "Ogen/Render/Renderer.h"
#include "Ogen/Scene/Scene.h"

namespace Ogen { class SceneManager; }

namespace Cea {
    class StudioScene : public Ogen::Scene {
    public:
        enum class Vehicle { Rover, Drone };
        static constexpr const char* ROVER_ROOT = "CEA Soil Rover";
        static constexpr const char* DRONE_ROOT = "CEA Mapping Drone";
        static constexpr const char* STAND = "Build stand";
        static constexpr const char* TRAY = "Soil tray";

        explicit StudioScene(Vehicle v) : Scene(v == Vehicle::Rover ? "RoverStudio" : "DroneStudio"), m_vehicle(v) {}
        void OnEnter(Ogen::GameContext& ctx) override;
        void OnExit(Ogen::GameContext& ctx) override;
        void Update(Ogen::GameContext& ctx, float dt) override;
        bool RunsWhilePaused() const override { return true; }

        Vehicle GetVehicle() const { return m_vehicle; }
        Ogen::Entity Root() { return FindByName(m_vehicle == Vehicle::Rover ? ROVER_ROOT : DRONE_ROOT); }

    private:
        void ApplyEnvironment();
        Vehicle m_vehicle;
        bool m_cameraNearSet = false;
        Ogen::Render::RenderSettings m_saved;
    };

    void RegisterStudioScenes(Ogen::SceneManager& scenes);
}
