#include "StudioScene.h"
#include "CadInk.h"
#include "CeaKit.h"
#include "CeaMaterials.h"
#include "CeaSpec.h"
#include "DroneAssembly.h"
#include "RoverAssembly.h"

#include "Ogen/Framework/GameContext.h"
#include "Ogen/Framework/SceneManager.h"
#include "Ogen/Scene/Components.h"

#include <glm/gtc/quaternion.hpp>

#include <memory>

using namespace Ogen;
namespace S = Cea::Spec;

namespace Cea {
    namespace {
        constexpr float FOV = 0.62f;
    }

    void StudioScene::OnEnter(GameContext& ctx) {
        m_saved = Render::Settings();
        CameraSettings& cam = ctx.camera.Settings();
        cam.verticalFovRadians = FOV;
        cam.orbitMinDistance = 0.05f;
        cam.minPitch = -1.5f;
        cam.maxPitch = 1.5f;
        ctx.overlayVisible = false;
        ctx.crosshairVisible = false;
        ctx.physicsDebugDraw = false;
        Materials::RegisterAll();
        ApplyEnvironment();

        Scene& s = *this;
        Entity studio = Kit::Group(s, "Studio", Entity());
        Materials::RegisterDevGrid();
        Entity ground = Kit::Group(s, "Ground", studio);   // the editor's empty-scene ground: 40 m plane, 2 m grid cells
        ground.Get<Transform>().scale = glm::vec3(40.0f, 1.0f, 40.0f);
        MeshRenderer plane{ "Plane", Materials::DEV_GRID };
        plane.uvScale = glm::vec2(0.5f);
        plane.castShadows = false;
        ground.Add<MeshRenderer>(plane);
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
        light("Key light", { 2.5f, 4.0f, 3.0f }, { 1.0f, 0.97f, 0.93f }, 2.6f, true);
        light("Fill light", { -3.0f, 2.0f, 2.5f }, { 0.78f, 0.84f, 1.0f }, 0.45f, false);
        light("Rim light", { -2.5f, 2.5f, -3.5f }, { 0.90f, 0.94f, 1.0f }, 1.1f, false);

        // build stand: the assembly rests on it until its own wheels / legs carry it, then it sinks into the floor
        if (m_vehicle == Vehicle::Rover) {
            const float h = S::RV_CHASSIS_Y - S::RV_CHASSIS_HALF.y;   // tub underside
            Entity stand = Kit::Group(s, STAND, studio);
            Kit::Part(s, "Stand block", stand, "Cube", Materials::STAND, { 0.0f, 0.5f * h, 0.0f }).Get<Transform>().scale = glm::vec3(0.30f, h, 0.20f);
            RoverAssembly::Build(s, Entity(), ROVER_ROOT, glm::vec3(0.0f), glm::quat(1, 0, 0, 0), glm::quat(1, 0, 0, 0));
            RoverAssembly::SetArm(s, RoverAssembly::StowPose());
            // soil sample tray for the arm demonstration, out of shot while the rover is built
            Entity tray = Kit::Group(s, TRAY, studio, { 2.02f, 0.0f, 0.30f });
            Kit::Part(s, "Tray box", tray, "Cube", "CEA/Timber", { 0.0f, 0.024f, 0.0f }).Get<Transform>().scale = glm::vec3(0.17f, 0.048f, 0.17f);
            Kit::Part(s, "Tray soil", tray, "Cube", "CEA/Soil", { 0.0f, 0.049f, 0.0f }).Get<Transform>().scale = glm::vec3(0.15f, 0.004f, 0.15f);
        } else {
            const float h = S::DR_GEAR;   // bottom plate underside
            Entity stand = Kit::Group(s, STAND, studio);
            Kit::Part(s, "Stand post", stand, "Cube", Materials::STAND, { 0.0f, 0.5f * h, 0.0f }).Get<Transform>().scale = glm::vec3(0.06f, h, 0.06f);
            DroneAssembly::Build(s, Entity(), DRONE_ROOT, glm::vec3(0.0f), glm::quat(1, 0, 0, 0));
        }
        SetCadInk(true, 0.35f, 1.0f);
        m_cameraNearSet = false;
        ctx.camera.SetOrbit({ 0.0f, 0.1f, 0.0f }, 1.7f, 0.95f, -0.40f);
    }

    void StudioScene::OnExit(GameContext& ctx) {
        SetCadInk(false);
        Render::Settings() = m_saved;
        ctx.overlayVisible = true;
        ctx.crosshairVisible = true;
    }

    void StudioScene::ApplyEnvironment() {   // the engine's default dev viewport: its sky, ambient, rim and fog
        Render::RenderSettings& r = Render::Settings();
        const Render::RenderSettings dev{};
        r.skyColorZenith = dev.skyColorZenith;
        r.skyColorHorizon = dev.skyColorHorizon;
        r.groundColor = dev.groundColor;
        r.clearColor = dev.clearColor;
        r.ambientUp = dev.ambientUp;
        r.ambientDown = dev.ambientDown;
        r.ambientIntensity = dev.ambientIntensity;
        r.rimColor = dev.rimColor;
        r.rimIntensity = dev.rimIntensity;
        r.rimPower = dev.rimPower;
        r.fog = dev.fog;
        r.exposure = 1.0f;
        r.bloom.threshold = 1.6f;
        r.bloom.intensity = 0.03f;
        r.ssao.radius = 0.05f;
        r.ssao.bias = 0.004f;
        r.shadowsEnabled = true;
        r.shadowDistance = 6.0f;
        r.wireframe = false;
    }

    void StudioScene::Update(GameContext&, float) {
        if (m_cameraNearSet) return;
        if (Entity camera = FindByName("MainCamera")) if (Camera* cam = camera.TryGet<Camera>()) {
            cam->nearPlane = 0.01f;
            cam->farPlane = 80.0f;
            cam->projection = Projection::Perspective;
            m_cameraNearSet = true;
        }
    }

    void RegisterStudioScenes(SceneManager& scenes) {
        scenes.Register("RoverStudio", [] { return std::make_unique<StudioScene>(StudioScene::Vehicle::Rover); });
        scenes.Register("DroneStudio", [] { return std::make_unique<StudioScene>(StudioScene::Vehicle::Drone); });
    }
}
