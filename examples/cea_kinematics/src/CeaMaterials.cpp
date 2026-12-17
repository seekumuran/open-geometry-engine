#include "CeaMaterials.h"
#include "CeaKit.h"

#include "Ogen/Render/Renderer.h"

using namespace Ogen;

namespace Cea::Materials {
    namespace {
        const std::string GHOST = "CEA/Ghost/";
        void M(const char* n, glm::vec3 c, float r, float m = 0.0f, glm::vec3 e = glm::vec3(0.0f), float o = 1.0f) { Kit::Material(n, c, r, m, e, o); }
    }

    void RegisterAll() {
        // ---- studio
        M(CLAY, { 0.20f, 0.20f, 0.205f }, 0.52f, 0.05f);
        M(STAND, { 0.030f, 0.030f, 0.032f }, 0.40f, 0.6f);
        M(FLOOR, { 0.0060f, 0.0060f, 0.0064f }, 0.96f, 0.0f);
        SetPulse(0.0f);

        // ---- shared hardware
        M("CEA/Aluminium", { 0.86f, 0.87f, 0.88f }, 0.34f, 1.0f);
        M("CEA/Anodised", { 0.035f, 0.037f, 0.042f }, 0.42f, 0.6f);
        M("CEA/Stainless", { 0.66f, 0.67f, 0.68f }, 0.26f, 1.0f);
        M("CEA/MotorBlack", { 0.04f, 0.04f, 0.045f }, 0.30f, 0.8f);
        M("CEA/PCBDark", { 0.05f, 0.10f, 0.08f }, 0.40f);
        M("CEA/DarkPlastic", { 0.045f, 0.047f, 0.052f }, 0.55f);
        M("CEA/Wire/Red", { 0.62f, 0.04f, 0.03f }, 0.45f);
        M("CEA/Wire/Black", { 0.025f, 0.025f, 0.028f }, 0.45f);
        M("CEA/Wire/Yellow", { 0.80f, 0.62f, 0.05f }, 0.45f);
        M("CEA/Wire/Green", { 0.05f, 0.45f, 0.12f }, 0.45f);
        M("CEA/Wire/Blue", { 0.05f, 0.18f, 0.70f }, 0.45f);
        M("CEA/Wire/White", { 0.82f, 0.82f, 0.80f }, 0.45f);
        M("CEA/Cable", { 0.06f, 0.062f, 0.068f }, 0.60f);
        M("CEA/Strap", { 0.02f, 0.02f, 0.025f }, 0.90f);

        // ---- rover (photos 1-5, 13-21)
        M("CEA/Rubber", { 0.025f, 0.025f, 0.027f }, 0.92f);
        M("CEA/RoverYellow", { 0.85f, 0.62f, 0.05f }, 0.45f);
        M("CEA/RimBlue", { 0.05f, 0.26f, 0.85f }, 0.18f, 0.95f);
        M("CEA/ServoBlue", { 0.03f, 0.36f, 0.72f }, 0.40f);
        M("CEA/HornOrange", { 0.85f, 0.38f, 0.06f }, 0.35f, 0.7f);
        M("CEA/Battery", { 0.05f, 0.05f, 0.055f }, 0.50f);
        M("CEA/BoardGreen", { 0.02f, 0.26f, 0.09f }, 0.38f);
        M("CEA/DriverBlue", { 0.06f, 0.07f, 0.34f }, 0.38f);
        M("CEA/PCABlue", { 0.04f, 0.16f, 0.62f }, 0.38f);
        M("CEA/CapOrange", { 0.80f, 0.36f, 0.04f }, 0.40f);
        M("CEA/Amber", { 0.88f, 0.52f, 0.05f }, 0.30f);
        M("CEA/TerminalGreen", { 0.06f, 0.55f, 0.20f }, 0.45f);
        M("CEA/Breadboard", { 0.88f, 0.88f, 0.86f }, 0.55f);
        M("CEA/Hole", { 0.004f, 0.004f, 0.005f }, 0.9f);
        M("CEA/ICBlack", { 0.018f, 0.018f, 0.020f }, 0.35f);
        M("CEA/Tin", { 0.80f, 0.80f, 0.82f }, 0.30f, 1.0f);
        M("CEA/LidarBody", { 0.03f, 0.032f, 0.036f }, 0.35f, 0.2f);
        M("CEA/LidarWindow", { 0.02f, 0.02f, 0.03f }, 0.05f, 0.0f, { 0.04f, 0.0f, 0.0f });
        M("CEA/PHGlass", { 0.85f, 0.92f, 0.95f }, 0.05f, 0.0f, glm::vec3(0.0f), 0.45f);

        // ---- drone (photos 6-12)
        M("CEA/Carbon", { 0.035f, 0.036f, 0.040f }, 0.35f, 0.3f);
        M("CEA/FrameBlack", { 0.030f, 0.031f, 0.034f }, 0.60f);
        M("CEA/MotorRed", { 0.70f, 0.06f, 0.05f }, 0.35f, 0.6f);
        M("CEA/Copper", { 0.93f, 0.56f, 0.40f }, 0.30f, 1.0f);
        M("CEA/Prop", { 0.05f, 0.05f, 0.055f }, 0.40f);
        M("CEA/PropDisc", { 0.03f, 0.03f, 0.032f }, 0.95f, 0.0f, glm::vec3(0.0f), 0.0f);   // opacity driven by the rotor speed
        M("CEA/ESC", { 0.85f, 0.65f, 0.05f }, 0.45f);
        M("CEA/FCCase", { 0.05f, 0.05f, 0.055f }, 0.50f);
        M("CEA/GPS", { 0.06f, 0.06f, 0.065f }, 0.40f);
        M("CEA/LipoBlue", { 0.10f, 0.25f, 0.65f }, 0.50f);
        M("CEA/CableTie", { 0.86f, 0.86f, 0.83f }, 0.60f);
        M("CEA/FoamCyan", { 0.10f, 0.62f, 0.78f }, 0.65f);
        M("CEA/BuzzerBlack", { 0.02f, 0.02f, 0.022f }, 0.45f);
        M("CEA/SplitterPCB", { 0.015f, 0.015f, 0.018f }, 0.40f);

        // ---- greenhouse (field mission)
        M("CEA/Concrete", { 0.30f, 0.30f, 0.295f }, 0.85f);
        M("CEA/Glass", { 0.80f, 0.90f, 0.92f }, 0.05f, 0.0f, glm::vec3(0.0f), 0.06f);
        M("CEA/Timber", { 0.40f, 0.26f, 0.15f }, 0.75f);
        M("CEA/Soil", { 0.095f, 0.062f, 0.040f }, 0.95f);
        M("CEA/LeafA", { 0.16f, 0.42f, 0.10f }, 0.55f);
        M("CEA/LeafB", { 0.24f, 0.50f, 0.13f }, 0.55f);
        // greenhouse equipment (barrels, crates, tank, cabinets, irrigation, grow lamps)
        M("CEA/Barrel", { 0.05f, 0.22f, 0.55f }, 0.50f);
        M("CEA/CrateGreen", { 0.10f, 0.32f, 0.16f }, 0.70f);
        M("CEA/TankWhite", { 0.82f, 0.83f, 0.80f }, 0.45f);
        M("CEA/Cabinet", { 0.12f, 0.14f, 0.16f }, 0.55f, 0.3f);
        M("CEA/PipeBlue", { 0.05f, 0.30f, 0.62f }, 0.40f);
        M("CEA/GrowLamp", { 0.90f, 0.85f, 0.95f }, 0.30f, 0.0f, { 0.8f, 0.6f, 0.85f });
        M("CEA/PadMat", { 0.10f, 0.11f, 0.12f }, 0.8f);
    }

    void RegisterDevGrid() {
        Render::MaterialDesc grid;
        grid.baseColor = glm::vec3(0.11f, 0.12f, 0.14f);
        grid.roughness = 0.95f;
        grid.pattern = Render::Pattern::Grid;
        grid.patternColor = glm::vec3(0.24f, 0.27f, 0.33f);
        grid.patternScale = 1.0f;
        grid.lineWidth = 0.03f;
        Render::RegisterMaterial(DEV_GRID, grid);
    }

    void SetPulse(float strength) {
        const Render::MaterialDesc* clay = Render::FindMaterial(CLAY);
        Render::MaterialDesc d = clay ? *clay : Render::MaterialDesc{};
        d.emissive = ACCENT * (0.16f * strength);
        d.baseColor = glm::mix(d.baseColor, ACCENT * 0.30f, 0.10f * strength);
        Render::RegisterMaterial(PULSE, d);
    }

    std::string Ghost(const std::string& material, float opacity) {
        const std::string name = GHOST + material;
        const Render::MaterialDesc* src = Render::FindMaterial(material);
        Render::MaterialDesc d = src ? *src : Render::MaterialDesc{};
        d.opacity = opacity;
        Render::RegisterMaterial(name, d);
        return name;
    }
    bool IsGhost(const std::string& material) { return material.rfind(GHOST, 0) == 0; }
    std::string Unghost(const std::string& ghostName) { return IsGhost(ghostName) ? ghostName.substr(GHOST.size()) : ghostName; }
}
