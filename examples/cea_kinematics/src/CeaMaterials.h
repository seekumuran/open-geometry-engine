#pragma once
// CEA Kinematics materials.
//   CEA/...        final photo colours of the rover, the drone and the greenhouse (ported from the
//                  Old-McDonald project, cea-kinematics photos)
//   CEA/Clay       neutral build clay: every part wears it until the material pass
//   CEA/Pulse      dock pulse: the part that has just landed glows accent green for a moment
//   CEA/Ghost/<m>  x-ray copy of material <m> with a variable opacity
#include <glm/vec3.hpp>

#include <string>

namespace Cea::Materials {
    inline constexpr const char* CLAY = "CEA/Clay";
    inline constexpr const char* PULSE = "CEA/Pulse";
    inline constexpr const char* STAND = "CEA/Stand";
    inline constexpr const char* FLOOR = "CEA/Floor";
    inline constexpr const char* DEV_GRID = "Editor/Grid";   // the editor's empty-scene ground material

    void RegisterDevGrid();                  // same values as apps/editor/src/EditorScene.cpp
    inline const glm::vec3 ACCENT{ 0.0222f, 1.0f, 0.246f };   // #39FF88 (linear)

    void RegisterAll();                      // every material the clips use
    void SetPulse(float strength);           // 0 .. 1: emissive accent on top of the clay
    // Registers (or updates) "CEA/Ghost/<material>" = <material> with `opacity` and returns its name.
    std::string Ghost(const std::string& material, float opacity);
    bool IsGhost(const std::string& material);
    std::string Unghost(const std::string& ghostName);   // "CEA/Ghost/<m>" -> "<m>"
}
