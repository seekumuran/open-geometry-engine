#pragma once
// CEA Kinematics: building blocks for assemblies made of ordinary scene entities (ported from the
// Old-McDonald project kit, editor panels removed): plain PBR materials, groups / mesh parts, and
// wire runs from the wiring kit (assets/meshes/kit: unit straight rod + 90 degree bend).
#include "Ogen/Scene/Scene.h"

#include <glm/gtc/quaternion.hpp>
#include <glm/vec3.hpp>

#include <string>
#include <vector>

namespace Cea::Kit {
    inline constexpr float PI = 3.14159265358979f;
    inline constexpr const char* KIT = "meshes/kit/";
    inline constexpr const char* MESH = "meshes/cea/";
    inline constexpr float BEND_RATIO = 1.5f;   // centreline bend radius = BEND_RATIO x OD

    // Plain PBR material (Render::RegisterMaterial).
    void Material(const std::string& name, glm::vec3 base, float roughness, float metallic = 0.0f, glm::vec3 emissive = glm::vec3(0.0f),
                  float opacity = 1.0f);

    Ogen::Entity Group(Ogen::Scene& scene, const std::string& name, Ogen::Entity parent, const glm::vec3& position = glm::vec3(0.0f));
    // Entity with a MeshRenderer (`mesh` is a full mesh name, e.g. "meshes/cea/rover_tyre.obj" or "Cube").
    Ogen::Entity Part(Ogen::Scene& scene, const std::string& name, Ogen::Entity parent, const std::string& mesh, const std::string& material,
                      const glm::vec3& position = glm::vec3(0.0f), bool castShadows = true);
    glm::quat FromY(const glm::vec3& dir);   // rotation taking +Y onto dir

    // A wire through axis-aligned corner points: numbered straight pieces ("01 Wire") and 90 degree
    // bends ("02 Bend") in path order, grouped under one entity placed at the first point.
    struct RunStyle { float od = 0.002f; std::string material; };
    Ogen::Entity BuildRun(Ogen::Scene& scene, Ogen::Entity parent, const std::string& name, const std::vector<glm::vec3>& pts, const RunStyle& style);

    void SetVisible(Ogen::Entity e, bool visible);   // every MeshRenderer at or below e
    int CountVisible(Ogen::Entity e);
    std::vector<Ogen::Entity> SortedChildren(Ogen::Entity e);   // by name
    std::vector<Ogen::Entity> MeshParts(Ogen::Entity e);         // e and its descendants that carry a MeshRenderer
}
