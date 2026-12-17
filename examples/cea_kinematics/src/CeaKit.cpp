#include "CeaKit.h"

#include "Ogen/Core/Log.h"
#include "Ogen/Render/Renderer.h"
#include "Ogen/Scene/Components.h"

#include <glm/mat3x3.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace Ogen;

namespace Cea::Kit {
    void Material(const std::string& name, glm::vec3 base, float roughness, float metallic, glm::vec3 emissive, float opacity) {
        Render::MaterialDesc d;
        d.baseColor = base;
        d.roughness = roughness;
        d.metallic = metallic;
        d.emissive = emissive;
        d.opacity = opacity;
        Render::RegisterMaterial(name, d);
    }

    Entity Group(Scene& scene, const std::string& name, Entity parent, const glm::vec3& position) {
        Entity e = scene.CreateEntity(name);
        if (parent) e.SetParent(parent, false);
        e.Get<Transform>().position = position;
        return e;
    }

    Entity Part(Scene& scene, const std::string& name, Entity parent, const std::string& mesh, const std::string& material, const glm::vec3& position, bool castShadows) {
        Entity e = Group(scene, name, parent, position);
        MeshRenderer r{ mesh, material };
        r.castShadows = castShadows;
        e.Add<MeshRenderer>(r);
        return e;
    }

    glm::quat FromY(const glm::vec3& dir) {
        const glm::vec3 d = glm::normalize(dir);
        const float c = glm::dot(glm::vec3(0, 1, 0), d);
        if (c > 0.9999f) return glm::quat(1, 0, 0, 0);
        if (c < -0.9999f) return glm::angleAxis(PI, glm::vec3(1, 0, 0));
        return glm::angleAxis(std::acos(c), glm::normalize(glm::cross(glm::vec3(0, 1, 0), d)));
    }

    Entity BuildRun(Scene& scene, Entity parent, const std::string& name, const std::vector<glm::vec3>& pts, const RunStyle& style) {
        Entity group = Group(scene, name, parent, pts.front());
        const glm::vec3 origin = pts.front();
        const float R = BEND_RATIO * style.od;
        const std::string kit = KIT;
        int number = 1;
        auto label = [&](const char* kind) {
            char text[32];
            std::snprintf(text, sizeof(text), "%02d %s", number++, kind);
            return std::string(text);
        };
        for (size_t i = 0; i + 1 < pts.size(); ++i) {
            const glm::vec3 d = glm::normalize(pts[i + 1] - pts[i]);
            const glm::vec3 a = pts[i] + (i > 0 ? d * R : glm::vec3(0.0f));
            const glm::vec3 b = pts[i + 1] - (i + 2 < pts.size() ? d * R : glm::vec3(0.0f));
            const float length = glm::dot(b - a, d);
            if (length < -1e-5f) Log::Warning() << scene.Name() << ": run '" << name << "' segment " << i << " is shorter than its bends";
            if (length > 1e-5f) {
                Entity piece = Part(scene, label("Wire"), group, kit + "rod.obj", style.material, (a + b) * 0.5f - origin, true);
                Transform& t = piece.Get<Transform>();
                t.rotation = FromY(d);
                t.scale = glm::vec3(style.od, length, style.od);
            }
            if (i + 2 < pts.size()) {   // bend at pts[i + 1]: in along d, out along the next direction
                const glm::vec3 e = glm::normalize(pts[i + 2] - pts[i + 1]);
                if (std::abs(glm::dot(d, e)) > 1e-3f) Log::Warning() << scene.Name() << ": run '" << name << "' corner " << i + 1 << " is not 90 degrees";
                Entity bend = Part(scene, label("Bend"), group, kit + "tube_bend.obj", style.material, pts[i + 1] - origin, true);
                Transform& t = bend.Get<Transform>();
                t.rotation = glm::quat_cast(glm::mat3(d, e, glm::cross(d, e)));
                t.scale = glm::vec3(style.od);
            }
        }
        return group;
    }

    void SetVisible(Entity e, bool visible) {
        if (MeshRenderer* r = e.TryGet<MeshRenderer>()) r->visible = visible;
        for (Entity c : e.GetChildren()) SetVisible(c, visible);
    }
    int CountVisible(Entity e) {
        int visible = 0;
        if (const MeshRenderer* r = e.TryGet<MeshRenderer>(); r && r->visible) ++visible;
        for (Entity c : e.GetChildren()) visible += CountVisible(c);
        return visible;
    }
    std::vector<Entity> SortedChildren(Entity e) {
        std::vector<Entity> children = e.GetChildren();
        std::sort(children.begin(), children.end(), [](const Entity& a, const Entity& b) { return a.GetName() < b.GetName(); });
        return children;
    }
    std::vector<Entity> MeshParts(Entity e) {
        std::vector<Entity> out;
        if (e.Has<MeshRenderer>()) out.push_back(e);
        for (Entity c : e.GetChildren()) for (Entity m : MeshParts(c)) out.push_back(m);
        return out;
    }
}
