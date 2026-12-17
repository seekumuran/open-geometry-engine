#pragma once
// CAD edge ink: the engine's cad_edges post pass (assets/shaders/cad_edges.frag.glsl) darkens the
// edges between parts and at depth steps, so the clay build reads like a CAD model.
#include "Ogen/Render/Renderer.h"

namespace Cea {
    inline void SetCadInk(bool enabled, float strength = 0.35f, float width = 1.0f) {
        if (!enabled) { Ogen::Render::RemovePostPass("cad_ink"); return; }
        Ogen::Render::PostPass pass;
        pass.name = "cad_ink";
        pass.shader = "shaders/cad_edges.frag.glsl";
        pass.order = 100;
        pass.params[0] = glm::vec4(strength, width, 0.035f, 0.0f);
        pass.params[1] = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
        Ogen::Render::SetPostPass(pass);
    }
}
