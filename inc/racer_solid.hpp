#pragma once
// M16: solid, lit low-poly machines (prototype: the excavator).
//
// Triangles are built on the EE each frame in world space from the machine's
// joint state, flat-lit there (one sun + sky fill, face normal turned toward
// the camera, so winding does not matter), and drawn through Tyra's static
// pipeline (StaPipCore::render, Gouraud, colour per vertex, optional 8-bit
// palettized texture). The ground and line programs share VU1 micro memory
// with StaPip's program cache, so drawAll() re-uploads StaPip's programs and
// marks the ground and line programs for re-upload (Hf/Lines
// invalidateProgram) before their next use.
//
// Build with -DRACER_EXCAV_WIRE to keep the old wireframe excavator.

#include <tyra>

namespace Racer {
namespace Solid {

enum Batch { Body = 0, Tread = 1, Paint = 2, Shadow = 3, kBatches = 4 };

// Once, after the engine is up (textures built from the embedded data).
void init();
// Per frame: camera position (for two-sided lighting), then clear.
void begin(const Tyra::Vec4& eye);
// Flat-lit triangle / quad (a b c d around the edge) in batch b.
void tri(int b, const Tyra::Vec4& p0, const Tyra::Vec4& p1, const Tyra::Vec4& p2,
         const Tyra::Color& col);
void quad(int b, const Tyra::Vec4& p0, const Tyra::Vec4& p1, const Tyra::Vec4& p2,
          const Tyra::Vec4& p3, const Tyra::Color& col);
// Textured quad (Tread or Paint): uv per corner, col tints (128 = white).
void quadUV(int b, const Tyra::Vec4& p0, const Tyra::Vec4& p1, const Tyra::Vec4& p2,
            const Tyra::Vec4& p3, const float* uv, const Tyra::Color& col);
// Unlit, alpha-blended triangle (Shadow): colours carry alpha (128 opaque).
void triRaw(int b, const Tyra::Vec4& p0, const Tyra::Vec4& p1, const Tyra::Vec4& p2,
            const Tyra::Color& c0, const Tyra::Color& c1, const Tyra::Color& c2);
// Draw every non-empty batch. Call once VU1/VIF1 is otherwise idle this
// frame (just before the line flush).
void drawAll(Tyra::StaticPipeline* stapip);
int lastTris();
unsigned lastCycles();  // EE cycles in drawAll
unsigned takeWorstCycles();  // worst drawAll since the last call (test reports)

}  // namespace Solid
}  // namespace Racer
