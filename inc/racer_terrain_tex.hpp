#pragma once
// V2 terrain textures: snow, dug snow, dirt, rock and a close-range detail
// texture, plus the integration API that racer_ground (after V1) uses to
// UV, choose and blend terrain textures. See docs/v2_terrain_textures.md.
//
// Textures are procedural, palettized 8-bit, embedded in the ELF
// (src/gfx/racer_terrain_tex_data.hpp, made by scripts/gen_terrain_textures.py).
// This session nothing calls this module unless RACER_V2_TEXDEMO is defined,
// so the default build looks exactly like master.

#include <tyra>

#include "renderer/core/renderer_core.hpp"

namespace Racer {
namespace TerrainTex {

enum Id {
  Snow = 0,     // untouched snow, 128x128
  DugSnow = 1,  // disturbed / packed / freshly moved snow, 128x128
  Dirt = 2,     // soil and rubble, 128x128
  Rock = 3,     // rock faces, 128x128
  Detail = 4,   // 64x64 neutral grain (mean 128), close range only
  Count = 5
};

// Once, after the engine is up. Builds the Tyra textures from the embedded
// data. VRAM is allocated by Tyra on first use (first textured draw).
void init();
// V2 integrate: remember the renderer so the terrain texture can be
// uploaded to GS VRAM (Tyra allocates on first use).
void bindCore(Tyra::RendererCore* core);
// Uploads the snow texture (once) and returns its GS buffers, or id 0 if
// no core was bound. CLUT is rescaled so the mean texel is ~128 (neutral
// modulate): the terrain vertex colours keep their material and lighting.
Tyra::RendererCoreTextureBuffers groundBuffers();
// 1 / world units per tile.
float uvScale();
Tyra::Texture* texture(Id id);

// VRAM the five textures take once uploaded: texels (page rounded) + CLUTs.
unsigned vramBytes();

// ---- UV generation (world-anchored) -------------------------------------
// Planar XZ projection: u = worldX / tileUnits, v = worldZ / tileUnits.
// World anchored, so every LOD ring gets the same UV at the same world
// point and the texture does not swim when rings move. Use the same
// function for fine, coarse, outer and edited-detail vertices.
// Suggested tileUnits: 4.0 (one 128 px tile = 4 world units ~ 3.3 m,
// ~3.1 cm per texel). Walls: see wallUv.
constexpr float kTileUnits = 8.0F;
void uv(float worldX, float worldZ, float tileUnits, float* u, float* v);

// Vertical faces (trench walls, pile sides, span walls): project along the
// wall's dominant horizontal axis, v from height, so the texture is not
// stretched on steep faces. nx, nz: wall normal (horizontal part).
void wallUv(float worldX, float worldY, float worldZ, float nx, float nz,
            float tileUnits, float* u, float* v);

// Keep UVs small for GS precision: subtract a whole number of tiles using
// a world anchor that is a multiple of the tile (e.g. the ring origin
// snapped to kTileUnits). Same anchor for all rings in a frame is not
// required, only that the anchor is a whole tile offset.
float wrapUv(float uv, float anchorTiles);

// ---- material weights ----------------------------------------------------
// Inputs per vertex, all available to racer_ground today:
//   mat        top span material (Terrain::MatRock/MatSoil/MatSnow/MatRubble)
//   flags      top span flags (bit 0 disturbed, bit 1 packed, 16 oiled)
//   edited     column edited (pad[0] bit 0) or height differs from generator
//   cutDepth   generated height - current height, world units (>0 = dug down)
//   slope      sqrt(dhdx^2 + dhdz^2) (same value litColor uses for rock)
//   natural    untouched snow (as litColor's natural flag)
struct Weights {
  float snow, dug, dirt, rock;  // sum 1
};
Weights weights(unsigned char mat, unsigned char flags, bool edited,
                float cutDepth, float slope, bool natural);

// Dominant texture for a single-texture pass.
Id dominant(const Weights& w);

// ---- vertex colour ---------------------------------------------------------
// GS modulate: out = texel * vertex / 128. The textures already carry the
// material colour (mean = today's matColor), so the vertex colour must be
// LIGHTING ONLY, neutral in hue:
//   lit = litColor(255,255,255, dhdx, dhdz, worldGx, worldGz, true)  (but
//   scaled by 128/255 so 128 = full light,
// then multiplied by the material blend if the pass draws one texture:
//   vertex = light * (sum_i w_i * mean_i) / mean_dominant
// so the blended colour matches the weights without extra passes.
// light: 0..255 grey lighting term (today's litColor with white base).
Tyra::Color vertexColor(const Weights& w, Id pass, float lightR, float lightG,
                        float lightB);

// Mean colour of a texture (the authored material colour).
void meanColor(Id id, float* r, float* g, float* b);

// Distance fade: PS2 has no mipmaps, so shrink texture contrast toward the
// texture mean with distance by fading the detail pass and, if wanted,
// blending vertex colour toward the lit mean. Returns 1 near, 0 far.
float detailFade(float distUnits);

#ifdef RACER_V2_TEXDEMO
// Flag-gated demo: a board of textured swatches (each 3x3 tiles) floating
// in front of the camera. Call once per frame after Solid::drawAll.
void drawDemo(Tyra::StaticPipeline* stapip, const Tyra::Vec4& camPos,
              const Tyra::Vec4& camLook);
#endif

}  // namespace TerrainTex
}  // namespace Racer
