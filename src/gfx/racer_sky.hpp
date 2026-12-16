#pragma once
// V3: sky, distance fog and lighting helpers.
//
// The sky is drawn straight to the GS through GIF PATH3 as screen-space
// geometry (gradient bands, sun glow, two parallax mountain ranges, a few
// clouds) at the start of the frame, before the ground. It never touches
// VU1, so it cannot disturb the ground / StaPip / line microprograms, and
// it costs no VRAM (no textures). Depth test off, depth write off.
//
// Distance fog is GS fog: FOGCOL plus the F field of XYZF vertices. The
// machines (StaPip) get F from the EE after projection. The terrain VU1
// programs write XYZ2 (no F), so terrain fog is a per-vertex colour fade on
// the EE: fogTerrain() below, to be called by the ground owner (V1).

#include <tyra>

namespace Racer {
namespace Sky {

// Frame setup, once beginFrame() has cleared the screen. eye / look: the
// camera. renderer: for the view-projection and the z-buffer registers.
void drawSky(Tyra::RendererCore* renderer, const Tyra::Vec4& eye, const Tyra::Vec4& look);

// Last camera given to drawSky (false before the first frame).
bool cameraState(Tyra::Vec4& eye, Tyra::Vec4& look);
// GS Z test method in use (Tyra zbuffer method), for the sky backdrop pass.
unsigned zMethod();

// Hook for the terrain (V1 / V2), EE side. Fades a lit terrain vertex colour
// toward the haze colour by its distance from the camera. Call it on every
// terrain vertex colour after lighting (pass the vertex position and the
// camera position given to the ground). Cheap: one sqrt per vertex.
void fogTerrain(Tyra::Color& c, float x, float y, float z);

// 0 = no fog .. 1 = full haze, for a distance in world units.
float fogAmount(float dist);

// Haze / horizon colour (also the colour the far terrain edge fades to).
void hazeColor(float& r, float& g, float& b);

// Machine fog (Solid): after a batch was projected on the EE? No - StaPip
// projects on VU1, so Solid uses a copy with GS fog computed on the EE from
// the view-space depth. Called by Solid::drawAll only.
// Fog range for machines and terrain.
extern const float kFogStart;
extern const float kFogEnd;

}  // namespace Sky
}  // namespace Racer
