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
// the EE: fogTerrain() below. The ground sender applies it every frame so
// the outer LOD edge fades into the horizon haze.

#include <tyra>

namespace Racer {
namespace Sky {

// Lighting sun, already normalised: normalize(-0.45, 0.80, 0.40). Same
// direction the terrain, machines and contact shadows use.
extern const float kSunX;
extern const float kSunY;
extern const float kSunZ;

// Frame setup, once beginFrame() has cleared the screen. eye / look: the
// camera. renderer: for the view-projection and the z-buffer registers.
void drawSky(Tyra::RendererCore* renderer, const Tyra::Vec4& eye, const Tyra::Vec4& look);

// Last camera given to drawSky (false before the first frame).
bool cameraState(Tyra::Vec4& eye, Tyra::Vec4& look);
// GS Z test method in use (Tyra zbuffer method), for the sky backdrop pass.
unsigned zMethod();
// Seconds since boot, advanced in drawSky (cloud scroll).
float skyTime();
// Horizontal wind (world units / second) matching the cloud scroll sense.
void wind(float& x, float& z);

// Hook for the terrain (V1 / V2), EE side. Fades a lit terrain vertex colour
// toward the haze colour by its distance from the camera. Call it on every
// terrain vertex colour after lighting (pass the vertex position and the
// camera position given to the ground). Near and far vertices skip the sqrt.
void fogTerrain(Tyra::Color& c, float x, float y, float z);
// Fog a whole mesh into out[0..n). Near meshes copy, far meshes fill haze,
// and only the band between kFogStart and kFogEnd pays a per-vertex sqrt.
void fogTerrainMesh(Tyra::Color* out, const Tyra::Color* src, const Tyra::Vec4* verts,
                    unsigned n);
// Same fade, using a mesh AABB already measured when the mesh was built.
// Camera motion then skips the per-vertex bounds walk.
void fogTerrainMeshBox(Tyra::Color* out, const Tyra::Color* src, const Tyra::Vec4* verts,
                       unsigned n, float minX, float maxX, float minY, float maxY,
                       float minZ, float maxZ, bool quads6 = false, bool* outIdentity = nullptr,
                       bool* outHitsLake = nullptr);
// Fast AABB test: true if the mesh is completely inside kFogStart and misses both lakes.
bool fogMeshBoxIsIdentity(float minX, float maxX, float minY, float maxY, float minZ, float maxZ);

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
