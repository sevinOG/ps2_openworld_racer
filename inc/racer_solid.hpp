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
// M17 round: the model builder works on this plain POD (Tyra's Vec4 copies
// and operators are out-of-line calls, far too slow for ~1000 triangles a
// frame); the V3 entry points below write straight into the batches.
struct V3 {
  float x, y, z;
  V3() {}
  V3(float a, float b, float c) : x(a), y(b), z(c) {}
};
inline V3 operator+(const V3& a, const V3& b) { return V3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline V3 operator-(const V3& a, const V3& b) { return V3(a.x - b.x, a.y - b.y, a.z - b.z); }
inline V3 operator*(const V3& a, float s) { return V3(a.x * s, a.y * s, a.z * s); }
void tri(int b, const V3& p0, const V3& p1, const V3& p2, const Tyra::Color& col);
void quad(int b, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const Tyra::Color& col);
void quadUV(int b, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const float* uv,
            const Tyra::Color& col);
#ifdef RACER_V4_SPRAY
// V4 spray: textured triangle into the spray batch (uv 0..1, colour tints,
// alpha 128 = opaque). Drawn by drawAll after the machines.
void setZBufferAddress(unsigned pageAddr);
void sprayBegin();
void sprayTri(const V3& p0, const V3& p1, const V3& p2, float u0, float v0, float u1, float v1, float u2,
              float v2, const Tyra::Color& col);
#endif
void triRaw(int b, const V3& p0, const V3& p1, const V3& p2, const Tyra::Color& c0, const Tyra::Color& c1,
            const Tyra::Color& c2);
// Smooth (Gouraud) variants, lit per vertex from outward unit normals n[]
// (no camera flip: hard panel edges are separate faces).
void triN(int b, const V3* p, const V3* n, const Tyra::Color& col);
void quadN(int b, const V3* p, const V3* n, const Tyra::Color& col);
void quadUVN(int b, const V3* p, const V3* n, const float* uv, const Tyra::Color& col);
// M17: geometry cache for machines that did not move. key: the floats the
// model depends on (pose, joints, detail level). cacheBegin returns true on
// a hit (the saved triangles were appended; skip building); on a miss it
// marks the batch ends, and cacheEnd(slot) saves what was added since.
enum CacheSlot { kCacheExcav = 0, kCacheDozer, kCacheSkid, kCacheLoader, kCacheGrader, kCacheCrane, kCacheAdt,
                 kCacheCar, kCacheSlots };
bool cacheBegin(int slot, const float* key, int nkey);
void cacheEnd(int slot);
// The machine being driven (or -1): its slot rebuilds every miss, outside the budget.
void setActiveSlot(int slot);
// Selfclip, first person: the driven machine's triangles that cross the
// camera's near plane or run far off the side of the view are cut on the EE
// (the VU1 cull program drops a whole triangle when any corner is outside
// its clip volume, so big hood / deck panels around a seated camera
// vanished). tanX / tanY: the cut frustum's half-width per unit depth.
void setNearClip(bool on, const Tyra::Vec4& eye, const Tyra::Vec4& look, float tanX, float tanY);
int lastNearClipped();  // triangles cut last frame
// Triangles saved in a slot's last build (all batches, shadow included).
int slotTris(int slot);
struct Key {
  float v[64];
  int n = 0;
  void add(float f) {
    if (n < 64) v[n++] = f;
  }
  void add(const Tyra::Vec4& a) {
    add(a.x);
    add(a.y);
    add(a.z);
  }
};
// Camera position given to begin().
V3 eyePos();
// EE cycles spent building the model this frame (added by the caller).
void addBuildCycles(unsigned c);
// Draw every non-empty batch. Call once VU1/VIF1 is otherwise idle this
// frame (just before the line flush).
void drawAll(Tyra::StaticPipeline* stapip);
int lastTris();
unsigned lastCycles();  // EE cycles in drawAll
unsigned lastBuildCycles();
unsigned takeWorstCycles();  // worst drawAll since the last call (test reports)

}  // namespace Solid
}  // namespace Racer
