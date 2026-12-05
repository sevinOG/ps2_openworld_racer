#pragma once
// Filled ground (plan M3, step 1): shaded triangles through Tyra's VU1
// static pipeline, z-buffered, under the existing crayon line world.
// - Coarse ring: one quad per terrain chunk (3.904 units) around the focus,
//   from the generator, skipping chunks that are stored (edited).
// - Fine patches: stored chunks near the focus, meshed every 2 cells
//   (0.244 units) from the live columns, cached per chunk and rebuilt only
//   when the chunk's edit version changes.
// Step 2 (later) moves the meshing itself into a VU1 span microprogram and
// z-tests the lines.

#include <tyra>

namespace Racer {

class GroundRenderer {
 public:
  void init();
  // Draw with the static pipeline already in use for this frame.
  void draw(Tyra::StaticPipeline* stapip, float focusX, float focusZ);
  int lastTris() const { return tris; }
  int lastRemeshes() const { return remeshes; }

 private:
  static constexpr int kRing = 14;                    // quads each way from focus
  static constexpr int kRingVerts = (2 * kRing + 1);
  static constexpr int kFineSlots = 12;
  static constexpr int kFineStep = 2;                 // cells per fine quad
  static constexpr int kFineQuads = 32 / kFineStep;   // per chunk side
  static constexpr int kFineVerts = kFineQuads * kFineQuads * 6;

  struct FineSlot {
    int cx, cz;
    unsigned int ver;
    unsigned int used;  // frame stamp, for LRU
    Tyra::Vec4 v[kFineVerts];
    Tyra::Color c[kFineVerts];
  };

  void buildRing(int fcx, int fcz);
  void meshChunk(FineSlot* s, int cx, int cz, unsigned int ver);

  Tyra::M4x4 model;
  Tyra::StaPipInfoBag info;
  Tyra::StaPipColorBag colorBag;
  Tyra::StaPipBag bag;

  int ringCx = 0x7fffffff, ringCz = 0x7fffffff;
  float ringH[kRingVerts * kRingVerts];
  Tyra::Color ringC[kRingVerts * kRingVerts];
  Tyra::Vec4 ringTriV[kRingVerts * kRingVerts * 6];
  Tyra::Color ringTriC[kRingVerts * kRingVerts * 6];
  FineSlot fine[kFineSlots];
  unsigned int frame = 0;
  int tris = 0;
  int remeshes = 0;
};

}  // namespace Racer
