#pragma once
// Filled ground (plan M3): shaded triangles through Tyra's VU1 static
// pipeline, z-buffered, under the crayon line world.
// - Coarse ring: one quad per terrain chunk (3.904 units) around the focus,
//   from the generator, skipping chunks drawn fine. Corner heights live in a
//   world-anchored cache, so crossing a chunk costs one new row, not a ring.
// - Fine patches: stored chunks near the focus, a vertex every 2 cells
//   (0.244 units) from the live columns. Each patch caches its cell tops,
//   corner heights and colours, and an edit re-meshes only the quads its
//   dirty box touches (Terrain::takeChunkDirty), so edits show the same
//   frame for a fraction of a full re-mesh.
// - Seams: a patch edge that meets a coarse quad takes that quad's straight
//   edge (height and colour), so there is no T-junction crack and no colour
//   step at the border.

#include <tyra>

namespace Racer {

class GroundRenderer {
 public:
  void init();
  // Draw with the static pipeline already in use for this frame.
  void draw(Tyra::StaticPipeline* stapip, float focusX, float focusZ);
  int lastTris() const { return tris; }
  int lastRemeshes() const { return remeshes; }       // full patch builds
  int lastQuadUpdates() const { return quadUpdates; }  // quads rewritten
  int lastDetailQuads() const { return detailQuadsDrawn; }  // span-detail quads
  int lastDetailTris() const { return detailTris; }
  int lastDetailDropped() const { return detailDropped; }  // overflowed quads
  // EE cycles this frame in tops / corners / colours / quads.
  unsigned int lastPhase(int i) const { return phase[i]; }

 private:
  static constexpr int kRing = 14;                    // quads each way from focus
  static constexpr int kRingCache = 32;               // > 2 * kRing + 1
  static constexpr int kFineSlots = 16;
  static constexpr int kBuildSlices = 4;
  static constexpr int kRingBudget = 160;           // new ring corners a frame
  static constexpr int kFineStep = 2;                 // cells per fine quad
  static constexpr int kFineQuads = 32 / kFineStep;   // per chunk side (16)
  static constexpr int kFineVerts = kFineQuads * kFineQuads * 6;
  static constexpr int kDetailVerts = 6144;
  static constexpr int kMaxDetailQuads = 72;          // per patch
  static constexpr int kApron = 3;                    // cells beyond the chunk
  static constexpr int kTops = 32 + 2 * kApron;       // cell-top grid side
  static constexpr int kCorners = kFineQuads + 3;     // corners -1..17

  struct FineSlot {
    int cx, cz;
    unsigned int used;  // frame stamp, for LRU
    int mask;           // neighbours drawn fine: 1 -x, 2 +x, 4 -z, 8 +z
    bool valid;
    int buildRow;       // next slice to build, -1 when complete
    float top[kTops][kTops];          // cells -3..34
    float h[kCorners][kCorners];      // corners -1..17 (after seam snap)
    Tyra::Color col[kFineQuads + 1][kFineQuads + 1];
    Tyra::Vec4 v[kFineVerts];
    Tyra::Color c[kFineVerts];
    // Span detail (undercuts, roofs, cliffs): quads flagged here are left out
    // of the height field and their cells drawn as spans instead.
    unsigned char detail[kFineQuads][kFineQuads];
    int detailQuads;
    int detailVerts;
    int dbuf;           // detail buffer in use, -1 none
    bool gaps;          // the chunk may have roofs (Terrain::chunkHasGaps)
  };
  // Span-detail vertices come from a small shared pool: only patches with
  // cuts, banks or roofs need one.
  struct DetailBuf {
    FineSlot* owner;
    Tyra::Vec4 v[kDetailVerts];
    Tyra::Color c[kDetailVerts];
  };
  static constexpr int kDetailBufs = 6;
  DetailBuf dbufs[kDetailBufs];

  void ringCorner(int cx, int cz, float* h, Tyra::Color* c);
  bool ringCached(int cx, int cz) const;
  void writeRingQuad(int si, int sj, int cx, int cz, bool live);
  void updateSlot(FineSlot* s, const int* box, bool full);
  void buildSlice(FineSlot* s);
  bool wantDetail(FineSlot* s, int qi, int qj);
  bool acquireDetail(FineSlot* s);
  void buildDetail(FineSlot* s);
  void spanCell(FineSlot* s, int lx, int lz);
  void fillTops(FineSlot* s, int x0, int z0, int x1, int z1);

  Tyra::M4x4 model;
  Tyra::StaPipInfoBag info;
  Tyra::StaPipColorBag colorBag;
  Tyra::StaPipBag bag;

  int ringKeyX[kRingCache][kRingCache];
  int ringKeyZ[kRingCache][kRingCache];
  float ringH[kRingCache][kRingCache];
  Tyra::Color ringC[kRingCache][kRingCache];
  static constexpr int kRingSlots = 2 * kRing + 1;  // toroidal quad list side
  int ringQX[kRingSlots][kRingSlots];
  int ringQZ[kRingSlots][kRingSlots];
  unsigned char ringQMode[kRingSlots][kRingSlots];  // 0 degenerate, 1 coarse
  int ringLive = 0;
  Tyra::Vec4 ringTriV[kRingSlots * kRingSlots * 6];
  Tyra::Color ringTriC[kRingSlots * kRingSlots * 6];
  int ringFcx = 0x7fffffff, ringFcz = 0x7fffffff;
  FineSlot fine[kFineSlots];
  unsigned int frame = 0;
  int tris = 0;
  int remeshes = 0;
  int quadUpdates = 0;
  int detailQuadsDrawn = 0;
  int detailTris = 0;
  int detailDropped = 0;
  unsigned int phase[4] = {};
};

}  // namespace Racer
