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

// Default path is the terrain VU1 program (17x17 corners, row strips, clip).
// RACER_HF_OFF keeps the expanded mesh and the reject program. RACER_GROUND_TRIS
// and RACER_TYRA_DRAW keep that mesh too.
// RACER_HF_FLAT draws one fine patch as a constant-height plane, strips
// only, no clip, no ring and no detail. Build with -DRACER_HF_FLAT to
// check the grid microcode before trusting the clip.
#if !defined(RACER_TYRA_DRAW) && !defined(RACER_HF_OFF) && !defined(RACER_GROUND_TRIS)
#define RACER_HF 1
#endif

namespace Racer {

class GroundRenderer {
 public:
  void init();
  // Draw with the static pipeline already in use for this frame.
  void draw(Tyra::StaticPipeline* stapip, float focusX, float focusZ);
  // View-projection and the GS z test, read when the cached chains are sent.
  void bindCore(Tyra::RendererCore* core) { renderer = core; }
  // Camera position: coarse quads near it are also drawn subdivided (see
  // drawNearCoarse).
  void setEye(const Tyra::Vec4& eye, const Tyra::Vec4& look) {
    eyePos = eye;
    eyeLook = look;
  }
  int lastTris() const { return tris; }
#ifdef RACER_TEST_LOADER
  // One-shot: the next draw that has stale span detail defers that
  // frame's rebuild (like holdDetail) and freezes the pending flag set
  // to be finished on later frames. For proving a t=24 budget miss.
  void armDetailMiss() {
    if (!detailMissUsed) detailMissArmed = true;
  }
#endif
  int lastRemeshes() const { return remeshes; }       // full patch builds
  int lastQuadUpdates() const { return quadUpdates; }  // quads rewritten
  int lastDetailQuads() const { return detailQuadsDrawn; }  // span-detail quads
  int lastDetailTris() const { return detailTris; }
  // Test: how chunk (cx, cz) was drawn last frame: 'F' fine patch, 'B' fine
  // patch still building, 'C' coarse quad, '.' nothing.
  char debugChunk(int cx, int cz) const;
  int lastOuterQuads() const { return outerN / 6; }
  int lastRingQuads() const { return ringLive; }  // live coarse quads in the window
  int lastFinePatches() const { return finePatches; }  // fine chunks drawn
  int lastNearQuads() const { return nearQuads; }  // coarse quads subdivided
  int lastDetailDropped() const { return detailDropped; }  // overflowed quads
  // Fine patches plus ring/outer groups the frustum skipped this frame,
  // and VU kicks actually submitted (one per microprogram start).
  int lastCulled() const { return culled; }
  unsigned lastKicks() const { return kicks; }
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
  // Fine patches and span detail go to VU1 as quads (4 vertices, expanded to
  // two triangles there: engine patch StaPipInfoBag::quadInput);
  // RACER_GROUND_TRIS sends 6 vertices per quad the old way.
#ifdef RACER_GROUND_TRIS
  static constexpr int kQV = 6;
#else
  static constexpr int kQV = 4;
#endif
  static constexpr int kFineVerts = kFineQuads * kFineQuads * kQV;
  static constexpr int kDetailVerts = 6144;
  static constexpr int kMaxDetailQuads = 72;          // per patch
  static constexpr int kApron = 3;                    // cells beyond the chunk
  static constexpr int kTops = 32 + 2 * kApron;       // cell-top grid side
  static constexpr int kCorners = kFineQuads + 3;     // corners -1..17

  struct FineSlot {
    int cx, cz;
    unsigned int used;  // frame stamp, for LRU
    int mask;           // neighbours drawn fine: 1 -x, 2 +x, 4 -z, 8 +z (V1: 16..128 diagonals)
    int bandPending = 0;  // V1: geomorph band boxes still to refresh (mask bits)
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
#ifdef RACER_HF
    // One word per quad, 0 draw / 1 span-detail. The VU reads it as 64
    // qwords (x,y,z,w = four quads). Not part of the M8 slot prefix.
    alignas(16) unsigned int hfMask[kFineQuads * kFineQuads];
#endif
    int detailQuads;
    int detailVerts;
    int dbuf;           // detail buffer in use, -1 none
    bool gaps;          // the chunk may have roofs (Terrain::chunkHasGaps)
    // Span detail waiting to be rebuilt (budgeted per frame in draw()), and
    // the frame it went stale, oldest first.
    bool detailStale;
    unsigned int staleSince;
    // Cached VU1 chain for v[]/c[]. Rebuilt only after updateSlot writes.
    bool chainDirty;
    void* chain;
  };
  // EE cycles a frame for span-detail rebuilds (at least one slot a frame).
  static constexpr unsigned int kDetailBudgetCyc = 294912u * 2u;  // 2 ms
  int lastDetailDeferred = 0;
  bool detailHeld = false;
#ifdef RACER_TEST_LOADER
  bool detailMissArmed = false;
  bool detailMissUsed = false;
#endif
public:
  int lastDetailWaiting() const { return lastDetailDeferred; }
  // The caller already spent this frame on heavy terrain work (a slump
  // pass): rebuild no span detail this frame, only next frame.
  void holdDetail() { detailHeld = true; }
private:
  // Span-detail vertices come from a small shared pool: only patches with
  // cuts, banks or roofs need one.
  struct DetailBuf {
    FineSlot* owner;
    Tyra::Vec4 v[kDetailVerts];
    Tyra::Color c[kDetailVerts];
    bool chainDirty;
    void* chain;  // rebuilt only after buildDetail writes this buffer
  };
  static constexpr int kDetailBufs = 6;
  DetailBuf dbufs[kDetailBufs];
  // Deferred span-detail flags, stored off FineSlot so the slot layout
  // (and its cache behaviour) stays as on M8. Cleared only after
  // buildDetail actually runs.
  unsigned char pendingDetail[kFineSlots][kFineQuads][kFineQuads];
  int pendingDetailQuads[kFineSlots];

  void ringCorner(int cx, int cz, float* h, Tyra::Color* c);
  void refreshEditedCorners();
  void refreshEditCorner(int cx, int cz);
  void refreshEditChunk(int cx, int cz);
 public:
  struct GV {
    float x, y, z;
    Tyra::Color c;
  };
  void editGridVertex(int cx, int cz, int i, int j, int lod, GV* o);
  bool editChunkDrawnRing(int cx, int cz) const;
  void outerQuadCorners(int ox, int oz, GV* q00, GV* q10, GV* q01, GV* q11);
  bool editOuterDrawn(int ox, int oz) const;
  void emitEditChunk(int cx, int cz, int lod);
  void buildEditDetail(int fcx, int fcz);
  bool fineChunkDrawn(int cx, int cz) const;
  unsigned editDrawSig(int fcx, int fcz) const;
  bool editProfileSide(int nx, int nz) const;
  void editEdgeAt(int cx, int cz, int edge, float t, float* h, Tyra::Color* c);
  bool ringCached(int cx, int cz) const;
  void writeRingQuad(int si, int sj, int cx, int cz, bool live);
  void updateSlot(FineSlot* s, const int* box, bool full, bool tops = true);
  void buildSlice(FineSlot* s);
  bool wantDetail(FineSlot* s, int qi, int qj);
  bool acquireDetail(FineSlot* s);
  int slotIndex(FineSlot* s);
  void clearPendingDetail(FineSlot* s);
  void unionPendingDetail(FineSlot* s);
  bool buildDetail(FineSlot* s);
  void spanCell(FineSlot* s, int lx, int lz);
  void fillTops(FineSlot* s, int x0, int z0, int x1, int z1);
  int buildNearCoarse(Tyra::Vec4* v, Tyra::Color* c);
  // Copy live ring quads into per-tile buffers. Degenerate slots stay in
  // the toroidal list and are not part of the copy, so they are not DMA'd.
  void packRing(int fcx, int fcz);
  // True when the padded height box is wholly outside the view. The box
  // is kept when it meets the camera's near region. RACER_NO_GROUND_CULL
  // never rejects.
  bool rejectBox(float x0, float y0, float z0, float x1, float y1, float z1) const;
  bool fineHidden(const FineSlot* s) const;

  Tyra::M4x4 model;
  Tyra::StaPipInfoBag info;
  Tyra::StaPipInfoBag quadInfo;  // fine patches and span detail
  Tyra::StaPipColorBag colorBag;
  Tyra::StaPipBag bag;

  int ringKeyX[kRingCache][kRingCache];
  int ringKeyZ[kRingCache][kRingCache];
  float ringH[kRingCache][kRingCache];
  Tyra::Color ringC[kRingCache][kRingCache];
  static constexpr int kRingSlots = 2 * kRing + 1;  // toroidal quad list side
  // The 28-chunk window, in 7-chunk tiles. A tile is one frustum test and
  // one chain, and only its live quads are packed into it.
  static constexpr int kTile = 7;
  static constexpr int kTiles = 4;
  static constexpr int kGroups = kTiles * kTiles;
  static constexpr int kGroupVerts = kTile * kTile * 6;
  static_assert(kTiles * kTile == 2 * kRing, "ring tiles cover the window");
  // World-anchored toroidal ring tiles (10x10 chunks each -> 4x4 covers any 28x28 window
  // without shifting interior tiles on 1-chunk focus steps).
  static constexpr int kPackTile = 10;
  static constexpr int kRingGroupVerts = kPackTile * kPackTile * 6;
  static constexpr int kRingBudgetStead = 32;  // post-boot ring corner budget (~8 quads/frame)
  static constexpr int kOuterWarmBudget = 6;   // post-boot outer corner warm budget/frame
  int ringQX[kRingSlots][kRingSlots];
  int ringQZ[kRingSlots][kRingSlots];
  unsigned char ringQMode[kRingSlots][kRingSlots];  // 0 degenerate, 1 coarse
  int ringLive = 0;
  // Packed live quads, one world-anchored tile of the window. Heights are the
  // min/max of the corners copied in, not a cached box pointer.
  Tyra::Vec4 ringPackV[kGroups][kRingGroupVerts];
  Tyra::Color ringPackC[kGroups][kRingGroupVerts];
  int ringPackN[kGroups] = {};
  int ringTileTx[kGroups] = {};
  int ringTileTz[kGroups] = {};
  unsigned int ringTileDirtyMask = 0xFFFFu;
  unsigned int ringTileUrgentMask = 0xFFFFu;
  float ringMinY[kGroups] = {};
  float ringMaxY[kGroups] = {};
  int ringX0[kGroups] = {};
  int ringZ0[kGroups] = {};
  void* ringGChain[kGroups] = {};
  bool ringGDirty[kGroups] = {};
  bool ringPackDirty = true;
  int moveDx = 0, moveDz = 0;
  int moveHold = 0;
  bool outerBootDone = false;
  int finePatches = 0;
  // Ring quads, then the near coarse quads cut up (buildNearCoarse): one
  // draw call, since every call waits on the VU1.
  // V1: plus crack skirts (4 edges x 4 segments x 12 verts per patch).
  static constexpr int kSkirtVertsMax = kFineSlots * 4 * 4 * 12;
  static constexpr int kNearVertsMax = 5 * 5 * 6 * 6 * 6 + kSkirtVertsMax;
  int buildSkirts(Tyra::Vec4* v, Tyra::Color* c, int cap);
  void morphCorner(int cx, int cz, float* h, Tyra::Color* c);
  int morphCursor = -1;  // V1: band rewrite pending (ring slot index)
  bool ringBatchSync = false;
  void noteEditSetOuter(int cx, int cz);
  bool editNearOuter(int fcx, int fcz) const;
  unsigned int morphEpoch = 1;  // V1: morph memo validity (per frame and morph focus)
  unsigned int morphMemoF[kRingCache][kRingCache] = {};
  int morphMemoX[kRingCache][kRingCache] = {};
  int morphMemoZ[kRingCache][kRingCache] = {};
  float morphMemoH[kRingCache][kRingCache] = {};
  Tyra::Color morphMemoC[kRingCache][kRingCache];
  unsigned int outerDeferFrame = 0;  // V1: deferred outer rebuild after a focus step
  unsigned int v1ColMark = 0, v1ColLast = 0;  // V1 test timer: colour phase per frame
  int morphFx = 0x7fffffff, morphFz = 0x7fffffff;  // V1: focus the ring morph uses
  bool outerLag = false;            // V1/P1: outer rebuild wanted, may lag
  unsigned int outerBuiltFrame = 0;  // V1: writeRingQuad skips its per-quad writeback
  int skirtSelN = 0;
  const FineSlot* skirtSel[kFineSlots] = {};
  // LOD past the ring (55 units): quads of 2x2 chunks (7.8 units) out to
  // kOuter of them each way (~110 units), generator heights.
  static constexpr int kOuter = 14;
  static constexpr int kOuterSide = 2 * kOuter;
  static_assert(kTiles * kTile == kOuterSide, "outer tiles cover the skirt");
  static constexpr int kOuterVerts = kOuterSide * kOuterSide * 6;
  static constexpr int kOuterCache = 64;   // > kOuterSide + 1, power of 2
  static constexpr int kOuterBudget = 48;  // new corners a frame
  int outerKeyX[kOuterCache][kOuterCache];
  int outerKeyZ[kOuterCache][kOuterCache];
  float outerH[kOuterCache][kOuterCache];
  Tyra::Color outerC[kOuterCache][kOuterCache];
  int outerN = 0;                 // vertices written after the ring
  // Outer quads are packed per tile inside ringTriV, after the ring slots.
  int outerOff[kGroups] = {};
  int outerCnt[kGroups] = {};
  float outerMinY[kGroups] = {};
  float outerMaxY[kGroups] = {};
  int outerX0[kGroups] = {};
  int outerZ0[kGroups] = {};
  void* outerChain[kGroups] = {};
  bool outerDirty[kGroups] = {};
  int outerFx = 0x7fffffff, outerFz = 0x7fffffff;
  bool outerPending = true;
  bool outerCorner(int ox, int oz, int* budget, float* h, Tyra::Color* c);
  bool warmOuter(int fcx, int fcz, unsigned int maxCyc);
  void prefetchAhead(int fcx, int fcz, unsigned int maxCyc);
  void buildOuter(int fcx, int fcz);
  Tyra::Vec4 ringTriV[kRingSlots * kRingSlots * 6 + kOuterVerts + kNearVertsMax];
  Tyra::Color ringTriC[kRingSlots * kRingSlots * 6 + kOuterVerts + kNearVertsMax];
  int ringFcx = 0x7fffffff, ringFcz = 0x7fffffff;
  FineSlot fine[kFineSlots];
  unsigned int frame = 0;
  int tris = 0;
  int remeshes = 0;
  int quadUpdates = 0;
  int detailQuadsDrawn = 0;
  int detailTris = 0;
  int detailDropped = 0;
  unsigned int phase[5] = {};  // tops, corners, colours, quads, span detail
  // Edited chunks drawn from their stored 5x5 grids (coarse ring and outer).
  static constexpr int kEditDetailVerts = 96 * 4 * 4 * 6;
  Tyra::Vec4 editDetailV[kEditDetailVerts];
  Tyra::Color editDetailC[kEditDetailVerts];
  int editDetailN = 0;
  bool editDetailDirty = true;
  bool editDetailChainDirty = true;
  void* editDetailChain = nullptr;
  int editFcx = 0x7fffffff, editFcz = 0x7fffffff;
  int editBuiltFx = 0x7fffffff, editBuiltFz = 0x7fffffff;
  unsigned editBuiltSig = 0;
  unsigned editBuiltFrame = 0;  // frame of the last buildEditDetail (soft-trigger throttle)
  bool gvNbValid = false;  // emitEditChunk passes neighbour bits to editGridVertex
  bool gvNb[4] = {};
  Tyra::Vec4 eyePos, eyeLook;
  Tyra::RendererCore* renderer = nullptr;
  // The reject path's near batch. Ring tiles and outer tiles have their
  // own chains. nearCount is kept so a still camera does not rebuild it.
  // chainEyeValid is false until the first send.
  void* ringChain = nullptr;
  bool ringChainDirty = true;
  int nearCount = 0;
  bool chainEyeValid = false;
  Tyra::Vec4 chainEye, chainLook;
  static constexpr int kNearR = 2;    // coarse quads each way from the eye
  static constexpr int kNearSub = 4;  // subdivisions per side (~1 unit)
  static_assert((2 * kNearR + 1) * (2 * kNearR + 1) * kNearSub * kNearSub * 6 <= kNearVertsMax,
                "near buffer");
  int nearQuads = 0;
  int culled = 0;
  unsigned kicks = 0;
};

}  // namespace Racer
