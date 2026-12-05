#include "racer_ground.hpp"

#include <math.h>

#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kChunkSize = Terrain::kCell * Terrain::kChunkCells;  // 3.904
// Light from the upper left-front, like the crayon art's shading.
constexpr float kLx = 0.42F, kLy = 0.82F, kLz = 0.39F;
// Loose snow, lavender white: the ring and untouched fine cells share it.
constexpr float kSnowR = 226.0F, kSnowG = 220.0F, kSnowB = 236.0F;

float shadeOf(float dhdx, float dhdz) {
  // Normal (-dh/dx, 1, -dh/dz), normalized, dot light.
  float nx = -dhdx, nz = -dhdz;
  float inv = 1.0F / sqrtf(nx * nx + 1.0F + nz * nz);
  float d = (nx * kLx + kLy + nz * kLz) * inv;
  if (d < 0.0F) d = 0.0F;
  return 0.58F + 0.42F * d;
}

Color matColor(const Terrain::Column& c, float shade) {
  float r = kSnowR, g = kSnowG, b = kSnowB;
  if (c.n > 0) {
    const Terrain::Span& t = c.s[c.n - 1];
    if (t.mat == Terrain::MatSnow && (t.flags & 2)) {
      r = 186.0F; g = 182.0F; b = 206.0F;  // packed ruts
    } else if (t.mat == Terrain::MatSnow && (t.flags & 1)) {
      r = 238.0F; g = 236.0F; b = 248.0F;  // freshly moved snow
    } else if (t.mat == Terrain::MatSoil) {
      r = 128.0F; g = 98.0F; b = 78.0F;
    } else if (t.mat == Terrain::MatRock) {
      r = 118.0F; g = 116.0F; b = 128.0F;
    }
  }
  return Color(r * shade, g * shade, b * shade, 128.0F);
}

Color lerpColor(const Color& a, const Color& b, float t) {
  return Color(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, 128.0F);
}

inline unsigned int cyc() {
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}
inline int floorDiv2(int v) { return v >= 0 ? v / 2 : -((1 - v) / 2); }
inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

void GroundRenderer::init() {
  model = Tyra::M4x4::Identity;
  info.model = &model;
  info.shadingType = Tyra::TyraShadingGouraud;
  info.blendingEnabled = false;
  info.fullClipChecks = false;
  info.frustumCulling = Tyra::PipelineInfoBagFrustumCulling_None;
  bag.info = &info;
  bag.color = &colorBag;
  bag.texture = nullptr;
  bag.lighting = nullptr;
  for (int i = 0; i < kFineSlots; i++) {
    fine[i].cx = 0x7fffffff;
    fine[i].valid = false;
    fine[i].buildRow = -1;
    fine[i].used = 0;
    fine[i].mask = -1;
  }
  for (int j = 0; j < kRingCache; j++) {
    for (int i = 0; i < kRingCache; i++) {
      ringKeyX[j][i] = 0x7fffffff;
      ringKeyZ[j][i] = 0x7fffffff;
    }
  }
  ringLive = 0;
  for (int j = 0; j < kRingSlots; j++) {
    for (int i = 0; i < kRingSlots; i++) {
      ringQX[j][i] = 0x3fffffff;
      ringQZ[j][i] = 0x3fffffff;
      ringQMode[j][i] = 0;
      for (int q = 0; q < 6; q++) {
        ringTriV[(j * kRingSlots + i) * 6 + q] = Vec4(0.0F, -1000.0F, 0.0F);
        ringTriC[(j * kRingSlots + i) * 6 + q] = Color(0.0F, 0.0F, 0.0F, 128.0F);
      }
    }
  }
}

bool GroundRenderer::ringCached(int cx, int cz) const {
  int i = cx & (kRingCache - 1), j = cz & (kRingCache - 1);
  return ringKeyX[j][i] == cx && ringKeyZ[j][i] == cz;
}

// Ring corner at chunk corner (cx, cz), from a world-anchored cache.
void GroundRenderer::ringCorner(int cx, int cz, float* h, Color* c) {
  int i = cx & (kRingCache - 1), j = cz & (kRingCache - 1);
  if (ringKeyX[j][i] != cx || ringKeyZ[j][i] != cz) {
    float x = static_cast<float>(cx) * kChunkSize;
    float z = static_cast<float>(cz) * kChunkSize;
    const float e = kChunkSize;
    float hc = Terrain::generator(x, z);
    float dx = (Terrain::generator(x + e, z) - Terrain::generator(x - e, z)) / (2.0F * e);
    float dz = (Terrain::generator(x, z + e) - Terrain::generator(x, z - e)) / (2.0F * e);
    float s = shadeOf(dx, dz);
    ringH[j][i] = hc;
    ringC[j][i] = Color(kSnowR * s, kSnowG * s, kSnowB * s, 128.0F);
    ringKeyX[j][i] = cx;
    ringKeyZ[j][i] = cz;
  }
  *h = ringH[j][i];
  *c = ringC[j][i];
}

// Cell tops for local cells x0..x1, z0..z1 (-kApron..31+kApron). Cells in a
// neighbour that is not stored copy the nearest in-chunk cell: they only feed
// edge corners that the seam snap overrides.
void GroundRenderer::fillTops(FineSlot* s, int x0, int z0, int x1, int z1) {
  const Terrain::Column* cols = Terrain::chunkColumns(s->cx, s->cz);
  int gx = s->cx << Terrain::kChunkShift, gz = s->cz << Terrain::kChunkShift;
  for (int lz = z0; lz <= z1; lz++) {
    for (int lx = x0; lx <= x1; lx++) {
      const Terrain::Column* c = nullptr;
      bool inside = lx >= 0 && lx < 32 && lz >= 0 && lz < 32;
      if (inside) {
        c = cols ? &cols[lz * 32 + lx] : nullptr;
      } else {
        c = Terrain::storedColumnAt(gx + lx, gz + lz);
        if (!c && cols) c = &cols[clampi(lz, 0, 31) * 32 + clampi(lx, 0, 31)];
      }
      float t = c ? Terrain::columnTop(*c) : -1000.0F;
      if (t < -500.0F) {
        t = Terrain::generator(Terrain::cellCentre(gx + lx), Terrain::cellCentre(gz + lz));
      }
      s->top[lz + kApron][lx + kApron] = t;
    }
  }
}

// box: local cells (x0, z0, x1, z1) whose tops changed. full: rebuild every
// corner, colour and quad (tops only inside box).
void GroundRenderer::updateSlot(FineSlot* s, const int* box, bool full) {
  const int lo = -kApron, hi = 31 + kApron;
  int bx0 = clampi(box[0], lo, hi), bz0 = clampi(box[1], lo, hi);
  int bx1 = clampi(box[2], lo, hi), bz1 = clampi(box[3], lo, hi);
  unsigned int t0 = cyc();
  if (bx0 <= bx1 && bz0 <= bz1) fillTops(s, bx0, bz0, bx1, bz1);
  unsigned int t1 = cyc();
  phase[0] += t1 - t0;

  // Corner (i, j) sits at cell corner (2i, 2j): mean of cells 2i-1, 2i.
  int hi0 = -1, hi1 = kFineQuads + 1, hj0 = -1, hj1 = kFineQuads + 1;
  if (!full) {
    hi0 = clampi(floorDiv2(bx0 + 1), -1, kFineQuads + 1);
    hi1 = clampi(floorDiv2(bx1 + 1), -1, kFineQuads + 1);
    hj0 = clampi(floorDiv2(bz0 + 1), -1, kFineQuads + 1);
    hj1 = clampi(floorDiv2(bz1 + 1), -1, kFineQuads + 1);
  }
  float r00, r10, r01, r11;
  Color c00, c10, c01, c11;
  ringCorner(s->cx, s->cz, &r00, &c00);
  ringCorner(s->cx + 1, s->cz, &r10, &c10);
  ringCorner(s->cx, s->cz + 1, &r01, &c01);
  ringCorner(s->cx + 1, s->cz + 1, &r11, &c11);
  const float inv = 1.0F / static_cast<float>(kFineQuads);
  for (int j = hj0; j <= hj1; j++) {
    for (int i = hi0; i <= hi1; i++) {
      int tx = 2 * i - 1 + kApron, tz = 2 * j - 1 + kApron;
      float h = 0.25F * (s->top[tz][tx] + s->top[tz][tx + 1] + s->top[tz + 1][tx] +
                         s->top[tz + 1][tx + 1]);
      // Seam snap: an edge facing a coarse quad lies on that quad's edge.
      if (i == 0 && !(s->mask & 1) && j >= 0 && j <= kFineQuads) h = r00 + (r01 - r00) * (j * inv);
      if (i == kFineQuads && !(s->mask & 2) && j >= 0 && j <= kFineQuads) h = r10 + (r11 - r10) * (j * inv);
      if (j == 0 && !(s->mask & 4) && i >= 0 && i <= kFineQuads) h = r00 + (r10 - r00) * (i * inv);
      if (j == kFineQuads && !(s->mask & 8) && i >= 0 && i <= kFineQuads) h = r01 + (r11 - r01) * (i * inv);
      s->h[j + 1][i + 1] = h;
    }
  }
  unsigned int t2 = cyc();
  phase[1] += t2 - t1;
  int ci0 = clampi(hi0 - 1, 0, kFineQuads), ci1 = clampi(hi1 + 1, 0, kFineQuads);
  int cj0 = clampi(hj0 - 1, 0, kFineQuads), cj1 = clampi(hj1 + 1, 0, kFineQuads);
  const Terrain::Column* cols = Terrain::chunkColumns(s->cx, s->cz);
  const float d = Terrain::kCell * kFineStep;
  Terrain::Column none;
  none.n = 0;
  for (int j = cj0; j <= cj1; j++) {
    for (int i = ci0; i <= ci1; i++) {
      Color col;
      if (i == 0 && !(s->mask & 1)) {
        col = lerpColor(c00, c01, j * inv);
      } else if (i == kFineQuads && !(s->mask & 2)) {
        col = lerpColor(c10, c11, j * inv);
      } else if (j == 0 && !(s->mask & 4)) {
        col = lerpColor(c00, c10, i * inv);
      } else if (j == kFineQuads && !(s->mask & 8)) {
        col = lerpColor(c01, c11, i * inv);
      } else {
        float dx = (s->h[j + 1][i + 2] - s->h[j + 1][i]) / (2.0F * d);
        float dz = (s->h[j + 2][i + 1] - s->h[j][i + 1]) / (2.0F * d);
        int lx = i * kFineStep < 32 ? i * kFineStep : 31;
        int lz = j * kFineStep < 32 ? j * kFineStep : 31;
        col = matColor(cols ? cols[lz * 32 + lx] : none, shadeOf(dx, dz));
      }
      s->col[j][i] = col;
    }
  }
  unsigned int t3 = cyc();
  phase[2] += t3 - t2;
  int qi0 = clampi(ci0 - 1, 0, kFineQuads - 1), qi1 = clampi(ci1, 0, kFineQuads - 1);
  int qj0 = clampi(cj0 - 1, 0, kFineQuads - 1), qj1 = clampi(cj1, 0, kFineQuads - 1);
  float bx = static_cast<float>(s->cx) * kChunkSize;
  float bz = static_cast<float>(s->cz) * kChunkSize;
  for (int j = qj0; j <= qj1; j++) {
    for (int i = qi0; i <= qi1; i++) {
      float xa = bx + static_cast<float>(i) * d;
      float za = bz + static_cast<float>(j) * d;
      Vec4 p00(xa, s->h[j + 1][i + 1], za);
      Vec4 p10(xa + d, s->h[j + 1][i + 2], za);
      Vec4 p01(xa, s->h[j + 2][i + 1], za + d);
      Vec4 p11(xa + d, s->h[j + 2][i + 2], za + d);
      int k = (j * kFineQuads + i) * 6;
      s->v[k] = p00; s->c[k++] = s->col[j][i];
      s->v[k] = p10; s->c[k++] = s->col[j][i + 1];
      s->v[k] = p11; s->c[k++] = s->col[j + 1][i + 1];
      s->v[k] = p00; s->c[k++] = s->col[j][i];
      s->v[k] = p11; s->c[k++] = s->col[j + 1][i + 1];
      s->v[k] = p01; s->c[k++] = s->col[j + 1][i];
      quadUpdates++;
    }
  }
  phase[3] += cyc() - t3;
}

// A new patch is built over kBuildSlices frames (rows of cells), so a chunk
// coming into reach never costs a whole re-mesh in one frame.
void GroundRenderer::buildSlice(FineSlot* s) {
  const int rows = 32 / kBuildSlices;
  int z0 = s->buildRow * rows - (s->buildRow == 0 ? kApron : 0);
  int z1 = (s->buildRow + 1) * rows - 1 + (s->buildRow == kBuildSlices - 1 ? kApron : 0);
  int box[4] = {-kApron, z0, 31 + kApron, z1};
  updateSlot(s, box, false);
  s->buildRow++;
  if (s->buildRow >= kBuildSlices) {
    s->buildRow = -1;
    remeshes++;
  }
}

void GroundRenderer::draw(Tyra::StaticPipeline* stapip, float focusX, float focusZ) {
  frame++;
  tris = 0;
  remeshes = 0;
  quadUpdates = 0;
  for (int i = 0; i < 4; i++) phase[i] = 0;
  int fcx = static_cast<int>(floorf(focusX / kChunkSize));
  int fcz = static_cast<int>(floorf(focusZ / kChunkSize));

  // 1. Pick the fine chunks: stored, within reach, nearest first. Chunks that
  //    already have a patch keep it; at most one new patch is built a frame
  //    (the coarse quad stands in until then).
  int cxs[64], czs[64];
  int n = Terrain::storedChunks(cxs, czs, 64);
  const float reach = 14.0F;
  int selX[kFineSlots], selZ[kFineSlots];
  FineSlot* selS[kFineSlots];
  int sel = 0;
  bool taken[64] = {};
  bool newBuilt = false;
  for (int pass = 0; pass < n && sel < kFineSlots; pass++) {
    int best = -1;
    float bestD = reach * reach;
    for (int q = 0; q < n; q++) {
      if (taken[q]) continue;
      float mx = (static_cast<float>(cxs[q]) + 0.5F) * kChunkSize - focusX;
      float mz = (static_cast<float>(czs[q]) + 0.5F) * kChunkSize - focusZ;
      float d2 = mx * mx + mz * mz;
      if (d2 <= bestD) {
        bestD = d2;
        best = q;
      }
    }
    if (best < 0) break;
    taken[best] = true;
    FineSlot* s = nullptr;
    for (int i = 0; i < kFineSlots; i++) {
      if (fine[i].valid && fine[i].cx == cxs[best] && fine[i].cz == czs[best]) {
        s = &fine[i];
        break;
      }
    }
    if (s && s->buildRow >= 0) {
      // Still being built a slice a frame: keep it, draw coarse meanwhile.
      s->used = frame;
      if (!newBuilt) {
        newBuilt = true;
        buildSlice(s);
      }
      continue;
    }
    if (!s) {
      if (newBuilt) continue;
      FineSlot* oldest = nullptr;
      for (int i = 0; i < kFineSlots; i++) {
        if (fine[i].used == frame) continue;
        if (!oldest || fine[i].used < oldest->used || !fine[i].valid) {
          oldest = &fine[i];
          if (!fine[i].valid) break;
        }
      }
      if (!oldest) continue;
      s = oldest;
      s->cx = cxs[best];
      s->cz = czs[best];
      s->valid = true;
      s->buildRow = 0;
      s->used = frame;
      newBuilt = true;
      int scratch[4];
      Terrain::takeChunkDirty(s->cx, s->cz, scratch);  // the build covers it
      // Edges facing coarse while building; fixed up when it joins.
      s->mask = 0;
      buildSlice(s);
      continue;
    }
    s->used = frame;
    selX[sel] = cxs[best];
    selZ[sel] = czs[best];
    selS[sel] = s;
    sel++;
  }

  // 2. Mesh (full, seam change, or just the dirty box) and draw.
  for (int k = 0; k < sel; k++) {
    FineSlot* s = selS[k];
    int mask = 0;
    for (int o = 0; o < sel; o++) {
      if (selZ[o] == s->cz && selX[o] == s->cx - 1) mask |= 1;
      if (selZ[o] == s->cz && selX[o] == s->cx + 1) mask |= 2;
      if (selX[o] == s->cx && selZ[o] == s->cz - 1) mask |= 4;
      if (selX[o] == s->cx && selZ[o] == s->cz + 1) mask |= 8;
    }
    int box[4];
    bool dirty = Terrain::takeChunkDirty(s->cx, s->cz, box);
    {
      // A neighbour patch came or went: only that edge's band re-snaps.
      int changed = mask ^ s->mask;
      s->mask = mask;
      if (dirty) updateSlot(s, box, false);
      const int lo = -kApron, hi = 31 + kApron;
      if (changed & 1) { int b[4] = {lo, lo, 1, hi}; updateSlot(s, b, false); }
      if (changed & 2) { int b[4] = {30, lo, hi, hi}; updateSlot(s, b, false); }
      if (changed & 4) { int b[4] = {lo, lo, hi, 1}; updateSlot(s, b, false); }
      if (changed & 8) { int b[4] = {lo, 30, hi, hi}; updateSlot(s, b, false); }
    }
    bag.vertices = s->v;
    colorBag.many = s->c;
    colorBag.single = nullptr;
    bag.count = kFineVerts;
    stapip->core.render(&bag);
    tris += kFineVerts / 3;
  }

  // 3. Coarse ring, minus the fine chunks. The ring lives in a toroidal
  //    list of kRingSlots^2 quads keyed by chunk; a quad is rewritten only
  //    when it changes (enters the window, turns fine or coarse), and quads
  //    that are fine or outside the window are degenerate. Corners missing
  //    from the height cache are filled at most kRingBudget a frame.
  const int lo = -kRing, n2 = 2 * kRing;
  if (fcx != ringFcx || fcz != ringFcz) {
    for (int j = 0; j < kRingSlots; j++) {
      for (int i = 0; i < kRingSlots; i++) {
        int dx = ringQX[j][i] - fcx, dz = ringQZ[j][i] - fcz;
        if (ringQMode[j][i] != 0 && (dx < lo || dx >= lo + n2 || dz < lo || dz >= lo + n2)) {
          writeRingQuad(i, j, ringQX[j][i], ringQZ[j][i], false);
        }
      }
    }
    ringFcx = fcx;
    ringFcz = fcz;
  }
  int budget = kRingBudget;
  for (int j = 0; j < n2; j++) {
    for (int i = 0; i < n2; i++) {
      int cx = fcx + lo + i;
      int cz = fcz + lo + j;
      bool fineHere = false;
      for (int f = 0; f < sel; f++) {
        if (selX[f] == cx && selZ[f] == cz) {
          fineHere = true;
          break;
        }
      }
      int si = ((cx % kRingSlots) + kRingSlots) % kRingSlots;
      int sj = ((cz % kRingSlots) + kRingSlots) % kRingSlots;
      bool want = !fineHere;
      if (want && ringQMode[sj][si] == 1 && ringQX[sj][si] == cx && ringQZ[sj][si] == cz) continue;
      if (!want && (ringQMode[sj][si] == 0 || ringQX[sj][si] != cx || ringQZ[sj][si] != cz)) {
        if (ringQMode[sj][si] != 0) writeRingQuad(si, sj, cx, cz, false);
        continue;
      }
      if (!want) {
        writeRingQuad(si, sj, cx, cz, false);
        continue;
      }
      if (!ringCached(cx, cz) || !ringCached(cx + 1, cz) || !ringCached(cx, cz + 1) ||
          !ringCached(cx + 1, cz + 1)) {
        if (budget <= 0) {
          if (ringQMode[sj][si] != 0) writeRingQuad(si, sj, cx, cz, false);
          continue;
        }
        budget -= 4;
      }
      writeRingQuad(si, sj, cx, cz, true);
    }
  }
  bag.vertices = ringTriV;
  colorBag.many = ringTriC;
  colorBag.single = nullptr;
  bag.count = static_cast<u32>(kRingSlots * kRingSlots * 6);
  stapip->core.render(&bag);
  tris += ringLive * 2;
}

void GroundRenderer::writeRingQuad(int si, int sj, int cx, int cz, bool live) {
  int k = (sj * kRingSlots + si) * 6;
  if (ringQMode[sj][si] == 1) ringLive--;
  ringQX[sj][si] = cx;
  ringQZ[sj][si] = cz;
  ringQMode[sj][si] = live ? 1 : 0;
  float xa = static_cast<float>(cx) * kChunkSize;
  float za = static_cast<float>(cz) * kChunkSize;
  if (!live) {
    // Degenerate: every vertex on one point, nothing reaches the GS.
    Vec4 p(xa, -1000.0F, za);
    for (int q = 0; q < 6; q++) ringTriV[k + q] = p;
    return;
  }
  ringLive++;
  float h00, h10, h01, h11;
  Color a00, a10, a01, a11;
  ringCorner(cx, cz, &h00, &a00);
  ringCorner(cx + 1, cz, &h10, &a10);
  ringCorner(cx, cz + 1, &h01, &a01);
  ringCorner(cx + 1, cz + 1, &h11, &a11);
  Vec4 p00(xa, h00, za), p10(xa + kChunkSize, h10, za);
  Vec4 p01(xa, h01, za + kChunkSize), p11(xa + kChunkSize, h11, za + kChunkSize);
  ringTriV[k] = p00; ringTriC[k++] = a00;
  ringTriV[k] = p10; ringTriC[k++] = a10;
  ringTriV[k] = p11; ringTriC[k++] = a11;
  ringTriV[k] = p00; ringTriC[k++] = a00;
  ringTriV[k] = p11; ringTriC[k++] = a11;
  ringTriV[k] = p01; ringTriC[k++] = a01;
}

}  // namespace Racer
