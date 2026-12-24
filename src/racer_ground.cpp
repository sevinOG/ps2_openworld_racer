#include "racer_ground.hpp"

#include <math.h>
#include <stdio.h>

#include "debug/tyra_prof.hpp"
#include "gfx/racer_gfx.hpp"
#include "gfx/racer_hf.hpp"
#include "racer_profile.hpp"
#include "racer_terrain.hpp"
#include "gfx/racer_sky.hpp"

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
    } else if (t.mat == Terrain::MatRubble) {
      r = 140.0F; g = 132.0F; b = 128.0F;  // ripped rock
    } else if (t.mat == Terrain::MatRock) {
      r = 118.0F; g = 116.0F; b = 128.0F;
    }
    if (t.flags & Terrain::kFlagOiled) {
      // Hydraulic oil soaked in (M9): dark amber-brown.
      r = r * 0.30F + 40.0F; g = g * 0.25F + 26.0F; b = b * 0.20F + 14.0F;
    }
  }
  return Color(r * shade, g * shade, b * shade, 128.0F);
}

#ifndef RACER_TERRAIN_WIRE
// M18: PS2-era lit snow (vertex colour). Sun from the Solid machines'
// direction plus a cool sky fill, so shaded faces go lavender-blue instead
// of grey; untouched steep faces show rock; a per-vertex grain (hash of the
// grid point) breaks up big flat areas like a dithered texture would.
inline unsigned hash2(int x, int z) {
  unsigned h = static_cast<unsigned>(x) * 73856093u ^ static_cast<unsigned>(z) * 19349663u;
  h ^= h >> 13;
  h *= 0x5bd1e995u;
  h ^= h >> 15;
  return h;
}
inline float clamp255(float v) { return v > 255.0F ? 255.0F : (v < 0.0F ? 0.0F : v); }
// V1: grain in -0.5..0.5 from a world grid point. Ring, outer and edit
// corners use it at chunk corners (amplitude kGrainCoarse); fine patches
// add a second, finer octave that fades out toward coarse-facing edges.
inline float grainAt(int gx, int gz) { return static_cast<float>(hash2(gx, gz) & 255) * (1.0F / 255.0F) - 0.5F; }
constexpr float kGrainCoarse = 0.07F;
constexpr float kGrainFine = 0.045F;
// V2 tile-repeat breakup: smooth world-anchored value noise (lattice periods
// 90 and 238 cells, ~11 and ~29 units, not multiples of the 8-unit texture
// tile) added to the vertex light. It is a pure function of the world grid
// point, so every ring, outer and fine/edit corner gets the same value and
// LOD rings cannot seam; fine patches take it at their chunk corners only.
inline float lfLattice(int gx, int gz, float invPeriod, int salt) {
  // Float floor via a positive bias (no integer divide on the EE): grid
  // points stay well inside +-4096 lattice cells.
  float xf = static_cast<float>(gx) * invPeriod + 4096.0F;
  float zf = static_cast<float>(gz) * invPeriod + 4096.0F;
  int xi = static_cast<int>(xf), zi = static_cast<int>(zf);
  float fx = xf - static_cast<float>(xi), fz = zf - static_cast<float>(zi);
  fx = fx * fx * (3.0F - 2.0F * fx);
  fz = fz * fz * (3.0F - 2.0F * fz);
  float a = grainAt(xi + salt, zi), b = grainAt(xi + 1 + salt, zi);
  float c = grainAt(xi + salt, zi + 1), d = grainAt(xi + 1 + salt, zi + 1);
  float top = a + (b - a) * fx;
  return top + ((c + (d - c) * fx) - top) * fz;
}
constexpr float kLowFreqA = 0.10F;
constexpr float kLowFreqB = 0.09F;
constexpr float kLowFreqC = 0.045F;
inline float lowFreqAt(int gx, int gz) {
#ifdef RACER_V2_NO_LF
  (void)gx; (void)gz;
  return 0.0F;
#else
  // Third octave (~5.7 units) sits between the 8-unit texture tile and the
  // vertex grain, so the tile grid is harder to pick out at walking range.
  return kLowFreqA * lfLattice(gx, gz, 1.0F / 90.0F, 40009) +
         kLowFreqB * lfLattice(gx + 25, gz - 47, 1.0F / 238.0F, 90001) +
         kLowFreqC * lfLattice(gx - 13, gz + 61, 1.0F / 47.0F, 13007);
#endif
}
// Coarse grain at a corner: per-vertex hash grain plus the low-frequency term.
inline float grainC(int gx, int gz) { return grainAt(gx, gz) * kGrainCoarse + lowFreqAt(gx, gz); }
// Macro hue, world-anchored like grainC: warm / cool snow patches whose
// lattice (~19 units) is not a multiple of the texture tile. Fine patches
// interpolate the chunk-corner values so LOD rings stay matched.
inline float hueAt(int gx, int gz) {
#ifdef RACER_V2_NO_LF
  (void)gx; (void)gz;
  return 0.0F;
#else
  return lfLattice(gx + 11, gz + 73, 1.0F / 154.0F, 22013);
#endif
}
inline float sat01(float v) { return v < 0.0F ? 0.0F : (v > 1.0F ? 1.0F : v); }
inline float smooth01(float e0, float e1, float x) {
  float t = sat01((x - e0) / (e1 - e0));
  return t * t * (3.0F - 2.0F * t);
}
// Same lighting sun as Sky::kSun* and the sky dome disc.
constexpr float kRockR = 98.0F, kRockG = 104.0F, kRockB = 122.0F;

// Default-on terrain look (not RACER_V3_SHADE / RACER_V2_DIGTINT):
// crisp alpine snow with warm-white sunlit highlights, cool cobalt-blue
// shadows, hemisphere sky/bounce, dark alpine slate on steep cliffs,
// grain, and subtle macro hue. World-anchored so all LOD rings match.
Color litColorG(float r, float g, float b, float dhdx, float dhdz, float grain, float hue,
                bool natural, bool snowy) {
  float nx = -dhdx, ny = 1.0F, nz = -dhdz;
  float inv = 1.0F / sqrtf(nx * nx + ny * ny + nz * nz);
  nx *= inv;
  ny *= inv;
  nz *= inv;
  float ndl = nx * Sky::kSunX + ny * Sky::kSunY + nz * Sky::kSunZ;
  if (snowy) {
    // Untouched snow sheds on steep faces; cut / packed snow shows
    // slate rock on steep banks.
    float steep = sqrtf(dhdx * dhdx + dhdz * dhdz);
    float t = natural ? smooth01(0.64F, 1.16F, steep) : 0.62F * smooth01(0.88F, 1.42F, steep);
    if (t > 0.0F) {
      r += (kRockR - r) * t;
      g += (kRockG - g) * t;
      b += (kRockB - b) * t;
    }
  }
  float wrap = snowy ? 0.28F : 0.16F;
  float sunT = sat01((ndl + wrap) / (1.0F + wrap));
  float sky = 0.5F + 0.5F * ny;
  float bounce = 0.5F - 0.5F * ny;
  float light = 0.35F + 0.49F * sunT + 0.14F * sky + 0.04F * bounce + grain;
  float shadeAmt = 1.0F - sunT;
  // Crisp winter white in sun, cool alpine cobalt in shadow (no beige cast).
  r = r * light * (1.0F + 0.018F * sunT - 0.145F * shadeAmt);
  g = g * light * (1.0F + 0.005F * sunT - 0.045F * shadeAmt);
  b = b * light * (1.0F - 0.014F * sunT + 0.145F * shadeAmt);
  r *= 1.0F + 0.022F * hue;
  g *= 1.0F + 0.006F * hue;
  b *= 1.0F - 0.026F * hue;
  return Color(clamp255(r), clamp255(g), clamp255(b), 128.0F);
}
Color litColor(float r, float g, float b, float dhdx, float dhdz, int gx, int gz, bool natural) {
  return litColorG(r, g, b, dhdx, dhdz, grainC(gx, gz), hueAt(gx, gz), natural, true);
}
Color litNatural(float wx, float wz, float wh, float dhdx, float dhdz, int gx, int gz) {
  float br, bg, bb;
  Terrain::surfaceColor(wx, wz, wh, &br, &bg, &bb);
  return litColor(br, bg, bb, dhdx, dhdz, gx, gz, true);
}
Color matColorLitG(const Terrain::Column& c, float dhdx, float dhdz, float grain, float hue,
                   float wx, float wz, float wh) {
  bool snowy = c.n == 0 || c.s[c.n - 1].mat == Terrain::MatSnow;
  bool natural = snowy && (c.n == 0 || (c.s[c.n - 1].flags & 3) == 0);
  if (natural) {
    float br, bg, bb;
    Terrain::surfaceColor(wx, wz, wh, &br, &bg, &bb);
    return litColorG(br, bg, bb, dhdx, dhdz, grain, hue, true, true);
  }
  Color base = matColor(c, 1.0F);
  return litColorG(base.r, base.g, base.b, dhdx, dhdz, grain, hue, false, snowy);
}
Color matColorLit(const Terrain::Column& c, float dhdx, float dhdz, int gx, int gz,
                  float wx, float wz, float wh) {
  return matColorLitG(c, dhdx, dhdz, grainC(gx, gz), hueAt(gx, gz), wx, wz, wh);
}
#endif

Color lerpColor(const Color& a, const Color& b, float t) {
  return Color(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, 128.0F);
}

// V1: a value on a quad drawn as triangles p00-p10-p11 (u >= v) and
// p00-p11-p01, i.e. exactly what the GS interpolates across a ring quad.
inline float splitLerp(float a00, float a10, float a01, float a11, float u, float v) {
  return u >= v ? a00 + u * (a10 - a00) + v * (a11 - a10) : a00 + v * (a01 - a00) + u * (a11 - a01);
}
inline Color splitColor(const Color& c00, const Color& c10, const Color& c01, const Color& c11, float u, float v) {
  return Color(splitLerp(c00.r, c10.r, c01.r, c11.r, u, v), splitLerp(c00.g, c10.g, c01.g, c11.g, u, v),
               splitLerp(c00.b, c10.b, c01.b, c11.b, u, v), 128.0F);
}
// Fine-patch geomorph band (fine quads) next to a coarse-facing edge.
constexpr int kMorphBand = 4;
// Ring-to-outer geomorph: ring corners this many chunks from the focus
// start blending toward the outer LOD surface, fully on it at kRing.
constexpr int kOuterMorph0 = 11;

inline unsigned int cyc() {
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}
// V1 test timers (cycles this frame): 0 refresh, 1 select, 2 mesh+band+fine draw,
// 3 morph band, 4 ring writes, 5 outer, 6 pack, 7 edit mesh, 8 near.
unsigned int gV1T[9];
#ifdef RACER_V1_TIMERS
#define V1T(k, expr) do { unsigned int v1t0_ = cyc(); expr; gV1T[k] += cyc() - v1t0_; } while (0)
#define V1MARK() cyc()
#define V1ADD(k, t0) (gV1T[k] += cyc() - (t0))
#else
#define V1T(k, expr) do { expr; } while (0)
#define V1MARK() 0u
#define V1ADD(k, t0) ((void)(t0))
#endif
inline int floorDiv2(int v) { return v >= 0 ? v / 2 : -((1 - v) / 2); }
inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

// Terrain edits at coarse distance. The ring and outer corners used the
// generator only, so a trench, pile or slump vanished once its chunk left
// the fine patches (~14 units). A ring corner now samples the live columns
// when all four chunks around it are stored, and the result is kept in a
// world-anchored table of edited corners, so it survives the chunk being
// evicted from the pool (evicted edits are packed and cannot be read).
// Corners not in the table are the generator, as before.
constexpr int kEditCornerSlots = 2048;  // power of two
struct EditCorner {
  int cx, cz;
  float h;
  Color c;
};
EditCorner editCorners[kEditCornerSlots];
int editCornerN = 0;
// Stored chunk versions seen last time, to find chunks edited since.
struct SeenChunk {
  int cx, cz;
  unsigned int ver;
};
constexpr int kSeenChunks = 128;
SeenChunk seenChunks[kSeenChunks];
int seenN = 0;
bool editCornersReady = false;
// Ring corners (and the quads / fine seams / outer corners using them)
// whose edited sample changed since the last refresh.
constexpr int kChangedMax = 512;
int changedX[kChangedMax], changedZ[kChangedMax];
int changedN = 0;
bool changedAll = false;

unsigned cornerHash(int cx, int cz) {
  unsigned h = static_cast<unsigned>(cx) * 73856093u ^ static_cast<unsigned>(cz) * 19349663u;
  h ^= h >> 15;
  return h & (kEditCornerSlots - 1);
}
EditCorner* findEditCorner(int cx, int cz) {
  unsigned i = cornerHash(cx, cz);
  for (int n = 0; n < kEditCornerSlots; n++, i = (i + 1) & (kEditCornerSlots - 1)) {
    EditCorner& e = editCorners[i];
    if (e.cx == 0x7fffffff) return nullptr;
    if (e.cx == cx && e.cz == cz) return &e;
  }
  return nullptr;
}
void putEditCorner(int cx, int cz, float h, const Color& c) {
  unsigned i = cornerHash(cx, cz);
  for (int n = 0; n < kEditCornerSlots; n++, i = (i + 1) & (kEditCornerSlots - 1)) {
    EditCorner& e = editCorners[i];
    if (e.cx == 0x7fffffff || (e.cx == cx && e.cz == cz)) {
      if (e.cx == 0x7fffffff) editCornerN++;
      e.cx = cx;
      e.cz = cz;
      e.h = h;
      e.c = c;
      return;
    }
  }
}
// Drop an entry (back-shift the following entries of its probe run).
void dropEditCorner(int cx, int cz) {
  EditCorner* f = findEditCorner(cx, cz);
  if (!f) return;
  unsigned mask = kEditCornerSlots - 1;
  unsigned i = static_cast<unsigned>(f - editCorners);
  unsigned j = i;
  for (;;) {
    j = (j + 1) & mask;
    if (editCorners[j].cx == 0x7fffffff) break;
    unsigned k = cornerHash(editCorners[j].cx, editCorners[j].cz);
    bool movable = (i <= j) ? (k <= i || k > j) : (k <= i && k > j);
    if (movable) {
      editCorners[i] = editCorners[j];
      i = j;
    }
  }
  editCorners[i].cx = 0x7fffffff;
  editCornerN--;
}

// Edited chunk interiors. Chunk-corner samples alone miss a trench or pile
// that lies inside a chunk, and a coarse quad has one colour per corner, so
// the brown floor of a cut faded out. Each edited chunk keeps a 5x5 grid
// (one vertex every 8 cells, 0.98 units): heights and lit material colours
// sampled from the live columns while the chunk is stored, kept after it is
// evicted. A coarse ring quad of an edited chunk, and an outer quad (2x2
// chunks) that holds one, is drawn from these grids instead of its flat
// quad. Grid points on a chunk edge shared with a quad that is not drawn
// from a grid are put on that quad's straight edge, so no T-junction crack
// opens; edges between two grid quads use the same samples on both sides.
float editCellTop(int ix, int iz, const Terrain::Column** col);
constexpr int kEditChunkSlots = 512;  // power of two
constexpr int kGrid = 4;              // subdivisions per chunk side
struct EditChunk {
  int cx, cz;
  float h[3][3];   // interior points [j-1][i-1]
  Color c[3][3];
  float eh[4][3];  // edge points: 0 z- edge, 1 z+ edge, 2 x- edge, 3 x+ edge
  Color ec[4][3];
};
EditChunk editChunks[kEditChunkSlots];
int editChunkN = 0;
bool editChunksReady = false;
bool editSetChanged = false;  // a chunk became edited or stopped being edited
bool editSetOuter = false;    // V1: ...and it is near or in the outer LOD
int editChunksDrawn = 0;
// Grid vertices of the edited-chunk mesh, kept per chunk so a rebuild
// (focus moved, a patch came or went) recomputes only chunks whose inputs
// changed. Key: chunk, lod and which neighbours show an edited profile.
// Edits and corner changes drop the entries around them (box below).
constexpr int kGridCache = 256;  // power of two; 4-way (slot..slot+3)
struct GridCacheEntry {
  int cx, cz;
  unsigned key;  // lod | neighbour bits << 1; 0xffffffff = empty
  bool stale;    // inputs changed: recomputed when the per-build budget allows
  float y[5][5];
  Color c[5][5];
};
GridCacheEntry gridCache[kGridCache];
bool gridCacheReady = false;
int invX0 = 0x7fffffff, invX1 = -0x7fffffff, invZ0 = 0x7fffffff, invZ1 = -0x7fffffff;
bool invAll = false;
// Stale grids recomputed per mesh build; the rest wait (showing the
// previous sample) for the next build, so one edit burst cannot stack up.
constexpr int kStaleBudget = 6;
int staleLeft = 0;
bool staleWaiting = false;
void noteInv(int cx, int cz) {
  if (cx < invX0) invX0 = cx;
  if (cx > invX1) invX1 = cx;
  if (cz < invZ0) invZ0 = cz;
  if (cz > invZ1) invZ1 = cz;
}
unsigned gridCacheSlot(int cx, int cz, int lod) {
  unsigned h = static_cast<unsigned>(cx) * 73856093u ^ static_cast<unsigned>(cz) * 19349663u ^
               static_cast<unsigned>(lod) * 83492791u;
  h ^= h >> 11;
  return h & (kGridCache - 1);
}
// Drop cached grids near the edits and corner changes noted since the last
// call (2 chunks margin: outer quad corners sit up to 2 chunks away).
void applyGridInv() {
  if (!gridCacheReady) {
    for (int k = 0; k < kGridCache; k++) gridCache[k].key = 0xffffffffu;
    gridCacheReady = true;
  }
  if (!invAll && invX0 > invX1) return;
  for (int k = 0; k < kGridCache; k++) {
    GridCacheEntry& g = gridCache[k];
    if (g.key == 0xffffffffu) continue;
    if (invAll || (g.cx >= invX0 - 2 && g.cx <= invX1 + 2 && g.cz >= invZ0 - 2 && g.cz <= invZ1 + 2))
      g.stale = true;
  }
  invX0 = invZ0 = 0x7fffffff;
  invX1 = invZ1 = -0x7fffffff;
  invAll = false;
}

unsigned chunkHash(int cx, int cz) {
  unsigned h = static_cast<unsigned>(cx) * 83492791u ^ static_cast<unsigned>(cz) * 2971215073u;
  h ^= h >> 13;
  return h & (kEditChunkSlots - 1);
}
EditChunk* findEditChunk(int cx, int cz) {
  if (editChunkN == 0) return nullptr;
  unsigned i = chunkHash(cx, cz);
  for (int n = 0; n < kEditChunkSlots; n++, i = (i + 1) & (kEditChunkSlots - 1)) {
    EditChunk& e = editChunks[i];
    if (e.cx == 0x7fffffff) return nullptr;
    if (e.cx == cx && e.cz == cz) return &e;
  }
  return nullptr;
}
EditChunk* putEditChunk(int cx, int cz) {
  unsigned i = chunkHash(cx, cz);
  for (int n = 0; n < kEditChunkSlots; n++, i = (i + 1) & (kEditChunkSlots - 1)) {
    EditChunk& e = editChunks[i];
    if (e.cx == cx && e.cz == cz) return &e;
    if (e.cx == 0x7fffffff) {
      if (editChunkN >= kEditChunkSlots - 32) return nullptr;
      editChunkN++;
      e.cx = cx;
      e.cz = cz;
      return &e;
    }
  }
  return nullptr;
}
void dropEditChunk(int cx, int cz) {
  EditChunk* f = findEditChunk(cx, cz);
  if (!f) return;
  unsigned mask = kEditChunkSlots - 1;
  unsigned i = static_cast<unsigned>(f - editChunks);
  unsigned j = i;
  for (;;) {
    j = (j + 1) & mask;
    if (editChunks[j].cx == 0x7fffffff) break;
    unsigned k = chunkHash(editChunks[j].cx, editChunks[j].cz);
    bool movable = (i <= j) ? (k <= i || k > j) : (k <= i && k > j);
    if (movable) {
      editChunks[i] = editChunks[j];
      i = j;
    }
  }
  editChunks[i].cx = 0x7fffffff;
  editChunkN--;
}

// Live top, material and "edited" flag at grid point (gx, gz) in cells
// (a cell corner: mean of the four cells around it, as the fine corners).
struct GridSample {
  float h;
  const Terrain::Column* col;
  bool edited;
};
GridSample sampleGridPoint(int gx, int gz) {
  const Terrain::Column* cols[4];
  float t[4];
  t[0] = editCellTop(gx - 1, gz - 1, &cols[0]);
  t[1] = editCellTop(gx, gz - 1, &cols[1]);
  t[2] = editCellTop(gx - 1, gz, &cols[2]);
  t[3] = editCellTop(gx, gz, &cols[3]);
  GridSample s;
  s.h = 0.25F * (t[0] + t[1] + t[2] + t[3]);
  s.col = nullptr;
  s.edited = false;
  // Prefer a disturbed / non-snow cell for the colour, so a brown trench
  // floor colours the point even when a neighbour cell is still snow.
  for (int k = 0; k < 4; k++) {
    const Terrain::Column* c = cols[k];
    if (!c) continue;
    if (!s.col) s.col = c;
    if (c->n > 0) {
      const Terrain::Span& top = c->s[c->n - 1];
      if (top.mat != Terrain::MatSnow || (top.flags & 3) || (top.flags & Terrain::kFlagOiled)) {
        s.col = c;
        s.edited = true;
        break;
      }
    }
  }
  float hg = Terrain::generatorCached(static_cast<float>(gx) * Terrain::kCell,
                                      static_cast<float>(gz) * Terrain::kCell);
  if (fabsf(s.h - hg) > 0.01F) s.edited = true;
  return s;
}

Color gridColour(const GridSample& s, int gx, int gz) {
  const Terrain::Column* tmp;
  const float d = 4.0F * Terrain::kCell;
  float dx = (editCellTop(gx + 2, gz, &tmp) - editCellTop(gx - 2, gz, &tmp)) / d;
  float dz = (editCellTop(gx, gz + 2, &tmp) - editCellTop(gx, gz - 2, &tmp)) / d;
#ifndef RACER_TERRAIN_WIRE
  float wx = static_cast<float>(gx) * Terrain::kCell;
  float wz = static_cast<float>(gz) * Terrain::kCell;
  if (s.col) return matColorLit(*s.col, dx, dz, gx, gz, wx, wz, s.h);
  return litNatural(wx, wz, s.h, dx, dz, gx, gz);
#else
  float sh = shadeOf(dx, dz);
  if (s.col) return matColor(*s.col, sh);
  return Color(kSnowR * sh, kSnowG * sh, kSnowB * sh, 128.0F);
#endif
}
}  // namespace

void GroundRenderer::init() {
  model = Tyra::M4x4::Identity;
  info.model = &model;
  info.shadingType = Tyra::TyraShadingGouraud;
  info.blendingEnabled = false;
  info.fullClipChecks = false;
  info.frustumCulling = Tyra::PipelineInfoBagFrustumCulling_None;
  quadInfo = info;
  quadInfo.quadInput = kQV == 4;
  bag.info = &info;
  bag.color = &colorBag;
  bag.texture = nullptr;
  bag.lighting = nullptr;
  for (int j = 0; j < kOuterCache; j++) {
    for (int i = 0; i < kOuterCache; i++) outerKeyX[j][i] = 0x7fffffff;
  }
  for (int i = 0; i < kFineSlots; i++) {
    fine[i].cx = 0x7fffffff;
    fine[i].valid = false;
    fine[i].buildRow = -1;
    fine[i].used = 0;
    fine[i].mask = -1;
    fine[i].detailQuads = 0;
    fine[i].detailVerts = 0;
    fine[i].detailStale = false;
    fine[i].staleSince = 0;
    fine[i].dbuf = -1;
    pendingDetailQuads[i] = 0;
    fine[i].chainDirty = false;
    fine[i].chain = nullptr;
    for (int a = 0; a < kFineQuads; a++) {
      for (int b = 0; b < kFineQuads; b++) {
        fine[i].detail[a][b] = 0;
        pendingDetail[i][a][b] = 0;
#ifdef RACER_HF
        fine[i].hfMask[a * kFineQuads + b] = 0;
#endif
      }
    }
  }
  for (int i = 0; i < kDetailBufs; i++) {
    dbufs[i].owner = nullptr;
    dbufs[i].chain = nullptr;
    dbufs[i].chainDirty = false;
  }
  for (int j = 0; j < kRingCache; j++) {
    for (int i = 0; i < kRingCache; i++) {
      ringKeyX[j][i] = 0x7fffffff;
      ringKeyZ[j][i] = 0x7fffffff;
    }
  }
  ringLive = 0;
  ringTileDirtyMask = 0xFFFFu;
  ringTileUrgentMask = 0xFFFFu;
  for (int g = 0; g < kGroups; g++) {
    ringTileTx[g] = 0x7fffffff;
    ringTileTz[g] = 0x7fffffff;
    ringPackN[g] = 0;
  }
  moveDx = 0;
  moveDz = 0;
  moveHold = 0;
  outerBootDone = false;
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


namespace {
// Top and material column of cell (ix, iz): the stored column if its chunk
// is stored, else the generator.
float editCellTop(int ix, int iz, const Terrain::Column** col) {
  const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
  float t = c ? Terrain::columnTop(*c) : -1000.0F;
  if (t < -500.0F) {
    c = nullptr;
    t = Terrain::generatedCell(ix, iz);
  }
  *col = c;
  return t;
}
bool chunkStored(int cx, int cz) { return Terrain::chunkColumns(cx, cz) != nullptr; }
}  // namespace

// Resample ring corner (cx, cz) from the live columns (all four chunks
// around it stored). Updates the edited-corner table; records a change.
void GroundRenderer::refreshEditCorner(int cx, int cz) {
  if (!chunkStored(cx - 1, cz - 1) || !chunkStored(cx, cz - 1) || !chunkStored(cx - 1, cz) ||
      !chunkStored(cx, cz)) {
    return;
  }
  const int gx = cx << Terrain::kChunkShift, gz = cz << Terrain::kChunkShift;
  const Terrain::Column* cols[4];
  float t00 = editCellTop(gx - 1, gz - 1, &cols[0]);
  float t10 = editCellTop(gx, gz - 1, &cols[1]);
  float t01 = editCellTop(gx - 1, gz, &cols[2]);
  float t11 = editCellTop(gx, gz, &cols[3]);
  float h = 0.25F * (t00 + t10 + t01 + t11);
  float x = static_cast<float>(cx) * kChunkSize;
  float z = static_cast<float>(cz) * kChunkSize;
  const float e = kChunkSize;
  float hg = Terrain::generatorCached(x, z);
  // Material: the first stored of the four cells (same pick as the fine
  // patch corner colours use for their cell).
  const Terrain::Column* mc = nullptr;
  for (int k = 0; k < 4 && !mc; k++) mc = cols[k];
  bool edited = fabsf(h - hg) > 0.004F;
  if (mc && mc->n > 0) {
    const Terrain::Span& t = mc->s[mc->n - 1];
    if (t.mat != Terrain::MatSnow || (t.flags & 3) || (t.flags & Terrain::kFlagOiled)) edited = true;
  }
  EditCorner* old = findEditCorner(cx, cz);
  if (!edited) {
    if (!old) return;
    dropEditCorner(cx, cz);
  } else {
    float dx, dz;
    if (mc) {
      // Slope from the cells around the corner, as the fine patches do.
      const Terrain::Column* tmp;
      float xa = editCellTop(gx + 1, gz, &tmp), xb = editCellTop(gx - 2, gz, &tmp);
      float za = editCellTop(gx, gz + 1, &tmp), zb = editCellTop(gx, gz - 2, &tmp);
      const float d = 3.0F * Terrain::kCell;
      dx = (xa - xb) / d;
      dz = (za - zb) / d;
    } else {
      dx = (Terrain::generatorCached(x + e, z) - Terrain::generatorCached(x - e, z)) / (2.0F * e);
      dz = (Terrain::generatorCached(x, z + e) - Terrain::generatorCached(x, z - e)) / (2.0F * e);
    }
    Color c;
#ifndef RACER_TERRAIN_WIRE
    if (mc) {
      c = matColorLit(*mc, dx, dz, cx * 16, cz * 16, x, z, h);
    } else {
      c = litNatural(x, z, h, dx, dz, cx * 16, cz * 16);
    }
#else
    float s = shadeOf(dx, dz);
    if (mc) {
      c = matColor(*mc, s);
    } else {
      c = Color(kSnowR * s, kSnowG * s, kSnowB * s, 128.0F);
    }
#endif
    if (old && fabsf(old->h - h) < 0.002F && fabsf(old->c.r - c.r) < 0.5F &&
        fabsf(old->c.g - c.g) < 0.5F && fabsf(old->c.b - c.b) < 0.5F) {
      return;
    }
    if (!old && editCornerN >= kEditCornerSlots - 64) return;
    putEditCorner(cx, cz, h, c);
  }
  noteInv(cx, cz);
  if (changedN < kChangedMax) {
    changedX[changedN] = cx;
    changedZ[changedN] = cz;
    changedN++;
  } else {
    changedAll = true;
    invAll = true;
  }
  // Drop the cached ring / outer corners so they pick up the new sample.
  int i = cx & (kRingCache - 1), j = cz & (kRingCache - 1);
  if (ringKeyX[j][i] == cx && ringKeyZ[j][i] == cz) ringKeyX[j][i] = 0x7fffffff;
  if ((cx & 1) == 0 && (cz & 1) == 0) {
    int ox = cx >> 1, oz = cz >> 1;
    int oi = ox & (kOuterCache - 1), oj = oz & (kOuterCache - 1);
    if (outerKeyX[oj][oi] == ox) outerKeyX[oj][oi] = 0x7fffffff;
  }
}


// Once a frame: stored chunks whose version changed (edited, or newly
// stored / restored) resample the ring corners their cells can touch.
void GroundRenderer::refreshEditedCorners() {
  if (!editCornersReady) {
    for (int i = 0; i < kEditCornerSlots; i++) editCorners[i].cx = 0x7fffffff;
    editCornersReady = true;
  }
  changedN = 0;
  changedAll = false;
  int cxs[64], czs[64];
  int n = Terrain::storedChunks(cxs, czs, 64);
  // V1/P1: resample at most one changed coarse chunk every 2 frames (slump
  // keeps bumping versions). A chunk whose fine patch just left is done at
  // once, so its edits never vanish for a frame.
  // Round robin from a rotating start, so a chunk that keeps changing
  // (slump next to the machine) cannot starve the others: every changed
  // coarse chunk is resampled within a few frames. One every 2 frames.
  int throttleLeft = (frame & 1) == 0 ? 1 : 0;
  const int rr = n > 0 ? static_cast<int>(frame % static_cast<unsigned>(n)) : 0;
  SeenChunk next[kSeenChunks];
  int nextN = 0;
  for (int qq = 0; qq < n; qq++) {
    const int q = (qq + rr) % n;
    unsigned int v = Terrain::chunkVersion(cxs[q], czs[q]);
    bool changed = true;
    for (int k = 0; k < seenN; k++) {
      if (seenChunks[k].cx == cxs[q] && seenChunks[k].cz == czs[q]) {
        changed = seenChunks[k].ver != v;
        break;
      }
    }
    // A chunk drawn as a fine patch shows its edits there already; its
    // grid and corners are resampled once it turns coarse (its old version
    // is kept, so it still reads as changed then). Saves the resample on
    // every frame of digging.
    bool defer = false;
    if (changed) {
      for (int f = 0; f < kFineSlots; f++) {
        if (fine[f].valid && fine[f].cx == cxs[q] && fine[f].cz == czs[q] && fine[f].used + 1 >= frame) {
          defer = true;
          break;
        }
      }
    }
    if (nextN < kSeenChunks) {
      next[nextN].cx = cxs[q];
      next[nextN].cz = czs[q];
      next[nextN].ver = v;
      if (defer) {
        next[nextN].ver = v + 1;
        for (int k = 0; k < seenN; k++) {
          if (seenChunks[k].cx == cxs[q] && seenChunks[k].cz == czs[q]) {
            next[nextN].ver = seenChunks[k].ver;
            break;
          }
        }
      }
      nextN++;
    }
    if (changed && !defer) {
      bool justLeft = false;
      for (int f = 0; f < kFineSlots; f++) {
        if (fine[f].valid && fine[f].cx == cxs[q] && fine[f].cz == czs[q] && fine[f].used + 8 >= frame) {
          justLeft = true;
          break;
        }
      }
      if (!justLeft && findEditChunk(cxs[q], czs[q])) {
        if (throttleLeft > 0) {
          throttleLeft--;
        } else {
          defer = true;  // keep the old version: still reads as changed
          if (nextN > 0 && next[nextN - 1].cx == cxs[q] && next[nextN - 1].cz == czs[q]) {
            next[nextN - 1].ver = v + 1;
            for (int k = 0; k < seenN; k++) {
              if (seenChunks[k].cx == cxs[q] && seenChunks[k].cz == czs[q]) {
                next[nextN - 1].ver = seenChunks[k].ver;
                break;
              }
            }
          }
        }
      }
    }
    if (!changed || defer) continue;
    refreshEditChunk(cxs[q], czs[q]);
    // Corners from chunk corner -1 to +2: the apron reaches neighbours.
    for (int dz = -1; dz <= 2; dz++) {
      for (int dx = -1; dx <= 2; dx++) {
        refreshEditCorner(cxs[q] + dx, czs[q] + dz);
      }
    }
  }
  for (int k = 0; k < nextN; k++) seenChunks[k] = next[k];
  seenN = nextN;
}

// V1: an edit-set change inside the ring (e.g. tracks left behind as the
// machine drives off) only needs a ring repack; the outer LOD skips the
// whole inner area, so it is rebuilt only for chunks near or past its edge.
void GroundRenderer::noteEditSetOuter(int cx, int cz) {
  if (editFcx == 0x7fffffff) {
    editSetOuter = true;
    return;
  }
  int dx = cx - editFcx, dz = cz - editFcz;
  const int lim = kRing - 3;
  if (dx < -lim || dx > lim || dz < -lim || dz > lim) editSetOuter = true;
}

// Resample edited chunk (cx, cz) from its live columns (chunk stored).
void GroundRenderer::refreshEditChunk(int cx, int cz) {
  if (!chunkStored(cx, cz)) return;
  if (!editChunksReady) {
    for (int i = 0; i < kEditChunkSlots; i++) editChunks[i].cx = 0x7fffffff;
    editChunksReady = true;
  }
  const int step = Terrain::kChunkCells / kGrid;
  const int bx = cx << Terrain::kChunkShift, bz = cz << Terrain::kChunkShift;
  GridSample sm[5][5];
  bool edited = false;
  for (int j = 0; j <= kGrid; j++) {
    for (int i = 0; i <= kGrid; i++) {
      sm[j][i] = sampleGridPoint(bx + i * step, bz + j * step);
      if (sm[j][i].edited) edited = true;
    }
  }
  EditChunk* old = findEditChunk(cx, cz);
  if (!edited) {
    if (old) {
      dropEditChunk(cx, cz);
      editSetChanged = true;
      noteEditSetOuter(cx, cz);
      noteInv(cx, cz);
    }
    return;
  }
  EditChunk* e = old ? old : putEditChunk(cx, cz);
  if (!e) return;
  if (!old) {
    editSetChanged = true;
    noteEditSetOuter(cx, cz);
  }
  for (int j = 1; j < kGrid; j++) {
    for (int i = 1; i < kGrid; i++) {
      e->h[j - 1][i - 1] = sm[j][i].h;
      e->c[j - 1][i - 1] = gridColour(sm[j][i], bx + i * step, bz + j * step);
    }
  }
  for (int k = 1; k < kGrid; k++) {
    e->eh[0][k - 1] = sm[0][k].h;
    e->ec[0][k - 1] = gridColour(sm[0][k], bx + k * step, bz);
    e->eh[1][k - 1] = sm[kGrid][k].h;
    e->ec[1][k - 1] = gridColour(sm[kGrid][k], bx + k * step, bz + Terrain::kChunkCells);
    e->eh[2][k - 1] = sm[k][0].h;
    e->ec[2][k - 1] = gridColour(sm[k][0], bx, bz + k * step);
    e->eh[3][k - 1] = sm[k][kGrid].h;
    e->ec[3][k - 1] = gridColour(sm[k][kGrid], bx + Terrain::kChunkCells, bz + k * step);
  }
  editDetailDirty = true;
  noteInv(cx, cz);
}

namespace {

inline Color mixC(const Color& a, const Color& b, float t) {
  return Color(a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, 128.0F);
}
// Point on the split of quad p00-p10-p11 / p00-p11-p01 (diagonal p00-p11),
// the triangulation writeRingQuad and buildOuter use.
void planeAt(const GroundRenderer::GV& p00, const GroundRenderer::GV& p10, const GroundRenderer::GV& p01, const GroundRenderer::GV& p11, float u, float v,
             GroundRenderer::GV* o) {
  o->x = p00.x + u * (p10.x - p00.x);
  o->z = p00.z + v * (p01.z - p00.z);
  if (u >= v) {
    o->y = p00.y + u * (p10.y - p00.y) + v * (p11.y - p10.y);
    o->c = mixC(mixC(p00.c, p10.c, u), p11.c, v);
  } else {
    o->y = p00.y + v * (p01.y - p00.y) + u * (p11.y - p01.y);
    o->c = mixC(mixC(p00.c, p01.c, v), p11.c, u);
  }
}
}  // namespace

// Grid vertex (i, j) of chunk (cx, cz) for the ring (lod 0) or the outer
// LOD (lod 1). Corners come from ringCorner (edited corners included).
void GroundRenderer::editGridVertex(int cx, int cz, int i, int j, int lod, GroundRenderer::GV* o) {
  const float s = kChunkSize / static_cast<float>(kGrid);
  o->x = static_cast<float>(cx) * kChunkSize + static_cast<float>(i) * s;
  o->z = static_cast<float>(cz) * kChunkSize + static_cast<float>(j) * s;
  const bool ci = (i == 0 || i == kGrid), cj = (j == 0 || j == kGrid);
  if (ci && cj) {
    ringCorner(cx + i / kGrid, cz + j / kGrid, &o->y, &o->c);
    return;
  }
  EditChunk* e = findEditChunk(cx, cz);
  if (!ci && !cj) {
    if (e) {
      o->y = e->h[j - 1][i - 1];
      o->c = e->c[j - 1][i - 1];
      return;
    }
  } else {
    // Edge point. Shared with a grid-drawn neighbour: use the sample.
    int nx = cx, nz = cz;
    int edge;
    if (j == 0) { nz = cz - 1; edge = 0; }
    else if (j == kGrid) { nz = cz + 1; edge = 1; }
    else if (i == 0) { nx = cx - 1; edge = 2; }
    else { nx = cx + 1; edge = 3; }
    bool nbGrid = gvNbValid ? gvNb[edge] : editProfileSide(nx, nz);
    if (nbGrid || !e) {
      if (e) {
        int k = (edge < 2 ? i : j) - 1;
        o->y = e->eh[edge][k];
        o->c = e->ec[edge][k];
        return;
      }
    }
    if (e && lod == 0) {
      // Neighbour is a flat coarse quad (or fine, whose edge snaps to the
      // coarse edge): put the point on the straight edge between corners.
      float h0, h1;
      Color c0, c1;
      if (edge < 2) {
        int cjz = cz + (edge == 1 ? 1 : 0);
        ringCorner(cx, cjz, &h0, &c0);
        ringCorner(cx + 1, cjz, &h1, &c1);
      } else {
        int cix = cx + (edge == 3 ? 1 : 0);
        ringCorner(cix, cz, &h0, &c0);
        ringCorner(cix, cz + 1, &h1, &c1);
      }
      float t = static_cast<float>(edge < 2 ? i : j) / static_cast<float>(kGrid);
      o->y = h0 + (h1 - h0) * t;
      o->c = mixC(c0, c1, t);
      return;
    }
    if (e && lod == 1) {
      // Neighbour outer quad is flat: snap to that outer quad's edge,
      // unless this edge is inside its own outer quad.
      int ox = floorDiv2(cx), oz = floorDiv2(cz);
      int nox = floorDiv2(nx), noz = floorDiv2(nz);
      int k = (edge < 2 ? i : j) - 1;
      if (nox == ox && noz == oz) {
        o->y = e->eh[edge][k];
        o->c = e->ec[edge][k];
        return;
      }
      GroundRenderer::GV q00, q10, q01, q11;
      outerQuadCorners(ox, oz, &q00, &q10, &q01, &q11);
      float u = (o->x - q00.x) / (2.0F * kChunkSize);
      float v = (o->z - q00.z) / (2.0F * kChunkSize);
      planeAt(q00, q10, q01, q11, u, v, o);
      return;
    }
  }
  // Unedited chunk (drawn as part of a replaced outer quad), or an edge
  // without data: the flat coarse quad's plane.
  GroundRenderer::GV q00, q10, q01, q11;
  float h;
  ringCorner(cx, cz, &h, &q00.c); q00.y = h;
  ringCorner(cx + 1, cz, &h, &q10.c); q10.y = h;
  ringCorner(cx, cz + 1, &h, &q01.c); q01.y = h;
  ringCorner(cx + 1, cz + 1, &h, &q11.c); q11.y = h;
  q00.x = q01.x = static_cast<float>(cx) * kChunkSize;
  q10.x = q11.x = q00.x + kChunkSize;
  q00.z = q10.z = static_cast<float>(cz) * kChunkSize;
  q01.z = q11.z = q00.z + kChunkSize;
  planeAt(q00, q10, q01, q11, static_cast<float>(i) / kGrid, static_cast<float>(j) / kGrid, o);
}

bool GroundRenderer::editChunkDrawnRing(int cx, int cz) const {
  if (!findEditChunk(cx, cz)) return false;
  int si = ((cx % kRingSlots) + kRingSlots) % kRingSlots;
  int sj = ((cz % kRingSlots) + kRingSlots) % kRingSlots;
  return ringQMode[sj][si] == 1 && ringQX[sj][si] == cx && ringQZ[sj][si] == cz;
}

void GroundRenderer::outerQuadCorners(int ox, int oz, GroundRenderer::GV* q00, GV* q10, GV* q01, GV* q11) {
  int budget = 1000;
  const float e = 2.0F * kChunkSize;
  constexpr float kSink = 0.08F;
  float xa = static_cast<float>(ox) * e, za = static_cast<float>(oz) * e;
  outerCorner(ox, oz, &budget, &q00->y, &q00->c);
  outerCorner(ox + 1, oz, &budget, &q10->y, &q10->c);
  outerCorner(ox, oz + 1, &budget, &q01->y, &q01->c);
  outerCorner(ox + 1, oz + 1, &budget, &q11->y, &q11->c);
  q00->y -= kSink; q10->y -= kSink; q01->y -= kSink; q11->y -= kSink;
  q00->x = q01->x = xa; q10->x = q11->x = xa + e;
  q00->z = q10->z = za; q01->z = q11->z = za + e;
}

// Outer quad (ox, oz) is drawn from grids when it holds an edited chunk and
// is not (fully) inside the ring window, as buildOuter decides.
bool GroundRenderer::editOuterDrawn(int ox, int oz) const {
  int cx0 = ox * 2, cz0 = oz * 2;
  const int in0x = editFcx - kRing + 1, in1x = editFcx + kRing - 1;
  const int in0z = editFcz - kRing + 1, in1z = editFcz + kRing - 1;
  if (cx0 >= in0x && cx0 + 1 < in1x && cz0 >= in0z && cz0 + 1 < in1z) return false;
  for (int dz = 0; dz < 2; dz++)
    for (int dx = 0; dx < 2; dx++)
      if (findEditChunk(cx0 + dx, cz0 + dz)) return true;
  return false;
}

void GroundRenderer::emitEditChunk(int cx, int cz, int lod) {
  if (editDetailN + kGrid * kGrid * 6 > kEditDetailVerts) return;
  GroundRenderer::GV g[kGrid + 1][kGrid + 1];
  const unsigned key = static_cast<unsigned>(lod) | (editProfileSide(cx, cz - 1) ? 2u : 0u) |
                       (editProfileSide(cx, cz + 1) ? 4u : 0u) | (editProfileSide(cx - 1, cz) ? 8u : 0u) |
                       (editProfileSide(cx + 1, cz) ? 16u : 0u);
  // Look in the 4 slots from the hashed one; on a miss take an empty one,
  // else a rotating victim.
  static unsigned victim = 0;
  const unsigned slot0 = gridCacheSlot(cx, cz, lod);
  GridCacheEntry* pick = nullptr;
  for (unsigned w = 0; w < 4 && !pick; w++) {
    GridCacheEntry& t = gridCache[(slot0 + w) & (kGridCache - 1)];
    if (t.key != 0xffffffffu && t.cx == cx && t.cz == cz && (t.key & 1u) == static_cast<unsigned>(lod)) pick = &t;
  }
  for (unsigned w = 0; w < 4 && !pick; w++) {
    GridCacheEntry& t = gridCache[(slot0 + w) & (kGridCache - 1)];
    if (t.key == 0xffffffffu) pick = &t;
  }
  if (!pick) pick = &gridCache[(slot0 + (victim++ & 3u)) & (kGridCache - 1)];
  GridCacheEntry& ce = *pick;
  const float s = kChunkSize / static_cast<float>(kGrid);
  bool hit = ce.key == key && ce.cx == cx && ce.cz == cz;
  if (hit && ce.stale) {
    if (staleLeft > 0) {
      staleLeft--;
      hit = false;
    } else {
      staleWaiting = true;
    }
  }
  if (hit) {
    for (int j = 0; j <= kGrid; j++) {
      for (int i = 0; i <= kGrid; i++) {
        g[j][i].x = static_cast<float>(cx) * kChunkSize + static_cast<float>(i) * s;
        g[j][i].z = static_cast<float>(cz) * kChunkSize + static_cast<float>(j) * s;
        g[j][i].y = ce.y[j][i];
        g[j][i].c = ce.c[j][i];
      }
    }
  } else if (!findEditChunk(cx, cz)) {
    // Unedited chunk of a replaced outer quad: the flat quad's plane.
    GroundRenderer::GV q00, q10, q01, q11;
    float h;
    ringCorner(cx, cz, &h, &q00.c); q00.y = h;
    ringCorner(cx + 1, cz, &h, &q10.c); q10.y = h;
    ringCorner(cx, cz + 1, &h, &q01.c); q01.y = h;
    ringCorner(cx + 1, cz + 1, &h, &q11.c); q11.y = h;
    q00.x = q01.x = static_cast<float>(cx) * kChunkSize;
    q10.x = q11.x = q00.x + kChunkSize;
    q00.z = q10.z = static_cast<float>(cz) * kChunkSize;
    q01.z = q11.z = q00.z + kChunkSize;
    for (int j = 0; j <= kGrid; j++) {
      for (int i = 0; i <= kGrid; i++) {
        planeAt(q00, q10, q01, q11, static_cast<float>(i) / kGrid, static_cast<float>(j) / kGrid, &g[j][i]);
        ce.y[j][i] = g[j][i].y;
        ce.c[j][i] = g[j][i].c;
      }
    }
    ce.cx = cx;
    ce.cz = cz;
    ce.key = key;
    ce.stale = false;
  } else {
    gvNbValid = true;
    gvNb[0] = (key & 2u) != 0;
    gvNb[1] = (key & 4u) != 0;
    gvNb[2] = (key & 8u) != 0;
    gvNb[3] = (key & 16u) != 0;
    for (int j = 0; j <= kGrid; j++) {
      for (int i = 0; i <= kGrid; i++) {
        editGridVertex(cx, cz, i, j, lod, &g[j][i]);
        ce.y[j][i] = g[j][i].y;
        ce.c[j][i] = g[j][i].c;
      }
    }
    gvNbValid = false;
    ce.cx = cx;
    ce.cz = cz;
    ce.key = key;
    ce.stale = false;
  }
  const float sink = lod == 1 ? 0.08F : 0.0F;
  auto put = [&](const GroundRenderer::GV& p) {
    editDetailV[editDetailN] = Vec4(p.x, p.y - sink, p.z);
    editDetailC[editDetailN] = p.c;
    editDetailN++;
  };
  for (int j = 0; j < kGrid; j++) {
    for (int i = 0; i < kGrid; i++) {
      put(g[j][i]); put(g[j][i + 1]); put(g[j + 1][i + 1]);
      put(g[j][i]); put(g[j + 1][i + 1]); put(g[j + 1][i]);
    }
  }
  editChunksDrawn++;
}

// Rebuild the edited-chunk mesh: edited chunks drawn coarse in the ring,
// and the outer quads that hold an edited chunk.
bool GroundRenderer::editNearOuter(int fcx, int fcz) const {
  if (editChunkN == 0) return false;
  if (fcx == 0x7fffffff) return true;
  const int lim = kRing - 3;
  for (int s = 0; s < kEditChunkSlots; s++) {
    const EditChunk& e = editChunks[s];
    if (e.cx == 0x7fffffff) continue;
    int dx = e.cx - fcx, dz = e.cz - fcz;
    if (dx < -lim || dx > lim || dz < -lim || dz > lim) return true;
  }
  return false;
}

void GroundRenderer::buildEditDetail(int fcx, int fcz) {
  editFcx = fcx;
  editFcz = fcz;
  editDetailN = 0;
  editChunksDrawn = 0;
  editDetailDirty = false;
  editBuiltFx = fcx;
  editBuiltFz = fcz;
  applyGridInv();
  staleLeft = kStaleBudget;
  staleWaiting = false;
  if (editChunkN == 0) {
    editDetailChainDirty = true;
    return;
  }
  // Start at a rotating slot so the stale-grid budget reaches every chunk
  // in turn (from slot 0 the same few chunks took it while the slump ran).
  static unsigned sRot = 0;
  sRot += 5;
  for (int t = 0; t < kEditChunkSlots; t++) {
    const int s = static_cast<int>((static_cast<unsigned>(t) + sRot) % static_cast<unsigned>(kEditChunkSlots));
    const EditChunk& e = editChunks[s];
    if (e.cx == 0x7fffffff) continue;
    if (editChunkDrawnRing(e.cx, e.cz)) emitEditChunk(e.cx, e.cz, 0);
  }
#ifndef RACER_NO_OUTER_LOD
  const int ox0 = (fcx >> 1) - kOuter, oz0 = (fcz >> 1) - kOuter;
  // Outer quads holding an edited chunk, each once.
  constexpr int kOq = 256;
  int oqX[kOq], oqZ[kOq];
  int oqN = 0;
  for (int s = 0; s < kEditChunkSlots; s++) {
    const EditChunk& e = editChunks[s];
    if (e.cx == 0x7fffffff) continue;
    int ox = floorDiv2(e.cx), oz = floorDiv2(e.cz);
    if (ox < ox0 || ox >= ox0 + 2 * kOuter || oz < oz0 || oz >= oz0 + 2 * kOuter) continue;
    bool dup = false;
    for (int q = 0; q < oqN && !dup; q++) dup = oqX[q] == ox && oqZ[q] == oz;
    if (dup || oqN >= kOq) continue;
    oqX[oqN] = ox;
    oqZ[oqN] = oz;
    oqN++;
  }
  for (int q = 0; q < oqN; q++) {
    {
      const int ox = oqX[q], oz = oqZ[q];
      if (!editOuterDrawn(ox, oz)) continue;
      for (int dz = 0; dz < 2; dz++) {
        for (int dx = 0; dx < 2; dx++) {
          int cx = ox * 2 + dx, cz = oz * 2 + dz;
          // Chunks of this outer quad that the ring draws itself.
          if (editChunkDrawnRing(cx, cz)) continue;
          bool isFine = false;
          for (int f = 0; f < kFineSlots; f++) {
            if (fine[f].valid && fine[f].cx == cx && fine[f].cz == cz && fine[f].used == frame) isFine = true;
          }
          if (isFine) continue;
          emitEditChunk(cx, cz, 1);
        }
      }
    }
  }
#endif
  if (editDetailN > 0) {
    Gfx::syncRange(editDetailV, static_cast<unsigned>(editDetailN) * sizeof(Vec4));
    Gfx::syncRange(editDetailC, static_cast<unsigned>(editDetailN) * sizeof(Color));
  }
  editDetailChainDirty = true;
  if (staleWaiting) editDetailDirty = true;  // finish the stale grids next frame
}


unsigned GroundRenderer::editDrawSig(int fcx, int fcz) const {
  if (editChunkN == 0) return 0;
  unsigned h = 2166136261u;
  for (int s = 0; s < kEditChunkSlots; s++) {
    const EditChunk& e = editChunks[s];
    if (e.cx == 0x7fffffff) continue;
    int dx = e.cx - fcx, dz = e.cz - fcz;
    if (dx < -kRing - 1 || dx > kRing + 1 || dz < -kRing - 1 || dz > kRing + 1) continue;
    unsigned b = (editChunkDrawnRing(e.cx, e.cz) ? 1u : 0u) | (fineChunkDrawn(e.cx, e.cz) ? 2u : 0u) |
                 (editProfileSide(e.cx, e.cz - 1) ? 4u : 0u) | (editProfileSide(e.cx, e.cz + 1) ? 8u : 0u) |
                 (editProfileSide(e.cx - 1, e.cz) ? 16u : 0u) | (editProfileSide(e.cx + 1, e.cz) ? 32u : 0u);
    h = (h ^ (static_cast<unsigned>(s) * 64u + b)) * 16777619u;
  }
  return h;
}

bool GroundRenderer::fineChunkDrawn(int cx, int cz) const {
  for (int f = 0; f < kFineSlots; f++) {
    if (fine[f].valid && fine[f].cx == cx && fine[f].cz == cz && fine[f].used == frame) return true;
  }
  return false;
}

// Neighbour chunk (nx, nz) shows the edited edge profile: it is edited and
// drawn from a grid (ring or outer), or it is a fine patch (which follows
// the profile on an edge facing an edited coarse chunk).
bool GroundRenderer::editProfileSide(int nx, int nz) const {
  if (fineChunkDrawn(nx, nz)) return findEditChunk(nx, nz) != nullptr;
  if (editChunkDrawnRing(nx, nz)) return true;
#ifndef RACER_NO_OUTER_LOD
  if (findEditChunk(nx, nz) && editOuterDrawn(floorDiv2(nx), floorDiv2(nz))) return true;
#endif
  return false;
}

// Height / colour along the edited profile of one chunk edge, at t in 0..1.
// Points at 0, 1/4, 1/2, 3/4, 1: corners from ringCorner, the rest the
// stored edge samples.
void GroundRenderer::editEdgeAt(int cx, int cz, int edge, float t, float* h, Color* c) {
  EditChunk* e = findEditChunk(cx, cz);
  float hs[5];
  Color cs[5];
  int ax = cx + (edge == 3 ? 1 : 0), az = cz + (edge == 1 ? 1 : 0);
  if (edge < 2) {
    ringCorner(cx, az, &hs[0], &cs[0]);
    ringCorner(cx + 1, az, &hs[4], &cs[4]);
  } else {
    ringCorner(ax, cz, &hs[0], &cs[0]);
    ringCorner(ax, cz + 1, &hs[4], &cs[4]);
  }
  for (int k = 1; k < 4; k++) {
    if (e) {
      hs[k] = e->eh[edge][k - 1];
      cs[k] = e->ec[edge][k - 1];
    } else {
      float u = static_cast<float>(k) / 4.0F;
      hs[k] = hs[0] + (hs[4] - hs[0]) * u;
      cs[k] = lerpColor(cs[0], cs[4], u);
    }
  }
  float f = t * 4.0F;
  int k = static_cast<int>(f);
  if (k > 3) k = 3;
  if (k < 0) k = 0;
  float u = f - static_cast<float>(k);
  *h = hs[k] + (hs[k + 1] - hs[k]) * u;
  *c = lerpColor(cs[k], cs[k + 1], u);
}

bool GroundRenderer::ringCached(int cx, int cz) const {
  int i = cx & (kRingCache - 1), j = cz & (kRingCache - 1);
  return ringKeyX[j][i] == cx && ringKeyZ[j][i] == cz;
}

namespace {
inline int floorDiv10(int x) {
  return x >= 0 ? (x / 10) : -((-x + 9) / 10);
}
inline int ringTileSlot(int cx, int cz) {
  return ((floorDiv10(cz) & 3) << 2) | (floorDiv10(cx) & 3);
}
}  // namespace

// Ring corner at chunk corner (cx, cz), from a world-anchored cache.
void GroundRenderer::ringCorner(int cx, int cz, float* h, Color* c) {
  int i = cx & (kRingCache - 1), j = cz & (kRingCache - 1);
  if (ringKeyX[j][i] != cx || ringKeyZ[j][i] != cz) {
    // Reuse already-computed outer LOD corner for even chunk coordinates (identical normal & litNatural).
    bool reused = false;
    if (((cx | cz) & 1) == 0) {
      int ox = cx >> 1, oz = cz >> 1;
      int oi = ox & (kOuterCache - 1), oj = oz & (kOuterCache - 1);
      if (outerKeyX[oj][oi] == ox && outerKeyZ[oj][oi] == oz) {
        ringH[j][i] = outerH[oj][oi];
        ringC[j][i] = outerC[oj][oi];
        reused = true;
      }
    }
    if (!reused) {
      float x = static_cast<float>(cx) * kChunkSize;
      float z = static_cast<float>(cz) * kChunkSize;
      const float e = kChunkSize;
      float hc = Terrain::generatorCached(x, z);
      float dx = (Terrain::generatorCached(x + e, z) - Terrain::generatorCached(x - e, z)) * (0.5F / e);
      float dz = (Terrain::generatorCached(x, z + e) - Terrain::generatorCached(x, z - e)) * (0.5F / e);
      float s = shadeOf(dx, dz);
      ringH[j][i] = hc;
#ifndef RACER_TERRAIN_WIRE
      (void)s;
      ringC[j][i] = litNatural(x, z, hc, dx, dz, cx * 16, cz * 16);
#else
      ringC[j][i] = Color(kSnowR * s, kSnowG * s, kSnowB * s, 128.0F);
#endif
    }
    ringKeyX[j][i] = cx;
    ringKeyZ[j][i] = cz;
    const EditCorner* ec = editCornerN > 0 ? findEditCorner(cx, cz) : nullptr;
    if (ec) {
      ringH[j][i] = ec->h;
      ringC[j][i] = ec->c;
    }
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
        t = Terrain::generatedCell(gx + lx, gz + lz);
      }
      s->top[lz + kApron][lx + kApron] = t;
    }
  }
}

// box: local cells (x0, z0, x1, z1) whose tops changed. full: rebuild every
// corner, colour and quad (tops only inside box).
void GroundRenderer::updateSlot(FineSlot* s, const int* box, bool full, bool tops) {
  const int lo = -kApron, hi = 31 + kApron;
  int bx0 = clampi(box[0], lo, hi), bz0 = clampi(box[1], lo, hi);
  int bx1 = clampi(box[2], lo, hi), bz1 = clampi(box[3], lo, hi);
  unsigned int t0 = cyc();
  if (tops && bx0 <= bx1 && bz0 <= bz1) fillTops(s, bx0, bz0, bx1, bz1);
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
  // V1 geomorph: inside kMorphBand quads of an edge that faces an unedited
  // coarse quad, heights and colours blend toward that coarse quad's
  // surface, so the LOD change has no step, crease or colour line. Edited
  // patches, and edges facing edited chunks, keep the e688ef5 behaviour.
  // The weight is the Chebyshev distance (in fine quads) to the nearest
  // unedited coarse chunk among the 8 neighbours (mask bits 1-8 edges,
  // 16-128 diagonals), so two fine patches agree along a shared edge.
  const bool patchEdited = findEditChunk(s->cx, s->cz) != nullptr;
  bool cN[3][3];  // [dz+1][dx+1]: unedited coarse neighbour
  bool fE[4];     // edge neighbour is an edited fine patch: L R T B
  {
    static const int bits[3][3] = {{16, 4, 32}, {1, 0, 2}, {64, 8, 128}};
    for (int dz = -1; dz <= 1; dz++) {
      for (int dx = -1; dx <= 1; dx++) {
        int b = bits[dz + 1][dx + 1];
        cN[dz + 1][dx + 1] = b && !patchEdited && !(s->mask & b) && !findEditChunk(s->cx + dx, s->cz + dz);
      }
    }
    fE[0] = (s->mask & 1) && findEditChunk(s->cx - 1, s->cz);
    fE[1] = (s->mask & 2) && findEditChunk(s->cx + 1, s->cz);
    fE[2] = (s->mask & 4) && findEditChunk(s->cx, s->cz - 1);
    fE[3] = (s->mask & 8) && findEditChunk(s->cx, s->cz + 1);
  }
  bool anyMorph = false;
  for (int a = 0; a < 3; a++)
    for (int b = 0; b < 3; b++) anyMorph = anyMorph || cN[a][b];
  auto bandW = [&](int i, int j) -> float {
    const int di0 = i, di1 = kFineQuads - i, dj0 = j, dj1 = kFineQuads - j;
    int dmin = kMorphBand;
    auto take = [&](bool on, int d) { if (on && d < dmin) dmin = d; };
    take(cN[1][0], di0);
    take(cN[1][2], di1);
    take(cN[0][1], dj0);
    take(cN[2][1], dj1);
    take(cN[0][0], di0 > dj0 ? di0 : dj0);
    take(cN[0][2], di1 > dj0 ? di1 : dj0);
    take(cN[2][0], di0 > dj1 ? di0 : dj1);
    take(cN[2][2], di1 > dj1 ? di1 : dj1);
    float w;
    if (dmin <= 0) w = 0.0F;
    else if (dmin >= kMorphBand) w = 1.0F;
    else {
      w = static_cast<float>(dmin) * (1.0F / static_cast<float>(kMorphBand));
      w = w * w * (3.0F - 2.0F * w);
    }
    // An edited fine neighbour is never morphed: ramp back to 1 at its edge.
    int e = kMorphBand;
    if (fE[0] && di0 < e) e = di0;
    if (fE[1] && di1 < e) e = di1;
    if (fE[2] && dj0 < e) e = dj0;
    if (fE[3] && dj1 < e) e = dj1;
    if (e < kMorphBand) {
      float r = 1.0F - static_cast<float>(e < 0 ? 0 : e) * (1.0F / static_cast<float>(kMorphBand));
      if (r > w) w = r;
    }
    return w;
  };
  for (int j = hj0; j <= hj1; j++) {
    for (int i = hi0; i <= hi1; i++) {
      int tx = 2 * i - 1 + kApron, tz = 2 * j - 1 + kApron;
      float h = 0.25F * (s->top[tz][tx] + s->top[tz][tx + 1] + s->top[tz + 1][tx] +
                         s->top[tz + 1][tx + 1]);
      if (anyMorph) {
        float w = bandW(i, j);
        if (w < 1.0F) {
          float hp = splitLerp(r00, r10, r01, r11, i * inv, j * inv);
          h = hp + (h - hp) * w;
        }
      }
      // Seam snap: an edge facing a coarse quad lies on that quad's edge.
      // Facing an edited coarse chunk drawn from its grid, the edge follows
      // that chunk's edited edge profile instead of the straight edge.
      if (i == 0 && !(s->mask & 1) && j >= 0 && j <= kFineQuads) {
        if (findEditChunk(s->cx - 1, s->cz)) { Color tc; editEdgeAt(s->cx - 1, s->cz, 3, j * inv, &h, &tc); }
        else h = r00 + (r01 - r00) * (j * inv);
      }
      if (i == kFineQuads && !(s->mask & 2) && j >= 0 && j <= kFineQuads) {
        if (findEditChunk(s->cx + 1, s->cz)) { Color tc; editEdgeAt(s->cx + 1, s->cz, 2, j * inv, &h, &tc); }
        else h = r10 + (r11 - r10) * (j * inv);
      }
      if (j == 0 && !(s->mask & 4) && i >= 0 && i <= kFineQuads) {
        if (findEditChunk(s->cx, s->cz - 1)) { Color tc; editEdgeAt(s->cx, s->cz - 1, 1, i * inv, &h, &tc); }
        else h = r00 + (r10 - r00) * (i * inv);
      }
      if (j == kFineQuads && !(s->mask & 8) && i >= 0 && i <= kFineQuads) {
        if (findEditChunk(s->cx, s->cz + 1)) { Color tc; editEdgeAt(s->cx, s->cz + 1, 0, i * inv, &h, &tc); }
        else h = r01 + (r11 - r01) * (i * inv);
      }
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
#ifndef RACER_TERRAIN_WIRE
  const float g00 = grainC(s->cx * 16, s->cz * 16);
  const float g10 = grainC((s->cx + 1) * 16, s->cz * 16);
  const float g01 = grainC(s->cx * 16, (s->cz + 1) * 16);
  const float g11 = grainC((s->cx + 1) * 16, (s->cz + 1) * 16);
  const float h00 = hueAt(s->cx * 16, s->cz * 16);
  const float h10 = hueAt((s->cx + 1) * 16, s->cz * 16);
  const float h01 = hueAt(s->cx * 16, (s->cz + 1) * 16);
  const float h11 = hueAt((s->cx + 1) * 16, (s->cz + 1) * 16);
#endif
  for (int j = cj0; j <= cj1; j++) {
    for (int i = ci0; i <= ci1; i++) {
      Color col;
      if (i == 0 && !(s->mask & 1)) {
        col = lerpColor(c00, c01, j * inv);
        if (findEditChunk(s->cx - 1, s->cz)) { float th; editEdgeAt(s->cx - 1, s->cz, 3, j * inv, &th, &col); }
      } else if (i == kFineQuads && !(s->mask & 2)) {
        col = lerpColor(c10, c11, j * inv);
        if (findEditChunk(s->cx + 1, s->cz)) { float th; editEdgeAt(s->cx + 1, s->cz, 2, j * inv, &th, &col); }
      } else if (j == 0 && !(s->mask & 4)) {
        col = lerpColor(c00, c10, i * inv);
        if (findEditChunk(s->cx, s->cz - 1)) { float th; editEdgeAt(s->cx, s->cz - 1, 1, i * inv, &th, &col); }
      } else if (j == kFineQuads && !(s->mask & 8)) {
        col = lerpColor(c01, c11, i * inv);
        if (findEditChunk(s->cx, s->cz + 1)) { float th; editEdgeAt(s->cx, s->cz + 1, 0, i * inv, &th, &col); }
      } else {
        float dx = (s->h[j + 1][i + 2] - s->h[j + 1][i]) / (2.0F * d);
        float dz = (s->h[j + 2][i + 1] - s->h[j][i + 1]) / (2.0F * d);
        int lx = i * kFineStep < 32 ? i * kFineStep : 31;
        int lz = j * kFineStep < 32 ? j * kFineStep : 31;
#ifndef RACER_TERRAIN_WIRE
        // V1: world-anchored grain. The coarse octave is the ring corners'
        // grain interpolated across the chunk (what the coarse ring shows);
        // the fine octave fades out toward coarse-facing edges.
        float u = i * inv, v = j * inv;
        float w = anyMorph ? bandW(i, j) : 1.0F;
        float grain = splitLerp(g00, g10, g01, g11, u, v) +
                      w * kGrainFine * grainAt(s->cx * 16 + i, s->cz * 16 + j + 7919);
        float hue = splitLerp(h00, h10, h01, h11, u, v);
        float wx = static_cast<float>(s->cx) * kChunkSize + static_cast<float>(i) * d;
        float wz = static_cast<float>(s->cz) * kChunkSize + static_cast<float>(j) * d;
        col = matColorLitG(cols ? cols[lz * 32 + lx] : none, dx, dz, grain, hue, wx, wz, s->h[j + 1][i + 1]);
        if (w < 1.0F) col = lerpColor(splitColor(c00, c10, c01, c11, u, v), col, w);
#else
        col = matColor(cols ? cols[lz * 32 + lx] : none, shadeOf(dx, dz));
#endif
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
  bool detailTouched = false;
  const int dbuf0 = s->dbuf;
  s->gaps = Terrain::chunkHasGaps(s->cx, s->cz);
  for (int j = qj0; j <= qj1; j++) {
    for (int i = qi0; i <= qi1; i++) {
      bool want = wantDetail(s, i, j);
      if (want && !s->detail[j][i] && s->detailQuads >= kMaxDetailQuads) want = false;
      if (want && !acquireDetail(s)) want = false;  // pool busy: height field
      if (want != (s->detail[j][i] != 0)) {
        s->detailQuads += want ? 1 : -1;
        s->detail[j][i] = want ? 1 : 0;
      }
      if (s->detail[j][i] || want) detailTouched = true;
    }
  }
#ifdef RACER_HF
  // Corners only. The VU expands a row into a 34-vertex strip. Heights are
  // already seam-snapped in h[][]. Colours stay in col[][]; the chain REFs
  // that grid. Span quads are masked out, not collapsed to a point.
  {
    constexpr int side = kFineQuads + 1;
    int i0 = hi0 < 0 ? 0 : hi0;
    int i1 = hi1 > kFineQuads ? kFineQuads : hi1;
    int j0 = hj0 < 0 ? 0 : hj0;
    int j1 = hj1 > kFineQuads ? kFineQuads : hj1;
    for (int j = j0; j <= j1; j++) {
      for (int i = i0; i <= i1; i++) {
        s->v[j * side + i] =
            Vec4(bx + static_cast<float>(i) * d, s->h[j + 1][i + 1], bz + static_cast<float>(j) * d, 1.0F);
      }
    }
    for (int j = qj0; j <= qj1; j++) {
      for (int i = qi0; i <= qi1; i++) {
        s->hfMask[j * kFineQuads + i] = s->detail[j][i] ? 1u : 0u;
        quadUpdates++;
      }
    }
  }
#else
  for (int j = qj0; j <= qj1; j++) {
    for (int i = qi0; i <= qi1; i++) {
      if (s->detail[j][i]) {
        // Drawn as spans: degenerate here.
        int k = (j * kFineQuads + i) * kQV;
        Vec4 p(bx + static_cast<float>(i) * d, s->h[j + 1][i + 1], bz + static_cast<float>(j) * d);
        for (int q = 0; q < kQV; q++) s->v[k + q] = p;
        quadUpdates++;
        continue;
      }
      float xa = bx + static_cast<float>(i) * d;
      float za = bz + static_cast<float>(j) * d;
      Vec4 p00(xa, s->h[j + 1][i + 1], za);
      Vec4 p10(xa + d, s->h[j + 1][i + 2], za);
      Vec4 p01(xa, s->h[j + 2][i + 1], za + d);
      Vec4 p11(xa + d, s->h[j + 2][i + 2], za + d);
      int k = (j * kFineQuads + i) * kQV;
      s->v[k] = p00; s->c[k++] = s->col[j][i];
      s->v[k] = p10; s->c[k++] = s->col[j][i + 1];
      s->v[k] = p11; s->c[k++] = s->col[j + 1][i + 1];
#ifdef RACER_GROUND_TRIS
      s->v[k] = p00; s->c[k++] = s->col[j][i];
      s->v[k] = p11; s->c[k++] = s->col[j + 1][i + 1];
#endif
      s->v[k] = p01; s->c[k++] = s->col[j + 1][i];
      quadUpdates++;
    }
  }
  // REF DMA reads RAM. Write back the rows this edit stored. Not FlushCache.
  if (qj0 <= qj1) {
    unsigned first = static_cast<unsigned>(qj0 * kFineQuads * kQV);
    unsigned last = static_cast<unsigned>((qj1 + 1) * kFineQuads * kQV);
    if (last > static_cast<unsigned>(kFineVerts)) last = kFineVerts;
    unsigned n = last - first;
    Gfx::syncRange(s->v + first, n * sizeof(Vec4));
    Gfx::syncRange(s->c + first, n * sizeof(Color));
  }
#endif
  s->chainDirty = true;
  if (detailTouched) {
    // Rebuilt later this frame or a following one, within the budget.
    if (!s->detailStale) s->staleSince = frame;
    s->detailStale = true;
    // A buffer just taken over still holds another patch's spans.
    // Drop the count so this frame does not draw them, and mark the
    // chain so the next fill cannot reuse the previous owner's tags
    // (same vertex count, different mesh).
    if (s->dbuf != dbuf0) {
      s->detailVerts = 0;
      if (s->dbuf >= 0) dbufs[s->dbuf].chainDirty = true;
    }
  }
  phase[3] += cyc() - t3;
}

// A fine quad goes to span detail when one of its 2x2 cells has a gap in
// its column (an undercut, tunnel or bridge), or the cell tops around it
// step more than kCliff, 0.65 m (a cut bank the smooth height field would bridge
// over, hiding whatever is under its lip).
bool GroundRenderer::wantDetail(FineSlot* s, int qi, int qj) {
  const float kCliff = 0.80F;
  // Quick out from the cached corners: flat ground in a chunk without roofs.
  float a0 = s->h[qj + 1][qi + 1], a1 = s->h[qj + 1][qi + 2];
  float a2 = s->h[qj + 2][qi + 1], a3 = s->h[qj + 2][qi + 2];
  float mn = a0 < a1 ? a0 : a1, mx = a0 > a1 ? a0 : a1;
  if (a2 < mn) mn = a2;
  if (a2 > mx) mx = a2;
  if (a3 < mn) mn = a3;
  if (a3 > mx) mx = a3;
  bool gaps = s->gaps;
  if (mx - mn < 0.25F && !gaps) return false;
  const Terrain::Column* cols = Terrain::chunkColumns(s->cx, s->cz);
  if (!cols) return false;
  for (int dz = 0; dz < 2 && gaps; dz++) {
    for (int dx = 0; dx < 2; dx++) {
      const Terrain::Column& c = cols[(qj * 2 + dz) * 32 + qi * 2 + dx];
      for (int k = 1; k < c.n; k++) {
        if (c.s[k].bot > c.s[k - 1].top + 0.01F) return true;
      }
    }
  }
  float lo = 1e9F, hi = -1e9F;
  for (int z = qj * 2 - 1; z <= qj * 2 + 2; z++) {
    for (int x = qi * 2 - 1; x <= qi * 2 + 2; x++) {
      float t = s->top[z + kApron][x + kApron];
      if (t < lo) lo = t;
      if (t > hi) hi = t;
    }
  }
  return hi - lo > kCliff;
}

bool GroundRenderer::acquireDetail(FineSlot* s) {
  if (s->dbuf >= 0 && dbufs[s->dbuf].owner == s) return true;
  s->dbuf = -1;
  for (int i = 0; i < kDetailBufs; i++) {
    FineSlot* o = dbufs[i].owner;
    // Free, or held by a slot that no longer needs it or is not drawn.
    if (!o || o->dbuf != i ||
        (o->detailQuads <= 0 && pendingDetailQuads[o - fine] <= 0) || !o->valid) {
      if (o && o->dbuf == i) o->dbuf = -1;
      // The next fill replaces whatever this chain REFs.
      dbufs[i].chainDirty = true;
      dbufs[i].owner = s;
      s->dbuf = i;
      return true;
    }
  }
  return false;
}

int GroundRenderer::slotIndex(FineSlot* s) { return static_cast<int>(s - fine); }

void GroundRenderer::clearPendingDetail(FineSlot* s) {
  int si = slotIndex(s);
  if (pendingDetailQuads[si] == 0) return;
  for (int a = 0; a < kFineQuads; a++) {
    for (int b = 0; b < kFineQuads; b++) pendingDetail[si][a][b] = 0;
  }
  pendingDetailQuads[si] = 0;
}

void GroundRenderer::unionPendingDetail(FineSlot* s) {
  int si = slotIndex(s);
  for (int j = 0; j < kFineQuads; j++) {
    for (int i = 0; i < kFineQuads; i++) {
      if (s->detail[j][i] && !pendingDetail[si][j][i]) {
        pendingDetail[si][j][i] = 1;
        pendingDetailQuads[si]++;
      }
    }
  }
}

// Rebuild span detail from the pending flag set, not the current (and
// possibly already shrunken) detail[] flags. Returns false if the buffer
// could not be acquired; the caller must leave the slot stale.
bool GroundRenderer::buildDetail(FineSlot* s) {
  int si = slotIndex(s);
  s->detailVerts = 0;
  if (pendingDetailQuads[si] <= 0 && s->detailQuads <= 0) {
    if (s->dbuf >= 0 && dbufs[s->dbuf].owner == s) {
      dbufs[s->dbuf].chainDirty = true;
      dbufs[s->dbuf].owner = nullptr;
    }
    s->dbuf = -1;
    clearPendingDetail(s);
    return true;
  }
  if (!acquireDetail(s)) return false;
  // Prefer the pending set: it is the request frozen at defer time,
  // including flags a later updateSlot may already have cleared. Fall
  // back to the live flags if this path is reached with nothing pending.
  const bool usePending = pendingDetailQuads[si] > 0;
  for (int j = 0; j < kFineQuads; j++) {
    for (int i = 0; i < kFineQuads; i++) {
      if (usePending ? !pendingDetail[si][j][i] : !s->detail[j][i]) continue;
      for (int dz = 0; dz < 2; dz++) {
        for (int dx = 0; dx < 2; dx++) spanCell(s, i * 2 + dx, j * 2 + dz);
      }
    }
  }
  // The 2 ms budget below times this function. SyncDCache of the span
  // buffer (up to 6144 qwords, twice) was inside that window, so a dig
  // rebuilt one slot a frame where package B rebuilt several and the
  // tris counter stayed low after the edit. chainUpdate writebacks the
  // same bytes before the REF DMA, on the frame the chain is rebuilt.
  dbufs[s->dbuf].chainDirty = true;
  clearPendingDetail(s);
  return true;
}

namespace {
int gDetailDropped = 0;  // quads that did not fit a detail buffer, this frame
inline void pushQuad(Vec4* v, Color* c, int* n, int max, const Vec4& a, const Vec4& b,
                     const Vec4& cc, const Vec4& d, const Color& col) {
#ifdef RACER_GROUND_TRIS
  constexpr int kPer = 6;
#else
  constexpr int kPer = 4;  // a quad: VU1 makes (a b cc) and (a cc d)
#endif
  if (*n + kPer > max) {
    gDetailDropped++;
    return;
  }
  int k = *n;
  v[k] = a; c[k++] = col;
  v[k] = b; c[k++] = col;
  v[k] = cc; c[k++] = col;
#ifdef RACER_GROUND_TRIS
  v[k] = a; c[k++] = col;
  v[k] = cc; c[k++] = col;
#endif
  v[k] = d; c[k++] = col;
  *n = k;
}
Color scaled(const Color& c, float f) { return Color(c.r * f, c.g * f, c.b * f, 128.0F); }
Color spanColor(const Terrain::Span& t) {
  Terrain::Column one;
  one.n = 1;
  one.s[0] = t;
  return matColor(one, 1.0F);
}
Color spanLit(const Terrain::Span& t, float nx, float ny, float nz, int gx, int gz) {
#ifdef RACER_TERRAIN_WIRE
  (void)nx;
  (void)ny;
  (void)nz;
  (void)gx;
  (void)gz;
  return spanColor(t);
#else
  Color base = spanColor(t);
  bool snowy = t.mat == Terrain::MatSnow;
  bool natural = snowy && (t.flags & 3) == 0;
  // Height-field slope from the face normal. Vertical walls use a steep
  // stand-in so the snow/rock blend still fires on cut faces.
  float dhdx, dhdz;
  if (ny > 0.08F) {
    dhdx = -nx / ny;
    dhdz = -nz / ny;
  } else {
    dhdx = -nx * 4.0F;
    dhdz = -nz * 4.0F;
  }
  return litColorG(base.r, base.g, base.b, dhdx, dhdz, grainC(gx, gz) * 0.65F, hueAt(gx, gz),
                   natural, snowy);
#endif
}
}  // namespace

// One cell as spans: a flat cap on every exposed span top, an underside under
// every span with air below it (a roof), and walls on the four sides for
// every height interval that is solid here and air in the neighbour.
void GroundRenderer::spanCell(FineSlot* s, int lx, int lz) {
  const Terrain::Column* cols = Terrain::chunkColumns(s->cx, s->cz);
  if (!cols) return;
  const Terrain::Column& c = cols[lz * 32 + lx];
  int gx = (s->cx << Terrain::kChunkShift) + lx;
  int gz = (s->cz << Terrain::kChunkShift) + lz;
  const float k = Terrain::kCell;
  float x0 = static_cast<float>(gx) * k, x1 = x0 + k;
  float z0 = static_cast<float>(gz) * k, z1 = z0 + k;
  int* n = &s->detailVerts;
  Vec4* dv = dbufs[s->dbuf].v;
  Color* dc = dbufs[s->dbuf].c;
  Color spanTop[Terrain::kMaxSpans];
  for (int i = 0; i < c.n; i++) {
    const Terrain::Span& sp = c.s[i];
    spanTop[i] = spanLit(sp, 0.0F, 1.0F, 0.0F, gx, gz);
    bool topOpen = i == c.n - 1 || c.s[i + 1].bot > sp.top + 0.01F;
    if (topOpen) {
      pushQuad(dv, dc, n, kDetailVerts, Vec4(x0, sp.top, z0), Vec4(x1, sp.top, z0),
               Vec4(x1, sp.top, z1), Vec4(x0, sp.top, z1),
               scaled(spanTop[i], i == c.n - 1 ? 1.0F : 0.52F));  // cave floor in shadow
    }
    if (i > 0 && sp.bot > c.s[i - 1].top + 0.01F) {
      pushQuad(dv, dc, n, kDetailVerts, Vec4(x0, sp.bot, z0), Vec4(x1, sp.bot, z0),
               Vec4(x1, sp.bot, z1), Vec4(x0, sp.bot, z1),
               scaled(spanLit(sp, 0.0F, -1.0F, 0.0F, gx, gz), 0.55F));
    }
  }
  // Walls: -x, +x, -z, +z. Shade from the sun and the wall normal.
  static const int ox[4] = {-1, 1, 0, 0}, oz[4] = {0, 0, -1, 1};
  static const float wallNx[4] = {-1.0F, 1.0F, 0.0F, 0.0F};
  static const float wallNz[4] = {0.0F, 0.0F, -1.0F, 1.0F};
  const float cTop = c.n > 0 ? c.s[c.n - 1].top : -1e9F;
  for (int dir = 0; dir < 4; dir++) {
    // The neighbour by pointer: same chunk, else stored, else generated.
    Terrain::Column gen;
    const Terrain::Column* nbp;
    int nx = lx + ox[dir], nz = lz + oz[dir];
    if (nx >= 0 && nx < 32 && nz >= 0 && nz < 32) {
      nbp = &cols[nz * 32 + nx];
    } else {
      nbp = Terrain::storedColumnAt(gx + ox[dir], gz + oz[dir]);
      if (!nbp) {
        Terrain::columnAt(gx + ox[dir], gz + oz[dir], &gen);
        nbp = &gen;
      }
    }
    const Terrain::Column& nb = *nbp;
    // Quick out: a gapless neighbour at least as high hides every wall.
    if (nb.n > 0 && c.n > 0 && nb.s[nb.n - 1].top >= cTop - 0.01F &&
        (nb.s[0].bot <= c.s[0].bot + 0.01F || nb.s[0].bot <= c.s[0].top - 2.99F)) {
      bool solid = true;
      for (int j = 1; j < nb.n && solid; j++) solid = nb.s[j].bot <= nb.s[j - 1].top + 0.01F;
      if (solid) continue;
    }
    float ex0, ez0, ex1, ez1;  // the shared edge
    if (dir == 0) { ex0 = x0; ez0 = z0; ex1 = x0; ez1 = z1; }
    else if (dir == 1) { ex0 = x1; ez0 = z0; ex1 = x1; ez1 = z1; }
    else if (dir == 2) { ex0 = x0; ez0 = z0; ex1 = x1; ez1 = z0; }
    else { ex0 = x0; ez0 = z1; ex1 = x1; ez1 = z1; }
    for (int i = 0; i < c.n; i++) {
      // Pieces of [bot, top] not covered by the neighbour's spans. Spans are
      // sorted bottom-up, so walk them once.
      float a = c.s[i].bot, b = c.s[i].top;
      if (i == 0 && a < b - 3.0F) a = b - 3.0F;  // bedrock: only near the top
      float cur = a;
      for (int j = 0; j <= nb.n && cur < b; j++) {
        float nbot = j < nb.n ? nb.s[j].bot : 1e9F;
        float ntop = j < nb.n ? nb.s[j].top : 1e9F;
        float gapEnd = nbot < b ? nbot : b;
        if (gapEnd > cur + 0.01F) {
          // A wall piece under one of the neighbour's spans faces into a
          // cave: in shadow.
          bool roofed = j < nb.n && nb.n > 0 && gapEnd <= nb.s[nb.n - 1].top - 0.01F;
          Color wall = spanLit(c.s[i], wallNx[dir], 0.0F, wallNz[dir], gx, gz);
          pushQuad(dv, dc, n, kDetailVerts, Vec4(ex0, cur, ez0), Vec4(ex1, cur, ez1),
                   Vec4(ex1, gapEnd, ez1), Vec4(ex0, gapEnd, ez0),
                   roofed ? scaled(wall, 0.55F) : wall);
        }
        if (ntop > cur) cur = ntop;
      }
    }
  }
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
#ifndef RACER_TYRA_DRAW
  // Last frame's chain REFs these arrays. usePipeline has usually already
  // drained VIF1; this is the fence so a dig's stores cannot land in a
  // buffer the DMAC is still reading. An idle channel returns immediately.
  tyra_prof_wait_vif1();
#endif
#ifdef RACER_V1_TIMERS
  {
    unsigned int sum = 0;
    for (int k = 0; k < 9; k++) sum += gV1T[k];
    if (sum > 294912u * 3u / 2u) {
      const float ms = 1.0F / 294912.0F;
      printf("V1T f=%u sum=%.2f ref=%.2f sel=%.2f mesh=%.2f morph=%.2f ring=%.2f outer=%.2f pack=%.2f edit=%.2f near=%.2f col=%.2f\n",
             frame, sum * ms, gV1T[0] * ms, gV1T[1] * ms, gV1T[2] * ms, gV1T[3] * ms, gV1T[4] * ms, gV1T[5] * ms,
             gV1T[6] * ms, gV1T[7] * ms, gV1T[8] * ms, phase[2] * ms);
    }
  }
#endif
  for (int k = 0; k < 9; k++) gV1T[k] = 0;
  frame++;
  morphEpoch++;
  gDetailDropped = 0;
  tris = 0;
  culled = 0;
  kicks = 0;
  remeshes = 0;
  quadUpdates = 0;
  detailQuadsDrawn = 0;
  detailTris = 0;
  for (int i = 0; i < 5; i++) phase[i] = 0;
  int fcx = static_cast<int>(floorf(focusX / kChunkSize));
  int fcz = static_cast<int>(floorf(focusZ / kChunkSize));
  unsigned int v1sel0 = V1MARK();
  V1T(0, refreshEditedCorners());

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
      for (int a = 0; a < kFineQuads; a++) {
        for (int b = 0; b < kFineQuads; b++) {
          s->detail[a][b] = 0;
#ifdef RACER_HF
          s->hfMask[a * kFineQuads + b] = 0;
#endif
        }
      }
      s->detailQuads = 0;
      s->detailVerts = 0;
      s->detailStale = false;
      s->chainDirty = true;
      clearPendingDetail(s);
      if (s->dbuf >= 0 && dbufs[s->dbuf].owner == s) {
        dbufs[s->dbuf].chainDirty = true;
        dbufs[s->dbuf].owner = nullptr;
      }
      s->dbuf = -1;
      s->used = frame;
      newBuilt = true;
      int scratch[4];
      Terrain::takeChunkDirty(s->cx, s->cz, scratch);  // the build covers it
      // Edges facing coarse while building; fixed up when it joins.
      s->mask = 0;
      s->bandPending = 0;
      buildSlice(s);
      continue;
    }
    s->used = frame;
    selX[sel] = cxs[best];
    selZ[sel] = czs[best];
    selS[sel] = s;
    sel++;
  }

  V1ADD(1, v1sel0);
  unsigned int v1mesh0 = V1MARK();
  // 2. Mesh (full, seam change, or just the dirty box) and draw.
  for (int k = 0; k < sel; k++) {
    FineSlot* s = selS[k];
    int mask = 0;
    for (int o = 0; o < sel; o++) {
      // V1: diagonal neighbours too (geomorph corner weights).
      if (selZ[o] == s->cz - 1 && selX[o] == s->cx - 1) mask |= 16;
      if (selZ[o] == s->cz - 1 && selX[o] == s->cx + 1) mask |= 32;
      if (selZ[o] == s->cz + 1 && selX[o] == s->cx - 1) mask |= 64;
      if (selZ[o] == s->cz + 1 && selX[o] == s->cx + 1) mask |= 128;
      if (selZ[o] == s->cz && selX[o] == s->cx - 1) mask |= 1;
      if (selZ[o] == s->cz && selX[o] == s->cx + 1) mask |= 2;
      if (selX[o] == s->cx && selZ[o] == s->cz - 1) mask |= 4;
      if (selX[o] == s->cx && selZ[o] == s->cz + 1) mask |= 8;
    }
    int box[4];
    bool dirty = Terrain::takeChunkDirty(s->cx, s->cz, box);
    {
      // A neighbour patch came or went: only that edge's band re-snaps.
      // updateSlot marks the fine chain dirty, and the detail chain when
      // the band overlaps a span quad. An apron edit arrives as `dirty`
      // (Terrain::markDirty fans the cell into the neighbour chunk).
      int changed = mask ^ s->mask;
      s->mask = mask;
      if (dirty) updateSlot(s, box, false);
      const int lo = -kApron, hi = 31 + kApron;
      // The seam edge (and the corner vertex for a diagonal) re-snaps now,
      // so no crack opens; tops are unchanged by a mask change. V1: the
      // rest of the geomorph band is refreshed below within a budget.
      if (changed & 1) { int b[4] = {lo, lo, 1, hi}; updateSlot(s, b, false, false); }
      if (changed & 2) { int b[4] = {30, lo, hi, hi}; updateSlot(s, b, false, false); }
      if (changed & 4) { int b[4] = {lo, lo, hi, 1}; updateSlot(s, b, false, false); }
      if (changed & 8) { int b[4] = {lo, 30, hi, hi}; updateSlot(s, b, false, false); }
      if (changed & 16) { int b[4] = {lo, lo, 1, 1}; updateSlot(s, b, false, false); }
      if (changed & 32) { int b[4] = {30, lo, hi, 1}; updateSlot(s, b, false, false); }
      if (changed & 64) { int b[4] = {lo, 30, 1, hi}; updateSlot(s, b, false, false); }
      if (changed & 128) { int b[4] = {30, 30, hi, hi}; updateSlot(s, b, false, false); }
      s->bandPending |= changed & 0xff;
    }
  }
  // V1: geomorph band refresh, at most kBandBudget boxes a frame.
  {
    constexpr int kBandBudget = 1;
    const int lo = -kApron, hi = 31 + kApron, bandC = 2 * kMorphBand + 1;
    int left = kBandBudget;
    for (int k = 0; k < sel && left > 0; k++) {
      FineSlot* s = selS[k];
      while (s->bandPending && left > 0) {
        int bit = s->bandPending & -s->bandPending;
        s->bandPending &= ~bit;
        int b[4] = {lo, lo, hi, hi};
        if (bit == 1 || bit == 16 || bit == 64) b[2] = bandC;
        if (bit == 2 || bit == 32 || bit == 128) b[0] = 31 - bandC;
        if (bit == 4 || bit == 16 || bit == 32) b[3] = bandC;
        if (bit == 8 || bit == 64 || bit == 128) b[1] = 31 - bandC;
        updateSlot(s, b, false, false);
        left--;
      }
    }
  }
  // V1: patches whose edges get crack skirts (buildNearCoarse).
  skirtSelN = sel;
  for (int k = 0; k < sel; k++) skirtSel[k] = selS[k];
  // Span detail: rebuild stale patches oldest first, within the budget
  // (at least one a frame). A big slump touches several patches' detail
  // every frame; this keeps it to ~2 ms and lets the rest lag a frame or two.
  {
    unsigned int tb = cyc();
    int waiting = 0;
    for (;;) {
      FineSlot* pick = nullptr;
      for (int k = 0; k < sel; k++) {
        FineSlot* s = selS[k];
        if (s->detailStale && (!pick || s->staleSince < pick->staleSince)) pick = s;
      }
      if (!pick) break;
#ifdef RACER_TEST_LOADER
      const bool forceMiss = detailMissArmed;
      if (forceMiss) {
        detailMissArmed = false;
        detailMissUsed = true;
      }
#else
      const bool forceMiss = false;
#endif
      if (detailHeld || forceMiss || cyc() - tb > kDetailBudgetCyc) {
        // Freeze the request as it stands at defer time. A later retry must
        // not re-derive the set from detail[] after updateSlot has shrunk it.
        for (int k = 0; k < sel; k++) {
          if (selS[k]->detailStale) {
            unionPendingDetail(selS[k]);
            waiting++;
          }
        }
#ifdef RACER_TEST_LOADER
        if (forceMiss) {
          printf("DETAIL_MISS forced frame=%u wait=%d\n", frame, waiting);
        }
#endif
        break;
      }
      if (buildDetail(pick)) pick->detailStale = false;
    }
    lastDetailDeferred = waiting;
    detailHeld = false;
    phase[4] += cyc() - tb;
  }
  // RACER_TYRA_DRAW keeps package B: one deferred StaPip submission.
  // The default path records the same triangles here and sends cached
  // chains after the ring is up to date.
#ifdef RACER_TYRA_DRAW
  stapip->core.setDeferFlush(true);
#endif
  for (int k = 0; k < sel; k++) {
    FineSlot* s = selS[k];
#ifdef RACER_TYRA_DRAW
    bag.vertices = s->v;
    colorBag.many = s->c;
    colorBag.single = nullptr;
    bag.count = kFineVerts;
    bag.info = &quadInfo;
    stapip->core.render(&bag);
#endif
#ifdef RACER_TYRA_DRAW
    tris += kFineVerts / kQV * 2;
#endif
    if (s->detailVerts > 0 && s->dbuf >= 0) {
#ifdef RACER_TYRA_DRAW
      bag.vertices = dbufs[s->dbuf].v;
      colorBag.many = dbufs[s->dbuf].c;
      bag.count = static_cast<u32>(s->detailVerts);
      stapip->core.render(&bag);
      tris += s->detailVerts / kQV * 2;
      detailTris += s->detailVerts / kQV * 2;
      detailQuadsDrawn += s->detailQuads;
#endif
    }
  }

  finePatches = sel;
  V1ADD(2, v1mesh0);
  // Edited corners changed: rewrite the live coarse ring quads that use
  // them, and rebuild the outer LOD (its corners are even ring corners).
  if (changedN > 0 || changedAll) {
    for (int j = 0; j < kRingSlots; j++) {
      for (int i = 0; i < kRingSlots; i++) {
        if (ringQMode[j][i] != 1) continue;
        int cx = ringQX[j][i], cz = ringQZ[j][i];
        bool touch = changedAll;
        for (int c = 0; c < changedN && !touch; c++) {
          int dx = changedX[c] - cx, dz = changedZ[c] - cz;
          touch = dx >= 0 && dx <= 1 && dz >= 0 && dz <= 1;
        }
        if (touch) writeRingQuad(i, j, cx, cz, true);
      }
    }
#ifndef RACER_NO_OUTER_LOD
    outerLag = true;  // V1/P1: edited heights only; rebuilt later, coalesced
#endif
  }
  // 3. Coarse ring, minus the fine chunks. The ring lives in a toroidal
  //    list of kRingSlots^2 quads keyed by chunk; a quad is rewritten only
  //    when it changes (enters the window, turns fine or coarse), and quads
  //    that are fine or outside the window are degenerate. Corners missing
  //    from the height cache are filled at most kRingBudget a frame.
  const int lo = -kRing, n2 = 2 * kRing;
  if (fcx != ringFcx || fcz != ringFcz) {
    if (ringFcx != 0x7fffffff) {
      int stepX = fcx - ringFcx, stepZ = fcz - ringFcz;
      if (stepX >= -4 && stepX <= 4 && stepZ >= -4 && stepZ <= 4) {
        moveDx = stepX > 0 ? 1 : (stepX < 0 ? -1 : 0);
        moveDz = stepZ > 0 ? 1 : (stepZ < 0 ? -1 : 0);
        moveHold = 30;
      }
    }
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
    // V1: the ring-to-outer geomorph depends on the focus; the live quads
    // in that band are rewritten a few a frame (below), not all at once.
    // Next frame (not with this frame's outer rebuild), and only once the
    // focus is 2 chunks from the one the morph used.
    {
      int mdx = fcx - morphFx, mdz = fcz - morphFz;
      if (morphFx == 0x7fffffff || mdx > 1 || mdx < -1 || mdz > 1 || mdz < -1) morphCursor = -3;
    }
  } else if (morphCursor == -3) {
    morphCursor = -2;
  } else if (morphCursor == -2) {
    morphCursor = 0;
  }
  unsigned int v1m0 = V1MARK();
  if (morphCursor >= 0) {
    const int ofx = morphFx, ofz = morphFz;
    morphFx = fcx;
    morphFz = fcz;
    morphEpoch++;
    // All band quads in one frame (no integer divisions; fast cached corner read).
    // Tile repacks for morph-only changes are non-urgent and spread 4 tiles/frame in packRing.
    ringBatchSync = true;
    for (int j = 0; j < kRingSlots; j++) {
      for (int i = 0; i < kRingSlots; i++) {
        if (ringQMode[j][i] != 1) continue;
        int cx = ringQX[j][i], cz = ringQZ[j][i];
        int dx = cx - fcx, dz = cz - fcz;
        int a = dx < 0 ? -dx : dx + 1, b = dz < 0 ? -dz : dz + 1;
        int ox = cx - ofx, oz = cz - ofz;
        int a2 = ox < 0 ? -ox : ox + 1, b2 = oz < 0 ? -oz : oz + 1;
        if ((a > b ? a : b) <= kOuterMorph0 && (a2 > b2 ? a2 : b2) <= kOuterMorph0) continue;
        if (!ringCached(cx, cz) || !ringCached(cx + 1, cz) ||
            !ringCached(cx, cz + 1) || !ringCached(cx + 1, cz + 1)) continue;
        int i0 = cx & (kRingCache - 1), i1 = (cx + 1) & (kRingCache - 1);
        int j0 = cz & (kRingCache - 1), j1 = (cz + 1) & (kRingCache - 1);
        float h00 = ringH[j0][i0], h10 = ringH[j0][i1], h01 = ringH[j1][i0], h11 = ringH[j1][i1];
        Color a00 = ringC[j0][i0], a10 = ringC[j0][i1], a01 = ringC[j1][i0], a11 = ringC[j1][i1];
        morphCorner(cx, cz, &h00, &a00);
        morphCorner(cx + 1, cz, &h10, &a10);
        morphCorner(cx, cz + 1, &h01, &a01);
        morphCorner(cx + 1, cz + 1, &h11, &a11);
        int k = (j * kRingSlots + i) * 6;
        float xa = static_cast<float>(cx) * kChunkSize;
        float za = static_cast<float>(cz) * kChunkSize;
        Vec4 p00(xa, h00, za), p10(xa + kChunkSize, h10, za);
        Vec4 p01(xa, h01, za + kChunkSize), p11(xa + kChunkSize, h11, za + kChunkSize);
        ringTriV[k] = p00; ringTriC[k++] = a00;
        ringTriV[k] = p10; ringTriC[k++] = a10;
        ringTriV[k] = p11; ringTriC[k++] = a11;
        ringTriV[k] = p00; ringTriC[k++] = a00;
        ringTriV[k] = p11; ringTriC[k++] = a11;
        ringTriV[k] = p01; ringTriC[k++] = a01;
        ringTileDirtyMask |= (1u << ringTileSlot(cx, cz));
        ringPackDirty = true;
      }
    }
    ringBatchSync = false;
#ifndef RACER_HF
    const int total = kRingSlots * kRingSlots;
    Gfx::syncRange(ringTriV, static_cast<unsigned>(total * 6) * sizeof(Vec4));
    Gfx::syncRange(ringTriC, static_cast<unsigned>(total * 6) * sizeof(Color));
#endif
    ringChainDirty = true;
    morphCursor = -1;
  }
  V1ADD(3, v1m0);
  unsigned int v1r0 = V1MARK();
  const bool morphRan = (gV1T[3] > 0);
  const bool ringBootDone = (ringLive >= 400);
  const unsigned int ringCycStart = cyc();
  constexpr unsigned int kRingMaxCyc = 294912u * 45u / 100u;  // 0.45 ms post-boot ceiling
  int ringBuilt = 0;
  // Don't build new ring corners on the same frame as a morph rewrite.
  int budget = (ringBootDone && morphRan) ? 0 : (ringBootDone ? kRingBudgetStead : kRingBudget);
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
        // Out of budget: keep a quad that is already drawn (a cached corner
        // dropped by an edit would otherwise leave a one-frame gap; it is
        // rebuilt once the budget allows). A quad whose fine patch just left
        // is drawn by nothing, so it is written anyway (a few a frame).
        const bool wasFine = ringQMode[sj][si] == 0 && ringQX[sj][si] == cx && ringQZ[sj][si] == cz;
        if (!wasFine) {
          if (budget <= 0) continue;
          if (ringBootDone && ringBuilt >= 2 && (cyc() - ringCycStart) >= kRingMaxCyc) {
            budget = 0;
            continue;
          }
        }
        budget -= 4;
        ringBuilt++;
      }
      writeRingQuad(si, sj, cx, cz, true);
    }
  }
  V1ADD(4, v1r0);
  const int base = kRingSlots * kRingSlots * 6;
  editFcx = fcx;
  editFcz = fcz;
  bool outerDidWork = false;
#ifndef RACER_NO_OUTER_LOD
  {
    // V1: a one-chunk focus step warms new outer corners incrementally (kOuterWarmBudget/frame)
    // and only rebuilds the outer vertex buffer once all needed corners are cached.
    // On boot (outerN == 0), build immediately so the horizon fills right away.
    int odx = fcx - outerFx, odz = fcz - outerFz;
    bool step = (odx != 0 || odz != 0) && odx >= -1 && odx <= 1 && odz >= -1 && odz <= 1;
    if (step && !outerPending && outerDeferFrame == 0) outerDeferFrame = frame + 1;
    bool due = outerPending || (!step && (odx != 0 || odz != 0)) || (step && outerDeferFrame != 0 && frame >= outerDeferFrame);
    if (due) {
      if (!outerBootDone) {
        V1T(5, buildOuter(fcx, fcz));
        outerDeferFrame = 0;
        outerDidWork = true;
      } else if (!morphRan && ringBuilt <= 2) {
        constexpr unsigned int kOuterMaxCyc = 294912u * 45u / 100u;  // 0.45 ms ceiling
        unsigned int ow0 = cyc();
        bool ready = false;
        V1T(5, ready = warmOuter(fcx, fcz, kOuterMaxCyc));
        outerDidWork = true;
        if (ready) {
          if ((cyc() - ow0) < 294912u * 15u / 100u) {
            // All corners already cached -> emit outer mesh now (~0.3 ms).
            V1T(5, buildOuter(fcx, fcz));
            outerDeferFrame = 0;
          } else {
            // Corners finished warming this frame; emit the cheap mesh copy next frame.
            outerPending = true;
          }
        } else {
          outerPending = true;
        }
      } else {
        outerPending = true;
      }
    }
  }
#endif
  // On quiet frames (no morph, no outer work, ring didn't build new corners), prefetch
  // corners ahead along travel direction within a strict 0.45 ms cycle budget.
  if (moveHold > 0) {
    moveHold--;
    if (outerBootDone && !outerDidWork && !morphRan && ringBuilt == 0) {
      constexpr unsigned int kPrefetchMaxCyc = 294912u * 45u / 100u;
      V1T(4, prefetchAhead(fcx, fcz, kPrefetchMaxCyc));
    }
  }
  // Ring quads rewritten this frame (a fine patch came or went) must
  // rebuild the edited-chunk mesh in the same frame, or an edited chunk
  // whose fine patch just left is drawn by neither for a frame.
  const bool ringChangedBefore = ringPackDirty;
#ifndef RACER_NO_OUTER_LOD
  // V1/P1: a lagged outer rebuild runs at most every 8 frames and never in
  // a frame that repacks the ring or rebuilt the outer already.
  if (outerLag && !ringPackDirty && !outerDidWork && outerFx == fcx && outerFz == fcz && frame - outerBuiltFrame >= 8) {
    V1T(5, buildOuter(fcx, fcz));
  }
#endif
  V1T(6, packRing(fcx, fcz));
  if (editSetChanged) {
    // A chunk started or stopped being drawn from its grid: repack the
    // ring and rebuild the outer LOD so the flat quads are left out.
    ringPackDirty = true;
    ringTileDirtyMask = 0xFFFFu;
    ringTileUrgentMask = 0xFFFFu;
    if (editSetOuter) outerPending = true;
    editSetChanged = false;
    editSetOuter = false;
  }
#ifndef RACER_NO_OUTER_LOD
  if (outerPending && !outerBootDone) V1T(5, buildOuter(fcx, fcz));
#endif
  bool ringRepacked = ringPackDirty || ringChangedBefore;
  if (ringPackDirty) V1T(6, packRing(fcx, fcz));
  // Rebuild the edited-chunk mesh only when its inputs changed: grid data,
  // ring corners, focus, or how an edited chunk or its neighbours are drawn
  // (a ring repack alone is usually an unedited quad).
  (void)ringRepacked;
  const unsigned sig = editDrawSig(fcx, fcz);
  // V1: a focus step alone only matters for edited chunks near the ring
  // edge or in the outer LOD (the draw signature covers the rest).
  bool focusMatters = (fcx != editBuiltFx || fcz != editBuiltFz) &&
                      (editNearOuter(fcx, fcz) || editNearOuter(editBuiltFx, editBuiltFz));
  // Perf (integration dec16b): height/colour-only changes (the dozer's slump
  // keeps bumping chunk versions every frame for up to 22 s after a pass)
  // rebuild the edited-chunk mesh at most every 4th frame, and so does the
  // stale-grid catch-up (6 grids per build: with the slump re-staling the
  // pass every frame it ran every frame, 1.2-1.8 ms on the away bench). The
  // pending flag and the invalidation box are kept, so the mesh catches up
  // within 3 frames. Edited chunks are the coarse ring / outer LOD (the fine
  // patches near the camera are rebuilt separately); a draw-set or focus
  // change still rebuilds at once.
  const bool editMust = changedAll || sig != editBuiltSig || focusMatters;
  const bool editSoft = editDetailDirty || changedN > 0 || staleWaiting;
  if (editMust || (editSoft && frame - editBuiltFrame >= 4u)) {
    V1T(7, buildEditDetail(fcx, fcz));
    editBuiltSig = sig;
    editBuiltFrame = frame;
  } else if (editSoft) {
    editDetailDirty = true;
  }
#ifdef RACER_TYRA_DRAW
  // The pre-chain path: one deferred StaPip submission per frame.
  int nearN = buildNearCoarse(&ringTriV[base + outerN], &ringTriC[base + outerN]);
  bag.info = &info;
  bag.vertices = ringTriV;
  colorBag.many = ringTriC;
  colorBag.single = nullptr;
  bag.count = static_cast<u32>(base + outerN + nearN);
  stapip->core.render(&bag);
  stapip->core.endRender();
  tris += ringLive * 2 + outerN / 3 + nearN / 3;
#ifdef RACER_PROFILE
  gProf.noteChains(0);
  gProf.noteGround(0, 0);
#endif
#else
#ifdef RACER_HF
  // The microprogram clips, so buildNearCoarse is not uploaded here. It
  // remains on the reject fallback, which still drops a whole quad.
  //
  // Tris are what this frame submits:
  //   fine    512 per patch that the frustum kept
  //   detail  detailVerts/kQV*2 of those patches
  //   ring    two tris per live quad in a kept tile
  //   outer   outer tile verts / 3
  //   near    reject path only (nearQuads * 32)
  (void)stapip;
  constexpr unsigned kGridVerts = (kFineQuads + 1) * (kFineQuads + 1);
  static_assert(kGridVerts == 289, "VU grid is 17x17");
  constexpr int kSubMax = kFineSlots + kDetailBufs + kGroups * 2 + 2;
  static_assert(kSubMax <= 64, "Hf::send accepts at most 64 meshes");
  Hf::Mesh meshes[kSubMax];
  int nMeshes = 0;
  int culledN = 0;
  unsigned kickN = 0;
  auto take = [&](unsigned pkg, unsigned count) -> int {
    if (nMeshes >= kSubMax) {
      printf("ASSERT ground meshes %d\n", nMeshes);
      for (;;) {
      }
    }
    if (pkg == 1) kickN += 1;
    else if (count > 0) kickN += (count + pkg - 1) / pkg;
    return nMeshes++;
  };
  for (int k = 0; k < sel; k++) {
    FineSlot* s = selS[k];
    if (fineHidden(s)) {
      culledN++;
      continue;
    }
    Hf::Mesh& fm = meshes[take(1, kGridVerts)];
    fm.chain = &s->chain;
    fm.verts = s->v;
    fm.colors = &s->col[0][0];
    fm.mask = s->hfMask;
    fm.count = kGridVerts;
    fm.reserve = kGridVerts;
    fm.kind = Hf::Grid;
    fm.dirty = &s->chainDirty;
    tris += kFineVerts / kQV * 2;
    if (s->detailVerts > 0 && s->dbuf >= 0) {
      DetailBuf& b = dbufs[s->dbuf];
      Hf::Mesh& dm = meshes[take(128, static_cast<unsigned>(s->detailVerts))];
      dm.chain = &b.chain;
      dm.verts = b.v;
      dm.colors = b.c;
      dm.mask = nullptr;
      dm.count = static_cast<unsigned>(s->detailVerts);
      dm.reserve = kDetailVerts;
      dm.kind = Hf::Quads4;
      dm.dirty = &b.chainDirty;
      tris += s->detailVerts / kQV * 2;
      detailTris += s->detailVerts / kQV * 2;
      detailQuadsDrawn += s->detailQuads;
    }
  }
  for (int g = 0; g < kGroups; g++) {
    if (ringPackN[g] <= 0) continue;
    float x0 = static_cast<float>(ringX0[g]) * kChunkSize;
    float z0 = static_cast<float>(ringZ0[g]) * kChunkSize;
    float x1 = x0 + static_cast<float>(kPackTile) * kChunkSize;
    float z1 = z0 + static_cast<float>(kPackTile) * kChunkSize;
    if (!(ringMinY[g] <= ringMaxY[g]) || rejectBox(x0, ringMinY[g], z0, x1, ringMaxY[g], z1)) {
      culledN++;
      continue;
    }
    Hf::Mesh& rm = meshes[take(120, static_cast<unsigned>(ringPackN[g]))];
    rm.chain = &ringGChain[g];
    rm.verts = ringPackV[g];
    rm.colors = ringPackC[g];
    rm.mask = nullptr;
    rm.count = static_cast<unsigned>(ringPackN[g]);
    rm.reserve = kRingGroupVerts;
    rm.kind = Hf::Quads6;
    rm.dirty = &ringGDirty[g];
    tris += ringPackN[g] / 3;
  }
#ifndef RACER_NO_OUTER_LOD
  for (int g = 0; g < kGroups; g++) {
    if (outerCnt[g] <= 0) continue;
    const float e = 2.0F * kChunkSize;
    float x0 = static_cast<float>(outerX0[g]) * e;
    float z0 = static_cast<float>(outerZ0[g]) * e;
    float x1 = x0 + static_cast<float>(kTile) * e;
    float z1 = z0 + static_cast<float>(kTile) * e;
    if (!(outerMinY[g] <= outerMaxY[g]) ||
        rejectBox(x0, outerMinY[g], z0, x1, outerMaxY[g], z1)) {
      culledN++;
      continue;
    }
    Hf::Mesh& om = meshes[take(120, static_cast<unsigned>(outerCnt[g]))];
    om.chain = &outerChain[g];
    om.verts = &ringTriV[base + outerOff[g]];
    om.colors = &ringTriC[base + outerOff[g]];
    om.mask = nullptr;
    om.count = static_cast<unsigned>(outerCnt[g]);
    om.reserve = kGroupVerts;
    om.kind = Hf::Quads6;
    om.dirty = &outerDirty[g];
    tris += outerCnt[g] / 3;
  }
#endif
  if (editDetailN > 0) {
    Hf::Mesh& em = meshes[take(120, static_cast<unsigned>(editDetailN))];
    em.chain = &editDetailChain;
    em.verts = editDetailV;
    em.colors = editDetailC;
    em.mask = nullptr;
    em.count = static_cast<unsigned>(editDetailN);
    em.reserve = kEditDetailVerts;
    em.kind = Hf::Quads6;
    em.dirty = &editDetailChainDirty;
    tris += editDetailN / 3;
  }
  culled = culledN;
  kicks = kickN;
#ifdef RACER_HF_FLAT
  // One green plane in the first fine patch's XZ. A spike or a missing
  // quad is the strip/transform path; the clip and the ring are not in
  // this picture. Rebuilt every frame, so chains_rebuilt stays at 1.
  // The loader tris counter is not changed.
  if (sel > 0) {
    FineSlot* s = selS[0];
    const float y = s->v[0].y;
    const Color green(40.0F, 160.0F, 40.0F, 128.0F);
    for (int j = 0; j < kFineQuads + 1; j++) {
      for (int i = 0; i < kFineQuads + 1; i++) {
        s->v[j * (kFineQuads + 1) + i].y = y;
        s->col[j][i] = green;
      }
    }
    s->chainDirty = true;
    Hf::Mesh& fm = meshes[0];
    fm.chain = &s->chain;
    fm.verts = s->v;
    fm.colors = &s->col[0][0];
    fm.mask = s->hfMask;
    fm.count = kGridVerts;
    fm.reserve = kGridVerts;
    fm.kind = Hf::Flat;
    fm.dirty = &s->chainDirty;
    nMeshes = 1;
    kicks = 1;
  } else {
    nMeshes = 0;
    kicks = 0;
  }
#endif
#else
  // buildNearCoarse reads only the eye and the ring quads. A dig updates
  // fine slots (chainDirty above) and, through the apron, their neighbours;
  // it does not write ring quads. Recompute near when either input changed
  // so nearN in the tris counter matches the every-frame call on the
  // StaPip path. A still camera with a clean ring keeps the cached count
  // and does not rebuild the ring chain.
  bool eyeMoved = !chainEyeValid || eyePos.x != chainEye.x || eyePos.y != chainEye.y ||
                  eyePos.z != chainEye.z || eyeLook.x != chainLook.x ||
                  eyeLook.y != chainLook.y || eyeLook.z != chainLook.z;
  if (ringChainDirty || eyeMoved) {
    V1T(8, nearCount = buildNearCoarse(&ringTriV[base + outerN], &ringTriC[base + outerN]));
    ringChainDirty = true;
    chainEye = eyePos;
    chainLook = eyeLook;
    chainEyeValid = true;
  }
  int nearN = nearCount;
  const bool quads = kQV == 4;
  bag.info = quads ? &quadInfo : &info;
  colorBag.single = nullptr;
  colorBag.many = fine[0].c;
  unsigned maxQuad = stapip->core.getMaxVertCountByBag(&bag);
  bag.info = &info;
  colorBag.many = ringTriC;
  unsigned maxTri = stapip->core.getMaxVertCountByBag(&bag);
  unsigned progQuad = Gfx::cullProgram(true);
  unsigned progTri = Gfx::cullProgram(false);
  constexpr int kSubMax = kFineSlots + kDetailBufs + kGroups * 2 + 3;
  static_assert(kSubMax <= 64, "Hf::sendReject accepts at most 64 batches");
  Hf::Batch batches[kSubMax];
  int nBatches = 0;
  int culledN = 0;
  unsigned kickN = 0;
  unsigned finePkg = quads ? maxQuad : maxTri;
  auto take = [&](unsigned count, unsigned pkg) -> int {
    if (nBatches >= kSubMax) {
      printf("ASSERT ground batches %d\n", nBatches);
      for (;;) {
      }
    }
    if (count > 0 && pkg > 0) kickN += (count + pkg - 1) / pkg;
    return nBatches++;
  };
  for (int k = 0; k < sel; k++) {
    FineSlot* s = selS[k];
    if (fineHidden(s)) {
      culledN++;
      continue;
    }
    Hf::Batch& fb = batches[take(kFineVerts, finePkg)];
    fb.chain = &s->chain;
    fb.verts = s->v;
    fb.colors = s->c;
    fb.count = kFineVerts;
    fb.reserve = kFineVerts;
    fb.quads = quads;
    fb.dirty = &s->chainDirty;
    tris += kFineVerts / kQV * 2;
    if (s->detailVerts > 0 && s->dbuf >= 0) {
      DetailBuf& b = dbufs[s->dbuf];
      unsigned dv = static_cast<unsigned>(s->detailVerts);
      Hf::Batch& db = batches[take(dv, finePkg)];
      db.chain = &b.chain;
      db.verts = b.v;
      db.colors = b.c;
      db.count = dv;
      db.reserve = kDetailVerts;
      db.quads = quads;
      db.dirty = &b.chainDirty;
      tris += s->detailVerts / kQV * 2;
      detailTris += s->detailVerts / kQV * 2;
      detailQuadsDrawn += s->detailQuads;
    }
  }
  for (int g = 0; g < kGroups; g++) {
    if (ringPackN[g] <= 0) continue;
    float x0 = static_cast<float>(ringX0[g]) * kChunkSize;
    float z0 = static_cast<float>(ringZ0[g]) * kChunkSize;
    float x1 = x0 + static_cast<float>(kPackTile) * kChunkSize;
    float z1 = z0 + static_cast<float>(kPackTile) * kChunkSize;
    if (!(ringMinY[g] <= ringMaxY[g]) || rejectBox(x0, ringMinY[g], z0, x1, ringMaxY[g], z1)) {
      culledN++;
      continue;
    }
    unsigned rv = static_cast<unsigned>(ringPackN[g]);
    Hf::Batch& rb = batches[take(rv, maxTri)];
    rb.chain = &ringGChain[g];
    rb.verts = ringPackV[g];
    rb.colors = ringPackC[g];
    rb.count = rv;
    rb.reserve = kRingGroupVerts;
    rb.quads = false;
    rb.dirty = &ringGDirty[g];
    tris += ringPackN[g] / 3;
  }
#ifndef RACER_NO_OUTER_LOD
  for (int g = 0; g < kGroups; g++) {
    if (outerCnt[g] <= 0) continue;
    const float e = 2.0F * kChunkSize;
    float x0 = static_cast<float>(outerX0[g]) * e;
    float z0 = static_cast<float>(outerZ0[g]) * e;
    float x1 = x0 + static_cast<float>(kTile) * e;
    float z1 = z0 + static_cast<float>(kTile) * e;
    if (!(outerMinY[g] <= outerMaxY[g]) ||
        rejectBox(x0, outerMinY[g], z0, x1, outerMaxY[g], z1)) {
      culledN++;
      continue;
    }
    unsigned ov = static_cast<unsigned>(outerCnt[g]);
    Hf::Batch& ob = batches[take(ov, maxTri)];
    ob.chain = &outerChain[g];
    ob.verts = &ringTriV[base + outerOff[g]];
    ob.colors = &ringTriC[base + outerOff[g]];
    ob.count = ov;
    ob.reserve = kGroupVerts;
    ob.quads = false;
    ob.dirty = &outerDirty[g];
    tris += outerCnt[g] / 3;
  }
#endif
  if (editDetailN > 0) {
    Hf::Batch& eb = batches[take(static_cast<unsigned>(editDetailN), maxTri)];
    eb.chain = &editDetailChain;
    eb.verts = editDetailV;
    eb.colors = editDetailC;
    eb.count = static_cast<unsigned>(editDetailN);
    eb.reserve = kEditDetailVerts;
    eb.quads = false;
    eb.dirty = &editDetailChainDirty;
    tris += editDetailN / 3;
  }
  if (nearN > 0) {
    Hf::Batch& nb = batches[take(static_cast<unsigned>(nearN), maxTri)];
    nb.chain = &ringChain;
    nb.verts = &ringTriV[base + outerN];
    nb.colors = &ringTriC[base + outerN];
    nb.count = static_cast<unsigned>(nearN);
    nb.reserve = kNearVertsMax;
    nb.quads = false;
    nb.dirty = &ringChainDirty;
    tris += nearN / 3;
  }
  culled = culledN;
  kicks = kickN;
#endif
  if (!renderer) {
    printf("ASSERT ground chain: bindCore was not called\n");
    for (;;) {
    }
  }
  Tyra::M4x4 mvp = renderer->renderer3D.getViewProj() * model;
#ifdef RACER_HF
  int rebuilt = Hf::send(mvp, renderer->gs.zBuffer.method, meshes, nMeshes);
#else
  int rebuilt = Hf::sendReject(mvp, renderer->gs.zBuffer.method, batches, nBatches, progQuad,
                               progTri, maxQuad, maxTri);
#endif
#ifdef RACER_PROFILE
  gProf.noteChains(static_cast<unsigned>(rebuilt));
  gProf.noteGround(static_cast<unsigned>(culled), kicks);
#else
  (void)rebuilt;
#endif
#endif
  detailDropped = gDetailDropped;
}

// The VU1 cull program drops a whole triangle when any vertex leaves the
// clip volume (8x the screen each way). A 3.9-unit coarse quad beside the
// camera has a corner almost in the camera plane and far to the side, so it
// vanished, leaving a hole next to the camera. The coarse quads around the eye
// are drawn again cut into kNearSub^2 pieces lying exactly on the quad's two
// triangles (same diagonal), so where the big one survives the copies just
// coincide with it, and where it is dropped they fill in.
// Outer LOD corners, on even chunk coordinates (ox, oz in 2-chunk steps).
bool GroundRenderer::outerCorner(int ox, int oz, int* budget, float* h, Color* c) {
  int i = ox & (kOuterCache - 1), j = oz & (kOuterCache - 1);
  if (outerKeyX[j][i] != ox || outerKeyZ[j][i] != oz) {
    // Reuse already-computed ring corner for even chunk coordinates (zero generator cost).
    int rcx = ox * 2, rcz = oz * 2;
    if (ringCached(rcx, rcz)) {
      int ri = rcx & (kRingCache - 1), rj = rcz & (kRingCache - 1);
      outerH[j][i] = ringH[rj][ri];
      outerC[j][i] = ringC[rj][ri];
      outerKeyX[j][i] = ox;
      outerKeyZ[j][i] = oz;
      *h = outerH[j][i];
      *c = outerC[j][i];
      return true;
    }
    if (*budget <= 0) return false;
    (*budget)--;
    const float e = 2.0F * kChunkSize;
    float x = static_cast<float>(ox) * e, z = static_cast<float>(oz) * e;
    float hc = Terrain::generatorCached(x, z);
    // V1: same normal as ringCorner (central difference over one chunk),
    // so the shared even corners light identically in both LODs.
    const float d = kChunkSize;
    float dx = (Terrain::generatorCached(x + d, z) - Terrain::generatorCached(x - d, z)) * (0.5F / d);
    float dz = (Terrain::generatorCached(x, z + d) - Terrain::generatorCached(x, z - d)) * (0.5F / d);
    float sh = shadeOf(dx, dz);
    outerH[j][i] = hc;
#ifndef RACER_TERRAIN_WIRE
    (void)sh;
    outerC[j][i] = litNatural(x, z, hc, dx, dz, ox * 32, oz * 32);
#else
    outerC[j][i] = Color(kSnowR * sh, kSnowG * sh, kSnowB * sh, 128.0F);
#endif
    outerKeyX[j][i] = ox;
    outerKeyZ[j][i] = oz;
    // Outer corners sit on even ring corners.
    const EditCorner* ec = editCornerN > 0 ? findEditCorner(ox * 2, oz * 2) : nullptr;
    if (ec) {
      outerH[j][i] = ec->h;
      outerC[j][i] = ec->c;
    }
  }
  *h = outerH[j][i];
  *c = outerC[j][i];
  return true;
}

// A box this close to the eye is drawn even when a plane test would drop
// it. That is the camera's near ground. The AABB is also grown by a chunk
// so a seam or a one-ulp corner cannot open a hole.
constexpr float kCullPad = kChunkSize;
constexpr float kCullPadY = 4.0F;
constexpr float kCullKeep = 12.0F;

bool GroundRenderer::rejectBox(float x0, float y0, float z0, float x1, float y1,
                               float z1) const {
#ifdef RACER_NO_GROUND_CULL
  (void)x0;
  (void)y0;
  (void)z0;
  (void)x1;
  (void)y1;
  (void)z1;
  return false;
#else
  x0 -= kCullPad;
  x1 += kCullPad;
  z0 -= kCullPad;
  z1 += kCullPad;
  y0 -= kCullPadY;
  y1 += kCullPadY;
  float cx = eyePos.x < x0 ? x0 : (eyePos.x > x1 ? x1 : eyePos.x);
  float cy = eyePos.y < y0 ? y0 : (eyePos.y > y1 ? y1 : eyePos.y);
  float cz = eyePos.z < z0 ? z0 : (eyePos.z > z1 ? z1 : eyePos.z);
  float dx = eyePos.x - cx, dy = eyePos.y - cy, dz = eyePos.z - cz;
  if (dx * dx + dy * dy + dz * dz <= kCullKeep * kCullKeep) return false;
  if (!renderer) return false;
  const Tyra::Plane* planes = renderer->renderer3D.frustumPlanes.getAll();
  const float xs[2] = {x0, x1};
  const float ys[2] = {y0, y1};
  const float zs[2] = {z0, z1};
  for (int p = 0; p < 6; p++) {
    bool inside = false;
    for (int c = 0; c < 8; c++) {
      Vec4 corner(xs[c & 1], ys[(c >> 1) & 1], zs[c >> 2], 1.0F);
      if (planes[p].distanceTo(corner) > 0.0F) {
        inside = true;
        break;
      }
    }
    if (!inside) return true;
  }
  return false;
#endif
}

bool GroundRenderer::fineHidden(const FineSlot* s) const {
  float minY = 1.0e30F, maxY = -1.0e30F;
  for (int j = 0; j < kCorners; j++) {
    for (int i = 0; i < kCorners; i++) {
      float y = s->h[j][i];
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
  }
  if (s->detailVerts > 0 && s->dbuf >= 0) {
    const Vec4* dv = dbufs[s->dbuf].v;
    for (int i = 0; i < s->detailVerts; i++) {
      float y = dv[i].y;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
  }
  if (!(minY <= maxY)) return false;
  float apron = static_cast<float>(kApron) * Terrain::kCell;
  float x0 = static_cast<float>(s->cx) * kChunkSize - apron;
  float z0 = static_cast<float>(s->cz) * kChunkSize - apron;
  float x1 = static_cast<float>(s->cx + 1) * kChunkSize + apron;
  float z1 = static_cast<float>(s->cz + 1) * kChunkSize + apron;
  return rejectBox(x0, minY, z0, x1, maxY, z1);
}

void GroundRenderer::packRing(int fcx, int fcz) {
  if (!ringPackDirty && ringTileDirtyMask == 0u) return;
  const int loX = fcx - kRing;
  const int loZ = fcz - kRing;
  const int tx0 = floorDiv10(loX);
  const int tz0 = floorDiv10(loZ);
  // Always repack urgent tiles (enter/exit/edit) immediately; spread non-urgent
  // morph-only tile repacks at up to 4 tiles/frame so morph never spikes packRing.
  int nonUrgentLeft = 4;
  for (int dz = 0; dz < kTiles; dz++) {
    int tz = tz0 + dz;
    for (int dx = 0; dx < kTiles; dx++) {
      int tx = tx0 + dx;
      int g = ((tz & 3) << 2) | (tx & 3);
      unsigned int bit = 1u << g;
      if (ringTileTx[g] != tx || ringTileTz[g] != tz) {
        ringTileDirtyMask |= bit;
        ringTileUrgentMask |= bit;
      }
      if ((ringTileDirtyMask & bit) == 0u) continue;
      bool urgent = (ringTileUrgentMask & bit) != 0u;
      if (!urgent) {
        if (nonUrgentLeft <= 0) continue;
        nonUrgentLeft--;
      }
      int n = 0;
      float minY = 1.0e30F, maxY = -1.0e30F;
      int cx0 = tx * kPackTile;
      int cz0 = tz * kPackTile;
      int sj0 = ((cz0 % kRingSlots) + kRingSlots) % kRingSlots;
      int si0 = ((cx0 % kRingSlots) + kRingSlots) % kRingSlots;
      int sj = sj0;
      for (int j = 0; j < kPackTile; j++) {
        int cz = cz0 + j;
        int si = si0;
        for (int i = 0; i < kPackTile; i++) {
          int cx = cx0 + i;
          if (ringQMode[sj][si] == 1 && ringQX[sj][si] == cx && ringQZ[sj][si] == cz &&
              !findEditChunk(cx, cz)) {
            int k0 = (sj * kRingSlots + si) * 6;
            if (n + 6 > kRingGroupVerts) {
              printf("ASSERT ring tile %d verts %d\n", g, n + 6);
              for (;;) {
              }
            }
            for (int q = 0; q < 6; q++) {
              float y = ringTriV[k0 + q].y;
              if (y < minY) minY = y;
              if (y > maxY) maxY = y;
              ringPackV[g][n] = ringTriV[k0 + q];
              ringPackC[g][n] = ringTriC[k0 + q];
              n++;
            }
          }
          if (++si == kRingSlots) si = 0;
        }
        if (++sj == kRingSlots) sj = 0;
      }
      ringTileTx[g] = tx;
      ringTileTz[g] = tz;
      ringPackN[g] = n;
      ringMinY[g] = minY;
      ringMaxY[g] = maxY;
      ringX0[g] = cx0;
      ringZ0[g] = cz0;
      ringGDirty[g] = true;
      ringTileDirtyMask &= ~bit;
      ringTileUrgentMask &= ~bit;
      if (n > 0) {
        Gfx::syncRange(ringPackV[g], static_cast<unsigned>(n) * sizeof(Vec4));
        Gfx::syncRange(ringPackC[g], static_cast<unsigned>(n) * sizeof(Color));
      }
    }
  }
  ringPackDirty = (ringTileDirtyMask != 0u);
}

bool GroundRenderer::warmOuter(int fcx, int fcz, unsigned int maxCyc) {
  const unsigned int t0 = cyc();
  const int ox0 = (fcx >> 1) - kOuter, oz0 = (fcz >> 1) - kOuter;
  const int in0x = fcx - kRing + 1, in1x = fcx + kRing - 1;
  const int in0z = fcz - kRing + 1, in1z = fcz + kRing - 1;
  int warmed = 0;
  for (int j = 0; j < kOuterSide; j++) {
    int oz = oz0 + j;
    int cz0 = oz * 2;
    for (int i = 0; i < kOuterSide; i++) {
      int ox = ox0 + i;
      int cx0 = ox * 2;
      if (cx0 >= in0x && cx0 + 1 < in1x && cz0 >= in0z && cz0 + 1 < in1z) continue;
      if (editOuterDrawn(ox, oz)) continue;
      const int cos[4][2] = {{ox, oz}, {ox + 1, oz}, {ox, oz + 1}, {ox + 1, oz + 1}};
      for (int q = 0; q < 4; q++) {
        int ux = cos[q][0], uz = cos[q][1];
        int ui = ux & (kOuterCache - 1), uj = uz & (kOuterCache - 1);
        if (outerKeyX[uj][ui] == ux && outerKeyZ[uj][ui] == uz) continue;
        if (warmed > 0 && (cyc() - t0) >= maxCyc) return false;
        int b = 1;
        float h;
        Color c;
        outerCorner(ux, uz, &b, &h, &c);
        if (b == 0) warmed++;
      }
    }
  }
  return true;
}

void GroundRenderer::prefetchAhead(int fcx, int fcz, unsigned int maxCyc) {
  if (moveDx == 0 && moveDz == 0) return;
  const unsigned int t0 = cyc();
  float h;
  Color c;
  // Prefetch ring corners 1..2 rows ahead along travel direction.
  if (moveDx != 0) {
    int targetX = (moveDx > 0) ? (fcx + kRing + 1) : (fcx - kRing - 1);
    for (int off = 0; off < 2; off++) {
      int cx = targetX + off * moveDx;
      for (int j = -kRing; j <= kRing; j++) {
        int cz = fcz + j;
        if (!ringCached(cx, cz)) {
          ringCorner(cx, cz, &h, &c);
          if ((cyc() - t0) >= maxCyc) return;
        }
      }
    }
  }
  if (moveDz != 0) {
    int targetZ = (moveDz > 0) ? (fcz + kRing + 1) : (fcz - kRing - 1);
    for (int off = 0; off < 2; off++) {
      int cz = targetZ + off * moveDz;
      for (int i = -kRing; i <= kRing; i++) {
        int cx = fcx + i;
        if (!ringCached(cx, cz)) {
          ringCorner(cx, cz, &h, &c);
          if ((cyc() - t0) >= maxCyc) return;
        }
      }
    }
  }
  // Prefetch outer corners 1 step ahead along travel direction.
  int ox0 = (fcx >> 1) - kOuter, oz0 = (fcz >> 1) - kOuter;
  if (moveDx != 0) {
    int ox = (moveDx > 0) ? (ox0 + kOuterSide + 1) : (ox0 - 1);
    for (int j = 0; j <= kOuterSide; j++) {
      int b = 1;
      outerCorner(ox, oz0 + j, &b, &h, &c);
      if (b == 0 && (cyc() - t0) >= maxCyc) return;
    }
  }
  if (moveDz != 0) {
    int oz = (moveDz > 0) ? (oz0 + kOuterSide + 1) : (oz0 - 1);
    for (int i = 0; i <= kOuterSide; i++) {
      int b = 1;
      outerCorner(ox0 + i, oz, &b, &h, &c);
      if (b == 0 && (cyc() - t0) >= maxCyc) return;
    }
  }
}

// 0.08 units so the ring wins there and no crack opens at the T-junctions.
// Quads are written tile by tile so a frustum miss drops a whole tile and
// the DMA list has no hole where the inner ring already covers the ground.
void GroundRenderer::buildOuter(int fcx, int fcz) {
  outerFx = fcx;
  outerFz = fcz;
  outerPending = false;
  outerLag = false;
  outerBuiltFrame = frame;
  int budget = kOuterBudget;
  int n = 0;
  Vec4* v = &ringTriV[kRingSlots * kRingSlots * 6];
  Color* c = &ringTriC[kRingSlots * kRingSlots * 6];
  const int ox0 = (fcx >> 1) - kOuter, oz0 = (fcz >> 1) - kOuter;
  const int in0x = fcx - kRing + 1, in1x = fcx + kRing - 1;  // inner chunks
  const int in0z = fcz - kRing + 1, in1z = fcz + kRing - 1;
  const float e = 2.0F * kChunkSize;
  constexpr float kSink = 0.08F;
  for (int gz = 0; gz < kTiles; gz++) {
    for (int gx = 0; gx < kTiles; gx++) {
      int g = gz * kTiles + gx;
      int start = n;
      float minY = 1.0e30F, maxY = -1.0e30F;
      int tileOx = ox0 + gx * kTile;
      int tileOz = oz0 + gz * kTile;
      for (int j = 0; j < kTile; j++) {
        for (int i = 0; i < kTile; i++) {
          int ox = tileOx + i, oz = tileOz + j;
          int cx0 = ox * 2, cz0 = oz * 2;  // chunks cx0..cx0+1
          if (cx0 >= in0x && cx0 + 1 < in1x && cz0 >= in0z && cz0 + 1 < in1z) continue;
          if (editOuterDrawn(ox, oz)) continue;  // drawn from the chunk grids
          float h00, h10, h01, h11;
          Color a00, a10, a01, a11;
          if (!outerCorner(ox, oz, &budget, &h00, &a00) ||
              !outerCorner(ox + 1, oz, &budget, &h10, &a10) ||
              !outerCorner(ox, oz + 1, &budget, &h01, &a01) ||
              !outerCorner(ox + 1, oz + 1, &budget, &h11, &a11)) {
            outerPending = true;
            continue;
          }
          float xa = static_cast<float>(ox) * e, za = static_cast<float>(oz) * e;
          Vec4 p00(xa, h00 - kSink, za), p10(xa + e, h10 - kSink, za);
          Vec4 p01(xa, h01 - kSink, za + e), p11(xa + e, h11 - kSink, za + e);
          if (n + 6 > kOuterVerts) {
            printf("ASSERT outer verts %d\n", n + 6);
            for (;;) {
            }
          }
          float ys[4] = {p00.y, p10.y, p11.y, p01.y};
          for (int t = 0; t < 4; t++) {
            if (ys[t] < minY) minY = ys[t];
            if (ys[t] > maxY) maxY = ys[t];
          }
          v[n] = p00; c[n++] = a00;
          v[n] = p10; c[n++] = a10;
          v[n] = p11; c[n++] = a11;
          v[n] = p00; c[n++] = a00;
          v[n] = p11; c[n++] = a11;
          v[n] = p01; c[n++] = a01;
        }
      }
      outerOff[g] = start;
      outerCnt[g] = n - start;
      outerMinY[g] = minY;
      outerMaxY[g] = maxY;
      outerX0[g] = tileOx;
      outerZ0[g] = tileOz;
      outerDirty[g] = true;
    }
  }
  outerN = n;
  if (!outerPending) outerBootDone = true;
  int packed = 0;
  for (int g = 0; g < kGroups; g++) packed += outerCnt[g];
  if (packed != n) {
    printf("ASSERT outer pack packed=%d n=%d\n", packed, n);
    for (;;) {
    }
  }
  if (n > 0) {
    Gfx::syncRange(v, static_cast<unsigned>(n) * sizeof(Vec4));
    Gfx::syncRange(c, static_cast<unsigned>(n) * sizeof(Color));
  }
  ringChainDirty = true;
}

int GroundRenderer::buildNearCoarse(Vec4* nearV, Color* nearC) {
  nearQuads = 0;
  int ecx = static_cast<int>(floorf(eyePos.x / kChunkSize));
  int ecz = static_cast<int>(floorf(eyePos.z / kChunkSize));
  int n = 0;
  const float inv = 1.0F / static_cast<float>(kNearSub);
  float fx = eyeLook.x - eyePos.x, fy = eyeLook.y - eyePos.y, fz = eyeLook.z - eyePos.z;
  float fl = sqrtf(fx * fx + fy * fy + fz * fz);
  if (fl < 1e-4F) return 0;
  fx /= fl;
  fy /= fl;
  fz /= fl;
  // Would the cull drop it? A corner is risky when it sits close to the
  // camera plane for how far off-axis it is (the clip volume reaches about 4.6
  // units sideways per unit of depth); only quads with a risky corner and some part
  // in front of the camera are cut up.
  auto risky = [&](const Vec4& p, bool* front) {
    float dx = p.x - eyePos.x, dy = p.y - eyePos.y, dz = p.z - eyePos.z;
    float d = dx * fx + dy * fy + dz * fz;
    if (d > 0.1F) *front = true;
    float lx = dx - d * fx, ly = dy - d * fy, lz = dz - d * fz;
    float lat = sqrtf(lx * lx + ly * ly + lz * lz);
    return d < lat * 0.25F + 0.15F;
  };
  for (int cz = ecz - kNearR; cz <= ecz + kNearR; cz++) {
    for (int cx = ecx - kNearR; cx <= ecx + kNearR; cx++) {
      int si = ((cx % kRingSlots) + kRingSlots) % kRingSlots;
      int sj = ((cz % kRingSlots) + kRingSlots) % kRingSlots;
      if (ringQMode[sj][si] != 1 || ringQX[sj][si] != cx || ringQZ[sj][si] != cz) continue;
      int k = (sj * kRingSlots + si) * 6;
      const Vec4 p00 = ringTriV[k], p10 = ringTriV[k + 1], p11 = ringTriV[k + 2];
      const Vec4 p01 = ringTriV[k + 5];
      const Color c00 = ringTriC[k], c10 = ringTriC[k + 1], c11 = ringTriC[k + 2];
      const Color c01 = ringTriC[k + 5];
      bool front = false;
      bool r0 = risky(p00, &front), r1 = risky(p10, &front);
      bool r2 = risky(p11, &front), r3 = risky(p01, &front);
      if (!(r0 || r1 || r2 || r3) || !front) continue;
      nearQuads++;
      // Planar point on the quad's split (p00-p10-p11 when u >= v).
      auto at = [&](int iu, int iv, Vec4* pv, Color* pc) {
        float u = static_cast<float>(iu) * inv, v = static_cast<float>(iv) * inv;
        float h, r, g, b;
        if (iu >= iv) {
          h = p00.y + u * (p10.y - p00.y) + v * (p11.y - p10.y);
          r = c00.r + u * (c10.r - c00.r) + v * (c11.r - c10.r);
          g = c00.g + u * (c10.g - c00.g) + v * (c11.g - c10.g);
          b = c00.b + u * (c10.b - c00.b) + v * (c11.b - c10.b);
        } else {
          h = p00.y + v * (p01.y - p00.y) + u * (p11.y - p01.y);
          r = c00.r + v * (c01.r - c00.r) + u * (c11.r - c01.r);
          g = c00.g + v * (c01.g - c00.g) + u * (c11.g - c01.g);
          b = c00.b + v * (c01.b - c00.b) + u * (c11.b - c01.b);
        }
        *pv = Vec4(p00.x + u * kChunkSize, h, p00.z + v * kChunkSize);
        *pc = Color(r, g, b, 128.0F);
      };
      for (int iv = 0; iv < kNearSub; iv++) {
        for (int iu = 0; iu < kNearSub; iu++) {
          Vec4 q00, q10, q01, q11;
          Color d00, d10, d01, d11;
          at(iu, iv, &q00, &d00);
          at(iu + 1, iv, &q10, &d10);
          at(iu, iv + 1, &q01, &d01);
          at(iu + 1, iv + 1, &q11, &d11);
          nearV[n] = q00; nearC[n++] = d00;
          nearV[n] = q10; nearC[n++] = d10;
          nearV[n] = q11; nearC[n++] = d11;
          nearV[n] = q00; nearC[n++] = d00;
          nearV[n] = q11; nearC[n++] = d11;
          nearV[n] = q01; nearC[n++] = d01;
        }
      }
    }
  }
  n += buildSkirts(nearV + n, nearC + n, kNearVertsMax - n);
  if (n > 0) {
    Gfx::syncRange(nearV, static_cast<unsigned>(n) * sizeof(Vec4));
    Gfx::syncRange(nearC, static_cast<unsigned>(n) * sizeof(Color));
  }
  return n;
}



char GroundRenderer::debugChunk(int cx, int cz) const {
  for (int i = 0; i < kFineSlots; i++) {
    if (fine[i].valid && fine[i].cx == cx && fine[i].cz == cz && fine[i].used == frame) {
      return fine[i].buildRow >= 0 ? 'B' : 'F';
    }
  }
  int si = ((cx % kRingSlots) + kRingSlots) % kRingSlots;
  int sj = ((cz % kRingSlots) + kRingSlots) % kRingSlots;
  if (ringQMode[sj][si] == 1 && ringQX[sj][si] == cx && ringQZ[sj][si] == cz) return 'C';
  return '.';
}

// V1: ring corners near the ring's edge blend toward the outer LOD
// surface (2x2-chunk quads split p00-p10-p11 / p00-p11-p01), reaching it
// at the ring edge, so the switch to the outer LOD has no pop or poke-
// through. Even corners are outer corners already. Corners of edited
// chunks are left alone: the edit grids snap to the unmorphed corners.
void GroundRenderer::morphCorner(int cx, int cz, float* h, Color* c) {
#ifndef RACER_NO_OUTER_LOD
  if (!(cx & 1) && !(cz & 1)) return;
  // A corner is shared by 4 quads: memoise the morphed value for this frame
  // (same morph focus, same ring corners within a frame).
  const int mi = cx & (kRingCache - 1), mj = cz & (kRingCache - 1);
  if (morphMemoF[mj][mi] == morphEpoch && morphMemoX[mj][mi] == cx && morphMemoZ[mj][mi] == cz) {
    *h = morphMemoH[mj][mi];
    *c = morphMemoC[mj][mi];
    return;
  }
  morphMemoF[mj][mi] = morphEpoch;
  morphMemoX[mj][mi] = cx;
  morphMemoZ[mj][mi] = cz;
  morphMemoH[mj][mi] = *h;
  morphMemoC[mj][mi] = *c;
  if (morphFx == 0x7fffffff) return;
  int rx = cx - morphFx, rz = cz - morphFz;
  int a = rx < 0 ? -rx : rx, b = rz < 0 ? -rz : rz;
  int m = a > b ? a : b;
  if (m <= kOuterMorph0) return;
  float t = static_cast<float>(m - kOuterMorph0) / static_cast<float>(kRing - kOuterMorph0);
  if (t > 1.0F) t = 1.0F;
  if (editChunkN > 0) {
    for (int dz = -1; dz <= 0; dz++)
      for (int dx = -1; dx <= 0; dx++)
        if (findEditChunk(cx + dx, cz + dz)) return;
  }
  int ex = cx & ~1, ez = cz & ~1;
  if (editCornerN > 0) {
    if (findEditCorner(ex, ez) || findEditCorner(ex + 2, ez) || findEditCorner(ex, ez + 2) ||
        findEditCorner(ex + 2, ez + 2))
      return;
  }
  // Only fetch the 2 even corners actually used by the split diagonal (p00-p11):
  // (odd,even) -> avg(e00, e10); (even,odd) -> avg(e00, e01); (odd,odd) -> avg(e00, e11).
  float ea, eb;
  Color ka, kb;
  ringCorner(ex, ez, &ea, &ka);
  int ex2 = (cx & 1) ? (ex + 2) : ex;
  int ez2 = (cz & 1) ? (ez + 2) : ez;
  ringCorner(ex2, ez2, &eb, &kb);
  float ht = 0.5F * (ea + eb);
  Color kt(0.5F * (ka.r + kb.r), 0.5F * (ka.g + kb.g), 0.5F * (ka.b + kb.b), 128.0F);
  *h += (ht - *h) * t;
  *c = lerpColor(*c, kt, t);
  morphMemoH[mj][mi] = *h;
  morphMemoC[mj][mi] = *c;
#else
  (void)cx; (void)cz; (void)h; (void)c;
#endif
}

// V1: crack skirts. Each fine-patch edge that faces a coarse quad gets a
// thin double-sided wall hanging under it, so a T-junction pixel crack
// shows ground colour instead of the clear colour. The edge is sampled at
// every 4th fine corner (on the straight coarse edge, or on the edited
// edge profile's 5 grid points).
int GroundRenderer::buildSkirts(Vec4* v, Color* c, int cap) {
  int n = 0;
  constexpr float kDrop = 0.6F;
  const float d = Terrain::kCell * kFineStep;
  for (int k = 0; k < skirtSelN; k++) {
    const FineSlot* s = skirtSel[k];
    if (!s || !s->valid || s->used != frame) continue;
    float bx = static_cast<float>(s->cx) * kChunkSize;
    float bz = static_cast<float>(s->cz) * kChunkSize;
    for (int e = 0; e < 4; e++) {
      if (s->mask & (1 << e)) continue;
      for (int seg = 0; seg < 4; seg++) {
        if (n + 12 > cap) return n;
        int t0 = seg * 4, t1 = t0 + 4;
        int i0, j0, i1, j1;
        if (e == 0) { i0 = 0; i1 = 0; j0 = t0; j1 = t1; }
        else if (e == 1) { i0 = kFineQuads; i1 = kFineQuads; j0 = t0; j1 = t1; }
        else if (e == 2) { j0 = 0; j1 = 0; i0 = t0; i1 = t1; }
        else { j0 = kFineQuads; j1 = kFineQuads; i0 = t0; i1 = t1; }
        Vec4 a(bx + i0 * d, s->h[j0 + 1][i0 + 1], bz + j0 * d);
        Vec4 b(bx + i1 * d, s->h[j1 + 1][i1 + 1], bz + j1 * d);
        Vec4 a2(a.x, a.y - kDrop, a.z), b2(b.x, b.y - kDrop, b.z);
        Color ca = s->col[j0][i0], cb = s->col[j1][i1];
        v[n] = a; c[n++] = ca;  v[n] = b; c[n++] = cb;  v[n] = b2; c[n++] = cb;
        v[n] = a; c[n++] = ca;  v[n] = b2; c[n++] = cb; v[n] = a2; c[n++] = ca;
        v[n] = a; c[n++] = ca;  v[n] = b2; c[n++] = cb; v[n] = b; c[n++] = cb;
        v[n] = a; c[n++] = ca;  v[n] = a2; c[n++] = ca; v[n] = b2; c[n++] = cb;
      }
    }
  }
  return n;
}

void GroundRenderer::writeRingQuad(int si, int sj, int cx, int cz, bool live) {
  int k0 = (sj * kRingSlots + si) * 6;
  int k = k0;
  if (ringQMode[sj][si] == 1) ringLive--;
  ringQX[sj][si] = cx;
  ringQZ[sj][si] = cz;
  ringQMode[sj][si] = live ? 1 : 0;
  ringPackDirty = true;
  {
    unsigned int bit = 1u << ringTileSlot(cx, cz);
    ringTileDirtyMask |= bit;
    ringTileUrgentMask |= bit;
  }
  float xa = static_cast<float>(cx) * kChunkSize;
  float za = static_cast<float>(cz) * kChunkSize;
  if (!live) {
    // Degenerate: every vertex on one point, nothing reaches the GS.
    Vec4 p(xa, -1000.0F, za);
    for (int q = 0; q < 6; q++) ringTriV[k + q] = p;
#ifndef RACER_HF
    Gfx::syncRange(&ringTriV[k0], 6 * sizeof(Vec4));
#endif
    ringChainDirty = true;
    return;
  }
  ringLive++;
  float h00, h10, h01, h11;
  Color a00, a10, a01, a11;
  ringCorner(cx, cz, &h00, &a00);
  ringCorner(cx + 1, cz, &h10, &a10);
  ringCorner(cx, cz + 1, &h01, &a01);
  ringCorner(cx + 1, cz + 1, &h11, &a11);
  morphCorner(cx, cz, &h00, &a00);
  morphCorner(cx + 1, cz, &h10, &a10);
  morphCorner(cx, cz + 1, &h01, &a01);
  morphCorner(cx + 1, cz + 1, &h11, &a11);
  Vec4 p00(xa, h00, za), p10(xa + kChunkSize, h10, za);
  Vec4 p01(xa, h01, za + kChunkSize), p11(xa + kChunkSize, h11, za + kChunkSize);
  ringTriV[k] = p00; ringTriC[k++] = a00;
  ringTriV[k] = p10; ringTriC[k++] = a10;
  ringTriV[k] = p11; ringTriC[k++] = a11;
  ringTriV[k] = p00; ringTriC[k++] = a00;
  ringTriV[k] = p11; ringTriC[k++] = a11;
  ringTriV[k] = p01; ringTriC[k++] = a01;
#ifndef RACER_HF
  if (!ringBatchSync) {
    Gfx::syncRange(&ringTriV[k0], 6 * sizeof(Vec4));
    Gfx::syncRange(&ringTriC[k0], 6 * sizeof(Color));
  }
#endif
  ringChainDirty = true;
}

}  // namespace Racer
