#include "racer_terrain.hpp"

#include <math.h>
#include <string.h>

namespace Racer {
namespace Terrain {

const MaterialProps kMaterials[MatCount] = {
    {"rock", 2600, 10.0F},
    {"soil", 1500, 0.70F},   // ~35 deg
    {"snow", 150, 0.53F},    // ~28 deg, fresh powder
    {"rubble", 1800, 0.78F}, // ~38 deg, ripped rock (2600 solid, swell 1.44)
};

namespace {

struct Chunk {
  int cx, cz;
  bool live;
  unsigned int ver;  // bumped on every edit (renderer re-meshes on change)
  // Cells changed since the renderer last asked, local coords, including a
  // kDirtyApron-cell apron into the neighbours (their edits move this
  // chunk's border normals). full: everything (new or restored chunk).
  bool dirty, dirtyFull;
  bool gaps;  // some column may have air between spans (undercut, tunnel)
  short dx0, dz0, dx1, dz1;
  long long baseSnowG;
  Column col[kChunkCells * kChunkCells];
};

constexpr int kHashSize = 128;  // power of two, > kChunkPool
constexpr int kCols = kChunkCells * kChunkCells;
Chunk gPool[kChunkPool];
int gSlots = 0;                 // pool slots ever handed out
int gUsed = 0;                  // live (stored, complete) chunks
short gHash[kHashSize];         // pool index + 1, 0 = empty

// Evicted chunks: only their edited columns, packed into an arena. The
// chunk comes back (generator + these columns) when something nears it.
struct Rec {
  int cx, cz;
  int off, bytes;
  long long baseG, nowG;  // snow baseline and current snow, for the check
};
constexpr int kMaxRecs = 256;
constexpr int kArenaBytes = 1536 * 1024;
Rec gRecs[kMaxRecs];
int gRecCount = 0;
unsigned char gArena[kArenaBytes];
int gArenaUsed = 0;
long long gEvBaseG = 0;
long long gEvNowG = 0;
int gEvictions = 0;
int gRestores = 0;
int gSyncFills = 0;
unsigned int gVerCounter = 1;  // chunks an edit had to wait for (a hitch each)

// One chunk at a time is filled a slice per frame (no hitch); an edit that
// needs it right now finishes it on the spot.
struct Pending {
  bool active;
  int slot, cx, cz, next, rec;
} gPend = {};
float gSimX = 0.0F;
float gSimZ = 0.0F;
int gRefused = 0;
int gLostG = 0;
bool gDirty = false;
int gDx0, gDz0, gDx1, gDz1;

inline unsigned int hashOf(int cx, int cz) {
  unsigned int h = static_cast<unsigned int>(cx) * 73856093u ^
                   static_cast<unsigned int>(cz) * 19349663u;
  return h & (kHashSize - 1);
}

inline int chunkCoord(int i) { return i >> kChunkShift; }  // floor for ints

Chunk* gLast = nullptr;  // one-entry cache: most lookups hit the same chunk

Chunk* findChunk(int cx, int cz) {
  if (gLast && gLast->cx == cx && gLast->cz == cz) return gLast;
  unsigned int h = hashOf(cx, cz);
  for (int probe = 0; probe < kHashSize; probe++) {
    short e = gHash[(h + probe) & (kHashSize - 1)];
    if (e == 0) return nullptr;
    Chunk* c = &gPool[e - 1];
    if (c->cx == cx && c->cz == cz) {
      gLast = c;
      return c;
    }
  }
  return nullptr;
}

// Snow depth of the generated cover, metres. Varies a little so the snow is
// not a perfectly even sheet.
float snowDepthM(float x, float z) {
  return 0.45F + 0.10F * sinf(x * 0.21F) * cosf(z * 0.17F);
}

void buildColumn(int ix, int iz, Column* c) {
  c->pad[0] = 0;
  float x = cellCentre(ix);
  float z = cellCentre(iz);
  float h = generator(x, z);
  int snowG = static_cast<int>(snowDepthM(x, z) * kCellAreaM2 *
                               kMaterials[MatSnow].densityKgM3 * 1000.0F +
                               0.5F);
  float snowT = thicknessOf(snowG, kMaterials[MatSnow].densityKgM3);
  float soilT = 1.2F * kUnitsPerMetre;
  float rockT = 4.0F * kUnitsPerMetre;
  float snowBot = h - snowT;
  float soilBot = snowBot - soilT;
  float rockBot = soilBot - rockT;
  c->n = 3;
  c->pad[0] = 0;
  c->s[0] = {rockBot, soilBot,
             massOf(rockT, kMaterials[MatRock].densityKgM3),
             kMaterials[MatRock].densityKgM3, MatRock, 0};
  c->s[1] = {soilBot, snowBot,
             massOf(soilT, kMaterials[MatSoil].densityKgM3),
             kMaterials[MatSoil].densityKgM3, MatSoil, 0};
  // The snow top is the generator height exactly, so untouched ground and
  // a freshly allocated chunk agree.
  c->s[2] = {snowBot, h, snowG, kMaterials[MatSnow].densityKgM3, MatSnow, 0};
}

long long chunkSnow(const Chunk& ch) {
  long long g = 0;
  for (int i = 0; i < kChunkCells * kChunkCells; i++) {
    const Column& c = ch.col[i];
    for (int s = 0; s < c.n; s++) {
      if (c.s[s].mat == MatSnow) g += c.s[s].massG;
    }
  }
  return g;
}

void rebuildHash() {
  memset(gHash, 0, sizeof(gHash));
  gLast = nullptr;
  for (int i = 0; i < gSlots; i++) {
    if (!gPool[i].live) continue;
    unsigned int h = hashOf(gPool[i].cx, gPool[i].cz);
    for (int probe = 0; probe < kHashSize; probe++) {
      short& e = gHash[(h + probe) & (kHashSize - 1)];
      if (e == 0) {
        e = static_cast<short>(i + 1);
        break;
      }
    }
  }
}

int findRec(int cx, int cz) {
  for (int i = 0; i < gRecCount; i++) {
    if (gRecs[i].cx == cx && gRecs[i].cz == cz) return i;
  }
  return -1;
}

constexpr int kSpanBytes = 12;  // bot, massG, dens, mat, flags (top derived)

int editedPayloadBytes(const Chunk& ch) {
  int bytes = 0;
  for (int i = 0; i < kCols; i++) {
    if (ch.col[i].pad[0] & 1) bytes += 4 + kSpanBytes * ch.col[i].n;
  }
  return bytes;
}

int writeEditedPayload(const Chunk& ch, unsigned char* w) {
  unsigned char* start = w;
  for (int i = 0; i < kCols; i++) {
    const Column& c = ch.col[i];
    if (!(c.pad[0] & 1)) continue;
    w[0] = static_cast<unsigned char>(i & 0xff);
    w[1] = static_cast<unsigned char>(i >> 8);
    w[2] = c.n;
    w[3] = 0;
    w += 4;
    for (int k = 0; k < c.n; k++) {
      memcpy(w, &c.s[k].bot, 4);
      memcpy(w + 4, &c.s[k].massG, 4);
      memcpy(w + 8, &c.s[k].dens, 2);
      w[10] = c.s[k].mat;
      w[11] = c.s[k].flags;
      w += kSpanBytes;
    }
  }
  return static_cast<int>(w - start);
}

void compactArena() {
  // Records sorted by offset, slid down over the gaps.
  for (int i = 1; i < gRecCount; i++) {
    Rec r = gRecs[i];
    int j = i - 1;
    while (j >= 0 && gRecs[j].off > r.off) {
      gRecs[j + 1] = gRecs[j];
      j--;
    }
    gRecs[j + 1] = r;
  }
  int at = 0;
  for (int i = 0; i < gRecCount; i++) {
    if (gRecs[i].off != at) memmove(gArena + at, gArena + gRecs[i].off, gRecs[i].bytes);
    gRecs[i].off = at;
    at += gRecs[i].bytes;
  }
  gArenaUsed = at;
}

bool evictSlot(int slot) {
  Chunk& ch = gPool[slot];
  int bytes = editedPayloadBytes(ch);
  if (gRecCount >= kMaxRecs) return false;
  if (gArenaUsed + bytes > kArenaBytes) compactArena();
  if (gArenaUsed + bytes > kArenaBytes) return false;
  writeEditedPayload(ch, gArena + gArenaUsed);
  Rec& r = gRecs[gRecCount++];
  r.cx = ch.cx;
  r.cz = ch.cz;
  r.off = gArenaUsed;
  r.bytes = bytes;
  r.baseG = ch.baseSnowG;
  r.nowG = chunkSnow(ch);
  gArenaUsed += bytes;
  gEvBaseG += r.baseG;
  gEvNowG += r.nowG;
  ch.live = false;
  gUsed--;
  gEvictions++;
  rebuildHash();
  return true;
}

void restoreInto(Chunk& ch, int ri) {
  Rec r = gRecs[ri];
  const unsigned char* p = gArena + r.off;
  const unsigned char* end = p + r.bytes;
  while (p < end) {
    int i = p[0] | (p[1] << 8);
    Column& c = ch.col[i];
    c.n = p[2];
    c.pad[0] = 1;
    p += 4;
    for (int k = 0; k < c.n; k++) {
      memcpy(&c.s[k].bot, p, 4);
      memcpy(&c.s[k].massG, p + 4, 4);
      memcpy(&c.s[k].dens, p + 8, 2);
      c.s[k].mat = p[10];
      c.s[k].flags = p[11];
      c.s[k].top = c.s[k].bot + thicknessOf(c.s[k].massG, c.s[k].dens);
      p += kSpanBytes;
    }
  }
  ch.baseSnowG = r.baseG;
  gEvBaseG -= r.baseG;
  gEvNowG -= r.nowG;
  gRecs[ri] = gRecs[--gRecCount];  // arena bytes stay until compaction
  gRestores++;
}

// A pool slot for a new chunk: a free one, else evict the stored chunk
// farthest from the sim centre. -1 if nothing can be evicted.
int takeSlot() {
  if (gSlots < kChunkPool) return gSlots++;
  int best = -1;
  float bestD = -1.0F;
  for (int i = 0; i < gSlots; i++) {
    if (!gPool[i].live) return i;
    float x = (static_cast<float>(gPool[i].cx) + 0.5F) * kCell * kChunkCells - gSimX;
    float z = (static_cast<float>(gPool[i].cz) + 0.5F) * kCell * kChunkCells - gSimZ;
    float d = x * x + z * z;
    if (d > bestD) {
      bestD = d;
      best = i;
    }
  }
  if (best < 0 || !evictSlot(best)) return -1;
  return best;
}

bool beginChunk(int cx, int cz) {
  if (gPend.active) return false;
  int slot = takeSlot();
  if (slot < 0) return false;
  gPend.active = true;
  gPend.slot = slot;
  gPend.cx = cx;
  gPend.cz = cz;
  gPend.next = 0;
  gPend.rec = findRec(cx, cz);
  gPool[slot].live = false;
  gPool[slot].cx = cx;
  gPool[slot].cz = cz;
  return true;
}

void stepPending(int budget) {
  if (!gPend.active) return;
  Chunk& ch = gPool[gPend.slot];
  int x0 = gPend.cx << kChunkShift;
  int z0 = gPend.cz << kChunkShift;
  int end = gPend.next + budget;
  if (end > kCols) end = kCols;
  for (int i = gPend.next; i < end; i++) {
    buildColumn(x0 + (i & (kChunkCells - 1)), z0 + (i >> kChunkShift), &ch.col[i]);
  }
  gPend.next = end;
  if (end < kCols) return;
  int ri = findRec(gPend.cx, gPend.cz);  // index may have moved
  if (ri >= 0) {
    restoreInto(ch, ri);
  } else {
    ch.baseSnowG = chunkSnow(ch);
  }
  ch.live = true;
  ch.ver = ++gVerCounter;
  ch.dirty = true;
  ch.dirtyFull = true;
  ch.gaps = ri >= 0;  // restored edits may hold roofs; fresh ground has none
  gUsed++;
  gPend.active = false;
  rebuildHash();
}

Chunk* ensureChunk(int cx, int cz) {
  Chunk* f = findChunk(cx, cz);
  if (f) return f;
  gSyncFills++;
  if (gPend.active) {
    bool same = gPend.cx == cx && gPend.cz == cz;
    stepPending(kCols);
    if (same) return findChunk(cx, cz);
  }
  if (!beginChunk(cx, cz)) return nullptr;
  stepPending(kCols);
  return findChunk(cx, cz);
}

inline Column* storedColumn(int ix, int iz) {
  Chunk* ch = findChunk(chunkCoord(ix), chunkCoord(iz));
  if (!ch) return nullptr;
  int lx = ix & (kChunkCells - 1);
  int lz = iz & (kChunkCells - 1);
  return &ch->col[lz * kChunkCells + lx];
}

constexpr int kDirtyApron = 3;
constexpr float kThinCapM = 0.10F;  // a snow cap this thin is moved aside to free a span for a cut

void growDirty(Chunk* ch, int lx, int lz) {
  ch->ver = ++gVerCounter;
  if (!ch->dirty) {
    ch->dirty = true;
    ch->dx0 = ch->dx1 = static_cast<short>(lx);
    ch->dz0 = ch->dz1 = static_cast<short>(lz);
    return;
  }
  if (lx < ch->dx0) ch->dx0 = static_cast<short>(lx);
  if (lx > ch->dx1) ch->dx1 = static_cast<short>(lx);
  if (lz < ch->dz0) ch->dz0 = static_cast<short>(lz);
  if (lz > ch->dz1) ch->dz1 = static_cast<short>(lz);
}

void markDirty(int ix, int iz) {
  int cx = chunkCoord(ix), cz = chunkCoord(iz);
  int lx = ix & (kChunkCells - 1), lz = iz & (kChunkCells - 1);
  Chunk* ch = findChunk(cx, cz);
  if (ch) growDirty(ch, lx, lz);
  // Neighbours whose apron holds this cell.
  int ox0 = lx < kDirtyApron ? -1 : 0, ox1 = lx >= kChunkCells - kDirtyApron ? 1 : 0;
  int oz0 = lz < kDirtyApron ? -1 : 0, oz1 = lz >= kChunkCells - kDirtyApron ? 1 : 0;
  if (ox0 | ox1 | oz0 | oz1) {
    for (int oz = oz0; oz <= oz1; oz++) {
      for (int ox = ox0; ox <= ox1; ox++) {
        if (ox == 0 && oz == 0) continue;
        Chunk* nb = findChunk(cx + ox, cz + oz);
        if (nb) growDirty(nb, lx - ox * kChunkCells, lz - oz * kChunkCells);
      }
    }
    gLast = ch;
  }
  if (!gDirty) {
    gDx0 = gDx1 = ix;
    gDz0 = gDz1 = iz;
    gDirty = true;
    return;
  }
  if (ix < gDx0) gDx0 = ix;
  if (ix > gDx1) gDx1 = ix;
  if (iz < gDz0) gDz0 = iz;
  if (iz > gDz1) gDz1 = iz;
}

inline void refreshTop(Span* s) { s->top = s->bot + thicknessOf(s->massG, s->dens); }

}  // namespace

namespace {

inline float smooth01(float t) {
  if (t <= 0.0F) return 0.0F;
  if (t >= 1.0F) return 1.0F;
  return t * t * (3.0F - 2.0F * t);
}

inline float smoothstep(float a, float b, float x) {
  if (x <= a) return 0.0F;
  if (x >= b) return 1.0F;
  float t = (x - a) / (b - a);
  return t * t * (3.0F - 2.0F * t);
}

// Fast smooth radial bump (C1, compact support at r = radius): avoids expf.
inline float ridgeBump(float x, float z, float cx, float cz, float invR2, float amp) {
  float dx = x - cx, dz = z - cz;
  float u = (dx * dx + dz * dz) * invR2;
  if (u >= 1.0F) return 0.0F;
  float t = 1.0F - u;
  return amp * t * t * t;
}

// Spawn-yard original analytic height (preserved bit-identical for r <= 130 u).
inline float spawnGenerator(float x, float z) {
  float h = 0.0F;
  h += 4.2F * sinf(x * 0.045F) * cosf(z * 0.038F);
  h += 6.5F * sinf(x * 0.017F + 0.6F) * sinf(z * 0.015F);
  h += 2.0F * sinf(x * 0.09F + z * 0.06F);
  float dx = x - 95.0F, dz = z - 70.0F;
  float d1 = dx * dx + dz * dz;
  if (d1 < 43200.0F) h += 46.0F * expf(-d1 * (1.0F / 2400.0F));
  float dx2 = x + 120.0F, dz2 = z - 30.0F;
  float d2 = dx2 * dx2 + dz2 * dz2;
  if (d2 < 68400.0F) h += 24.0F * expf(-d2 * (1.0F / 3800.0F));
  float dx3 = x - 20.0F, dz3 = z + 110.0F;
  float d3 = dx3 * dx3 + dz3 * dz3;
  if (d3 < 50400.0F) h += 16.0F * expf(-d3 * (1.0F / 2800.0F));
  return h;
}

// Grand Alpine Loop Trail (~3.5 km closed loop) + Spawn Connector Spur.
// Waypoints carry (x, z, targetY) so the graded roadbed has smooth driveable climbs.
struct TrailWp {
  float x, z, y;
};
constexpr TrailWp kLoopWps[] = {
    {-145.0F,  165.0F,  -2.0F},  // 0: Cabin Village
    {-235.0F,  215.0F,  -8.0F},  // 1: Mirror Lake East Pier
    {-360.0F,  125.0F,  -8.5F},  // 2: Mirror Lake South Shore
    {-500.0F,  250.0F,  -7.5F},  // 3: Mirror Lake West Rim
    {-360.0F,  420.0F,   4.0F},  // 4: North Lake Overlook
    {-120.0F,  510.0F,  18.0F},  // 5: North Pass
    { 160.0F,  490.0F,  28.0F},  // 6: Ridge Traverse
    { 360.0F,  440.0F,  34.0F},  // 7: Summit Overlook
    { 540.0F,  250.0F,  20.0F},  // 8: East Ridge Switchback
    { 600.0F,  -20.0F,   4.0F},  // 9: East Descent
    { 480.0F, -280.0F, -10.0F},  // 10: Timber Valley Entry
    { 220.0F, -370.0F, -14.0F},  // 11: Timber Valley East
    {-100.0F, -355.0F, -13.0F},  // 12: Timber Valley West
    {-360.0F, -230.0F,  -8.0F},  // 13: Southwest Bend
    {-330.0F,  -20.0F,  -4.0F},  // 14: West Meadow
    {-220.0F,   95.0F,  -3.0F},  // 15: Village Approach
};
constexpr int kLoopN = static_cast<int>(sizeof(kLoopWps) / sizeof(kLoopWps[0]));

constexpr TrailWp kSpurWps[] = {
    {  10.0F, -165.0F,  -2.5F},  // Spawn South Loop junction
    {  70.0F, -255.0F,  -9.0F},  // Valley ramp
    { 150.0F, -365.0F, -13.5F},  // Joins Timber Valley straightaway
};
constexpr int kSpurN = static_cast<int>(sizeof(kSpurWps) / sizeof(kSpurWps[0]));

struct TrailSeg {
  float ax, az, ay, abx, abz, dy, invAb2;
  float minX, maxX, minZ, maxZ;
};
constexpr int kTotalTrailSegs = kLoopN + (kSpurN - 1);
TrailSeg gTrailSegs[kTotalTrailSegs];
bool gTrailSegsInit = false;

void initTrailSegs() {
  int k = 0;
  auto add = [&](const TrailWp& a, const TrailWp& b) {
    TrailSeg& s = gTrailSegs[k++];
    s.ax = a.x; s.az = a.z; s.ay = a.y;
    s.abx = b.x - a.x; s.abz = b.z - a.z; s.dy = b.y - a.y;
    float ab2 = s.abx * s.abx + s.abz * s.abz;
    s.invAb2 = ab2 > 1e-4F ? (1.0F / ab2) : 0.0F;
    s.minX = (a.x < b.x ? a.x : b.x) - 24.0F;
    s.maxX = (a.x > b.x ? a.x : b.x) + 24.0F;
    s.minZ = (a.z < b.z ? a.z : b.z) - 24.0F;
    s.maxZ = (a.z > b.z ? a.z : b.z) + 24.0F;
  };
  for (int i = 0; i < kLoopN; i++) add(kLoopWps[i], kLoopWps[(i + 1) % kLoopN]);
  for (int i = 0; i + 1 < kSpurN; i++) add(kSpurWps[i], kSpurWps[i + 1]);
  gTrailSegsInit = true;
}

inline void sampleTrail(float x, float z, float* outD2, float* outY) {
  *outD2 = 1.0e9F;
  *outY = 0.0F;
  // Fast global AABB reject for the loop + spur.
  if (x < -530.0F || x > 630.0F || z < -400.0F || z > 540.0F) return;
  if (!gTrailSegsInit) initTrailSegs();
  float bestD2 = 1.0e9F;
  float bestY = 0.0F;
  for (int i = 0; i < kTotalTrailSegs; i++) {
    const TrailSeg& s = gTrailSegs[i];
    if (x < s.minX || x > s.maxX || z < s.minZ || z > s.maxZ) continue;
    float t = ((x - s.ax) * s.abx + (z - s.az) * s.abz) * s.invAb2;
    if (t < 0.0F) t = 0.0F;
    else if (t > 1.0F) t = 1.0F;
    float dx = x - (s.ax + s.abx * t);
    float dz = z - (s.az + s.abz * t);
    float d2 = dx * dx + dz * dz;
    if (d2 < bestD2) {
      bestD2 = d2;
      bestY = s.ay + s.dy * (t * t * (3.0F - 2.0F * t));
    }
  }
  *outD2 = bestD2;
  *outY = bestY;
}

// Mirror Lake (West-Northwest frozen glacier lake) & South Tarn (Southeast alpine pond).
constexpr float kInvMirrorRx2 = 1.0F / (135.0F * 135.0F);
constexpr float kInvMirrorRz2 = 1.0F / (102.0F * 102.0F);
constexpr float kInvTarnR2 = 1.0F / (72.0F * 72.0F);

inline float mirrorLakeU(float x, float z) {
  float dx = x + 360.0F;
  if (dx < -240.0F || dx > 240.0F) return 4.0F;
  float dz = z - 260.0F;
  if (dz < -240.0F || dz > 240.0F) return 4.0F;
  // Slight rotation for organic glacial cirque shape.
  float rx = dx * 0.94F + dz * 0.34F;
  float rz = -dx * 0.34F + dz * 0.94F;
  return (rx * rx) * kInvMirrorRx2 + (rz * rz) * kInvMirrorRz2;
}

inline float southTarnU(float x, float z) {
  float dx = x - 560.0F;
  if (dx < -130.0F || dx > 130.0F) return 4.0F;
  float dz = z + 560.0F;
  if (dz < -130.0F || dz > 130.0F) return 4.0F;
  return (dx * dx + dz * dz) * kInvTarnR2;
}

}  // namespace

float trailBlend(float x, float z) {
  float d2, ry;
  sampleTrail(x, z, &d2, &ry);
  if (d2 >= 100.0F) return 0.0F;  // > 10 u
  float d = sqrtf(d2);
  return 1.0F - smoothstep(5.5F, 10.0F, d);
}

float lakeBlend(float x, float z) {
  float u1 = mirrorLakeU(x, z);
  float b1 = u1 < 1.15F ? (1.0F - smoothstep(0.82F, 1.06F, u1)) : 0.0F;
  float u2 = southTarnU(x, z);
  float b2 = u2 < 1.15F ? (1.0F - smoothstep(0.80F, 1.06F, u2)) : 0.0F;
  return b1 > b2 ? b1 : b2;
}

bool isIceAt(float x, float z) {
  return lakeBlend(x, z) >= 0.50F;
}

// Wider colour-only shore so snow drifts onto the ice edge. lakeBlend itself
// stays the prop / query mask.
float iceCover(float x, float z) {
  float u1 = mirrorLakeU(x, z);
  float b1 = u1 < 1.28F ? (1.0F - smoothstep(0.62F, 1.18F, u1)) : 0.0F;
  float u2 = southTarnU(x, z);
  float b2 = u2 < 1.28F ? (1.0F - smoothstep(0.58F, 1.18F, u2)) : 0.0F;
  return b1 > b2 ? b1 : b2;
}

float generator(float x, float z) {
  float r2 = x * x + z * z;
  // Spawn depot & training hills (r <= 130 u) stay 100% bit-identical.
  if (r2 <= 130.0F * 130.0F) {
    return spawnGenerator(x, z);
  }

  // Smooth transition from spawn plateau (130 u) into the 4 km x 4 km alpine world (220 u).
  float r = sqrtf(r2);
  float worldW = r < 220.0F ? smoothstep(130.0F, 220.0F, r) : 1.0F;

  // Multi-octave non-repeating macro terrain (incommensurate frequencies -> no tile repeat).
  float w = 0.0F;
  w += 13.5F * sinf(x * 0.0053F + 0.4F) * cosf(z * 0.0047F - 0.3F);
  w += 9.5F * sinf(x * 0.0091F - z * 0.0067F + 1.1F);
  w += 4.6F * cosf(x * 0.0173F + z * 0.0139F);
  w += 2.1F * sinf(x * 0.041F + 0.7F) * cosf(z * 0.037F);

  // Northwind Ridge & major alpine peaks (compact-support bumps, fast).
  w += ridgeBump(x, z,  490.0F,  630.0F, 1.0F / (340.0F * 340.0F), 78.0F);  // Northwind Summit
  w += ridgeBump(x, z,  -90.0F,  690.0F, 1.0F / (290.0F * 290.0F), 68.0F);  // Glacier Spire
  w += ridgeBump(x, z,  790.0F,  160.0F, 1.0F / (310.0F * 310.0F), 58.0F);  // East Crown
  w += ridgeBump(x, z, -760.0F,  420.0F, 1.0F / (340.0F * 340.0F), 64.0F);  // West Crag
  w += ridgeBump(x, z, -640.0F, -680.0F, 1.0F / (380.0F * 380.0F), 54.0F);  // Southwest Massif
  w += ridgeBump(x, z,  980.0F, -620.0F, 1.0F / (420.0F * 420.0F), 62.0F);  // Far SE Peak
  w += ridgeBump(x, z, -1100.0F, 950.0F, 1.0F / (480.0F * 480.0F), 74.0F);  // Far NW Peak
  w += ridgeBump(x, z, 1180.0F,  960.0F, 1.0F / (480.0F * 480.0F), 82.0F);  // Far NE Peak

  // Timber Valley: wide sweeping glacial valley across the south (x in [-850, 850]).
  if (x > -900.0F && x < 900.0F && z > -620.0F && z < -120.0F) {
    float zCenter = -360.0F + 75.0F * sinf(x * 0.0042F);
    float dzv = z - zCenter;
    float vx = 1.0F - smoothstep(550.0F, 880.0F, fabsf(x));
    float vz = 1.0F - smoothstep(0.0F, 165.0F, fabsf(dzv));
    w -= 18.0F * vx * vz;
  }

  // Outer Mountain Amphitheater Rim near +-2440 u world boundary.
  float ax = fabsf(x), az = fabsf(z);
  float edge = ax > az ? ax : az;
  if (edge > 1820.0F) {
    float rim = smoothstep(1820.0F, 2420.0F, edge);
    float crag = 0.72F + 0.28F * sinf(x * 0.011F + z * 0.009F);
    w += 84.0F * rim * rim * crag;
  }

  // Blend spawn formula into expanded world.
  float h = worldW < 1.0F ? (spawnGenerator(x, z) * (1.0F - worldW) + w * worldW) : w;

  // Carve Frozen Glacier Lakes (flat driveable ice sheet + gentle shoreline bowl).
  float u1 = mirrorLakeU(x, z);
  if (u1 < 2.25F) {
    float lb = 1.0F - smoothstep(0.88F, 2.25F, u1);
    h = h * (1.0F - lb) + (-10.0F) * lb;
  }
  float u2 = southTarnU(x, z);
  if (u2 < 2.25F) {
    float lb = 1.0F - smoothstep(0.88F, 2.25F, u2);
    h = h * (1.0F - lb) + (-6.0F) * lb;
  }

  // Grade the Grand Alpine Loop Trail + Spawn Connector Spur smoothly into the terrain.
  // Clamp cut/fill delta to +-10 u with a 28 u shoulder so ridges never form sheer cliff walls.
  float td2, trailY;
  sampleTrail(x, z, &td2, &trailY);
  if (td2 < 28.0F * 28.0F) {
    float td = sqrtf(td2);
    float tb = 1.0F - smoothstep(6.0F, 28.0F, td);
    float delta = trailY - h;
    if (delta > 10.0F) delta = 10.0F;
    else if (delta < -10.0F) delta = -10.0F;
    h += delta * tb;
  }

  return h;
}

namespace {
constexpr int kGenXZCache = 4096;
struct GenXZEntry {
  float x, z, h;
  unsigned char used;
};
GenXZEntry gGenXZ[kGenXZCache];

constexpr int kSurfCache = 2048;
struct SurfEntry {
  float x, z, h, r, g, b;
  unsigned char used;
};
SurfEntry gSurf[kSurfCache];

unsigned hashXZ(float x, float z) {
  union {
    float f;
    unsigned u;
  } ax, az;
  ax.f = x;
  az.f = z;
  return (ax.u * 73856093u ^ az.u * 19349663u);
}
}  // namespace

float generatorCached(float x, float z) {
  unsigned k = hashXZ(x, z) & (kGenXZCache - 1);
  GenXZEntry& e = gGenXZ[k];
  if (e.used && e.x == x && e.z == z) return e.h;
  e.x = x;
  e.z = z;
  e.h = generator(x, z);
  e.used = 1;
  return e.h;
}

void surfaceColor(float x, float z, float h, float* r, float* g, float* b) {
  unsigned k = (hashXZ(x, z) ^ hashXZ(h, 0.0F)) & (kSurfCache - 1);
  SurfEntry& e = gSurf[k];
  if (e.used && e.x == x && e.z == z && e.h == h) {
    *r = e.r;
    *g = e.g;
    *b = e.b;
    return;
  }
  // Base loose lavender-white snow (matches kSnowR/G/B).
  float sr = 226.0F, sg = 220.0F, sb = 236.0F;

  // Subtle regional snow tinting (altitude & valley depth).
  if (h > 32.0F) {
    float hi = smoothstep(32.0F, 68.0F, h);
    sr += (238.0F - sr) * hi;
    sg += (236.0F - sg) * hi;
    sb += (248.0F - sb) * hi;
  } else if (h < -8.0F) {
    float lo = smoothstep(-8.0F, -18.0F, h);
    sr += (208.0F - sr) * lo;
    sg += (212.0F - sg) * lo;
    sb += (232.0F - sb) * lo;
  }

  // Graded Buggy Trail: compacted gravel-snow track with lighter snow-packed centre.
  float tb = trailBlend(x, z);
  if (tb > 0.001F) {
    float tr = 182.0F, tg = 175.0F, tbCol = 176.0F;
    // Gentle non-repeating surface variation along the trail.
    float var = 6.0F * sinf(x * 0.083F + z * 0.067F);
    tr += var; tg += var * 0.9F; tbCol += var * 0.8F;
    sr += (tr - sr) * tb;
    sg += (tg - sg) * tb;
    sb += (tbCol - sb) * tb;
  }

  // Frozen lakes: blue-white ice, world-anchored cracks and wind streaks,
  // and a soft snow shore. Frequencies are incommensurate so the pattern
  // does not tile with the terrain texture.
  float lb = iceCover(x, z);
  if (lb > 0.001F) {
    float warp = 3.4F * sinf(x * 0.021F + z * 0.017F) + 2.1F * cosf(x * 0.013F - z * 0.019F);
    float crackA = fabsf(sinf((x + warp) * 0.093F + z * 0.061F));
    float crackB = fabsf(sinf(x * 0.047F - (z - warp) * 0.081F + 1.7F));
    float crack = crackA * crackB;
    crack = crack * crack;
    float streak = 0.5F + 0.5F * sinf(x * 0.028F - z * 0.033F + 0.6F * sinf(z * 0.011F));
    float depth = lakeBlend(x, z);
    float ir = 198.0F + 10.0F * streak - 28.0F * (1.0F - crack) * depth;
    float ig = 220.0F + 8.0F * streak - 18.0F * (1.0F - crack) * depth;
    float ib = 242.0F + 4.0F * streak - 6.0F * (1.0F - crack) * depth;
    // Snow drifts across the shore: broken ice edge, not a hard ring.
    float drift = 0.55F + 0.45F * sinf(x * 0.067F + z * 0.053F);
    float mix = lb;
    if (lb < 0.92F) mix *= 0.72F + 0.28F * drift;
    sr += (ir - sr) * mix;
    sg += (ig - sg) * mix;
    sb += (ib - sb) * mix;
  }

  *r = sr;
  *g = sg;
  *b = sb;
  e.x = x;
  e.z = z;
  e.h = h;
  e.r = sr;
  e.g = sg;
  e.b = sb;
  e.used = 1;
}

#ifndef RACER_SIM_REF
namespace {
// F2: generator() is three sin/cos products and three expf. relax() reaches
// it through every deposit's cap check (and through generated neighbours),
// several times per moved cell. It is a pure function of the cell, so a
// direct-mapped cache returns the identical float.
constexpr int kGenCache = 16384;  // 192 KB; fine rebuilds touch more cells than 4096
struct GenEntry {
  int ix, iz;
  float h;
};
GenEntry gGen[kGenCache];
bool gGenInit = false;

float genCell(int ix, int iz) {
  if (!gGenInit) {
    for (int i = 0; i < kGenCache; i++) gGen[i].ix = 0x7FFFFFFF;
    gGenInit = true;
  }
  unsigned int k = (static_cast<unsigned int>(ix) * 73856093u ^
                    static_cast<unsigned int>(iz) * 19349663u) & (kGenCache - 1);
  GenEntry& e = gGen[k];
  if (e.ix != ix || e.iz != iz) {
    e.ix = ix;
    e.iz = iz;
    e.h = generator(cellCentre(ix), cellCentre(iz));
  }
  return e.h;
}

// Top of a column without copying it: a stored column's top, or the
// generated column's top, which buildColumn sets to the generator exactly.
inline float topOrGen(int ix, int iz, bool* stored) {
  Column* c = anyEdits() ? storedColumn(ix, iz) : nullptr;
  *stored = c != nullptr;
  if (c && c->n > 0) return columnTop(*c);
  return genCell(ix, iz);
}
}  // namespace
#endif

float generatedCell(int ix, int iz) {
#ifndef RACER_SIM_REF
  return genCell(ix, iz);
#else
  return generator(cellCentre(ix), cellCentre(iz));
#endif
}

void init() {
  memset(gHash, 0, sizeof(gHash));
  gLast = nullptr;
  gUsed = 0;
  gSlots = 0;
  gRecCount = 0;
  gArenaUsed = 0;
  gEvBaseG = 0;
  gEvNowG = 0;
  gEvictions = 0;
  gRestores = 0;
  gSyncFills = 0;
  gPend = {};
  gRefused = 0;
  gLostG = 0;
  gDirty = false;
}

void setSimCenter(float x, float z) {
  gSimX = x;
  gSimZ = z;
}

float thicknessOf(int massG, unsigned short dens) {
  // grams -> kg, / (kg/m^3 * m^2) -> metres -> units
  return (static_cast<float>(massG) * 0.001F) /
         (static_cast<float>(dens) * kCellAreaM2) * kUnitsPerMetre;
}

int massOf(float units, unsigned short dens) {
  if (units <= 0.0F) return 0;
  float m = units / kUnitsPerMetre * kCellAreaM2 * static_cast<float>(dens) *
            1000.0F;
  return static_cast<int>(m + 0.5F);
}

void columnAt(int ix, int iz, Column* out) {
  Column* c = anyEdits() ? storedColumn(ix, iz) : nullptr;
  if (c) {
    *out = *c;
  } else {
    buildColumn(ix, iz, out);
  }
}

float columnTop(const Column& c) {
  return c.n > 0 ? c.s[c.n - 1].top : -1000.0F;
}

bool anyEdits() { return gUsed > 0; }

bool chunkEdited(int ix, int iz) {
  return findChunk(chunkCoord(ix), chunkCoord(iz)) != nullptr;
}

float heightAt(float x, float z) {
  if (gUsed == 0) return generator(x, z);
  float fx = x / kCell - 0.5F;
  float fz = z / kCell - 0.5F;
  int ix = static_cast<int>(floorf(fx));
  int iz = static_cast<int>(floorf(fz));
  if (!chunkEdited(ix, iz) && !chunkEdited(ix + 1, iz) &&
      !chunkEdited(ix, iz + 1) && !chunkEdited(ix + 1, iz + 1)) {
    return generator(x, z);
  }
  float tx = fx - static_cast<float>(ix);
  float tz = fz - static_cast<float>(iz);
  Column c;
  columnAt(ix, iz, &c);
  float h00 = columnTop(c);
  columnAt(ix + 1, iz, &c);
  float h10 = columnTop(c);
  columnAt(ix, iz + 1, &c);
  float h01 = columnTop(c);
  columnAt(ix + 1, iz + 1, &c);
  float h11 = columnTop(c);
  float a = h00 + (h10 - h00) * tx;
  float b = h01 + (h11 - h01) * tx;
  return a + (b - a) * tz;
}

float solidTopAt(float x, float z) {
  Column c;
  columnAt(cellOf(x), cellOf(z), &c);
  for (int s = c.n - 1; s >= 0; s--) {
    if (c.s[s].mat != MatSnow) return c.s[s].top;
  }
  return c.n > 0 ? c.s[0].bot : generator(x, z);
}

Column* editColumn(int ix, int iz) {
  Column* c = storedColumn(ix, iz);
  if (c) {
    c->pad[0] |= 1;  // edited: kept if the chunk is ever evicted
    return c;
  }
  float dx = cellCentre(ix) - gSimX;
  float dz = cellCentre(iz) - gSimZ;
  if (dx * dx + dz * dz > kSimDiscRadius * kSimDiscRadius) {
    gRefused++;
    return nullptr;
  }
  Chunk* ch = ensureChunk(chunkCoord(ix), chunkCoord(iz));
  if (!ch) {
    gRefused++;
    return nullptr;
  }
  Column* nc = storedColumn(ix, iz);
  if (nc) nc->pad[0] |= 1;
  return nc;
}

int carveAbove(int ix, int iz, float cutY, unsigned char mat, int maxG, float* volM3) {
  if (maxG <= 0) return 0;
  Column probe;
  columnAt(ix, iz, &probe);
  if (columnTop(probe) <= cutY) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  int taken = 0;
  for (int s = c->n - 1; s >= 0 && taken < maxG; s--) {
    Span& sp = c->s[s];
    if (sp.top <= cutY) break;
    if (sp.mat != mat) break;  // only the exposed material is cut
    float thick = sp.top - sp.bot;
    if (thick <= 0.0F) continue;
    float lo = cutY > sp.bot ? cutY : sp.bot;
    float frac = (sp.top - lo) / thick;
    int want = static_cast<int>(static_cast<float>(sp.massG) * frac + 0.5F);
    if (want > sp.massG) want = sp.massG;
    if (want > maxG - taken) want = maxG - taken;
    if (volM3 && want > 0) {
      *volM3 += static_cast<float>(want) / (static_cast<float>(sp.dens) * 1000.0F);
    }
    sp.massG -= want;
    taken += want;
    refreshTop(&sp);
    sp.flags |= 1;
    if (sp.massG <= 0) {
      // Span gone: close the stack, and mark what is now exposed so the
      // walls around it can slump.
      for (int k = s; k < c->n - 1; k++) c->s[k] = c->s[k + 1];
      c->n--;
      if (c->n > 0) c->s[c->n - 1].flags |= 1;
    }
  }
  if (taken > 0) markDirty(ix, iz);
  return taken;
}

int carveBand(int ix, int iz, float y0, float y1, unsigned char mat, int maxG, float* volM3) {
  if (maxG <= 0 || y1 <= y0) return 0;
  Column probe;
  columnAt(ix, iz, &probe);
  bool any = false;
  for (int s = 0; s < probe.n; s++) {
    const Span& sp = probe.s[s];
    if (sp.mat == mat && sp.top > y0 && sp.bot < y1 && sp.massG > 0) any = true;
  }
  if (!any) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  int taken = 0;
  bool gap = false;
  int snowCapG = 0, snowCapX = 0, snowCapZ = 0;
  unsigned short snowCapDens = 0;
  for (int s = c->n - 1; s >= 0 && taken < maxG; s--) {
    Span& sp = c->s[s];
    if (sp.mat != mat || sp.top <= y0 || sp.bot >= y1) continue;
    float thick = sp.top - sp.bot;
    if (thick <= 0.0F || sp.massG <= 0) continue;
    float lo = y0 > sp.bot ? y0 : sp.bot;
    float hi = y1 < sp.top ? y1 : sp.top;
    int budget = maxG - taken;
    if (hi >= sp.top) {
      // The top of the span (or all of it): it lowers, as carveAbove.
      int want = static_cast<int>(static_cast<float>(sp.massG) * (sp.top - lo) / thick + 0.5F);
      if (want > sp.massG) want = sp.massG;
      if (want > budget) want = budget;
      if (want <= 0) continue;
      if (volM3) *volM3 += static_cast<float>(want) / (static_cast<float>(sp.dens) * 1000.0F);
      sp.massG -= want;
      taken += want;
      refreshTop(&sp);
      sp.flags |= 1;
      if (s < c->n - 1) gap = true;  // something stays above it
      if (sp.massG <= 0) {
        for (int k = s; k < c->n - 1; k++) c->s[k] = c->s[k + 1];
        c->n--;
      }
    } else if (lo <= sp.bot) {
      // The bottom of the span: its underside rises, its top stays; what
      // is left is a roof over the gap.
      int want = static_cast<int>(static_cast<float>(sp.massG) * (hi - sp.bot) / thick + 0.5F);
      if (want >= sp.massG) want = sp.massG - 1;
      if (want <= 0 || want > budget) continue;
      if (volM3) *volM3 += static_cast<float>(want) / (static_cast<float>(sp.dens) * 1000.0F);
      float top = sp.top;
      sp.massG -= want;
      sp.bot = top - thicknessOf(sp.massG, sp.dens);
      refreshTop(&sp);
      taken += want;
      gap = true;
    } else {
      // Inside the span: split it, the part above becomes a roof.
      int upper = static_cast<int>(static_cast<float>(sp.massG) * (sp.top - hi) / thick + 0.5F);
      int lower = static_cast<int>(static_cast<float>(sp.massG) * (lo - sp.bot) / thick + 0.5F);
      int want = sp.massG - upper - lower;
      if (upper <= 0 || lower <= 0 || want <= 0 || want > budget) continue;
      if (c->n >= kMaxSpans) {
        // A full column cannot take the roof as a new span. If the topmost
        // span is a thin cap of snow above the one being cut, lift it off
        // and put its mass on a neighbouring column once the cut is done
        // (same material, same density, so the books do not move).
        Span& cap = c->s[c->n - 1];
        if (snowCapG > 0 || s >= c->n - 1 || cap.mat != MatSnow || cap.massG <= 0 ||
            cap.top - cap.bot > kThinCapM * kUnitsPerMetre)
          continue;
        int nx = 0, nz = 0;
        float best = 1e30F;
        bool found = false;
        static const int kNx[4] = {1, -1, 0, 0};
        static const int kNz[4] = {0, 0, 1, -1};
        for (int k = 0; k < 4; k++) {
          Column nb;
          columnAt(ix + kNx[k], iz + kNz[k], &nb);
          if (nb.n >= kMaxSpans && nb.s[nb.n - 1].mat != MatSnow) continue;
          float t = columnTop(nb);
          if (t < best) {
            best = t;
            nx = ix + kNx[k];
            nz = iz + kNz[k];
            found = true;
          }
        }
        if (!found) continue;
        snowCapG = cap.massG;
        snowCapDens = cap.dens;
        snowCapX = nx;
        snowCapZ = nz;
        c->n--;
      }
      if (volM3) *volM3 += static_cast<float>(want) / (static_cast<float>(sp.dens) * 1000.0F);
      for (int k = c->n; k > s + 1; k--) c->s[k] = c->s[k - 1];
      c->n++;
      Span& lowS = c->s[s];
      Span& upS = c->s[s + 1];
      float top = lowS.top;
      upS = lowS;
      upS.massG = upper;
      upS.bot = top - thicknessOf(upper, upS.dens);
      refreshTop(&upS);
      lowS.massG = lower;
      refreshTop(&lowS);
      lowS.flags |= 1;
      taken += want;
      gap = true;
    }
  }
  if (taken > 0) {
    markDirty(ix, iz);
    if (gap) {
      Chunk* ch = findChunk(chunkCoord(ix), chunkCoord(iz));
      if (ch) ch->gaps = true;
    }
  }
  if (snowCapG > 0) {
    // The lifted cap lands beside the cut. The neighbour was checked to have
    // room; if it still refuses, the cap goes back on this column.
    // M14: a partial placement keeps its grams; only the rest comes back
    // (the rest used to vanish when the neighbour's cap trimmed it).
    int capPut = deposit(snowCapX, snowCapZ, MatSnow, snowCapG, snowCapDens);
    if (capPut < 0) capPut = 0;
    int capRest = snowCapG - capPut;
    if (capRest > 0) {
      Column* back = editColumn(ix, iz);
      if (back && back->n < kMaxSpans) {
        float base = columnTop(*back);
        Span sp = {base, base, capRest, snowCapDens, MatSnow, 1};
        refreshTop(&sp);
        back->s[back->n++] = sp;
        markDirty(ix, iz);
      }
    }
  }
  return taken;
}

int compactSoilLayer(int ix, int iz, float depthUnits, unsigned short dens) {
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  for (int s = c->n - 1; s >= 0; s--) {
    Span& sp = c->s[s];
    if (sp.mat != MatSoil) continue;
    float thick = sp.top - sp.bot;
    if (thick <= depthUnits || c->n >= kMaxSpans || sp.massG <= 1) return 0;
    int upper = static_cast<int>(static_cast<float>(sp.massG) * depthUnits / thick + 0.5F);
    if (upper <= 0 || upper >= sp.massG) return 0;
    for (int k = c->n; k > s + 1; k--) c->s[k] = c->s[k - 1];
    c->n++;
    Span& lowS = c->s[s];
    Span& upS = c->s[s + 1];
    upS = lowS;
    lowS.massG -= upper;
    refreshTop(&lowS);
    upS.massG = upper;
    upS.bot = lowS.top;
    upS.dens = dens;
    upS.flags = static_cast<unsigned char>((upS.flags & ~1) | 2);
    refreshTop(&upS);
    // Whatever rested on the soil settles onto the thinner layer.
    float drop = 0.0F;
    for (int k = s + 2; k < c->n; k++) {
      if (k == s + 2) drop = c->s[k].bot - upS.top;
      c->s[k].bot -= drop;
      refreshTop(&c->s[k]);
    }
    markDirty(ix, iz);
    return upper;
  }
  return 0;
}

int undercut(int ix, int iz, float cutY, unsigned char mat, int maxG) {
  if (maxG <= 0) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  // The highest span of `mat` that has something resting on it.
  for (int s = c->n - 2; s >= 0; s--) {
    Span& sp = c->s[s];
    if (sp.mat != mat || sp.top <= cutY) continue;
    float thick = sp.top - sp.bot;
    if (thick <= 0.0F) return 0;
    float lo = cutY > sp.bot ? cutY : sp.bot;
    int want = static_cast<int>(static_cast<float>(sp.massG) * (sp.top - lo) / thick + 0.5F);
    if (want > sp.massG - 1) want = sp.massG - 1;  // keep the span (no merge)
    if (want > maxG) want = maxG;
    if (want <= 0) return 0;
    sp.massG -= want;
    refreshTop(&sp);
    sp.flags |= 1;
    markDirty(ix, iz);
    Chunk* ch = findChunk(chunkCoord(ix), chunkCoord(iz));
    if (ch) ch->gaps = true;
    return want;
  }
  return 0;
}

// Safety net: no single deposit may raise a cell into a spike. A cell may
// sit up to kMaxFillM above the generated surface (a real stockpile), but
// not more than kMaxStepM above its highest neighbour — so a plateau can
// grow into a mound, not a needle or a city-skyline of isolated columns.
// Leftover grams are returned as unplaced; callers such as depositStrip
// already carry them to the next cell or keep them in the blade.
constexpr float kMaxFillM = 2.5F;
constexpr float kMaxStepM = 0.80F;

float depositCapRef(int ix, int iz);
#ifdef RACER_SIM_CHECK
int gChkN = 0, gChkBad = 0;
inline void simCheck(bool ok) {
  gChkN++;
  if (!ok) gChkBad++;
}
#endif

float depositCap(int ix, int iz) {
#ifndef RACER_SIM_REF
  {
    float gen = genCell(ix, iz);
    float cap = gen + kMaxFillM * kUnitsPerMetre;
    float neighMax = gen;
    static const int kOx[4] = {1, -1, 0, 0};
    static const int kOz[4] = {0, 0, 1, -1};
    for (int k = 0; k < 4; k++) {
      bool st;
      float top = topOrGen(ix + kOx[k], iz + kOz[k], &st);
      if (top > neighMax) neighMax = top;
    }
    float step = neighMax + kMaxStepM * kUnitsPerMetre;
    float r = step < cap ? step : cap;
#ifdef RACER_SIM_CHECK
    float ref = depositCapRef(ix, iz);
    simCheck(memcmp(&r, &ref, 4) == 0);
#endif
    return r;
  }
#endif
  return depositCapRef(ix, iz);
}

float depositCapRef(int ix, int iz) {
  float gen = generator(cellCentre(ix), cellCentre(iz));
  float cap = gen + kMaxFillM * kUnitsPerMetre;
  float neighMax = gen;
  static const int kOx[4] = {1, -1, 0, 0};
  static const int kOz[4] = {0, 0, 1, -1};
  for (int k = 0; k < 4; k++) {
    Column n;
    columnAt(ix + kOx[k], iz + kOz[k], &n);
    float top = n.n > 0 ? columnTop(n)
                        : generator(cellCentre(ix + kOx[k]), cellCentre(iz + kOz[k]));
    if (top > neighMax) neighMax = top;
  }
  float step = neighMax + kMaxStepM * kUnitsPerMetre;
  return step < cap ? step : cap;
}

int trimToCap(Column* c, int ix, int iz, int placed, unsigned char mat) {
  if (!c || c->n == 0 || placed <= 0) return placed;
#ifndef RACER_SIM_REF
  // The cap is never below gen + kMaxStepM (neighMax >= gen, and the fill
  // cap is higher still), so a top under that cannot be trimmed and the
  // four neighbour reads are skipped. Same float ops as depositCap.
  if (columnTop(*c) <= (genCell(ix, iz) + kMaxStepM * kUnitsPerMetre) + 0.0001F) {
#ifdef RACER_SIM_CHECK
    simCheck(!(columnTop(*c) > depositCapRef(ix, iz) + 0.0001F));
#endif
    c->s[c->n - 1].flags |= 1;
    return placed;
  }
#endif
  float cap = depositCap(ix, iz);
  // M14: take back at most what this deposit placed. A column already over
  // its cap (a neighbour was dug away since) keeps its own grams; trimming
  // those destroyed mass.
  int removed = 0;
  while (c->n > 0 && columnTop(*c) > cap + 0.0001F && removed < placed) {
    Span& sp = c->s[c->n - 1];
    // Only the material that arrived goes back (a different top span that
    // rode up on it is not this deposit's to trim).
    if (sp.mat != mat) break;
    int budget = placed - removed;
    int over;
    if (cap <= sp.bot) {
      over = sp.massG;
    } else {
      int keep = massOf(cap - sp.bot, sp.dens);
      if (keep < 0) keep = 0;
      if (keep >= sp.massG) break;
      over = sp.massG - keep;
    }
    if (over > budget) over = budget;
    if (over >= sp.massG) {
      removed += sp.massG;
      c->n--;
      continue;
    }
    removed += over;
    sp.massG -= over;
    refreshTop(&sp);
    break;
  }
  if (c->n > 0) c->s[c->n - 1].flags |= 1;
  return placed - removed;
}

// M14 pile deposit for machines shedding material (blade spill, dumps):
// no cell may stand more than kMaxWallM above its LOWEST neighbour. The
// plain cap only looks at the highest neighbour, so a strip filled cell by
// cell rose as a slab with vertical sides, up to 2.5 m: the thin brown fins
// beside a deep dozer cut. Grams that do not fit are returned unplaced and
// the caller carries them on (strips) or keeps them (blade, bucket).
constexpr float kMaxWallM = 0.30F;
int depositPile(int ix, int iz, unsigned char mat, int massG, unsigned short dens, float maxWallM) {
  if (massG <= 0) return 0;
  float top, mn = 1e30F;
  static const int kOx[4] = {1, -1, 0, 0};
  static const int kOz[4] = {0, 0, 1, -1};
#ifndef RACER_SIM_REF
  bool st;
  top = topOrGen(ix, iz, &st);
  for (int k = 0; k < 4; k++) {
    float t = topOrGen(ix + kOx[k], iz + kOz[k], &st);
    if (t < mn) mn = t;
  }
#else
  Column c;
  columnAt(ix, iz, &c);
  top = c.n > 0 ? columnTop(c) : generator(cellCentre(ix), cellCentre(iz));
  for (int k = 0; k < 4; k++) {
    columnAt(ix + kOx[k], iz + kOz[k], &c);
    float t = c.n > 0 ? columnTop(c) : generator(cellCentre(ix + kOx[k]), cellCentre(iz + kOz[k]));
    if (t < mn) mn = t;
  }
#endif
  if (maxWallM > kMaxWallM) maxWallM = kMaxWallM;
  float room = mn + maxWallM * kUnitsPerMetre - top;
  if (room <= 0.0F) return 0;
  unsigned short d = dens != 0 ? dens : kMaterials[mat].densityKgM3;
  int fit = massOf(room, d);
  if (fit < 1) return 0;
  return deposit(ix, iz, mat, massG < fit ? massG : fit, dens);
}

int deposit(int ix, int iz, unsigned char mat, int massG, unsigned short dens) {
  if (massG <= 0) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  const unsigned short d0 = kMaterials[mat].densityKgM3;
  if (dens == 0) dens = d0;
  const float packedAt = 1.3F * static_cast<float>(d0);
  if (c->n > 0 && c->s[c->n - 1].mat == mat) {
    // Same material on top: one span, volumes add (loose snow landing on
    // packed snow lowers the span's mean density, it does not compress).
    Span& sp = c->s[c->n - 1];
    if (sp.dens != dens) {
      float v = static_cast<float>(sp.massG) / static_cast<float>(sp.dens) +
                static_cast<float>(massG) / static_cast<float>(dens);
      float d = static_cast<float>(sp.massG + massG) / v;
      sp.dens = static_cast<unsigned short>(d + 0.5F);
      if (static_cast<float>(sp.dens) > packedAt) {
        sp.flags |= 2;
      } else {
        sp.flags &= static_cast<unsigned char>(~2);
      }
    }
    sp.massG += massG;
    refreshTop(&sp);
    sp.flags |= 1;
  } else if (c->n >= kMaxSpans && c->n >= 2 && c->s[c->n - 2].mat == mat &&
             c->s[c->n - 1].bot <= c->s[c->n - 2].top + 0.001F) {
    // A full column topped by another material (a spoil pile poured in
    // alternating snow and soil): the new material joins the same material
    // just under the top span, which rides up on it. Without this a full
    // column refuses what its neighbours slump into it, and they stand as
    // one-cell spikes.
    Span& under = c->s[c->n - 2];
    Span& top = c->s[c->n - 1];
    float v = static_cast<float>(under.massG) / static_cast<float>(under.dens) +
              static_cast<float>(massG) / static_cast<float>(dens);
    under.dens = static_cast<unsigned short>(static_cast<float>(under.massG + massG) / v + 0.5F);
    under.massG += massG;
    refreshTop(&under);
    under.flags |= 1;
    if (static_cast<float>(under.dens) <= packedAt) under.flags &= static_cast<unsigned char>(~2);
    float thick = top.top - top.bot;
    top.bot = under.top;
    top.top = top.bot + thick;
    top.flags |= 1;
  } else {
    if (c->n >= kMaxSpans) {
      // A full column of interleaved spoil (snow and soil poured in turn,
      // M8 dozer piles): the grams join the highest span of the same
      // material in the contiguous top of the stack, and everything above
      // it rides up. Without this a mixed pile refuses its own slumping and
      // stands as a wall.
      int k = c->n - 1;
      for (; k >= 0; k--) {
        if (c->s[k].mat == mat) break;
        if (k > 0 && c->s[k].bot > c->s[k - 1].top + 0.001F) {
          k = -1;
          break;
        }
      }
      if (k < 0) return 0;
      Span& sp = c->s[k];
      float oldTop = sp.top;
      float v = static_cast<float>(sp.massG) / static_cast<float>(sp.dens) +
                static_cast<float>(massG) / static_cast<float>(dens);
      sp.dens = static_cast<unsigned short>(static_cast<float>(sp.massG + massG) / v + 0.5F);
      sp.massG += massG;
      refreshTop(&sp);
      sp.flags |= 1;
      if (static_cast<float>(sp.dens) > packedAt) sp.flags |= 2; else sp.flags &= static_cast<unsigned char>(~2);
      float lift = sp.top - oldTop;
      for (int j = k + 1; j < c->n; j++) {
        c->s[j].bot += lift;
        c->s[j].top += lift;
        c->s[j].flags |= 1;
      }
      markDirty(ix, iz);
      return trimToCap(c, ix, iz, massG, mat);
    }
    float base = columnTop(*c);
    unsigned char fl = static_cast<float>(dens) > packedAt ? 3 : 1;
    Span sp = {base, base, massG, dens, mat, fl};
    refreshTop(&sp);
    c->s[c->n++] = sp;
  }
  markDirty(ix, iz);
  return trimToCap(c, ix, iz, massG, mat);
}

int relax(int ix0, int iz0, int ix1, int iz1, int iters, int* box) {
  int movedG = 0;
  int bx0 = ix1, bz0 = iz1, bx1 = ix0, bz1 = iz0;
  static const int kNx[4] = {1, -1, 0, 0};
  static const int kNz[4] = {0, 0, 1, -1};
  static int sweep = 0;
  if (gUsed == 0) return 0;
  // Loose snow and loose soil slump, each to its own repose. Undisturbed
  // ground stands (snow next to a disturbed cell still slumps, as before);
  // soil only moves when its own top is disturbed and not compacted, so cut
  // banks and compacted lintels keep their shape.
  for (int it = 0; it < iters; it++) {
    // Alternate the sweep direction so piles do not lean toward the scan
    // order (Gauss-Seidel bias).
    bool rev = (sweep++ & 1) != 0;
    for (int jz = iz0; jz <= iz1; jz++) {
      int iz = rev ? iz1 - (jz - iz0) : jz;
      for (int jx = ix0; jx <= ix1; jx++) {
        int ix = rev ? ix1 - (jx - ix0) : jx;
        Column* a = storedColumn(ix, iz);
        if (!a || a->n == 0) continue;
        Span& top = a->s[a->n - 1];
        const unsigned char mat = top.mat;
        if (mat != MatSnow && mat != MatSoil && mat != MatRubble) continue;
        if (mat != MatSnow && (top.flags & 3) != 1) continue;
        const float limit = kMaterials[mat].reposeTan * kCell;
        for (int k = 0; k < 4; k++) {
          Column* b = storedColumn(ix + kNx[k], iz + kNz[k]);
          if (!b) {
            // Neighbour chunk not stored yet: compare against the generated
            // column and only allocate it if snow actually has to flow in,
            // so a pile at a chunk edge does not stand as a wall.
            if (!(top.flags & 1)) continue;
#ifndef RACER_SIM_REF
#ifdef RACER_SIM_CHECK
            {
              Column g2;
              buildColumn(ix + kNx[k], iz + kNz[k], &g2);
              float a1 = genCell(ix + kNx[k], iz + kNz[k]), a2 = columnTop(g2);
              simCheck(memcmp(&a1, &a2, 4) == 0);
            }
#endif
            if (top.top - genCell(ix + kNx[k], iz + kNz[k]) <= limit) continue;
#else
            Column gen;
            buildColumn(ix + kNx[k], iz + kNz[k], &gen);
            if (top.top - columnTop(gen) <= limit) continue;
#endif
            b = editColumn(ix + kNx[k], iz + kNz[k]);
            if (!b) continue;
          }
          if (b->n == 0) continue;
          // Packed snow is cohesive like soil: it only gives way when its
          // own top was disturbed, not because a neighbour was cut.
          bool disturbed = (top.flags & 1) ||
                           (!(top.flags & 2) && (b->s[b->n - 1].flags & 1));
          if (!disturbed) continue;
          float diff = top.top - columnTop(*b);
          if (diff <= limit) continue;
          // Move a quarter of the excess (four neighbours share it).
          float moveT = (diff - limit) * 0.25F;
          int g = massOf(moveT, top.dens);
          if (g > top.massG) g = top.massG;
          if (g <= 0) continue;
          // M14: a deposit the cap trims still keeps what it placed; take
          // exactly that from this cell (it used to skip the take, so a
          // trimmed slump made mass out of nothing).
          int put = deposit(ix + kNx[k], iz + kNz[k], mat, g, top.dens);
          if (put <= 0) continue;
          g = put;
          top.massG -= g;
          movedG += g;
          a->pad[0] |= 1;
          markDirty(ix, iz);
          if (ix < bx0) bx0 = ix;
          if (ix > bx1) bx1 = ix;
          if (iz < bz0) bz0 = iz;
          if (iz > bz1) bz1 = iz;
          refreshTop(&top);
          top.flags |= 1;
          if (top.massG <= 0) {
            a->n--;
            if (a->n > 0) a->s[a->n - 1].flags |= 1;
            break;
          }
        }
      }
    }
  }
  if (box) {
    box[0] = bx0;
    box[1] = bz0;
    box[2] = bx1;
    box[3] = bz1;
  }
  return movedG;
}

// M4 cave-ins. A column with a gap holds a roof (every span above its lowest
// gap). The roof is carried sideways by its neighbours: support spreads from
// solid columns (no gap, top at or above the roof's underside) through
// roofed columns, one cell per step, up to kMaxOverhangCells. Roofs further
// out than that are unsupported: their spans drop, in order, onto what is
// left of the column (mass moves whole, so it is exact), and the result is
// left disturbed for relax() to slump to repose.
namespace {
constexpr int kCollapseMax = 64;  // box side, cells
// Strength of a roof, as a beam: a roof reaching L metres from its support
// (a bridge of span 2L has the same peak stress) carries
//   sigma = 3 * rho * g * L^2 / t
// so it holds out to L = sqrt(sigma * t / (3 rho g)). Tensile strengths
// (kPa): loose snow 6, rising with the square of density (packed 400 kg/m^3
// about 43); loose soil 10, compacted soil 200, a quarter of that wet; rock
// effectively unlimited. 0.40 m of loose snow reaches 0.74 m (7 cells).
float spanStrengthPa(const Span& sp) {
  float d = static_cast<float>(sp.dens);
  float sig;
  if (sp.mat == MatSnow) {
    float r = d / 150.0F;
    sig = 6000.0F * r * r;
  } else if (sp.mat == MatSoil) {
    sig = (sp.flags & 2) ? 200000.0F : 10000.0F;
  } else if (sp.mat == MatRubble) {
    sig = 2000.0F;
  } else {
    sig = 5.0e6F;
  }
  if (sp.flags & 4) sig *= 0.25F;  // wet
  return sig;
}
int roofReachCells(const Column& c, int g) {
  float t = 0.0F, m = 0.0F, sigT = 0.0F;
  for (int k = g; k < c.n; k++) {
    float th = (c.s[k].top - c.s[k].bot) / kUnitsPerMetre;
    t += th;
    m += th * static_cast<float>(c.s[k].dens);
    sigT += th * spanStrengthPa(c.s[k]);
  }
  if (t <= 1e-4F) return 0;
  float rho = m / t, sig = sigT / t;
  float L = sqrtf(sig * t / (3.0F * rho * 9.81F));
  int cells = static_cast<int>(L / kCellM + 1e-3F);
  return cells > 120 ? 120 : cells;
}
// Roofs on their way down (falling animation): their spans drop each frame
// until they land; mass stays in the column the whole time.
struct Faller {
  int ix, iz;
  float v;  // units/s, downward
};
constexpr int kMaxFallers = 512;
Faller gFall[kMaxFallers];
int gFallN = 0;
bool lowestGap(const Column& c, int* g) {
  for (int k = 1; k < c.n; k++) {
    if (c.s[k].bot > c.s[k - 1].top + 0.01F) {
      *g = k;
      return true;
    }
  }
  return false;
}
}  // namespace

// A falling roof reaches the floor: its spans join the column top (whole
// grams, exact) and are left disturbed for relax().
void land(int ix, int iz) {
  Column* c = editColumn(ix, iz);
  if (!c) return;
  int g;
  if (!lowestGap(*c, &g)) return;
  Span fall[kMaxSpans];
  int nf = 0;
  for (int k = g; k < c->n; k++) fall[nf++] = c->s[k];
  c->n = static_cast<unsigned char>(g);
  c->s[g - 1].flags |= 1;
  for (int k = 0; k < nf; k++) {
    int put = deposit(ix, iz, fall[k].mat, fall[k].massG);
    if (put != fall[k].massG) gLostG += fall[k].massG - put;
  }
  markDirty(ix, iz);
}

int updateFalling(float dt) {
  int landed = 0;
  const float gU = 9.81F * kUnitsPerMetre;
  for (int f = 0; f < gFallN;) {
    Faller& fa = gFall[f];
    Column* c = editColumn(fa.ix, fa.iz);
    int g;
    if (!c || !lowestGap(*c, &g)) {
      gFall[f] = gFall[--gFallN];
      continue;
    }
    fa.v += gU * dt;
    float dy = fa.v * dt;
    float room = c->s[g].bot - c->s[g - 1].top;
    if (dy >= room - 0.005F) {
      land(fa.ix, fa.iz);
      landed++;
      gFall[f] = gFall[--gFallN];
      continue;
    }
    for (int k = g; k < c->n; k++) {
      c->s[k].bot -= dy;
      c->s[k].top -= dy;
    }
    markDirty(fa.ix, fa.iz);
    f++;
  }
  return landed;
}

int fallingCount() { return gFallN; }

int setSoilTop(int ix, int iz, unsigned short dens, unsigned char flags) {
  Column* c = editColumn(ix, iz);
  if (!c || c->n == 0) return 0;
  Span& sp = c->s[c->n - 1];
  if (sp.mat != MatSoil) return 0;
  sp.dens = dens;
  sp.flags = static_cast<unsigned char>(sp.flags | flags);
  refreshTop(&sp);
  markDirty(ix, iz);
  return 1;
}

int markOil(int ix, int iz) {
  const Column* sc = storedColumnAt(ix, iz);
  if (sc && sc->n > 0 && (sc->s[sc->n - 1].flags & kFlagOiled)) return 0;
  Column* c = editColumn(ix, iz);
  if (!c || c->n == 0) return 0;
  Span& sp = c->s[c->n - 1];
  if (sp.flags & kFlagOiled) return 0;
  sp.flags = static_cast<unsigned char>(sp.flags | kFlagOiled);
  markDirty(ix, iz);
  return 1;
}

int settleTop(int ix, int iz) {
  Column* c = editColumn(ix, iz);
  if (!c || c->n == 0) return 0;
  c->s[c->n - 1].flags &= static_cast<unsigned char>(~1);
  return 1;
}

int collapse(int ix0, int iz0, int ix1, int iz1, CollapseStats* st) {
  CollapseStats local = {};
  if (!st) st = &local;
  *st = CollapseStats{};
  if (ix1 - ix0 + 1 > kCollapseMax) ix1 = ix0 + kCollapseMax - 1;
  if (iz1 - iz0 + 1 > kCollapseMax) iz1 = iz0 + kCollapseMax - 1;
  const int w = ix1 - ix0 + 1, h = iz1 - iz0 + 1;
  if (w <= 0 || h <= 0) return 0;
  static signed char dist[kCollapseMax][kCollapseMax];  // -1 unknown, roofed
  static unsigned char reach[kCollapseMax][kCollapseMax];  // roofReachCells
  static float roofBot[kCollapseMax][kCollapseMax];
  static unsigned short qx[kCollapseMax * kCollapseMax], qz[kCollapseMax * kCollapseMax];
  int qn = 0;
  bool any = false;
  for (int z = 0; z < h; z++) {
    for (int x = 0; x < w; x++) {
      dist[z][x] = 127;  // not part of a roof, not a support
      Column c;
      columnAt(ix0 + x, iz0 + z, &c);
      int g;
      if (lowestGap(c, &g)) {
        dist[z][x] = -1;
        roofBot[z][x] = c.s[g].bot;
        reach[z][x] = static_cast<unsigned char>(roofReachCells(c, g));
        st->roofCells++;
        any = true;
      } else {
        roofBot[z][x] = columnTop(c);  // its top, for the support test
      }
    }
  }
  if (!any) return 0;
  // Sources: solid columns next to a roofed cell and tall enough to carry it.
  static const int nx[4] = {1, -1, 0, 0}, nz[4] = {0, 0, 1, -1};
  for (int z = 0; z < h; z++) {
    for (int x = 0; x < w; x++) {
      if (dist[z][x] != -1) continue;
      for (int k = 0; k < 4; k++) {
        int ax = x + nx[k], az = z + nz[k];
        if (ax < 0 || az < 0 || ax >= w || az >= h) continue;
        if (dist[az][ax] != 127) continue;  // roofed (marked or not): no support
        if (roofBot[az][ax] >= roofBot[z][x] - 0.01F) {
          dist[z][x] = 1;
          qx[qn] = static_cast<unsigned short>(x);
          qz[qn++] = static_cast<unsigned short>(z);
          break;
        }
      }
    }
  }
  for (int q = 0; q < qn; q++) {
    int x = qx[q], z = qz[q];
    if (dist[z][x] > reach[z][x]) {
      dist[z][x] = -2;  // too far for its own strength: falls, carries nothing
      continue;
    }
    if (dist[z][x] >= 120) continue;
    for (int k = 0; k < 4; k++) {
      int ax = x + nx[k], az = z + nz[k];
      if (ax < 0 || az < 0 || ax >= w || az >= h) continue;
      if (dist[az][ax] != -1) continue;
      dist[az][ax] = static_cast<signed char>(dist[z][x] + 1);
      qx[qn] = static_cast<unsigned short>(ax);
      qz[qn++] = static_cast<unsigned short>(az);
    }
  }
  // Drop every roof left unsupported.
  for (int z = 0; z < h; z++) {
    for (int x = 0; x < w; x++) {
      if (dist[z][x] != -1 && dist[z][x] != -2) continue;
      Column* c = editColumn(ix0 + x, iz0 + z);
      if (!c) continue;
      int g;
      if (!lowestGap(*c, &g)) continue;
      bool already = false;
      for (int f = 0; f < gFallN; f++) already |= gFall[f].ix == ix0 + x && gFall[f].iz == iz0 + z;
      if (already) continue;
      for (int k = g; k < c->n; k++) {
        st->fellG += c->s[k].massG;
        if (c->s[k].mat == MatSnow) st->fellSnowG += c->s[k].massG;
        st->spans++;
      }
      if (gFallN < kMaxFallers) {
        gFall[gFallN++] = Faller{ix0 + x, iz0 + z, 0.0F};
      } else {
        land(ix0 + x, iz0 + z);
      }
      st->cells++;
      if (st->cells == 1 || ix0 + x < st->x0) st->x0 = ix0 + x;
      if (st->cells == 1 || ix0 + x > st->x1) st->x1 = ix0 + x;
      if (st->cells == 1 || iz0 + z < st->z0) st->z0 = iz0 + z;
      if (st->cells == 1 || iz0 + z > st->z1) st->z1 = iz0 + z;
      markDirty(ix0 + x, iz0 + z);
    }
  }
  return st->cells;
}

int rip(int ix, int iz, float tipY) {
  Column probe;
  columnAt(ix, iz, &probe);
  if (probe.n == 0 || columnTop(probe) <= tipY) return 0;
  const unsigned short dRock = kMaterials[MatRock].densityKgM3;
  const unsigned short dRub = kMaterials[MatRubble].densityKgM3;
  // Build the ripped column aside; it replaces the stored one only if it
  // fits (a rock span split in two needs a free slot).
  Span out[kMaxSpans * 2];
  int n = 0;
  int rubbleG = 0;
  bool changed = false;
  float lift = 0.0F;  // spans above ride up by what the ones below swelled
  for (int s = 0; s < probe.n; s++) {
    Span sp = probe.s[s];
    sp.bot += lift;
    sp.top += lift;
    float cut = tipY;  // the shank tip does not move with the swell
    if (sp.top <= cut) {
      out[n++] = sp;
      continue;
    }
    if (sp.mat == MatRock) {
      float keepT = cut - sp.bot;
      int keepG = keepT > 0.0F ? massOf(keepT, dRock) : 0;
      if (keepG > sp.massG) keepG = sp.massG;
      int g = sp.massG - keepG;
      if (g <= 0) {
        out[n++] = sp;
        continue;
      }
      float oldTop = sp.top;
      float base = sp.bot;
      if (keepG > 0) {
        Span low = sp;
        low.massG = keepG;
        refreshTop(&low);
        out[n++] = low;
        base = low.top;
      }
      if (n > 0 && out[n - 1].mat == MatRubble && out[n - 1].top >= base - 0.001F) {
        Span& rb = out[n - 1];
        float v = static_cast<float>(rb.massG) / static_cast<float>(rb.dens) +
                  static_cast<float>(g) / static_cast<float>(dRub);
        rb.dens = static_cast<unsigned short>(static_cast<float>(rb.massG + g) / v + 0.5F);
        rb.massG += g;
        refreshTop(&rb);
        lift += rb.top - oldTop;
      } else {
        Span rb = {base, base, g, dRub, MatRubble, 1};
        refreshTop(&rb);
        out[n++] = rb;
        lift += rb.top - oldTop;
      }
      rubbleG += g;
      changed = true;
    } else {
      if (sp.mat == MatSoil || sp.mat == MatRubble) {
        if (sp.flags & 2) {
          float oldTop = sp.top;
          sp.dens = kMaterials[sp.mat].densityKgM3;
          refreshTop(&sp);
          lift += sp.top - oldTop;
        }
        if ((sp.flags & 3) != 1) changed = true;
        sp.flags = static_cast<unsigned char>((sp.flags | 1) & ~2);
      }
      if (n > 0 && out[n - 1].mat == sp.mat && sp.mat == MatRubble &&
          out[n - 1].top >= sp.bot - 0.001F) {
        Span& rb = out[n - 1];
        float oldTop = sp.top;
        float v = static_cast<float>(rb.massG) / static_cast<float>(rb.dens) +
                  static_cast<float>(sp.massG) / static_cast<float>(sp.dens);
        rb.dens = static_cast<unsigned short>(static_cast<float>(rb.massG + sp.massG) / v + 0.5F);
        rb.massG += sp.massG;
        refreshTop(&rb);
        lift += rb.top - oldTop;
      } else {
        out[n++] = sp;
      }
    }
  }
  if (!changed) return 0;
  // Ripping churns the top of the column: if the split left it one span
  // over, the top span joins the highest span of its own material below it
  // (the spans between ride up), so thin slumped films do not block the rip.
  while (n > kMaxSpans) {
    int top = n - 1, k = top - 1;
    while (k >= 0 && out[k].mat != out[top].mat) k--;
    if (k < 0) {
      gRefused++;
      return 0;
    }
    Span& a = out[k];
    const Span& t = out[top];
    float oldTop = a.top;
    float v = static_cast<float>(a.massG) / static_cast<float>(a.dens) +
              static_cast<float>(t.massG) / static_cast<float>(t.dens);
    a.dens = static_cast<unsigned short>(static_cast<float>(a.massG + t.massG) / v + 0.5F);
    a.massG += t.massG;
    refreshTop(&a);
    a.flags = static_cast<unsigned char>((a.flags | 1) & ~2);
    float d = a.top - oldTop;
    for (int j = k + 1; j < top; j++) {
      out[j].bot += d;
      out[j].top += d;
    }
    n--;
  }
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  c->n = static_cast<unsigned char>(n);
  for (int k = 0; k < n; k++) c->s[k] = out[k];
  markDirty(ix, iz);
  return rubbleG;
}

int setRockTop(int ix, int iz, float y) {
  Column* c = editColumn(ix, iz);
  if (!c || c->n < 2 || c->s[0].mat != MatRock || c->s[1].mat != MatSoil) return 0;
  Span& r = c->s[0];
  Span& so = c->s[1];
  if (y <= r.bot || y >= so.top - 0.02F) return 0;
  float soilTop = so.top;
  r.massG = massOf(y - r.bot, r.dens);
  refreshTop(&r);
  so.bot = r.top;
  so.massG = massOf(soilTop - so.bot, so.dens);
  refreshTop(&so);
  // Whatever sat on the soil stays where it was (whole-gram rounding only).
  markDirty(ix, iz);
  return 1;
}

namespace {
// Slenderness (height over width) a free-standing ridge of this span's
// material carries before it cracks.
float ridgeLimit(const Span& sp) {
  if (sp.mat == MatRock) return 1e9F;
  if (sp.mat == MatRubble) return 0.0F;
  if (sp.mat == MatSnow) return (sp.flags & 2) ? 3.0F : 1.2F;
  return (sp.flags & 2) ? 5.0F : 2.0F;
}
float storedTop(int ix, int iz, bool* ok) {
  Column* c = storedColumn(ix, iz);
  if (!c) {
    Column g;
    buildColumn(ix, iz, &g);
    *ok = true;
    return columnTop(g);
  }
  *ok = c->n > 0;
  return c->n > 0 ? columnTop(*c) : -1e9F;
}
}  // namespace

int ridgeFail(int ix0, int iz0, int ix1, int iz1, int* box) {
  int failed = 0;
  int bx0 = ix1, bz0 = iz1, bx1 = ix0, bz1 = iz0;
  if (gUsed == 0) return 0;
  const float minH = kRidgeMinM * kUnitsPerMetre;
  for (int iz = iz0; iz <= iz1; iz++) {
    for (int ix = ix0; ix <= ix1; ix++) {
      Column* c = storedColumn(ix, iz);
      if (!c || c->n == 0) continue;
      float T = columnTop(*c);
      bool fail = false;
      float foot = 0.0F;
      for (int ax = 0; ax < 2 && !fail; ax++) {
        int sx = ax == 0 ? 1 : 0, sz = ax == 0 ? 0 : 1;
        int dl = 0, dr = 0;
        float lowL = 0.0F, lowR = 0.0F;
        for (int k = 1; k <= kRidgeScan; k++) {
          bool ok;
          float t = storedTop(ix - sx * k, iz - sz * k, &ok);
          if (t > T + 0.01F) break;  // higher ground: not a ridge top here
          if (t < T - minH) {
            dl = k;
            lowL = t;
            break;
          }
        }
        if (dl == 0) continue;
        for (int k = 1; k <= kRidgeScan; k++) {
          bool ok;
          float t = storedTop(ix + sx * k, iz + sz * k, &ok);
          if (t > T + 0.01F) break;
          if (t < T - minH) {
            dr = k;
            lowR = t;
            break;
          }
        }
        if (dr == 0) continue;
        float w = static_cast<float>(dl + dr - 1) * kCell;
        float lowHi = lowL > lowR ? lowL : lowR;
        float h = T - lowHi;
        // The ridge's strength: the span at mid height of the ridge.
        float mid = lowHi + 0.5F * h;
        const Span* core = &c->s[c->n - 1];
        for (int s = 0; s < c->n; s++) {
          if (c->s[s].bot <= mid && c->s[s].top >= mid) {
            core = &c->s[s];
            break;
          }
        }
        // Only standing (undisturbed) ground is a ridge: spoil and
        // windrows already slump by relax().
        if (core->flags & 1) continue;
        if (h > ridgeLimit(*core) * w) {
          fail = true;
          foot = lowHi;
        }
      }
      if (!fail) continue;
      bool changed = false;
      for (int s = 0; s < c->n; s++) {
        Span& sp = c->s[s];
        if (sp.top <= foot || sp.mat == MatRock) continue;
        if ((sp.flags & 3) != 1) changed = true;
        if (sp.flags & 2) {
          float oldT = sp.top - sp.bot;
          sp.dens = kMaterials[sp.mat].densityKgM3;
          refreshTop(&sp);
          float grow = (sp.top - sp.bot) - oldT;
          for (int k = s + 1; k < c->n; k++) {
            c->s[k].bot += grow;
            c->s[k].top += grow;
          }
        }
        sp.flags = static_cast<unsigned char>((sp.flags | 1) & ~2);
      }
      if (!changed) continue;
      c->pad[0] |= 1;
      markDirty(ix, iz);
      failed++;
      if (ix < bx0) bx0 = ix;
      if (ix > bx1) bx1 = ix;
      if (iz < bz0) bz0 = iz;
      if (iz > bz1) bz1 = iz;
    }
  }
  if (box) {
    box[0] = bx0;
    box[1] = bz0;
    box[2] = bx1;
    box[3] = bz1;
  }
  return failed;
}

int moveSnow(int sx, int sz, int dx, int dz, float aboveY, int maxG) {
  float vol = 0.0F;
  int g = carveAbove(sx, sz, aboveY, MatSnow, maxG, &vol);
  if (g <= 0) return 0;
  // Carried at the density it was cut at (packed ruts stay packed).
  unsigned short d = vol > 0.0F ? static_cast<unsigned short>(
                                      static_cast<float>(g) / (vol * 1000.0F) + 0.5F)
                                : 0;
  int put = deposit(dx, dz, MatSnow, g, d);
  if (put == g) return g;
  if (put < 0) put = 0;
  // Could not place all of it (pool, disc or cap): give the rest back where
  // it came from. M14: only the rest; the placed part used to be given back
  // as well, doubling it.
  int rest = g - put;
  int back = deposit(sx, sz, MatSnow, rest, d);
  if (back != rest) gLostG += rest - back;
  return put;
}

PileStats pileStats(float cx, float cz, int r) {
  PileStats st = {};
  int ox = cellOf(cx);
  int oz = cellOf(cz);
  float wsum = 0.0F;
  float sx = 0.0F;
  float sz = 0.0F;
  int steep = 0;
  int pairs = 0;
  for (int iz = oz - r; iz <= oz + r; iz++) {
    for (int ix = ox - r; ix <= ox + r; ix++) {
      Column c;
      columnAt(ix, iz, &c);
      float x = cellCentre(ix);
      float z = cellCentre(iz);
      float ex = columnTop(c) - generator(x, z);
      if (ex > 0.05F) {
        st.cells++;
        wsum += ex;
        sx += ex * x;
        sz += ex * z;
        st.volumeM3 += ex / kUnitsPerMetre * kCellAreaM2;
        if (ex > st.peak) st.peak = ex;
        // Slope to +x and +z neighbours, surface vs surface.
        Column n;
        columnAt(ix + 1, iz, &n);
        float t1 = fabsf(columnTop(n) - columnTop(c)) / kCell;
        columnAt(ix, iz + 1, &n);
        float t2 = fabsf(columnTop(n) - columnTop(c)) / kCell;
        float t = t1 > t2 ? t1 : t2;
        if (t > st.maxSlope) st.maxSlope = t;
        pairs++;
        if (t > kMaterials[MatSnow].reposeTan + 0.05F) steep++;
      }
    }
  }
  if (wsum > 0.0F) {
    st.cx = sx / wsum;
    st.cz = sz / wsum;
  }
  st.steepFrac = pairs > 0 ? static_cast<float>(steep) / static_cast<float>(pairs) : 0.0F;
  return st;
}

bool dirtyBox(int* ix0, int* iz0, int* ix1, int* iz1) {
  if (!gDirty) return false;
  *ix0 = gDx0;
  *iz0 = gDz0;
  *ix1 = gDx1;
  *iz1 = gDz1;
  return true;
}

long long snowMassNowG() {
  long long g = gEvNowG;
  for (int i = 0; i < gSlots; i++) {
    if (gPool[i].live) g += chunkSnow(gPool[i]);
  }
  return g;
}

long long snowMassBaseG() {
  long long g = gEvBaseG;
  for (int i = 0; i < gSlots; i++) {
    if (gPool[i].live) g += gPool[i].baseSnowG;
  }
  return g;
}

int pack(int ix, int iz, unsigned short dens, unsigned short minStep) {
  Column probe;
  columnAt(ix, iz, &probe);
  if (probe.n == 0) return 0;
  const Span& pt = probe.s[probe.n - 1];
  if (pt.mat != MatSnow || pt.dens + minStep > dens) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  Span& sp = c->s[c->n - 1];
  float before = sp.top;
  sp.dens = dens;
  refreshTop(&sp);
  sp.flags |= 2;
  markDirty(ix, iz);
  return static_cast<int>((before - sp.top) * 1000.0F);
}

int packCapped(int ix, int iz, unsigned short dens, unsigned short minStep, float maxDropM) {
  Column probe;
  columnAt(ix, iz, &probe);
  if (probe.n == 0) return 0;
  const Span& pt = probe.s[probe.n - 1];
  if (pt.mat != MatSnow || (pt.flags & 2) || pt.dens + minStep > dens) return 0;
  float t = pt.top - pt.bot;
  float drop = maxDropM * kUnitsPerMetre;
  if (t <= drop * 1.05F) return 0;
  float dmax = static_cast<float>(pt.dens) * t / (t - drop);
  if (dmax < static_cast<float>(dens)) dens = static_cast<unsigned short>(dmax);
  if (pt.dens + minStep > dens) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  Span& sp = c->s[c->n - 1];
  float before = sp.top;
  sp.dens = dens;
  refreshTop(&sp);
  sp.flags |= 2;
  markDirty(ix, iz);
  return static_cast<int>((before - sp.top) * 1000.0F);
}

void service(float x, float z, float restoreR) {
  stepPending(kServiceColumns);
  if (gPend.active || gRecCount == 0) return;
  int best = -1;
  float bestD = restoreR * restoreR;
  for (int i = 0; i < gRecCount; i++) {
    float cx = (static_cast<float>(gRecs[i].cx) + 0.5F) * kCell * kChunkCells - x;
    float cz = (static_cast<float>(gRecs[i].cz) + 0.5F) * kCell * kChunkCells - z;
    float d = cx * cx + cz * cz;
    if (d < bestD) {
      bestD = d;
      best = i;
    }
  }
  if (best >= 0) beginChunk(gRecs[best].cx, gRecs[best].cz);
}

void prefetch(float x, float z, float r) {
  if (gPend.active) return;
  int c0x = cellOf(x - r) >> kChunkShift;
  int c1x = cellOf(x + r) >> kChunkShift;
  int c0z = cellOf(z - r) >> kChunkShift;
  int c1z = cellOf(z + r) >> kChunkShift;
  const float half = 0.5F * kCell * kChunkCells;
  for (int cz = c0z; cz <= c1z; cz++) {
    for (int cx = c0x; cx <= c1x; cx++) {
      if (findChunk(cx, cz)) continue;
      float mx = (static_cast<float>(cx) + 0.5F) * kCell * kChunkCells;
      float mz = (static_cast<float>(cz) + 0.5F) * kCell * kChunkCells;
      // Chunk must touch the circle and lie inside the sim disc.
      float dx = fabsf(mx - x) - half;
      float dz = fabsf(mz - z) - half;
      dx = dx > 0.0F ? dx : 0.0F;
      dz = dz > 0.0F ? dz : 0.0F;
      if (dx * dx + dz * dz > r * r) continue;
      float sx = mx - gSimX;
      float sz = mz - gSimZ;
      if (sx * sx + sz * sz > kSimDiscRadius * kSimDiscRadius) continue;
      beginChunk(cx, cz);
      return;
    }
  }
}

int evictAll() {
  int n = 0;
  if (gPend.active) stepPending(kCols);
  for (int i = 0; i < gSlots; i++) {
    if (gPool[i].live && evictSlot(i)) n++;
  }
  return n;
}

int evictedChunks() { return gRecCount; }
int arenaBytes() { return gArenaUsed; }
int evictions() { return gEvictions; }
int restores() { return gRestores; }
int syncFills() { return gSyncFills; }

unsigned int chunkVersion(int cx, int cz) {
  Chunk* ch = findChunk(cx, cz);
  return ch ? ch->ver : 0;
}

bool takeChunkDirty(int cx, int cz, int* box) {
  Chunk* ch = findChunk(cx, cz);
  if (!ch || !ch->dirty) return false;
  if (ch->dirtyFull) {
    box[0] = box[1] = -kDirtyApron;
    box[2] = box[3] = kChunkCells - 1 + kDirtyApron;
  } else {
    box[0] = ch->dx0;
    box[1] = ch->dz0;
    box[2] = ch->dx1;
    box[3] = ch->dz1;
  }
  ch->dirty = false;
  ch->dirtyFull = false;
  return true;
}

bool chunkHasGaps(int cx, int cz) {
  Chunk* ch = findChunk(cx, cz);
  return ch && ch->gaps;
}

const Column* chunkColumns(int cx, int cz) {
  Chunk* ch = findChunk(cx, cz);
  return ch ? ch->col : nullptr;
}

int storedChunks(int* cxs, int* czs, int max) {
  int n = 0;
  for (int i = 0; i < gSlots && n < max; i++) {
    if (!gPool[i].live) continue;
    cxs[n] = gPool[i].cx;
    czs[n] = gPool[i].cz;
    n++;
  }
  return n;
}

const Column* storedColumnAt(int ix, int iz) { return storedColumn(ix, iz); }
bool pendingChunk() { return gPend.active; }

int chunksInUse() { return gUsed; }
int refusedEdits() { return gRefused; }
int lostG() { return gLostG; }

// Packed little-endian edit-delta (M12). Rec payloads use the same
// column pack as evictSlot.
namespace {
constexpr unsigned int kEditMagic = 0x54444552u;  // 'REDT'
constexpr unsigned short kEditVersion = 1;
struct EditHdr {
  unsigned int magic;
  unsigned short version, reserved;
  int recs, arenaBytes, lostG, pad;
};
struct EditRec {
  int cx, cz, bytes, off;
  long long baseG, nowG;
};
}  // namespace

int saveEditsBound() {
  return static_cast<int>(sizeof(EditHdr) + sizeof(EditRec) * (kMaxRecs + kChunkPool) +
                          kArenaBytes);
}

int saveEdits(void* buf, int cap) {
  if (!buf || cap <= 0) return 0;
  if (gPend.active) stepPending(kCols);
  compactArena();
  int live = 0;
  int liveBytes = 0;
  int liveI[kChunkPool];
  int livePay[kChunkPool];
  for (int i = 0; i < gSlots; i++) {
    if (!gPool[i].live) continue;
    liveI[live] = i;
    livePay[live] = editedPayloadBytes(gPool[i]);
    liveBytes += livePay[live];
    live++;
  }
  int recs = gRecCount + live;
  if (recs > kMaxRecs) return 0;
  int arena = gArenaUsed + liveBytes;
  if (arena > kArenaBytes) return 0;
  int bytes = static_cast<int>(sizeof(EditHdr) + sizeof(EditRec) * recs + arena);
  if (bytes > cap) return 0;
  unsigned char* p = static_cast<unsigned char*>(buf);
  EditHdr hdr{};
  hdr.magic = kEditMagic;
  hdr.version = kEditVersion;
  hdr.reserved = 0;
  hdr.recs = recs;
  hdr.arenaBytes = arena;
  hdr.lostG = gLostG;
  hdr.pad = 0;
  memcpy(p, &hdr, sizeof(hdr));
  p += sizeof(hdr);
  int off = 0;
  for (int i = 0; i < gRecCount; i++) {
    EditRec er{};
    er.cx = gRecs[i].cx;
    er.cz = gRecs[i].cz;
    er.bytes = gRecs[i].bytes;
    er.off = off;
    er.baseG = gRecs[i].baseG;
    er.nowG = gRecs[i].nowG;
    memcpy(p, &er, sizeof(er));
    p += sizeof(er);
    off += er.bytes;
  }
  for (int n = 0; n < live; n++) {
    const Chunk& ch = gPool[liveI[n]];
    EditRec er{};
    er.cx = ch.cx;
    er.cz = ch.cz;
    er.bytes = livePay[n];
    er.off = off;
    er.baseG = ch.baseSnowG;
    er.nowG = chunkSnow(ch);
    memcpy(p, &er, sizeof(er));
    p += sizeof(er);
    off += er.bytes;
  }
  for (int i = 0; i < gRecCount; i++) {
    memcpy(p, gArena + gRecs[i].off, gRecs[i].bytes);
    p += gRecs[i].bytes;
  }
  for (int n = 0; n < live; n++) {
    writeEditedPayload(gPool[liveI[n]], p);
    p += livePay[n];
  }
  return bytes;
}

bool loadEdits(const void* buf, int bytes) {
  if (!buf || bytes < static_cast<int>(sizeof(EditHdr))) return false;
  const unsigned char* p = static_cast<const unsigned char*>(buf);
  EditHdr hdr;
  memcpy(&hdr, p, sizeof(hdr));
  if (hdr.magic != kEditMagic || hdr.version != kEditVersion) return false;
  if (hdr.recs < 0 || hdr.recs > kMaxRecs) return false;
  if (hdr.arenaBytes < 0 || hdr.arenaBytes > kArenaBytes) return false;
  int need = static_cast<int>(sizeof(EditHdr) + sizeof(EditRec) * hdr.recs + hdr.arenaBytes);
  if (bytes < need) return false;
  p += sizeof(hdr);
  EditRec recs[kMaxRecs];
  for (int i = 0; i < hdr.recs; i++) {
    memcpy(&recs[i], p, sizeof(EditRec));
    p += sizeof(EditRec);
    if (recs[i].bytes < 0 || recs[i].off < 0) return false;
    if (recs[i].off + recs[i].bytes > hdr.arenaBytes) return false;
  }
  init();
  memcpy(gArena, p, hdr.arenaBytes);
  gArenaUsed = hdr.arenaBytes;
  gRecCount = hdr.recs;
  gLostG = hdr.lostG;
  gEvBaseG = 0;
  gEvNowG = 0;
  for (int i = 0; i < hdr.recs; i++) {
    gRecs[i].cx = recs[i].cx;
    gRecs[i].cz = recs[i].cz;
    gRecs[i].off = recs[i].off;
    gRecs[i].bytes = recs[i].bytes;
    gRecs[i].baseG = recs[i].baseG;
    gRecs[i].nowG = recs[i].nowG;
    gEvBaseG += recs[i].baseG;
    gEvNowG += recs[i].nowG;
  }
  return true;
}

bool gSimRelax = true;
#ifdef RACER_SIM_CHECK
int simCheckCount(int* bad) {
  *bad = gChkBad;
  return gChkN;
}
#endif

unsigned int stateHash() {
  // Per chunk FNV-1a over its coords and every span's fields; chunks are
  // summed so pool order does not matter.
  unsigned int sum = 0;
  for (int i = 0; i < gSlots; i++) {
    const Chunk& ch = gPool[i];
    if (!ch.live) continue;
    unsigned int h = 2166136261u;
    auto mix = [&h](unsigned int v) {
      for (int b = 0; b < 4; b++) {
        h ^= (v >> (b * 8)) & 0xFFu;
        h *= 16777619u;
      }
    };
    mix(static_cast<unsigned int>(ch.cx));
    mix(static_cast<unsigned int>(ch.cz));
    for (int c = 0; c < kCols; c++) {
      const Column& col = ch.col[c];
      mix(col.n);
      for (int k = 0; k < col.n; k++) {
        const Span& sp = col.s[k];
        unsigned int bits;
        memcpy(&bits, &sp.bot, 4);
        mix(bits);
        memcpy(&bits, &sp.top, 4);
        mix(bits);
        mix(static_cast<unsigned int>(sp.massG));
        mix(sp.dens | (static_cast<unsigned int>(sp.mat) << 16) |
            (static_cast<unsigned int>(sp.flags) << 24));
      }
    }
    sum += h;
  }
  return sum;
}

}  // namespace Terrain
}  // namespace Racer
