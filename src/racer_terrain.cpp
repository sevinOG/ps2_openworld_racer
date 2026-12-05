#include "racer_terrain.hpp"

#include <math.h>
#include <string.h>

namespace Racer {
namespace Terrain {

const MaterialProps kMaterials[MatCount] = {
    {"rock", 2600, 10.0F},
    {"soil", 1500, 0.70F},   // ~35 deg
    {"snow", 150, 0.53F},    // ~28 deg, fresh powder
};

namespace {

struct Chunk {
  int cx, cz;
  long long baseSnowG;
  Column col[kChunkCells * kChunkCells];
};

constexpr int kHashSize = 128;  // power of two, > kChunkPool
Chunk gPool[kChunkPool];
int gUsed = 0;
short gHash[kHashSize];         // pool index + 1, 0 = empty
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

Chunk* allocChunk(int cx, int cz) {
  if (gUsed >= kChunkPool) return nullptr;
  Chunk* ch = &gPool[gUsed];
  ch->cx = cx;
  ch->cz = cz;
  int x0 = cx << kChunkShift;
  int z0 = cz << kChunkShift;
  for (int j = 0; j < kChunkCells; j++) {
    for (int i = 0; i < kChunkCells; i++) {
      buildColumn(x0 + i, z0 + j, &ch->col[j * kChunkCells + i]);
    }
  }
  ch->baseSnowG = chunkSnow(*ch);
  unsigned int h = hashOf(cx, cz);
  for (int probe = 0; probe < kHashSize; probe++) {
    short& e = gHash[(h + probe) & (kHashSize - 1)];
    if (e == 0) {
      e = static_cast<short>(gUsed + 1);
      break;
    }
  }
  gUsed++;
  return ch;
}

inline Column* storedColumn(int ix, int iz) {
  Chunk* ch = findChunk(chunkCoord(ix), chunkCoord(iz));
  if (!ch) return nullptr;
  int lx = ix & (kChunkCells - 1);
  int lz = iz & (kChunkCells - 1);
  return &ch->col[lz * kChunkCells + lx];
}

void markDirty(int ix, int iz) {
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

float generator(float x, float z) {
  float h = 0.0F;
  h += 4.2F * sinf(x * 0.045F) * cosf(z * 0.038F);
  h += 6.5F * sinf(x * 0.017F + 0.6F) * sinf(z * 0.015F);
  h += 2.0F * sinf(x * 0.09F + z * 0.06F);
  float dx = x - 95.0F;
  float dz = z - 70.0F;
  h += 46.0F * expf(-(dx * dx + dz * dz) / 2400.0F);
  float dx2 = x + 120.0F;
  float dz2 = z - 30.0F;
  h += 24.0F * expf(-(dx2 * dx2 + dz2 * dz2) / 3800.0F);
  float dx3 = x - 20.0F;
  float dz3 = z + 110.0F;
  h += 16.0F * expf(-(dx3 * dx3 + dz3 * dz3) / 2800.0F);
  return h;
}

void init() {
  memset(gHash, 0, sizeof(gHash));
  gLast = nullptr;
  gUsed = 0;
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
  if (c) return c;
  float dx = cellCentre(ix) - gSimX;
  float dz = cellCentre(iz) - gSimZ;
  if (dx * dx + dz * dz > kSimDiscRadius * kSimDiscRadius) {
    gRefused++;
    return nullptr;
  }
  Chunk* ch = allocChunk(chunkCoord(ix), chunkCoord(iz));
  if (!ch) {
    gRefused++;
    return nullptr;
  }
  return storedColumn(ix, iz);
}

int carveAbove(int ix, int iz, float cutY, unsigned char mat, int maxG) {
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

int deposit(int ix, int iz, unsigned char mat, int massG) {
  if (massG <= 0) return 0;
  Column* c = editColumn(ix, iz);
  if (!c) return 0;
  if (c->n > 0 && c->s[c->n - 1].mat == mat) {
    Span& sp = c->s[c->n - 1];
    sp.massG += massG;
    refreshTop(&sp);
    sp.flags |= 1;
  } else {
    if (c->n >= kMaxSpans) return 0;
    float base = columnTop(*c);
    Span sp = {base, base, massG, kMaterials[mat].densityKgM3, mat, 1};
    refreshTop(&sp);
    c->s[c->n++] = sp;
  }
  markDirty(ix, iz);
  return massG;
}

int relax(int ix0, int iz0, int ix1, int iz1, int iters) {
  int movedG = 0;
  static const int kNx[4] = {1, -1, 0, 0};
  static const int kNz[4] = {0, 0, 1, -1};
  static int sweep = 0;
  if (gUsed == 0) return 0;
  const float limit = kMaterials[MatSnow].reposeTan * kCell;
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
        if (top.mat != MatSnow) continue;
        for (int k = 0; k < 4; k++) {
          Column* b = storedColumn(ix + kNx[k], iz + kNz[k]);
          if (!b) {
            // Neighbour chunk not stored yet: compare against the generated
            // column and only allocate it if snow actually has to flow in,
            // so a pile at a chunk edge does not stand as a wall.
            if (!(top.flags & 1)) continue;
            Column gen;
            buildColumn(ix + kNx[k], iz + kNz[k], &gen);
            if (top.top - columnTop(gen) <= limit) continue;
            b = editColumn(ix + kNx[k], iz + kNz[k]);
            if (!b) continue;
          }
          if (b->n == 0) continue;
          bool disturbed =
              (top.flags & 1) || (b->s[b->n - 1].flags & 1);
          if (!disturbed) continue;
          float diff = top.top - columnTop(*b);
          if (diff <= limit) continue;
          // Move a quarter of the excess (four neighbours share it).
          float moveT = (diff - limit) * 0.25F;
          int g = massOf(moveT, top.dens);
          if (g > top.massG) g = top.massG;
          if (g <= 0) continue;
          if (deposit(ix + kNx[k], iz + kNz[k], MatSnow, g) != g) continue;
          top.massG -= g;
          movedG += g;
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
  return movedG;
}

int moveSnow(int sx, int sz, int dx, int dz, float aboveY, int maxG) {
  int g = carveAbove(sx, sz, aboveY, MatSnow, maxG);
  if (g <= 0) return 0;
  int put = deposit(dx, dz, MatSnow, g);
  if (put == g) return g;
  // Could not place it (pool or disc): give it back where it came from.
  int back = deposit(sx, sz, MatSnow, g);
  if (back != g) gLostG += g - back;
  return 0;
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
  long long g = 0;
  for (int i = 0; i < gUsed; i++) g += chunkSnow(gPool[i]);
  return g;
}

long long snowMassBaseG() {
  long long g = 0;
  for (int i = 0; i < gUsed; i++) g += gPool[i].baseSnowG;
  return g;
}

int chunksInUse() { return gUsed; }
int refusedEdits() { return gRefused; }
int lostG() { return gLostG; }

}  // namespace Terrain
}  // namespace Racer
