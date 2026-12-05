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

float shadeOf(float dhdx, float dhdz) {
  // Normal (-dh/dx, 1, -dh/dz), normalized, dot light.
  float nx = -dhdx, nz = -dhdz;
  float inv = 1.0F / sqrtf(nx * nx + 1.0F + nz * nz);
  float d = (nx * kLx + kLy + nz * kLz) * inv;
  if (d < 0.0F) d = 0.0F;
  return 0.58F + 0.42F * d;
}

// Top of a cell: the stored column if there is one (fast, no copy), else
// the generated surface at the cell centre.
float cellTop(int ix, int iz) {
  const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
  if (c) return Terrain::columnTop(*c);
  return Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
}

Color matColor(const Terrain::Column& c, float shade) {
  float r = 226.0F, g = 220.0F, b = 236.0F;  // loose snow, lavender white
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
    fine[i].ver = 0;
    fine[i].used = 0;
  }
}

void GroundRenderer::buildRing(int fcx, int fcz) {
  ringCx = fcx;
  ringCz = fcz;
  for (int j = 0; j < kRingVerts; j++) {
    for (int i = 0; i < kRingVerts; i++) {
      float x = static_cast<float>(fcx - kRing + i) * kChunkSize;
      float z = static_cast<float>(fcz - kRing + j) * kChunkSize;
      ringH[j * kRingVerts + i] = Terrain::generator(x, z);
    }
  }
  for (int j = 0; j < kRingVerts; j++) {
    for (int i = 0; i < kRingVerts; i++) {
      int i0 = i > 0 ? i - 1 : i, i1 = i < kRingVerts - 1 ? i + 1 : i;
      int j0 = j > 0 ? j - 1 : j, j1 = j < kRingVerts - 1 ? j + 1 : j;
      float dx = (ringH[j * kRingVerts + i1] - ringH[j * kRingVerts + i0]) /
                 (static_cast<float>(i1 - i0) * kChunkSize);
      float dz = (ringH[j1 * kRingVerts + i] - ringH[j0 * kRingVerts + i]) /
                 (static_cast<float>(j1 - j0) * kChunkSize);
      float s = shadeOf(dx, dz);
      ringC[j * kRingVerts + i] = Color(214.0F * s, 208.0F * s, 228.0F * s, 128.0F);
    }
  }
}

void GroundRenderer::meshChunk(FineSlot* s, int cx, int cz, unsigned int ver) {
  remeshes++;
  s->cx = cx;
  s->cz = cz;
  s->ver = ver;
  const int n = kFineQuads + 1;
  float h[n + 2][n + 2];  // one extra ring for normals
  int x0 = cx << Terrain::kChunkShift;
  int z0 = cz << Terrain::kChunkShift;
  for (int j = -1; j <= n; j++) {
    for (int i = -1; i <= n; i++) {
      // Corner of cells: average of the four cell tops around it (what
      // heightAt gives at a cell corner).
      int ix = x0 + i * kFineStep;
      int iz = z0 + j * kFineStep;
      h[j + 1][i + 1] = 0.25F * (cellTop(ix - 1, iz - 1) + cellTop(ix, iz - 1) +
                                 cellTop(ix - 1, iz) + cellTop(ix, iz));
    }
  }
  const float d = Terrain::kCell * kFineStep;
  Color col[n][n];
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      float dx = (h[j + 1][i + 2] - h[j + 1][i]) / (2.0F * d);
      float dz = (h[j + 2][i + 1] - h[j][i + 1]) / (2.0F * d);
      int ix = x0 + i * kFineStep;
      int iz = z0 + j * kFineStep;
      if (ix >= x0 + Terrain::kChunkCells) ix = x0 + Terrain::kChunkCells - 1;
      if (iz >= z0 + Terrain::kChunkCells) iz = z0 + Terrain::kChunkCells - 1;
      const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
      Terrain::Column none;
      none.n = 0;
      col[j][i] = matColor(c ? *c : none, shadeOf(dx, dz));
    }
  }
  int k = 0;
  for (int j = 0; j < kFineQuads; j++) {
    for (int i = 0; i < kFineQuads; i++) {
      float xa = static_cast<float>(x0 + i * kFineStep) * Terrain::kCell;
      float za = static_cast<float>(z0 + j * kFineStep) * Terrain::kCell;
      Vec4 p00(xa, h[j + 1][i + 1], za);
      Vec4 p10(xa + d, h[j + 1][i + 2], za);
      Vec4 p01(xa, h[j + 2][i + 1], za + d);
      Vec4 p11(xa + d, h[j + 2][i + 2], za + d);
      s->v[k] = p00; s->c[k++] = col[j][i];
      s->v[k] = p10; s->c[k++] = col[j][i + 1];
      s->v[k] = p11; s->c[k++] = col[j + 1][i + 1];
      s->v[k] = p00; s->c[k++] = col[j][i];
      s->v[k] = p11; s->c[k++] = col[j + 1][i + 1];
      s->v[k] = p01; s->c[k++] = col[j + 1][i];
    }
  }
}

void GroundRenderer::draw(Tyra::StaticPipeline* stapip, float focusX, float focusZ) {
  frame++;
  tris = 0;
  remeshes = 0;
  int fcx = static_cast<int>(floorf(focusX / kChunkSize));
  int fcz = static_cast<int>(floorf(focusZ / kChunkSize));
  if (fcx != ringCx || fcz != ringCz) buildRing(fcx, fcz);

  // Fine patches for stored chunks near the focus (nearest first fill the
  // slots; anything beyond the slots draws nothing new this frame).
  int drawnX[kFineSlots], drawnZ[kFineSlots];
  int drawnN = 0;
  int cxs[64], czs[64];
  int n = Terrain::storedChunks(cxs, czs, 64);
  const float reach = 14.0F;
  for (int q = 0; q < n; q++) {
    float mx = (static_cast<float>(cxs[q]) + 0.5F) * kChunkSize - focusX;
    float mz = (static_cast<float>(czs[q]) + 0.5F) * kChunkSize - focusZ;
    if (mx * mx + mz * mz > reach * reach) continue;
    unsigned int ver = Terrain::chunkVersion(cxs[q], czs[q]);
    FineSlot* s = nullptr;
    FineSlot* oldest = &fine[0];
    for (int i = 0; i < kFineSlots; i++) {
      if (fine[i].cx == cxs[q] && fine[i].cz == czs[q]) {
        s = &fine[i];
        break;
      }
      if (fine[i].used < oldest->used) oldest = &fine[i];
    }
    if (!s) {
      if (oldest->used == frame) continue;  // all slots taken this frame
      s = oldest;
      s->ver = 0;
    }
    if (s->ver != ver || s->cx != cxs[q] || s->cz != czs[q]) meshChunk(s, cxs[q], czs[q], ver);
    s->used = frame;
    drawnX[drawnN] = cxs[q];
    drawnZ[drawnN] = czs[q];
    drawnN++;
    bag.vertices = s->v;
    colorBag.many = s->c;
    colorBag.single = nullptr;
    bag.count = kFineVerts;
    stapip->core.render(&bag);
    tris += kFineVerts / 3;
  }

  // Coarse ring, minus stored chunks.
  int k = 0;
  for (int j = 0; j < 2 * kRing; j++) {
    for (int i = 0; i < 2 * kRing; i++) {
      int cx = fcx - kRing + i;
      int cz = fcz - kRing + j;
      bool fineHere = false;
      for (int f = 0; f < drawnN; f++) {
        if (drawnX[f] == cx && drawnZ[f] == cz) {
          fineHere = true;
          break;
        }
      }
      if (fineHere) continue;
      float xa = static_cast<float>(cx) * kChunkSize;
      float za = static_cast<float>(cz) * kChunkSize;
      int a = j * kRingVerts + i;
      int b = a + 1;
      int c = a + kRingVerts;
      int e = c + 1;
      Vec4 p00(xa, ringH[a], za), p10(xa + kChunkSize, ringH[b], za);
      Vec4 p01(xa, ringH[c], za + kChunkSize), p11(xa + kChunkSize, ringH[e], za + kChunkSize);
      ringTriV[k] = p00; ringTriC[k++] = ringC[a];
      ringTriV[k] = p10; ringTriC[k++] = ringC[b];
      ringTriV[k] = p11; ringTriC[k++] = ringC[e];
      ringTriV[k] = p00; ringTriC[k++] = ringC[a];
      ringTriV[k] = p11; ringTriC[k++] = ringC[e];
      ringTriV[k] = p01; ringTriC[k++] = ringC[c];
    }
  }
  if (k > 0) {
    bag.vertices = ringTriV;
    colorBag.many = ringTriC;
    colorBag.single = nullptr;
    bag.count = static_cast<u32>(k);
    stapip->core.render(&bag);
    tris += k / 3;
  }
}

}  // namespace Racer
