#include "racer_challenge.hpp"

#include <math.h>

#include "racer_terrain.hpp"

namespace Racer {

namespace {
constexpr float kU = Terrain::kUnitsPerMetre;
constexpr int kCellsPerFrame = 240;
}  // namespace

void Challenge::bounds() {
  float xs[4], zs[4];
  for (int i = 0; i < 4; i++) corner(i, &xs[i], &zs[i]);
  float x0 = xs[0], x1 = xs[0], z0 = zs[0], z1 = zs[0];
  for (int i = 1; i < 4; i++) {
    if (xs[i] < x0) x0 = xs[i];
    if (xs[i] > x1) x1 = xs[i];
    if (zs[i] < z0) z0 = zs[i];
    if (zs[i] > z1) z1 = zs[i];
  }
  ix0 = Terrain::cellOf(x0);
  iz0 = Terrain::cellOf(z0);
  nx = Terrain::cellOf(x1) - ix0 + 1;
  nz = Terrain::cellOf(z1) - iz0 + 1;
}

void Challenge::corner(int i, float* wx, float* wz) const {
  float f = (i == 0 || i == 1) ? halfF : -halfF;
  float r = (i == 0 || i == 3) ? halfR : -halfR;
  float fx = sinf(yaw), fz = cosf(yaw), rx = cosf(yaw), rz = -sinf(yaw);
  *wx = cx + (fx * f + rx * r) * kU;
  *wz = cz + (fz * f + rz * r) * kU;
}

bool Challenge::inside(float wx, float wz) const {
  float dx = (wx - cx) / kU, dz = (wz - cz) / kU;
  float f = dx * sinf(yaw) + dz * cosf(yaw);
  float r = dx * cosf(yaw) - dz * sinf(yaw);
  return fabsf(f) <= halfF && fabsf(r) <= halfR;
}

void Challenge::setup(Kind k, float x, float z, float y, float hf, float hr, float limitS, long long target, float fr) {
  kind = k;
  cx = x;
  cz = z;
  yaw = y;
  halfF = hf;
  halfR = hr;
  limit = limitS;
  targetG = target;
  frac = fr;
  state = Idle;
  clock = doneAt = 0.0F;
  baseG = nowG = 0;
  passes = 0;
  cursor = 0;
  acc = 0;
  bounds();
}

long long Challenge::measureNowG() const {
  long long sum = 0;
  Terrain::Column col;
  for (int j = 0; j < nz; j++)
    for (int i = 0; i < nx; i++) {
      int ix = ix0 + i, iz = iz0 + j;
      if (!inside(Terrain::cellCentre(ix), Terrain::cellCentre(iz))) continue;
      Terrain::columnAt(ix, iz, &col);
      for (int s = 0; s < col.n; s++)
        if (col.s[s].mat == Terrain::MatSnow) sum += col.s[s].massG;
    }
  return sum;
}

void Challenge::begin() {
  baseG = nowG = 0;
  arming = true;
  state = Running;
  clock = doneAt = 0.0F;
  passes = 0;
  cursor = 0;
  acc = 0;
}

float Challenge::progress() const {
  if (state == Idle) return 0.0F;
  float p;
  if (kind == Stockpile) {
    p = targetG > 0 ? static_cast<float>(nowG - baseG) / static_cast<float>(targetG) : 0.0F;
  } else {
    float goal = frac * static_cast<float>(baseG);
    float span = static_cast<float>(baseG) - goal;
    p = span > 0.0F ? (static_cast<float>(baseG - nowG)) / span : 0.0F;
  }
  return p < 0.0F ? 0.0F : (p > 1.0F ? 1.0F : p);
}

void Challenge::update(float dt) {
  scanned = 0;
  if (state != Running) return;
  if (!arming) clock += dt;
  const int total = nx * nz;
  int budget = kCellsPerFrame;
  Terrain::Column col;
  while (budget > 0 && total > 0) {
    int i = cursor % nx, j = cursor / nx;
    int ix = ix0 + i, iz = iz0 + j;
    cursor++;
    budget--;
    scanned++;
    if (inside(Terrain::cellCentre(ix), Terrain::cellCentre(iz))) {
      Terrain::columnAt(ix, iz, &col);
      for (int s = 0; s < col.n; s++)
        if (col.s[s].mat == Terrain::MatSnow) acc += col.s[s].massG;
    }
    if (cursor >= total) {
      cursor = 0;
      nowG = acc;
      acc = 0;
      passes++;
      if (arming) {
        baseG = nowG;
        arming = false;
      }
      break;
    }
  }
  bool met = kind == Stockpile ? (nowG - baseG >= targetG)
                               : (static_cast<float>(nowG) <= frac * static_cast<float>(baseG));
  if (arming) return;
  if (met && passes > 1) {
    state = Won;
    doneAt = clock;
  } else if (clock >= limit) {
    state = Failed;
    doneAt = clock;
  }
}

int Challenge::medal() const {
  if (state != Won || limit <= 0.0F) return 0;
  float f = doneAt / limit;
  return f <= 0.5F ? 3 : (f <= 0.75F ? 2 : 1);
}

}  // namespace Racer
