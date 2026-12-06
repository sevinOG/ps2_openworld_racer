#include "racer_damage.hpp"

#include <math.h>

#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {
constexpr float kG = 9.81F;
constexpr float kRestitution = 0.2F;

// Closest point on segment ab to p: parameter t in [0, 1].
float closestT(const Vec4& a, const Vec4& b, const Vec4& p) {
  float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
  float den = ux * ux + uy * uy + uz * uz;
  if (den < 1e-12F) return 0.0F;
  float t = ((p.x - a.x) * ux + (p.y - a.y) * uy + (p.z - a.z) * uz) / den;
  return t < 0.0F ? 0.0F : (t > 1.0F ? 1.0F : t);
}
}  // namespace

const char* hoseStageName(int s) {
  switch (s) {
    case HoseWeep: return "WEEP";
    case HosePinhole: return "PINHOLE";
    case HoseBurst: return "BURST";
    default: return "OK";
  }
}

void Damage::init() {
  // Lift cylinder cap lines: from the valve block behind the arm towers,
  // along the top of the front frame to each cylinder's base (front-frame
  // local, matching drawLoader's cylinder base at z 1.15, x +-0.68).
  const float u = Terrain::kUnitsPerMetre;
  for (int i = 0; i < kHoseN; i++) {
    float s = i == 0 ? -1.0F : 1.0F;
    hose[i] = Hose{i == 0 ? "left lift cap" : "right lift cap",
                   0.20F, 0.40F, 0.60F * s, 1.10F, 0.22F, 0.70F * s,
                   0.0127F * 0.5F * u + 0.02F, 1.0F, HoseOk, false};
  }
  rock = Rock{};
  lastHitNs = 0.0F;
  lastHitHose = -1;
  stageChanged = -1;
  stainCells = 0;
  stainNewThisFrame = 0;
  stainOrigin = false;
  stainRing = 0;
}

int Damage::stageFor(float h) {
  if (h > 0.90F) return HoseOk;
  if (h > 0.60F) return HoseWeep;
  if (h > 0.25F) return HosePinhole;
  return HoseBurst;
}

int Damage::hit(int i, float j) {
  lastHitNs = j;
  lastHitHose = i;
  if (j > kHitThresholdNs) {
    hose[i].health -= (j - kHitThresholdNs) * kHitPerNs;
    if (hose[i].health < 0.0F) hose[i].health = 0.0F;
  }
  int s = stageFor(hose[i].health);
  if (s != hose[i].stage) {
    hose[i].stage = s;
    stageChanged = i;
  }
  return s;
}

void Damage::fatigue(float dt, float capPa, float reliefPa) {
  float r = capPa / reliefPa;
  if (r < 0.0F) r = 0.0F;
  for (int i = 0; i < kHoseN; i++) {
    Hose& h = hose[i];
    if (h.removed || h.health >= kFatigueBelow || h.health <= 0.0F) continue;
    h.health -= kFatigueRate * r * r * dt;
    if (h.health < 0.0F) h.health = 0.0F;
    int s = stageFor(h.health);
    if (s != h.stage) {
      h.stage = s;
      stageChanged = i;
    }
  }
}

float Damage::liftCapLeakCdA() const {
  float a = 0.0F;
  for (int i = 0; i < kHoseN; i++) {
    if (hose[i].removed) {
      a += kOpenLineCdA;
      continue;
    }
    switch (hose[i].stage) {
      case HoseWeep: a += kWeepCdA; break;
      case HosePinhole: a += kPinholeCdA; break;
      case HoseBurst: a += kBurstCdA; break;
      default: break;
    }
  }
  return a;
}

int Damage::worstStage() const {
  int s = HoseOk;
  for (int i = 0; i < kHoseN; i++) {
    if (hose[i].stage > s) s = hose[i].stage;
  }
  return s;
}

void Damage::removeHose(int i) {
  hose[i].removed = true;
  stageChanged = i;
}

void Damage::installHose(int i) {
  hose[i].removed = false;
  hose[i].health = 1.0F;
  hose[i].stage = HoseOk;
  stageChanged = i;
}

void Damage::dropRock(const Vec4& pos, float radiusU, float massKg) {
  rock.pos = pos;
  rock.vel = Vec4(0.0F, 0.0F, 0.0F);
  rock.radiusU = radiusU;
  rock.massKg = massKg;
  rock.live = true;
  rock.resting = false;
  rock.hits = 0;
}

void Damage::stepRock(float dt, const Vec4* a, const Vec4* b) {
  if (!rock.live || rock.resting) return;
  const float u = Terrain::kUnitsPerMetre;
  rock.vel.y -= kG * u * dt;
  rock.pos.x += rock.vel.x * dt;
  rock.pos.y += rock.vel.y * dt;
  rock.pos.z += rock.vel.z * dt;
  // Hoses: the hose (clamped to the frame) is fixed; the rock's normal
  // velocity into it reverses with restitution and the impulse is m dv.
  for (int i = 0; i < kHoseN; i++) {
    float t = closestT(a[i], b[i], rock.pos);
    Vec4 c(a[i].x + (b[i].x - a[i].x) * t, a[i].y + (b[i].y - a[i].y) * t,
           a[i].z + (b[i].z - a[i].z) * t);
    float dx = rock.pos.x - c.x, dy = rock.pos.y - c.y, dz = rock.pos.z - c.z;
    float d = sqrtf(dx * dx + dy * dy + dz * dz);
    float reach = rock.radiusU + hose[i].radiusU;
    if (d >= reach || d < 1e-6F) continue;
    float nx = dx / d, ny = dy / d, nz = dz / d;
    float vn = rock.vel.x * nx + rock.vel.y * ny + rock.vel.z * nz;  // units/s
    if (vn >= 0.0F) continue;
    float dv = -(1.0F + kRestitution) * vn;
    rock.vel.x += dv * nx;
    rock.vel.y += dv * ny;
    rock.vel.z += dv * nz;
    // Glance off sideways (off the frame), not straight back onto the hose.
    rock.vel.x += nx * 0.5F * u - 0.6F * u;
    rock.pos.x = c.x + nx * reach;
    rock.pos.y = c.y + ny * reach;
    rock.pos.z = c.z + nz * reach;
    rock.hits++;
    hit(i, rock.massKg * dv / u);
  }
  // Ground: lands and stays (snow takes the energy).
  float g = Terrain::heightAt(rock.pos.x, rock.pos.z) + rock.radiusU;
  if (rock.pos.y <= g) {
    rock.pos.y = g;
    rock.vel = Vec4(0.0F, 0.0F, 0.0F);
    rock.resting = true;
  }
}

void Damage::stain(float x, float z, long long leakedMl, int maxNew) {
  stainNewThisFrame = 0;
  if (!stainOrigin) {
    stainCx = Terrain::cellOf(x);
    stainCz = Terrain::cellOf(z);
    stainOrigin = true;
    stainRing = 0;
  }
  long long want = leakedMl / kStainMlPerCell;
  if (want > kStainMax) want = kStainMax;
  // Grow ring by ring (square rings, corners dropped to keep it round).
  while (stainCells < want && stainNewThisFrame < maxNew) {
    int r = stainRing;
    bool any = false;
    for (int dz = -r; dz <= r && stainNewThisFrame < maxNew && stainCells < want; dz++) {
      for (int dx = -r; dx <= r && stainNewThisFrame < maxNew && stainCells < want; dx++) {
        if (dx != -r && dx != r && dz != -r && dz != r) continue;  // ring only
        if (dx * dx + dz * dz > r * r + r) continue;
        any = true;
        if (Terrain::markOil(stainCx + dx, stainCz + dz)) {
          stainCells++;
          stainNewThisFrame++;
        }
      }
    }
    if (stainNewThisFrame >= maxNew || stainCells >= want) {
      // Ring may be partly done: revisit it next frame (markOil skips
      // cells already oiled).
      if (stainCells >= want || !any) break;
      break;
    }
    stainRing++;
    if (stainRing > 40) break;
  }
}

}  // namespace Racer
