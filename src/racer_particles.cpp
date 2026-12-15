#include "racer_particles.hpp"

// V4: spray is unfinished (particles are simulated but not visible yet), so
// it is compiled out unless built with -DRACER_V4_SPRAY. Shadows are unaffected.
#ifdef RACER_V4_SPRAY

#include <math.h>
#include <stdio.h>

#include "racer_terrain.hpp"

namespace Racer {
namespace Particles {

using Solid::V3;
using Tyra::Color;

namespace {

constexpr int kMax = 320;       // live particles (plan budget: <= 400 quads)
constexpr int kEmitters = 16;
constexpr float kDt = 1.0F / 60.0F;

struct P {
  float x, y, z;
  float vx, vy, vz;
  float age, life;
  float size;
  float r, g, b;
  bool dirt;
  float floorY;  // terrain height where it was born
};

struct E {
  float x, z;
  float px, pz;   // previous report
  float hf, hr;
  float fx, fz;   // forward (xz)
  int stamp;      // frame counter of the last report
  int seen;       // reports so far
  float carry;    // fractional spawn accumulator
  unsigned rng;
};

P gP[kMax];
int gN = 0;
E gE[kEmitters];
int gNE = 0;
int gFrame = 0;
#ifdef RACER_V4_DBG
int gDbgReports = 0, gDbgSpawn = 0, gDbgSkipStamp = 0, gDbgSkipSeen = 0, gDbgTele = 0;
#endif

inline float frand(unsigned& s) {  // 0..1
  s = s * 1664525u + 1013904223u;
  return static_cast<float>((s >> 8) & 0xFFFF) / 65535.0F;
}
inline float srnd(unsigned& s) { return frand(s) * 2.0F - 1.0F; }

void spawn(const E& e, unsigned& rng, float mx, float mz, float spd, bool dug) {
  if (gN >= kMax) return;
  P& p = gP[gN++];
  // Behind the footprint, spread across its width.
  float rx = -mz, rz = mx;  // right
  float back = e.hf * (0.75F + 0.35F * frand(rng));
  float side = srnd(rng) * e.hr * 0.9F;
  p.x = e.x - mx * back + rx * side;
  p.z = e.z - mz * back + rz * side;
  float gy = Terrain::heightAt(p.x, p.z);
  p.floorY = gy;
  p.y = gy + 0.25F;
  float kick = 0.6F + 0.9F * (spd > 1.0F ? 1.0F : spd);
  p.vx = -mx * kick * (0.6F + 0.6F * frand(rng)) + srnd(rng) * 0.5F + rx * side * 0.4F;
  p.vz = -mz * kick * (0.6F + 0.6F * frand(rng)) + srnd(rng) * 0.5F + rz * side * 0.4F;
  p.vy = 1.6F + 1.8F * frand(rng) + kick * 0.5F;
  p.age = 0.0F;
  p.life = 0.6F + 0.5F * frand(rng);
  p.size = 0.24F + 0.16F * frand(rng);
  // Lit snow puff: warm brownish white, lighter than the cool lavender snow
  // (blue-grey 176,186,214 matched the snow ~190,190,215 and vanished). Dirt
  // clods when working dug ground.
  p.dirt = dug && frand(rng) < 0.45F;
  float j = srnd(rng) * 8.0F;
  if (p.dirt) {
    p.r = 112.0F + j; p.g = 84.0F + j; p.b = 56.0F + j;
  } else {
    p.r = 240.0F + j; p.g = 230.0F + j; p.b = 208.0F + j;
  }
}

}  // namespace

void ground(const V3& c, const V3& fwd, float hfW, float hrW) {
#ifdef RACER_V4_DBG
  gDbgReports++;
#endif
  int best = -1;
  float bd = 1e9F;
  for (int i = 0; i < gNE; i++) {
    float dx = gE[i].x - c.x, dz = gE[i].z - c.z;
    float d = dx * dx + dz * dz;
    if (d < bd) {
      bd = d;
      best = i;
    }
  }
  float tol = 0.6F * (hfW + hrW) + 1.0F;
  E* e = nullptr;
  if (best >= 0 && bd < tol * tol) {
    e = &gE[best];
  } else if (gNE < kEmitters) {
    e = &gE[gNE++];
    e->px = c.x;
    e->pz = c.z;
    e->seen = 0;
    e->carry = 0.0F;
    e->rng = 777u + 131u * static_cast<unsigned>(gNE);
    e->stamp = gFrame - 1;
  } else {
    return;
  }
  if (e->stamp != gFrame) {
    e->px = e->x;
    e->pz = e->z;
  }
  e->x = c.x;
  e->z = c.z;
  e->hf = hfW;
  e->hr = hrW;
  float fl = sqrtf(fwd.x * fwd.x + fwd.z * fwd.z);
  e->fx = fl > 1e-4F ? fwd.x / fl : 0.0F;
  e->fz = fl > 1e-4F ? fwd.z / fl : 1.0F;
  e->stamp = gFrame;
  e->seen++;
}

void updateAndDraw() {
  gFrame++;
  // Emit.
  for (int i = 0; i < gNE; i++) {
    E& e = gE[i];
    if (e.stamp != gFrame - 1 || e.seen < 2) {
#ifdef RACER_V4_DBG
      if (e.stamp != gFrame - 1) gDbgSkipStamp++; else gDbgSkipSeen++;
#endif
      continue;
    }  // not built this frame (cached / off screen)
    float dx = e.x - e.px, dz = e.z - e.pz;
    float dist = sqrtf(dx * dx + dz * dz);
    if (dist > 3.0F) {
#ifdef RACER_V4_DBG
      gDbgTele++;
#endif
      continue;
    }  // teleported (test camera moves, respawn)
    float spd = dist / kDt;     // world units / s
    bool dug = Terrain::editedAt(e.x, e.z);
    float rate = 0.0F;
    if (spd > 0.6F) rate = 24.0F + 20.0F * (spd > 6.0F ? 6.0F : spd);
    if (dug && spd > 0.15F) rate += 30.0F;
    if (rate <= 0.0F) continue;
    // Travel direction: motion if moving, else facing.
    float mx = e.fx, mz = e.fz;
    if (dist > 1e-3F) {
      mx = dx / dist;
      mz = dz / dist;
    }
    e.carry += rate * kDt;
    while (e.carry >= 1.0F) {
      e.carry -= 1.0F;
      spawn(e, e.rng, mx, mz, spd, dug);
#ifdef RACER_V4_DBG
      gDbgSpawn++;
#endif
    }
  }
  // Simulate and draw as camera-facing quads.
  V3 eye = Solid::eyePos();
  int w = 0;
  for (int i = 0; i < gN; i++) {
    P& p = gP[i];
    p.age += kDt;
    if (p.age >= p.life) continue;
    p.vy -= 7.0F * kDt;
    p.vx *= 0.97F;
    p.vz *= 0.97F;
    p.x += p.vx * kDt;
    p.y += p.vy * kDt;
    p.z += p.vz * kDt;
    if (p.y < p.floorY - 0.3F) continue;
    float t = p.age / p.life;
    float a = 120.0F * (1.0F - t) * (t < 0.1F ? t / 0.1F : 1.0F);
    float s = p.size * (1.0F + 1.2F * t);
    // Billboard basis from the view direction.
    float vx = p.x - eye.x, vz = p.z - eye.z;
    float vl = sqrtf(vx * vx + vz * vz);
    float rx = 1.0F, rz = 0.0F;
    if (vl > 1e-3F) {
      rx = vz / vl;
      rz = -vx / vl;
    }
    // Soft puff: centre opaque-ish, rim transparent (4-triangle fan).
    V3 ctr(p.x, p.y, p.z);
    V3 q0(p.x - rx * s, p.y - s, p.z - rz * s), q1(p.x + rx * s, p.y - s, p.z + rz * s);
    V3 q2(p.x + rx * s, p.y + s, p.z + rz * s), q3(p.x - rx * s, p.y + s, p.z - rz * s);
    // Rim keeps some alpha so the puff has a body; bottom corners are shaded.
    float ar = a * 0.12F;
    Color cc(p.r, p.g, p.b, a), ce(p.r, p.g, p.b, ar);
    float k = p.dirt ? 0.85F : 0.78F;
    Color cd(p.r * k, p.g * k, p.b * k, a), cde(p.r * k, p.g * k, p.b * k, ar);
    Solid::triRaw(Solid::Shadow, ctr, q0, q1, cd, cde, cde);  // bottom
    Solid::triRaw(Solid::Shadow, ctr, q1, q2, cc, ce, ce);
    Solid::triRaw(Solid::Shadow, ctr, q2, q3, cc, ce, ce);    // top
    Solid::triRaw(Solid::Shadow, ctr, q3, q0, cc, ce, ce);
    if (w != i) gP[w] = p;
    w++;
  }
  gN = w;
#ifdef RACER_V4_DBG
  if (gFrame % 15 == 0 && gN > 0) {
    const P& q = gP[0];
    printf("V4POS f=%d p0=(%.2f,%.2f,%.2f) size=%.2f age=%.2f/%.2f eye=(%.2f,%.2f,%.2f) emit0=(%.2f,%.2f) terr=%.2f\n", gFrame,
           q.x, q.y, q.z, q.size, q.age, q.life, eye.x, eye.y, eye.z, gE[0].x, gE[0].z, Terrain::heightAt(q.x, q.z));
  }
#endif
#ifdef RACER_V4_DBG
  if (gFrame % 60 == 0) {
    printf("V4DBG f=%d reports=%d emitters=%d skipStamp=%d skipSeen=%d tele=%d spawned=%d live=%d |", gFrame, gDbgReports, gNE, gDbgSkipStamp, gDbgSkipSeen, gDbgTele, gDbgSpawn, gN);
    for (int i = 0; i < gNE; i++) printf(" [%.1f,%.1f st=%d seen=%d]", gE[i].x, gE[i].z, gE[i].stamp, gE[i].seen);
    printf("\n");
    gDbgReports = gDbgSpawn = gDbgSkipStamp = gDbgSkipSeen = gDbgTele = 0;
  }
#endif
}

int liveCount() { return gN; }

}  // namespace Particles
}  // namespace Racer
#endif  // RACER_V4_SPRAY
