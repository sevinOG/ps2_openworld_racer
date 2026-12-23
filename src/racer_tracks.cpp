#include "racer_tracks.hpp"

#if RACER_BUGGY_TRACKS

#include "gfx/racer_gfx.hpp"
#include "racer_terrain.hpp"

#include <malloc.h>
#include <math.h>

namespace Racer {
namespace Tracks {

using Tyra::Color;
using Tyra::M4x4;
using Tyra::StaPipBag;
using Tyra::StaPipColorBag;
using Tyra::StaPipInfoBag;
using Tyra::StaticPipeline;
using Tyra::Vec4;

namespace {

// Stock ute contact geometry (matches racer_game.cpp). Physics may move
// these later; tracks still read as four tire lines at the current stance.
constexpr float kHalfTrack = 0.915F;
constexpr float kAxleFrontZ = 1.47F;
constexpr float kAxleRearZ = -1.824F;
constexpr float kWheelX[4] = {-kHalfTrack, kHalfTrack, -kHalfTrack, kHalfTrack};
constexpr float kWheelZ[4] = {kAxleRearZ, kAxleRearZ, kAxleFrontZ, kAxleFrontZ};

constexpr int kMarks = 160;     // ring of stamped quads (~0.4 ms worst draw)
constexpr int kPuffs = 28;      // live snow kick-up quads
constexpr int kMarkVerts = kMarks * 6;
constexpr int kPuffVerts = kPuffs * 6;
constexpr int kCap = kMarkVerts + kPuffVerts;
constexpr float kStamp = 0.30F;     // world units between stamps
constexpr float kHalfW = 0.13F;     // half tire print width
constexpr float kLife = 18.0F;      // seconds until a mark is gone
constexpr float kFadeNear = 26.0F;  // full alpha inside this range of the car
constexpr float kFadeFar = 52.0F;   // gone past this range
constexpr float kLift = 0.038F;

struct Mark {
  float x[4], y[4], z[4];
  float age;
  float str;
  float cx, cz;
};

struct Puff {
  float x, y, z;
  float vx, vy, vz;
  float age, life, size;
  float floorY;
};

struct Wheel {
  float x, z;
  float yL, yR;
  bool have;
};

Mark gM[kMarks];
int gHead = 0;
int gLive = 0;
Puff gP[kPuffs];
int gPN = 0;
Wheel gW[4];
float gCarX = 0.0F, gCarZ = 0.0F;
float gPrevSpeed = 0.0F;
unsigned gRng = 0xC0FFEEu;
bool gReady = false;

alignas(16) Vec4* gV = nullptr;
alignas(16) Color* gC = nullptr;
M4x4 gModel;
StaPipBag gBag;
StaPipInfoBag gInfo;
StaPipColorBag gColor;
int gN = 0;

inline float frand() {
  gRng = gRng * 1664525u + 1013904223u;
  return static_cast<float>((gRng >> 8) & 0xFFFFu) / 65535.0F;
}

inline float clampf(float v, float a, float b) {
  if (v < a) return a;
  if (v > b) return b;
  return v;
}

void stamp(float x0, float z0, float y0l, float y0r, float x1, float z1, float y1l, float y1r,
           float rx, float rz, float str) {
  Mark& m = gM[gHead];
  gHead++;
  if (gHead >= kMarks) gHead = 0;
  if (gLive < kMarks) gLive++;
  m.x[0] = x0 + rx;
  m.z[0] = z0 + rz;
  m.y[0] = y0l;
  m.x[1] = x0 - rx;
  m.z[1] = z0 - rz;
  m.y[1] = y0r;
  m.x[2] = x1 - rx;
  m.z[2] = z1 - rz;
  m.y[2] = y1r;
  m.x[3] = x1 + rx;
  m.z[3] = z1 + rz;
  m.y[3] = y1l;
  m.age = 0.0F;
  m.str = str;
  m.cx = 0.5F * (x0 + x1);
  m.cz = 0.5F * (z0 + z1);
}

void spawnPuff(float x, float z, float fx, float fz, float rx, float rz, float kick) {
  if (gPN >= kPuffs) return;
  Puff& p = gP[gPN++];
  float side = (frand() * 2.0F - 1.0F) * 0.10F;
  p.x = x + rx * side;
  p.z = z + rz * side;
  p.floorY = Terrain::heightAt(p.x, p.z);
  p.y = p.floorY + 0.12F;
  float back = 0.7F + 0.8F * kick;
  p.vx = -fx * back + rx * side * 2.0F + (frand() - 0.5F) * 0.4F;
  p.vz = -fz * back + rz * side * 2.0F + (frand() - 0.5F) * 0.4F;
  p.vy = 1.1F + 1.3F * frand() + kick * 0.6F;
  p.age = 0.0F;
  p.life = 0.38F + 0.28F * frand();
  p.size = 0.08F + 0.10F * frand();
}

void putV(int i, float x, float y, float z) {
  gV[i].x = x;
  gV[i].y = y;
  gV[i].z = z;
  gV[i].w = 1.0F;
}

void putC(int i, float r, float g, float b, float a) {
  gC[i].r = r;
  gC[i].g = g;
  gC[i].b = b;
  gC[i].a = a;
}

void quad(float x0, float y0, float z0, float x1, float y1, float z1, float x2, float y2, float z2,
          float x3, float y3, float z3, float r, float g, float b, float a) {
  if (gN + 6 > kCap) return;
  putV(gN + 0, x0, y0, z0);
  putV(gN + 1, x1, y1, z1);
  putV(gN + 2, x2, y2, z2);
  putV(gN + 3, x0, y0, z0);
  putV(gN + 4, x2, y2, z2);
  putV(gN + 5, x3, y3, z3);
  for (int k = 0; k < 6; k++) putC(gN + k, r, g, b, a);
  gN += 6;
}

}  // namespace

void init() {
  if (gReady) return;
  gV = static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kCap));
  gC = static_cast<Color*>(memalign(128, sizeof(Color) * kCap));
  gModel = M4x4::Identity;
  gInfo.model = &gModel;
  gInfo.shadingType = Tyra::TyraShadingGouraud;
  gInfo.textureMappingType = Tyra::TyraLinear;
  gInfo.blendingEnabled = true;
  gInfo.fullClipChecks = false;
  gInfo.frustumCulling = Tyra::PipelineInfoBagFrustumCulling_None;
  gColor.single = nullptr;
  gColor.many = gC;
  gBag.info = &gInfo;
  gBag.color = &gColor;
  gBag.vertices = gV;
  gBag.lighting = nullptr;
  gBag.texture = nullptr;
  gN = 0;
  gLive = 0;
  gHead = 0;
  gPN = 0;
  for (int i = 0; i < kMarks; i++) gM[i].str = 0.0F;
  for (int i = 0; i < 4; i++) gW[i].have = false;
  gReady = gV != nullptr && gC != nullptr;
}

void tick(float dt, float carX, float carZ, float yaw, float speed, float slideFwd, float slideLat,
          float yawRate, bool driving) {
  if (!gReady) return;
  if (dt < 0.0F) dt = 0.0F;
  if (dt > 0.08F) dt = 0.08F;
  gCarX = carX;
  gCarZ = carZ;

  for (int i = 0; i < kMarks; i++) {
    if (gM[i].str <= 0.0F) continue;
    gM[i].age += dt;
    if (gM[i].age >= kLife) gM[i].str = 0.0F;
  }

  float c = cosf(yaw);
  float s = sinf(yaw);
  float fx = s, fz = c;  // car forward in world xz (same basis as updateInCar)
  float rx = c, rz = -s;

  float slip = fabsf(slideLat) + 0.55F * fabsf(slideFwd) + 0.35F * fabsf(yawRate) * fabsf(speed);
  float dSpd = (speed - gPrevSpeed) / (dt > 1.0e-4F ? dt : 1.0e-4F);
  gPrevSpeed = speed;
  bool sliding = slip > 0.45F;
  bool accel = driving && (dSpd > 6.0F || (dSpd < -10.0F && fabsf(speed) > 1.0F));
  bool moving = driving && fabsf(speed) + fabsf(slideFwd) + fabsf(slideLat) > 0.35F;

  if (!driving) {
    for (int i = 0; i < 4; i++) gW[i].have = false;
  } else {
    float str = 0.55F + 0.45F * clampf(slip / 2.4F, 0.0F, 1.0F);
    if (fabsf(speed) > 8.0F) str += 0.08F;
    if (str > 1.0F) str = 1.0F;
    float halfW = kHalfW * (sliding ? 1.18F : 1.0F);
    for (int i = 0; i < 4; i++) {
      float wx = carX + c * kWheelX[i] + s * kWheelZ[i];
      float wz = carZ - s * kWheelX[i] + c * kWheelZ[i];
      float yL = Terrain::heightAt(wx + rx * halfW, wz + rz * halfW) + kLift;
      float yR = Terrain::heightAt(wx - rx * halfW, wz - rz * halfW) + kLift;
      Wheel& w = gW[i];
      if (!w.have) {
        w.x = wx;
        w.z = wz;
        w.yL = yL;
        w.yR = yR;
        w.have = true;
        continue;
      }
      float dx = wx - w.x, dz = wz - w.z;
      float dist = sqrtf(dx * dx + dz * dz);
      if (dist > 3.0F) {
        w.x = wx;
        w.z = wz;
        w.yL = yL;
        w.yR = yR;
        continue;
      }
      if (dist >= kStamp) {
        stamp(w.x, w.z, w.yL, w.yR, wx, wz, yL, yR, rx * halfW, rz * halfW, str);
        w.x = wx;
        w.z = wz;
        w.yL = yL;
        w.yR = yR;
      }
      if (moving && (sliding || accel) && (i < 2 || sliding)) {
        // Rear wheels throw more; a slide kicks from every contact.
        if (frand() < (sliding ? 0.55F : 0.28F)) {
          float kick = clampf(0.35F + slip * 0.25F + fabsf(dSpd) * 0.02F, 0.35F, 1.4F);
          spawnPuff(wx, wz, fx, fz, rx, rz, kick);
        }
      }
    }
  }

  int wri = 0;
  for (int i = 0; i < gPN; i++) {
    Puff& p = gP[i];
    p.age += dt;
    if (p.age >= p.life) continue;
    p.vy -= 8.5F * dt;
    p.vx *= 0.96F;
    p.vz *= 0.96F;
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.z += p.vz * dt;
    if (p.y < p.floorY - 0.05F) continue;
    if (wri != i) gP[wri] = p;
    wri++;
  }
  gPN = wri;
}

bool pending() {
  if (!gReady) return false;
  if (gPN > 0) return true;
  for (int i = 0; i < kMarks; i++) {
    if (gM[i].str > 0.0F) return true;
  }
  return false;
}

void draw(StaticPipeline* stapip, const Vec4& eye) {
  if (!gReady || !stapip) return;
  gN = 0;

  for (int i = 0; i < kMarks; i++) {
    const Mark& m = gM[i];
    if (m.str <= 0.0F) continue;
    float t = m.age / kLife;
    float fadeT = 1.0F - t;
    fadeT *= fadeT;
    float dx = m.cx - gCarX, dz = m.cz - gCarZ;
    float dist = sqrtf(dx * dx + dz * dz);
    float fadeD = 1.0F;
    if (dist > kFadeNear) {
      fadeD = 1.0F - (dist - kFadeNear) / (kFadeFar - kFadeNear);
      if (fadeD <= 0.0F) continue;
    }
    float a = 78.0F * m.str * fadeT * fadeD;
    if (a < 3.0F) continue;
    // Packed snow: cooler and a little darker than the open surface.
    quad(m.x[0], m.y[0], m.z[0], m.x[1], m.y[1], m.z[1], m.x[2], m.y[2], m.z[2], m.x[3], m.y[3],
         m.z[3], 148.0F, 158.0F, 176.0F, a);
  }

  for (int i = 0; i < gPN; i++) {
    const Puff& p = gP[i];
    float t = p.age / p.life;
    float a = 96.0F * (1.0F - t) * (t < 0.10F ? t / 0.10F : 1.0F);
    float sz = p.size * (0.85F + 1.4F * t);
    float vx = p.x - eye.x, vz = p.z - eye.z;
    float vl = sqrtf(vx * vx + vz * vz);
    float bx = 1.0F, bz = 0.0F;
    if (vl > 1.0e-3F) {
      bx = vz / vl;
      bz = -vx / vl;
    }
    quad(p.x - bx * sz, p.y - sz, p.z - bz * sz, p.x + bx * sz, p.y - sz, p.z + bz * sz,
         p.x + bx * sz, p.y + sz, p.z + bz * sz, p.x - bx * sz, p.y + sz, p.z - bz * sz, 246.0F,
         248.0F, 252.0F, a);
  }

  if (gN <= 0) return;
  Gfx::syncRange(gV, sizeof(Vec4) * static_cast<unsigned>(gN));
  Gfx::syncRange(gC, sizeof(Color) * static_cast<unsigned>(gN));
  gBag.count = static_cast<u32>(gN);
  stapip->core.render(&gBag);
}

}  // namespace Tracks
}  // namespace Racer

#endif  // RACER_BUGGY_TRACKS
