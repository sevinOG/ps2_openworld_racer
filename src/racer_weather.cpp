#include "racer_weather.hpp"

#if RACER_WEATHER_SNOW

#include <malloc.h>
#include <math.h>

#include "gfx/racer_gfx.hpp"
#include "gfx/racer_sky.hpp"

namespace Racer {
namespace Weather {
namespace {

constexpr int kFlakes = 96;
constexpr int kVerts = kFlakes * 6;
static_assert(kVerts == 576, "weather draw buffer holds every flake quad");
constexpr float kHalfX = 9.0F;
constexpr float kHalfY = 5.5F;
constexpr float kHalfZ = 9.0F;
constexpr float kFall = 1.55F;
constexpr float kDt = 1.0F / 60.0F;

struct Flake {
  float x, y, z;
  float size;
};

Flake gF[kFlakes];
bool gReady = false;
unsigned gRng = 0xC0FFEEu;

Tyra::M4x4 gModel;
Tyra::Vec4* gV = nullptr;
Tyra::Color* gC = nullptr;
Tyra::StaPipBag gBag;
Tyra::StaPipInfoBag gInfo;
Tyra::StaPipColorBag gColor;
int gN = 0;

inline float frand() {
  gRng = gRng * 1664525u + 1013904223u;
  return static_cast<float>(gRng >> 8) * (1.0F / 16777216.0F);
}

void spawn(Flake& f, const Tyra::Vec4& eye, bool anywhere) {
  f.x = eye.x + (frand() * 2.0F - 1.0F) * kHalfX;
  f.z = eye.z + (frand() * 2.0F - 1.0F) * kHalfZ;
  f.y = anywhere ? eye.y + (frand() * 2.0F - 1.0F) * kHalfY : eye.y + kHalfY * (0.55F + 0.45F * frand());
  f.size = 0.020F + frand() * 0.022F;
}

void wrap(Flake& f, const Tyra::Vec4& eye) {
  if (f.x < eye.x - kHalfX) f.x += kHalfX * 2.0F;
  if (f.x > eye.x + kHalfX) f.x -= kHalfX * 2.0F;
  if (f.z < eye.z - kHalfZ) f.z += kHalfZ * 2.0F;
  if (f.z > eye.z + kHalfZ) f.z -= kHalfZ * 2.0F;
  if (f.y < eye.y - kHalfY) {
    spawn(f, eye, false);
  } else if (f.y > eye.y + kHalfY) {
    f.y -= kHalfY * 2.0F;
  }
}

inline void put(const Tyra::Vec4& p, const Tyra::Color& c) {
  if (gN >= kVerts) return;
  gV[gN] = p;
  gC[gN] = c;
  gN++;
}

}  // namespace

void init() {
  if (gReady) return;
  gModel = Tyra::M4x4::Identity;
  gV = static_cast<Tyra::Vec4*>(memalign(128, sizeof(Tyra::Vec4) * kVerts));
  gC = static_cast<Tyra::Color*>(memalign(128, sizeof(Tyra::Color) * kVerts));
  gInfo.model = &gModel;
  gInfo.shadingType = Tyra::TyraShadingFlat;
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
  Tyra::Vec4 origin(0.0F, 0.0F, 0.0F, 1.0F);
  for (int i = 0; i < kFlakes; i++) spawn(gF[i], origin, true);
  gReady = gV && gC;
}

void updateAndDraw(Tyra::StaticPipeline* stapip) {
  if (!stapip) return;
  if (!gReady) init();
  if (!gReady) return;
  Tyra::Vec4 eye, look;
  if (!Sky::cameraState(eye, look)) return;

  float wx, wz;
  Sky::wind(wx, wz);
  float fx = look.x - eye.x, fy = look.y - eye.y, fz = look.z - eye.z;
  float fl = sqrtf(fx * fx + fy * fy + fz * fz);
  if (fl < 1e-4F) return;
  fx /= fl;
  fy /= fl;
  fz /= fl;
  float rx = -fz, rz = fx;
  float rl = sqrtf(rx * rx + rz * rz);
  if (rl < 1e-3F) {
    rx = 1.0F;
    rz = 0.0F;
    rl = 1.0F;
  }
  rx /= rl;
  rz /= rl;
  float ux = -rz * fy, uy = rz * fx - rx * fz, uz = rx * fy;

  gN = 0;
  const Tyra::Color col(236.0F, 242.0F, 252.0F, 72.0F);
  // Fall + wind and the camera-facing streak axis are the same for every
  // flake this frame; only the per-flake size scales them.
  float vx = wx, vy = -kFall, vz = wz;
  float vl = sqrtf(vx * vx + vy * vy + vz * vz);
  vx /= vl;
  vy /= vl;
  vz /= vl;
  float ax = uy * vz - uz * vy;
  float ay = uz * vx - ux * vz;
  float az = ux * vy - uy * vx;
  float sl = sqrtf(ax * ax + ay * ay + az * az);
  if (sl < 1e-4F) {
    ax = rx;
    ay = 0.0F;
    az = rz;
    sl = 1.0F;
  }
  ax /= sl;
  ay /= sl;
  az /= sl;
  for (int i = 0; i < kFlakes; i++) {
    Flake& f = gF[i];
    f.x += wx * kDt;
    f.y -= kFall * kDt;
    f.z += wz * kDt;
    wrap(f, eye);
    float depth = (f.x - eye.x) * fx + (f.y - eye.y) * fy + (f.z - eye.z) * fz;
    if (depth < 1.8F) continue;
    float sx = ax * f.size, sy = ay * f.size, sz = az * f.size;
    float lx = vx * f.size * 1.85F, ly = vy * f.size * 1.85F, lz = vz * f.size * 1.85F;
    Tyra::Vec4 a(f.x - sx - lx, f.y - sy - ly, f.z - sz - lz, 1.0F);
    Tyra::Vec4 b(f.x + sx - lx, f.y + sy - ly, f.z + sz - lz, 1.0F);
    Tyra::Vec4 c(f.x + sx + lx, f.y + sy + ly, f.z + sz + lz, 1.0F);
    Tyra::Vec4 d(f.x - sx + lx, f.y - sy + ly, f.z - sz + lz, 1.0F);
    put(a, col);
    put(b, col);
    put(c, col);
    put(a, col);
    put(c, col);
    put(d, col);
  }
  if (gN <= 0) return;
  Gfx::syncRange(gV, sizeof(Tyra::Vec4) * static_cast<unsigned>(gN));
  Gfx::syncRange(gC, sizeof(Tyra::Color) * static_cast<unsigned>(gN));
  gBag.count = static_cast<u32>(gN);
  stapip->core.render(&gBag);
}

}  // namespace Weather
}  // namespace Racer

#else

namespace Racer {
namespace Weather {
void init() {}
void updateAndDraw(Tyra::StaticPipeline*) {}
}  // namespace Weather
}  // namespace Racer

#endif
