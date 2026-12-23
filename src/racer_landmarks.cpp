// Map landmarks. Edit the tables below to move content when the world grows.
// Spawn / machine / bench yard is kept clear: nothing sits inside
// x [-20, 50], z [-36, 22].
#include "racer_landmarks.hpp"

#include <math.h>

#include "gfx/racer_linemodel.hpp"
#include "racer_buggy_collision.hpp"
#include "racer_solid.hpp"
#include "racer_terrain.hpp"

#ifndef RACER_PROP_BUDGET
// Full pines cost the most EE light work. 32 matches the nearby collider
// cap so a solid prop beside the car is also drawn; raise or lower it with
// -DRACER_PROP_BUDGET.
#define RACER_PROP_BUDGET 32
#endif

namespace Racer {
namespace Landmarks {

using Tyra::Color;
using Tyra::Vec4;
using Solid::V3;

namespace {

// ---- placement tables (world units; 1 m ~= 1.22) ----

struct Ramp {
  float x, z;     // centre of the low lip
  float yaw;      // climb direction, 0 = +z (same as the ute)
  float length;
  float width;
  float rise;     // lip height above the terrain at the low lip
};

struct Bridge {
  float x, z;     // deck centre
  float yaw;      // span direction, 0 = +z
  float length;   // deck length along yaw
  float width;
  float approach; // ramp-on length at each end
};

struct Cabin {
  float x, z;
  float yaw;
  float w, d, h;  // width (right), depth (forward), wall height
};

struct Pole {
  float x, z;
  unsigned char kind;  // 0 trail, 1 start/finish, 2 jump warning
};

// Jump ramps on the south loop, clear of the yard.
const Ramp kRamps[] = {
    {48.0F, -52.0F, 1.15F, 11.0F, 5.2F, 2.4F},
    {68.0F, -78.0F, 2.55F, 12.5F, 5.4F, 2.8F},
    {86.0F, -128.0F, 3.05F, 10.0F, 5.0F, 2.2F},
    // Expanded 4 km world jump ramps (Timber Valley & Summit Overlook).
    {60.0F, -360.0F, -1.52F, 13.0F, 5.8F, 2.9F},
    {-240.0F, -295.0F, -1.05F, 12.0F, 5.6F, 2.6F},
    {372.0F, 432.0F, 2.35F, 13.0F, 5.6F, 3.0F},
};
const int kRampN = static_cast<int>(sizeof(kRamps) / sizeof(kRamps[0]));

// Wooden bridge over the gully at x ~= -100, z ~= -84.
const Bridge kBridges[] = {
    {-100.0F, -86.0F, 0.0F, 28.0F, 5.6F, 7.0F},
    // Timber Valley crossing bridge along the south straightaway.
    {180.0F, -368.0F, 1.57F, 30.0F, 6.2F, 7.5F},
    // Mirror Lake east shore pier / boardwalk bridge.
    {-248.0F, 224.0F, -1.20F, 22.0F, 5.4F, 6.0F},
};
const int kBridgeN = static_cast<int>(sizeof(kBridges) / sizeof(kBridges[0]));

// Small village on the north-west flat.
const Cabin kCabins[] = {
    // North-west Cabin Village
    {-156.0F, 168.0F, 0.20F, 6.4F, 5.2F, 3.4F},
    {-146.0F, 174.0F, -0.35F, 5.6F, 4.8F, 3.1F},
    {-152.0F, 180.0F, 1.10F, 5.0F, 4.4F, 2.9F},
    // Mirror Lake East Shore Warming Lodge
    {-218.0F, 206.0F, -1.10F, 7.2F, 5.6F, 3.6F},
    {-224.0F, 236.0F, -0.45F, 5.4F, 4.6F, 3.0F},
    // Summit Overlook Alpine Chalet
    {374.0F, 452.0F, -2.35F, 7.0F, 5.4F, 3.5F},
    // South Tarn Outpost
    {485.0F, -530.0F, 0.80F, 6.2F, 5.0F, 3.2F},
};
const int kCabinN = static_cast<int>(sizeof(kCabins) / sizeof(kCabins[0]));

// Frozen water is the lead terrain: Mirror Lake and South Tarn. The old
// landmark ice disc at the south pond is gone so the lakes are not doubled.
const float kMirrorLakeX = -360.0F;
const float kMirrorLakeZ = 260.0F;
const float kSouthTarnX = 560.0F;
const float kSouthTarnZ = -560.0F;
// First 24 poles are the spawn loop. The next 28 are the Grand Alpine Loop.
const int kSouthPoleN = 24;
const int kAlpinePoleN = 30;

// Loop: yard south -> ramps -> lake -> bridge -> village -> yard west.
const Pole kPoles[] = {
    {8.0F, -40.0F, 1},    {28.0F, -46.0F, 0},   {48.0F, -52.0F, 2},
    {62.0F, -66.0F, 0},   {68.0F, -78.0F, 2},   {78.0F, -104.0F, 0},
    {86.0F, -128.0F, 2},  {96.0F, -148.0F, 0},  {118.0F, -170.0F, 0},
    {100.0F, -192.0F, 0}, {60.0F, -188.0F, 0},  {10.0F, -176.0F, 0},
    {-40.0F, -150.0F, 0}, {-78.0F, -120.0F, 0}, {-100.0F, -108.0F, 0},
    {-100.0F, -64.0F, 0}, {-118.0F, -20.0F, 0}, {-140.0F, 40.0F, 0},
    {-150.0F, 100.0F, 0}, {-150.0F, 150.0F, 0}, {-128.0F, 188.0F, 0},
    {-80.0F, 120.0F, 0},  {-40.0F, 50.0F, 0},   {-16.0F, 8.0F, 1},
    // Grand Alpine Loop trail markers (4 km world; kept clear of race gate centers).
    {-190.0F, 190.0F, 0}, {-228.0F, 222.0F, 1}, {-300.0F, 160.0F, 0},
    {-360.0F, 125.0F, 0}, {-435.0F, 185.0F, 0}, {-508.0F, 250.0F, 0},
    {-435.0F, 345.0F, 0}, {-360.0F, 429.0F, 0}, {-240.0F, 470.0F, 0},
    {-120.0F, 510.0F, 0}, {20.0F, 502.0F, 0},   {160.0F, 499.0F, 0},
    {265.0F, 466.0F, 0},  {368.0F, 446.0F, 1},  {455.0F, 345.0F, 0},
    {540.0F, 250.0F, 0},  {575.0F, 115.0F, 0},  {609.0F, -20.0F, 0},
    {545.0F, -155.0F, 0}, {488.0F, -285.0F, 0}, {350.0F, -330.0F, 0},
    {220.0F, -379.0F, 0}, {60.0F, -360.0F, 2},  {-100.0F, -355.0F, 0},
    {-240.0F, -295.0F, 2},{-360.0F, -230.0F, 0},{-345.0F, -125.0F, 0},
    {-330.0F, -20.0F, 0}, {-275.0F, 40.0F, 0},  {-220.0F, 95.0F, 0},
    // Spawn Connector Spur markers
    {40.0F, -210.0F, 0},  {110.0F, -310.0F, 0},
};
const int kPoleN = static_cast<int>(sizeof(kPoles) / sizeof(kPoles[0]));

constexpr float kRampCull = 240.0F;
constexpr float kBridgeCull = 280.0F;
constexpr float kCabinCull = 260.0F;
constexpr float kPoleCull = 200.0F;
constexpr float kPoleFar = 120.0F;

inline float terrainY(float x, float z) { return Terrain::heightAt(x, z); }
inline float genY(float x, float z) { return Terrain::generatorCached(x, z); }

struct Axes {
  float yaw, s, c;
  bool ready;
};
Axes gAxes[32];
int gAxesN = 0;

inline void axes(float yaw, float* s, float* c) {
  for (int i = 0; i < gAxesN; i++) {
    if (gAxes[i].ready && gAxes[i].yaw == yaw) {
      *s = gAxes[i].s;
      *c = gAxes[i].c;
      return;
    }
  }
  *s = sinf(yaw);
  *c = cosf(yaw);
  if (gAxesN < 32) {
    gAxes[gAxesN].yaw = yaw;
    gAxes[gAxesN].s = *s;
    gAxes[gAxesN].c = *c;
    gAxes[gAxesN].ready = true;
    gAxesN++;
  }
}

// Local along (+forward) and lateral for a yawed landmark.
inline void toLocal(float x, float z, float ox, float oz, float yaw, float* along,
                    float* lat) {
  float s, c;
  axes(yaw, &s, &c);
  float dx = x - ox;
  float dz = z - oz;
  *along = dx * s + dz * c;
  *lat = dx * c - dz * s;
}

inline V3 worldP(float ox, float oy, float oz, float yaw, float along, float up,
                 float lat) {
  float s, c;
  axes(yaw, &s, &c);
  return V3(ox + lat * c + along * s, oy + up, oz - lat * s + along * c);
}

inline bool nearCam(const Vec4& cam, float x, float z, float r) {
  float dx = cam.x - x;
  float dz = cam.z - z;
  return dx * dx + dz * dz <= r * r;
}

inline bool inFront(const Vec4& cam, const Vec4& look, float x, float z, float r) {
  float lx = look.x - cam.x;
  float lz = look.z - cam.z;
  float dx = x - cam.x;
  float dz = z - cam.z;
  float fl2 = lx * lx + lz * lz;
  if (fl2 < 1.0e-6F) return true;
  float along = dx * lx + dz * lz;
  // Keep anything whose disc still crosses the camera plane.
  if (along >= 0.0F) return true;
  return along * along <= r * r * fl2;
}

float rampBaseY(const Ramp& r) { return genY(r.x, r.z); }

float bridgeDeckY(const Bridge& b) {
  float s, c;
  axes(b.yaw, &s, &c);
  float half = b.length * 0.5F;
  float h0 = genY(b.x - s * half, b.z - c * half);
  float h1 = genY(b.x + s * half, b.z + c * half);
  float deck = h0 > h1 ? h0 : h1;
  return deck + 0.35F;
}

float rampSurface(const Ramp& r, float x, float z) {
  float along, lat;
  toLocal(x, z, r.x, r.z, r.yaw, &along, &lat);
  if (along < 0.0F || along > r.length) return -1.0e9F;
  if (fabsf(lat) > r.width * 0.5F) return -1.0e9F;
  float t = along / r.length;
  return rampBaseY(r) + t * r.rise;
}

float bridgeSurface(const Bridge& b, float x, float z) {
  float along, lat;
  toLocal(x, z, b.x, b.z, b.yaw, &along, &lat);
  float half = b.length * 0.5F;
  float hw = b.width * 0.5F;
  if (fabsf(lat) > hw) return -1.0e9F;
  float deck = bridgeDeckY(b);
  if (along >= -half && along <= half) return deck;
  float extra = 0.0F;
  if (along < -half) extra = -half - along;
  else extra = along - half;
  if (extra > b.approach) return -1.0e9F;
  float endAlong = along < 0.0F ? -half - b.approach : half + b.approach;
  float ex = b.x;
  float ez = b.z;
  float s, c;
  axes(b.yaw, &s, &c);
  ex += s * endAlong;
  ez += c * endAlong;
  float ground = genY(ex, ez);
  float t = extra / b.approach;  // 0 at deck end, 1 at ground end
  return deck + (ground - deck) * t;
}

void emitQuad(const V3& a, const V3& b, const V3& c, const V3& d, const Color& col) {
  Solid::quad(Solid::Body, a, b, c, d, col);
}

void emitBox(float ox, float oy, float oz, float yaw, float halfF, float halfU,
             float halfR, const Color& col) {
  V3 p[8];
  int n = 0;
  for (int iu = 0; iu < 2; iu++) {
    float u = iu ? halfU : -halfU;
    for (int ia = -1; ia <= 1; ia += 2) {
      for (int ir = -1; ir <= 1; ir += 2) {
        p[n++] = worldP(ox, oy, oz, yaw, halfF * static_cast<float>(ia), u,
                        halfR * static_cast<float>(ir));
      }
    }
  }
  // p: u- then u+, each ( -f-r, -f+r, +f-r, +f+r ) wait: ia outer, ir inner
  // n: 0 -u-f-r, 1 -u-f+r, 2 -u+f-r, 3 -u+f+r, 4 +u-f-r, 5 +u-f+r, 6 +u+f-r, 7 +u+f+r
  emitQuad(p[4], p[5], p[7], p[6], col);  // top
  emitQuad(p[0], p[2], p[3], p[1], col);  // bottom
  emitQuad(p[0], p[1], p[5], p[4], col);  // -forward
  emitQuad(p[2], p[6], p[7], p[3], col);  // +forward
  emitQuad(p[0], p[4], p[6], p[2], col);  // -right
  emitQuad(p[1], p[3], p[7], p[5], col);  // +right
}

void drawRamp(const Ramp& r) {
  Color wood(168.0F, 112.0F, 62.0F);
  Color lip(214.0F, 176.0F, 64.0F);
  Color side(132.0F, 86.0F, 48.0F);
  float base = rampBaseY(r);
  float hw = r.width * 0.5F;
  V3 bL = worldP(r.x, base, r.z, r.yaw, 0.0F, 0.04F, -hw);
  V3 bR = worldP(r.x, base, r.z, r.yaw, 0.0F, 0.04F, hw);
  V3 tL = worldP(r.x, base, r.z, r.yaw, r.length, r.rise, -hw);
  V3 tR = worldP(r.x, base, r.z, r.yaw, r.length, r.rise, hw);
  emitQuad(bL, bR, tR, tL, wood);
  // Ground all 4 corners below the local terrain height so ramps never float on slopes.
  float gBL = genY(bL.x, bL.z);
  float gBR = genY(bR.x, bR.z);
  float gTL = genY(tL.x, tL.z);
  float gTR = genY(tR.x, tR.z);
  V3 bL0(bL.x, (gBL < base ? gBL : base) - 0.6F, bL.z);
  V3 bR0(bR.x, (gBR < base ? gBR : base) - 0.6F, bR.z);
  V3 tL0(tL.x, (gTL < base ? gTL : base) - 0.6F, tL.z);
  V3 tR0(tR.x, (gTR < base ? gTR : base) - 0.6F, tR.z);
  emitQuad(tL, tR, tR0, tL0, lip);
  emitQuad(bL, tL, tL0, bL0, side);
  emitQuad(bR, bR0, tR0, tR, side);
  emitQuad(bR, bL, bL0, bR0, side);
}

void drawBridge(const Bridge& b) {
  Color deckC(150.0F, 102.0F, 58.0F);
  Color railC(118.0F, 78.0F, 42.0F);
  Color postC(96.0F, 64.0F, 36.0F);
  float deck = bridgeDeckY(b);
  float half = b.length * 0.5F;
  float hw = b.width * 0.5F;
  V3 aL = worldP(b.x, deck, b.z, b.yaw, -half, 0.0F, -hw);
  V3 aR = worldP(b.x, deck, b.z, b.yaw, -half, 0.0F, hw);
  V3 bL = worldP(b.x, deck, b.z, b.yaw, half, 0.0F, -hw);
  V3 bR = worldP(b.x, deck, b.z, b.yaw, half, 0.0F, hw);
  emitQuad(aL, aR, bR, bL, deckC);
  // Thin deck thickness.
  V3 aL2 = worldP(b.x, deck, b.z, b.yaw, -half, -0.28F, -hw);
  V3 aR2 = worldP(b.x, deck, b.z, b.yaw, -half, -0.28F, hw);
  V3 bL2 = worldP(b.x, deck, b.z, b.yaw, half, -0.28F, -hw);
  V3 bR2 = worldP(b.x, deck, b.z, b.yaw, half, -0.28F, hw);
  emitQuad(aL, bL, bL2, aL2, railC);
  emitQuad(aR, aR2, bR2, bR, railC);
  // Rails and a few posts.
  const float railH = 1.05F;
  float s, c;
  axes(b.yaw, &s, &c);
  float lx = b.x - c * (hw - 0.12F);
  float lz = b.z + s * (hw - 0.12F);
  float rx = b.x + c * (hw - 0.12F);
  float rz = b.z - s * (hw - 0.12F);
  emitBox(lx, deck + railH, lz, b.yaw, half, 0.07F, 0.07F, railC);
  emitBox(rx, deck + railH, rz, b.yaw, half, 0.07F, 0.07F, railC);
  for (int i = 0; i < 5; i++) {
    float t = -half + (b.length * static_cast<float>(i) / 4.0F);
    float px = b.x + s * t;
    float pz = b.z + c * t;
    float gy = genY(px, pz);
    float postH = deck - gy;
    if (postH < 0.4F) postH = 0.4F;
    emitBox(px - c * (hw - 0.18F), gy + postH * 0.5F, pz + s * (hw - 0.18F), b.yaw,
            0.12F, postH * 0.5F, 0.12F, postC);
    emitBox(px + c * (hw - 0.18F), gy + postH * 0.5F, pz - s * (hw - 0.18F), b.yaw,
            0.12F, postH * 0.5F, 0.12F, postC);
  }
  // Approaches.
  for (int e = 0; e < 2; e++) {
    float sign = e == 0 ? -1.0F : 1.0F;
    float a0 = sign * half;
    float a1 = sign * (half + b.approach);
    float x1 = b.x + s * a1;
    float z1 = b.z + c * a1;
    float g1 = genY(x1, z1);
    V3 dL = worldP(b.x, deck, b.z, b.yaw, a0, 0.0F, -hw);
    V3 dR = worldP(b.x, deck, b.z, b.yaw, a0, 0.0F, hw);
    V3 gL = worldP(b.x, g1, b.z, b.yaw, a1, 0.04F, -hw);
    V3 gR = worldP(b.x, g1, b.z, b.yaw, a1, 0.04F, hw);
    if (e == 0) emitQuad(gL, gR, dR, dL, deckC);
    else emitQuad(dL, dR, gR, gL, deckC);
  }
}

void drawCabin(const Cabin& c) {
  Color wall(142.0F, 92.0F, 54.0F);
  Color roof(92.0F, 58.0F, 40.0F);
  Color door(72.0F, 48.0F, 32.0F);
  float gy = genY(c.x, c.z);
  float hf = c.d * 0.5F;
  float hr = c.w * 0.5F;
  // Grounded stone foundation so hillside cabins never float on the downhill side.
  float minY = gy;
  for (int ia = -1; ia <= 1; ia += 2) {
    for (int ir = -1; ir <= 1; ir += 2) {
      V3 cp = worldP(c.x, gy, c.z, c.yaw, hf * static_cast<float>(ia), 0.0F,
                     hr * static_cast<float>(ir));
      float cy = genY(cp.x, cp.z);
      if (cy < minY) minY = cy;
    }
  }
  float foundBot = minY - 0.6F;
  float foundH = (gy + 0.05F) - foundBot;
  if (foundH > 0.05F) {
    Color foundC(88.0F, 84.0F, 82.0F);
    emitBox(c.x, foundBot + foundH * 0.5F, c.z, c.yaw, hf, foundH * 0.5F, hr, foundC);
  }
  emitBox(c.x, gy + c.h * 0.5F, c.z, c.yaw, hf, c.h * 0.5F, hr, wall);
  // Door on the +forward face.
  float ds, dc;
  axes(c.yaw, &ds, &dc);
  emitBox(c.x + ds * hf, gy + 1.05F, c.z + dc * hf, c.yaw, 0.06F, 1.05F, 0.55F, door);
  // Pitched roof: two quads meeting at a ridge.
  float ridge = c.h + 1.35F;
  V3 fl = worldP(c.x, gy, c.z, c.yaw, hf + 0.25F, c.h, -hr - 0.25F);
  V3 fr = worldP(c.x, gy, c.z, c.yaw, hf + 0.25F, c.h, hr + 0.25F);
  V3 bl = worldP(c.x, gy, c.z, c.yaw, -hf - 0.25F, c.h, -hr - 0.25F);
  V3 br = worldP(c.x, gy, c.z, c.yaw, -hf - 0.25F, c.h, hr + 0.25F);
  V3 ridgeF = worldP(c.x, gy, c.z, c.yaw, hf + 0.25F, ridge, 0.0F);
  V3 ridgeB = worldP(c.x, gy, c.z, c.yaw, -hf - 0.25F, ridge, 0.0F);
  emitQuad(fl, ridgeF, ridgeB, bl, roof);
  emitQuad(fr, br, ridgeB, ridgeF, roof);
  emitQuad(fl, fr, ridgeF, ridgeF, roof);
  emitQuad(bl, ridgeB, ridgeB, br, roof);
}

void drawPole(const Pole& p, bool far) {
  Color post(210.0F, 206.0F, 198.0F);
  Color band(196.0F, 48.0F, 42.0F);
  Color start(48.0F, 92.0F, 168.0F);
  Color jump(220.0F, 168.0F, 36.0F);
  float gy = genY(p.x, p.z);
  float h = far ? 2.4F : 3.1F;
  emitBox(p.x, gy + h * 0.5F, p.z, 0.0F, 0.09F, h * 0.5F, 0.09F, post);
  if (far) return;
  Color flag = p.kind == 1 ? start : (p.kind == 2 ? jump : band);
  V3 a(p.x + 0.09F, gy + h - 0.15F, p.z);
  V3 b(p.x + 1.15F, gy + h - 0.35F, p.z);
  V3 c(p.x + 1.15F, gy + h - 0.95F, p.z);
  V3 d(p.x + 0.09F, gy + h - 0.75F, p.z);
  emitQuad(a, b, c, d, flag);
}

constexpr int kPropCap = 32;

struct PropSpot {
  float x, z, gy, scale, dist2;
  unsigned h;
  bool rock;
};

// Nearby pines and boulders around (fx, fz). Draw and collision both call
// this, so the solid set and the drawn set come from one placement query.
// Behind-camera rejection and LOD stay in draw: a prop beside the car must
// still collide when the camera is looking the other way. The result is
// the nearest `cap` props (cap is at most kPropCap), not the first cells
// in scan order, so a far prop cannot crowd out one next to the focus.
struct PropGridCache {
  int cx, cz;
  int n;
  bool valid;
  PropSpot spots[81];
};
PropGridCache gPropCache = {0, 0, 0, false, {}};

int gatherProps(float fx, float fz, PropSpot* out, int cap) {
  constexpr float kCell = 26.0F;
  constexpr float kMaxDist2 = 108.0F * 108.0F;
  constexpr int kCandMax = 81;
  static_assert(kCandMax == 9 * 9, "prop grid is +/- 4 cells");
  static_assert(kPropCap == 32, "draw and collision share the nearest 32 props");
  if (cap > kPropCap) cap = kPropCap;
  if (cap < 0) cap = 0;
  int cx0 = static_cast<int>(floorf(fx / kCell));
  int cz0 = static_cast<int>(floorf(fz / kCell));
  if (!gPropCache.valid || gPropCache.cx != cx0 || gPropCache.cz != cz0) {
    gPropCache.cx = cx0;
    gPropCache.cz = cz0;
    gPropCache.n = 0;
    for (int dz = -4; dz <= 4; dz++) {
      for (int dx = -4; dx <= 4; dx++) {
        int gx = cx0 + dx, gz = cz0 + dz;
        unsigned h = static_cast<unsigned>(gx) * 73856093u ^
                     static_cast<unsigned>(gz) * 19349663u;
        h ^= h >> 13;
        h *= 0x5bd1e995u;
        h ^= h >> 15;
        // ~55% of cells hold a pine or boulder for natural alpine spacing.
        if ((h & 15u) < 7u) continue;
        float jx = (static_cast<float>((h >> 4) & 255u) / 255.0F - 0.5F) * 18.0F;
        float jz = (static_cast<float>((h >> 12) & 255u) / 255.0F - 0.5F) * 18.0F;
        float px = (static_cast<float>(gx) + 0.5F) * kCell + jx;
        float pz = (static_cast<float>(gz) + 0.5F) * kCell + jz;
        if (px * px + pz * pz < 95.0F * 95.0F) continue;
        float dvx = px + 152.0F, dvz = pz - 174.0F;
        if (dvx * dvx + dvz * dvz < 24.0F * 24.0F) continue;
        if (Terrain::trailBlend(px, pz) > 0.02F) continue;
        if (Terrain::lakeBlend(px, pz) > 0.02F) continue;
        float gy = genY(px, pz);
        float slope = fabsf(genY(px + 2.0F, pz) - gy) + fabsf(genY(px, pz + 2.0F) - gy);
        if (slope > 2.4F) continue;
        if (gPropCache.n >= kCandMax) continue;
        PropSpot& c = gPropCache.spots[gPropCache.n++];
        c.x = px;
        c.z = pz;
        c.gy = gy;
        c.scale = 0.80F + (static_cast<float>((h >> 20) & 63u) / 63.0F) * 0.65F;
        c.dist2 = 0.0F;
        c.h = h;
        c.rock = ((h >> 26) & 3u) == 0u || gy > 46.0F;
      }
    }
    gPropCache.valid = true;
  }
  PropSpot cand[kCandMax];
  int candN = 0;
  for (int i = 0; i < gPropCache.n; i++) {
    const PropSpot& s = gPropCache.spots[i];
    float dcx = s.x - fx, dcz = s.z - fz;
    float dist2 = dcx * dcx + dcz * dcz;
    if (dist2 > kMaxDist2) continue;
    cand[candN] = s;
    cand[candN].dist2 = dist2;
    candN++;
  }
  int n = 0;
  while (n < cap && candN > 0) {
    int best = 0;
    for (int i = 1; i < candN; i++) {
      if (cand[i].dist2 < cand[best].dist2) best = i;
    }
    if (out != nullptr) out[n] = cand[best];
    cand[best] = cand[--candN];
    n++;
  }
  return n;
}

}  // namespace

int gDrawnProps = 0;

float rideYOver(float x, float z, float baseH) {
  float h = baseH;
  for (int i = 0; i < kRampN; i++) {
    const Ramp& r = kRamps[i];
    if (fabsf(x - r.x) > 18.0F || fabsf(z - r.z) > 18.0F) continue;
    float s = rampSurface(r, x, z);
    if (s > h) h = s;
  }
  for (int i = 0; i < kBridgeN; i++) {
    const Bridge& b = kBridges[i];
    if (fabsf(x - b.x) > 26.0F || fabsf(z - b.z) > 26.0F) continue;
    float s = bridgeSurface(b, x, z);
    if (s > h) h = s;
  }
  return h;
}

float rideY(float x, float z) {
  return rideYOver(x, z, terrainY(x, z));
}

void block(float* x, float* z, float r) {
  for (int i = 0; i < kCabinN; i++) {
    const Cabin& c = kCabins[i];
    float along, lat;
    toLocal(*x, *z, c.x, c.z, c.yaw, &along, &lat);
    float hf = c.d * 0.5F + r;
    float hr = c.w * 0.5F + r;
    if (fabsf(along) >= hf || fabsf(lat) >= hr) continue;
    float penF = hf - fabsf(along);
    float penR = hr - fabsf(lat);
    float s, cs;
    axes(c.yaw, &s, &cs);
    if (penF < penR) {
      float dir = along >= 0.0F ? 1.0F : -1.0F;
      *x += s * dir * penF;
      *z += cs * dir * penF;
    } else {
      float dir = lat >= 0.0F ? 1.0F : -1.0F;
      *x += cs * dir * penR;
      *z -= s * dir * penR;
    }
  }
}

void addSolids(float focusX, float focusZ) {
  for (int i = 0; i < kCabinN; i++) {
    const Cabin& c = kCabins[i];
    float gy = genY(c.x, c.z);
    BuggyHit::addBox(c.x, gy + c.h * 0.5F, c.z, c.yaw, c.w * 0.5F, c.h * 0.5F,
                     c.d * 0.5F, BuggyHit::TagBuilding, 0.10F);
  }
  for (int i = 0; i < kPoleN; i++) {
    const Pole& p = kPoles[i];
    float gy = genY(p.x, p.z);
    BuggyHit::addCapsule(p.x, gy + 1.55F, p.z, 0.14F, 1.55F, BuggyHit::TagWorld,
                         0.18F);
  }
  for (int i = 0; i < kBridgeN; i++) {
    const Bridge& b = kBridges[i];
    float deck = bridgeDeckY(b);
    float half = b.length * 0.5F;
    float hw = b.width * 0.5F;
    float s, c;
    axes(b.yaw, &s, &c);
    float lx = b.x - c * (hw - 0.12F);
    float lz = b.z + s * (hw - 0.12F);
    float rx = b.x + c * (hw - 0.12F);
    float rz = b.z - s * (hw - 0.12F);
    // Side rails only: the deck and approaches stay drivable.
    BuggyHit::addBox(lx, deck + 0.55F, lz, b.yaw, 0.16F, 0.55F, half,
                     BuggyHit::TagWorld, 0.12F);
    BuggyHit::addBox(rx, deck + 0.55F, rz, b.yaw, 0.16F, 0.55F, half,
                     BuggyHit::TagWorld, 0.12F);
  }
  // Summit beacon base.
  {
    float by = genY(360.0F, 440.0F);
    BuggyHit::addBox(360.0F, by + 5.5F, 440.0F, 0.0F, 1.4F, 5.5F, 1.4F,
                     BuggyHit::TagWorld, 0.10F);
  }
  PropSpot props[kPropCap];
  int pn = gatherProps(focusX, focusZ, props, kPropCap);
  for (int i = 0; i < pn; i++) {
    const PropSpot& p = props[i];
    if (p.rock) {
      float r = 1.15F * p.scale;
      BuggyHit::addSphere(p.x, p.gy + r * 0.55F, p.z, r, BuggyHit::TagRock, 0.08F);
    } else {
      float halfH = 0.80F * p.scale;
      BuggyHit::addCapsule(p.x, p.gy + halfH, p.z, 0.32F * p.scale, halfH,
                           BuggyHit::TagTree, 0.06F);
    }
  }
}

int fillMarks(Mark* out, int cap) {
  int n = 0;
  auto put = [&](float x, float z, unsigned char kind) {
    if (n >= cap || out == nullptr) return;
    out[n].x = x;
    out[n].z = z;
    out[n].kind = kind;
    n++;
  };
  for (int i = 0; i < kCabinN; i++) put(kCabins[i].x, kCabins[i].z, MarkCabin);
  for (int i = 0; i < kBridgeN; i++) put(kBridges[i].x, kBridges[i].z, MarkBridge);
  put(kMirrorLakeX, kMirrorLakeZ, MarkLake);
  put(kSouthTarnX, kSouthTarnZ, MarkLake);
  for (int i = 0; i < kRampN; i++) put(kRamps[i].x, kRamps[i].z, MarkRamp);
  for (int i = 0; i < kPoleN; i++) put(kPoles[i].x, kPoles[i].z, MarkPole);
  return n;
}

int fillTrail(float* x, float* z, int cap) {
  int n = 0;
  int start = kSouthPoleN;
  int end = kSouthPoleN + kAlpinePoleN;
  if (end > kPoleN) end = kPoleN;
  for (int i = start; i < end && n < cap; i++) {
    if (x != nullptr) x[n] = kPoles[i].x;
    if (z != nullptr) z[n] = kPoles[i].z;
    n++;
  }
  return n;
}

void draw(const Vec4& cam, const Vec4& look) {
  for (int i = 0; i < kRampN; i++) {
    if (nearCam(cam, kRamps[i].x, kRamps[i].z, kRampCull) &&
        inFront(cam, look, kRamps[i].x, kRamps[i].z, kRamps[i].length))
      drawRamp(kRamps[i]);
  }
  for (int i = 0; i < kBridgeN; i++) {
    if (nearCam(cam, kBridges[i].x, kBridges[i].z, kBridgeCull) &&
        inFront(cam, look, kBridges[i].x, kBridges[i].z, kBridges[i].length))
      drawBridge(kBridges[i]);
  }
  for (int i = 0; i < kCabinN; i++) {
    if (nearCam(cam, kCabins[i].x, kCabins[i].z, kCabinCull) &&
        inFront(cam, look, kCabins[i].x, kCabins[i].z, kCabins[i].w + kCabins[i].d))
      drawCabin(kCabins[i]);
  }
  for (int i = 0; i < kPoleN; i++) {
    if (!nearCam(cam, kPoles[i].x, kPoles[i].z, kPoleCull)) continue;
    if (!inFront(cam, look, kPoles[i].x, kPoles[i].z, 2.0F)) continue;
    bool far = !nearCam(cam, kPoles[i].x, kPoles[i].z, kPoleFar);
    drawPole(kPoles[i], far);
  }

  // Summit Overlook Beacon Tower at (360, 440) u (visible landmark from afar).
  if (nearCam(cam, 360.0F, 440.0F, 260.0F) && inFront(cam, look, 360.0F, 440.0F, 12.0F)) {
    float bx = 360.0F, bz = 440.0F;
    float by = genY(bx, bz);
    Color baseC(112.0F, 114.0F, 126.0F);
    Color redC(206.0F, 52.0F, 46.0F);
    Color whiteC(238.0F, 236.0F, 244.0F);
    Color glowC(255.0F, 214.0F, 88.0F);
    float bMin = by;
    for (int ix = -1; ix <= 1; ix += 2) {
      for (int iz = -1; iz <= 1; iz += 2) {
        float cy = genY(bx + 1.4F * static_cast<float>(ix), bz + 1.4F * static_cast<float>(iz));
        if (cy < bMin) bMin = cy;
      }
    }
    float bBot = bMin - 0.6F;
    float bTop = by + 1.8F;
    emitBox(bx, 0.5F * (bBot + bTop), bz, 0.0F, 1.4F, 0.5F * (bTop - bBot), 1.4F, baseC);
    emitBox(bx, by + 3.4F, bz, 0.0F, 0.65F, 1.6F, 0.65F, redC);
    emitBox(bx, by + 6.4F, bz, 0.0F, 0.52F, 1.4F, 0.52F, whiteC);
    emitBox(bx, by + 9.0F, bz, 0.0F, 0.42F, 1.2F, 0.42F, redC);
    emitBox(bx, by + 10.9F, bz, 0.0F, 0.68F, 0.68F, 0.68F, glowC);
  }

  // Same nearby query the collision hash uses. LOD and behind-camera
  // rejection apply only here. Switches are dithered and sit in fog.
  PropSpot props[kPropCap];
  int pn = gatherProps(cam.x, cam.z, props, kPropCap);
  gDrawnProps = pn;
  Color trunkC(98.0F, 66.0F, 44.0F);
  Color pineDark(42.0F, 84.0F, 58.0F);
  Color pineSnow(206.0F, 216.0F, 228.0F);
  Color rockC(122.0F, 124.0F, 136.0F);
  int drawn = 0;
  for (int i = 0; i < pn && drawn < RACER_PROP_BUDGET; i++) {
    const PropSpot& p = props[i];
    if (!inFront(cam, look, p.x, p.z, 6.0F)) continue;
    float dith = static_cast<float>((p.h >> 8) & 7u) * 0.7F;
    float dist = p.dist2;
    float full2 = (40.0F + dith) * (40.0F + dith);
    float cone2 = (68.0F + dith) * (68.0F + dith);
    float cross2 = (96.0F + dith) * (96.0F + dith);
    float px = p.x, pz = p.z, gy = p.gy, scale = p.scale;
    if (p.rock) {
      if (dist > cone2) continue;  // boulder fades out inside the fog band
      float rw = 1.2F * scale, rh = 0.85F * scale;
      if (dist > full2) {
        rw *= 0.82F;
        rh *= 0.82F;
      }
      unsigned yawBits = static_cast<unsigned>((px + 4000.0F) * 3.0F) & 31u;
      emitBox(px, gy + rh * 0.45F, pz, static_cast<float>(yawBits) * 0.2F, rw, rh,
              rw * 0.85F, rockC);
    } else if (dist <= full2) {
      float tw = 0.28F * scale;
      float th = 1.6F * scale;
      V3 t0(px - tw, gy, pz - tw), t1(px + tw, gy, pz - tw);
      V3 t2(px + tw, gy, pz + tw), t3(px - tw, gy, pz + tw);
      V3 u0(px - tw * 0.7F, gy + th, pz - tw * 0.7F), u1(px + tw * 0.7F, gy + th, pz - tw * 0.7F);
      V3 u2(px + tw * 0.7F, gy + th, pz + tw * 0.7F), u3(px - tw * 0.7F, gy + th, pz + tw * 0.7F);
      emitQuad(t0, t1, u1, u0, trunkC);
      emitQuad(t2, t3, u3, u2, trunkC);
      float r1 = 2.1F * scale, y1 = gy + th * 0.85F, tip1 = gy + th + 3.6F * scale;
      V3 a0(px - r1, y1, pz), a1(px, y1, pz - r1), a2(px + r1, y1, pz), a3(px, y1, pz + r1);
      V3 apex1(px, tip1, pz);
      Solid::tri(Solid::Body, a0, a1, apex1, pineDark);
      Solid::tri(Solid::Body, a1, a2, apex1, pineDark);
      Solid::tri(Solid::Body, a2, a3, apex1, pineDark);
      Solid::tri(Solid::Body, a3, a0, apex1, pineDark);
      float r2 = 1.45F * scale, y2 = gy + th + 2.1F * scale, tip2 = gy + th + 5.8F * scale;
      V3 b0(px - r2, y2, pz - r2 * 0.7F), b1(px + r2, y2, pz - r2 * 0.7F);
      V3 b2(px + r2, y2, pz + r2 * 0.7F), b3(px - r2, y2, pz + r2 * 0.7F);
      V3 apex2(px, tip2, pz);
      Solid::tri(Solid::Body, b0, b1, apex2, pineSnow);
      Solid::tri(Solid::Body, b1, b2, apex2, pineSnow);
      Solid::tri(Solid::Body, b2, b3, apex2, pineSnow);
      Solid::tri(Solid::Body, b3, b0, apex2, pineSnow);
    } else if (dist <= cone2) {
      // Mid LOD: one dark cone, same height and footprint as the full pine.
      float r1 = 2.0F * scale;
      float tip = gy + 7.2F * scale;
      V3 a0(px - r1, gy + 0.4F, pz), a1(px, gy + 0.4F, pz - r1), a2(px + r1, gy + 0.4F, pz),
          a3(px, gy + 0.4F, pz + r1);
      V3 apex(px, tip, pz);
      Solid::tri(Solid::Body, a0, a1, apex, pineDark);
      Solid::tri(Solid::Body, a1, a2, apex, pineDark);
      Solid::tri(Solid::Body, a2, a3, apex, pineDark);
      Solid::tri(Solid::Body, a3, a0, apex, pineDark);
    } else if (dist <= cross2) {
      // Far LOD: two crossed segments in the line batch, lost in fog past this.
      float r1 = 1.8F * scale;
      float tip = gy + 6.6F * scale;
      Lines::push(Vec4(px - r1, gy + 0.3F, pz), Vec4(px, tip, pz), pineDark);
      Lines::push(Vec4(px + r1, gy + 0.3F, pz), Vec4(px, tip, pz), pineDark);
      Lines::push(Vec4(px, gy + 0.3F, pz - r1), Vec4(px, tip, pz), pineSnow);
      Lines::push(Vec4(px, gy + 0.3F, pz + r1), Vec4(px, tip, pz), pineSnow);
    } else {
      continue;
    }
    drawn++;
  }
}

int lastDrawnProps() { return gDrawnProps; }

}  // namespace Landmarks
}  // namespace Racer
