#include "racer_sky.hpp"
#include "racer_terrain.hpp"

#include <dma.h>
#include <draw_tests.h>
#include <gif_tags.h>
#include <gs_gp.h>
#include <kernel.h>
#include <math.h>
#include <packet2.h>
#include <packet2_chain.h>

namespace Racer {
namespace Sky {

// Outer LOD reaches ~109 units from the focus. Fog is full by kFogEnd so
// that edge, and the chase-camera offset past it, sit in horizon haze.
const float kFogStart = 46.0F;
const float kFogEnd = 104.0F;

// normalize(-0.45, 0.80, 0.40). Terrain lighting, machine lighting, and the
// sky sun disc all read these three values.
const float kSunX = -0.4494386F;
const float kSunY = 0.7990019F;
const float kSunZ = 0.3995010F;

namespace {

// Palette (0-255).
struct RGB {
  float r, g, b;
};
const RGB kZenith = {58.0F, 104.0F, 190.0F};
const RGB kMid = {118.0F, 162.0F, 222.0F};
const RGB kHaze = {206.0F, 214.0F, 232.0F};   // horizon haze, fog colour
const RGB kBelow = {196.0F, 204.0F, 224.0F};  // below the horizon (gaps, cracks)
const RGB kFarMtn = {150.0F, 166.0F, 204.0F};
const RGB kNearMtn = {112.0F, 126.0F, 168.0F};
const RGB kSnowCap = {232.0F, 238.0F, 248.0F};
const RGB kSun = {255.0F, 244.0F, 214.0F};

constexpr float kScrW = 512.0F, kScrH = 448.0F;
constexpr float kOfsX = 2048.0F - kScrW / 2, kOfsY = 2048.0F - kScrH / 2;
// VU1 scales clip/w by 2048 before adding the 2048 GS offset.
constexpr float kGsScale = 2048.0F;

packet2_t* gPkt = nullptr;
constexpr unsigned kPktQw = 2048;

inline u64 rgba(const RGB& c, float a = 128.0F) {
  int r = static_cast<int>(c.r + 0.5F), g = static_cast<int>(c.g + 0.5F), b = static_cast<int>(c.b + 0.5F);
  return (GS_SET_RGBAQ(r, g, b, static_cast<int>(a), 0)) & 0xFFFFFFFFULL;
}
inline RGB mix(const RGB& a, const RGB& b, float t) {
  if (t < 0.0F) t = 0.0F;
  if (t > 1.0F) t = 1.0F;
  return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t};
}
inline u64 xyz(float sx, float sy) {
  // screen pixels -> GS 12.4
  int x = static_cast<int>((kOfsX + sx) * 16.0F + 0.5F);
  int y = static_cast<int>((kOfsY + sy) * 16.0F + 0.5F);
  if (x < 0) x = 0;
  if (y < 0) y = 0;
  if (x > 65535) x = 65535;
  if (y > 65535) y = 65535;
  return GS_SET_XYZ(x, y, 0);
}

u64* gP = nullptr;
u64* gEnd = nullptr;

inline void put(u64 v) {
  if (gP < gEnd) *gP++ = v;
}

// GIF packed A+D block of n register writes.
void adBegin(int n, bool eop) {
  put(GIF_SET_TAG(n, eop ? 1 : 0, 0, 0, GIF_FLG_PACKED, 1));
  put(GIF_REG_AD);
}
void ad(u64 data, u64 reg) {
  put(data);
  put(reg);
}

// Packed vertex block: nloop vertices, each RGBAQ + XYZ2.
void vertsBegin(int nloop) {
  put(GIF_SET_TAG(nloop, 1, 0, 0, GIF_FLG_PACKED, 2));
  put(GIF_REG_RGBAQ | (static_cast<u64>(GIF_REG_XYZ2) << 4));
}
void vert(u64 c, float x, float y) {
  put(c);
  put(xyz(x, y));
}

void prim(int type, bool gouraud, bool blend) {
  adBegin(1, false);
  ad(GS_SET_PRIM(type, gouraud ? 1 : 0, 0, 0, blend ? 1 : 0, 0, 0, 0, 0), GS_REG_PRIM);
}

// Axis-aligned gradient band (sprite): colour c0 at the top, c1 at bottom.
void band(float y0, float y1, const RGB& c0, const RGB& c1) {
  prim(PRIM_SPRITE, true, false);
  vertsBegin(2);
  vert(rgba(c0), 0.0F, y0);
  vert(rgba(c1), kScrW, y1);
}

// ---- camera projection -------------------------------------------------
struct Proj {
  const float* m;
  bool dir(float dx, float dy, float dz, float& sx, float& sy) const {
    float cx = m[0] * dx + m[4] * dy + m[8] * dz;
    float cy = m[1] * dx + m[5] * dy + m[9] * dz;
    float cw = m[3] * dx + m[7] * dy + m[11] * dz;
    if (cw < 1e-4F) return false;  // behind the camera
    sx = kScrW / 2 + cx / cw * kGsScale;
    sy = kScrH / 2 + cy / cw * kGsScale;
    return true;
  }
};

// Horizon line: screen y = hA + hB * x (valid when the camera is not rolled,
// and the PS2 camera never rolls).
struct Horizon {
  float a, b;
  bool ok;
  float at(float x) const { return a + b * x; }
};

Horizon horizonOf(const Proj& pr, const Tyra::Vec4& eye, const Tyra::Vec4& look) {
  Horizon h = {kScrH * 0.35F, 0.0F, false};
  float fx = look.x - eye.x, fz = look.z - eye.z;
  float fl = sqrtf(fx * fx + fz * fz);
  if (fl < 1e-4F) return h;
  fx /= fl;
  fz /= fl;
  // two horizontal directions, +-35 degrees around the heading
  float px[2], py[2];
  for (int k = 0; k < 2; k++) {
    float ang = k == 0 ? -0.6F : 0.6F;
    float dx = fx * cosf(ang) - fz * sinf(ang);
    float dz = fx * sinf(ang) + fz * cosf(ang);
    if (!pr.dir(dx, 0.0F, dz, px[k], py[k])) return h;
  }
  if (fabsf(px[1] - px[0]) < 1.0F) return h;
  h.b = (py[1] - py[0]) / (px[1] - px[0]);
  h.a = py[0] - h.b * px[0];
  h.ok = true;
  return h;
}

// Pixels per radian vertically near the horizon centre (for mountain height).
float pxPerRad(const Proj& pr, const Tyra::Vec4& eye, const Tyra::Vec4& look) {
  float fx = look.x - eye.x, fz = look.z - eye.z;
  float fl = sqrtf(fx * fx + fz * fz);
  if (fl < 1e-4F) return 400.0F;
  fx /= fl;
  fz /= fl;
  float x0, y0, x1, y1;
  if (!pr.dir(fx, 0.0F, fz, x0, y0) || !pr.dir(fx, 0.1F, fz, x1, y1)) return 400.0F;
  float d = fabsf(y1 - y0) / 0.1F;
  return d < 50.0F ? 400.0F : d;
}

// ridge profile in [0,1] as a function of world azimuth
float ridge(float az, float seed) {
  float v = 0.50F + 0.22F * sinf(az * 3.0F + seed) + 0.14F * sinf(az * 7.0F + seed * 2.3F) +
            0.08F * sinf(az * 13.0F + seed * 0.7F) + 0.05F * sinf(az * 29.0F + seed * 1.9F);
  // sharper peaks
  v = v * v * 1.25F;
  if (v > 1.0F) v = 1.0F;
  if (v < 0.05F) v = 0.05F;
  return v;
}

// One mountain range: columns across the screen, each a quad from the ridge
// top down to below the horizon, fading to haze at the base.
void mountains(const Proj& pr, const Tyra::Vec4& eye, const Tyra::Vec4& look, const Horizon& hz, float ppr,
               float seed, float heightRad, const RGB& body, float hazeMix, bool caps) {
  float fx = look.x - eye.x, fz = look.z - eye.z;
  const int kCols = 48;
  const float step = kScrW / kCols;
  RGB top = mix(body, kHaze, hazeMix);
  RGB base = mix(body, kHaze, hazeMix + 0.55F);
  float xs[kCols + 1], ys[kCols + 1], hb[kCols + 1];
  bool ok[kCols + 1];
  for (int i = 0; i <= kCols; i++) {
    float x = i * step;
    xs[i] = x;
    // world direction for this screen column: invert by scanning azimuth.
    // Simpler: use the azimuth of the horizontal ray whose projection is x.
    ok[i] = false;
  }
  // Find azimuth for each column by projecting azimuth samples and
  // interpolating: sample azimuth densely around the heading.
  float heading = atan2f(fx, fz);
  const int kS = 96;
  float saz[kS + 1], ssx[kS + 1];
  int n = 0;
  for (int i = 0; i <= kS; i++) {
    float az = heading - 1.3F + 2.6F * i / kS;
    float sx, sy;
    if (!pr.dir(sinf(az), 0.0F, cosf(az), sx, sy)) continue;
    saz[n] = az;
    ssx[n] = sx;
    n++;
  }
  if (n < 2) return;
  for (int i = 0; i <= kCols; i++) {
    float x = xs[i];
    // find segment containing x (ssx increases with azimuth if camera faces +)
    bool found = false;
    for (int j = 0; j + 1 < n; j++) {
      float a = ssx[j], b = ssx[j + 1];
      if ((x >= a && x <= b) || (x <= a && x >= b)) {
        float t = fabsf(b - a) < 1e-3F ? 0.0F : (x - a) / (b - a);
        float az = saz[j] + (saz[j + 1] - saz[j]) * t;
        float r = ridge(az, seed);
        hb[i] = hz.at(x);
        ys[i] = hb[i] - r * heightRad * ppr;
        ok[i] = true;
        found = true;
        break;
      }
    }
    (void)found;
  }
  prim(PRIM_TRIANGLE_STRIP, true, false);
  // count valid runs; draw each run as its own strip
  int i = 0;
  while (i <= kCols) {
    if (!ok[i]) {
      i++;
      continue;
    }
    int j = i;
    while (j + 1 <= kCols && ok[j + 1]) j++;
    if (j > i) {
      vertsBegin((j - i + 1) * 2);
      for (int k = i; k <= j; k++) {
        RGB tc = top;
        if (caps) {
          // snow on the higher peaks
          float rel = (hb[k] - ys[k]) / (heightRad * ppr);
          if (rel > 0.62F) tc = mix(top, kSnowCap, (rel - 0.62F) * 2.2F * (1.0F - hazeMix));
        }
        vert(rgba(tc), xs[k], ys[k]);
        vert(rgba(base), xs[k], hb[k] + 40.0F);
      }
    }
    i = j + 1;
  }
}

// Soft cloud: a fan ellipse, bright centre fading to transparent edge.
void cloud(float cx, float cy, float rx, float ry, float alpha) {
  const int kN = 14;
  prim(PRIM_TRIANGLE_FAN, true, true);
  vertsBegin(kN + 2);
  RGB w = {255.0F, 255.0F, 255.0F};
  vert(rgba(w, alpha), cx, cy);
  for (int i = 0; i <= kN; i++) {
    float a = 6.2831853F * i / kN;
    float k = 1.0F + 0.12F * sinf(a * 3.0F + cx);
    vert(rgba(w, 0.0F), cx + cosf(a) * rx * k, cy + sinf(a) * ry * k);
  }
}

void sunGlow(float sx, float sy) {
  const int kN = 20;
  RGB core = kSun;
  for (int ring = 0; ring < 2; ring++) {
    float rad = ring == 0 ? 150.0F : 46.0F;
    float a = ring == 0 ? 34.0F : 70.0F;
    prim(PRIM_TRIANGLE_FAN, true, true);
    vertsBegin(kN + 2);
    vert(rgba(core, a), sx, sy);
    for (int i = 0; i <= kN; i++) {
      float t = 6.2831853F * i / kN;
      vert(rgba(core, ring == 0 ? 0.0F : 40.0F), sx + cosf(t) * rad, sy + sinf(t) * rad * 1.0F);
    }
  }
  // sun disc
  prim(PRIM_TRIANGLE_FAN, false, true);
  vertsBegin(kN + 2);
  vert(rgba(core, 120.0F), sx, sy);
  for (int i = 0; i <= kN; i++) {
    float t = 6.2831853F * i / kN;
    vert(rgba(core, 110.0F), sx + cosf(t) * 16.0F, sy + sinf(t) * 16.0F);
  }
}

}  // namespace

void hazeColor(float& r, float& g, float& b) {
  r = kHaze.r;
  g = kHaze.g;
  b = kHaze.b;
}

float fogAmount(float dist) {
  float t = (dist - kFogStart) / (kFogEnd - kFogStart);
  if (t <= 0.0F) return 0.0F;
  if (t >= 1.0F) return 1.0F;
  t = t * t * (3.0F - 2.0F * t);
  // Second smoothstep packs the last of the fade onto the draw-distance
  // ring so the outer LOD edge is already haze.
  return t * t * (3.0F - 2.0F * t);
}

namespace {
Tyra::Vec4 gEye;
Tyra::Vec4 gLook;
bool gEyeSet = false;
unsigned gZMethod = 2;  // ZTEST_METHOD_GREATER_EQUAL
float gSkyTime = 0.0F;
}  // namespace

void fogTerrain(Tyra::Color& c, float x, float y, float z) {
  if (!gEyeSet) return;
  float dx = x - gEye.x, dy = y - gEye.y, dz = z - gEye.z;
  float d2 = dx * dx + dy * dy + dz * dz;
  if (d2 <= kFogStart * kFogStart) return;
  if (d2 >= kFogEnd * kFogEnd) {
    c.r = kHaze.r;
    c.g = kHaze.g;
    c.b = kHaze.b;
    return;
  }
  float f = fogAmount(sqrtf(d2));
  if (f <= 0.0F) return;
  c.r += (kHaze.r - c.r) * f;
  c.g += (kHaze.g - c.g) * f;
  c.b += (kHaze.b - c.b) * f;
}

namespace {

bool meshHitsLake(float minX, float maxX, float minZ, float maxZ) {
  // Mirror Lake ~ (-360, 260) and South Tarn ~ (560, -560), with shore pad.
  const bool mirror = !(maxX < -520.0F || minX > -200.0F || maxZ < 130.0F || minZ > 400.0F);
  const bool tarn = !(maxX < 470.0F || minX > 650.0F || maxZ < -650.0F || minZ > -470.0F);
  return mirror || tarn;
}

// View sheen and sun glint. No sqrt: graze and spec use squared lengths.
inline void iceShade(Tyra::Color& c, float x, float y, float z) {
  float cover = Terrain::lakeBlend(x, z);
  if (cover < 0.08F) return;
  float dx = gEye.x - x, dy = gEye.y - y, dz = gEye.z - z;
  float d2 = dx * dx + dy * dy + dz * dz;
  if (d2 < 1.0e-4F) return;
  float invD2 = 1.0F / d2;
  float graze = (dx * dx + dz * dz) * invD2;
  float fres = graze * graze;
  float t = cover * (0.08F + 0.34F * fres);
  c.r += (kHaze.r - c.r) * t;
  c.g += (kHaze.g + 6.0F - c.g) * t;
  c.b += (kHaze.b + 10.0F - c.b) * t;
  // Flat-ice reflection of the view ray, compared with the lighting sun.
  float rx = -dx, ry = dy, rz = -dz;
  float dot = rx * kSunX + ry * kSunY + rz * kSunZ;
  if (dot <= 0.0F) return;
  float spec = (dot * dot) * invD2;
  if (spec < 0.86F) return;
  float g = (spec - 0.86F) * (1.0F / 0.14F);
  g = g * g * cover;
  c.r += (255.0F - c.r) * g;
  c.g += (248.0F - c.g) * g;
  c.b += (230.0F - c.b) * g;
}

inline void fogVertFast(Tyra::Color& c, float x, float y, float z,
                        float start2, float end2, float invSpan) {
  float dx = x - gEye.x, dy = y - gEye.y, dz = z - gEye.z;
  float d2 = dx * dx + dy * dy + dz * dz;
  if (d2 <= start2) return;
  if (d2 >= end2) {
    c.r = kHaze.r;
    c.g = kHaze.g;
    c.b = kHaze.b;
    return;
  }
  float t = (sqrtf(d2) - kFogStart) * invSpan;
  float f = t * t * (3.0F - 2.0F * t);
  if (f <= 0.0F) return;
  c.r += (kHaze.r - c.r) * f;
  c.g += (kHaze.g - c.g) * f;
  c.b += (kHaze.b - c.b) * f;
}

}  // namespace

bool fogMeshBoxIsIdentity(float minX, float maxX, float minY, float maxY, float minZ, float maxZ) {
  if (!gEyeSet) return true;
  if (meshHitsLake(minX, maxX, minZ, maxZ)) return false;
  float fx = (gEye.x - minX > maxX - gEye.x) ? gEye.x - minX : maxX - gEye.x;
  float fy = (gEye.y - minY > maxY - gEye.y) ? gEye.y - minY : maxY - gEye.y;
  float fz = (gEye.z - minZ > maxZ - gEye.z) ? gEye.z - minZ : maxZ - gEye.z;
  return (fx * fx + fy * fy + fz * fz) <= kFogStart * kFogStart;
}

void fogTerrainMeshBox(Tyra::Color* out, const Tyra::Color* src, const Tyra::Vec4* verts,
                       unsigned n, float minX, float maxX, float minY, float maxY,
                       float minZ, float maxZ, bool quads6, bool* outIdentity,
                       bool* outHitsLake) {
  if (outIdentity) *outIdentity = false;
  if (outHitsLake) *outHitsLake = false;
  if (!out || !src || n == 0) return;
  if (!gEyeSet || !verts) {
    for (unsigned k = 0; k < n; k++) out[k] = src[k];
    if (outIdentity) *outIdentity = true;
    return;
  }
  const bool ice = meshHitsLake(minX, maxX, minZ, maxZ);
  if (outHitsLake) *outHitsLake = ice;
  float cx = gEye.x < minX ? minX : (gEye.x > maxX ? maxX : gEye.x);
  float cy = gEye.y < minY ? minY : (gEye.y > maxY ? maxY : gEye.y);
  float cz = gEye.z < minZ ? minZ : (gEye.z > maxZ ? maxZ : gEye.z);
  float ndx = gEye.x - cx, ndy = gEye.y - cy, ndz = gEye.z - cz;
  float near2 = ndx * ndx + ndy * ndy + ndz * ndz;
  float fx = (gEye.x - minX > maxX - gEye.x) ? gEye.x - minX : maxX - gEye.x;
  float fy = (gEye.y - minY > maxY - gEye.y) ? gEye.y - minY : maxY - gEye.y;
  float fz = (gEye.z - minZ > maxZ - gEye.z) ? gEye.z - minZ : maxZ - gEye.z;
  float far2 = fx * fx + fy * fy + fz * fz;
  const float start2 = kFogStart * kFogStart;
  const float end2 = kFogEnd * kFogEnd;
  if (far2 <= start2) {
    if (!ice) {
      for (unsigned k = 0; k < n; k++) out[k] = src[k];
      if (outIdentity) *outIdentity = true;
      return;
    }
    if (quads6) {
      for (unsigned q = 0; q + 6 <= n; q += 6) {
        out[q] = src[q]; iceShade(out[q], verts[q].x, verts[q].y, verts[q].z);
        out[q + 1] = src[q + 1]; iceShade(out[q + 1], verts[q + 1].x, verts[q + 1].y, verts[q + 1].z);
        out[q + 2] = src[q + 2]; iceShade(out[q + 2], verts[q + 2].x, verts[q + 2].y, verts[q + 2].z);
        out[q + 3] = out[q];
        out[q + 4] = out[q + 2];
        out[q + 5] = src[q + 5]; iceShade(out[q + 5], verts[q + 5].x, verts[q + 5].y, verts[q + 5].z);
      }
    } else {
      for (unsigned k = 0; k < n; k++) {
        out[k] = src[k];
        iceShade(out[k], verts[k].x, verts[k].y, verts[k].z);
      }
    }
    return;
  }
  if (near2 >= end2) {
    for (unsigned k = 0; k < n; k++) {
      out[k] = src[k];
      out[k].r = kHaze.r;
      out[k].g = kHaze.g;
      out[k].b = kHaze.b;
    }
    return;
  }
  const float invSpan = 1.0F / (kFogEnd - kFogStart);
  if (quads6) {
    if (ice) {
      for (unsigned q = 0; q + 6 <= n; q += 6) {
        out[q] = src[q];
        iceShade(out[q], verts[q].x, verts[q].y, verts[q].z);
        fogVertFast(out[q], verts[q].x, verts[q].y, verts[q].z, start2, end2, invSpan);
        out[q + 1] = src[q + 1];
        iceShade(out[q + 1], verts[q + 1].x, verts[q + 1].y, verts[q + 1].z);
        fogVertFast(out[q + 1], verts[q + 1].x, verts[q + 1].y, verts[q + 1].z, start2, end2, invSpan);
        out[q + 2] = src[q + 2];
        iceShade(out[q + 2], verts[q + 2].x, verts[q + 2].y, verts[q + 2].z);
        fogVertFast(out[q + 2], verts[q + 2].x, verts[q + 2].y, verts[q + 2].z, start2, end2, invSpan);
        out[q + 3] = out[q];
        out[q + 4] = out[q + 2];
        out[q + 5] = src[q + 5];
        iceShade(out[q + 5], verts[q + 5].x, verts[q + 5].y, verts[q + 5].z);
        fogVertFast(out[q + 5], verts[q + 5].x, verts[q + 5].y, verts[q + 5].z, start2, end2, invSpan);
      }
    } else {
      for (unsigned q = 0; q + 6 <= n; q += 6) {
        out[q] = src[q];
        fogVertFast(out[q], verts[q].x, verts[q].y, verts[q].z, start2, end2, invSpan);
        out[q + 1] = src[q + 1];
        fogVertFast(out[q + 1], verts[q + 1].x, verts[q + 1].y, verts[q + 1].z, start2, end2, invSpan);
        out[q + 2] = src[q + 2];
        fogVertFast(out[q + 2], verts[q + 2].x, verts[q + 2].y, verts[q + 2].z, start2, end2, invSpan);
        out[q + 3] = out[q];
        out[q + 4] = out[q + 2];
        out[q + 5] = src[q + 5];
        fogVertFast(out[q + 5], verts[q + 5].x, verts[q + 5].y, verts[q + 5].z, start2, end2, invSpan);
      }
    }
  } else {
    for (unsigned k = 0; k < n; k++) {
      out[k] = src[k];
      if (ice) iceShade(out[k], verts[k].x, verts[k].y, verts[k].z);
      fogVertFast(out[k], verts[k].x, verts[k].y, verts[k].z, start2, end2, invSpan);
    }
  }
}

void fogTerrainMesh(Tyra::Color* out, const Tyra::Color* src, const Tyra::Vec4* verts,
                    unsigned n) {
  if (!out || !src || n == 0) return;
  if (!verts) {
    for (unsigned k = 0; k < n; k++) out[k] = src[k];
    return;
  }
  float minX = verts[0].x, maxX = verts[0].x;
  float minY = verts[0].y, maxY = verts[0].y;
  float minZ = verts[0].z, maxZ = verts[0].z;
  for (unsigned k = 1; k < n; k++) {
    float x = verts[k].x, y = verts[k].y, z = verts[k].z;
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
    if (z < minZ) minZ = z;
    if (z > maxZ) maxZ = z;
  }
  fogTerrainMeshBox(out, src, verts, n, minX, maxX, minY, maxY, minZ, maxZ);
}

void drawSky(Tyra::RendererCore* renderer, const Tyra::Vec4& eye, const Tyra::Vec4& look) {
  gEye = eye;
  gLook = look;
  gEyeSet = true;
  gSkyTime += 1.0F / 60.0F;
  if (!renderer) return;
  gZMethod = renderer->gs.zBuffer.method;
#ifndef RACER_SKY_PATH3
  return;  // PATH3 sky disabled: the sky is drawn through StaPip (Solid::drawAll)
#endif
  if (!gPkt) gPkt = packet2_create(kPktQw, P2_TYPE_NORMAL, P2_MODE_CHAIN, false);  // GIF PATH3: no TTE
  if (!gPkt) return;

  const Tyra::M4x4& vp = renderer->renderer3D.getViewProj();
  Proj pr = {reinterpret_cast<const float*>(vp.data)};
  Horizon hz = horizonOf(pr, eye, look);
  float ppr = pxPerRad(pr, eye, look);

  packet2_reset(gPkt, false);
  packet2_chain_open_end(gPkt, 0, 0);
  gP = reinterpret_cast<u64*>(gPkt->next);
  gEnd = gP + (kPktQw - 4) * 2;

  const zbuffer_t& zb = renderer->gs.zBuffer;
  // No depth test, no depth write, alpha blend = standard (Cs-Cd)*As+Cd.
  adBegin(4, false);
  ad(GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER, DRAW_DISABLE, DRAW_DISABLE,
                 DRAW_DISABLE, ZTEST_METHOD_ALLPASS),
     GS_REG_TEST);
  ad(GS_SET_ZBUF(zb.address >> 11, zb.zsm, 1), GS_REG_ZBUF);
  ad(GS_SET_FOGCOL(static_cast<int>(kHaze.r), static_cast<int>(kHaze.g), static_cast<int>(kHaze.b)), GS_REG_FOGCOL);
  ad(0x44, GS_REG_ALPHA_1);  // (A-B)*C>>7 + D, A=Cs B=Cd C=As D=Cd

  // Gradient: zenith -> mid -> haze at the horizon, haze below.
  float hc = hz.at(kScrW / 2);
  float top = -300.0F;  // cover even if the horizon is far below (looking up)
  float yZen = hc - ppr * 1.25F;
  float yMid = hc - ppr * 0.35F;
  band(top, yZen, kZenith, kZenith);
  band(yZen, yMid, kZenith, kMid);
  band(yMid, hc, kMid, kHaze);
  band(hc, kScrH + 300.0F, kBelow, kBelow);

  // sun
  {
    float sx, sy;
    if (pr.dir(kSunX, kSunY, kSunZ, sx, sy)) sunGlow(sx, sy);
  }

  // clouds: fixed world azimuth / elevation, so they pan with the camera
  {
    static const float caz[5] = {0.4F, 1.9F, 3.3F, 4.6F, 5.6F};
    static const float cel[5] = {0.42F, 0.30F, 0.55F, 0.36F, 0.48F};
    static const float cs[5] = {1.0F, 0.7F, 1.2F, 0.8F, 0.9F};
    float fx = look.x - eye.x, fz = look.z - eye.z;
    float heading = atan2f(fx, fz);
    for (int i = 0; i < 5; i++) {
      float az = caz[i];
      float dx = sinf(az), dz = cosf(az);
      float x, y;
      if (!pr.dir(dx, cel[i], dz, x, y)) continue;
      if (x < -120.0F || x > kScrW + 120.0F) continue;
      (void)heading;
      cloud(x, y, 70.0F * cs[i], 13.0F * cs[i], 60.0F);
      cloud(x + 25.0F * cs[i], y - 6.0F * cs[i], 40.0F * cs[i], 12.0F * cs[i], 55.0F);
      cloud(x - 30.0F * cs[i], y + 2.0F, 36.0F * cs[i], 9.0F * cs[i], 45.0F);
    }
  }

  if (hz.ok) {
    mountains(pr, eye, look, hz, ppr, 1.7F, 0.20F, kFarMtn, 0.45F, true);
    mountains(pr, eye, look, hz, ppr, 4.2F, 0.12F, kNearMtn, 0.15F, true);
    // horizon haze band over the mountain feet
    prim(PRIM_SPRITE, true, true);
    vertsBegin(2);
    vert(rgba(kHaze, 0.0F), 0.0F, hc - ppr * 0.05F);
    vert(rgba(kHaze, 110.0F), kScrW, hc + 6.0F);
  }

  // restore: depth test as the 3D paths expect, depth writes on
  adBegin(2, true);
  ad(GS_SET_ZBUF(zb.address >> 11, zb.zsm, zb.mask), GS_REG_ZBUF);
  ad(GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER, DRAW_DISABLE, DRAW_DISABLE,
                 DRAW_ENABLE, zb.method),
     GS_REG_TEST);

  unsigned qw = static_cast<unsigned>(gP - reinterpret_cast<u64*>(gPkt->base)) / 2;
  packet2_update(gPkt, reinterpret_cast<qword_t*>(gP));  // close_tag counts up to next
  packet2_chain_close_tag(gPkt);
  u8* b = reinterpret_cast<u8*>(gPkt->base);
  SyncDCache(b, b + qw * 16);
  dma_channel_wait(DMA_CHANNEL_GIF, 0);
  dma_channel_send_packet2(gPkt, DMA_CHANNEL_GIF, true);
  dma_channel_wait(DMA_CHANNEL_GIF, 0);
}

bool cameraState(Tyra::Vec4& eye, Tyra::Vec4& look) {
  eye = gEye;
  look = gLook;
  return gEyeSet;
}
unsigned zMethod() { return gZMethod; }
float skyTime() { return gSkyTime; }
void wind(float& x, float& z) {
  // Clouds advance +azimuth. At azimuth 0 the sky tangent is +X, so snow
  // drifts that way, with a light -Z lean so the streaks are not axis-locked.
  x = 0.68F;
  z = -0.16F;
}

}  // namespace Sky
}  // namespace Racer
