#include "racer_solid.hpp"

#include <malloc.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "debug/tyra_prof.hpp"
#include "gfx/racer_gfx.hpp"
#include "gfx/racer_hf.hpp"
#include "gfx/racer_linemodel.hpp"
#include "gfx/racer_sky.hpp"
#include "racer_textures_gen.hpp"

namespace Racer {
namespace Solid {

static int gMisses = 0;  // cache rebuilds this frame (see cacheBegin)
static int gActive = -1;  // the driven machine's slot: always rebuilt, not budgeted
static int gFrame = 0;  // frames drawn; parked machines start building after 30 (startup frames are heavy)

using Tyra::Color;
using Tyra::Vec4;

namespace {

constexpr int kCap[kBatches] = {30000, 3000, 3600, 2400};  // M17: whole fleet + robot in view
int gDropped = 0;  // vertices refused for lack of room (printed by drawAll)

struct B {
  Vec4* v = nullptr;
  Color* c = nullptr;
  Vec4* st = nullptr;
  int n = 0;
  Tyra::StaPipBag bag;
  Tyra::StaPipInfoBag info;
  Tyra::StaPipColorBag color;
  Tyra::StaPipTextureBag tex;
  int cap = 0;
};

B gB[kBatches];
Tyra::M4x4 gModel;
Vec4 gEye;
Vec4 gSun;
Tyra::Texture* gTex[2] = {nullptr, nullptr};
bool gInit = false;
int gTris = 0;
// Selfclip near clip (first person): camera basis and the driven machine's
// vertex range in each batch.
bool gClipOn = false;
float gCE[3], gCF[3], gCR[3], gCU[3];
float gTanX = 1.0F, gTanY = 1.0F;
constexpr float kNearZ = 0.35F;  // world units in front of the eye (VU1 clips at 0.1)
int gActS[kBatches] = {0, 0, 0, 0}, gActE[kBatches] = {0, 0, 0, 0};
bool gActValid = false;
int gNearCut = 0;
unsigned gCyc = 0;
unsigned gWorst = 0;
unsigned gBuild = 0;
unsigned gWorstBuild = 0;

inline unsigned cyc() {
  unsigned c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}

Tyra::Texture* makeTex(const unsigned char* idx, const unsigned char* clut) {
  Tyra::TextureBuilderData d;
  d.width = kGenTexSize;
  d.height = kGenTexSize;
  d.bpp = Tyra::bpp8;
  d.gsComponents = TEXTURE_COMPONENTS_RGBA;
  d.data = const_cast<unsigned char*>(idx);
  d.clutWidth = 16;
  d.clutHeight = 16;
  d.clutBpp = Tyra::bpp32;
  d.clutGsComponents = TEXTURE_COMPONENTS_RGBA;
  d.clut = const_cast<unsigned char*>(clut);
  return new Tyra::Texture(&d);  // never freed: the data is static
}

float lightOf(const Vec4& p0, const Vec4& p1, const Vec4& p2) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) return 0.7F;
  float il = 1.0F / sqrtf(l2);
  nx *= il;
  ny *= il;
  nz *= il;
  // Face the camera: the side we see is the side we light.
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  float d = nx * gSun.x + ny * gSun.y + nz * gSun.z;
  if (d < 0.0F) d = 0.0F;
  // Sky fill brighter on top faces, sun on the lit side.
  return 0.36F + 0.16F * (ny + 1.0F) * 0.5F + 0.62F * d;
}

// Outward normal y of a flat face, turned toward the camera (as lightOf).
float faceNy(const Vec4& p0, const Vec4& p1, const Vec4& p2) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) return 0.0F;
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) ny = -ny;
  return ny / sqrtf(l2);
}
float faceNyV(const V3& p0, const V3& p1, const V3& p2) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) return 0.0F;
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) ny = -ny;
  return ny / sqrtf(l2);
}

float lightN(const V3& n) {
  float d = n.x * gSun.x + n.y * gSun.y + n.z * gSun.z;
  if (d < 0.0F) d = 0.0F;
  return 0.36F + 0.16F * (n.y + 1.0F) * 0.5F + 0.62F * d;
}


// V3 lighting: warmer sun on lit faces, cooler blue sky fill in shade, and
// a cheap baked-style occlusion: faces turned down (undersides, recesses
// under the chassis / bucket) lose some sky fill.
inline void shadeRGB(float l, float ny, float& fr, float& fg, float& fb) {
  float d = (l - 0.36F - 0.08F * (ny + 1.0F) * 0.5F) / 0.62F;  // sun term 0..1
  if (d < 0.0F) d = 0.0F;
  if (d > 1.0F) d = 1.0F;
  float ao = ny < 0.0F ? 1.0F + 0.28F * ny : 1.0F;  // down faces: up to -28%
  float amb = (1.0F - d);
  fr = l * ao * (1.0F + 0.07F * d - 0.10F * amb);
  fg = l * ao * (1.0F + 0.01F * d - 0.03F * amb);
  fb = l * ao * (1.0F - 0.10F * d + 0.10F * amb);
}

float gFaceNy = 0.0F;  // set by the flat-face writers before lit()/setC()
inline Color lit(const Color& c, float l, float maxV) {
  float fr, fg, fb;
  shadeRGB(l, gFaceNy, fr, fg, fb);
  float r = c.r * fr, g = c.g * fg, b = c.b * fb;
  return Color(r > maxV ? maxV : r, g > maxV ? maxV : g, b > maxV ? maxV : b, 128.0F);
}

inline bool room(B& b, int k) {
  if (b.n + k <= b.cap) return true;
  gDropped += k;
  return false;
}

}  // namespace

void init() {
  if (gInit) return;
  gModel = Tyra::M4x4::Identity;
  float sx = -0.45F, sy = 0.80F, sz = 0.40F;
  float sl = 1.0F / sqrtf(sx * sx + sy * sy + sz * sz);
  gSun = Vec4(sx * sl, sy * sl, sz * sl);
  gTex[0] = makeTex(kTreadIdx, kTreadClut);
  gTex[1] = makeTex(kPaintIdx, kPaintClut);
  for (int i = 0; i < kBatches; i++) {
    B& b = gB[i];
    b.v = static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kCap[i]));
    b.c = static_cast<Color*>(memalign(128, sizeof(Color) * kCap[i]));
    bool textured = i == Tread || i == Paint;
    b.st = textured ? static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kCap[i])) : nullptr;
    b.info.model = &gModel;
    b.info.shadingType = Tyra::TyraShadingGouraud;
    b.info.textureMappingType = Tyra::TyraLinear;
    b.info.blendingEnabled = i == Shadow;
    b.info.fullClipChecks = false;
    b.info.frustumCulling = Tyra::PipelineInfoBagFrustumCulling_None;
    b.color.single = nullptr;
    b.color.many = b.c;
    b.bag.info = &b.info;
    b.bag.color = &b.color;
    b.bag.vertices = b.v;
    b.bag.lighting = nullptr;
    if (textured) {
      b.tex.texture = gTex[i == Tread ? 0 : 1];
      b.tex.coordinates = b.st;
      b.bag.texture = &b.tex;
    } else {
      b.bag.texture = nullptr;
    }
    b.n = 0;
    b.cap = kCap[i];
  }
  gInit = true;
}

void begin(const Vec4& eye) {
  gEye = eye;
  for (int i = 0; i < kBatches; i++) gB[i].n = 0;
  gActValid = false;
  gClipOn = false;
  for (int i = 0; i < kBatches; i++) gActS[i] = gActE[i] = 0;
}

void setNearClip(bool on, const Vec4& eye, const Vec4& look, float tanX, float tanY) {
  gClipOn = on;
  if (!on) return;
  float f[3] = {look.x - eye.x, look.y - eye.y, look.z - eye.z};
  float l = sqrtf(f[0] * f[0] + f[1] * f[1] + f[2] * f[2]);
  if (l < 1e-5F) {
    gClipOn = false;
    return;
  }
  for (int k = 0; k < 3; k++) f[k] /= l;
  // right = f x worldUp, up = right x f
  float r[3] = {-f[2], 0.0F, f[0]};
  float rl = sqrtf(r[0] * r[0] + r[2] * r[2]);
  if (rl < 1e-4F) {
    r[0] = 1.0F;
    r[2] = 0.0F;
    rl = 1.0F;
  }
  r[0] /= rl;
  r[2] /= rl;
  float u[3] = {r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]};
  const float e[3] = {eye.x, eye.y, eye.z};
  for (int k = 0; k < 3; k++) {
    gCE[k] = e[k];
    gCF[k] = f[k];
    gCR[k] = r[k];
    gCU[k] = u[k];
  }
  gTanX = tanX;
  gTanY = tanY;
}

int lastNearClipped() { return gNearCut; }

void tri(int bi, const Vec4& p0, const Vec4& p1, const Vec4& p2, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 3)) return;
  gFaceNy = faceNy(p0, p1, p2);
  Color c = lit(col, lightOf(p0, p1, p2), 255.0F);
  b.v[b.n] = p0;
  b.v[b.n + 1] = p1;
  b.v[b.n + 2] = p2;
  b.c[b.n] = c;
  b.c[b.n + 1] = c;
  b.c[b.n + 2] = c;
  b.n += 3;
}

void quad(int bi, const Vec4& p0, const Vec4& p1, const Vec4& p2, const Vec4& p3, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 6)) return;
  gFaceNy = faceNy(p0, p1, p2);
  Color c = lit(col, lightOf(p0, p1, p2), 255.0F);
  const Vec4* p[6] = {&p0, &p1, &p2, &p0, &p2, &p3};
  for (int k = 0; k < 6; k++) {
    b.v[b.n + k] = *p[k];
    b.c[b.n + k] = c;
  }
  b.n += 6;
}

void quadUV(int bi, const Vec4& p0, const Vec4& p1, const Vec4& p2, const Vec4& p3, const float* uv,
            const Color& col) {
  B& b = gB[bi];
  if (!b.st || !room(b, 6)) return;
  // Texture modulate: 128 is the texel as is.
  gFaceNy = faceNy(p0, p1, p2);
  Color c = lit(col, lightOf(p0, p1, p2), 255.0F);
  const Vec4* p[6] = {&p0, &p1, &p2, &p0, &p2, &p3};
  const int ix[6] = {0, 1, 2, 0, 2, 3};
  for (int k = 0; k < 6; k++) {
    b.v[b.n + k] = *p[k];
    b.c[b.n + k] = c;
    b.st[b.n + k] = Vec4(uv[ix[k] * 2], uv[ix[k] * 2 + 1], 1.0F, 0.0F);
  }
  b.n += 6;
}

inline void setC(Color& d, const Color& c, float l) {
  float fr, fg, fb;
  shadeRGB(l, gFaceNy, fr, fg, fb);
  float r = c.r * fr, g = c.g * fg, b = c.b * fb;
  d.r = r > 255.0F ? 255.0F : r;
  d.g = g > 255.0F ? 255.0F : g;
  d.b = b > 255.0F ? 255.0F : b;
  d.a = 128.0F;
}

inline void put(Vec4& d, const V3& v) {
  d.x = v.x;
  d.y = v.y;
  d.z = v.z;
  d.w = 1.0F;
}

float lightF(const V3& p0, const V3& p1, const V3& p2) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) return 0.7F;
  float il = 1.0F / sqrtf(l2);
  nx *= il;
  ny *= il;
  nz *= il;
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  float d = nx * gSun.x + ny * gSun.y + nz * gSun.z;
  if (d < 0.0F) d = 0.0F;
  return 0.36F + 0.16F * (ny + 1.0F) * 0.5F + 0.62F * d;
}

void tri(int bi, const V3& p0, const V3& p1, const V3& p2, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 3)) return;
  gFaceNy = faceNyV(p0, p1, p2);
  float l = lightF(p0, p1, p2);
  put(b.v[b.n], p0);
  put(b.v[b.n + 1], p1);
  put(b.v[b.n + 2], p2);
  for (int k = 0; k < 3; k++) setC(b.c[b.n + k], col, l);
  b.n += 3;
}

void quad(int bi, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 6)) return;
  gFaceNy = faceNyV(p0, p1, p2);
  float l = lightF(p0, p1, p2);
  Vec4* v = b.v + b.n;
  put(v[0], p0);
  put(v[1], p1);
  put(v[2], p2);
  put(v[3], p0);
  put(v[4], p2);
  put(v[5], p3);
  for (int k = 0; k < 6; k++) setC(b.c[b.n + k], col, l);
  b.n += 6;
}

void quadUV(int bi, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const float* uv, const Color& col) {
  B& b = gB[bi];
  if (!b.st || !room(b, 6)) return;
  gFaceNy = faceNyV(p0, p1, p2);
  float l = lightF(p0, p1, p2);
  Vec4* v = b.v + b.n;
  put(v[0], p0);
  put(v[1], p1);
  put(v[2], p2);
  put(v[3], p0);
  put(v[4], p2);
  put(v[5], p3);
  static const int ix[6] = {0, 1, 2, 0, 2, 3};
  for (int k = 0; k < 6; k++) {
    setC(b.c[b.n + k], col, l);
    Vec4& t = b.st[b.n + k];
    t.x = uv[ix[k] * 2];
    t.y = uv[ix[k] * 2 + 1];
    t.z = 1.0F;
    t.w = 0.0F;
  }
  b.n += 6;
}

void triRaw(int bi, const V3& p0, const V3& p1, const V3& p2, const Color& c0, const Color& c1, const Color& c2) {
  B& b = gB[bi];
  if (!room(b, 3)) return;
  put(b.v[b.n], p0);
  put(b.v[b.n + 1], p1);
  put(b.v[b.n + 2], p2);
  const Color* cs[3] = {&c0, &c1, &c2};
  for (int k = 0; k < 3; k++) {
    Color& d = b.c[b.n + k];
    d.r = cs[k]->r;
    d.g = cs[k]->g;
    d.b = cs[k]->b;
    d.a = cs[k]->a;
  }
  b.n += 3;
}

void triN(int bi, const V3* p, const V3* n, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 3)) return;
  for (int k = 0; k < 3; k++) {
    put(b.v[b.n + k], p[k]);
    gFaceNy = n[k].y;
    setC(b.c[b.n + k], col, lightN(n[k]));
  }
  b.n += 3;
}

void quadN(int bi, const V3* p, const V3* n, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 6)) return;
  static const int ix[6] = {0, 1, 2, 0, 2, 3};
  float l[4];
  for (int k = 0; k < 4; k++) l[k] = lightN(n[k]);
  for (int k = 0; k < 6; k++) {
    put(b.v[b.n + k], p[ix[k]]);
    gFaceNy = n[ix[k]].y;
    setC(b.c[b.n + k], col, l[ix[k]]);
  }
  b.n += 6;
}

void quadUVN(int bi, const V3* p, const V3* n, const float* uv, const Color& col) {
  B& b = gB[bi];
  if (!b.st || !room(b, 6)) return;
  static const int ix[6] = {0, 1, 2, 0, 2, 3};
  float l[4];
  for (int k = 0; k < 4; k++) l[k] = lightN(n[k]);
  for (int k = 0; k < 6; k++) {
    put(b.v[b.n + k], p[ix[k]]);
    gFaceNy = n[ix[k]].y;
    setC(b.c[b.n + k], col, l[ix[k]]);
    Vec4& t = b.st[b.n + k];
    t.x = uv[ix[k] * 2];
    t.y = uv[ix[k] * 2 + 1];
    t.z = 1.0F;
    t.w = 0.0F;
  }
  b.n += 6;
}

void addBuildCycles(unsigned c) {
  gBuild = c;
  if (c > gWorstBuild) gWorstBuild = c;
}

void triRaw(int bi, const Vec4& p0, const Vec4& p1, const Vec4& p2, const Color& c0, const Color& c1,
            const Color& c2) {
  B& b = gB[bi];
  if (!room(b, 3)) return;
  b.v[b.n] = p0;
  b.v[b.n + 1] = p1;
  b.v[b.n + 2] = p2;
  b.c[b.n] = c0;
  b.c[b.n + 1] = c1;
  b.c[b.n + 2] = c2;
  b.n += 3;
}

namespace {
struct CV {
  Vec4 p;
  Color c;
  Vec4 st;
  float d[5];
};
inline void planeD(CV& v) {
  float x = v.p.x - gCE[0], y = v.p.y - gCE[1], z = v.p.z - gCE[2];
  float vz = x * gCF[0] + y * gCF[1] + z * gCF[2];
  float vx = x * gCR[0] + y * gCR[1] + z * gCR[2];
  float vy = x * gCU[0] + y * gCU[1] + z * gCU[2];
  v.d[0] = vz - kNearZ;
  v.d[1] = gTanX * vz - vx;
  v.d[2] = gTanX * vz + vx;
  v.d[3] = gTanY * vz - vy;
  v.d[4] = gTanY * vz + vy;
}
inline CV lerpCV(const CV& a, const CV& b, float t, bool st) {
  CV o;
  o.p = Vec4(a.p.x + (b.p.x - a.p.x) * t, a.p.y + (b.p.y - a.p.y) * t, a.p.z + (b.p.z - a.p.z) * t, 1.0F);
  o.c = Color(a.c.r + (b.c.r - a.c.r) * t, a.c.g + (b.c.g - a.c.g) * t, a.c.b + (b.c.b - a.c.b) * t,
              a.c.a + (b.c.a - a.c.a) * t);
  if (st) o.st = Vec4(a.st.x + (b.st.x - a.st.x) * t, a.st.y + (b.st.y - a.st.y) * t, a.st.z, a.st.w);
  for (int k = 0; k < 5; k++) o.d[k] = a.d[k] + (b.d[k] - a.d[k]) * t;
  return o;
}
// Cut the driven machine's triangles that cross the near clip frustum; the
// pieces inside go on the end of the batch and the original collapses to a
// point (zero area: nothing drawn).
void nearClipBatch(B& b, int s, int e) {
  const bool st = b.st != nullptr;
  if (e > b.n) e = b.n;
  for (int i = s; i + 2 < e; i += 3) {
    CV v[3];
    for (int k = 0; k < 3; k++) {
      v[k].p = b.v[i + k];
      planeD(v[k]);
    }
    int outMask = 0;
    bool culled = false;
    for (int pl = 0; pl < 5; pl++) {
      int o = (v[0].d[pl] < 0.0F) + (v[1].d[pl] < 0.0F) + (v[2].d[pl] < 0.0F);
      if (o == 3) culled = true;
      if (o) outMask |= 1 << pl;
    }
    if (!outMask || culled) continue;  // wholly inside, or wholly outside one plane: as is
    for (int k = 0; k < 3; k++) {
      v[k].c = b.c[i + k];
      if (st) v[k].st = b.st[i + k];
    }
    CV poly[2][9];
    int n = 3;
    for (int k = 0; k < 3; k++) poly[0][k] = v[k];
    int cur = 0;
    for (int pl = 0; pl < 5 && n >= 3; pl++) {
      if (!(outMask & (1 << pl))) continue;
      int m = 0;
      const CV* in = poly[cur];
      CV* out = poly[cur ^ 1];
      for (int k = 0; k < n && m < 9; k++) {
        const CV& a = in[k];
        const CV& c = in[(k + 1) % n];
        bool ia = a.d[pl] >= 0.0F, ic = c.d[pl] >= 0.0F;
        if (ia) out[m++] = a;
        if (ia != ic && m < 9) out[m++] = lerpCV(a, c, a.d[pl] / (a.d[pl] - c.d[pl]), st);
      }
      n = m;
      cur ^= 1;
    }
    // Collapse the original either way (the VU would drop it).
    b.v[i + 1] = b.v[i];
    b.v[i + 2] = b.v[i];
    if (n < 3) continue;
    int need = (n - 2) * 3;
    if (!room(b, need)) continue;
    const CV* pg = poly[cur];
    for (int k = 1; k + 1 < n; k++) {
      const CV* tv[3] = {&pg[0], &pg[k], &pg[k + 1]};
      for (int q = 0; q < 3; q++) {
        b.v[b.n] = tv[q]->p;
        b.c[b.n] = tv[q]->c;
        if (st) b.st[b.n] = tv[q]->st;
        b.n++;
      }
    }
    gNearCut++;
  }
}
}  // namespace

namespace {
void fogBatch(Vec4* v, Color* c, int n) {
  const V3 e = eyePos();
  float hr, hg, hb;
  Sky::hazeColor(hr, hg, hb);
  const float start2 = Sky::kFogStart * Sky::kFogStart;
  bool any = false;
  for (int i = 0; i < n; i += 3) {  // sample every third vertex for the range test
    float dx = v[i].x - e.x, dy = v[i].y - e.y, dz = v[i].z - e.z;
    if (dx * dx + dy * dy + dz * dz > start2) {
      any = true;
      break;
    }
  }
  if (!any) return;
  for (int i = 0; i < n; i++) {
    float dx = v[i].x - e.x, dy = v[i].y - e.y, dz = v[i].z - e.z;
    float f = Sky::fogAmount(sqrtf(dx * dx + dy * dy + dz * dz)) * 0.85F;
    if (f <= 0.0F) continue;
    c[i].r += (hr - c[i].r) * f;
    c[i].g += (hg - c[i].g) * f;
    c[i].b += (hb - c[i].b) * f;
  }
}
}  // namespace

void drawAll(Tyra::StaticPipeline* stapip) {
  unsigned t0 = cyc();
  gTris = 0;
  int total = 0;
  for (int i = 0; i < kBatches; i++) total += gB[i].n;
  if (!gInit || total == 0) {
    gCyc = cyc() - t0;
    return;
  }
  gNearCut = 0;
  if (gClipOn && gActValid) {
    for (int i = 0; i < kBatches; i++) {
      if (gActE[i] > gActS[i]) nearClipBatch(gB[i], gActS[i], gActE[i]);
    }
  }
  // The ground (and lines) chains must be done before StaPip's programs go
  // back into VU1 micro memory over theirs.
  tyra_prof_wait_vif1();
  stapip->core.reinitVU1Programs();
  // Shadow first (blended over the ground), then the machine.
  const int order[kBatches] = {Shadow, Body, Tread, Paint};
  for (int k = 0; k < kBatches; k++) {
    B& b = gB[order[k]];
    if (b.n <= 0) continue;
#ifndef RACER_NO_MACHINE_FOG
    // V3 distance fog for machines: fade vertex colours toward the haze by
    // distance from the camera (StaPip writes no GS fog F). Only batches
    // that reach past the fog start pay for it; the batch is rebuilt or
    // recopied from the cache every frame, so this never accumulates.
    if (order[k] != Shadow) fogBatch(b.v, b.c, b.n);
#endif
    Gfx::syncRange(b.v, sizeof(Vec4) * b.n);
    Gfx::syncRange(b.c, sizeof(Color) * b.n);
    if (b.st) Gfx::syncRange(b.st, sizeof(Vec4) * b.n);
    b.bag.count = static_cast<u32>(b.n);
    stapip->core.render(&b.bag);
    gTris += b.n / 3;
  }
  stapip->core.endRender();
  tyra_prof_wait_vif1();
  gMisses = 0;
  gFrame++;
  if (gDropped > 0) {
    static int sDropFrames = 0;
    if ((sDropFrames++ % 60) == 0) printf("SOLID dropped %d verts this frame (batches full)\n", gDropped);
    gDropped = 0;
  }
  Hf::invalidateProgram();
  Lines::invalidateProgram();
  gCyc = cyc() - t0;
  if (gCyc > gWorst) gWorst = gCyc;
}

namespace {
struct Slot {
  float key[64];
  int nkey = -1;
  int start[kBatches] = {0, 0, 0, 0};
  int n[kBatches] = {0, 0, 0, 0};
  int cap[kBatches] = {0, 0, 0, 0};
  Vec4* v[kBatches] = {nullptr, nullptr, nullptr, nullptr};
  Color* c[kBatches] = {nullptr, nullptr, nullptr, nullptr};
  Vec4* st[kBatches] = {nullptr, nullptr, nullptr, nullptr};
};
Slot gSlot[kCacheSlots];
// Rebuilds allowed per frame; past that a machine that already has saved
// geometry reuses it (one frame stale) so a frame where several machines
// change at once does not stack their build costs.
constexpr int kMissBudget = 1;
}  // namespace

bool cacheBegin(int si, const float* key, int nkey) {
  Slot& sl = gSlot[si];
  if (nkey > 64) nkey = 64;
  bool hit = sl.nkey == nkey && memcmp(sl.key, key, sizeof(float) * nkey) == 0;
  bool stale = false;
  if (!hit && si != gActive && sl.nkey < 0 && gFrame < 30) return true;
  if (!hit && si != gActive && gMisses >= kMissBudget) {
    // Over budget: reuse the saved model (one frame stale), or, if this
    // machine has none yet (cold start), skip it this frame so the first
    // builds spread over several frames.
    if (sl.nkey < 0) return true;
    stale = true;
  }
  if (!hit && !stale && si != gActive) gMisses++;
  if (hit || stale) {
    for (int i = 0; i < kBatches; i++) {
      B& b = gB[i];
      int m = sl.n[i];
      if (m <= 0) continue;
      if (b.n + m > b.cap) {
        if (stale) return true;  // no room and over budget: skip this frame
        return false;            // no room: rebuild (rare)
      }
    }
    for (int i = 0; i < kBatches; i++) {
      B& b = gB[i];
      int m = sl.n[i];
      if (m <= 0) continue;
      memcpy(b.v + b.n, sl.v[i], sizeof(Vec4) * m);
      memcpy(b.c + b.n, sl.c[i], sizeof(Color) * m);
      if (b.st && sl.st[i]) memcpy(b.st + b.n, sl.st[i], sizeof(Vec4) * m);
      if (si == gActive) {
        gActS[i] = b.n;
        gActE[i] = b.n + m;
      }
      b.n += m;
    }
    if (si == gActive) gActValid = true;
    return true;
  }
  memcpy(sl.key, key, sizeof(float) * nkey);
  sl.nkey = -2 - nkey;  // pending until cacheEnd
  for (int i = 0; i < kBatches; i++) sl.start[i] = gB[i].n;
  if (si == gActive) gActValid = false;
  return false;
}

void cacheEnd(int si) {
  Slot& sl = gSlot[si];
  if (sl.nkey >= -1) return;
  for (int i = 0; i < kBatches; i++) {
    B& b = gB[i];
    int m = b.n - sl.start[i];
    if (m < 0) m = 0;
    if (m > sl.cap[i]) {
      free(sl.v[i]);
      free(sl.c[i]);
      free(sl.st[i]);
      int cap = m + 96;
      sl.v[i] = static_cast<Vec4*>(memalign(64, sizeof(Vec4) * cap));
      sl.c[i] = static_cast<Color*>(memalign(64, sizeof(Color) * cap));
      sl.st[i] = b.st ? static_cast<Vec4*>(memalign(64, sizeof(Vec4) * cap)) : nullptr;
      sl.cap[i] = cap;
    }
    if (m > 0) {
      memcpy(sl.v[i], b.v + sl.start[i], sizeof(Vec4) * m);
      memcpy(sl.c[i], b.c + sl.start[i], sizeof(Color) * m);
      if (b.st) memcpy(sl.st[i], b.st + sl.start[i], sizeof(Vec4) * m);
    }
    sl.n[i] = m;
    if (si == gActive) {
      gActS[i] = sl.start[i];
      gActE[i] = sl.start[i] + m;
    }
  }
  if (si == gActive) gActValid = true;
  sl.nkey = -2 - sl.nkey;
}

void setActiveSlot(int slot) { gActive = slot; }
int slotTris(int si) {
  int t = 0;
  for (int i = 0; i < kBatches; i++) t += gSlot[si].n[i];
  return t / 3;
}
int lastTris() { return gTris; }
V3 eyePos() { return V3(gEye.x, gEye.y, gEye.z); }
unsigned lastCycles() { return gCyc; }
unsigned lastBuildCycles() { return gBuild; }
unsigned takeWorstCycles() {
  // Build (EE side, in drawExcavatorSolid) plus send (drawAll), worst of each.
  unsigned w = gWorst + gWorstBuild;
  gWorst = 0;
  gWorstBuild = 0;
  return w;
}

}  // namespace Solid
}  // namespace Racer
