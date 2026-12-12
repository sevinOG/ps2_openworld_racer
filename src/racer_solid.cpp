#include "racer_solid.hpp"

#include <malloc.h>
#include <math.h>
#include <stdio.h>

#include "debug/tyra_prof.hpp"
#include "gfx/racer_gfx.hpp"
#include "gfx/racer_hf.hpp"
#include "gfx/racer_linemodel.hpp"
#include "racer_textures_gen.hpp"

namespace Racer {
namespace Solid {

using Tyra::Color;
using Tyra::Vec4;

namespace {

constexpr int kCap[kBatches] = {2400, 96, 192, 192};

struct B {
  Vec4* v = nullptr;
  Color* c = nullptr;
  Vec4* st = nullptr;
  int n = 0;
  Tyra::StaPipBag bag;
  Tyra::StaPipInfoBag info;
  Tyra::StaPipColorBag color;
  Tyra::StaPipTextureBag tex;
};

B gB[kBatches];
Tyra::M4x4 gModel;
Vec4 gEye;
Vec4 gSun;
Tyra::Texture* gTex[2] = {nullptr, nullptr};
bool gInit = false;
int gTris = 0;
unsigned gCyc = 0;
unsigned gWorst = 0;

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

inline Color lit(const Color& c, float l, float maxV) {
  float r = c.r * l, g = c.g * l, b = c.b * l;
  return Color(r > maxV ? maxV : r, g > maxV ? maxV : g, b > maxV ? maxV : b, 128.0F);
}

bool room(B& b, int k) { return b.n + k <= kCap[&b - gB]; }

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
  }
  gInit = true;
}

void begin(const Vec4& eye) {
  gEye = eye;
  for (int i = 0; i < kBatches; i++) gB[i].n = 0;
}

void tri(int bi, const Vec4& p0, const Vec4& p1, const Vec4& p2, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 3)) return;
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

void drawAll(Tyra::StaticPipeline* stapip) {
  unsigned t0 = cyc();
  gTris = 0;
  int total = 0;
  for (int i = 0; i < kBatches; i++) total += gB[i].n;
  if (!gInit || total == 0) {
    gCyc = cyc() - t0;
    return;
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
    Gfx::syncRange(b.v, sizeof(Vec4) * b.n);
    Gfx::syncRange(b.c, sizeof(Color) * b.n);
    if (b.st) Gfx::syncRange(b.st, sizeof(Vec4) * b.n);
    b.bag.count = static_cast<u32>(b.n);
    stapip->core.render(&b.bag);
    gTris += b.n / 3;
  }
  stapip->core.endRender();
  tyra_prof_wait_vif1();
  Hf::invalidateProgram();
  Lines::invalidateProgram();
  gCyc = cyc() - t0;
  if (gCyc > gWorst) gWorst = gCyc;
}

int lastTris() { return gTris; }
unsigned lastCycles() { return gCyc; }
unsigned takeWorstCycles() {
  unsigned w = gWorst;
  gWorst = 0;
  return w;
}

}  // namespace Solid
}  // namespace Racer
