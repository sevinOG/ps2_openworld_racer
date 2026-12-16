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
#include "racer_textures_gen.hpp"
#include "racer_particles.hpp"
#ifdef RACER_V4_SPRAY
#include <dma.h>
#include <draw_buffers.h>
#include <draw_primitives.h>
#include <gs_gp.h>
#include <gs_psm.h>
#include <packet2.h>
#include <packet2_utils.h>
#endif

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

float lightN(const V3& n) {
  float d = n.x * gSun.x + n.y * gSun.y + n.z * gSun.z;
  if (d < 0.0F) d = 0.0F;
  return 0.36F + 0.16F * (n.y + 1.0F) * 0.5F + 0.62F * d;
}

inline Color lit(const Color& c, float l, float maxV) {
  float r = c.r * l, g = c.g * l, b = c.b * l;
  return Color(r > maxV ? maxV : r, g > maxV ? maxV : g, b > maxV ? maxV : b, 128.0F);
}

inline bool room(B& b, int k) {
  if (b.n + k <= b.cap) return true;
  gDropped += k;
  return false;
}

}  // namespace

#ifdef RACER_V4_SPRAY
unsigned gZbAddr = 0;  // set by setZBufferAddress (game init)
namespace {
// V4 spray: its own textured, alpha-blended batch, drawn after the machine
// batches with the depth test on and depth writes off, so puffs are hidden
// behind machines but never hide anything drawn later.
constexpr int kSprayCap = 6 * 400;
B gSpray;
alignas(128) unsigned char gPuffIdx[64 * 64];
alignas(128) unsigned char gPuffClut[1024];

void makeSprayBatch() {
  // 64x64 round puff: palette index = radial alpha (0 edge .. 255 centre),
  // smooth falloff; CLUT is white with alpha = index / 2 (128 = opaque).
  for (int y = 0; y < 64; y++)
    for (int x = 0; x < 64; x++) {
      float dx = (x + 0.5F - 32.0F) / 31.0F, dy = (y + 0.5F - 32.0F) / 31.0F;
      float d = sqrtf(dx * dx + dy * dy);
      float a = d >= 1.0F ? 0.0F : 1.0F - d;
      a = a * a * (3.0F - 2.0F * a);          // smoothstep
      a = a * (0.55F + 0.45F * a);            // softer shoulder
      gPuffIdx[y * 64 + x] = static_cast<unsigned char>(a * 255.0F + 0.5F);
    }
  for (int i = 0; i < 256; i++) {
    gPuffClut[i * 4 + 0] = 255;
    gPuffClut[i * 4 + 1] = 255;
    gPuffClut[i * 4 + 2] = 255;
    gPuffClut[i * 4 + 3] = static_cast<unsigned char>((i * 128 + 127) / 255);
  }
  for (int i = 0; i < 256; i += 32)  // PS2 CSM1 order
    for (int j = 8; j < 16; j++)
      for (int k = 0; k < 4; k++) {
        unsigned char t = gPuffClut[(i + j) * 4 + k];
        gPuffClut[(i + j) * 4 + k] = gPuffClut[(i + j + 8) * 4 + k];
        gPuffClut[(i + j + 8) * 4 + k] = t;
      }
  Tyra::TextureBuilderData d;
  d.width = 64;
  d.height = 64;
  d.bpp = Tyra::bpp8;
  d.gsComponents = TEXTURE_COMPONENTS_RGBA;
  d.data = gPuffIdx;
  d.clutWidth = 16;
  d.clutHeight = 16;
  d.clutBpp = Tyra::bpp32;
  d.clutGsComponents = TEXTURE_COMPONENTS_RGBA;
  d.clut = gPuffClut;
  B& b = gSpray;
  b.v = static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kSprayCap));
  b.c = static_cast<Color*>(memalign(128, sizeof(Color) * kSprayCap));
  b.st = static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kSprayCap));
  b.info.model = &gModel;
  b.info.shadingType = Tyra::TyraShadingGouraud;
  b.info.textureMappingType = Tyra::TyraLinear;
  b.info.blendingEnabled = true;
  b.info.fullClipChecks = false;
  b.info.frustumCulling = Tyra::PipelineInfoBagFrustumCulling_None;
  b.info.zTestType = Tyra::PipelineZTest_Standard;
  b.color.single = nullptr;
  b.color.many = b.c;
  b.bag.info = &b.info;
  b.bag.color = &b.color;
  b.bag.vertices = b.v;
  b.bag.lighting = nullptr;
  b.tex.texture = new Tyra::Texture(&d);
  b.tex.coordinates = b.st;
  b.bag.texture = &b.tex;
  b.n = 0;
  b.cap = kSprayCap;
}

// GIF ZBUF write via VIF1 DIRECT: mask 1 = no depth writes.
void setZWrite(Tyra::StaticPipeline* stapip, bool on) {
  (void)stapip;
  const unsigned zbAddr = gZbAddr >> 11, zbPsm = GS_ZBUF_32, zbMask = 0;
  static packet2_t* pkt = nullptr;
  if (!pkt) pkt = packet2_create(16, P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
  if (!pkt) return;
  // Raw VIF1 chain: [DMA CNT tag][NOP, NOP, NOP, DIRECT 2][GIF tag][ZBUF].
  // (packet2's DIRECT helpers produced "Vif1: Unknown VifCmd 40" here.)
  u32* w = reinterpret_cast<u32*>(pkt->base);
  w[0] = 0x10000002u;     // DMACNT, QWC = 2
  w[1] = w[2] = w[3] = 0;
  w[4] = 0;             // NOP
  w[5] = 0;             // NOP
  w[6] = 0;             // NOP
  w[7] = 0x50000002u;   // DIRECT, 2 qwords
  u64* q = reinterpret_cast<u64*>(pkt->base);
  q[4] = GIF_SET_TAG(1, 1, 0, 0, GIF_FLG_PACKED, 1);
  q[5] = GIF_REG_AD;
  q[6] = GS_SET_ZBUF(zbAddr, zbPsm, on ? zbMask : 1);
  q[7] = GS_REG_ZBUF;
  dma_channel_wait(DMA_CHANNEL_VIF1, 0);
  dma_channel_send_packet2(pkt, DMA_CHANNEL_VIF1, true);
  dma_channel_wait(DMA_CHANNEL_VIF1, 0);
}
}  // namespace

void setZBufferAddress(unsigned pageAddr) { gZbAddr = pageAddr; }

void sprayBegin() { gSpray.n = 0; }

void sprayTri(const V3& p0, const V3& p1, const V3& p2, float u0, float v0, float u1, float v1, float u2,
              float v2, const Color& col) {
  B& b = gSpray;
  if (b.n + 3 > b.cap) return;
  const V3* ps[3] = {&p0, &p1, &p2};
  const float us[3] = {u0, u1, u2}, vs[3] = {v0, v1, v2};
  for (int k = 0; k < 3; k++) {
    b.v[b.n + k].x = ps[k]->x;
    b.v[b.n + k].y = ps[k]->y;
    b.v[b.n + k].z = ps[k]->z;
    b.v[b.n + k].w = 1.0F;
    b.c[b.n + k] = col;
    Vec4& t = b.st[b.n + k];
    t.x = us[k];
    t.y = vs[k];
    t.z = 1.0F;
    t.w = 0.0F;
  }
  b.n += 3;
}
#endif  // RACER_V4_SPRAY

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
#ifdef RACER_V4_SPRAY
  makeSprayBatch();
#endif
  gInit = true;
}

void begin(const Vec4& eye) {
  gEye = eye;
#ifdef RACER_V4_SPRAY
  gSpray.n = 0;
#endif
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

inline void setC(Color& d, const Color& c, float l) {
  float r = c.r * l, g = c.g * l, b = c.b * l;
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
    Gfx::syncRange(b.v, sizeof(Vec4) * b.n);
    Gfx::syncRange(b.c, sizeof(Color) * b.n);
    if (b.st) Gfx::syncRange(b.st, sizeof(Vec4) * b.n);
    b.bag.count = static_cast<u32>(b.n);
    stapip->core.render(&b.bag);
    gTris += b.n / 3;
  }
#ifdef RACER_V4_SPRAY
  // Spray after the machines: depth tested, no depth writes.
  Particles::updateAndDraw();
  if (gSpray.n > 0) {
    Gfx::syncRange(gSpray.v, sizeof(Vec4) * gSpray.n);
    Gfx::syncRange(gSpray.c, sizeof(Color) * gSpray.n);
    Gfx::syncRange(gSpray.st, sizeof(Vec4) * gSpray.n);
    gSpray.bag.count = static_cast<u32>(gSpray.n);
    tyra_prof_wait_vif1();
    // setZWrite(stapip, false);  // disabled: ZBUF packet breaks VIF1 (depth test still on)
    stapip->core.render(&gSpray.bag);
    tyra_prof_wait_vif1();
    // setZWrite(stapip, true);
    gTris += gSpray.n / 3;
  }
#endif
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
