#include "racer_solid.hpp"
#include "racer_prof.hpp"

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
#include "racer_particles.hpp"
#include "racer_weather.hpp"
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

constexpr int kCap[kBatches] = {42000, 3000, 3600, 2400};  // +6k for 4 km landmarks/pines  // M17: whole fleet + robot in view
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
// Profiling counters: only some test builds (RACER_TEST_DOZER, RACER_SKY_PROF,
// RACER_LIGHT_PROF, RACER_MACHINE_FOG) read them.
__attribute__((unused)) unsigned long long gSkyBuildC = 0, gSkyRenderC = 0, gFogC = 0, gDrawAllC = 0;
__attribute__((unused)) unsigned long long gLightC = 0;
__attribute__((unused)) unsigned gLightN = 0;
__attribute__((unused)) int gProfN = 0;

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

__attribute__((unused)) float lightOf(const Vec4& p0, const Vec4& p1, const Vec4& p2) {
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
__attribute__((unused)) float faceNy(const Vec4& p0, const Vec4& p1, const Vec4& p2) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) return 0.0F;
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) ny = -ny;
  return ny / sqrtf(l2);
}
__attribute__((unused)) float faceNyV(const V3& p0, const V3& p1, const V3& p2) {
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


// One normal + one sqrt for both the light term and the face ny (V3 used
// to call faceNy and lightOf separately, computing the normal twice).
float lightOfNy(const Vec4& p0, const Vec4& p1, const Vec4& p2, float& nyOut) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) {
    nyOut = 0.0F;
    return 0.7F;
  }
  float il = 1.0F / sqrtf(l2);
  nx *= il;
  ny *= il;
  nz *= il;
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  nyOut = ny;
  float d = nx * gSun.x + ny * gSun.y + nz * gSun.z;
  if (d < 0.0F) d = 0.0F;
  return 0.36F + 0.16F * (ny + 1.0F) * 0.5F + 0.62F * d;
}
float lightFNy(const V3& p0, const V3& p1, const V3& p2, float& nyOut) {
  float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
  float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
  float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
  float l2 = nx * nx + ny * ny + nz * nz;
  if (l2 < 1e-12F) {
    nyOut = 0.0F;
    return 0.7F;
  }
  float il = 1.0F / sqrtf(l2);
  nx *= il;
  ny *= il;
  nz *= il;
  if (nx * (gEye.x - p0.x) + ny * (gEye.y - p0.y) + nz * (gEye.z - p0.z) < 0.0F) {
    nx = -nx;
    ny = -ny;
    nz = -nz;
  }
  nyOut = ny;
  float d = nx * gSun.x + ny * gSun.y + nz * gSun.z;
  if (d < 0.0F) d = 0.0F;
  return 0.36F + 0.16F * (ny + 1.0F) * 0.5F + 0.62F * d;
}

// V3 lighting: warmer sun on lit faces, cooler blue sky fill in shade, and
// a cheap baked-style occlusion: faces turned down (undersides, recesses
// under the chassis / bucket) lose some sky fill.
inline void shadeRGB(float l, float ny, float& fr, float& fg, float& fb) {
#ifndef RACER_V3_SHADE
  // Default: sun term plus a cheap sky tint. Shadowed sides keep blue so
  // they read as sky fill instead of flat grey. RACER_V3_SHADE stays off.
  float sky = 0.5F * (ny + 1.0F);
  if (sky < 0.0F) sky = 0.0F;
  if (sky > 1.0F) sky = 1.0F;
  float shade = 1.0F - l;
  if (shade < 0.0F) shade = 0.0F;
  fr = l * (1.0F - 0.10F * shade);
  fg = l * (1.0F - 0.04F * shade);
  fb = l * (1.0F + 0.08F * shade + 0.06F * sky);
  return;
#endif
#if defined(RACER_LIGHT_PROF)
  unsigned lp0 = cyc();
#endif
  float d = (l - 0.36F - 0.08F * (ny + 1.0F) * 0.5F) / 0.62F;  // sun term 0..1
  if (d < 0.0F) d = 0.0F;
  if (d > 1.0F) d = 1.0F;
  float ao = ny < 0.0F ? 1.0F + 0.28F * ny : 1.0F;  // down faces: up to -28%
  float amb = (1.0F - d);
  fr = l * ao * (1.0F + 0.07F * d - 0.10F * amb);
  fg = l * ao * (1.0F + 0.01F * d - 0.03F * amb);
  fb = l * ao * (1.0F - 0.10F * d + 0.10F * amb);
#if defined(RACER_LIGHT_PROF)
  gLightC += cyc() - lp0;
  gLightN++;
#endif
}

__attribute__((unused)) float gFaceNy = 0.0F;  // set by the flat-face writers before lit()/setC()
inline Color lit(const Color& c, float l, float nyF, float maxV) {
  float fr, fg, fb;
  shadeRGB(l, nyF, fr, fg, fb);
  float r = c.r * fr, g = c.g * fg, b = c.b * fb;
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
  // Same normalised sun as the sky dome and terrain lighting.
  gSun = Vec4(Sky::kSunX, Sky::kSunY, Sky::kSunZ);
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
  Weather::init();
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
  float nyF;
  Color c = lit(col, lightOfNy(p0, p1, p2, nyF), nyF, 255.0F);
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
  float nyF;
  Color c = lit(col, lightOfNy(p0, p1, p2, nyF), nyF, 255.0F);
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
  float nyF;
  Color c = lit(col, lightOfNy(p0, p1, p2, nyF), nyF, 255.0F);
  const Vec4* p[6] = {&p0, &p1, &p2, &p0, &p2, &p3};
  const int ix[6] = {0, 1, 2, 0, 2, 3};
  for (int k = 0; k < 6; k++) {
    b.v[b.n + k] = *p[k];
    b.c[b.n + k] = c;
    b.st[b.n + k] = Vec4(uv[ix[k] * 2], uv[ix[k] * 2 + 1], 1.0F, 0.0F);
  }
  b.n += 6;
}

// Flat face: all vertices share one light, so shade once.
inline void setCFlat(Color* d, int n, const Color& c, float l, float nyF) {
  float fr, fg, fb;
  shadeRGB(l, nyF, fr, fg, fb);
  float r = c.r * fr, g = c.g * fg, b = c.b * fb;
  r = r > 255.0F ? 255.0F : r;
  g = g > 255.0F ? 255.0F : g;
  b = b > 255.0F ? 255.0F : b;
  for (int k = 0; k < n; k++) {
    d[k].r = r;
    d[k].g = g;
    d[k].b = b;
    d[k].a = 128.0F;
  }
}

inline void setC(Color& d, const Color& c, float l, float nyF) {
  float fr, fg, fb;
  shadeRGB(l, nyF, fr, fg, fb);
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
  float nyF;
  float l = lightFNy(p0, p1, p2, nyF);
  put(b.v[b.n], p0);
  put(b.v[b.n + 1], p1);
  put(b.v[b.n + 2], p2);
  setCFlat(b.c + b.n, 3, col, l, nyF);
  b.n += 3;
}

void quad(int bi, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const Color& col) {
  B& b = gB[bi];
  if (!room(b, 6)) return;
  float nyF;
  float l = lightFNy(p0, p1, p2, nyF);
  Vec4* v = b.v + b.n;
  put(v[0], p0);
  put(v[1], p1);
  put(v[2], p2);
  put(v[3], p0);
  put(v[4], p2);
  put(v[5], p3);
  setCFlat(b.c + b.n, 6, col, l, nyF);
  b.n += 6;
}

inline float paintGloss(float nx, float ny, float nz, float px, float py, float pz) {
  float vx = gEye.x - px, vy = gEye.y - py, vz = gEye.z - pz;
  float vl2 = vx * vx + vy * vy + vz * vz;
  if (vl2 < 1e-8F) return 0.0F;
  float inv = 1.0F / sqrtf(vl2);
  vx *= inv;
  vy *= inv;
  vz *= inv;
  float hx = gSun.x + vx, hy = gSun.y + vy, hz = gSun.z + vz;
  float hl2 = hx * hx + hy * hy + hz * hz;
  float spec = 0.0F;
  if (hl2 > 1e-8F) {
    float ndh = (nx * hx + ny * hy + nz * hz) / sqrtf(hl2);
    if (ndh > 0.0F) {
      spec = ndh * ndh;
      spec *= spec;
    }
  }
  float ndv = nx * vx + ny * vy + nz * vz;
  float rim = 1.0F - (ndv < 0.0F ? -ndv : ndv);
  if (rim < 0.0F) rim = 0.0F;
  return spec * 26.0F + rim * rim * 18.0F;
}

inline void addGloss(Color& d, float g) {
  d.r += g;
  d.g += g;
  d.b += g * 0.92F;
  if (d.r > 255.0F) d.r = 255.0F;
  if (d.g > 255.0F) d.g = 255.0F;
  if (d.b > 255.0F) d.b = 255.0F;
}

void quadUV(int bi, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const float* uv, const Color& col) {
  B& b = gB[bi];
  if (!b.st || !room(b, 6)) return;
  float nyF;
  float l = lightFNy(p0, p1, p2, nyF);
  Vec4* v = b.v + b.n;
  put(v[0], p0);
  put(v[1], p1);
  put(v[2], p2);
  put(v[3], p0);
  put(v[4], p2);
  put(v[5], p3);
  static const int ix[6] = {0, 1, 2, 0, 2, 3};
  for (int k = 0; k < 6; k++) {
    if (k == 0) setCFlat(b.c + b.n, 6, col, l, nyF);
    Vec4& t = b.st[b.n + k];
    t.x = uv[ix[k] * 2];
    t.y = uv[ix[k] * 2 + 1];
    t.z = 1.0F;
    t.w = 0.0F;
  }
  if (bi == Paint) {
    float ax = p1.x - p0.x, ay = p1.y - p0.y, az = p1.z - p0.z;
    float bx = p2.x - p0.x, by = p2.y - p0.y, bz = p2.z - p0.z;
    float nx = ay * bz - az * by, ny = az * bx - ax * bz, nz = ax * by - ay * bx;
    float l2 = nx * nx + ny * ny + nz * nz;
    if (l2 > 1e-12F) {
      float il = 1.0F / sqrtf(l2);
      nx *= il;
      ny *= il;
      nz *= il;
      float cx = (p0.x + p1.x + p2.x + p3.x) * 0.25F;
      float cy = (p0.y + p1.y + p2.y + p3.y) * 0.25F;
      float cz = (p0.z + p1.z + p2.z + p3.z) * 0.25F;
      if (nx * (gEye.x - cx) + ny * (gEye.y - cy) + nz * (gEye.z - cz) < 0.0F) {
        nx = -nx;
        ny = -ny;
        nz = -nz;
      }
      float g = paintGloss(nx, ny, nz, cx, cy, cz);
      for (int k = 0; k < 6; k++) addGloss(b.c[b.n + k], g);
    }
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
    setC(b.c[b.n + k], col, lightN(n[k]), n[k].y);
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
    setC(b.c[b.n + k], col, l[ix[k]], n[ix[k]].y);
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
    setC(b.c[b.n + k], col, l[ix[k]], n[ix[k]].y);
    if (bi == Paint) addGloss(b.c[b.n + k], paintGloss(n[ix[k]].x, n[ix[k]].y, n[ix[k]].z, p[ix[k]].x, p[ix[k]].y, p[ix[k]].z));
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
__attribute__((unused)) void fogBatch(Vec4* v, Color* c, int n) {  // RACER_MACHINE_FOG only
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
  // One fog value per triangle (its centroid): machine triangles are small
  // against the fog range, and flat faces share one colour anyway.
  for (int i = 0; i + 2 < n; i += 3) {
    float dx = (v[i].x + v[i + 1].x + v[i + 2].x) * (1.0F / 3.0F) - e.x;
    float dy = (v[i].y + v[i + 1].y + v[i + 2].y) * (1.0F / 3.0F) - e.y;
    float dz = (v[i].z + v[i + 1].z + v[i + 2].z) * (1.0F / 3.0F) - e.z;
    float d2 = dx * dx + dy * dy + dz * dz;
    if (d2 <= start2) continue;
    float f = Sky::fogAmount(sqrtf(d2)) * 0.85F;
    for (int k = 0; k < 3; k++) {
      c[i + k].r += (hr - c[i + k].r) * f;
      c[i + k].g += (hg - c[i + k].g) * f;
      c[i + k].b += (hb - c[i + k].b) * f;
    }
  }
}
}  // namespace


#ifndef RACER_NO_SKY
// V3 sky through StaPip (the raw GIF PATH3 sky hung the GS: black screen).
// A camera-centred sky dome: elevation bands, sun disc and glow on the
// lighting sun, scrolling cloud banks, and two mountain silhouette rings.
// Drawn first, far behind the terrain, so later geometry covers it.
namespace {
struct SC {
  float r, g, b, a;
};
const SC kSZenith = {42.0F, 86.0F, 178.0F, 128.0F};
const SC kSMid = {108.0F, 154.0F, 220.0F, 128.0F};
const SC kSHaze = {206.0F, 214.0F, 232.0F, 128.0F};
const SC kSBelow = {200.0F, 208.0F, 226.0F, 128.0F};
const SC kSWarm = {236.0F, 214.0F, 186.0F, 128.0F};
const SC kSFarM = {146.0F, 162.0F, 202.0F, 128.0F};
const SC kSNearM = {104.0F, 118.0F, 162.0F, 128.0F};
const SC kSSnow = {236.0F, 240.0F, 250.0F, 128.0F};
inline SC mixSC(const SC& a, const SC& b, float t) {
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return {a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t};
}
inline Color colSC(const SC& c) { return Color(c.r, c.g, c.b, c.a); }

struct SkyCam {
  float e[3], f[3], r[3], u[3];
  float tanY, tanX;
};
float gSkyK = 1.0F;  // layer depth scale: later layers sit nearer (no z-fighting)
void skyQuad(B& b, const V3& p0, const V3& p1, const V3& p2, const V3& p3, const SC& c0, const SC& c1, const SC& c2,
             const SC& c3) {
  if (!room(b, 6)) return;
  const V3* p[6] = {&p0, &p1, &p2, &p0, &p2, &p3};
  const SC* c[6] = {&c0, &c1, &c2, &c0, &c2, &c3};
  for (int k = 0; k < 6; k++) {
    put(b.v[b.n], *p[k]);
    Color& d = b.c[b.n];
    d.r = c[k]->r;
    d.g = c[k]->g;
    d.b = c[k]->b;
    d.a = c[k]->a;
    b.n++;
  }
}
void skyTri(B& b, const V3& p0, const V3& p1, const V3& p2, const SC& c0, const SC& c1, const SC& c2) {
  if (!room(b, 3)) return;
  const V3* p[3] = {&p0, &p1, &p2};
  const SC* c[3] = {&c0, &c1, &c2};
  for (int k = 0; k < 3; k++) {
    put(b.v[b.n], *p[k]);
    Color& d = b.c[b.n];
    d.r = c[k]->r;
    d.g = c[k]->g;
    d.b = c[k]->b;
    d.a = c[k]->a;
    b.n++;
  }
}

constexpr float kSkyR = 5200.0F;

float skyRidge(float az, float seed) {
  float v = 0.50F + 0.22F * sinf(az * 3.0F + seed) + 0.14F * sinf(az * 7.0F + seed * 2.3F) +
            0.08F * sinf(az * 13.0F + seed * 0.7F) + 0.05F * sinf(az * 29.0F + seed * 1.9F);
  v = v * v * 1.25F;
  if (v > 1.0F) v = 1.0F;
  if (v < 0.04F) v = 0.04F;
  return v;
}

inline V3 skySph(const SkyCam& c, float az, float el, float R) {
  float ce = cosf(el), se = sinf(el);
  R *= gSkyK;
  return V3(c.e[0] + sinf(az) * ce * R, c.e[1] + se * R, c.e[2] + cosf(az) * ce * R);
}

SC skyAir(const SC& base, float az, float el, float sunAz) {
  float w = cosf(az - sunAz);
  if (w < 0.0F) w = 0.0F;
  w = w * w;
  float horizon = 1.0F - el * 1.35F;
  if (horizon < 0.0F) horizon = 0.0F;
  if (horizon > 1.0F) horizon = 1.0F;
  return mixSC(base, kSWarm, w * horizon * 0.42F);
}

void skyDomeBand(B& b, const SkyCam& c, float el0, float el1, const SC& c0, const SC& c1, float R, float sunAz) {
  const int N = 24;
  for (int i = 0; i < N; i++) {
    float az0 = 6.2831853F * static_cast<float>(i) / static_cast<float>(N);
    float az1 = 6.2831853F * static_cast<float>(i + 1) / static_cast<float>(N);
    SC a0 = skyAir(c0, az0, el0, sunAz), a1 = skyAir(c0, az1, el0, sunAz);
    SC b0 = skyAir(c1, az0, el1, sunAz), b1 = skyAir(c1, az1, el1, sunAz);
    skyQuad(b, skySph(c, az0, el0, R), skySph(c, az1, el0, R), skySph(c, az1, el1, R), skySph(c, az0, el1, R), a0, a1, b1,
            b0);
  }
}

void skyZenith(B& b, const SkyCam& c, float el, float R, float sunAz) {
  const int N = 24;
  V3 pole = skySph(c, 0.0F, 1.5707963F, R);
  SC pc = skyAir(kSZenith, sunAz, 1.5707963F, sunAz);
  for (int i = 0; i < N; i++) {
    float az0 = 6.2831853F * static_cast<float>(i) / static_cast<float>(N);
    float az1 = 6.2831853F * static_cast<float>(i + 1) / static_cast<float>(N);
    skyTri(b, pole, skySph(c, az0, el, R), skySph(c, az1, el, R), pc, skyAir(kSZenith, az0, el, sunAz),
           skyAir(kSZenith, az1, el, sunAz));
  }
}

// Mountain ridge heights by world azimuth, tabulated once (radians of
// elevation at the ridge, 0..heightAng).
constexpr int kRidgeN = 512;
float gRidge[2][kRidgeN];
bool gRidgeInit = false;
void initRidges() {
  static const float seed[2] = {1.7F, 4.2F};
  static const float hang[2] = {0.20F, 0.115F};
  for (int r = 0; r < 2; r++)
    for (int i = 0; i < kRidgeN; i++) gRidge[r][i] = skyRidge(6.2831853F * i / kRidgeN, seed[r]) * tanf(hang[r]);
  gRidgeInit = true;
}
inline float ridgeAt(int r, float az) {
  float u = az * (kRidgeN / 6.2831853F);
  int i = static_cast<int>(floorf(u));
  float t = u - static_cast<float>(i);
  i %= kRidgeN;
  if (i < 0) i += kRidgeN;
  int j = (i + 1) % kRidgeN;
  return gRidge[r][i] + (gRidge[r][j] - gRidge[r][i]) * t;
}
void skyMtnRing(B& b, const SkyCam& c, int range, const SC& body, float hazeMix, float R, float sunAz) {
  const int N = 48;
  const float hmax = range == 0 ? tanf(0.20F) : tanf(0.115F);
  SC top = mixSC(body, kSHaze, hazeMix);
  SC foot = mixSC(body, kSHaze, hazeMix + 0.6F);
  const float elBase = range == 0 ? -0.035F : -0.22F;
  const float elSnow = atanf(0.6F * hmax);
  for (int i = 0; i < N; i++) {
    float az0 = 6.2831853F * static_cast<float>(i) / static_cast<float>(N);
    float az1 = 6.2831853F * static_cast<float>(i + 1) / static_cast<float>(N);
    float h0 = ridgeAt(range, az0), h1 = ridgeAt(range, az1);
    float e0 = atanf(h0), e1 = atanf(h1);
    float lit0 = 0.5F + 0.5F * cosf(az0 - sunAz);
    float lit1 = 0.5F + 0.5F * cosf(az1 - sunAz);
    SC t0 = mixSC(top, kSSnow, lit0 * 0.12F * (1.0F - hazeMix));
    SC t1 = mixSC(top, kSSnow, lit1 * 0.12F * (1.0F - hazeMix));
    float rel0 = h0 / hmax, rel1 = h1 / hmax;
    if (rel0 > 0.6F) t0 = mixSC(t0, kSSnow, (rel0 - 0.6F) * 2.2F * (1.0F - hazeMix));
    if (rel1 > 0.6F) t1 = mixSC(t1, kSSnow, (rel1 - 0.6F) * 2.2F * (1.0F - hazeMix));
    float s0 = e0 < elSnow ? e0 : elSnow;
    float s1 = e1 < elSnow ? e1 : elSnow;
    const bool cap = e0 > s0 || e1 > s1;
    skyQuad(b, skySph(c, az0, elBase, R), skySph(c, az1, elBase, R), skySph(c, az1, s1, R), skySph(c, az0, s0, R), foot,
            foot, cap ? top : t1, cap ? top : t0);
    if (cap) {
      skyQuad(b, skySph(c, az0, s0, R), skySph(c, az1, s1, R), skySph(c, az1, e1, R), skySph(c, az0, e0, R), top, top, t1,
              t0);
    }
  }
}

void skySphDisc(B& b, const SkyCam& c, float az, float el, float ang, const SC& centre, const SC& edge, float R, int n) {
  V3 pc = skySph(c, az, el, R);
  float ce = cosf(el);
  for (int i = 0; i < n; i++) {
    float a0 = 6.2831853F * static_cast<float>(i) / static_cast<float>(n);
    float a1 = 6.2831853F * static_cast<float>(i + 1) / static_cast<float>(n);
    float az0 = az + cosf(a0) * ang / (ce > 0.15F ? ce : 0.15F);
    float el0 = el + sinf(a0) * ang;
    float az1 = az + cosf(a1) * ang / (ce > 0.15F ? ce : 0.15F);
    float el1 = el + sinf(a1) * ang;
    skyTri(b, pc, skySph(c, az0, el0, R), skySph(c, az1, el1, R), centre, edge, edge);
  }
}

// Low-poly cloud bank on the sky sphere: flat-ish bottom, lumpy top.
void skySphBank(B& b, const SkyCam& c, float az, float el, float wAng, float hAng, float R) {
  static const float px[12] = {-1.00F, -0.62F, -0.30F, 0.05F, 0.38F, 0.72F, 1.00F, 0.80F, 0.30F, -0.25F, -0.75F, -0.95F};
  static const float py[12] = {-0.30F, -0.40F, -0.36F, -0.42F, -0.38F, -0.40F, -0.25F, 0.40F, 1.00F, 0.62F, 0.85F, 0.22F};
  static const SC top = {255.0F, 255.0F, 255.0F, 128.0F};
  static const SC mid = {240.0F, 244.0F, 252.0F, 128.0F};
  static const SC bot = {196.0F, 208.0F, 232.0F, 128.0F};
  float ce = cosf(el);
  if (ce < 0.15F) ce = 0.15F;
  V3 pv[12];
  for (int i = 0; i < 12; i++) pv[i] = skySph(c, az + px[i] * wAng / ce, el + py[i] * hAng, R);
  V3 m = skySph(c, az, el + 0.1F * hAng, R);
  for (int i = 0; i < 12; i++) {
    int j = (i + 1) % 12;
    skyTri(b, m, pv[i], pv[j], mid, py[i] < 0.0F ? bot : top, py[j] < 0.0F ? bot : top);
  }
}

int gSkyS[2] = {0, 0}, gSkyE[2] = {0, 0};

constexpr int kSkyStaticMax = 2400;
Vec4 gSkyStaticV[kSkyStaticMax];
Color gSkyStaticC[kSkyStaticMax];
int gSkyStaticN = 0;
bool gSkyStaticReady = false;

void initStaticSky() {
  if (!gRidgeInit) initRidges();
  const float sunAz = atan2f(Sky::kSunX, Sky::kSunZ);
  const float sunEl = asinf(Sky::kSunY > 1.0F ? 1.0F : Sky::kSunY);
  SkyCam c{};
  B tmp{};
  tmp.v = gSkyStaticV;
  tmp.c = gSkyStaticC;
  tmp.st = nullptr;
  tmp.n = 0;
  tmp.cap = kSkyStaticMax;
  gSkyK = 1.0F;
  skyDomeBand(tmp, c, -0.28F, 0.00F, kSBelow, kSHaze, kSkyR, sunAz);
  skyDomeBand(tmp, c, 0.00F, 0.22F, kSHaze, kSMid, kSkyR, sunAz);
  skyDomeBand(tmp, c, 0.22F, 0.62F, kSMid, kSZenith, kSkyR, sunAz);
  skyDomeBand(tmp, c, 0.62F, 1.15F, kSZenith, kSZenith, kSkyR, sunAz);
  skyZenith(tmp, c, 1.15F, kSkyR, sunAz);
  gSkyK = 0.93F;
  {
    SC halo = {214.0F, 222.0F, 240.0F, 128.0F};
    SC mid = {244.0F, 232.0F, 196.0F, 128.0F};
    SC core = {255.0F, 250.0F, 222.0F, 128.0F};
    skySphDisc(tmp, c, sunAz, sunEl, 0.18F, mid, halo, kSkyR, 18);
    skySphDisc(tmp, c, sunAz, sunEl, 0.075F, core, mid, kSkyR, 16);
    skySphDisc(tmp, c, sunAz, sunEl, 0.030F, core, core, kSkyR, 16);
  }
  gSkyK = 0.90F;
  skyMtnRing(tmp, c, 0, kSFarM, 0.40F, kSkyR, sunAz);
  gSkyK = 0.86F;
  skyMtnRing(tmp, c, 1, kSNearM, 0.08F, kSkyR, sunAz);
  gSkyK = 1.0F;
  gSkyStaticN = tmp.n;
  gSkyStaticReady = true;
}

void buildSky() {
  gSkyS[0] = gSkyE[0] = gB[Body].n;
  gSkyS[1] = gSkyE[1] = gB[Shadow].n;
  Vec4 eye, look;
  if (!Sky::cameraState(eye, look)) return;
  SkyCam c;
  c.e[0] = eye.x;
  c.e[1] = eye.y;
  c.e[2] = eye.z;
  float fx = look.x - eye.x, fy = look.y - eye.y, fz = look.z - eye.z;
  float fl = sqrtf(fx * fx + fy * fy + fz * fz);
  if (fl < 1e-4F) return;
  c.f[0] = fx / fl;
  c.f[1] = fy / fl;
  c.f[2] = fz / fl;
  c.r[0] = 1.0F;
  c.r[1] = 0.0F;
  c.r[2] = 0.0F;
  c.u[0] = 0.0F;
  c.u[1] = 1.0F;
  c.u[2] = 0.0F;
  c.tanY = 0.6009F;  // tan(31 deg), fov 62
  c.tanX = c.tanY * (512.0F / 448.0F);
  if (!gSkyStaticReady) initStaticSky();
  B& bb = gB[Body];
  if (room(bb, gSkyStaticN)) {
    const float ex = eye.x, ey = eye.y, ez = eye.z;
    Vec4* dv = bb.v + bb.n;
    Color* dc = bb.c + bb.n;
    for (int i = 0; i < gSkyStaticN; i++) {
      const Vec4& sv = gSkyStaticV[i];
      dv[i].x = sv.x + ex;
      dv[i].y = sv.y + ey;
      dv[i].z = sv.z + ez;
      dv[i].w = 1.0F;
      dc[i] = gSkyStaticC[i];
    }
    bb.n += gSkyStaticN;
  }
  gSkyK = 0.96F;
  // Cloud banks: world azimuth, scrolling slowly so the sky is not frozen.
  {
    static const float caz[8] = {0.3F, 1.2F, 2.1F, 2.9F, 3.8F, 4.7F, 5.5F, 0.85F};
    static const float cel[8] = {0.33F, 0.27F, 0.38F, 0.30F, 0.36F, 0.28F, 0.41F, 0.52F};
    static const float cw[8] = {0.22F, 0.15F, 0.26F, 0.17F, 0.24F, 0.16F, 0.20F, 0.13F};
    const float t = Sky::skyTime();
    for (int i = 0; i < 8; i++) {
      float az = caz[i] + t * (i < 7 ? 0.018F : 0.011F);
      float dx = sinf(az) * cosf(cel[i]), dy = sinf(cel[i]), dz = cosf(az) * cosf(cel[i]);
      if (dx * c.f[0] + dy * c.f[1] + dz * c.f[2] < -0.15F) continue;
      skySphBank(bb, c, az, cel[i], cw[i], cw[i] * 0.30F, kSkyR);
      skySphBank(bb, c, az + 0.45F * cw[i], cel[i] + 0.25F * cw[i] * 0.30F, cw[i] * 0.55F, cw[i] * 0.24F, kSkyR);
    }
  }
  gSkyK = 1.0F;
  gSkyE[0] = bb.n;
  gSkyE[1] = gB[Shadow].n;
}
}  // namespace
#endif

void drawAll(Tyra::StaticPipeline* stapip) {
  unsigned t0 = cyc();
  gTris = 0;
  int total = 0;
  for (int i = 0; i < kBatches; i++) total += gB[i].n;
#ifdef RACER_NO_SKY
  if (!gInit || total == 0) {
    gCyc = cyc() - t0;
    return;
  }
#else
  if (!gInit) {
    gCyc = cyc() - t0;
    return;
  }
#endif
  gNearCut = 0;
  if (gClipOn && gActValid) {
    for (int i = 0; i < kBatches; i++) {
      if (gActE[i] > gActS[i]) nearClipBatch(gB[i], gActS[i], gActE[i]);
    }
  }
  // The ground (and lines) chains must be done before StaPip's programs go
  // back into VU1 micro memory over theirs.
#ifndef RACER_NO_SKY
  unsigned skyB0 = cyc();
  {
    PROF_SCOPE("sky");
    buildSky();  // appended after the machines, drawn first (depth farther than everything)
  }
  gSkyBuildC += cyc() - skyB0;
#endif
  tyra_prof_wait_vif1();
  stapip->core.reinitVU1Programs();
#ifndef RACER_NO_SKY
  // Sky first: opaque gradient + mountains (Body range), then blended sun
  // glow and clouds (Shadow range). Depth test stays standard: the sky is
  // far behind the terrain, so anything drawn later wins.
  unsigned skyR0 = cyc();
  {
    PROF_SCOPE("sky");
    for (int q = 0; q < 2; q++) {
      B& b = gB[q == 0 ? Body : Shadow];
      int s0 = gSkyS[q], n = gSkyE[q] - gSkyS[q];
      if (n <= 0) continue;
      Gfx::syncRange(b.v + s0, sizeof(Vec4) * n);
      Gfx::syncRange(b.c + s0, sizeof(Color) * n);
      Vec4* sv = b.bag.vertices;
      const Color* sc = b.color.many;
      b.bag.vertices = b.v + s0;
      b.color.many = b.c + s0;
      b.bag.count = static_cast<u32>(n);
      stapip->core.render(&b.bag);
      b.bag.vertices = sv;
      b.color.many = sc;
    }
  }
  gSkyRenderC += cyc() - skyR0;
#endif
  // Shadow first (blended over the ground), then the machine.
  const int order[kBatches] = {Shadow, Body, Tread, Paint};
  for (int k = 0; k < kBatches; k++) {
    B& b = gB[order[k]];
    int bn = b.n;
#ifndef RACER_NO_SKY
    if (order[k] == Body) bn = gSkyS[0];
    if (order[k] == Shadow) bn = gSkyS[1];
#endif
    if (bn <= 0) continue;
#ifdef RACER_MACHINE_FOG
    // Off by default (-DRACER_MACHINE_FOG): it was ~2.8 ms of the slow-frame
    // flush in the dozer away test (35 -> ~250 slow frames on its own).
    // V3 distance fog for machines: fade vertex colours toward the haze by
    // distance from the camera (StaPip writes no GS fog F). Only batches
    // that reach past the fog start pay for it; the batch is rebuilt or
    // recopied from the cache every frame, so this never accumulates.
    {
      unsigned f0 = cyc();
      if (order[k] != Shadow) fogBatch(b.v, b.c, bn);
      gFogC += cyc() - f0;
    }
#endif
    Gfx::syncRange(b.v, sizeof(Vec4) * bn);
    Gfx::syncRange(b.c, sizeof(Color) * bn);
    if (b.st) Gfx::syncRange(b.st, sizeof(Vec4) * bn);
    b.bag.count = static_cast<u32>(bn);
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
#if RACER_WEATHER_SNOW
  Weather::updateAndDraw(stapip);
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
#if defined(RACER_TEST_DOZER) || defined(RACER_SKY_PROF)
  gDrawAllC += gCyc;
  if (++gProfN == 240) {
    const float k = 1000.0F / 294912000.0F / 240.0F;
    printf("SKYPROF avg ms/frame: skyBuild=%.3f skyRender=%.3f machineFog=%.3f shadeRGB=%.3f(%u calls) drawAll=%.3f build(last)=%.3f\n",
           gSkyBuildC * k, gSkyRenderC * k, gFogC * k, gLightC * k, static_cast<unsigned>(gLightN / 240), gDrawAllC * k, gBuild * 1000.0F / 294912000.0F);
    gProfN = 0;
    gSkyBuildC = gSkyRenderC = gFogC = gDrawAllC = gLightC = 0;
    gLightN = 0;
  }
#endif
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
