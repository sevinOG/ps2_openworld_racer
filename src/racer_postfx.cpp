#include "racer_postfx.hpp"

#if RACER_POSTFX

#include <dma.h>
#include <draw_tests.h>
#include <gif_tags.h>
#include <gs_gp.h>
#include <kernel.h>
#include <math.h>
#include <packet2.h>
#include <packet2_chain.h>

#include "gfx/racer_sky.hpp"
#include "racer_terrain.hpp"

namespace Racer {
namespace PostFx {
namespace {

constexpr float kScrW = 512.0F, kScrH = 448.0F;
constexpr float kOfsX = 2048.0F - kScrW / 2, kOfsY = 2048.0F - kScrH / 2;
constexpr float kGsScale = 2048.0F;
constexpr unsigned kPktQw = 1024;
// Grade, vignette, glare, and six 8-triangle flare blobs stay well under this.
static_assert(kPktQw >= 512, "postfx packet must hold the worst-case flare");

packet2_t* gPkt = nullptr;
u64* gP = nullptr;
u64* gEnd = nullptr;
bool gReady = false;

struct RGB {
  float r, g, b;
};

inline int clamp8(float v) {
  int i = static_cast<int>(v + 0.5F);
  if (i < 0) return 0;
  if (i > 255) return 255;
  return i;
}

inline u64 rgba(const RGB& c, float a) {
  return (GS_SET_RGBAQ(clamp8(c.r), clamp8(c.g), clamp8(c.b), clamp8(a), 0)) & 0xFFFFFFFFULL;
}

inline u64 xyz(float sx, float sy) {
  int x = static_cast<int>((kOfsX + sx) * 16.0F + 0.5F);
  int y = static_cast<int>((kOfsY + sy) * 16.0F + 0.5F);
  if (x < 0) x = 0;
  if (y < 0) y = 0;
  if (x > 65535) x = 65535;
  if (y > 65535) y = 65535;
  return GS_SET_XYZ(x, y, 0);
}

inline void put(u64 v) {
  if (gP < gEnd) *gP++ = v;
}

void adBegin(int n, bool eop) {
  put(GIF_SET_TAG(n, eop ? 1 : 0, 0, 0, GIF_FLG_PACKED, 1));
  put(GIF_REG_AD);
}
void ad(u64 data, u64 reg) {
  put(data);
  put(reg);
}

void vertsBegin(int nloop) {
  put(GIF_SET_TAG(nloop, 1, 0, 0, GIF_FLG_PACKED, 2));
  put(GIF_REG_RGBAQ | (static_cast<u64>(GIF_REG_XYZ2) << 4));
}
void vert(u64 c, float x, float y) {
  put(c);
  put(xyz(x, y));
}

void prim(int type, bool gouraud) {
  adBegin(1, false);
  ad(GS_SET_PRIM(type, gouraud ? 1 : 0, 0, 0, 1, 0, 0, 0, 0), GS_REG_PRIM);
}

void sprite(float x0, float y0, float x1, float y1, const RGB& c, float a) {
  prim(PRIM_SPRITE, false);
  vertsBegin(2);
  vert(rgba(c, a), x0, y0);
  vert(rgba(c, a), x1, y1);
}

void tri(float x0, float y0, const RGB& c0, float a0, float x1, float y1, const RGB& c1, float a1,
         float x2, float y2, const RGB& c2, float a2) {
  prim(PRIM_TRIANGLE, true);
  vertsBegin(3);
  vert(rgba(c0, a0), x0, y0);
  vert(rgba(c1, a1), x1, y1);
  vert(rgba(c2, a2), x2, y2);
}

// Soft disc: bright centre, transparent rim. Eight fans keep the GIF small.
void blob(float cx, float cy, float rad, const RGB& core, const RGB& rim, float a) {
  if (a < 1.0F || rad < 1.0F) return;
  const int n = 8;
  prim(PRIM_TRIANGLE, true);
  vertsBegin(n * 3);
  for (int i = 0; i < n; i++) {
    float a0 = static_cast<float>(i) * 0.78539816F;
    float a1 = static_cast<float>(i + 1) * 0.78539816F;
    vert(rgba(core, a), cx, cy);
    vert(rgba(rim, 0.0F), cx + cosf(a0) * rad, cy + sinf(a0) * rad);
    vert(rgba(rim, 0.0F), cx + cosf(a1) * rad, cy + sinf(a1) * rad);
  }
}

bool projectSun(const float* m, float& sx, float& sy) {
  float dx = Sky::kSunX, dy = Sky::kSunY, dz = Sky::kSunZ;
  float cx = m[0] * dx + m[4] * dy + m[8] * dz;
  float cy = m[1] * dx + m[5] * dy + m[9] * dz;
  float cw = m[3] * dx + m[7] * dy + m[11] * dz;
  if (cw < 1e-4F) return false;
  sx = kScrW / 2 + cx / cw * kGsScale;
  sy = kScrH / 2 + cy / cw * kGsScale;
  return true;
}

float edgeFade(float sx, float sy) {
  const float m = 72.0F;
  float fx = 1.0F, fy = 1.0F;
  if (sx < 0.0F) fx = 1.0F + sx / m;
  else if (sx > kScrW) fx = 1.0F - (sx - kScrW) / m;
  if (sy < 0.0F) fy = 1.0F + sy / m;
  else if (sy > kScrH) fy = 1.0F - (sy - kScrH) / m;
  if (fx < 0.0F) fx = 0.0F;
  if (fy < 0.0F) fy = 0.0F;
  return fx * fy;
}

// Walk the lighting-sun ray and hide the flare when terrain sits above it.
float sunClear(const Tyra::Vec4& eye) {
  static const float kT[6] = {6.0F, 12.0F, 20.0F, 32.0F, 48.0F, 70.0F};
  float vis = 1.0F;
  for (int i = 0; i < 6; i++) {
    float t = kT[i];
    float y = eye.y + Sky::kSunY * t;
    float h = Terrain::heightAt(eye.x + Sky::kSunX * t, eye.z + Sky::kSunZ * t);
    if (h > y + 0.55F) return 0.0F;
    if (h > y - 0.35F) vis *= 0.45F;
  }
  return vis;
}

void vignette() {
  const RGB ink = {6.0F, 10.0F, 22.0F};
  const float insetX = 78.0F, insetY = 64.0F;
  const float a = 58.0F;
  // Border ring: outer corners dark, inner rectangle clear.
  tri(0, 0, ink, a, kScrW, 0, ink, a, insetX, insetY, ink, 0);
  tri(kScrW, 0, ink, a, kScrW - insetX, insetY, ink, 0, insetX, insetY, ink, 0);
  tri(kScrW, 0, ink, a, kScrW, kScrH, ink, a, kScrW - insetX, kScrH - insetY, ink, 0);
  tri(kScrW, 0, ink, a, kScrW - insetX, kScrH - insetY, ink, 0, kScrW - insetX, insetY, ink, 0);
  tri(kScrW, kScrH, ink, a, 0, kScrH, ink, a, kScrW - insetX, kScrH - insetY, ink, 0);
  tri(0, kScrH, ink, a, insetX, kScrH - insetY, ink, 0, kScrW - insetX, kScrH - insetY, ink, 0);
  tri(0, kScrH, ink, a, 0, 0, ink, a, insetX, insetY, ink, 0);
  tri(0, kScrH, ink, a, insetX, insetY, ink, 0, insetX, kScrH - insetY, ink, 0);
}

}  // namespace

void init() {
  if (gReady) return;
  gPkt = packet2_create(kPktQw, P2_TYPE_NORMAL, P2_MODE_CHAIN, false);
  gReady = gPkt != nullptr;
}

void draw(Tyra::RendererCore* renderer, const Tyra::Vec4& eye, const Tyra::Vec4& look) {
  if (!renderer) return;
  if (!gReady) init();
  if (!gReady) return;

  float fx = look.x - eye.x, fy = look.y - eye.y, fz = look.z - eye.z;
  float fl = sqrtf(fx * fx + fy * fy + fz * fz);
  if (fl < 1e-4F) return;
  fx /= fl;
  fy /= fl;
  fz /= fl;
  float facing = fx * Sky::kSunX + fy * Sky::kSunY + fz * Sky::kSunZ;
  float glare = 0.0F;
  if (facing > 0.28F) {
    glare = (facing - 0.28F) / 0.72F;
    if (glare > 1.0F) glare = 1.0F;
    glare = glare * glare;
  }

  const Tyra::M4x4& vp = renderer->renderer3D.getViewProj();
  const float* m = reinterpret_cast<const float*>(vp.data);
  float sx = 0.0F, sy = 0.0F;
  float flare = 0.0F;
  if (projectSun(m, sx, sy)) flare = edgeFade(sx, sy);
  float clear = sunClear(eye);
  flare *= clear;
  glare *= clear;

  const zbuffer_t& zb = renderer->gs.zBuffer;
  packet2_reset(gPkt, false);
  packet2_chain_open_end(gPkt, 0, 0);
  gP = reinterpret_cast<u64*>(gPkt->next);
  gEnd = gP + (kPktQw - 8) * 2;

  // Depth test off, depth writes off. Same XY offset the 3D path uses.
  adBegin(4, false);
  ad(GS_SET_XYOFFSET(static_cast<int>(kOfsX * 16.0F), static_cast<int>(kOfsY * 16.0F)), GS_REG_XYOFFSET_1);
  ad(GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER, DRAW_DISABLE, DRAW_DISABLE,
                 DRAW_DISABLE, ZTEST_METHOD_ALLPASS),
     GS_REG_TEST);
  ad(GS_SET_ZBUF(zb.address >> 11, zb.zsm, 1), GS_REG_ZBUF);
  ad(0x44, GS_REG_ALPHA_1);  // (Cs-Cd)*As + Cd

  // Mild cool grade: one translucent full-screen quad.
  {
    const RGB cool = {48.0F, 86.0F, 150.0F};
    sprite(0.0F, 0.0F, kScrW, kScrH, cool, 16.0F);
  }

  vignette();

  if (glare > 0.02F) {
    adBegin(1, false);
    ad(0x48, GS_REG_ALPHA_1);  // Cs*As + Cd
    const RGB snow = {255.0F, 246.0F, 220.0F};
    sprite(0.0F, 0.0F, kScrW, kScrH, snow, 18.0F * glare);
  }

  if (flare > 0.02F) {
    adBegin(1, false);
    ad(0x48, GS_REG_ALPHA_1);
    const float cx = kScrW * 0.5F, cy = kScrH * 0.5F;
    const float dx = cx - sx, dy = cy - sy;
    const RGB warm = {255.0F, 236.0F, 196.0F};
    const RGB gold = {255.0F, 214.0F, 150.0F};
    const RGB ice = {186.0F, 214.0F, 255.0F};
    const RGB rimW = {255.0F, 220.0F, 170.0F};
    const RGB rimI = {140.0F, 180.0F, 240.0F};
    blob(sx, sy, 34.0F, warm, rimW, 46.0F * flare);
    blob(sx + dx * 0.38F, sy + dy * 0.38F, 16.0F, gold, rimW, 28.0F * flare);
    blob(sx + dx * 0.62F, sy + dy * 0.62F, 22.0F, ice, rimI, 22.0F * flare);
    blob(sx + dx * 1.05F, sy + dy * 1.05F, 12.0F, gold, rimW, 20.0F * flare);
    blob(sx + dx * 1.38F, sy + dy * 1.38F, 28.0F, ice, rimI, 16.0F * flare);
    blob(sx + dx * 1.72F, sy + dy * 1.72F, 10.0F, warm, rimW, 18.0F * flare);
  }

  adBegin(3, true);
  ad(GS_SET_ZBUF(zb.address >> 11, zb.zsm, zb.mask), GS_REG_ZBUF);
  ad(GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER, DRAW_DISABLE, DRAW_DISABLE,
                 DRAW_ENABLE, zb.method),
     GS_REG_TEST);
  ad(0x44, GS_REG_ALPHA_1);

  unsigned qw = static_cast<unsigned>(gP - reinterpret_cast<u64*>(gPkt->base)) / 2;
  packet2_update(gPkt, reinterpret_cast<qword_t*>(gP));
  packet2_chain_close_tag(gPkt);
  u8* b = reinterpret_cast<u8*>(gPkt->base);
  SyncDCache(b, b + qw * 16);
  dma_channel_wait(DMA_CHANNEL_GIF, 0);
  dma_channel_send_packet2(gPkt, DMA_CHANNEL_GIF, true);
  dma_channel_wait(DMA_CHANNEL_GIF, 0);
}

}  // namespace PostFx
}  // namespace Racer

#else

namespace Racer {
namespace PostFx {
void init() {}
void draw(Tyra::RendererCore*, const Tyra::Vec4&, const Tyra::Vec4&) {}
}  // namespace PostFx
}  // namespace Racer

#endif
