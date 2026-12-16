#include "racer_terrain_tex.hpp"

#include <malloc.h>
#include <math.h>

#include "racer_terrain_tex_data.hpp"
#include "racer_terrain.hpp"
#include "racer_hf.hpp"

namespace Racer {
namespace TerrainTex {
namespace {

using namespace TerrainTexData;
using Tyra::Vec4;
using Tyra::Color;

Tyra::Texture* gTex[Count] = {nullptr, nullptr, nullptr, nullptr, nullptr};
bool gInit = false;
Tyra::RendererCore* gCore = nullptr;
// Snow CLUT rescaled to mean ~128 per channel (CSM1 order kept).
alignas(128) unsigned char gSnowModClut[1024];
Tyra::Texture* gSnowMod = nullptr;


Tyra::Texture* makeTex(const unsigned char* idx, const unsigned char* clut, int size) {
  Tyra::TextureBuilderData d;
  d.width = size;
  d.height = size;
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

const float kMean[Count][3] = {
    {226.0F, 220.0F, 236.0F},  // Snow (today's kSnowR/G/B)
    {202.0F, 200.0F, 220.0F},  // DugSnow
    {128.0F, 98.0F, 78.0F},    // Dirt (today's MatSoil colour)
    {118.0F, 116.0F, 128.0F},  // Rock (today's MatRock colour)
    {128.0F, 128.0F, 128.0F},  // Detail
};

inline float sat(float v) { return v < 0.0F ? 0.0F : (v > 1.0F ? 1.0F : v); }
inline float smooth(float e0, float e1, float x) {
  float t = sat((x - e0) / (e1 - e0));
  return t * t * (3.0F - 2.0F * t);
}

}  // namespace

void bindCore(Tyra::RendererCore* core) { gCore = core; }

float uvScale() { return 1.0F / kTileUnits; }

namespace {
void unswizzle(unsigned char* t4) {
  for (int i = 0; i < 256; i++)
    if ((i & 0x18) == 8)
      for (int k = 0; k < 4; k++) {
        unsigned char t = t4[i * 4 + k];
        t4[i * 4 + k] = t4[(i + 8) * 4 + k];
        t4[(i + 8) * 4 + k] = t;
      }
}
}  // namespace

void init() {
  if (gInit) return;
  {
    unsigned char tmp[1024];
    for (int i = 0; i < 1024; i++) tmp[i] = kTTSnowClut[i];
    unswizzle(tmp);
    for (int i = 0; i < 256; i++)
      for (int k = 0; k < 3; k++) {
        float v = 128.0F + (tmp[i * 4 + k] * 128.0F / kMean[Snow][k] - 128.0F) * 2.0F;
        v = v < 0.0F ? 0.0F : (v > 255.0F ? 255.0F : v);
        tmp[i * 4 + k] = static_cast<unsigned char>(v + 0.5F);
      }
    unswizzle(tmp);
    for (int i = 0; i < 1024; i++) gSnowModClut[i] = tmp[i];
    gSnowMod = makeTex(kTTSnowIdx, gSnowModClut, 128);
  }
  gTex[Snow] = makeTex(kTTSnowIdx, kTTSnowClut, 128);
  gTex[DugSnow] = makeTex(kTTDugSnowIdx, kTTDugSnowClut, 128);
  gTex[Dirt] = makeTex(kTTDirtIdx, kTTDirtClut, 128);
  gTex[Rock] = makeTex(kTTRockIdx, kTTRockClut, 128);
  gTex[Detail] = makeTex(kTTDetailIdx, kTTDetailClut, 64);
  gInit = true;
}

Tyra::Texture* texture(Id id) {
  if (!gInit) init();
  return gTex[id];
}

unsigned vramBytes() {
  // 4 x 128x128 8-bit = 4 x 16384; detail 64x64 in a 128x64 page = 8192;
  // 5 CLUTs x 1024.
  return 4u * 16384u + 8192u + 5u * 1024u;
}

void uv(float worldX, float worldZ, float tileUnits, float* u, float* v) {
  float inv = 1.0F / tileUnits;
  *u = worldX * inv;
  *v = worldZ * inv;
}

void wallUv(float worldX, float worldY, float worldZ, float nx, float nz,
            float tileUnits, float* u, float* v) {
  float inv = 1.0F / tileUnits;
  *u = (fabsf(nx) > fabsf(nz) ? worldZ : worldX) * inv;
  *v = -worldY * inv;
}

float wrapUv(float t, float anchorTiles) { return t - floorf(anchorTiles); }

Weights weights(unsigned char mat, unsigned char flags, bool edited,
                float cutDepth, float slope, bool natural) {
  Weights w = {1.0F, 0.0F, 0.0F, 0.0F};
  if (mat == Terrain::MatSoil || mat == Terrain::MatRubble) {
    w.snow = 0.0F;
    w.dirt = 1.0F;
    return w;
  }
  if (mat == Terrain::MatRock) {
    w.snow = 0.0F;
    w.rock = 1.0F;
    return w;
  }
  // Snow. Untouched steep faces show rock, same thresholds as litColor.
  if (natural && !edited) {
    float t = sat((slope - 0.75F) * 2.5F);
    w.snow = 1.0F - t;
    w.rock = t;
    return w;
  }
  // Edited snow: disturbed / packed flags give dug snow; a deeper cut
  // reaches packed snow and then the dirt under it.
  float dug = (flags & 3) ? 1.0F : 0.0F;
  if (edited && dug < 0.6F) dug = 0.6F;
  dug = sat(dug + smooth(0.15F, 0.6F, cutDepth) * 0.5F);
  float dirt = smooth(0.8F, 1.8F, cutDepth);  // ~0.65-1.5 m down
  w.dirt = dirt;
  w.dug = (1.0F - dirt) * dug;
  w.snow = (1.0F - dirt) * (1.0F - dug);
  return w;
}

Id dominant(const Weights& w) {
  Id best = Snow;
  float bw = w.snow;
  if (w.dug > bw) { best = DugSnow; bw = w.dug; }
  if (w.dirt > bw) { best = Dirt; bw = w.dirt; }
  if (w.rock > bw) { best = Rock; bw = w.rock; }
  return best;
}

void meanColor(Id id, float* r, float* g, float* b) {
  *r = kMean[id][0];
  *g = kMean[id][1];
  *b = kMean[id][2];
}

Color vertexColor(const Weights& w, Id pass, float lightR, float lightG,
                  float lightB) {
  float mr = w.snow * kMean[Snow][0] + w.dug * kMean[DugSnow][0] +
             w.dirt * kMean[Dirt][0] + w.rock * kMean[Rock][0];
  float mg = w.snow * kMean[Snow][1] + w.dug * kMean[DugSnow][1] +
             w.dirt * kMean[Dirt][1] + w.rock * kMean[Rock][1];
  float mb = w.snow * kMean[Snow][2] + w.dug * kMean[DugSnow][2] +
             w.dirt * kMean[Dirt][2] + w.rock * kMean[Rock][2];
  const float k = 128.0F / 255.0F;
  float r = lightR * k * mr / kMean[pass][0];
  float g = lightG * k * mg / kMean[pass][1];
  float b = lightB * k * mb / kMean[pass][2];
  return Color(r > 255.0F ? 255.0F : r, g > 255.0F ? 255.0F : g,
               b > 255.0F ? 255.0F : b, 128.0F);
}

float detailFade(float d) {
  // Full detail inside 12 units, gone by 40.
  return 1.0F - smooth(12.0F, 40.0F, d);
}

Tyra::RendererCoreTextureBuffers groundBuffers() {
  Tyra::RendererCoreTextureBuffers none;
  none.id = 0;
  none.core = nullptr;
  none.clut = nullptr;
  if (!gCore) return none;
  init();
  return gCore->texture.useTexture(gSnowMod);
}

#ifdef RACER_V2_TEXDEMO
namespace {


constexpr int kDemoVerts = 5 * 6;
Vec4* gDV = nullptr;
Vec4* gDST = nullptr;
Color* gDC = nullptr;
Tyra::M4x4 gDModel;
bool gDInit = false;

}  // namespace

void drawDemo(Tyra::StaticPipeline* stapip, const Vec4& camPos, const Vec4& camLook) {
  if (!stapip) return;
  init();
  if (!gDInit) {
    gDV = static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kDemoVerts));
    gDST = static_cast<Vec4*>(memalign(128, sizeof(Vec4) * kDemoVerts));
    gDC = static_cast<Color*>(memalign(128, sizeof(Color) * kDemoVerts));
    gDModel = Tyra::M4x4::Identity;
    gDInit = true;
  }
  float fx = camLook.x - camPos.x, fy = camLook.y - camPos.y, fz = camLook.z - camPos.z;
  float fl = sqrtf(fx * fx + fy * fy + fz * fz);
  if (fl < 1e-4F) return;
  fx /= fl; fy /= fl; fz /= fl;
  // right = f x up
  float rx = -fz, rz = fx;
  float rl = sqrtf(rx * rx + rz * rz);
  if (rl < 1e-4F) { rx = 1.0F; rz = 0.0F; rl = 1.0F; }
  rx /= rl; rz /= rl;
  // up = right x f
  float ux = -rz * fy, uy = rz * fx - rx * fz, uz = rx * fy;
  const float dist = 3.2F, size = 0.62F, gap = 0.06F;
  float cx = camPos.x + fx * dist, cy = camPos.y + fy * dist, cz = camPos.z + fz * dist;
  const Id order[5] = {Snow, DugSnow, Dirt, Rock, Detail};
  const float tiles = 3.0F;  // 3x3 repeats per swatch, shows tiling
  for (int s = 0; s < 5; s++) {
    float off = (static_cast<float>(s) - 2.0F) * (size + gap);
    float ox = cx + rx * off, oy = cy + ux * off, oz = cz + rz * off;
    float hx = rx * size * 0.5F, hy = ux * size * 0.5F, hz = rz * size * 0.5F;
    float vx = ux * size * 0.5F, vy = uy * size * 0.5F, vz = uz * size * 0.5F;
    // corners: 0 = left top, 1 = right top, 2 = right bottom, 3 = left bottom
    Vec4 p[4] = {
        Vec4(ox - hx + vx, oy - hy + vy, oz - hz + vz),
        Vec4(ox + hx + vx, oy + hy + vy, oz + hz + vz),
        Vec4(ox + hx - vx, oy + hy - vy, oz + hz - vz),
        Vec4(ox - hx - vx, oy - hy - vy, oz - hz - vz),
    };
    const float tuv[4][2] = {{0, 0}, {tiles, 0}, {tiles, tiles}, {0, tiles}};
    const int ix[6] = {0, 1, 2, 0, 2, 3};
    for (int k = 0; k < 6; k++) {
      int i = s * 6 + k;
      gDV[i] = p[ix[k]];
      gDST[i] = Vec4(tuv[ix[k]][0], tuv[ix[k]][1], 1.0F, 0.0F);
      gDC[i] = Color(128.0F, 128.0F, 128.0F, 128.0F);
    }
  }
  Tyra::StaPipInfoBag info;
  info.model = &gDModel;
  info.shadingType = Tyra::TyraShadingFlat;
  info.textureMappingType = Tyra::TyraLinear;
  info.blendingEnabled = false;
  info.fullClipChecks = false;
  info.frustumCulling = Tyra::PipelineInfoBagFrustumCulling_None;
  Tyra::StaPipColorBag color;
  color.single = nullptr;
  Tyra::StaPipTextureBag tex;
  Tyra::StaPipBag bag;
  bag.info = &info;
  bag.color = &color;
  bag.texture = &tex;
  bag.lighting = nullptr;
  for (int s = 0; s < 5; s++) {
    color.many = gDC + s * 6;
    bag.vertices = gDV + s * 6;
    bag.count = 6;
    tex.texture = gTex[order[s]];
    tex.coordinates = gDST + s * 6;
    stapip->core.render(&bag);
  }
  // Leave VU1 as Solid does: the ground program is re-uploaded next frame.
  Hf::invalidateProgram();
}
#endif

}  // namespace TerrainTex
}  // namespace Racer
