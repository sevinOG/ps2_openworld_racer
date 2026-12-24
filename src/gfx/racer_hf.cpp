#include "racer_hf.hpp"

#include <new>
#include <math.h>
#include <kernel.h>
#include <packet2.h>
#include <packet2_chain.h>
#include <packet2_utils.h>
#include <stdio.h>

#include "debug/debug.hpp"
#include "debug/tyra_prof.hpp"
#include "racer_gfx.hpp"
#include "racer_sky.hpp"
#include "racer_terrain_tex.hpp"
#include "racer_terrain.hpp"
#include <draw_types.h>

// Same objects the assembler emits for .name RacerHfVU1 / VU1DrawFinish.
extern u32 RacerHfVU1_CodeStart __attribute__((section(".vudata")));
extern u32 RacerHfVU1_CodeEnd __attribute__((section(".vudata")));
extern u32 VU1DrawFinish_CodeStart __attribute__((section(".vudata")));
extern u32 VU1DrawFinish_CodeEnd __attribute__((section(".vudata")));

namespace Racer {
namespace Hf {
namespace {

void trap(const char* what, unsigned used, unsigned cap) {
  printf("ASSERT hf chain %s used=%u cap=%u\n", what, used, cap);
  for (;;) {
  }
}

}  // namespace

int sendReject(const Tyra::M4x4& mvp, unsigned zMethod, Batch* batches,
               int nBatches, unsigned progQuad, unsigned progTri,
               unsigned maxQuad, unsigned maxTri) {
  // Fine patches, detail, and the ring/outer tiles.
  void* list[64];
  int nlist = 0;
  int rebuilt = 0;
  if (nBatches < 0 || nBatches > 64) trap("batches", static_cast<unsigned>(nBatches), 64);
  for (int i = 0; i < nBatches; i++) {
    Batch& b = batches[i];
    if (b.count == 0) continue;
    bool quads = b.quads;
    rebuilt += Gfx::chainUpdate(b.chain, b.verts, b.colors, b.count, b.reserve, quads,
                                quads ? progQuad : progTri, quads ? maxQuad : maxTri,
                                b.dirty ? *b.dirty : true);
    if (b.dirty) *b.dirty = false;
    if (nlist >= 64) trap("list", static_cast<unsigned>(nlist), 64);
    list[nlist++] = *b.chain;
  }
  if (nlist > 0) Gfx::sendFrame(mvp, zMethod, list, nlist);
  return rebuilt;
}

// VU data layout. The microprogram uses the same numbers.
constexpr u32 kScale = 4;
constexpr u32 kPrimStrip = 5;
constexpr u32 kPrimFan = 6;
constexpr u32 kHeader = 16;
constexpr u32 kPlanes = 20;
constexpr u32 kTestPkt = 27;
constexpr u32 kGuard = 29;
// x/w = 1 maps to GS x = 4096, which wraps the 12.4 coordinate to 0, so the
// x/y clip planes sit 0.4% inside the GS range.
constexpr float kGuardIn = 0.996F;
constexpr u32 kPos = 32;
constexpr unsigned kGridN = 289;
constexpr u32 kMask = 760;
constexpr unsigned kProg = 0;

struct Chain {
  packet2_t* pkt;
  unsigned capQw;
  unsigned built;
  // V2: tinted copy of the mesh colours (DMA reads it, so it lives with the chain).
  Tyra::Color* tint;
  unsigned tintCap;
  // Distance-fog copy. REF DMA reads this every frame after the EE fade.
  Tyra::Color* fog;
  unsigned fogCap;
  float fogEyeX, fogEyeY, fogEyeZ;
  unsigned fogCount;
  bool fogValid;
  float fogMinX, fogMaxX, fogMinY, fogMaxY, fogMinZ, fogMaxZ;
  bool fogAabbValid;
  bool fogIdentity;
  bool fogHitsLake;
  unsigned fogFrame;
};

unsigned gHfFrame = 0;
int gFogBudget = 0;

unsigned progWords(u32* start, u32* end) {
  unsigned count = static_cast<unsigned>(end - start) / 2;
  if (count & 1) count++;
  return count;
}

void syncPacket(packet2_t* packet) {
  unsigned bytes = packet2_get_qw_count(packet) << 4;
  if (bytes == 0) return;
  u8* b = reinterpret_cast<u8*>(packet->base);
  SyncDCache(b, b + bytes - 1);
}

void refUnpack(packet2_t* packet, u32 addr, void* data, unsigned qwords) {
  auto* bytes = static_cast<unsigned char*>(data);
  unsigned done = 0;
  while (done < qwords) {
    unsigned n = qwords - done;
    if (n > 128) n = 128;
    packet2_utils_vu_add_unpack_data(packet, addr + done,
                                     reinterpret_cast<Tyra::Vec4*>(bytes + done * 16), n, false);
    done += n;
  }
}

void addHeader(packet2_t* packet, unsigned mode, unsigned count) {
  packet2_utils_vu_open_unpack(packet, kHeader, false);
  packet2_add_u32(packet, mode);
  packet2_add_u32(packet, count);
  packet2_add_u32(packet, 0);
  packet2_add_u32(packet, 0);
  packet2_utils_vu_close_unpack(packet);
}

void addFlush(packet2_t* packet) {
  // Its own CNT, same shape as the frame-packet flush. A bare VIF FLUSH
  // with no open tag is not a DMA packet.
  packet2_chain_open_cnt(packet, 0, 0, 0);
  packet2_vif_flush(packet, 0);
  packet2_vif_nop(packet, 0);
  packet2_chain_close_tag(packet);
}

void addMscal(packet2_t* packet) { packet2_utils_vu_add_start_program(packet, kProg); }

int gProgDone = 0;

void uploadProgram() {
  int& done = gProgDone;
  if (done) return;
  unsigned mine = progWords(&RacerHfVU1_CodeStart, &RacerHfVU1_CodeEnd);
  unsigned finish = progWords(&VU1DrawFinish_CodeStart, &VU1DrawFinish_CodeEnd);
  unsigned finishAt = 1000 - finish;
  if (mine == 0 || mine >= finishAt) trap("vu program", mine, finishAt);
  u32 qw = packet2_utils_get_packet_size_for_program(&RacerHfVU1_CodeStart, &RacerHfVU1_CodeEnd);
  if (qw + 2 > 65535u) trap("vu packet", qw, 65535u);
  packet2_t* pkt = packet2_create(static_cast<u16>(qw + 2), P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
  if (!pkt) trap("vu alloc", qw, 0);
  packet2_vif_add_micro_program(pkt, kProg, &RacerHfVU1_CodeStart, &RacerHfVU1_CodeEnd);
  packet2_utils_vu_add_end_tag(pkt);
  dma_channel_wait(DMA_CHANNEL_VIF1, 0);
  dma_channel_send_packet2(pkt, DMA_CHANNEL_VIF1, true);
  dma_channel_wait(DMA_CHANNEL_VIF1, 0);
  packet2_free(pkt);
  done = 1;
}


#ifdef RACER_BENCH
unsigned gTintCyc = 0, gTintVerts = 0;
inline unsigned cyc() { unsigned v; asm volatile("mfc0 %0, $9" : "=r"(v)); return v; }
#endif

#ifdef RACER_V2_DIGTINT
// V2 ground tint, driven by geometry (racer_ground is not changed):
//  - dig depth = original surface (Terrain::generator) - mesh height, only
//    for vertices in edited chunks: shallow scrape -> packed grey-brown,
//    deep -> darker dirt; fills/piles (depth < 0) keep their colour;
//  - steep untouched faces -> rock.
// The vertex light is kept by scaling the target by the vertex luminance.
inline float cl01(float v) { return v < 0.0F ? 0.0F : (v > 1.0F ? 1.0F : v); }

// generator() per cell, direct-mapped (dig areas are small and stay put).
struct GenCache { int ix, iz; float h; };
GenCache gGen[4096];
float genAt(float x, float z) {
  int ix = Terrain::cellOf(x), iz = Terrain::cellOf(z);
  GenCache& e = gGen[(static_cast<unsigned>(ix) * 31u + static_cast<unsigned>(iz) * 17u) & 4095u];
  if (e.ix != ix || e.iz != iz || e.h != e.h) {
    e.ix = ix; e.iz = iz;
    e.h = Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
  }
  return e.h;
}
bool gGenInit = false;

constexpr float kPackR = 150.0F, kPackG = 134.0F, kPackB = 118.0F;   // packed grey-brown
constexpr float kDirtR = 104.0F, kDirtG = 78.0F, kDirtB = 56.0F;     // dark dirt
constexpr float kRockR = 112.0F, kRockG = 108.0F, kRockB = 104.0F;   // rock
constexpr float kSnowLum = 224.0F;

inline void blendTo(Tyra::Color& o, float tr, float tg, float tb, float k, float shade) {
  o.r += (tr * shade - o.r) * k;
  o.g += (tg * shade - o.g) * k;
  o.b += (tb * shade - o.b) * k;
}

// depth in world units (u ~ 0.83 m); slope2 = tan^2 of the face.
inline void tintOne(Tyra::Color& o, const Tyra::Color& c, float depth, float slope2, bool edited) {
  o = c;
  float shade = (0.30F * c.r + 0.59F * c.g + 0.11F * c.b) * (1.0F / kSnowLum);
  if (shade > 1.15F) shade = 1.15F;
  if (edited && depth > 0.04F) {
    float pk = cl01((depth - 0.04F) * (1.0F / 0.16F));        // 0.04..0.2 u: scrape
    float dk = cl01((depth - 0.35F) * (1.0F / 0.65F));        // 0.35..1.0 u: deep
    blendTo(o, kPackR, kPackG, kPackB, pk * 0.8F, shade);
    if (dk > 0.0F) blendTo(o, kDirtR, kDirtG, kDirtB, dk * 0.85F, shade);
    return;
  }
  if (!edited && slope2 > 1.0F) {                               // > 45 deg
    float rk = cl01((slope2 - 1.0F) * 0.5F) * 0.75F;
    blendTo(o, kRockR, kRockG, kRockB, rk, shade);
  }
}

inline float slopeOf(const Tyra::Vec4& a, const Tyra::Vec4& b, const Tyra::Vec4& c) {
  float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
  float vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
  float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
  return (nx * nx + nz * nz) / (ny * ny + 1e-6F);  // tan^2 of the slope
}


Tyra::Color* tintMesh(Chain* ch, Mesh& m) {
#ifdef RACER_BENCH
  unsigned t0 = cyc();
#endif
  if (!gGenInit) {
    for (auto& e : gGen) { e.ix = 0x7fffffff; e.iz = 0; e.h = 0.0F; }
    gGenInit = true;
  }
  unsigned n = m.count;
  if (!ch->tint || ch->tintCap < n) {
    delete[] ch->tint;
    ch->tint = new Tyra::Color[n];
    ch->tintCap = n;
  }
  Tyra::Color* out = ch->tint;
  const Tyra::Vec4* v = m.verts;
  bool anyEdit = Terrain::anyEdits();
  if ((m.kind == Grid || m.kind == Flat) && n == kGridN) {
    // One chunk: edited if any corner's chunk is.
    bool ed = anyEdit && (Terrain::editedAt(v[0].x, v[0].z) || Terrain::editedAt(v[kGridN - 1].x, v[kGridN - 1].z) ||
                          Terrain::editedAt(v[16].x, v[16].z) || Terrain::editedAt(v[kGridN - 17].x, v[kGridN - 17].z));
    // Cheap reject: no edits and no steep step anywhere -> copy.
    for (unsigned j = 0; j < 17; j++)
      for (unsigned i = 0; i < 17; i++) {
        unsigned k = j * 17 + i;
        unsigned ir = i < 16 ? i + 1 : i - 1, ju = j < 16 ? j + 1 : j - 1;
        float dx = v[j * 17 + ir].y - v[k].y, dz = v[ju * 17 + i].y - v[k].y;
        float gx = v[j * 17 + ir].x - v[k].x, gz = v[ju * 17 + i].z - v[k].z;
        float g2 = gx * gx + gz * gz + 1e-6F;
        float s2 = (dx * dx + dz * dz) * 2.0F / g2;
        float depth = ed ? genAt(v[k].x, v[k].z) - v[k].y : 0.0F;
        if (!ed && s2 <= 1.0F) { out[k] = m.colors[k]; continue; }
        tintOne(out[k], m.colors[k], depth, s2, ed);
      }
  } else {
    unsigned stride = m.kind == Quads4 ? 4u : 6u;
    for (unsigned q = 0; q + stride <= n; q += stride) {
      bool ed = anyEdit && Terrain::editedAt(v[q].x, v[q].z);
      float s = slopeOf(v[q], v[q + 1], v[q + 2]);
      if (stride == 6) {
        float s2 = slopeOf(v[q], v[q + 2], v[q + 5]);
        if (s2 > s) s = s2;
      }
      if (!ed && s <= 1.0F) {
        for (unsigned k = 0; k < stride; k++) out[q + k] = m.colors[q + k];
        continue;
      }
      for (unsigned k = 0; k < stride; k++) {
        float depth = ed ? genAt(v[q + k].x, v[q + k].z) - v[q + k].y : 0.0F;
        tintOne(out[q + k], m.colors[q + k], depth, s, ed);
      }
    }
    for (unsigned k = n - n % stride; k < n; k++) out[k] = m.colors[k];
  }
  Gfx::syncRange(out, n * sizeof(Tyra::Color));
#ifdef RACER_BENCH
  gTintCyc += cyc() - t0;
  gTintVerts += n;
#endif
  return out;
}

#endif  // RACER_V2_DIGTINT

unsigned qwordBudget(Kind kind, unsigned reserve) {
  unsigned pkg = kind == Quads4 ? 128u : (kind == Quads6 ? 120u : reserve);
  if (pkg == 0) pkg = 1;
  unsigned pkgs = (reserve + pkg - 1) / pkg;
  if (pkgs < 1) pkgs = 1;
  unsigned qw = pkgs * 16u + 16u;
  if (qw > 65535u) trap("packet qwords", qw, 65535u);
  return qw;
}

void fillGrid(packet2_t* packet, Mesh& m, Tyra::Color* cols) {
  if (m.count != kGridN) trap("grid count", m.count, kGridN);
  if (!m.mask) trap("grid mask", 0, 1);
  // Flush before the unpacks so a previous chain's program is done
  // before those addresses are overwritten.
  addFlush(packet);
  addHeader(packet, static_cast<unsigned>(m.kind), kGridN);
  refUnpack(packet, kMask, const_cast<unsigned int*>(m.mask), 64);
  refUnpack(packet, kPos, m.verts, kGridN);
  refUnpack(packet, kPos + kGridN, cols, kGridN);
  addMscal(packet);
}

void fillQuads(packet2_t* packet, Mesh& m, Tyra::Color* qcols) {
  unsigned stride = m.kind == Quads4 ? 4u : 6u;
  unsigned pkg = m.kind == Quads4 ? 128u : 120u;
  if (stride == 0 || (m.count % stride) != 0) trap("quad count", m.count, stride);
  unsigned done = 0;
  auto* verts = reinterpret_cast<unsigned char*>(m.verts);
  auto* colors = reinterpret_cast<unsigned char*>(qcols);
  while (done < m.count) {
    unsigned n = pkg;
    if (done + n > m.count) n = m.count - done;
    addFlush(packet);
    addHeader(packet, static_cast<unsigned>(m.kind), n);
    refUnpack(packet, kPos, verts + done * 16, n);
    refUnpack(packet, kPos + n, colors + done * 16, n);
    addMscal(packet);
    done += n;
  }
}

void fillChain(packet2_t* packet, Mesh& m, Tyra::Color* cols) {
  if (m.kind == Grid || m.kind == Flat) fillGrid(packet, m, cols);
  else fillQuads(packet, m, cols);
  packet2_chain_ret(packet, 0, 0);
  packet2_vif_nop(packet, 0);
  packet2_vif_nop(packet, 0);
  packet2_chain_close_tag(packet);
}

Chain* asChain(void* slot) { return static_cast<Chain*>(slot); }

Tyra::Color* fogMesh(Chain* ch, Mesh& m, Tyra::Color* src, bool meshDirty) {
  unsigned n = m.count;
  bool grew = false;
  if (!ch->fog || ch->fogCap < n) {
    delete[] ch->fog;
    ch->fog = new Tyra::Color[n];
    ch->fogCap = n;
    grew = true;
  }
  Tyra::Color* out = ch->fog;
  Tyra::Vec4 eye, look;
  const bool haveCam = Sky::cameraState(eye, look);
  const bool eyeMoved = !ch->fogValid || ch->fogCount != n || !haveCam ||
                        ch->fogEyeX != eye.x || ch->fogEyeY != eye.y || ch->fogEyeZ != eye.z;
  if (!grew && !meshDirty && !eyeMoved) return out;
  if ((grew || meshDirty || !ch->fogAabbValid || ch->fogCount != n) && m.verts && n > 0) {
    float minX = m.verts[0].x, maxX = minX;
    float minY = m.verts[0].y, maxY = minY;
    float minZ = m.verts[0].z, maxZ = minZ;
    for (unsigned k = 1; k < n; k++) {
      float x = m.verts[k].x, y = m.verts[k].y, z = m.verts[k].z;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    }
    ch->fogMinX = minX;
    ch->fogMaxX = maxX;
    ch->fogMinY = minY;
    ch->fogMaxY = maxY;
    ch->fogMinZ = minZ;
    ch->fogMaxZ = maxZ;
    ch->fogAabbValid = true;
  }
  bool identity = false;
  bool hitsLake = false;
  if (ch->fogAabbValid) {
    if (!grew && !meshDirty && ch->fogIdentity &&
        Sky::fogMeshBoxIsIdentity(ch->fogMinX, ch->fogMaxX, ch->fogMinY, ch->fogMaxY,
                                  ch->fogMinZ, ch->fogMaxZ)) {
      ch->fogValid = haveCam;
      ch->fogFrame = gHfFrame;
      if (haveCam) {
        ch->fogEyeX = eye.x;
        ch->fogEyeY = eye.y;
        ch->fogEyeZ = eye.z;
      }
      return out;
    }
    Sky::fogTerrainMeshBox(out, src, m.verts, n, ch->fogMinX, ch->fogMaxX, ch->fogMinY,
                           ch->fogMaxY, ch->fogMinZ, ch->fogMaxZ, m.kind == Quads6,
                           &identity, &hitsLake);
  } else {
    Sky::fogTerrainMesh(out, src, m.verts, n);
  }
  Gfx::syncRange(out, n * sizeof(Tyra::Color));
  ch->fogValid = haveCam;
  ch->fogIdentity = identity;
  ch->fogHitsLake = hitsLake;
  ch->fogFrame = gHfFrame;
  ch->fogCount = n;
  if (haveCam) {
    ch->fogEyeX = eye.x;
    ch->fogEyeY = eye.y;
    ch->fogEyeZ = eye.z;
  }
  return out;
}

int updateChain(Mesh& m) {
  if (m.count == 0 || m.reserve == 0) return 0;
  bool dirty = m.dirty ? *m.dirty : true;
  Chain* c = asChain(*m.chain);
  if ((reinterpret_cast<u32>(m.verts) & 15) != 0 || (reinterpret_cast<u32>(m.colors) & 15) != 0)
    trap("align", 0, 16);
  if (m.mask && (reinterpret_cast<u32>(m.mask) & 15) != 0) trap("mask align", 0, 16);
  if (m.count > m.reserve) trap("count", m.count, m.reserve);
  if (!c) {
    c = new Chain();
    c->pkt = nullptr;
    c->capQw = 0;
    c->built = 0;
    c->tint = nullptr;
    c->tintCap = 0;
    c->fog = nullptr;
    c->fogCap = 0;
    c->fogEyeX = 0.0F;
    c->fogEyeY = 0.0F;
    c->fogEyeZ = 0.0F;
    c->fogCount = 0;
    c->fogValid = false;
    c->fogAabbValid = false;
    c->fogIdentity = false;
    c->fogHitsLake = false;
    c->fogFrame = 0;
    *m.chain = c;
    dirty = true;
  }
  // Skip per-vertex fog rewrite when the mesh is clean and camera motion is small
  // (0.85 u non-ice / 0.55 u ice), or stagger clean-tile fog updates across frames
  // so driving at 70 km/h never fogs all 32 tiles in one frame.
  Tyra::Vec4 camEye, camLook;
  const bool haveCam = Sky::cameraState(camEye, camLook);
  if (!dirty && c->pkt && c->built == m.count && c->fog && c->fogCap >= m.count && c->fogValid && haveCam) {
    float dx = camEye.x - c->fogEyeX, dy = camEye.y - c->fogEyeY, dz = camEye.z - c->fogEyeZ;
    float d2 = dx * dx + dy * dy + dz * dz;
    float thresh2 = c->fogHitsLake ? 0.3025F : 0.7225F;  // 0.55 u / 0.85 u
    if (d2 < thresh2) return 0;
    // Near unfogged non-ice tile stays identity -> zero-cost skip!
    if (c->fogIdentity && c->fogAabbValid &&
        Sky::fogMeshBoxIsIdentity(c->fogMinX, c->fogMaxX, c->fogMinY, c->fogMaxY,
                                  c->fogMinZ, c->fogMaxZ)) {
      c->fogEyeX = camEye.x;
      c->fogEyeY = camEye.y;
      c->fogEyeZ = camEye.z;
      c->fogFrame = gHfFrame;
      return 0;
    }
    // Budget clean fog refreshes (at most 6 clean tiles/frame, unless very stale > 4.0 u).
    if (gFogBudget <= 0 && d2 < 16.0F) return 0;
    gFogBudget--;
  }
  Tyra::Color* src = m.colors;
#ifdef RACER_V2_DIGTINT
  src = tintMesh(c, m);
#endif
  const unsigned fogCapWas = c->fogCap;
  Tyra::Color* fogged = fogMesh(c, m, src, dirty);
  if (c->fogCap != fogCapWas) dirty = true;
  // Camera motion changes fog even when the mesh is still. The chain REFs
  // the fog buffer, so a colour rewrite is enough unless the tags must move.
  if (!dirty && c->pkt && c->built == m.count) return 0;
  Gfx::syncRange(m.verts, m.count * sizeof(Tyra::Vec4));
  Gfx::syncRange(m.colors, m.count * sizeof(Tyra::Color));
  if (m.mask) Gfx::syncRange(m.mask, 256u * sizeof(unsigned int));
  unsigned cap = qwordBudget(m.kind, m.reserve);
  if (!c->pkt || c->capQw < cap) {
    if (c->pkt) packet2_free(c->pkt);
    c->pkt = packet2_create(static_cast<u16>(cap), P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
    c->capQw = cap;
    if (!c->pkt) trap("alloc", cap, 0);
  } else {
    packet2_reset(c->pkt, false);
  }
  fillChain(c->pkt, m, fogged);
  c->built = m.count;
  unsigned used = packet2_get_qw_count(c->pkt);
  if (used > c->capQw) trap("overflow", used, c->capQw);
  syncPacket(c->pkt);
  return 1;
}

bool gTexOn = false;

void addPrimTex(packet2_t* packet, u32 addr, u32 hi) {
  packet2_utils_vu_open_unpack(packet, addr, false);
  packet2_add_u32(packet, 0x8000);      // nloop 0, EOP
  packet2_add_u32(packet, hi);          // PRE, PRIM|TME, nreg 3
  packet2_add_u32(packet, 0x512);       // ST, RGBAQ, XYZ2
  packet2_add_u32(packet, 0);
  packet2_utils_vu_close_unpack(packet);
}

void sendFrame(const Tyra::M4x4& mvp, unsigned zMethod, void** chains, int nChains,
               unsigned* chainBytes) {
  // One qword per CALL, plus the MVP and the clip constants. 64 chains
  // (fine, detail, ring tiles, outer tiles) still fit.
  static packet2_t* frame = nullptr;
  if (!frame) frame = packet2_create(256, P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
  if (!frame) trap("frame alloc", 0, 256);
  packet2_reset(frame, false);

  packet2_utils_vu_open_unpack(frame, 0, false);
  const float* mat = reinterpret_cast<const float*>(mvp.data);
  for (int i = 0; i < 16; i++) packet2_add_float(frame, mat[i]);
  packet2_utils_vu_close_unpack(frame);

  packet2_utils_vu_open_unpack(frame, kScale, false);
  packet2_add_float(frame, 2048.0F);
  packet2_add_float(frame, 2048.0F);
  packet2_add_float(frame, static_cast<float>(0xFFFFFF) / 32.0F);
  packet2_add_float(frame, 0.0F);
  packet2_utils_vu_close_unpack(frame);

  // PRIM_TRIANGLE_STRIP = 4, PRIM_TRIANGLE_FAN = 5, IIP gouraud. EOP set.
  // The VU adds the vertex count into the low word.
  // V2: textured (TME, bit 4 of PRIM: +0x80000) with 3 registers
  // ST, RGBAQ, XYZ2 (NREG 3 in the top nibble, regs 0x512).
  if (gTexOn) {
    addPrimTex(frame, kPrimStrip, 0x300E4000);
    addPrimTex(frame, kPrimFan, 0x300EC000);
  } else {
    // Untextured (RACER_V2_NOTEX or no texture): VU1 still emits ST, so
    // keep NREG 3 (ST RGBAQ XYZ2) and clear only PRIM.TME.
    addPrimTex(frame, kPrimStrip, 0x30064000);
    addPrimTex(frame, kPrimFan, 0x3006C000);
  }

  // V2: rotated UV projection, continuous in world space across all LODs.
  //   slot 7 (uvscale): (k, k, 0, 0) height skew
  //   slot 8 (uvrotX):  ( s*cos(27),  s*sin(27), 0, 0)
  //   slot 9 (uvrotZ):  (-s*sin(27),  s*cos(27), 0, 0)
  const float uvS = TerrainTex::uvScale();
  const float uvK = 0.6F * uvS;
  constexpr float kUvC = 0.8910065F;  // cos(27 deg)
  constexpr float kUvS = 0.4539905F;  // sin(27 deg)
  packet2_utils_vu_open_unpack(frame, 7, false);
  packet2_add_float(frame, uvK);
  packet2_add_float(frame, uvK);
  packet2_add_float(frame, 0.0F);
  packet2_add_float(frame, 0.0F);
  packet2_utils_vu_close_unpack(frame);

  packet2_utils_vu_open_unpack(frame, 8, false);
  packet2_add_float(frame, uvS * kUvC);
  packet2_add_float(frame, uvS * kUvS);
  packet2_add_float(frame, 0.0F);
  packet2_add_float(frame, 0.0F);
  packet2_utils_vu_close_unpack(frame);

  packet2_utils_vu_open_unpack(frame, 9, false);
  packet2_add_float(frame, -uvS * kUvS);
  packet2_add_float(frame, uvS * kUvC);
  packet2_add_float(frame, 0.0F);
  packet2_add_float(frame, 0.0F);
  packet2_utils_vu_close_unpack(frame);

  const float planes[7][4] = {
      {0, 0, 0, 1}, {-1, 0, 0, kGuardIn}, {1, 0, 0, kGuardIn}, {0, -1, 0, kGuardIn}, {0, 1, 0, kGuardIn}, {0, 0, -1, 1}, {0, 0, 1, 1},
  };
  packet2_utils_vu_open_unpack(frame, kPlanes, false);
  for (int p = 0; p < 7; p++) {
    for (int k = 0; k < 4; k++) packet2_add_float(frame, planes[p][k]);
  }
  packet2_utils_vu_close_unpack(frame);

  // Pre-test scale: x, y scaled up by 1/kGuardIn so a vertex outside the
  // shrunken x/y planes is sent to the clipper.
  packet2_utils_vu_open_unpack(frame, kGuard, false);
  packet2_add_float(frame, 1.0F / kGuardIn);
  packet2_add_float(frame, 1.0F / kGuardIn);
  packet2_add_float(frame, 1.0F);
  packet2_add_float(frame, 1.0F);
  packet2_utils_vu_close_unpack(frame);

  // A+D giftag (nloop 1, EOP, nreg 1, REG_AD) then the same TEST the
  // reject path uploads. ZTST is the GS method, GEQUAL.
  packet2_utils_vu_open_unpack(frame, kTestPkt, false);
  packet2_add_u32(frame, 0x8001);
  packet2_add_u32(frame, 0x10000000);
  packet2_add_u32(frame, 0x0E);
  packet2_add_u32(frame, 0);
  packet2_add_2x_s64(frame,
                     GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER,
                                 DRAW_DISABLE, DRAW_DISABLE, DRAW_ENABLE, zMethod),
                     GS_REG_TEST);
  packet2_utils_vu_close_unpack(frame);

  unsigned bytes = 0;
  for (int i = 0; i < nChains; i++) {
    Chain* c = asChain(chains[i]);
    if (!c || !c->pkt) trap("missing", static_cast<unsigned>(i), static_cast<unsigned>(nChains));
    bytes += packet2_get_qw_count(c->pkt) << 4;
    packet2_chain_call(frame, c->pkt->base, 0, 0, 0);
    packet2_vif_nop(frame, 0);
    packet2_vif_nop(frame, 0);
    packet2_chain_close_tag(frame);
  }
  packet2_chain_open_cnt(frame, 0, 0, 0);
  packet2_vif_flush(frame, 0);
  packet2_vif_nop(frame, 0);
  packet2_chain_close_tag(frame);
  packet2_utils_vu_add_end_tag(frame);

  unsigned used = packet2_get_qw_count(frame);
  if (used > 256) trap("frame", used, 256);
  syncPacket(frame);
  *chainBytes = bytes + (used << 4);
  tyra_prof_wait_vif1();
  dma_channel_send_packet2(frame, DMA_CHANNEL_VIF1, true);
  TYRA_PROF_KICK(*chainBytes);
  TYRA_PROF_RENDER_FLUSH();
}

// V2: bind the terrain texture on the GS through PATH3 before the VU1
// kick. PATH3 and PATH1 are ordered by the GIF only per transfer, so wait
// for PATH3 to finish.
void bindTexture() {
  gTexOn = false;
#ifdef RACER_V2_NOTEX
  return;  // A/B build: same VU1 path and ST output, PRIM.TME off.
#endif
  Tyra::RendererCoreTextureBuffers b = TerrainTex::groundBuffers();
  if (b.id == 0 || !b.core || !b.clut) return;
  static packet2_t* pkt = nullptr;
  if (!pkt) pkt = packet2_create(8, P2_TYPE_NORMAL, P2_MODE_NORMAL, true);
  packet2_reset(pkt, false);
  packet2_add_u64(pkt, GIF_SET_TAG(4, 1, 0, 0, GIF_FLG_PACKED, 1));
  packet2_add_u64(pkt, GIF_REG_AD);
  clutbuffer_t cb;
  cb.address = b.clut->address;
  cb.psm = b.clut->psm;
  cb.storage_mode = CLUT_STORAGE_MODE1;
  cb.start = 0;
  cb.load_method = CLUT_LOAD;
  packet2_utils_gs_add_texbuff_clut(pkt, b.core, &cb);
  lod_t lod;
  lod.calculation = LOD_USE_K;
  lod.max_level = 0;
  lod.mag_filter = LOD_MAG_LINEAR;
  lod.min_filter = LOD_MIN_LINEAR;
  lod.mipmap_select = LOD_MIPMAP_REGISTER;
  lod.l = 0;
  lod.k = 0.0F;
  packet2_utils_gs_add_lod(pkt, &lod);
  packet2_add_2x_s64(pkt, GS_SET_CLAMP(0, 0, 0, 0, 0, 0), GS_REG_CLAMP);
  packet2_add_2x_s64(pkt, GS_SET_TEXA(0x80, 0, 0x80), GS_REG_TEXA);
  dma_channel_wait(DMA_CHANNEL_GIF, 0);
  dma_channel_send_packet2(pkt, DMA_CHANNEL_GIF, true);
  dma_channel_wait(DMA_CHANNEL_GIF, 0);
  gTexOn = true;
}

int send(const Tyra::M4x4& mvp, unsigned zMethod, Mesh* meshes, int nMeshes) {
#ifdef RACER_BENCH
  unsigned b0 = cyc();
#endif
  bindTexture();
#ifdef RACER_BENCH
  unsigned bindC = cyc() - b0;
  gTintCyc = 0;
  gTintVerts = 0;
#endif
  if (nMeshes < 0 || nMeshes > 64) trap("meshes", static_cast<unsigned>(nMeshes), 64);
  uploadProgram();
  gHfFrame++;
  gFogBudget = 6;
  void* list[64];
  int nlist = 0;
  int rebuilt = 0;
  // Rotate the starting index for clean fog updates so every tile gets serviced fairly
  // when gFogBudget throttles during high-speed driving.
  const int startIdx = nMeshes > 0 ? static_cast<int>(gHfFrame % static_cast<unsigned>(nMeshes)) : 0;
  for (int step = 0; step < nMeshes; step++) {
    int i = step + startIdx;
    if (i >= nMeshes) i -= nMeshes;
    Mesh& m = meshes[i];
    if (m.count == 0) continue;
    rebuilt += updateChain(m);
    if (m.dirty) *m.dirty = false;
    if (nlist >= 64) trap("list", static_cast<unsigned>(nlist), 64);
    list[nlist++] = *m.chain;
  }
  if (nlist > 0) {
    unsigned bytes = 0;
    sendFrame(mvp, zMethod, list, nlist, &bytes);
  }
#ifdef RACER_BENCH
  {
    static unsigned fr = 0, tSum = 0, tMax = 0, bSum = 0, bMax = 0, vSum = 0, rSum = 0, rMax = 0;
    fr++; tSum += gTintCyc; bSum += bindC; vSum += gTintVerts; rSum += rebuilt;
    if (gTintCyc > tMax) tMax = gTintCyc;
    if (bindC > bMax) bMax = bindC;
    if (static_cast<unsigned>(rebuilt) > rMax) rMax = rebuilt;
    if (fr == 300) {
      // cycles at 294.912 MHz: 2949 cyc = 10 us
      printf("V2T tint avg %u max %u us, verts/frame %u, rebuilt chains avg %u.%02u max %u | bind avg %u max %u us\n",
             tSum / fr / 295, tMax / 295, vSum / fr, rSum / fr, (rSum * 100 / fr) % 100, rMax, bSum / fr / 295, bMax / 295);
      fr = tSum = tMax = bSum = bMax = vSum = rSum = rMax = 0;
    }
  }
#endif
  return rebuilt;
}

// M16: StaPip's program cache was uploaded over ours; send it again on the
// next draw.
void invalidateProgram() { gProgDone = 0; }

}  // namespace Hf
}  // namespace Racer
