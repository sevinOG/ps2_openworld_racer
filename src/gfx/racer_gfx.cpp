#include "racer_gfx.hpp"
#include "racer_sky.hpp"

#include <kernel.h>
#include <new>
#include <packet2.h>
#include <packet2_chain.h>
#include <packet2_utils.h>
#include <stdio.h>

static_assert(sizeof(Tyra::Vec4) == 16, "REF qword is one Vec4");
static_assert(sizeof(Tyra::Color) == 16, "REF qword is one Color");
static_assert(sizeof(static_cast<Tyra::M4x4*>(0)->data) == 64,
              "MVP unpack is 4 qwords");

#include "debug/debug.hpp"
#include "debug/tyra_prof.hpp"
#include "renderer/3d/pipeline/static/core/programs/stapip_vu1_shared_defines.h"

// Microprogram symbols, same objects StaPipProgramsRepository uploads.
// Declared the same way as the engine .cpp files so the reference matches.
extern u32 StaPipVU1Cull_C_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_C_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_C_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_C_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_D_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_D_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_D_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_D_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_TD_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_TD_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_TD_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_TD_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_TC_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_TC_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_TC_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1As_Is_TC_CodeEnd __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_CQ_CodeStart __attribute__((section(".vudata")));
extern u32 StaPipVU1Cull_CQ_CodeEnd __attribute__((section(".vudata")));

namespace Racer {
namespace Gfx {
namespace {

// Cache protocol for REF chains:
// The EE data cache is write-back. A DMA REF reads main RAM, so a store
// that is still only in cache is invisible to the GS. SyncDCache writes
// those lines back. FlushCache(0) is not used: it would show up as
// flushcache_n once per package, and the instrument counter is supposed
// to stay at most 2 per frame (it stays 0 from this file).
//
// Writers sync the range they just stored. A rebuild also syncs the whole
// span the new REFs will name, once, not per VU package. A chain that is
// not rebuilt is not synced again: nothing has stored to it since the
// writeback that accompanied the tags.

void trapChain(const char* what, unsigned used, unsigned cap) {
  printf("ASSERT ground chain %s used=%u cap=%u\n", what, used, cap);
  for (;;) {
  }
}

unsigned programBytes(u32* start, u32* end) {
  // Same as VU1Program::calculateProgramSize: instructions, then even.
  unsigned count = static_cast<unsigned>(end - start) / 2;
  if (count & 1) count++;
  return count;
}

struct Chain {
  packet2_t* pkt;
  unsigned capQw;
  unsigned built;  // vertex count the live REFs name
  Tyra::Color* fog;
  unsigned fogCap;
};

Tyra::Color* fogColors(Chain* c, Tyra::Vec4* verts, Tyra::Color* colors, unsigned count) {
  if (!c->fog || c->fogCap < count) {
    delete[] c->fog;
    c->fog = new Tyra::Color[count];
    c->fogCap = count;
  }
  Tyra::Vec4 eye, look;
  const bool haveCam = Sky::cameraState(eye, look);
  (void)look;
  for (unsigned k = 0; k < count; k++) {
    c->fog[k] = colors[k];
    if (haveCam) Sky::fogTerrain(c->fog[k], verts[k].x, verts[k].y, verts[k].z);
  }
  syncRange(c->fog, count * sizeof(Tyra::Color));
  return c->fog;
}

unsigned qwordBudget(unsigned reserveVerts, unsigned maxVerts) {
  // Counted from fillChain with tte=1: a buffer is 6 qwords (CNT+scales
  // +giftag = 3, two REF unpacks = 2, start/continue = 1) and the chain
  // ends with one RET. 8 per buffer plus 8 covers that and the pad.
  // packet2_create's size is a u16.
  unsigned pkgs = (reserveVerts + maxVerts - 1) / maxVerts;
  if (pkgs < 1) pkgs = 1;
  unsigned qw = pkgs * 8 + 8;
  if (qw > 65535) trapChain("packet qwords", qw, 65535);
  return qw;
}

void addRet(packet2_t* packet) {
  packet2_chain_ret(packet, 0, 0);
  packet2_vif_nop(packet, 0);
  packet2_vif_nop(packet, 0);
  packet2_chain_close_tag(packet);
}

void fillChain(packet2_t* packet, Tyra::Vec4* verts, Tyra::Color* colors,
               unsigned count, bool quads, unsigned program, unsigned maxVerts) {
  const u64 reglist = (static_cast<u64>(GIF_REG_RGBAQ) << 0) |
                      (static_cast<u64>(GIF_REG_XYZ2) << 4);
  prim_t prim;
  prim.type = PRIM_TRIANGLE;
  prim.shading = PRIM_SHADE_GOURAUD;
  prim.mapping = DRAW_DISABLE;
  prim.fogging = DRAW_DISABLE;
  prim.blending = DRAW_DISABLE;
  prim.antialiasing = DRAW_DISABLE;
  prim.mapping_type = PRIM_MAP_ST;
  prim.colorfix = PRIM_UNFIXED;

  bool first = true;
  unsigned done = 0;
  while (done < count) {
    unsigned n = maxVerts;
    if (done + n > count) n = count - done;
    if (quads) {
      if ((n % 4) != 0) trapChain("quad verts", n, 4);
    } else if ((n % 3) != 0) {
      trapChain("tri verts", n, 3);
    }

    packet2_utils_vu_open_unpack(packet, 0, true);
    packet2_add_float(packet, 2048.0F);
    packet2_add_float(packet, 2048.0F);
    packet2_add_float(packet, static_cast<float>(0xFFFFFF) / 32.0F);
    packet2_add_u32(packet, n);
    unsigned nloop = quads ? (n / 4) * 6 : n;
    packet2_utils_gs_add_prim_giftag(packet, &prim, nloop, reglist, 2, 0);
    packet2_utils_vu_close_unpack(packet);

    packet2_utils_vu_add_unpack_data(packet, VU1_STAPIP_VERT_DATA_ADDR,
                                     verts + done, n, true);
    packet2_utils_vu_add_unpack_data(packet, VU1_STAPIP_VERT_DATA_ADDR + n,
                                     colors + done, n, true);
    if (first) {
      packet2_utils_vu_add_start_program(packet, program);
      first = false;
    } else {
      packet2_utils_vu_add_continue_program(packet);
    }
    done += n;
  }
  addRet(packet);
}

void syncPacket(packet2_t* packet) {
  unsigned bytes = packet2_get_qw_count(packet) << 4;
  if (bytes == 0) return;
  u8* b = reinterpret_cast<u8*>(packet->base);
  SyncDCache(b, b + bytes - 1);
}

Chain* asChain(void* slot) { return static_cast<Chain*>(slot); }

packet2_t* framePacket() {
  // Inline MVP is 5 qwords, options about 4, a CALL (tag plus two VIF
  // nops) per chain, a FLUSH and an END. One chain per fine patch,
  // detail buffer, and ring/outer tile is more than the old single ring.
  static packet2_t* pkt = nullptr;
  if (!pkt) pkt = packet2_create(256, P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
  if (!pkt) trapChain("frame alloc", 0, 256);
  return pkt;
}

void addCall(packet2_t* packet, packet2_t* target) {
  packet2_chain_call(packet, target->base, 0, 0, 0);
  packet2_vif_nop(packet, 0);
  packet2_vif_nop(packet, 0);
  packet2_chain_close_tag(packet);
}

}  // namespace

void syncRange(const void* p, unsigned bytes) {
  if (!p || bytes == 0) return;
  u8* b = const_cast<u8*>(static_cast<const u8*>(p));
  SyncDCache(b, b + bytes - 1);
}

unsigned cullProgram(bool quads) {
  // setProgramsCache uploads in this order, from address 0, each
  // programSize + 1 apart (Path1::createProgramsCache).
  static u32* starts[9] = {
      &StaPipVU1Cull_C_CodeStart,    &StaPipVU1As_Is_C_CodeStart,
      &StaPipVU1Cull_D_CodeStart,    &StaPipVU1As_Is_D_CodeStart,
      &StaPipVU1Cull_TD_CodeStart,   &StaPipVU1As_Is_TD_CodeStart,
      &StaPipVU1Cull_TC_CodeStart,   &StaPipVU1As_Is_TC_CodeStart,
      &StaPipVU1Cull_CQ_CodeStart};
  static u32* ends[9] = {
      &StaPipVU1Cull_C_CodeEnd,    &StaPipVU1As_Is_C_CodeEnd,
      &StaPipVU1Cull_D_CodeEnd,    &StaPipVU1As_Is_D_CodeEnd,
      &StaPipVU1Cull_TD_CodeEnd,   &StaPipVU1As_Is_TD_CodeEnd,
      &StaPipVU1Cull_TC_CodeEnd,   &StaPipVU1As_Is_TC_CodeEnd,
      &StaPipVU1Cull_CQ_CodeEnd};
  unsigned addr = 0;
  int want = quads ? 8 : 0;
  for (int i = 0; i < 9; i++) {
    if (i == want) return addr;
    addr += programBytes(starts[i], ends[i]) + 1;
  }
  return 0;
}

int chainUpdate(void** slot, Tyra::Vec4* verts, Tyra::Color* colors,
                unsigned count, unsigned reserveVerts, bool quads,
                unsigned program, unsigned maxVerts, bool dirty) {
  if (count == 0 || reserveVerts == 0) return 0;
  Chain* c = asChain(*slot);
  if ((reinterpret_cast<u32>(verts) & 15) != 0 ||
      (reinterpret_cast<u32>(colors) & 15) != 0) {
    trapChain("align", 0, 16);
  }
  if (count > reserveVerts) trapChain("count", count, reserveVerts);
  if (maxVerts == 0 || maxVerts > 256) trapChain("max verts", maxVerts, 256);
  unsigned step = quads ? 4u : 3u;
  if ((maxVerts % step) != 0) trapChain("package", maxVerts, step);
  if ((count % step) != 0) trapChain(quads ? "quad count" : "tri count", count, step);

  if (!c) {
    c = new Chain();
    c->pkt = nullptr;
    c->capQw = 0;
    c->built = 0;
    c->fog = nullptr;
    c->fogCap = 0;
    *slot = c;
    dirty = true;
  }
  const unsigned fogCapWas = c->fogCap;
  Tyra::Color* fogged = fogColors(c, verts, colors, count);
  if (c->fogCap != fogCapWas) dirty = true;
  // Camera motion changes fog even when the mesh is still. The chain REFs
  // the fog buffer, so a colour rewrite is enough unless the tags must move.
  // A chain that was built for a different count still REFs the old span.
  if (!dirty && c->pkt && c->built == count) return 0;

  // The DMA reads these bytes. One writeback for the whole span.
  syncRange(verts, count * sizeof(Tyra::Vec4));
  syncRange(colors, count * sizeof(Tyra::Color));

  unsigned cap = qwordBudget(reserveVerts, maxVerts);
  if (!c->pkt || c->capQw < cap) {
    if (c->pkt) packet2_free(c->pkt);
    c->pkt = packet2_create(static_cast<u16>(cap), P2_TYPE_NORMAL, P2_MODE_CHAIN,
                            true);
    c->capQw = cap;
    if (!c->pkt) trapChain("alloc", cap, 0);
  } else {
    packet2_reset(c->pkt, false);
  }

  fillChain(c->pkt, verts, fogged, count, quads, program, maxVerts);
  c->built = count;
  unsigned used = packet2_get_qw_count(c->pkt);
  if (used > c->capQw) trapChain("overflow", used, c->capQw);
  syncPacket(c->pkt);
  return 1;
}

void sendFrame(const Tyra::M4x4& mvp, unsigned zMethod, void** chains,
               int nChains) {
  if (nChains <= 0) return;
  packet2_t* frame = framePacket();
  packet2_reset(frame, false);

  // Copy the matrix into the packet. A REF of the caller's M4x4 dies
  // when draw() returns, and this send does not wait: the DMAC would
  // read a reused stack slot. StaPip REFs the same 64 bytes, but its
  // next packet waits until that REF has been consumed. Inline V4_32
  // unpack lands the same bits at VU1 address 0.
  packet2_utils_vu_open_unpack(frame, VU1_MVP_MATRIX_ADDR, false);
  const float* m = reinterpret_cast<const float*>(mvp.data);
  for (int i = 0; i < 16; i++) packet2_add_float(frame, m[i]);
  packet2_utils_vu_close_unpack(frame);

  lod_t lod;
  lod.calculation = LOD_USE_K;
  lod.max_level = 0;
  lod.mag_filter = LOD_MAG_LINEAR;
  lod.min_filter = LOD_MIN_LINEAR;
  lod.mipmap_select = LOD_MIPMAP_REGISTER;
  lod.l = 0;
  lod.k = 0.0F;

  packet2_utils_vu_open_unpack(frame, VU1_OPTIONS_ADDR, false);
  packet2_add_u32(frame, 0);  // many colours, not a single colour
  packet2_add_u32(frame, 0);
  packet2_add_u32(frame, 0);
  packet2_add_u32(frame, 0);
  packet2_utils_gs_add_lod(frame, &lod);
  packet2_add_2x_s64(
      frame,
      GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER,
                  DRAW_DISABLE, DRAW_DISABLE, DRAW_ENABLE, zMethod),
      GS_REG_TEST);
  packet2_utils_vu_close_unpack(frame);

  // Tag bytes of the CALLed chains. REF vertex data is not in either
  // packet, same as StaPip's kick counter.
  unsigned chainBytes = 0;
  for (int i = 0; i < nChains; i++) {
    Chain* c = asChain(chains[i]);
    if (!c || !c->pkt) trapChain("missing", static_cast<unsigned>(i), nChains);
    chainBytes += packet2_get_qw_count(c->pkt) << 4;
    addCall(frame, c->pkt);
  }
  // Each chain's last buffer is FLUSH + MSCAL, so the program is still
  // running when the CALL returns. This FLUSH waits for that program and
  // for its PATH1 xgkick to reach the GIF. The frame then ends. The game
  // waits for VIF1 before the line batch, so crayon lines z-test against
  // a finished ground. No wait here: line recording overlaps the VU, and
  // a stall inside draw() would land in COST ground.
  packet2_chain_open_cnt(frame, 0, 0, 0);
  packet2_vif_flush(frame, 0);
  packet2_vif_nop(frame, 0);
  packet2_chain_close_tag(frame);
  packet2_utils_vu_add_end_tag(frame);

  unsigned used = packet2_get_qw_count(frame);
  if (used > 256) trapChain("frame", used, 256);
  syncPacket(frame);
  unsigned bytes = (used << 4) + chainBytes;

  tyra_prof_wait_vif1();
  dma_channel_send_packet2(frame, DMA_CHANNEL_VIF1, true);
  TYRA_PROF_KICK(bytes);
  TYRA_PROF_RENDER_FLUSH();
}

}  // namespace Gfx
}  // namespace Racer
