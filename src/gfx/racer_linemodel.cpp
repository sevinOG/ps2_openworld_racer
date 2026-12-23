#include "racer_linemodel.hpp"
#include "racer_hf.hpp"

#include <draw.h>
#include <dma.h>
#include <kernel.h>
#include <math3d.h>
#include <packet2.h>
#include <packet2_chain.h>
#include <packet2_utils.h>
#include <stdio.h>

// .name RacerLinesVU1 / RacerHfVU1 / VU1DrawFinish.
extern u32 RacerLinesVU1_CodeStart __attribute__((section(".vudata")));
extern u32 RacerLinesVU1_CodeEnd __attribute__((section(".vudata")));
extern u32 RacerHfVU1_CodeStart __attribute__((section(".vudata")));
extern u32 RacerHfVU1_CodeEnd __attribute__((section(".vudata")));
extern u32 VU1DrawFinish_CodeStart __attribute__((section(".vudata")));
extern u32 VU1DrawFinish_CodeEnd __attribute__((section(".vudata")));

// World lines go to VU1 (one matrix per part). RACER_LINES_CPU keeps the
// EE clip instead. Screen pixels are a PATH3 chain after that, z-test off.
// Each GIF REF is at most 1024 qwords. 8192 world segments plus 2048
// screen segments fit in the payload below.

namespace Racer {
namespace Lines {
namespace {

constexpr int kMaxSeg = 8192;
constexpr int kMaxScreen = 2048;
constexpr int kMaxParts = 16;
constexpr int kLinesPerRef = 340;
constexpr unsigned kPayloadQw = 32 * 1024;
constexpr unsigned kTagQw = 128;

struct Seg {
  Tyra::Vec4 a;
  Tyra::Vec4 b;
  Tyra::Color c;
  int part;
};

struct Pix {
  float x0, y0, x1, y1;
  Tyra::Color c;
};

static_assert(kMaxSeg == 8192, "line batch world-segment cap");
static_assert(kMaxScreen == 2048, "line batch screen-segment cap");
Seg segs[kMaxSeg];
int nSeg = 0;
Pix pix[kMaxScreen];
int nPix = 0;
// M14: screen rectangles (GS sprites), drawn before the screen lines so a
// panel fill sits under its text. One sprite replaces a scanline per row.
constexpr int kMaxRect = 320;
static_assert(kMaxRect == 320, "screen rectangle cap");
Pix rects[kMaxRect];
int nRect = 0;
Tyra::M4x4 parts[kMaxParts];
int nParts = 0;
int curPart = 0;
Tyra::M4x4 view;
float clipZNear = 0.0F;
float clipZFar = 0.0F;
float scrW = 512.0F;
float scrH = 448.0F;
bool depthOn = true;
unsigned zBias = 0;
Tyra::Renderer3DUtility* stats = nullptr;
bool begun = false;

alignas(16) u8 payload[kPayloadQw * 16];

void trap(const char* what, unsigned used, unsigned cap) {
  printf("ASSERT lines %s used=%u cap=%u\n", what, used, cap);
  for (;;) {
  }
}

unsigned eeCycles() {
  unsigned c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}

void syncRange(const void* p, unsigned bytes) {
  if (!p || bytes == 0) return;
  u8* b = const_cast<u8*>(static_cast<const u8*>(p));
  SyncDCache(b, b + bytes - 1);
}

u64 packColor(const Tyra::Color& c) {
  color_t g;
  g.r = static_cast<u8>(c.r);
  g.g = static_cast<u8>(c.g);
  g.b = static_cast<u8>(c.b);
  g.a = static_cast<u8>(c.a);
  g.q = 1.0F;
  return g.rgbaq;
}

u64 packXyz(u16 x, u16 y, u32 z) {
  xyz_t p;
  p.x = x;
  p.y = y;
  p.z = z;
  return p.xyz;
}

u16 thicken(u16 v) {
  return static_cast<u16>((static_cast<u32>(v) * 2049U + 1024U) >> 11);
}

// Same outcode and the same plane order as Renderer3DUtility::calcBatchedLine.
u32 outcode(const Tyra::Vec4& p) {
  u32 c = 0;
  if (!(p.x <= 0.5F * p.w)) c |= 1;
  if (!(p.x >= -0.5F * p.w)) c |= 2;
  if (!(p.y <= 0.5F * p.w)) c |= 4;
  if (!(p.y >= -0.5F * p.w)) c |= 8;
  if (!(p.z <= clipZNear)) c |= 16;
  if (!(p.z >= clipZFar)) c |= 32;
  return c;
}

bool clipLine(Tyra::Vec4* pa, Tyra::Vec4* pb) {
  u32 ca = outcode(*pa);
  u32 cb = outcode(*pb);
  if (ca & cb) return false;
  if (ca | cb) {
    const float limits[6] = {0.5F, -0.5F, 0.5F, -0.5F, clipZNear, clipZFar};
    for (int plane = 0; plane < 6; plane++) {
      u32 bit = 1U << plane;
      bool aIn = (ca & bit) == 0;
      bool bIn = (cb & bit) == 0;
      if (aIn && bIn) continue;
      if (!aIn && !bIn) return false;
      float lim = limits[plane];
      float p;
      if (plane >= 4) {
        p = (lim - pa->z) / (pb->z - pa->z);
      } else {
        float av = plane < 2 ? pa->x : pa->y;
        float bv = plane < 2 ? pb->x : pb->y;
        p = (-pa->w * lim + av) / ((pb->w - pa->w) * lim - (bv - av));
      }
      Tyra::Vec4 q = Tyra::Vec4::getByLerp(*pa, *pb, p);
      u32 done = (bit << 1) - 1;
      if (aIn) {
        *pb = q;
        cb = outcode(*pb) & ~done;
      } else {
        *pa = q;
        ca = outcode(*pa) & ~done;
      }
      ca &= ~done;
      if (ca & cb) return false;
    }
  }

  // Perspective divide and the same screen scale as convertVertices().
  // The memory clobber keeps GCC from reading the outputs early.
  const Tyra::Vec4 scale(2048.0F, 2048.0F, static_cast<float>(0xFFFFFF) / 32.0F, 1.0F);
  Tyra::Vec4 c1, c2;
  asm volatile(
      "lqc2       $vf5, 0x0(%4)         \n\t"
      "lqc2       $vf4, 0x0(%2)         \n\t"
      "vdiv       $Q,   $vf0w,  $vf4w   \n\t"
      "vwaitq                           \n\t"
      "vmulq.xyz  $vf4, $vf4,   $Q      \n\t"
      "vmulaw.xyz $ACC, $vf5,   $vf0w   \n\t"
      "vmadd.xyz  $vf4, $vf4,   $vf5    \n\t"
      "sqc2       $vf4, 0x0(%0)         \n\t"
      "lqc2       $vf6, 0x0(%3)         \n\t"
      "vdiv       $Q,   $vf0w,  $vf6w   \n\t"
      "vwaitq                           \n\t"
      "vmulq.xyz  $vf6, $vf6,   $Q      \n\t"
      "vmulaw.xyz $ACC, $vf5,   $vf0w   \n\t"
      "vmadd.xyz  $vf6, $vf6,   $vf5    \n\t"
      "sqc2       $vf6, 0x0(%1)         \n\t"
      :
      : "r"(c1.xyzw), "r"(c2.xyzw), "r"(pa->xyzw), "r"(pb->xyzw), "r"(scale.xyzw)
      : "memory");
  *pa = c1;
  *pb = c2;
  return true;
}

struct Ref {
  unsigned qw;
  unsigned n;
};

Ref refs[48];
int nRefs = 0;
unsigned payloadQw = 0;

u64* at(unsigned qw) { return reinterpret_cast<u64*>(payload + qw * 16); }

void writeHeader(unsigned qw, bool depth, u64** nloopAt, bool sprite = false) {
  u64* p = at(qw);
  p[0] = GIF_SET_TAG(2, 0, 0, 0, GIF_FLG_PACKED, 1);
  p[1] = GIF_REG_AD;
  if (depth) {
    p[2] = GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER,
                       DRAW_DISABLE, DRAW_DISABLE, DRAW_ENABLE, ZTEST_METHOD_GREATER_EQUAL);
  } else {
    p[2] = GS_SET_TEST(0, 0, 0, 0, 0, 0, DRAW_ENABLE, ZTEST_METHOD_ALLPASS);
  }
  p[3] = GS_REG_TEST;
  p[4] = GS_SET_PRIM(sprite ? PRIM_SPRITE : PRIM_LINE, PRIM_SHADE_FLAT, DRAW_DISABLE, DRAW_DISABLE, DRAW_DISABLE,
                     DRAW_ENABLE, PRIM_MAP_ST, 0, PRIM_UNFIXED);
  p[5] = GS_REG_PRIM;
  p[6] = GIF_SET_TAG(0, 1, 0, 0, GIF_FLG_REGLIST, 3);
  p[7] = (static_cast<u64>(GIF_REG_RGBAQ) << 0) | (static_cast<u64>(GIF_REG_XYZ2) << 4) |
         (static_cast<u64>(GIF_REG_XYZ2) << 8);
  *nloopAt = p + 6;
}

void emitSeg(u64*& p, u64 color, u16 ax, u16 ay, u32 az, u16 bx, u16 by, u32 bz) {
  *p++ = color;
  *p++ = packXyz(ax, ay, az);
  *p++ = packXyz(bx, by, bz);
  *p++ = color;
  *p++ = packXyz(thicken(ax), thicken(ay), az);
  *p++ = packXyz(thicken(bx), thicken(by), bz);
}

// Pack one depth class. Returns how many lines were written.
int packClass(bool depth, int kind) {
  int written = 0;
  int pending = 0;
  u64* nloopAt = nullptr;
  u64* dst = nullptr;
  unsigned chunkQw = 0;

  auto close = [&]() {
    if (pending == 0) return;
    // Replace the whole giftag. Writing only the nloop field would drop
    // REGLIST and nreg, which live in the high bits of the same word.
    *nloopAt = GIF_SET_TAG(static_cast<u64>(pending) * 2ULL, 1, 0, 0, GIF_FLG_REGLIST, 3);
    if (nRefs >= 48) trap("refs", static_cast<unsigned>(nRefs), 48);
    refs[nRefs].qw = chunkQw;
    refs[nRefs].n = 4u + static_cast<unsigned>(pending) * 3u;
    if (refs[nRefs].n > 1024) trap("ref qwords", refs[nRefs].n, 1024);
    nRefs++;
    payloadQw = chunkQw + refs[nRefs - 1].n;
    pending = 0;
  };

  auto open = [&]() {
    chunkQw = payloadQw;
    if (chunkQw + 1024 > kPayloadQw) trap("payload", chunkQw + 1024, kPayloadQw);
    writeHeader(chunkQw, depth, &nloopAt, kind == 2);
    dst = at(chunkQw + 4);
    pending = 0;
  };

  if (kind == 0) {
    for (int i = 0; i < nSeg; i++) {
      // Two vector multiplies, not one combined matrix. Tyra's matrix
      // product is not associative with its vector product.
      const Tyra::M4x4& part = parts[segs[i].part];
      Tyra::Vec4 a = view * (part * segs[i].a);
      Tyra::Vec4 b = view * (part * segs[i].b);
      if (!clipLine(&a, &b)) continue;
      if (pending == 0) open();
      if (pending == kLinesPerRef) {
        close();
        open();
      }
      u32 za = static_cast<u32>(ftoi4(a.z)) + zBias;
      u32 zb = static_cast<u32>(ftoi4(b.z)) + zBias;
      emitSeg(dst, packColor(segs[i].c), static_cast<u16>(ftoi4(a.x)), static_cast<u16>(ftoi4(a.y)),
              za, static_cast<u16>(ftoi4(b.x)), static_cast<u16>(ftoi4(b.y)), zb);
      pending++;
      written++;
    }
  } else if (kind == 2) {
    float left = 2048.0F - scrW * 0.5F;
    float top = 2048.0F - scrH * 0.5F;
    for (int i = 0; i < nRect; i++) {
      if (pending == 0) open();
      if (pending == kLinesPerRef) {
        close();
        open();
      }
      u16 ax = static_cast<u16>(ftoi4(left + rects[i].x0));
      u16 ay = static_cast<u16>(ftoi4(top + rects[i].y0));
      u16 bx = static_cast<u16>(ftoi4(left + rects[i].x1));
      u16 by = static_cast<u16>(ftoi4(top + rects[i].y1));
      u64 col = packColor(rects[i].c);
      // Same three registers as a line; the second copy is the same sprite.
      *dst++ = col;
      *dst++ = packXyz(ax, ay, 0);
      *dst++ = packXyz(bx, by, 0);
      *dst++ = col;
      *dst++ = packXyz(ax, ay, 0);
      *dst++ = packXyz(bx, by, 0);
      pending++;
      written++;
    }
  } else {
    float left = 2048.0F - scrW * 0.5F;
    float top = 2048.0F - scrH * 0.5F;
    for (int i = 0; i < nPix; i++) {
      if (pending == 0) open();
      if (pending == kLinesPerRef) {
        close();
        open();
      }
      u16 ax = static_cast<u16>(ftoi4(left + pix[i].x0));
      u16 ay = static_cast<u16>(ftoi4(top + pix[i].y0));
      u16 bx = static_cast<u16>(ftoi4(left + pix[i].x1));
      u16 by = static_cast<u16>(ftoi4(top + pix[i].y1));
      emitSeg(dst, packColor(pix[i].c), ax, ay, 0, bx, by, 0);
      pending++;
      written++;
    }
  }
  close();
  return written;
}

unsigned vuWords(u32* start, u32* end) {
  unsigned count = static_cast<unsigned>(end - start) / 2;
  if (count & 1) count++;
  return count;
}

void addFlush(packet2_t* packet) {
  packet2_chain_open_cnt(packet, 0, 0, 0);
  packet2_vif_flush(packet, 0);
  packet2_vif_nop(packet, 0);
  packet2_chain_close_tag(packet);
}

void addFloat4(packet2_t* packet, u32 addr, const float* f) {
  packet2_utils_vu_open_unpack(packet, addr, false);
  for (int i = 0; i < 4; i++) packet2_add_float(packet, f[i]);
  packet2_utils_vu_close_unpack(packet);
}

// Upload the line program just after the terrain program. Both stay
// resident: ground MSCALS 0, lines MSCAL the address returned here.
// False means it does not fit under draw-finish, and the EE clip runs.
int gVuState = 0;
unsigned gVuAt = 0;

bool vuAddress(unsigned* addr) {
  int& state = gVuState;
  unsigned& at = gVuAt;
  static packet2_t* up = nullptr;
  if (state == 0) {
    // Solid::drawAll already overwrites VU1 micro-memory every frame and
    // invalidates both Hf and Lines, so RacerLinesVU1 loads at 0 instead of
    // trying to sit above RacerHfVU1.
    unsigned mine = vuWords(&RacerLinesVU1_CodeStart, &RacerLinesVU1_CodeEnd);
    unsigned fin = vuWords(&VU1DrawFinish_CodeStart, &VU1DrawFinish_CodeEnd);
    unsigned top = 1000 - fin;
    at = 0;
    if (mine == 0 || at + mine >= top) {
      printf("LINES vu program %u words at %u does not fit under %u, EE clip\n", mine, at, top);
      state = -1;
    } else {
      if (!up) {
        u32 qw = packet2_utils_get_packet_size_for_program(&RacerLinesVU1_CodeStart,
                                                           &RacerLinesVU1_CodeEnd);
        up = packet2_create(static_cast<u16>(qw + 2), P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
        if (!up) trap("vu alloc", qw, 0);
        packet2_vif_add_micro_program(up, at, &RacerLinesVU1_CodeStart, &RacerLinesVU1_CodeEnd);
        packet2_utils_vu_add_end_tag(up);
      }
      dma_channel_wait(DMA_CHANNEL_VIF1, 0);
      dma_channel_send_packet2(up, DMA_CHANNEL_VIF1, true);
      dma_channel_wait(DMA_CHANNEL_VIF1, 0);
      Hf::invalidateProgram();
      state = 1;
    }
  }
  *addr = at;
  return state == 1;
}

struct alignas(16) VuSeg {
  float ax, ay, az, aw;
  float bx, by, bz, bw;
  float cr, cg, cb, ca;
};

// Transform and clip world segments on VU1. The payload holds the
// segments; SyncDCache runs before the send because those REFs are what
// VIF reads. Returns false when the program did not fit.
bool submitVu() {
  unsigned addr = 0;
  if (!vuAddress(&addr)) return false;
  VuSeg* dst = reinterpret_cast<VuSeg*>(payload);
  static_assert(sizeof(VuSeg) == 48, "vu segment is 3 qwords");
  if (static_cast<unsigned>(nSeg) * 3u > kPayloadQw) trap("vu segs", static_cast<unsigned>(nSeg) * 3u, kPayloadQw);

  struct Range {
    int begin;
    int n;
    Tyra::M4x4 mvp;
  };
  Range ranges[kMaxParts];
  int nRanges = 0;
  int cursor = 0;
  for (int p = 0; p < nParts; p++) {
    int begin = cursor;
    for (int i = 0; i < nSeg; i++) {
      if (segs[i].part != p) continue;
      VuSeg& s = dst[cursor++];
      s.ax = segs[i].a.x;
      s.ay = segs[i].a.y;
      s.az = segs[i].a.z;
      s.aw = 1.0F;
      s.bx = segs[i].b.x;
      s.by = segs[i].b.y;
      s.bz = segs[i].b.z;
      s.bw = 1.0F;
      s.cr = segs[i].c.r;
      s.cg = segs[i].c.g;
      s.cb = segs[i].c.b;
      s.ca = segs[i].c.a;
    }
    if (cursor == begin) continue;
    // Code `part * view` is view * part in the usual product, which is
    // what the VU's column multiply applies to a local point.
    ranges[nRanges].begin = begin;
    ranges[nRanges].n = cursor - begin;
    ranges[nRanges].mvp = parts[p] * view;
    nRanges++;
  }
  if (cursor != nSeg) return false;

  constexpr unsigned kBatch = 128;
  constexpr unsigned kVifQw = 1024;
  static packet2_t* vif = nullptr;
  if (!vif) vif = packet2_create(kVifQw, P2_TYPE_NORMAL, P2_MODE_CHAIN, true);
  if (!vif) trap("vif alloc", kVifQw, 0);
  packet2_reset(vif, false);

  float scale[4] = {2048.0F, 2048.0F, static_cast<float>(0xFFFFFF) / 32.0F, 0.0F};
  float konst[4] = {0.5F, clipZNear, clipZFar, 256.0F};
  float thick[4] = {2049.0F / 2048.0F, 2049.0F / 2048.0F, 1.0F, 1.0F};
  addFloat4(vif, 4, scale);
  addFloat4(vif, 5, konst);
  addFloat4(vif, 8, thick);
  packet2_utils_vu_open_unpack(vif, 7, false);
  // EOP, nloop filled by the VU. High word: LINESTRIP, AA1, PRE, nreg 2.
  packet2_add_u32(vif, 0x8000);
  packet2_add_u32(vif, 0x20414000);
  packet2_add_u32(vif, 0x51);
  packet2_add_u32(vif, 0);
  packet2_utils_vu_close_unpack(vif);
  packet2_utils_vu_open_unpack(vif, 16, false);
  packet2_add_u32(vif, 0x8001);
  packet2_add_u32(vif, 0x10000000);
  packet2_add_u32(vif, 0x0E);
  packet2_add_u32(vif, 0);
  if (depthOn) {
    packet2_add_2x_s64(vif, GS_SET_TEST(DRAW_ENABLE, ATEST_METHOD_NOTEQUAL, 0x00, ATEST_KEEP_FRAMEBUFFER,
                                        DRAW_DISABLE, DRAW_DISABLE, DRAW_ENABLE, ZTEST_METHOD_GREATER_EQUAL),
                       GS_REG_TEST);
  } else {
    packet2_add_2x_s64(vif, GS_SET_TEST(0, 0, 0, 0, 0, 0, DRAW_ENABLE, ZTEST_METHOD_ALLPASS), GS_REG_TEST);
  }
  packet2_utils_vu_close_unpack(vif);

  for (int r = 0; r < nRanges; r++) {
    // The previous part's program still reads the matrix until it finishes.
    addFlush(vif);
    const float* mat = reinterpret_cast<const float*>(ranges[r].mvp.data);
    packet2_utils_vu_open_unpack(vif, 0, false);
    for (int k = 0; k < 16; k++) packet2_add_float(vif, mat[k]);
    packet2_utils_vu_close_unpack(vif);
    int done = 0;
    while (done < ranges[r].n) {
      int batch = ranges[r].n - done;
      if (batch > static_cast<int>(kBatch)) batch = static_cast<int>(kBatch);
      addFlush(vif);
      packet2_utils_vu_open_unpack(vif, 6, false);
      packet2_add_u32(vif, static_cast<u32>(batch));
      packet2_add_u32(vif, 0);
      packet2_add_u32(vif, 0);
      packet2_add_u32(vif, 0);
      packet2_utils_vu_close_unpack(vif);
      // UNPACK NUM is 8 bits (0 means 256). 128 segments are 384 qwords,
      // so the REF is split the same way the terrain sender splits.
      VuSeg* slice = dst + ranges[r].begin + done;
      unsigned qwords = static_cast<unsigned>(batch) * 3u;
      unsigned sent = 0;
      auto* bytes = reinterpret_cast<unsigned char*>(slice);
      while (sent < qwords) {
        unsigned n = qwords - sent;
        if (n > 128) n = 128;
        packet2_utils_vu_add_unpack_data(vif, 32 + sent,
                                        reinterpret_cast<Tyra::Vec4*>(bytes + sent * 16), n, false);
        sent += n;
      }
      packet2_utils_vu_add_start_program(vif, addr);
      done += batch;
    }
  }
  addFlush(vif);
  packet2_utils_vu_add_end_tag(vif);
  unsigned used = packet2_get_qw_count(vif);
  if (used > kVifQw) trap("vif", used, kVifQw);
  // The segment REFs and the tag packet. PCSX2 will not show a stale one.
  syncRange(payload, static_cast<unsigned>(cursor) * sizeof(VuSeg));
  syncRange(vif->base, used << 4);
  dma_channel_wait(DMA_CHANNEL_VIF1, 0);
  dma_channel_send_packet2(vif, DMA_CHANNEL_VIF1, true);
  dma_channel_wait(DMA_CHANNEL_VIF1, 0);
  return true;
}

void send(bool frameEnd, unsigned pushed) {
  unsigned t0 = eeCycles();
  nRefs = 0;
  payloadQw = 0;
  int visible = 0;
  bool vu = false;
#ifndef RACER_LINES_CPU
  if (nSeg > 0) vu = submitVu();
#endif
  if (!vu && nSeg > 0) visible += packClass(depthOn, 0);
  else if (vu) visible += nSeg;
  if (nRect > 0) visible += packClass(false, 2);
  if (nPix > 0) visible += packClass(false, 1);

  static packet2_t* tag = nullptr;
  if (nRefs > 0) {
    if (!tag) tag = packet2_create(kTagQw, P2_TYPE_NORMAL, P2_MODE_CHAIN, false);
    if (!tag) trap("tag alloc", kTagQw, 0);
    packet2_reset(tag, false);
    for (int i = 0; i < nRefs; i++) {
      // The bytes named here are what the GIF DMAC reads. Write them back
      // before the REF tag is followed. PCSX2 will not catch a miss.
      syncRange(payload + refs[i].qw * 16, refs[i].n * 16);
      packet2_chain_ref(tag, payload + refs[i].qw * 16, refs[i].n, 0, 0, 0);
    }
    packet2_chain_open_end(tag, 0, 0);
    packet2_update(tag, draw_finish(tag->next));
    packet2_chain_close_tag(tag);
    unsigned used = packet2_get_qw_count(tag);
    if (used > kTagQw) trap("tag", used, kTagQw);
    syncRange(tag->base, used << 4);
    dma_channel_wait(DMA_CHANNEL_GIF, 0);
    dma_channel_send_packet2(tag, DMA_CHANNEL_GIF, true);
    dma_channel_wait(DMA_CHANNEL_GIF, 0);
  } else if (frameEnd) {
    dma_channel_wait(DMA_CHANNEL_GIF, 0);
  }

  if (stats && pushed > 0) {
    stats->statFlushes++;
    stats->statLinesPushed += pushed;
    stats->statLinesVisible += static_cast<unsigned>(visible);
    stats->statFlushCycles += eeCycles() - t0;
  }
  nSeg = 0;
  nPix = 0;
  nRect = 0;
}

}  // namespace

void begin(const Tyra::M4x4& viewProj, float zNear, float zFar, bool depth, unsigned bias,
           float screenW, float screenH, Tyra::Renderer3DUtility* st) {
  view = viewProj;
  clipZNear = zNear;
  clipZFar = zFar;
  depthOn = depth;
  zBias = bias;
  scrW = screenW;
  scrH = screenH;
  stats = st;
  nSeg = 0;
  nPix = 0;
  nRect = 0;
  parts[0] = Tyra::M4x4::Identity;
  nParts = 1;
  curPart = 0;
  begun = true;
}

void push(const Tyra::Vec4& a, const Tyra::Vec4& b, const Tyra::Color& c) {
  if (!begun) return;
  if (nSeg >= kMaxSeg) send(false, static_cast<unsigned>(nSeg + nPix));
  Seg& s = segs[nSeg++];
  s.a = a;
  s.b = b;
  s.c = c;
  s.part = curPart;
}

void pushScreen(float x0, float y0, float x1, float y1, const Tyra::Color& c) {
  if (!begun) return;
  if (nPix >= kMaxScreen) send(false, static_cast<unsigned>(nSeg + nPix));
  Pix& s = pix[nPix++];
  s.x0 = x0;
  s.y0 = y0;
  s.x1 = x1;
  s.y1 = y1;
  s.c = c;
}

void pushScreenRect(float x0, float y0, float x1, float y1, const Tyra::Color& c) {
  if (!begun) return;
  if (nRect >= kMaxRect) send(false, static_cast<unsigned>(nSeg + nPix + nRect));
  Pix& s = rects[nRect++];
  s.x0 = x0;
  s.y0 = y0;
  s.x1 = x1;
  s.y1 = y1;
  s.c = c;
}

void beginPart(const Tyra::M4x4& localToWorld) {
  if (!begun) return;
  if (nParts >= kMaxParts) {
    send(false, static_cast<unsigned>(nSeg + nPix));
    parts[0] = Tyra::M4x4::Identity;
    nParts = 1;
    curPart = 0;
  }
  parts[nParts] = localToWorld;
  curPart = nParts;
  nParts++;
}

void endPart() { curPart = 0; }

void flush() {
  if (!begun) return;
  send(true, static_cast<unsigned>(nSeg + nPix));
}

// M16: StaPip's program cache was uploaded over the line program; send it
// again at the next submit (same address). A program that did not fit stays
// on the EE clip.
void invalidateProgram() {
  if (gVuState == 1) gVuState = 0;
}

}  // namespace Lines
}  // namespace Racer
