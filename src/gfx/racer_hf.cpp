#include "gfx/racer_hf.hpp"

#include <stdio.h>

#include "gfx/racer_gfx.hpp"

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
  // 16 fine + 6 detail + the ring.
  void* list[24];
  int nlist = 0;
  int rebuilt = 0;
  if (nBatches < 0 || nBatches > 24) trap("batches", static_cast<unsigned>(nBatches), 24);
  for (int i = 0; i < nBatches; i++) {
    Batch& b = batches[i];
    if (b.count == 0) continue;
    bool quads = b.quads;
    rebuilt += Gfx::chainUpdate(b.chain, b.verts, b.colors, b.count, b.reserve, quads,
                                quads ? progQuad : progTri, quads ? maxQuad : maxTri,
                                b.dirty ? *b.dirty : true);
    if (b.dirty) *b.dirty = false;
    if (nlist >= 24) trap("list", static_cast<unsigned>(nlist), 24);
    list[nlist++] = *b.chain;
  }
  if (nlist > 0) Gfx::sendFrame(mvp, zMethod, list, nlist);
  return rebuilt;
}

}  // namespace Hf
}  // namespace Racer
