#pragma once
// Persistent VU1 DMA chains for the ground. The tags are built once and
// REF the vertex and colour arrays; a later frame that did not write those
// arrays sends the same chain. StaPipCore is not involved.

#include <tyra>

// packet2_t is a typedef of an untagged struct in the SDK. A forward
// `struct packet2_t` is a different type and the EE compiler rejects it.
#include <packet2.h>

namespace Racer {
namespace Gfx {

// Write dirty EE data-cache lines covering [p, p+bytes) back to RAM.
// REF DMA reads RAM, not the cache. This is not FlushCache(0).
void syncRange(const void* p, unsigned bytes);

// VU1 microprogram address of Tyra's cull-colour program (triangles) or
// the racer cull-colour-quad program. Matches the upload order in
// StaPipQBufferRenderer::setProgramsCache (quad patch).
unsigned cullProgram(bool quads);

// slot is an owned chain (null until the first build). reserveVerts sizes
// the packet once so later frames reset it instead of allocating.
// Returns 1 when the tags were rewritten, 0 when the cached chain is reused.
// count 0 returns 0 and does not allocate.
int chainUpdate(void** slot, Tyra::Vec4* verts, Tyra::Color* colors,
                unsigned count, unsigned reserveVerts, bool quads,
                unsigned program, unsigned maxVerts, bool dirty);

// One DMA list: MVP unpack (the 4 matrix qwords copied into the packet),
// the same options/GS TEST StaPip's sendObjectData uploads, a CALL to each
// cached chain, a VIF FLUSH so the last xgkick has reached the GIF, then END.
// chains[i] is the pointer stored in the slot by chainUpdate.
void sendFrame(const Tyra::M4x4& mvp, unsigned zMethod, void** chains,
               int nChains);

}  // namespace Gfx
}  // namespace Racer
