#pragma once
// Terrain VU1 sender. The first cut still MSCALS Tyra's reject programs
// (cull-quad / cull-colour) over the expanded mesh. The microprogram in
// racer_hf_vu1.vclpp replaces that path; RACER_HF_OFF and RACER_GROUND_TRIS
// stay on this one.

#include <tyra>

namespace Racer {
namespace Hf {

struct Batch {
  void** chain;
  Tyra::Vec4* verts;
  Tyra::Color* colors;
  unsigned count;
  unsigned reserve;
  bool quads;
  bool* dirty;
};

// Record or reuse one cached chain per batch, then send the frame: MVP,
// the untextured GEQUAL options, a CALL per chain, VIF FLUSH, END.
// Returns how many chains were rebuilt.
int sendReject(const Tyra::M4x4& mvp, unsigned zMethod, Batch* batches,
               int nBatches, unsigned progQuad, unsigned progTri,
               unsigned maxQuad, unsigned maxTri);

}  // namespace Hf
}  // namespace Racer
