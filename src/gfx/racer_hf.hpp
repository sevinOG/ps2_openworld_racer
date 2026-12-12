#pragma once
// Terrain VU1 sender. send() uploads racer_hf_vu1.vclpp and draws a 17x17
// corner grid plus detail and ring quads. sendReject keeps the expanded
// mesh on Tyra's reject programs for RACER_HF_OFF and RACER_GROUND_TRIS.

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

// Terrain program. Grid is a 17x17 corner patch. Quads4 is span detail
// (4 verts, p00 p10 p11 p01). Quads6 is the ring and outer LOD, which stay
// in the 6-vert layout; the program uses corners 0, 1, 2 and 5.
// Flat is the debug grid: full row strips, no mask, no clip.
enum Kind { Grid = 0, Quads4 = 1, Quads6 = 2, Flat = 3 };

struct Mesh {
  void** chain;
  Tyra::Vec4* verts;
  Tyra::Color* colors;
  const unsigned int* mask;
  unsigned count;
  unsigned reserve;
  Kind kind;
  bool* dirty;
};

// Upload the terrain microprogram once (address 0, under the draw-finish
// program) and send meshes through it.
int send(const Tyra::M4x4& mvp, unsigned zMethod, Mesh* meshes, int nMeshes);
// M16: the microprogram was overwritten (Solid::drawAll); re-upload it.
void invalidateProgram();

// Record or reuse one cached chain per batch, then send the frame: MVP,
// the untextured GEQUAL options, a CALL per chain, VIF FLUSH, END.
// Returns how many chains were rebuilt.
int sendReject(const Tyra::M4x4& mvp, unsigned zMethod, Batch* batches,
               int nBatches, unsigned progQuad, unsigned progTri,
               unsigned maxQuad, unsigned maxTri);

}  // namespace Hf
}  // namespace Racer
