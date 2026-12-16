#pragma once
// Bucket penetration (burn/digdepth): a bucket may only be inside ground it
// is cutting this frame. Machines test their edge / shell points against the
// materials they cannot remove right now (all of them when the bucket is
// full, not leading, or racked; rock when it is cutting) and back the arms
// out instead of letting the shell sink through terrain it never took.

#include "racer_terrain.hpp"

namespace Racer {
namespace Dig {

// -DRACER_DIG_LEGACY builds the old behaviour (A/B test builds only).
#ifdef RACER_DIG_LEGACY
constexpr bool kEnabled = false;
#else
constexpr bool kEnabled = true;
#endif

// Slack (m) before a bucket counts as inside ground: the heel sits a few cm
// under the lip's cut line and the cut is sampled per 0.10 m cell.
constexpr float kTolM = 0.08F;

constexpr unsigned kMaskAll = 0xFu;
inline constexpr unsigned maskOf(unsigned char mat) { return 1u << mat; }
constexpr unsigned kMaskRock = 1u << Terrain::MatRock;
constexpr unsigned kMaskRockRubble = (1u << Terrain::MatRock) | (1u << Terrain::MatRubble);

// Bearing pressure under a bucket pressed onto loose snow packs it this far
// (kg/m^3) before the snow carries it (same law as the tires near 30 kPa).
constexpr unsigned short kBucketPackDens = 380;

// How deep (world units) the point lies inside solid of a material in
// `mask`, measured up to the top of the contiguous solid above it; 0 when
// it is in air or in material it may pass. With `packSnow`, a top snow
// span the point is inside is first packed to kBucketPackDens (stored chunks
// only, saturating, mass unchanged), so the bucket settles into loose snow
// as far as the snow compresses and no farther.
float depthIn(float x, float y, float z, unsigned mask, bool packSnow);

// A full bucket driven at a face (burn/dozer, scoop-and-carry): it takes
// nothing and shoves nothing (shoving the snow above the lip a cell ahead
// every frame threw a loader's worth of heap around per second). The face
// is a wall: its cutting resistance tripled plus a fixed 40 kN, more than a
// 3.5 t machine's tires hold, once it stands over 5 cm above the edge. Any
// bucket machine (loader, skid steer) should use this with its own face
// sample, and treat snow as solid to the full shell.
constexpr float kWallFaceM = 0.05F;
inline float fullBucketResistN(float cutN, float faceM) {
  return faceM > kWallFaceM ? 3.0F * cutN + 40000.0F : 3.0F * cutN;
}

}  // namespace Dig
}  // namespace Racer
