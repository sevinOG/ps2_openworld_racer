#pragma once

#include <math.h>

// Wax-bench trace logic, kept free of Tyra types so it can be unit-tested on
// the host (see /workspace/trace_test.cpp on the dev box).
//
// The guide triangle has three edges (a->tip, b->tip, a->b, the same order the
// bench draws them). Each edge is split into kSamples bins. While Square is
// held, every bin the cursor passes over (within kTolerance of the edge) is
// inked. Bins stay inked; nothing here ever clears them. The bench clears
// them when a part completes and then ignores the held stroke until Square
// is released (traceLatched in updateCraft()).

namespace Racer {
namespace BenchTrace {

constexpr int kSamples = 8;  // bins per edge
constexpr int kEdges = 3;
constexpr unsigned int kFull = (1u << (kEdges * kSamples)) - 1u;
// World units either side of an edge that still counts as "on the line".
// The bench camera shows about 45-50 px per unit, so this is ~20 px.
constexpr float kTolerance = 0.42F;
// Longest sub-step when sweeping the cursor's motion over one frame, so a fast
// stick at a low frame rate cannot jump over a bin.
constexpr float kSweepStep = 0.05F;
// Cursor speed at full stick, world units per real second.
constexpr float kCursorSpeed = 2.4F;

struct Pt {
  float x;
  float z;
};

// Inks the bins near point (px, pz). ends[e][0] -> ends[e][1] is edge e.
inline unsigned int markPoint(unsigned int bits, const Pt ends[kEdges][2],
                              float px, float pz) {
  for (int e = 0; e < kEdges; e++) {
    float vx = ends[e][1].x - ends[e][0].x;
    float vz = ends[e][1].z - ends[e][0].z;
    float len2 = vx * vx + vz * vz;
    if (len2 < 1.0e-6F) continue;
    float t = ((px - ends[e][0].x) * vx + (pz - ends[e][0].z) * vz) / len2;
    if (t < 0.0F) t = 0.0F;
    if (t > 1.0F) t = 1.0F;
    float dx = px - (ends[e][0].x + vx * t);
    float dz = pz - (ends[e][0].z + vz * t);
    if (dx * dx + dz * dz > kTolerance * kTolerance) continue;
    int s = static_cast<int>(t * static_cast<float>(kSamples));
    if (s >= kSamples) s = kSamples - 1;
    bits |= 1u << (e * kSamples + s);
  }
  return bits;
}

// Inks every bin along the cursor's path from (x0, z0) to (x1, z1).
inline unsigned int sweep(unsigned int bits, const Pt ends[kEdges][2],
                          float x0, float z0, float x1, float z1) {
  float dx = x1 - x0;
  float dz = z1 - z0;
  int steps = static_cast<int>(sqrtf(dx * dx + dz * dz) / kSweepStep) + 1;
  if (steps > 160) steps = 160;
  for (int i = 0; i <= steps; i++) {
    float f = static_cast<float>(i) / static_cast<float>(steps);
    bits = markPoint(bits, ends, x0 + dx * f, z0 + dz * f);
  }
  return bits;
}

}  // namespace BenchTrace
}  // namespace Racer
