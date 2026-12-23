#include "racer_race.hpp"

#include <math.h>

#include "gfx/racer_linemodel.hpp"
#include "racer_terrain.hpp"

namespace Racer {
namespace Race {

using Tyra::Color;
using Tyra::Vec4;

namespace {

// Start near the yard, then the south spur and the Grand Alpine Loop.
// Yaw is filled from the direction to the next gate.
Gate gGates[1 + kCheckpointN] = {
    {8.0F, -56.0F, 3.14159265F, 5.2F},     // start / finish, just south of the yard
    {70.0F, -255.0F, 0.0F, 6.0F},          // spawn connector
    {220.0F, -370.0F, 0.0F, 6.5F},         // Timber Valley east
    {480.0F, -280.0F, 0.0F, 6.5F},         // Timber Valley entry
    {600.0F, -20.0F, 0.0F, 6.5F},          // east descent
    {348.0F, 448.0F, 0.0F, 6.5F},          // summit overlook (clear of beacon at 360,440)
    {160.0F, 490.0F, 0.0F, 6.5F},          // ridge traverse
    {-360.0F, 420.0F, 0.0F, 6.5F},         // north lake overlook
    {-500.0F, 250.0F, 0.0F, 6.5F},         // Mirror Lake west rim
    {-235.0F, 215.0F, 0.0F, 6.0F},         // Mirror Lake pier
    {-145.0F, 165.0F, 0.0F, 6.0F},         // cabin village
};

bool gYawReady = false;
bool gRacing = false;
int gNext = 1;
float gLap = 0.0F;
float gBest = -1.0F;
float gSplit[kCheckpointN + 1];
float gBestSplit[kCheckpointN + 1];
float gLastDelta = 0.0F;
bool gHaveSplit = false;
float gPrevX = 0.0F;
float gPrevZ = 0.0F;
bool gPrevValid = false;

void ensureYaw() {
  if (gYawReady) return;
  const int n = 1 + kCheckpointN;
  for (int i = 0; i < n; i++) {
    const Gate& a = gGates[i];
    const Gate& b = gGates[(i + 1) % n];
    gGates[i].yaw = atan2f(b.x - a.x, b.z - a.z);
  }
  gYawReady = true;
}

bool crossed(const Gate& g, float x0, float z0, float x1, float z1) {
  const float fx = sinf(g.yaw);
  const float fz = cosf(g.yaw);
  const float rx = cosf(g.yaw);
  const float rz = -sinf(g.yaw);
  const float s0 = (x0 - g.x) * fx + (z0 - g.z) * fz;
  const float s1 = (x1 - g.x) * fx + (z1 - g.z) * fz;
  if (!(s0 < 0.0F && s1 >= 0.0F)) return false;
  const float lat = (x1 - g.x) * rx + (z1 - g.z) * rz;
  if (fabsf(lat) > g.halfW) return false;
  const float dx = x1 - g.x;
  const float dz = z1 - g.z;
  return dx * dx + dz * dz < (g.halfW + 4.0F) * (g.halfW + 4.0F);
}

void line(const Vec4& a, const Vec4& b, const Color& c) { Lines::push(a, b, c); }

}  // namespace

const Gate& gate(int i) {
  ensureYaw();
  if (i < 0) i = 0;
  if (i > kCheckpointN) i = kCheckpointN;
  return gGates[i];
}

int gateCount() { return 1 + kCheckpointN; }

void resetSession() {
  gRacing = false;
  gNext = 1;
  gLap = 0.0F;
  gHaveSplit = false;
  gPrevValid = false;
}

void update(float dt, float x, float z, bool inBuggy) {
  ensureYaw();
  if (!inBuggy) {
    gPrevValid = false;
    return;
  }
  if (gRacing) gLap += dt;
  if (gPrevValid) {
    if (!gRacing) {
      if (crossed(gGates[0], gPrevX, gPrevZ, x, z)) {
        gRacing = true;
        gNext = 1;
        gLap = 0.0F;
        gHaveSplit = false;
      }
    } else if (gNext >= 1 && gNext <= kCheckpointN) {
      if (crossed(gGates[gNext], gPrevX, gPrevZ, x, z)) {
        gSplit[gNext] = gLap;
        if (gBest >= 0.0F) {
          gLastDelta = gLap - gBestSplit[gNext];
          gHaveSplit = true;
        } else {
          gHaveSplit = false;
        }
        gNext++;
      }
    } else if (crossed(gGates[0], gPrevX, gPrevZ, x, z)) {
      gSplit[0] = gLap;
      if (gBest < 0.0F || gLap < gBest) {
        gBest = gLap;
        for (int i = 0; i <= kCheckpointN; i++) gBestSplit[i] = gSplit[i];
      }
      if (gBest >= 0.0F) {
        gLastDelta = gLap - gBest;
        gHaveSplit = true;
      }
      gRacing = false;
      gNext = 1;
    }
  }
  gPrevX = x;
  gPrevZ = z;
  gPrevValid = true;
}

bool racing() { return gRacing; }
int nextIndex() { return gRacing ? (gNext <= kCheckpointN ? gNext : 0) : 0; }
float lapTime() { return gLap; }
float bestLap() { return gBest; }
float lastSplitDelta() { return gLastDelta; }
bool haveSplit() { return gHaveSplit; }

void drawGates() {
  ensureYaw();
  const int n = gateCount();
  for (int i = 0; i < n; i++) {
    const Gate& g = gGates[i];
    const float gy = Terrain::heightAt(g.x, g.z);
    const float rx = cosf(g.yaw);
    const float rz = -sinf(g.yaw);
    const float h = 3.4F;
    const Color post = (i == 0) ? Color(80.0F, 220.0F, 120.0F)
                                : Color(240.0F, 210.0F, 70.0F);
    const Color bar = (i == 0) ? Color(180.0F, 255.0F, 190.0F)
                               : Color(255.0F, 236.0F, 140.0F);
    Vec4 l0(g.x - rx * g.halfW, gy, g.z - rz * g.halfW);
    Vec4 l1(g.x - rx * g.halfW, gy + h, g.z - rz * g.halfW);
    Vec4 r0(g.x + rx * g.halfW, gy, g.z + rz * g.halfW);
    Vec4 r1(g.x + rx * g.halfW, gy + h, g.z + rz * g.halfW);
    Vec4 peak(g.x, gy + h + 1.1F, g.z);
    line(l0, l1, post);
    line(r0, r1, post);
    line(l1, peak, bar);
    line(peak, r1, bar);
    line(l1, r1, bar);
  }
}

}  // namespace Race
}  // namespace Racer
