#pragma once
// World landmarks for the snow map: jump ramps, a gully bridge, a cabin
// village, a frozen lake, and trail poles. Placement lives in data tables
// in racer_landmarks.cpp so the big-map lead can move them when bounds grow.
// Meshes are cheap Solid quads, distance-culled. Pine / boulder count is
// capped by RACER_PROP_BUDGET (default 32). Ride surfaces sit on top of
// Terrain::heightAt for the ute and the walker; dig and machines keep using
// the terrain height.

#include <tyra>

namespace Racer {
namespace Landmarks {

// Highest of the terrain and any landmark deck / ice / ramp under (x, z).
float rideY(float x, float z);
float rideYOver(float x, float z, float baseH);

// Push a circle of radius r out of cabin walls. No-op in the spawn yard.
void block(float* x, float* z, float r);

// Emit culled meshes into the Solid Body batch. Call after Solid::begin
// and before Solid::drawAll. No heap traffic. look is the camera target,
// used to drop landmarks behind the camera.
void draw(const Tyra::Vec4& cam, const Tyra::Vec4& look);
// Pines and boulders emitted by the last draw(). For the autodrive log.
int lastDrawnProps();

// Register cabin boxes, trail-pole capsules, bridge side rails, the summit
// beacon, and nearby pines and boulders with BuggyHit. Props come from the
// same nearby-prop query the draw uses. Ramps and lake ice stay drivable.
// Call after BuggyHit::reset() and before BuggyHit::rebuild().
void addSolids(float focusX, float focusZ);

enum MarkKind : unsigned char {
  MarkCabin = 0,
  MarkBridge = 1,
  MarkLake = 2,
  MarkRamp = 3,
  MarkPole = 4
};

struct Mark {
  float x, z;
  unsigned char kind;
};

// Copy landmark table positions for the HUD. Returns the count written.
int fillMarks(Mark* out, int cap);

// Grand Alpine Loop trail poles, in travel order. Returns the count written.
int fillTrail(float* x, float* z, int cap);

}  // namespace Landmarks
}  // namespace Racer
