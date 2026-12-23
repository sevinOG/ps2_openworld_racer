#pragma once
// World landmarks for the snow map: jump ramps, a gully bridge, a cabin
// village, a frozen lake, and trail poles. Placement lives in data tables
// in racer_landmarks.cpp so the big-map lead can move them when bounds grow.
// Meshes are cheap Solid quads, distance-culled. Pine / boulder count is
// capped by RACER_PROP_BUDGET (default 24). Ride surfaces sit on top of
// Terrain::heightAt for the ute and the walker; dig and machines keep using
// the terrain height.

#include <tyra>

namespace Racer {
namespace Landmarks {

// Highest of the terrain and any landmark deck / ice / ramp under (x, z).
float rideY(float x, float z);

// Push a circle of radius r out of cabin walls. No-op in the spawn yard.
void block(float* x, float* z, float r);

// Emit culled meshes into the Solid Body batch. Call after Solid::begin
// and before Solid::drawAll. No heap traffic. look is the camera target,
// used to drop landmarks behind the camera.
void draw(const Tyra::Vec4& cam, const Tyra::Vec4& look);

}  // namespace Landmarks
}  // namespace Racer
