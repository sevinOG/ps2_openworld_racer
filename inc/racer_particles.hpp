#pragma once
// V4: pooled snow / dirt spray particles (alpha quads drawn in the Solid
// Shadow batch, just before drawAll sends it).
//
// Emitters are the machines' ground shadows: Solid::shadow() (and the
// excavator's own blob, via Particles::ground) reports the footprint each
// time the machine is built. A footprint that moved since last frame means
// the machine is driving, so it kicks spray behind its tracks / wheels; one
// that sits on edited (dug) ground throws a little extra dirt and snow.
// No per-machine draw code changes are needed.

#include "racer_solid.hpp"

namespace Racer {
namespace Particles {

// Called from the shadow builders with the footprint centre (world) and
// half extents in world units.
void ground(const Solid::V3& centre, const Solid::V3& fwd, float hfW, float hrW);
// Simulate one frame and append the live particles to the Solid Shadow batch.
void updateAndDraw();
int liveCount();

}  // namespace Particles
}  // namespace Racer
