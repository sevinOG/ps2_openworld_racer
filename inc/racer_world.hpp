#pragma once
// Playable world half-extent. The clamp is a square from -half to +half on
// x and z. Master's snow map is 2 km x 2 km (1000 m). The big-map lead
// changes this one number (2000 m for about 4 km x 4 km); the HUD and the
// world clamp both read it.

#include "racer_terrain.hpp"

namespace Racer {
namespace World {

constexpr float kHalfMetres = 1000.0F;
constexpr float kHalfUnits = kHalfMetres * Terrain::kUnitsPerMetre;

}  // namespace World
}  // namespace Racer
