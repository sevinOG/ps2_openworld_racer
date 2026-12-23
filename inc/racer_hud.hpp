#pragma once
// Corner minimap: heading-up radar, north tick, nearby landmarks.
// Screen lines and one panel rect; no textures. Toggle lives in the game.

#include <tyra>

namespace Racer {
namespace Hud {

enum BlipKind : unsigned char {
  BlipHill = 0,
  BlipBench = 1,
  BlipMachine = 2,
  BlipPlace = 3,
  BlipCabin = 4,
  BlipBridge = 5,
  BlipLake = 6,
  BlipRamp = 7,
  BlipPole = 8,
  BlipGate = 9
};

struct Blip {
  float x, z;
  unsigned char kind;
};

// Named places the map lead can move with the world. Hills match the
// terrain generator peaks on master.
extern const Blip kPlaces[];
extern const int kPlaceCount;

// heading is car-style yaw: 0 faces +z (north on this map).
void drawMinimap(float px, float pz, float heading, const Blip* blips, int n,
                 float screenW, float screenH);

// North-up full map. World square comes from World::kHalfMetres.
// trail is the pole loop in travel order. pick is the highlighted
// fast-travel row (0 yard, 1 village, 2 bridge, 3 lake, 4 race start).
void drawFullMap(float px, float pz, float heading, const Blip* blips, int n,
                 const float* trailX, const float* trailZ, int trailN, int pick,
                 float screenW, float screenH);

// World xz to the full-map pixel used by drawFullMap.
void fullMapToScreen(float wx, float wz, float screenW, float screenH, float* sx,
                     float* sy);

}  // namespace Hud
}  // namespace Racer
