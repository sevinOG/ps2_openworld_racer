#pragma once

// Springy chase camera for the off-road buggy. Lags the chassis, looks
// ahead along velocity, stays above the terrain, and damps vertical
// motion while the buggy is airborne.

namespace Racer {
namespace BuggyCam {

struct State {
  float x, y, z;
  float lx, ly, lz;
  float vx, vy, vz;
  float lvx, lvy, lvz;
  float followY;
  float shake;
  float shakeT;
  float shakePh;
  float fallPeak;
  float shakeX, shakeY, shakeZ;
  int wasAir;
  int primed;
};

struct Target {
  float x, y, z;
  float vx, vy, vz;
  float yaw;
  float pitch;
  float lookYaw;
  float lookPitch;
  int airborne;
  float landImpact;  // downward speed at the landing frame, else 0
};

void reset(State* s, const Target* t);
void update(State* s, const Target* t, float dt);

}  // namespace BuggyCam
}  // namespace Racer
