#pragma once
// Compact 4-wheel articulated dump truck (plan M11). Reuses the loader's
// tires, articulation and hydrostatic drive. The cab unit is in front; the
// pin and the tipping body trail it. A hoist cylinder on the work circuit
// (the lift spool) raises the body, and the load slides out the tail.

#include <tyra>

#include "racer_hydraulics.hpp"

namespace Racer {

struct AdtInput {
  float steer;  // -1..1, stick right = +1
  float drive;  // -1..1, + forward (hydrostatic pedal)
  float hoist;  // -1..1, + raise the body
};

class DumpTruck {
 public:
  static constexpr float kLc = 1.30F;         // cab axle -> pin (behind the cab)
  static constexpr float kLb = 1.50F;         // pin -> body axle
  static constexpr float kHalfTrack = 0.915F;
  static constexpr float kArticMax = 0.55F;
  static constexpr float kHoistMin = 0.0F;
  static constexpr float kHoistMax = 1.05F;   // ~60 deg
  static constexpr float kHeadZ = -0.20F;     // body-frame, pin is 0, cab at +z
  static constexpr float kTailZ = -2.85F;
  static constexpr float kBodyHalfW = 1.05F;
  static constexpr float kFloorY = 0.55F;     // floor above the pin, body down
  static constexpr float kBodyH = 0.85F;      // side-wall height
  static constexpr float kStruckM3 = 2.50F;
  static constexpr float kMassKg = 4200.0F;   // empty
  static constexpr float kBodyMassKg = 600.0F;

  void place(float x, float z, float yaw, float tireRadius);
  // Move the truck and plant it. Keeps the bed load, hoist and hydraulics.
  void warp(float x, float z, float yaw);
  void update(float dt, const AdtInput& in);

  // Pour-point over the open bed, body nearly down.
  bool containsPour(float x, float y, float z) const;
  // Take mass into the body (grams). Returns how much fit.
  int receive(unsigned char mat, int massG, unsigned short dens);
  float struckCapacityM3() const { return kStruckM3; }
  float fill() const { return kStruckM3 > 0.0F ? loadM3 / kStruckM3 : 0.0F; }

  // Body-frame point (z along cab-forward, y up, x right), with hoist applied.
  Tyra::Vec4 bedPoint(float z, float y, float x) const;
  Tyra::Vec4 cabPoint(float z, float y, float x) const;

  float tireR = 0.40F;
  float cx = 0.0F, cz = 0.0F;  // cab axle on the ground plane
  float yawC = 0.0F;
  float artic = 0.0F;          // body yaw = yawC + artic
  float speed = 0.0F;
  float slideLat = 0.0F;       // side-slope slide, m/s to the right
  float swash = 0.0F;
  float hoist = 0.0F;          // rad, 0 = down
  float wheelSpin = 0.0F;
  int loadG = 0, loadSoilG = 0;
  float loadM3 = 0.0F, loadSoilM3 = 0.0F;
  int receivedThisFrameG = 0, dumpedThisFrameG = 0;
  long long receivedTotalG = 0, dumpedTotalG = 0;
  int relaxFrames = 0;
  int relaxX = 0, relaxZ = 0;
  unsigned int costCyc[4] = {0, 0, 0, 0};

  Hydraulics hyd;
  float hoistLoadPa = 0.0F;
  float rollResistN = 0.0F;
  float bodyY = 0.0F, pitch = 0.0F, roll = 0.0F;

  Tyra::Vec4 cabAxle, joint, bodyAxle;
  Tyra::Vec4 cF, cR, cU;  // cab frame
  Tyra::Vec4 bF, bR, bU;  // body frame
  Tyra::Vec4 wheel[4];    // 0 CL, 1 CR, 2 BL, 3 BR
  Tyra::Vec4 tail;

 private:
  void buildPose();
  void plant();
  void tip(float dt);
  float hoistTau() const;  // N m about the tail hinge, load trying to lower it
};

}  // namespace Racer
