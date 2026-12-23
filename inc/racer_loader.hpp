#pragma once
// Wheel loader prototype (plan M1). Articulated frame on the ute's running
// gear: the ute's tire spec and track, and a hydrostatic drive whose top
// speed comes from the ute's pump and axle-motor tables. M5: the drive and
// the lift and tilt cylinders run on the hydraulic circuit (Hydraulics).
//
// Frames: the rear frame carries the engine and cab, the front frame the
// arms and bucket, joined by the articulation pin. Car-style yaw: forward is
// (sin yaw, 0, cos yaw). Lengths are world units (1.22 per metre).

#include <tyra>

#include "racer_adt.hpp"
#include "racer_damage.hpp"
#include "racer_hydraulics.hpp"

namespace Racer {

struct LoaderInput {
  float steer;  // -1..1, stick right = +1
  float drive;  // -1..1, + forward (hydrostatic pedal)
  float lift;   // -1..1, + raise
  float tilt;   // -1..1, + rack back (curl), - dump
};

class WheelLoader {
 public:
  // Geometry.
  static constexpr float kLr = 1.25F;        // rear axle -> articulation pin
  static constexpr float kLf = 1.25F;        // pin -> front axle
  static constexpr float kHalfTrack = 0.915F;  // ute track
  static constexpr float kArticMax = 0.70F;  // 40 deg each way
  static constexpr float kArmPivotZ = 0.45F; // front-frame local, from the pin
  static constexpr float kArmPivotY = 1.55F; // above wheel-centre height
  static constexpr float kArmLen = 2.60F;
  static constexpr float kLiftMin = -0.80F;
  static constexpr float kLiftMax = 0.85F;
  static constexpr float kTiltMin = -0.95F;  // full dump
  static constexpr float kTiltMax = 0.70F;   // racked back
  static constexpr float kBucketHalfW = 1.08F;
  // Bucket side profile (u along the floor, w up), origin at the pin.
  static constexpr int kProfileN = 5;
  static const float kProfile[kProfileN][2];  // lip, heel, back low, back top, spill guard

  void place(float x, float z, float yaw, float tireRadius);
  void warp(float x, float z, float yaw);
  void update(float dt, const LoaderInput& in);

  // Bucket geometry helpers (world space, valid after update/place).
  Tyra::Vec4 bucketPoint(float u, float w, float x) const;
  Tyra::Vec4 armPoint(float z, float y, float x) const;  // front-frame local
  // Bucket point in front-frame local (z forward, y up).
  void bucketLocal(float u, float w, float* z, float* y) const;
  float struckCapacityM3() const { return capStruckM3; }
  float heapedCapacityM3() const { return capStruckM3 * 1.25F; }
  float fill() const;  // load volume / struck capacity

  // State (public for drawing and tests).
  float tireR = 0.40F;
  float rWs[4] = {0.0F, 0.0F, 0.0F, 0.0F};  // hill-sweep: smoothed R / cos(slope) per tire
  float rx = 0.0F, rz = 0.0F;  // rear axle centre (ground plane)
  float yawR = 0.0F;
  float artic = 0.0F;          // front yaw = yawR + artic
  float speed = 0.0F;          // units/s along the rear frame
  float slideLat = 0.0F;       // side-slope slide, m/s to the right
  float swash = 0.0F;          // hydrostatic pump stroke, -1..1
  float vMaxPerSwash = 0.0F;   // units/s at full stroke, from the ute tables
  float lift = -0.35F;         // arm angle (rad) from front-frame forward
  float tilt = 0.0F;           // bucket floor angle (rad) to front-frame forward
  float wheelSpin = 0.0F;
  int loadG = 0;               // material in the bucket (snow + dirt), grams
  float cutThisFrameM3 = 0.0F;  // volume of this frame's bite, at its own density
  float loadM3 = 0.0F;         // its volume
  int loadSoilG = 0;           // the dirt part of loadG
  float loadSoilM3 = 0.0F;     // the dirt part of loadM3
  int cutThisFrameG = 0;
  int dumpedThisFrameG = 0;
  long long cutTotalG = 0;
  long long dumpedTotalG = 0;
  bool scooping = false;
  int gradedThisFrameG = 0;
  long long gradedTotalG = 0;
  bool grading = false;
  int relaxFrames = 0;
  int relaxX = 0, relaxZ = 0;  // cell the settling box is centred on
  int relaxBox[4] = {0, 0, 0, 0};  // cells still moving last frame
  bool relaxBoxValid = false;
  bool relaxSkip = false;  // last pass was expensive: rest a frame
  bool relaxHeavy = false;  // this frame ran an expensive slump pass

  // Hydraulics (M5) and what the machine is pushing against.
  Hydraulics hyd;
  // M11: when the lip pours over this bed, the load goes into the truck.
  DumpTruck* bed = nullptr;
  // Damage (M9): the lift cap hoses, a loose rock, the oil stain.
  Damage dmg;
  bool dmgInit = false;
  bool bucketGrounded = false;  // groundBucket lifted the arms last frame
  // digdepth: full bucket driven into snow shoves it ahead (grams this frame / total).
  int pushedThisFrameG = 0;
  long long pushedTotalG = 0;
  float penAllPrevM = 0.0F;   // bucket depth in ground after last frame's cut
  long long blockedFrames = 0;
  void hoseEnds(int i, Tyra::Vec4* a, Tyra::Vec4* b) const;
  void stepDamage(float dt);
  static constexpr float kMassKg = 3500.0F;       // machine, empty bucket
  static constexpr float kArmMassKg = 250.0F;     // both arms, COG mid-arm
  static constexpr float kBucketMassKg = 200.0F;
  float digResistN = 0.0F;     // this frame's cutting / pushing resistance
  float rollResistN = 0.0F;
  float liftLoadPa = 0.0F, tiltLoadPa = 0.0F;
  // EE cycles last update: dig resistance, pose + tires, cut/dump/grade, slump.
  unsigned int costCyc[4] = {0, 0, 0, 0};

  // Solved pose.
  Tyra::Vec4 rearAxle, joint, frontAxle;
  Tyra::Vec4 rF, rR, rU;  // rear frame basis (fwd, right, up)
  Tyra::Vec4 fF, fR, fU;  // front frame basis
  Tyra::Vec4 wheel[4];    // 0 RL, 1 RR, 2 FL, 3 FR centres
  Tyra::Vec4 rAxle;       // rear axle's own right (it oscillates in roll)
  // M6 rigid body: pin height (units), heave rate (m/s), pitch (nose up +)
  // and roll (right side down +) of the body, their rates, the rear axle's
  // roll relative to the body, and each tire's load (N).
  float bodyY = 0.0F, bodyVy = 0.0F;
  float pitch = 0.0F, pitchRate = 0.0F;
  float roll = 0.0F, rollRate = 0.0F;
  float axleRoll = 0.0F;
  float wheelLoadN[4] = {0.0F, 0.0F, 0.0F, 0.0F};
  float wheelLoadF[4] = {0.0F, 0.0F, 0.0F, 0.0F};  // machine-feel: low-passed, for packing
  int packSinkMilli = 0;
  // Parked with the brake on, the tire patches do not slide: the ground is
  // read where they stopped, not where a pitching body would put them.
  bool contactHeld = false;
  float contactX[4] = {0.0F, 0.0F, 0.0F, 0.0F};
  float contactZ[4] = {0.0F, 0.0F, 0.0F, 0.0F};       // tire packing this frame (sinkage, milli-units, all cells)
  Tyra::Vec4 lip;         // bucket lip centre
  Tyra::Vec4 lipPrev;
  bool lipPrevValid = false;

 private:
  float capStruckM3 = 0.0F;
  void buildPose(float axleRollR);
  void stepBody(float dt);
  void settleBody();
  Tyra::Vec4 centreOfMass() const;
  void groundBucket();
  void scoop();
  void pushSnow(const Tyra::Vec4& move);
  float bucketDepthM(bool pack, float lipBiteM = 0.0F);
  bool cuttingNow = false;   // this frame's groundBucket: mouth cutting with room
  void clampBucketPost(float lift0, float tilt0);
  void dump(float dt);
  void grade();
  void packUnderWheels();
  float digResistance() const;
};

}  // namespace Racer
