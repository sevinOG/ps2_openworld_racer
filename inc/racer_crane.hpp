#pragma once
// Plan M13c: a crane service truck, ~14.5 t with a knuckle-boom crane behind
// the cab. Front-wheel steer; four outriggers (beam out, jack down) that must
// be set before the crane works; slew, boom elevation, telescope, jib and
// winch circuits; the hook hangs from the jib tip on a rope and swings as a
// pendulum. A load-moment limiter works from the centre of gravity of truck,
// boom and load against the outrigger rectangle: a crane motion that would
// take the margin under kMinMarginM (and make it worse) is refused for that
// frame. Metres in the truck frame (origin mid-wheelbase on the ground plane,
// f forward, r right, u up); world points in world units (1.22 per metre).

#include <tyra>

namespace Racer {

struct CraneInput {
  float drive;    // -1..1, + forward
  float steer;    // -1..1, + right
  float slew;     // -1..1, + slews the boom to the right
  float boom;     // -1..1, + raises the boom
  float extend;   // -1..1, + telescopes out
  float jib;      // -1..1, + raises the jib
  float winch;    // -1..1, + pays rope out (lowers the hook)
  float outrig;   // -1..1, + sets the outriggers (beams out, then jacks down); - stows them
};

class CraneTruck {
 public:
  static constexpr float kWheelbaseM = 4.6F;
  static constexpr float kFrontF = 2.3F, kRearF = -2.3F;
  static constexpr float kTrackM = 2.10F;
  static constexpr float kMassKg = 12000.0F;
  static constexpr float kCraneKg = 2500.0F;   // crane body, stowed boom
  static constexpr float kBoomKgPerM = 90.0F;  // boom and jib
  static constexpr float kHookKg = 40.0F;
  static constexpr float kSlewF = -2.6F, kSlewU = 1.75F;  // slew axis and boom foot
  static constexpr float kBoomBaseM = 5.0F, kBoomExtM = 6.0F, kJibM = 3.0F;
  static constexpr float kElevMin = 0.15F, kElevMax = 1.30F;
  static constexpr float kJibMin = -0.15F, kJibMax = 2.60F;  // jib angle below the boom line (+ bends down)
  static constexpr float kRopeMin = 0.6F, kRopeMax = 9.0F;
  // Outrigger rectangle: forward pair and rear pair at +-(1.05 + 1.40 * beam) laterally.
  static constexpr float kOutF0 = -3.2F, kOutF1 = 1.6F;
  static constexpr float kMinMarginM = 0.35F;
  static constexpr float kBedF = -0.4F, kBedU = 1.15F;  // the load bed between the cab and the crane

  void place(float x, float z, float yaw);
  void warp(float x, float z, float yaw);
  void update(float dt, const CraneInput& in);

  Tyra::Vec4 trackPoint(float fwd, float up, float right) const;
  Tyra::Vec4 boomTip() const;   // jib tip, world
  Tyra::Vec4 hookPoint() const; // the hook, world (the rope hangs from the tip)
  float reachM() const;         // horizontal tip reach from the slew axis
  float tipHeightM() const;     // jib tip above the frame plane
  bool outriggersSet() const { return beam >= 0.995F && jack >= 0.995F; }
  // Centre-of-gravity margin to the nearest outrigger edge (m, + inside), with a hook load of loadKg.
  float marginFor(float slewA, float elev, float ext, float jibA, float loadKg) const;
  float margin() const { return marginFor(slew, elev, ext, jibA, hookLoadKg); }
  // Selfclip: how far (m) the boom and jib stay off the carrier's cab and
  // deck at (slewA, elevA, extA, jibAng); negative inside.
  float bodyClearance(float slewA, float elevA, float extA, float jibAng) const;
  bool bodyHeld = false;  // a boom or jib motion was slowed or held off the carrier

  // State.
  float x = 0.0F, z = 0.0F, yaw = 0.0F;  // origin (mid-wheelbase), world
  float v = 0.0F, steerA = 0.0F, yawRate = 0.0F, wheelPhase = 0.0F;
  float slideV = 0.0F, slideLat = 0.0F;  // fall-line slide, m/s (+ forward, + right)
  float baseY = 0.0F, pitch = 0.0F, roll = 0.0F;
  float beam = 0.0F, jack = 0.0F;  // 0 stowed .. 1 set
  float slew = 0.0F;               // boom azimuth from forward (rad, + right); stowed forward over the bed
  float elev = 1.25F;
  float ext = 0.0F;
  float jibA = -0.10F;
  float rope = 1.0F;
  float swingX = 0.0F, swingZ = 0.0F, swingVX = 0.0F, swingVZ = 0.0F;  // hook offset from the tip (m, world axes)
  float hookLoadKg = 0.0F;  // set by the game while something hangs on the hook
  bool refused = false;     // the limiter stopped a motion this frame
  float lastMargin = 9.0F, minMargin = 9.0F;
  int refusals = 0;
  float driveP = 0.0F, slewP = 0.0F, boomP = 0.0F;
  unsigned int costCyc[4] = {0, 0, 0, 0};
  Tyra::Vec4 tF, tR, tU, origin;
  float travelM = 0.0F;

 private:
  bool prevValid = false;
  Tyra::Vec4 prevTip;
  Tyra::Vec4 tipVel;
  void buildPose();
  void seatOnGround(float dt);
  void drive(float dt, const CraneInput& in);
  void crane(float dt, const CraneInput& in);
  void swing(float dt);
};

}  // namespace Racer
