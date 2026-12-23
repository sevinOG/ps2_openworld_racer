#pragma once
// Plan M7: a tracked hydraulic excavator (8 t midi class). Tracks on a
// rigid undercarriage that sits on the snow (and packs it), an upper house
// that slews on the swing ring, and a boom, stick and bucket each driven by
// its own cylinder. The bucket's side profile is a closed shape; whatever
// solid lies inside it as it cuts (teeth leading or mouth leading) goes into
// the bucket, so a deep drag cuts a full slot and a level drag under a roof
// cuts a tunnel. The cylinders run on one load-sharing pump: digging
// resistance at the teeth sets each cylinder's pressure, and past the
// 300 bar relief that cylinder stalls and its flow heats the oil.
//
// Geometry is in metres in the boom plane (r out from the swing axis, y up
// from the bottom of the tracks); world points are world units (1.22 per
// metre). Yaw as the car's: forward is (sin yaw, 0, cos yaw).

#include <tyra>
#include "racer_slope.hpp"

namespace Racer {

struct ExcavatorInput {
  float trackL, trackR;  // -1..1, + forward
  float swing;           // -1..1, + to the right (clockwise from above)
  float boom;            // -1..1, + raise
  float stick;           // -1..1, + out (crowd away)
  float bucket;          // -1..1, + curl in, - open / dump
};

class Excavator {
 public:
  // Undercarriage.
  static constexpr float kGaugeM = 1.85F;     // track centre to centre
  static constexpr float kTrackLenM = 2.80F;  // idler to sprocket
  static constexpr float kContactM = 2.20F;   // on the ground
  static constexpr float kShoeM = 0.45F;
  static constexpr float kTrackHM = 0.70F;
  static constexpr float kRingM = 0.95F;      // swing ring above the ground
  // Front attachment, boom plane (metres from the swing axis / ground).
  static constexpr float kFootR = 0.40F;
  static constexpr float kFootY = 1.45F;
  static constexpr float kBoomM = 3.90F;
  static constexpr float kStickM = 2.10F;
  static constexpr float kBucketM = 1.00F;    // pin to cutting lip
  static constexpr float kToothU = 1.13F;     // drawn tooth tip along pin->lip
  static constexpr float kToothV = -0.03F;    // drawn tooth tip perpendicular
  static constexpr float kBucketHalfWM = 0.375F;
  static constexpr int kProfileN = 6;
  static const float kProfile[kProfileN][2];  // (u along pin->teeth, v to the shell)
  // Joint limits: boom from horizontal, stick and bucket relative.
  static constexpr float kQ1Min = -0.60F, kQ1Max = 1.15F;
  static constexpr float kQ2Min = -2.75F, kQ2Max = -0.40F;
  static constexpr float kQ3Min = -2.60F, kQ3Max = 0.65F;
  static constexpr float kMassKg = 8000.0F;
  static constexpr float kBoomKg = 420.0F, kStickKg = 230.0F, kBucketKg = 180.0F;
  // M15: swing top speed (rad/s at full lever, warm oil) and the swing
  // brake's deceleration for the house's present inertia (load and reach).
  static constexpr float kSwingMaxR = 0.90F;
  float swingBrakeAcc() const { return swingBrakeA; }

  void place(float x, float z, float yaw);
  void warp(float x, float z, float yaw);
  void update(float dt, const ExcavatorInput& in);

  // Boom-plane helpers (metres).
  void jointsRY(float q1, float q2, float q3, float* r1, float* y1, float* r2, float* y2,
                float* rt, float* yt) const;
  // World point of a boom-plane point (r, y) at lateral x (metres, + right).
  Tyra::Vec4 planePoint(float r, float y, float x) const;
  // World point of a bucket-profile point (u, v) at lateral x.
  Tyra::Vec4 bucketPoint(float u, float v, float x) const;
  Tyra::Vec4 housePoint(float fwd, float up, float right) const;  // metres, house frame
  Tyra::Vec4 trackPoint(float fwd, float up, float right) const;  // metres, undercarriage frame
  // Inverse kinematics for the test operator: joint angles that put the
  // teeth at (r, y) with the bucket chord at absolute angle a3. False if out
  // of reach (then the nearest reachable pose).
  bool solveIK(float r, float y, float a3, float* q1, float* q2, float* q3) const;
  float struckCapacityM3() const { return capStruckM3; }
  float heapedCapacityM3() const { return capStruckM3 * 1.25F; }
  float fill() const { return capStruckM3 > 0.0F ? loadM3 / capStruckM3 : 0.0F; }
  // Teeth in the boom plane (metres) and the chord's absolute angle.
  float tipR() const { return tipRm; }
  float tipY() const { return tipYm; }
  float chordAngle() const { return q1 + q2 + q3; }
  // M15: what the bucket holds at its present tilt (m3): heaped with the
  // mouth up, less as it tips toward vertical, nothing once it faces down.
  float holdCapacityM3() const;
  // Selfclip: how far (m) the stick and bucket stay off the house, cab and
  // undercarriage at joint angles (a1, a2r, a3r); negative inside.
  float bodyClearance(float a1, float a2r, float a3r) const;

  // State.
  float x = 0.0F, z = 0.0F;   // undercarriage centre (world units)
  float yaw = 0.0F;           // tracks
  float swing = 0.0F;         // house relative to tracks, + clockwise
  float swingRate = 0.0F;
  // M15: the house's slew inertia (kg m^2), the swing brake's deceleration,
  // and a small compliance angle (ring, motor and boom flex) that rocks the
  // house a little behind its swing when it speeds up or stops.
  float swingInertia = 0.0F;
  float swingBrakeA = 1.0F;
  float swingWob = 0.0F, swingWobV = 0.0F;
  // M15: valve spools ease open and shut (operator lever -> spool), and the
  // load tilt the undercarriage takes from a loaded, reached-out front.
  float spoolCur[3] = {0.0F, 0.0F, 0.0F};
  float loadTilt = 0.0F;
  float cutHoldT = 0.0F;   // just cut: the face holds the load in the bucket
  float powerW = 0.0F;     // hydraulic power the moving cylinders draw
  bool powerLimited = false;
  bool bodyHeld = false;   // a joint was slowed or held off the machine's own body
  int spilledThisFrameG = 0;
  long long spilledTotalG = 0;
  float q1 = 0.3F, q2 = -2.2F, q3 = -1.6F;
  float trackV[2] = {0.0F, 0.0F};  // m/s, left / right
  float slideV = 0.0F, slideLat = 0.0F;  // fall-line slide, m/s (+ forward, + right)
  float groundV = 0.0F;  // hill-sweep: speed over the ground along the heading, m/s
  float trackPhase[2] = {0.0F, 0.0F};
  float baseY = 0.0F;         // bottom of the tracks (world units)
  TrackSeat seat;  // machine-feel: followed seat height / pitch / roll
  float pitch = 0.0F, roll = 0.0F;
  int loadG = 0, loadSoilG = 0;
  float loadM3 = 0.0F, loadSoilM3 = 0.0F;
  int cutThisFrameG = 0, dumpedThisFrameG = 0;
  long long cutTotalG = 0, dumpedTotalG = 0, cutSoilTotalG = 0;
  // Hydraulics: pressure each cylinder needs (Pa, + resists the motion),
  // their speeds, relief flow and the oil.
  float digResistN = 0.0F;    // at the teeth, against their motion
  float cylP[3] = {0.0F, 0.0F, 0.0F};
  float qRate[3] = {0.0F, 0.0F, 0.0F};  // joint rates this frame, rad/s
  bool stalled[3] = {false, false, false};
  float reliefLmin = 0.0F;
  float pumpLmin = 0.0F;
  float oilC = 40.0F;
  float heatW = 0.0F;
  float ambientC = -10.0F;
  float viscCst = 46.0F;
  int relaxFrames = 0;
  int relaxX = 0, relaxZ = 0;
  int relaxBox[4] = {0, 0, 0, 0};
  bool relaxBoxValid = false;
  int relaxRow = 0, relaxBand = 41;
  int relaxAcc[4] = {0, 0, 0, 0};
  bool relaxAccValid = false;
  bool relaxHeavy = false;
  int packSinkMilli = 0;
  unsigned int costCyc[4] = {0, 0, 0, 0};  // hydraulics, pose+tracks, cut/dump, slump
  // Basis (valid after update/place).
  Tyra::Vec4 tF, tR, tU;  // undercarriage
  Tyra::Vec4 hF, hR, hU;  // house
  Tyra::Vec4 origin;      // swing axis at the bottom of the tracks
  Tyra::Vec4 tipW, tipPrevW;
  bool tipPrevValid = false;
  // digdepth: the arms were held this frame because the bucket would have
  // gone deeper into ground it cannot take (full, not leading, or rock).
  bool bucketBlocked = false;
  float penAllPrevM = 0.0F;  // shell depth in ground after last frame's cut
  long long blockedFrames = 0;

 private:
  float capStruckM3 = 0.0F;
  float tipRm = 0.0F, tipYm = 0.0F;
  float tipPrevRm = 0.0F, tipPrevYm = 0.0F;
  void buildPose();
  void seatOnGround(float dt);
  void packUnderTracks();
  void hydraulics(float dt, const ExcavatorInput& in);
  void cut();
  float bucketDepthM(float a1, float a2, float a3, unsigned mask, bool pack);
  void clampBucket(float q1o, float q2o, float q3o);
  void dump(float dt);
  int pour(int want, float u, float v);
};

}  // namespace Racer
