#pragma once
// Plan M13a: a compact track loader (skid steer), ~3.6 t. Two rubber tracks
// turn it by speed difference (it scrubs sideways, so turning costs
// traction), vertical-lift arms raise a quick-attach plate, and one aux
// circuit runs whatever hangs on it. Two attachments:
//  - bucket (0.8 m3 struck): the lip scoops what it passes into the bucket,
//    curl holds the load, dump pours it ahead of the lip;
//  - angle snow blade (2.3 m): carries a load in front like the dozer's
//    blade; the aux circuit swings it +-25 degrees and the angled blade
//    casts the load off its trailing end into a windrow.
// Lift, curl and aux share one 80 L/min pump (split by demand); the track
// motors have their own pump. Metres in the machine frame; world points in
// world units (1.22 per metre).

#include <tyra>
#include "racer_slope.hpp"

namespace Racer {

struct SkidInput {
  float trackL, trackR;  // -1..1, + forward
  float lift;            // -1..1, + raise the arms
  float tilt;            // -1..1, + curl (rack back), - dump
  float aux;             // -1..1, blade angle: + swings the right end back
};

class SkidSteer {
 public:
  enum Attach { Bucket = 0, Blade = 1 };

  static constexpr float kGaugeM = 1.55F;
  static constexpr float kContactM = 1.60F;
  static constexpr float kShoeM = 0.32F;
  static constexpr float kTrackHM = 0.55F;
  static constexpr float kMassKg = 3600.0F;
  static constexpr float kBucketKg = 280.0F;
  static constexpr float kBladeKg = 360.0F;
  static constexpr float kPivotF0 = 1.40F;     // lift pivot ahead of the frame centre (arms down; selfclip:
                                               // 0.95/1.12 put the racked-back bucket inside the track fronts,
                                               // so the joint guard refused a full curl at ground level)
  static constexpr float kPivotFRise = 0.50F;  // it swings forward as the arms rise (vertical lift)
  static constexpr float kArmMaxM = 3.10F;     // pivot height at full lift
  static constexpr float kArmMinM = -0.30F;    // arms down: the edge digs 0.3 m under the track bottom
  static constexpr float kLipReachM = 0.85F;   // pivot to bucket lip
  static constexpr float kBucketWM = 1.85F;
  static constexpr float kBucketCapM3 = 1.0F;  // heaped
  static constexpr float kBladeWM = 2.30F;
  static constexpr float kBladeHM = 0.75F;
  static constexpr float kBladeCapM3 = 1.1F;
  static constexpr float kBladeReachM = 0.55F;
  static constexpr float kAngleMax = 0.436F;   // 25 degrees
  static constexpr float kCurlMin = -1.00F;    // full dump
  static constexpr float kCurlMax = 0.60F;

  void place(float x, float z, float yaw);
  void warp(float x, float z, float yaw);
  void update(float dt, const SkidInput& in);
  // Swap attachment (arms and attachment must be down; the test and the
  // game call it when parked).
  bool setAttach(Attach a);  // false (no change) while anything is in the attachment

  Tyra::Vec4 trackPoint(float fwd, float up, float right) const;  // metres, frame
  float widthM() const { return attach == Bucket ? kBucketWM : kBladeWM; }
  float capM3() const { return attach == Bucket ? kBucketCapM3 : kBladeCapM3; }
  float edgeF() const;                 // cutting edge ahead of the frame centre (m), at the centre
  float edgeUpM() const;               // edge height above the track bottom (m)
  Tyra::Vec4 edgePoint(float lat) const;  // lat metres along the edge line, world
  float fill() const { return loadM3 / capM3(); }
  // Selfclip: how far (m) the bucket stays off the tracks, body and cab with
  // the arms at armM and the bucket at curlA; negative inside.
  float bucketClearance(float armM, float curlA) const;
  bool bodyHeld = false;  // lift or curl was slowed or held off the machine's own body
  float loadKg() const { return static_cast<float>(loadG[0] + loadG[1] + loadG[2]) * 0.001F; }
  static constexpr int kSwapResidueG = 20000;  // a scrape this small is set down by a swap
  int loadTotalG() const { return loadG[0] + loadG[1] + loadG[2]; }

  // State.
  Attach attach = Bucket;
  float x = 0.0F, z = 0.0F, yaw = 0.0F;
  float trackV[2] = {0.0F, 0.0F};
  float groundV = 0.0F;
  float slideV = 0.0F;  // sliding down the fall line (m/s, + forward): steeper than the grip holds
  float slideLat = 0.0F;  // hill-sweep: fall-line slide to the right (m/s)
  float yawRate = 0.0F;
  float trackPhase[2] = {0.0F, 0.0F};
  float baseY = 0.0F, pitch = 0.0F, roll = 0.0F;
  TrackSeat seat;  // machine-feel: followed seat height / pitch / roll
  float armH = 0.0F;    // lift pivot height above the track bottom (m)
  float rideM = 0.0F;   // of armH, what riding up rising ground added (given back as it falls away)
  // digdepth: arms / curl held this frame (the bucket would have gone deeper
  // into ground it cannot take).
  bool edgeBlocked = false;
  float penAllPrevM = 0.0F;  // bucket depth in any ground after last frame's cut
  long long blockedFrames = 0;
  float curl = 0.0F;    // bucket floor angle (rad), + racked back; blade pitch trim
  float angle = 0.0F;   // blade angle (rad), + right end back
  int loadG[3] = {0, 0, 0};  // snow, soil, rubble (grams) in the bucket or ahead of the blade
  float loadM3Slot[3] = {0.0F, 0.0F, 0.0F};  // exact cut volume per material (m^3)
  float loadM3 = 0.0F;
  float loadDens[3] = {250.0F, 1500.0F, 1800.0F};
  // Books.
  long long cutG[3] = {0, 0, 0};
  long long dumpedG = 0, spilledG = 0, droppedG = 0, castG = 0;
  int cutThisFrameG = 0, dumpThisFrameG = 0, spillThisFrameG = 0, dropThisFrameG = 0, castThisFrameG = 0;
  // Forces and hydraulics (this frame).
  float fLoadN = 0.0F, fCutN = 0.0F, fRollN = 0.0F, fGradeN = 0.0F, fResN = 0.0F, fTracN = 0.0F;
  float driveP = 0.0F, liftP = 0.0F, tiltP = 0.0F, auxP = 0.0F;
  float auxFlowLmin = 0.0F;  // the shared pump's demand this frame (L/min, capped by the pump)
  float flowShare = 1.0F;    // 1 = every function at full rate
  bool stalled = false, slipping = false;
  float reliefLmin = 0.0F;
  float edgeGapM = 0.0F;     // edge above the ground ahead (+) or below (-)
  float scrub = 0.0F;        // turning's share of the traction (0..1)
  int relaxFrames = 0;
  int relaxX = 0, relaxZ = 0;
  int relaxRow = 0, relaxBand = 8;
  int ridgeRow = 0;
  int sBox[4] = {0, 0, 0, 0};
  bool sValid = false;
  int sAcc[4] = {0, 0, 0, 0};
  bool sAccValid = false;
  bool relaxHeavy = false;
  int ridgeFailed = 0;  // columns that cracked so far
  int ridgeBox[4] = {0, 0, 0, 0};
  int packSinkMilli = 0;
  unsigned int costCyc[4] = {0, 0, 0, 0};
  Tyra::Vec4 tF, tR, tU, origin;
  float travelM = 0.0F;

 private:
  bool prevValid = false;
  void buildPose();
  void seatOnGround(float dt);
  void rideAttachment(float liftCmd);
  void packUnderTracks();
  float faceResistance();
  void drive(float dt, const SkidInput& in);
  void cut();
  float edgeDepthM(float ah, float cu, unsigned mask, bool pack);
  void clampEdge(float armH0, float curl0);
  void floorCut(float armH0, float curl0);
  void dump(float dt);
  void castAndSpill(float movedM);
  void dropBlade(float dt);
  void settle();
  void depositStrip(int mat, int g, float f0, float f1, float lat0, float lat1, int* placed, bool pile = false);
  void addLoad(int m, int g, float vol);
  void subLoad(int m, int put);
  float attachKg() const { return attach == Bucket ? kBucketKg : kBladeKg; }
};

}  // namespace Racer
