#pragma once
// Plan M13b: a motor grader, ~14 t. Front-wheel steer, tandem drive at the
// rear, and the blade slung mid-frame on a circle (swings +-90 degrees), with
// lift and tilt (cross slope) of its own. The wheelbase bridges bumps, so
// the blade planes the surface to a line while the wheels follow the ground.
// The blade carries a little of what it cuts (hold) and fills the low spots
// it passes at its own edge height; surplus slides off the trailing end into
// a windrow. A front wing plow (right side) clears a swath of snow into a
// windrow beyond it. Metres in the machine frame (origin = the circle's
// centre on the frame plane); world points in world units (1.22 per metre).

#include <tyra>
#include "racer_slope.hpp"

namespace Racer {

struct GraderInput {
  float drive;   // -1..1, + forward
  float steer;   // -1..1, + right
  float lift;    // -1..1, + raise the blade
  float tilt;    // -1..1, + raise the right end
  float circle;  // -1..1, + swings the right end back
  float wing;    // -1..1, + lower the wing plow
};

class Grader {
 public:
  static constexpr float kWheelbaseM = 6.0F;
  static constexpr float kRearF = -3.4F;       // tandem centre behind the circle
  static constexpr float kFrontF = 2.6F;       // front axle ahead of it
  static constexpr float kTrackM = 2.30F;
  static constexpr float kWheelR = 0.55F;
  static constexpr float kMassKg = 14000.0F;
  static constexpr float kBladeKg = 900.0F;
  static constexpr float kBladeWM = 3.70F;
  static constexpr float kBladeHM = 0.65F;
  static constexpr float kBladeF = 0.25F;      // moldboard edge ahead of the circle centre
  static constexpr float kHoldM3 = 0.30F;      // what the blade carries; the surplus slides off
  static constexpr float kBladeMinM = -0.35F;  // blade edge below the frame plane
  static constexpr float kBladeMaxM = 0.55F;
  static constexpr float kTiltMax = 0.14F;     // rad
  static constexpr float kCircleMax = 1.5708F;
  static constexpr float kSteerMax = 0.55F;
  // Front wing plow: edge strip right of the front axle, windrow beyond it.
  static constexpr float kWingF = 4.0F;
  static constexpr float kWingLat0 = 1.25F, kWingLat1 = 3.15F;
  static constexpr float kWingMinM = -0.62F, kWingMaxM = 0.60F;
  static constexpr int kSwapNone = 0;

  void place(float x, float z, float yaw);
  void warp(float x, float z, float yaw);
  void update(float dt, const GraderInput& in);

  Tyra::Vec4 trackPoint(float fwd, float up, float right) const;  // metres, frame
  // Blade edge point at lateral position s (m along the blade, - left), world.
  Tyra::Vec4 edgePoint(float s) const;
  float edgeF(float s) const;   // forward position of the edge at s (frame m)
  float edgeUp(float s) const;  // height above the frame plane at s (frame m)
  float edgeLat(float s) const; // lateral position at s
  float fill() const { return loadM3 / 1.3F; }
  float loadKg() const { return static_cast<float>(loadG[0] + loadG[1] + loadG[2]) * 0.001F; }
  int loadTotalG() const { return loadG[0] + loadG[1] + loadG[2]; }
  Tyra::Vec4 wingEdgePoint(float lat) const;

  // State.
  float x = 0.0F, z = 0.0F, yaw = 0.0F;  // the circle's centre
  float v = 0.0F;                        // signed ground speed
  float slideV = 0.0F;   // fall-line slide along the heading (m/s, + forward)
  float slideLat = 0.0F;  // fall-line slide to the right (m/s)
  float steerA = 0.0F;                   // front wheel angle (rad), + right
  float yawRate = 0.0F;
  float wheelPhase = 0.0F;
  float baseY = 0.0F, pitch = 0.0F, roll = 0.0F;
  SeatFollow seat;  // hill-sweep: smoothed seat height
  float bladeH = 0.0F;   // blade centre edge height above the frame plane (m)
  float tilt = 0.0F;     // cross slope of the blade (rad), + raises the right end
  float circle = 0.0F;   // blade angle (rad), + right end back
  float wingH = kWingMaxM;
  int loadG[3] = {0, 0, 0};  // snow, soil, rubble ahead of the blade
  float loadM3 = 0.0F;
  float loadDens[3] = {250.0F, 1500.0F, 1800.0F};
  int wingG[3] = {0, 0, 0};  // on the wing plow, on its way to the windrow
  // Books.
  long long cutG[3] = {0, 0, 0}, filledG[3] = {0, 0, 0};
  long long spilledG = 0, castG = 0, droppedG = 0, wingCutG = 0, wingPlacedG = 0;
  int cutThisFrameG = 0, fillThisFrameG = 0, spillThisFrameG = 0, castThisFrameG = 0, dropThisFrameG = 0;
  int wingCutThisFrameG = 0, wingPlacedThisFrameG = 0;
  // Forces and pressures (this frame).
  float fLoadN = 0.0F, fCutN = 0.0F, fWingN = 0.0F, fRollN = 0.0F, fGradeN = 0.0F, fResN = 0.0F, fTracN = 0.0F;
  float driveP = 0.0F, liftP = 0.0F, circleP = 0.0F, wingP = 0.0F;
  bool stalled = false, slipping = false;
  float edgeGapM = 0.0F;
  int relaxFrames = 0;
  int relaxX = 0, relaxZ = 0;
  int relaxRow = 0, relaxBand = 8;
  int ridgeRow = 0;
  int sBox[4] = {0, 0, 0, 0};
  bool sValid = false;
  int sAcc[4] = {0, 0, 0, 0};
  bool sAccValid = false;
  bool relaxHeavy = false;
  int ridgeFailed = 0;
  int ridgeBox[4] = {0, 0, 0, 0};
  int packSinkMilli = 0;
  unsigned int costCyc[4] = {0, 0, 0, 0};
  Tyra::Vec4 tF, tR, tU, origin;
  float travelM = 0.0F;

 private:
  bool prevValid = false;
  void buildPose();
  void seatOnGround(float dt);
  void packUnderWheels();
  float faceResistance();
  float wingResistance();
  void drive(float dt, const GraderInput& in);
  void work(float dt);  // blade: cut above the edge, fill below it
  void shed(float movedM);
  void dropBlade(float dt);
  void wingWork();
  void settle();
  void depositStrip(int mat, int g, float f0, float f1, float lat0, float lat1, int* placed, bool pile = false);
};

}  // namespace Racer
