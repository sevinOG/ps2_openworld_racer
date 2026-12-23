#pragma once
// Plan M8: a crawler dozer (D6 class, 20 t). Tracks on a rigid frame that
// sits on the ground (and packs snow), a semi-U blade ahead on lift and
// tilt cylinders, and a three-shank ripper behind.
//
// The blade's cutting edge takes whatever lies above it as the machine
// moves (snow, soil, rubble; rock it cannot cut) and the material rides in
// front of the blade as its load. Past the blade's capacity it spills off
// both ends (windrows), and a little leaks off the ends as it is carried;
// lifting the blade or backing up leaves the load as a pile. The tracks are
// hydrostatic: the push needed (load sliding on the ground, the cutting
// face, the ripper, rolling and grade) sets the drive pressure, the engine's
// power limits speed, and at the 450 bar relief (or the tracks' grip) the
// machine stalls. Metres in the machine frame; world points in world units.

#include <tyra>
#include "racer_slope.hpp"

namespace Racer {

struct DozerInput {
  float trackL, trackR;  // -1..1, + forward
  float lift;            // -1..1, + raise the blade
  float tilt;            // -1..1, + right end up
  float ripper;          // -1..1, + raise the shanks, - lower
};

class Dozer {
 public:
  static constexpr float kGaugeM = 1.98F;
  static constexpr float kTrackLenM = 3.30F;
  static constexpr float kContactM = 2.67F;
  static constexpr float kShoeM = 0.56F;
  static constexpr float kTrackHM = 0.85F;
  static constexpr float kBladeWM = 3.26F;    // semi-U blade
  static constexpr float kBladeHM = 1.40F;
  static constexpr float kBladeF = 2.55F;     // cutting edge, ahead of the frame centre
  static constexpr float kBladeCapM3 = 5.6F;  // SAE heaped
  static constexpr float kRipF = -2.45F;      // shank tips, behind the frame centre
  static constexpr float kRipMaxM = 0.65F;    // deepest the shanks go
  static constexpr int kShanks = 3;
  static constexpr float kShankSpacingM = 1.0F;
  static constexpr float kMassKg = 20000.0F;
  static constexpr float kBladeKg = 2400.0F;
  static constexpr float kLiftMinM = -0.55F;  // edge below the track bottom
  static constexpr float kLiftMaxM = 1.15F;
  static constexpr float kTiltMaxM = 0.35F;   // right end above the left

  void place(float x, float z, float yaw);
  void warp(float x, float z, float yaw);
  void update(float dt, const DozerInput& in);

  Tyra::Vec4 trackPoint(float fwd, float up, float right) const;  // metres, frame
  // Cutting edge at lateral `lat` (metres, + right), world.
  Tyra::Vec4 edgePoint(float lat) const;
  float edgeUpM(float lat) const { return bladeH + tiltM * lat / (0.5F * kBladeWM); }
  float fill() const { return loadM3 / kBladeCapM3; }
  float loadKg() const { return static_cast<float>(loadG[0] + loadG[1] + loadG[2]) * 0.001F; }
  int loadTotalG() const { return loadG[0] + loadG[1] + loadG[2]; }

  // State.
  float x = 0.0F, z = 0.0F, yaw = 0.0F;
  float trackV[2] = {0.0F, 0.0F};  // commanded track speeds after the drive (m/s)
  float groundV = 0.0F;            // the frame's speed over the ground (m/s)
  float slideV = 0.0F;   // fall-line slide along the heading (m/s, + forward)
  float slideLat = 0.0F;  // fall-line slide to the right (m/s)
  float trackPhase[2] = {0.0F, 0.0F};
  float baseY = 0.0F, pitch = 0.0F, roll = 0.0F;
  TrackSeat seat;  // machine-feel: followed seat height / pitch / roll
  float bladeH = 0.6F;  // edge height above the track bottom (m)
  float tiltM = 0.0F;
  float ripD = 0.0F;    // shank tip depth below the track bottom (m), 0 = up
  // Load in front of the blade: snow, soil, rubble grams; loose volume.
  int loadG[3] = {0, 0, 0};
  float loadM3Slot[3] = {0.0F, 0.0F, 0.0F};
  float loadM3 = 0.0F;
  float loadDens[3] = {250.0F, 1500.0F, 1800.0F};
  // Books.
  long long cutG[3] = {0, 0, 0};
  long long spilledG = 0, droppedG = 0, rippedG = 0;
  int cutThisFrameG = 0, spillThisFrameG = 0, dropThisFrameG = 0, ripThisFrameG = 0;
  // Forces and hydraulics (this frame).
  float fLoadN = 0.0F, fCutN = 0.0F, fRipN = 0.0F, fRollN = 0.0F, fGradeN = 0.0F;
  float fResN = 0.0F, fTracN = 0.0F;
  float rockPenM = 0.0F;   // deepest the edge is into rock
  float driveP = 0.0F;     // drive (push) pressure, Pa
  float liftP = 0.0F;      // blade lift cylinders, Pa
  float ripP = 0.0F;       // ripper cylinders, Pa
  bool stalled = false;    // drive at the relief
  bool slipping = false;   // tracks spinning (grip below the push)
  float reliefLmin = 0.0F;
  float oilC = 40.0F, heatW = 0.0F, ambientC = -10.0F;
  float edgeGapM = 0.0F;   // edge above the ground ahead (+) or below (-), centre
  int relaxFrames = 0;
  int relaxX = 0, relaxZ = 0;
  int relaxRow = 0, relaxBand = 21;
  int ridgeRow = 0;
  int sBox[4] = {0, 0, 0, 0};    // cells still settling (relax sweeps it)
  bool sValid = false;
  int sAcc[4] = {0, 0, 0, 0};
  bool sAccValid = false;
  // Everything touched since the slump last came to rest. A sweep that
  // finds the shrunken box still only ends the slump once a sweep of this
  // whole box moves nothing too (the shrink used to strand windrows and the
  // trench's start, standing at 45-70 degrees, until the next pass).
  int sPass[4] = {0, 0, 0, 0};
  bool sPassValid = false;
  bool sOnPass = false;
  int sIdle = 0;  // frames since the blade last touched anything
  int ridgeFailed = 0;     // columns that cracked so far
  int ridgeBox[4] = {0, 0, 0, 0};
  bool relaxHeavy = false;
  int packSinkMilli = 0;
  unsigned int costCyc[4] = {0, 0, 0, 0};  // drive, pose+tracks, blade+ripper, slump+ridges
  Tyra::Vec4 tF, tR, tU, origin;
  float travelM = 0.0F;
  // Heap drop (blade lifted): the load is laid down once, as a heap at
  // repose in front of where the blade was, a band of rows per frame.
  bool heapOn = false;
  int heapBox[4] = {0, 0, 0, 0};  // world cells
  int heapRow = 0;

 private:
  bool prevValid = false;
  float prevEdgeY = 0.0F;
  // Heap shape, frozen when the drop starts (world units / frame axes).
  float heapCx = 0.0F, heapCz = 0.0F, heapFx = 0.0F, heapFz = 1.0F;
  float heapH = 0.0F, heapS = 0.6F, heapLc = 0.0F, heapVol = 0.0F;
  int heapG[3] = {0, 0, 0};
  float heapAcc[3] = {0.0F, 0.0F, 0.0F};
  void startHeap();
  void heapRows();
  void buildPose();
  void seatOnGround(float dt);
  void packUnderTracks();
  float faceResistance();
  float ripResistance();
  void drive(float dt, const DozerInput& in);
  void cut();
  void spill(float dt, float movedM);
  void drop(float dt);
  void ripCells();
  void addLoad(int m, int g, float vol);
  void subLoad(int m, int put);
  void settle();
  void depositStrip(int mat, int g, float f0, float f1, float lat0, float lat1, int* placed, bool pile = false,
                    float wallM = 0.30F);
};

}  // namespace Racer
