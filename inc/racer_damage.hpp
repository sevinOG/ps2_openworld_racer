#pragma once
// Damage model (plan M9), first slice: hydraulic hoses on a machine can be
// hit (rocks, debris). A hose's health falls with the hit impulse over a
// threshold and, once weakened, with the pressure it carries; its stage
// (weep, pinhole, burst) sets a leak orifice the hydraulic circuit sees.
// Leaked oil leaves the tank (integer mL books) and stains the ground under
// the leak. Cheap: a handful of capsules per machine, tested only against
// the few loose rocks near it.

#include <tyra>

namespace Racer {

enum HoseStage { HoseOk = 0, HoseWeep = 1, HosePinhole = 2, HoseBurst = 3 };

struct Hose {
  const char* name;
  // Ends in the machine frame that carries it (z fwd, y up, x right), units.
  float z0, y0, x0, z1, y1, x1;
  float radiusU;
  float health;
  int stage;
  bool removed;  // M10: taken off at the bench, the line is open
};

// A loose rock (sphere) falling under gravity.
struct Rock {
  Tyra::Vec4 pos, vel;
  float radiusU = 0.0F;
  float massKg = 0.0F;
  bool live = false;
  bool resting = false;
  int hits = 0;
};

class Damage {
 public:
  static constexpr int kHoseN = 2;  // 0: left lift cap line, 1: right
  // Impulse a hose shrugs off, and health lost per N s above it.
  static constexpr float kHitThresholdNs = 150.0F;
  static constexpr float kHitPerNs = 1.0F / 400.0F;
  // A weakened hose (health under kFatigueBelow) loses health with the
  // square of its pressure over the relief setting.
  static constexpr float kFatigueBelow = 0.60F;
  static constexpr float kFatigueRate = 0.25F;  // per s at relief pressure
  // Leak orifice per stage (m^2 of CdA).
  static constexpr float kWeepCdA = 2.0e-8F;
  static constexpr float kPinholeCdA = 3.0e-7F;
  static constexpr float kBurstCdA = 2.5e-5F;
  static constexpr float kOpenLineCdA = 6.0e-5F;  // M10: hose off, fitting open
  // Oil film the leak leaves in the snow: mL per stained cell (0.01 m^2 x 2 mm).
  static constexpr int kStainMlPerCell = 20;
  static constexpr int kStainMax = 1024;

  Hose hose[kHoseN];
  Rock rock;
  // Last hit.
  float lastHitNs = 0.0F;
  int lastHitHose = -1;
  int stageChanged = -1;  // hose whose stage changed this frame, else -1
  // Stain bookkeeping.
  int stainCells = 0;
  int stainNewThisFrame = 0;
  int stainCx = 0, stainCz = 0;
  bool stainOrigin = false;
  int stainRing = 0;  // next ring (cells) to visit

  void init();
  static int stageFor(float health);
  // Health lost to an impulse on hose i; returns the new stage.
  int hit(int i, float impulseNs);
  // Pressure the lift cap lines carry this frame.
  void fatigue(float dt, float capPa, float reliefPa);
  // Combined leak area of the lift cap lines (m^2 CdA).
  float liftCapLeakCdA() const;
  int worstStage() const;
  // M10 bench service: take a hose off (the line is open), fit a new one
  // from the catalog (health 1, OK).
  void removeHose(int i);
  void installHose(int i);
  // Drop a rock (world units, kg).
  void dropRock(const Tyra::Vec4& pos, float radiusU, float massKg);
  // Step the rock against the ground and the hoses (world ends a/b each).
  void stepRock(float dt, const Tyra::Vec4* hoseA, const Tyra::Vec4* hoseB);
  // Stain the ground around a cell so that the stained area covers the oil
  // leaked so far (mL); at most maxNew cells this frame.
  void stain(float x, float z, long long leakedMl, int maxNew);
};

const char* hoseStageName(int s);

}  // namespace Racer
