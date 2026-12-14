#pragma once
// Plan M5: hydraulic and thermal core. One engine shaft turns two pumps:
//  * the hydrostatic drive loop (the ute's 75 cc variable pump feeding both
//    55 cc axle motors in parallel), a closed loop whose pressure is a state:
//      dp/dt = beta/V * (Q_pump - Q_motors - Q_leak - Q_relief)
//    coupled to the machine's speed through the motors, solved implicitly
//    (linearised, a few sub-steps a frame) so the stiff oil stays stable;
//  * the work circuit: a fixed gear pump through an open-centre valve bank
//    to the Z-bar lift and tilt cylinders. Oil there is solved in the stiff
//    limit (no oil volume): each frame the pump pressure is found where the
//    pump's flow equals bypass + cylinder + relief flows, with cylinder flow
//    from the load pressure, the valve orifices and the hoses' friction.
// Both relieve at 420 bar. Every watt that does not become motion (relief,
// throttling, hose friction, leakage, mechanical losses) heats one lumped
// oil mass, which the hydraulic coolers dump to the air. Viscosity follows
// the oil's temperature (ASTM D341 / Walther from the VG 46 data), so cold
// oil loses most of the pump's pressure in the hoses and the cylinders
// crawl. All SI inside (Pa, m^3/s, m, N, kg, K).

namespace Racer {

struct HydraulicsInput {
  float swash;       // drive pump stroke, -1..1
  float liftSpool;   // -1..1, + raise
  float tiltSpool;   // -1..1, + rack back
  float liftLoadPa;  // pressure the lift cylinders need to hold the arms
  float tiltLoadPa;  // ... the tilt cylinder (signed: + resists racking back)
  bool liftStopHi, liftStopLo;  // cylinder bottomed out at an end
  bool tiltStopHi, tiltStopLo;
  float massKg;      // machine + load
  float resistN;     // digging + rolling resistance (opposes motion)
  float gradeN;      // gravity along the heading (+ pushes forward)
  float capLeakCdA = 0.0F;  // M9: leak on the lift cap lines (m^2 CdA), 0 = sound
  bool liftRestLo = false;  // M9: arms resting (bucket on the ground): cannot sink
  float tractionMaxN = 0.0F;  // most the tires can push or brake on this ground (0 = no limit)
};

struct HydraulicsState {
  // Drive loop.
  float speedMs = 0.0F;      // machine speed along the rear frame
  float driveP = 0.0F;       // loop pressure (Pa), A minus B side
  float driveQReliefM3s = 0.0F;
  float tractionN = 0.0F;
  float motorDisp = 1.0F;    // drive motors' stroke over their minimum (1 .. kMotorDispMax)
  bool wheelSpin = false;    // the push is past the tires' grip
  // Work circuit.
  float workP = 0.0F;        // pump pressure (Pa)
  float liftVelMs = 0.0F;    // cylinder rod speed, + extend (raise)
  float tiltVelMs = 0.0F;
  float workQReliefM3s = 0.0F;
  float pumpFill = 1.0F;     // work pump filling (cold oil starves the inlet)
  float liftQ = 0.0F, tiltQ = 0.0F, bypassQ = 0.0F;
  // Oil.
  float oilC = 40.0F;
  float viscCst = 46.0F;
  float heatW = 0.0F;        // into the oil this frame
  float coolW = 0.0F;        // out through the coolers
  float reliefHeatW = 0.0F;
  unsigned int stepCycles = 0;  // EE cycles the last step took
  // M9 damage: lift cap line leak and the oil books (whole mL, exact:
  // tankMl + leakedMl stays the fill).
  float capP = 0.0F;         // lift cap pressure (Pa)
  float leakQ = 0.0F;        // out of the cap lines (m^3/s)
  bool capSink = false;      // arms on their stop, pump flow all out the leak
  int tankMl = 12000;
  long long leakedMl = 0;
  long long refilledMl = 0;  // M10: poured in at the bench (tank + leaked = fill + refilled)
  float leakFracMl = 0.0F;
  float tankFill = 1.0F;     // pump inlet covered (1) .. dry (0)
  bool cavitating = false;
};

class Hydraulics {
 public:
  // Sizes (also used by the loader to turn cylinder speed into angles).
  static constexpr float kEngineRpm = 1100.0F;
  static constexpr float kReliefPa = 420.0e5F;
  static constexpr float kLiftAreaM2 = 2.0F * 3.14159265F * 0.0315F * 0.0315F;  // 2 x 63 mm
  static constexpr float kTiltAreaM2 = 3.14159265F * 0.040F * 0.040F;           // 1 x 80 mm
  static constexpr float kLiftLeverM = 0.25F;  // cylinder moment arm about the arm pivot
  static constexpr float kTiltLeverM = 0.22F;  // ... about the bucket pin
  // Reservoir (M9): the pump inlet starts to uncover below kTankLowMl and
  // draws only air at kTankDryMl.
  static constexpr int kTankMl = 12000;
  static constexpr int kTankLowMl = 2500;
  static constexpr int kTankDryMl = 1000;

  void init(float tireRadiusM, float ambientC, float oilC);
  void step(float dt, const HydraulicsInput& in);
  const HydraulicsState& state() const { return st; }
  void setOilC(float c);
  // M10: pour oil into the tank (whole mL, up to the fill); returns mL taken.
  int refill(int ml);
  // Engine off / machine left: the loop relaxes and the machine stands.
  void halt() { st.speedMs = 0.0F; st.driveP = 0.0F; }
  float ambientC() const { return ambC; }
  // Viscosity (cSt) of the VG 46 oil at a temperature.
  static float viscosityCst(float c);

 private:
  HydraulicsState st;
  bool booksInit = false;
  float ambC = -10.0F;
  float kMotor = 0.0F;   // m^3 of motor flow per metre travelled (both motors)
  float walA = 0.0F, walB = 0.0F;
  float workFlow(float pump, const HydraulicsInput& in, float* qLift, float* qTilt,
                 float* qBypass, float* qRelief);
  float cylinderFlow(float pPump, float pLoad, float spool, float area, float returnArea,
                     bool stopped, float sinkCdA = 0.0F);
  // workFlow's lift cap results at the pressure it was last called with.
  float wfLeakQ = 0.0F, wfCapP = 0.0F;
  bool wfSink = false;
};

}  // namespace Racer
