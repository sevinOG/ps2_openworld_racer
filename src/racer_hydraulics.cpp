#include "racer_hydraulics.hpp"

#include <math.h>

#include "racer_systems.hpp"

namespace Racer {

namespace {

constexpr float kPi = 3.14159265F;
constexpr float kRho = Systems::kHydraulicFluid.densityKgM3;
constexpr float kG = 9.81F;

// Drive loop: the ute's pump and motors (racer_systems.hpp).
const float kDriveDispM3 = Systems::kPumps[Systems::kPumpHydraulicMain].displacementCc * 1e-6F;
const float kMotorDispM3 = Systems::kMotors[0].displacementCc * 1e-6F;
const float kDiffRatio = Systems::kMotors[0].diffRatio;
constexpr float kLoopVolM3 = 2.5e-3F;    // A + B lines, 19 mm, ~4 m each, plus ports
constexpr float kBetaPa = 1.0e9F;        // effective bulk modulus (oil + hose swell)
constexpr float kMotorEtaHm = 0.92F;     // motor torque efficiency
// Pressure-regulated variable motors: at light load they run at minimum
// stroke (top speed); as the loop pressure climbs past kMotorRegLoPa they
// swing out to kMotorDispMax times that, trading speed for pull (hills,
// pushing a pile). Real hydrostatic loaders regulate the same way.
constexpr float kMotorDispMax = 4.0F;
constexpr float kMotorRegLoPa = 250.0e5F;
constexpr float kMotorRegHiPa = 380.0e5F;
constexpr float kMotorDispRate = 4.0F;  // stroke change per second
constexpr float kDriveLeak = 1.64e-12F;  // m^3/s per Pa at 46 cSt (5% at 420 bar)
constexpr float kDriveCrackPa = 410.0e5F;
constexpr float kDriveReliefK = 9.2e-10F;  // full pump flow 15 bar over crack
constexpr float kLoopHoseM = 8.0F, kLoopHoseD = 0.019F;
constexpr int kDriveSubsteps = 4;

// Work circuit: tandem gear pump, open-centre two-spool valve.
constexpr float kWorkDispM3 = 50.0e-6F;
constexpr float kWorkLeak = 1.0e-12F;     // gear pump slip at 46 cSt
constexpr float kBypassCdA = 2.47e-5F;    // full pump flow at ~6 bar, spools centred
constexpr float kBypassCloseStroke = 0.6F;  // spool stroke where the centre land shuts
constexpr float kPortCdA = 2.14e-5F;      // full stroke: ~8 bar per metering edge
constexpr float kWorkCrackPa = 410.0e5F;
constexpr float kWorkReliefK = 6.1e-10F;
constexpr float kRodRatio = 0.6F;         // annulus / cap area
constexpr float kSupplyHoseM = 3.0F, kWorkHoseM = 3.0F, kHoseD = 0.0127F;
constexpr float kTankHoseM = 2.0F, kTankHoseD = 0.019F;
constexpr float kPumpEtaHm = 0.92F;
// Work pump suction: 1 m of 25 mm hose from the tank, ~0.7 bar of head to
// push oil in. Thick oil cannot fill the pump: its flow falls with the
// suction loss (the real reason cold oil is sluggish).
constexpr float kSuctionM = 1.0F, kSuctionD = 0.025F, kSuctionAvailPa = 0.7e5F;

// Oil and coolers: 17 L of oil plus ~40 kg of steel it soaks; the hydraulic
// loop cooler and the three drain coolers (0.29 m^2 of core) and the tank.
constexpr float kHeatCapJK = 17.0e-3F * kRho * 1880.0F + 40.0F * 460.0F;
constexpr float kCoolerUA = 0.29F * 350.0F + 15.0F;  // W/K

float sq(float x) { return x * x; }
inline unsigned int cyc() {
#ifdef _EE
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
#else
  return 0;
#endif
}

// Hose pressure drop for a flow, Darcy-Weisbach: laminar below Re 2300,
// Blasius above.
float hoseDp(float q, float lenM, float dM, float nuM2s) {
  float aq = fabsf(q);
  if (aq < 1e-9F) return 0.0F;
  float area = 0.25F * kPi * dM * dM;
  float v = aq / area;
  float re = v * dM / nuM2s;
  float f = 64.0F / re;
  if (re > 2300.0F) {
    float fb = 0.316F / sqrtf(sqrtf(re));
    if (fb > f) f = fb;
  }
  return f * lenM / dM * 0.5F * kRho * v * v;
}

// Sharp-edged orifice: dp = rho/2 (q / CdA)^2.
float orificeDp(float q, float cdA) {
  if (cdA < 1e-12F) return 1e12F;
  return 0.5F * kRho * sq(q / cdA);
}

}  // namespace

float Hydraulics::viscosityCst(float c) {
  // ASTM D341: log10(log10(nu + 0.7)) = A - B log10(T), from the 40 / 100 C points.
  static float a = 0.0F, b = 0.0F;
  if (b == 0.0F) {
    float y1 = log10f(log10f(Systems::kHydraulicFluid.viscosityCst40 + 0.7F));
    float y2 = log10f(log10f(Systems::kHydraulicFluid.viscosityCst100 + 0.7F));
    float x1 = log10f(313.15F), x2 = log10f(373.15F);
    b = (y1 - y2) / (x2 - x1);
    a = y1 + b * x1;
  }
  float t = c + 273.15F;
  if (t < 230.0F) t = 230.0F;
  float nu = powf(10.0F, powf(10.0F, a - b * log10f(t))) - 0.7F;
  if (nu > 50000.0F) nu = 50000.0F;
  if (nu < 2.0F) nu = 2.0F;
  return nu;
}

void Hydraulics::init(float tireRadiusM, float ambient, float oil) {
  // The oil books belong to the machine, not to where it is put down: a
  // re-place (summon) keeps the tank level and what has leaked (M10).
  const HydraulicsState keep = st;
  st = HydraulicsState{};
  if (booksInit) {
    st.tankMl = keep.tankMl;
    st.leakedMl = keep.leakedMl;
    st.refilledMl = keep.refilledMl;
    st.leakFracMl = keep.leakFracMl;
  }
  booksInit = true;
  ambC = ambient;
  // Both motors in parallel: flow per metre of travel.
  kMotor = 2.0F * kMotorDispM3 * kDiffRatio / (2.0F * kPi * tireRadiusM);
  setOilC(oil);
}

int Hydraulics::refill(int ml) {
  int room = kTankMl - st.tankMl;
  if (ml > room) ml = room;
  if (ml <= 0) return 0;
  st.tankMl += ml;
  st.refilledMl += ml;
  // The inlet state follows the level now, not at the next step.
  float f = static_cast<float>(st.tankMl - kTankDryMl) / static_cast<float>(kTankLowMl - kTankDryMl);
  st.tankFill = f < 0.0F ? 0.0F : (f > 1.0F ? 1.0F : f);
  st.cavitating = st.tankFill < 1.0F;
  return ml;
}

void Hydraulics::setOilC(float c) {
  st.oilC = c;
  st.viscCst = viscosityCst(c);
}

// Flow into one cylinder from the pump at pPump. pLoad: the pressure the
// fed side needs to hold the load moving that way (negative when the load
// helps). The return side's oil (ratio x the flow in) goes back through its
// metering edge and the tank hose. No flow below the load pressure (the
// load-check valve holds), none at a stop.
float Hydraulics::cylinderFlow(float pPump, float pLoad, float spool, float area,
                               float returnRatio, bool stopped, float sinkCdA) {
  float u = fabsf(spool);
  if (u < 0.02F || stopped || pPump <= pLoad) return 0.0F;
  const float nu = st.viscCst * 1e-6F;
  const float cdA = kPortCdA * u;
  auto need = [&](float q) {
    float qr = q * returnRatio;
    // sinkCdA: the oil goes on out of a leak instead of into a cylinder.
    float load = sinkCdA > 0.0F ? orificeDp(q, sinkCdA) : pLoad;
    return load + hoseDp(q, kSupplyHoseM, kHoseD, nu) + orificeDp(q, cdA) +
           returnRatio * (orificeDp(qr, cdA) + hoseDp(qr, kWorkHoseM, kHoseD, nu) +
                          hoseDp(qr, kTankHoseM, kTankHoseD, nu));
  };
  float lo = 0.0F, hi = kWorkDispM3 * kEngineRpm / 60.0F * 1.2F;
  if (need(hi) <= pPump) return hi;
  for (int i = 0; i < 12; i++) {
    float m = 0.5F * (lo + hi);
    if (need(m) <= pPump) lo = m; else hi = m;
  }
  (void)area;
  return lo;
}

// Flow the work circuit takes at pump pressure p.
float Hydraulics::workFlow(float p, const HydraulicsInput& in, float* qLift, float* qTilt,
                           float* qBypass, float* qRelief) {
  // Lift: raising feeds the caps (rod oil returns), lowering feeds the rods.
  bool up = in.liftSpool > 0.0F;
  float aL = up ? kLiftAreaM2 : kLiftAreaM2 * kRodRatio;
  float pL = up ? in.liftLoadPa : -in.liftLoadPa / kRodRatio;
  *qLift = cylinderFlow(p, pL, in.liftSpool, aL, up ? kRodRatio : 1.0F / kRodRatio,
                        up ? in.liftStopHi : in.liftStopLo);
  // M9: a leak on the cap lines. Off the bottom stop the arms' weight holds
  // the cap at the load pressure and the leak drains it at that pressure.
  // On the stop the arms cannot follow: raising, if the valve cannot
  // out-feed the leak, all its flow goes straight out of the leak (the
  // cap only sees what that orifice holds back); held, the cap is empty.
  wfSink = false;
  wfLeakQ = 0.0F;
  wfCapP = in.liftLoadPa;
  if (up && in.liftStopHi) wfCapP = p;
  const float cda = in.capLeakCdA;
  if (cda > 0.0F) {
    float atLoad = cda * sqrtf(2.0F * fmaxf(in.liftLoadPa, 0.0F) / kRho);
    if (in.liftStopLo || in.liftRestLo) {
      if (up && *qLift <= atLoad) {
        wfSink = true;
        *qLift = cylinderFlow(p, 0.0F, in.liftSpool, aL, 0.0F, false, cda);
        wfLeakQ = *qLift;
        wfCapP = orificeDp(*qLift, cda);
      } else if (!up) {
        wfCapP = 0.0F;
      } else {
        wfLeakQ = atLoad;
      }
    } else {
      float pc = wfCapP > 0.0F ? wfCapP : 0.0F;
      wfLeakQ = cda * sqrtf(2.0F * pc / kRho);
    }
  } else if (in.liftStopLo && !up) {
    wfCapP = 0.0F;
  }
  bool back = in.tiltSpool > 0.0F;
  float aT = back ? kTiltAreaM2 : kTiltAreaM2 * kRodRatio;
  float pT = back ? in.tiltLoadPa : -in.tiltLoadPa / kRodRatio;
  *qTilt = cylinderFlow(p, pT, in.tiltSpool, aT, back ? kRodRatio : 1.0F / kRodRatio,
                        back ? in.tiltStopHi : in.tiltStopLo);
  // The open-centre (bypass) land closes over the first ~60% of a spool's
  // stroke, as on a real metering spool, so pressure builds to the load
  // well before full stick; past that the stroke only meters the port.
  auto centre = [](float s) {
    float o = 1.0F - fabsf(s) * (1.0F / kBypassCloseStroke);
    return o > 0.0F ? o : 0.0F;
  };
  float open = centre(in.liftSpool) * centre(in.tiltSpool);
  *qBypass = kBypassCdA * open * sqrtf(2.0F * fmaxf(p, 0.0F) / kRho);
  *qRelief = p > kWorkCrackPa ? (p - kWorkCrackPa) * kWorkReliefK : 0.0F;
  return *qLift + *qTilt + *qBypass + *qRelief;
}

void Hydraulics::step(float dt, const HydraulicsInput& in) {
  const unsigned int t0 = cyc();
  const float nuRatio = 46.0F / st.viscCst;  // slip grows as oil thins
  const float nu = st.viscCst * 1e-6F;
  float heat = 0.0F, reliefHeat = 0.0F;

  // --- Work circuit (stiff limit): pump flow = what the circuit takes.
  {
    float qGeo = kWorkDispM3 * kEngineRpm / 60.0F;
    float suct = hoseDp(qGeo, kSuctionM, kSuctionD, nu);
    st.pumpFill = suct > kSuctionAvailPa ? kSuctionAvailPa / suct : 1.0F;
    // M9: a low tank uncovers the pump inlet: it draws air, not oil.
    {
      float f = static_cast<float>(st.tankMl - kTankDryMl) /
                static_cast<float>(kTankLowMl - kTankDryMl);
      st.tankFill = f < 0.0F ? 0.0F : (f > 1.0F ? 1.0F : f);
      st.cavitating = st.tankFill < 1.0F;
      st.pumpFill *= st.tankFill;
    }
    qGeo *= st.pumpFill;
    float lo = 0.0F, hi = 460.0e5F;
    float ql = 0.0F, qt = 0.0F, qb = 0.0F, qr = 0.0F;
    for (int i = 0; i < 18; i++) {
      float m = 0.5F * (lo + hi);
      float pump = qGeo - kWorkLeak * nuRatio * m;
      if (workFlow(m, in, &ql, &qt, &qb, &qr) < pump) lo = m; else hi = m;
    }
    float p = 0.5F * (lo + hi);
    workFlow(p, in, &ql, &qt, &qb, &qr);
    st.workP = p;
    st.liftQ = ql;
    st.tiltQ = qt;
    st.bypassQ = qb;
    st.workQReliefM3s = qr;
    bool up = in.liftSpool > 0.0F, back = in.tiltSpool > 0.0F;
    st.liftVelMs = up ? ql / kLiftAreaM2 : -ql / (kLiftAreaM2 * kRodRatio);
    // M9: the leak empties the caps (arms drift down); on the stop with
    // the pump feeding the leak, nothing moves.
    st.capP = wfCapP;
    st.capSink = wfSink;
    st.leakQ = wfLeakQ;
    if (wfSink) {
      st.liftVelMs = 0.0F;
    } else {
      st.liftVelMs -= wfLeakQ / kLiftAreaM2;
    }
    st.leakFracMl += wfLeakQ * dt * 1.0e6F;
    if (st.leakFracMl >= 1.0F) {
      int whole = static_cast<int>(st.leakFracMl);
      if (whole > st.tankMl) whole = st.tankMl;
      st.tankMl -= whole;
      st.leakedMl += whole;
      st.leakFracMl -= static_cast<float>(whole);
      if (st.leakFracMl > 1.0F) st.leakFracMl = 0.0F;  // tank empty: nothing left to lose
    }
    st.tiltVelMs = back ? qt / kTiltAreaM2 : -qt / (kTiltAreaM2 * kRodRatio);
    // Shaft power in, minus work done on the loads, is heat.
    float shaft = p * qGeo / kPumpEtaHm;
    float useful = in.liftLoadPa * kLiftAreaM2 * st.liftVelMs +
                   in.tiltLoadPa * kTiltAreaM2 * st.tiltVelMs;
    heat += shaft - useful;
    reliefHeat += p * qr;
  }

  // --- Drive loop: speed and loop pressure, implicit in the pressure.
  {
    const float h = dt / static_cast<float>(kDriveSubsteps);
    const float c = kBetaPa / kLoopVolM3;
    const float qPump = kDriveDispM3 * in.swash * kEngineRpm / 60.0F;
    const float leak = kDriveLeak * nuRatio;
    float v = st.speedMs, p = st.driveP;
    float qRelAcc = 0.0F, heatAcc = 0.0F, tracAcc = 0.0F;
    float disp = st.motorDisp < 1.0F ? 1.0F : st.motorDisp;
    bool spin = false;
    for (int s = 0; s < kDriveSubsteps; s++) {
      {
        float r = (fabsf(p) - kMotorRegLoPa) / (kMotorRegHiPa - kMotorRegLoPa);
        r = r < 0.0F ? 0.0F : (r > 1.0F ? 1.0F : r);
        float want = 1.0F + (kMotorDispMax - 1.0F) * r;
        float dd = want - disp, lim = kMotorDispRate * h;
        disp += dd > lim ? lim : (dd < -lim ? -lim : dd);
      }
      const float kMotor = this->kMotor * disp;
      // Motor side pressure after the loop hoses' friction.
      float qm = kMotor * v;
      float dpHose = hoseDp(qm, kLoopHoseM, kLoopHoseD, nu);
      float pm = p - (qm >= 0.0F ? dpHose : -dpHose);
      bool motoring = pm * v >= 0.0F;
      float f = kMotor * pm * (motoring ? kMotorEtaHm : 1.0F / kMotorEtaHm);
      float vFree = v + h * (f + in.gradeN) / in.massKg;
      float r = in.resistN * h / in.massKg;  // Coulomb: stops, never reverses
      if (fabsf(vFree) <= r) {
        v = 0.0F;
      } else {
        v = vFree - (vFree > 0.0F ? r : -r);
      }
      // Pressure, implicit (relief linearised about the side it ends on).
      float pNew = p;
      for (int it = 0; it < 2; it++) {
        float sgn = pNew >= 0.0F ? 1.0F : -1.0F;
        bool open = fabsf(pNew) > kDriveCrackPa;
        float kr = open ? kDriveReliefK : 0.0F;
        pNew = (p + c * h * (qPump - kMotor * v + kr * sgn * kDriveCrackPa)) /
               (1.0F + c * h * (leak + kr));
      }
      // Past the tires' grip the wheels spin: the extra pump flow goes
      // into the spin, so the loop cannot build more than the grip takes.
      if (in.tractionMaxN > 0.0F) {
        float pGrip = in.tractionMaxN / (kMotor * kMotorEtaHm);
        if (pNew > pGrip) { pNew = pGrip; spin = true; }
        if (pNew < -pGrip) { pNew = -pGrip; spin = true; }
      }
      p = pNew;
      float qr = fabsf(p) > kDriveCrackPa ? (fabsf(p) - kDriveCrackPa) * kDriveReliefK : 0.0F;
      qRelAcc += qr;
      tracAcc += f;
      // Losses: relief, slip, motor torque loss, hose friction.
      heatAcc += fabsf(p) * qr + leak * p * p + (1.0F - kMotorEtaHm) * fabsf(pm * qm) +
                 dpHose * fabsf(qm);
    }
    st.speedMs = v;
    st.driveP = p;
    st.motorDisp = disp;
    st.wheelSpin = spin;
    st.driveQReliefM3s = qRelAcc / kDriveSubsteps;
    st.tractionN = tracAcc / kDriveSubsteps;
    float dh = heatAcc / kDriveSubsteps;
    heat += dh;
    reliefHeat += fabsf(p) * st.driveQReliefM3s;
  }

  // --- Oil temperature.
  float cool = kCoolerUA * (st.oilC - ambC);
  st.heatW = heat;
  st.coolW = cool;
  st.reliefHeatW = reliefHeat;
  setOilC(st.oilC + (heat - cool) * dt / kHeatCapJK);
  st.stepCycles = cyc() - t0;
}

}  // namespace Racer
