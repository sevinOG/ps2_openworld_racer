#include "racer_loader.hpp"
#include "racer_dig.hpp"

#include <math.h>

#include "racer_slope.hpp"
#include "racer_systems.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

const float WheelLoader::kProfile[WheelLoader::kProfileN][2] = {
    {1.05F, -0.42F},   // lip
    {0.08F, -0.42F},   // heel
    {-0.12F, -0.22F},  // back, low
    {-0.12F, 0.32F},   // back, top
    {0.18F, 0.36F},    // spill guard
};

namespace {

constexpr float kUnitsPerM = Terrain::kUnitsPerMetre;
// Hydrostatic drive borrowed from the ute (Systems::kPumps / kMotors): the
// engine-driven pump feeds both axle motors in parallel. Loader engine held
// at a working 1100 rpm; the pump stroke is limited so the top speed is a
// loader's, not a ute's.
constexpr float kEngineRpm = 1100.0F;
constexpr float kSwashLimit = 0.55F;
constexpr float kSwashRate = 1.4F;     // stroke per second
constexpr float kArticRate = 0.9F;     // rad/s
constexpr float kSnowDens = 150.0F;
constexpr float kSoilDens = 1500.0F;   // loose dirt, as placed
// Most the lip rides up onto dirt in one frame (~6 cm); a taller step under
// the edge is a face it digs into.
constexpr float kBiteStep = 0.08F;
#ifndef RACER_LOADER_LEGACY
// burn/dozer: how far below the ground the lip may sit while cutting with
// room. The heel rides the surface, so a level floor takes nothing and the
// bite grows with lip-down tilt up to this (plus Dig::kTolM). Before, the
// lip rode up onto flat dirt (any sinking under kBiteStep a frame was
// undone), so it bit only into a face, and then took the whole face.
constexpr float kLipBiteM = 0.18F;
#else
constexpr float kLipBiteM = 0.0F;
#endif
// digdepth: heaped to within this (m^3) counts as full: the last sliver of
// room took ~0 g a frame, so the bucket neither filled nor pushed.
constexpr float kFullM3 = 0.002F;
constexpr float kAmbientC = -10.0F;     // the snowfield's air
constexpr float kG = 9.81F;

Vec4 v3(float x, float y, float z) { return Vec4(x, y, z); }
inline unsigned int cyc() {
#ifdef _EE
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
#else
  return 0;
#endif
}
Vec4 cross3(const Vec4& a, const Vec4& b) {
  return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x);
}
float dot3(const Vec4& a, const Vec4& b) {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
Vec4 norm3(const Vec4& a) {
  float l = sqrtf(dot3(a, a));
  if (l < 1e-6F) return v3(0.0F, 0.0F, 1.0F);
  return v3(a.x / l, a.y / l, a.z / l);
}
Vec4 add(const Vec4& a, const Vec4& b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec4 sub(const Vec4& a, const Vec4& b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
Vec4 mul(const Vec4& a, float s) { return v3(a.x * s, a.y * s, a.z * s); }

// Frame basis from a 3D forward and a 3D "rightish" (axle) direction.
void basis(const Vec4& fwdIn, const Vec4& axleIn, Vec4* f, Vec4* r, Vec4* u) {
  Vec4 fw = norm3(fwdIn);
  Vec4 up = norm3(cross3(fw, axleIn));
  if (up.y < 0.0F) up = mul(up, -1.0F);
  Vec4 rt = norm3(cross3(up, fw));
  if (dot3(rt, axleIn) < 0.0F) rt = mul(rt, -1.0F);
  *f = fw;
  *r = rt;
  *u = up;
}

float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

}  // namespace

void WheelLoader::place(float x, float z, float yaw, float tireRadius) {
  tireR = tireRadius;
  rx = x;
  rz = z;
  yawR = yaw;
  artic = 0.0F;
  speed = 0.0F;
  slideLat = 0.0F;
  swash = 0.0F;
  lipPrevValid = false;
  for (int w = 0; w < 4; w++) wheelLoadF[w] = 0.25F * kMassKg * kG;
  // Top speed per unit of pump stroke, from the ute's drive tables.
  const auto& pump = Systems::kPumps[Systems::kPumpHydraulicMain];
  const auto& motor = Systems::kMotors[0];
  float motorRpm = pump.displacementCc * kEngineRpm * 0.5F / motor.displacementCc;
  float wheelRpm = motorRpm / motor.diffRatio;
  float mps = wheelRpm * 2.0F * 3.14159265F * (tireR / kUnitsPerM) / 60.0F;
  vMaxPerSwash = mps * kUnitsPerM;
  // Struck capacity: side-profile area (shoelace) x width, in m^3.
  // Oil starts at the air temperature of the snowfield (tests warm it).
  hyd.init(tireR / kUnitsPerM, kAmbientC, kAmbientC);
  if (!dmgInit) {
    dmg.init();
    dmgInit = true;
  }
  float a = 0.0F;
  for (int i = 0; i < kProfileN; i++) {
    const float* p = kProfile[i];
    const float* q = kProfile[(i + 1) % kProfileN];
    a += p[0] * q[1] - q[0] * p[1];
  }
  a = fabsf(a) * 0.5F;
  capStruckM3 = (a / (kUnitsPerM * kUnitsPerM)) *
                (2.0F * kBucketHalfW / kUnitsPerM);
  settleBody();
  groundBucket();
  buildPose(axleRoll);
}

void WheelLoader::warp(float x, float z, float yaw) {
  rx = x;
  rz = z;
  yawR = yaw;
  speed = 0.0F;
  slideLat = 0.0F;
  swash = 0.0F;
  settleBody();
  groundBucket();
  buildPose(axleRoll);
}

float WheelLoader::fill() const {
  return capStruckM3 > 0.0F ? loadM3 / capStruckM3 : 0.0F;
}

Vec4 WheelLoader::armPoint(float z, float y, float x) const {
  return add(add(add(joint, mul(fF, z)), mul(fU, y)), mul(fR, x));
}

void WheelLoader::hoseEnds(int i, Vec4* a, Vec4* b) const {
  const Hose& h = dmg.hose[i];
  *a = armPoint(h.z0, h.y0, h.x0);
  *b = armPoint(h.z1, h.y1, h.x1);
}

// M9: the cap hoses weaken under pressure once damaged, the loose rock
// falls (and can hit them), and leaked oil stains the snow under the
// worst hose's lower end.
void WheelLoader::stepDamage(float dt) {
  dmg.stageChanged = -1;
  dmg.fatigue(dt, hyd.state().capP, Hydraulics::kReliefPa);
  if (dmg.rock.live && !dmg.rock.resting) {
    Vec4 a[Damage::kHoseN], b[Damage::kHoseN];
    for (int i = 0; i < Damage::kHoseN; i++) hoseEnds(i, &a[i], &b[i]);
    dmg.stepRock(dt, a, b);
  }
  if (hyd.state().leakedMl > 0) {
    int w = 0;
    for (int i = 1; i < Damage::kHoseN; i++) {
      if (dmg.hose[i].stage > dmg.hose[w].stage) w = i;
    }
    Vec4 a, b;
    hoseEnds(w, &a, &b);
    dmg.stain(b.x, b.z, hyd.state().leakedMl, 6);
  }
}

void WheelLoader::bucketLocal(float u, float w, float* z, float* y) const {
  float pz = kArmPivotZ + kArmLen * cosf(lift);
  float py = kArmPivotY + kArmLen * sinf(lift);
  float c = cosf(tilt);
  float s = sinf(tilt);
  // u along (c, s), w along (-s, c) in the front frame's z-y plane.
  *z = pz + u * c - w * s;
  *y = py + u * s + w * c;
}

Vec4 WheelLoader::bucketPoint(float u, float w, float x) const {
  float z, y;
  bucketLocal(u, w, &z, &y);
  return armPoint(z, y, x);
}

// Pose from the body state: the rear axle's ground position and the two
// headings are kinematic (the drive and steering move them); height, pitch
// and roll come from the rigid body (stepBody). The articulation pin is
// vertical in the body, so both frames share one up vector; the rear axle
// oscillates in roll about its own centre (axleRollR, for drawing and the
// rear contacts).
void WheelLoader::buildPose(float axleRollR) {
  Vec4 frFlat(sinf(yawR), 0.0F, cosf(yawR));
  float yawF = yawR + artic;
  Vec4 ffFlat(sinf(yawF), 0.0F, cosf(yawF));
  Vec4 rfFlat(cosf(yawF), 0.0F, -sinf(yawF));
  float cp = cosf(pitch), sp = sinf(pitch);
  float cr = cosf(roll), sr = sinf(roll);
  Vec4 f = v3(ffFlat.x * cp, sp, ffFlat.z * cp);
  Vec4 r0 = v3(rfFlat.x * cr, -sr, rfFlat.z * cr);  // roll > 0: right side down
  Vec4 u = norm3(cross3(f, r0));
  if (u.y < 0.0F) u = mul(u, -1.0F);
  fF = norm3(f);
  fR = norm3(cross3(u, fF));
  if (dot3(fR, rfFlat) < 0.0F) fR = mul(fR, -1.0F);
  fU = u;
  Vec4 fr = sub(frFlat, mul(u, dot3(frFlat, u)));
  rF = norm3(fr);
  rR = norm3(cross3(u, rF));
  Vec4 rrFlat(cosf(yawR), 0.0F, -sinf(yawR));
  if (dot3(rR, rrFlat) < 0.0F) rR = mul(rR, -1.0F);
  rU = u;
  joint = v3(rx + frFlat.x * kLr, bodyY, rz + frFlat.z * kLr);
  rearAxle = sub(joint, mul(rF, kLr));
  frontAxle = add(joint, mul(fF, kLf));
  float ca = cosf(axleRollR), sa = sinf(axleRollR);
  rAxle = sub(mul(rR, ca), mul(rU, sa));
  wheel[0] = sub(rearAxle, mul(rAxle, kHalfTrack));
  wheel[1] = add(rearAxle, mul(rAxle, kHalfTrack));
  wheel[2] = sub(frontAxle, mul(fR, kHalfTrack));
  wheel[3] = add(frontAxle, mul(fR, kHalfTrack));
  lip = bucketPoint(kProfile[0][0], kProfile[0][1], 0.0F);
}

// Machine centre of mass (world units): frames, arms, bucket and load.
Vec4 WheelLoader::centreOfMass() const {
  const float loadKg = static_cast<float>(loadG) * 0.001F;
  const float mb = kMassKg - kArmMassKg - kBucketMassKg;
  Vec4 pb = add(add(joint, mul(fU, 0.45F)), mul(rF, -0.25F));
  Vec4 pa = armPoint(kArmPivotZ + 0.5F * kArmLen * cosf(lift), kArmPivotY + 0.5F * kArmLen * sinf(lift),
                     0.0F);
  Vec4 pk = bucketPoint(0.45F, 0.05F, 0.0F);
  float mk = kBucketMassKg + loadKg;
  float m = mb + kArmMassKg + mk;
  return mul(add(add(mul(pb, mb), mul(pa, kArmMassKg)), mul(pk, mk)), 1.0F / m);
}

// M6: heave, pitch and roll as a rigid body on four tire springs. Front
// tires are fixed to the body; the rear axle oscillates (free in roll up to
// its stops), so the rear acts as one support at its centre until a stop is
// reached. Each tire pushes only when pressed into the ground (the snow top,
// so soft snow and ruts are what it stands on). Dig resistance at the lip
// and traction at the ground pitch the machine; integrated in 4 substeps
// about the centre of mass.
void WheelLoader::stepBody(float dt) {
  constexpr float kTireK = 350000.0F;   // N/m per tire
  // 3.5 t on four 350 kN/m tires: critical damping per tire is about
  // 2 sqrt(k m/4) = 35 kN s/m. 12 kN s/m (zeta 0.34) rang on every slope
  // change and threw the loader 15-22 cm off a face; 28 kN s/m is zeta 0.8.
  constexpr float kTireC = 28000.0F;    // N s/m per tire
  constexpr float kAxleStop = 0.17F;    // rear axle oscillation, rad
  constexpr int kSub = 4;
  constexpr float kBottom = 0.12F;      // m of tire deflection at most
  constexpr float kTipLimit = 0.6F;     // rad: this model does not roll over
  const float kU = kUnitsPerM;
  const float htM = kHalfTrack / kU;
  const float loadKg = static_cast<float>(loadG) * 0.001F;
  const float M = kMassKg + loadKg;
  const float Ip = M * 0.85F * 0.85F;
  const float Ir = M * 0.55F * 0.55F;
  float yawF = yawR + artic;
  Vec4 ffFlat(sinf(yawF), 0.0F, cosf(yawF));
  Vec4 rfFlat(cosf(yawF), 0.0F, -sinf(yawF));
  // Ground under the tires, read once a frame (they move < 5 cm a frame).
  buildPose(0.0F);
  float gH[4];
  bool parked = fabsf(speed) < 1e-3F && fabsf(swash) < 0.01F;
  if (!parked) {
    contactHeld = false;
  } else if (!contactHeld) {
    for (int w = 0; w < 4; w++) {
      contactX[w] = wheel[w].x;
      contactZ[w] = wheel[w].z;
    }
    contactHeld = true;
  }
  // rW: the hub height above the snow, straight up, at which the tire just
  // touches the slope under it (R / cos slope). Using R on a slope buried
  // the downhill side of every tire.
  float rW[4];
  for (int w = 0; w < 4; w++) {
    float px = contactHeld ? contactX[w] : wheel[w].x;
    float pz = contactHeld ? contactZ[w] : wheel[w].z;
#ifdef RACER_LOADER_POINT_TIRE
    gH[w] = Terrain::heightAt(px, pz);
#else
    {
      // machine-feel: the tire stands on its contact patch, not on one
      // point of the 10 cm cell grid. A point read stepped by the rut
      // depth at every rut wall and at the packing frontier, and each step
      // kicked the 350 kN/m spring: the loader bucked on flat snow.
      const Vec4& ax = w < 2 ? rR : fR;
      const Vec4& fw = w < 2 ? rF : fF;
      const float dl = 0.22F * kU, dw = 0.15F * kU;
      float c0 = Terrain::heightAt(px, pz);
      float s4 = Terrain::heightAt(px + fw.x * dl, pz + fw.z * dl) + Terrain::heightAt(px - fw.x * dl, pz - fw.z * dl) +
                 Terrain::heightAt(px + ax.x * dw, pz + ax.z * dw) + Terrain::heightAt(px - ax.x * dw, pz - ax.z * dw);
      gH[w] = 0.4F * c0 + 0.15F * s4;
    }
#endif
    // Over a tire's width (0.6 m) and low-passed: the gradient of the
    // triangle mesh steps at every edge, and a stepping R / cos kicked the
    // spring every frame.
    const float e = 0.6F * kU;
    float gx = (Terrain::heightAt(px + e, pz) - Terrain::heightAt(px - e, pz)) / (2.0F * e);
    float gz = (Terrain::heightAt(px, pz + e) - Terrain::heightAt(px, pz - e)) / (2.0F * e);
    float want = tireR * sqrtf(1.0F + gx * gx + gz * gz);
    if (rWs[w] < tireR) rWs[w] = want;
    rWs[w] += 0.25F * (want - rWs[w]);
    rW[w] = rWs[w];
  }
  // A jump in the ground under the tires (chunks evicted and regenerated,
  // a test rebuilding the ground) is not a bump to bounce off: re-seat the
  // body on the new ground.
  {
    float worst = 0.0F;
    for (int w = 0; w < 4; w++) {
      float pn = fabsf(gH[w] + rW[w] - wheel[w].y) / kU;
      if (pn > worst) worst = pn;
    }
    if (worst > 0.25F) {
      bodyY += 0.25F * ((gH[0] + gH[1] + gH[2] + gH[3]) + (rW[0] + rW[1] + rW[2] + rW[3]) -
                        (wheel[0].y + wheel[1].y + wheel[2].y + wheel[3].y));
      bodyVy = pitchRate = rollRate = 0.0F;
      buildPose(0.0F);
    }
  }
  const float h = dt / static_cast<float>(kSub);
  // Braked and parked, whatever pressure is left in the drive loop pushes
  // against the brake, not the ground: no traction torque on the body.
  const float trac = parked ? 0.0F : hyd.state().tractionN;
  // The lip only pushes back as hard as the machine pushes on it: the dig
  // resistance is the most the face can take, the drive sets what it gets.
  float lipN = trac - rollResistN;
  if (lipN < 0.0F) lipN = 0.0F;
  if (lipN > digResistN) lipN = digResistN;
  float diffLast = 0.0F;
  for (int sI = 0; sI < kSub; sI++) {
    Vec4 cg = centreOfMass();
    float pen[4], vw[4], a[4], b[4];
    for (int w = 0; w < 4; w++) {
      pen[w] = (gH[w] + rW[w] - wheel[w].y) / kU;
      Vec4 d = sub(wheel[w], cg);
      a[w] = dot3(d, ffFlat) / kU;
      b[w] = dot3(d, rfFlat) / kU;
      vw[w] = bodyVy + pitchRate * a[w] - rollRate * b[w];
    }
    float F[4];
    for (int w = 2; w < 4; w++) {
      float pc = pen[w] < kBottom ? pen[w] : kBottom;  // tire bottoms out
      float f = pen[w] > 0.0F ? kTireK * pc - kTireC * vw[w] : 0.0F;
      F[w] = f > 0.0F ? f : 0.0F;
    }
    {
      float pm = 0.5F * (pen[0] + pen[1]);
      if (pm > kBottom) pm = kBottom;
      float diff = 0.5F * (pen[1] - pen[0]);
      float allow = htM * sinf(kAxleStop);
      float within = clampf(diff, -allow, allow);
      float ex = diff - within;
      float vm = 0.5F * (vw[0] + vw[1]);
      float vd = 0.5F * (vw[1] - vw[0]);
      float fl = kTireK * (pm - ex) - kTireC * (vm - (ex != 0.0F ? vd : 0.0F));
      float fr = kTireK * (pm + ex) - kTireC * (vm + (ex != 0.0F ? vd : 0.0F));
      F[0] = (pm - ex) > 0.0F && fl > 0.0F ? fl : 0.0F;
      F[1] = (pm + ex) > 0.0F && fr > 0.0F ? fr : 0.0F;
      diffLast = within;
    }
    float Fy = 0.0F, tp = 0.0F, tr = 0.0F;
    for (int w = 0; w < 4; w++) {
      Fy += F[w];
      tp += F[w] * a[w];
      tr -= F[w] * b[w];
      wheelLoadN[w] = F[w];
    }
    // Horizontal loads: dig resistance pushes back on the lip, traction
    // forward at the ground (nose up when pulling, down when braking).
    float hl = (lip.y - cg.y) / kU;
    float hg = (0.5F * (gH[2] + gH[3]) - cg.y) / kU;
    tp += hl * lipN - hg * trac;
    bodyVy += (Fy / M - kG) * h;
    pitchRate += tp / Ip * h;
    rollRate += tr / Ir * h;
    pitch += pitchRate * h;
    roll += rollRate * h;
    if (fabsf(pitch) > kTipLimit) {
      pitch = clampf(pitch, -kTipLimit, kTipLimit);
      pitchRate = 0.0F;
    }
    if (fabsf(roll) > kTipLimit) {
      roll = clampf(roll, -kTipLimit, kTipLimit);
      rollRate = 0.0F;
    }
    // Rotation was about the centre of mass: move the pin so the centre of
    // mass rises by exactly vy h.
    float cgY0 = cg.y;
    buildPose(0.0F);
    Vec4 cg1 = centreOfMass();
    bodyY += cgY0 + bodyVy * h * kU - cg1.y;
    buildPose(0.0F);
  }
  // A tire spring can push the body up only as fast as the snow under it
  // rises (plus a little rebound); more is the contact solve overshooting
  // at the fixed tick, and it launched the loader off every slope change.
  {
    float pG = atan2f(0.5F * (gH[2] + gH[3] - gH[0] - gH[1]), kLr + kLf);
    float vUp = fabsf(speed) / kU * fabsf(sinf(pG)) + 0.25F;
    if (bodyVy > vUp) bodyVy = vUp;
    pitchRate = clampf(pitchRate, -1.2F, 1.2F);
    rollRate = clampf(rollRate, -1.2F, 1.2F);
  }
  axleRoll = -asinf(clampf(diffLast / htM, -1.0F, 1.0F));
  buildPose(axleRoll);
  // The springs carry a rut. They do not throw the loader off a crest or
  // let a tire disappear into a dip: past a short squash, put the tire
  // back on the snow and drop any speed that was digging it in or launching it.
  {
    float maxPen = -1.0e9F;
    for (int w = 0; w < 4; w++) {
      float pen = (gH[w] + rW[w] - wheel[w].y) / kU;
      if (pen > maxPen) maxPen = pen;
    }
    if (maxPen > 0.10F) {
      bodyY += (maxPen - 0.09F) * kU;
      if (bodyVy < 0.0F) bodyVy = 0.0F;
      buildPose(axleRoll);
    } else if (maxPen < -0.08F) {
      bodyY += (maxPen + 0.03F) * kU;
      if (bodyVy > 0.0F) bodyVy = 0.0F;
      pitchRate *= 0.25F;
      rollRate *= 0.25F;
      buildPose(axleRoll);
    }
  }
}

void WheelLoader::settleBody() {
  contactHeld = false;
  // Start from the tires just touching, then let it settle (2 s).
  buildPose(0.0F);
  float g = 0.0F;
  for (int w = 0; w < 4; w++) g += Terrain::heightAt(wheel[w].x, wheel[w].z);
  bodyY = g * 0.25F + tireR;
  pitch = roll = 0.0F;
  bodyVy = pitchRate = rollRate = 0.0F;
  for (int i = 0; i < 120; i++) stepBody(1.0F / 60.0F);
}

void WheelLoader::groundBucket() {
  bucketGrounded = false;
  // digdepth: snow is passable while the bucket has room and is in a digging
  // attitude (not racked back or dumping) and either advancing or being
  // lowered into the ground. When full or racked back, it rides on snow.
  bool snowSolid = Dig::kEnabled;
  bool cutting = true;  // legacy: the lip always bites into a face
  if (Dig::kEnabled) {
    bool adv = false;
    bool lowering = false;
    if (lipPrevValid && tilt <= 0.45F && tilt >= -0.35F) {
      Vec4 fl = norm3(v3(fF.x, 0.0F, fF.z));
      Vec4 dl = sub(lip, lipPrev);
      adv = dot3(dl, fl) > 0.0002F;
      lowering = dl.y < -0.0002F || speed > 0.02F;
    }
    // Full, the edge takes nothing: soil/snow it is driven into lifts it.
    cutting = (adv || lowering) && heapedCapacityM3() - loadM3 > kFullM3;
#ifndef RACER_LOADER_LEGACY
    snowSolid = !cutting;
#else
    snowSolid = !adv;
#endif
  }
  cuttingNow = Dig::kEnabled && cutting;
  for (int pass = 0; pass < 3; pass++) {
    float worst = 0.0F;
    const int idx[2] = {0, 1};
    for (int k = 0; k < 2; k++) {
      for (int side = -1; side <= 1; side++) {
        Vec4 p = bucketPoint(kProfile[idx[k]][0], kProfile[idx[k]][1],
                             0.9F * kBucketHalfW * static_cast<float>(side));
        float g = Terrain::solidTopAt(p.x, p.z) + 0.02F;
        if (snowSolid) {
          float d = Dig::depthIn(p.x, p.y, p.z, Dig::maskOf(Terrain::MatSnow), pass == 0);
          if (d > 0.0F && d <= kBiteStep && p.y + d > g) g = p.y + d;
        }
        if (k == 0 && cutting && g - p.y > kBiteStep) continue;
        if (cutting) {
          // Allow the lip to bite kLipBiteM and the heel to follow up to 10 cm
          // into soil so a level bucket can still break into flat ground.
          float biteM = (k == 0) ? kLipBiteM : 0.10F;
          g -= biteM * kUnitsPerM;
        }
        // Never allow sinking into rock.
        float dRock = Dig::depthIn(p.x, p.y, p.z, Dig::kMaskRock, false);
        if (dRock > 0.0F && p.y + dRock > g) g = p.y + dRock;
        if (g - p.y > worst) worst = g - p.y;
        if (pass == 0 && g - p.y > -0.03F * kUnitsPerM) bucketGrounded = true;
      }
    }
    if (worst <= 0.0F) return;
    bucketGrounded = true;
    float c = cosf(lift);
    if (c < 0.2F) c = 0.2F;
    lift += worst / (kArmLen * c);
    if (lift > kLiftMax) lift = kLiftMax;
  }
}

// digdepth: a full bucket driven forward does not take more, and does not
// slide through the snow either: the snow standing above the lip in the
// cells it swept is shoved one cell ahead (mass exact), so it heaps in
// front of the mouth (and digResistance's full-bucket push stops the
// machine on a big face).
void WheelLoader::pushSnow(const Vec4& move) {
  float len = sqrtf(move.x * move.x + move.z * move.z);
  int steps = static_cast<int>(len / (Terrain::kCell * 0.9F)) + 1;
  if (steps > 8) steps = 8;
  int across = static_cast<int>(2.0F * kBucketHalfW / (Terrain::kCell * 0.9F)) + 1;
  Vec4 flatF = norm3(v3(fF.x, 0.0F, fF.z));
  Vec4 lipL = bucketPoint(kProfile[0][0], kProfile[0][1], -kBucketHalfW);
  Vec4 lipR = bucketPoint(kProfile[0][0], kProfile[0][1], kBucketHalfW);
  Vec4 back = mul(move, -1.0F);
  for (int s = 0; s < steps; s++) {
    float t = steps > 1 ? static_cast<float>(s) / static_cast<float>(steps - 1) : 0.0F;
    Vec4 off = mul(back, 1.0F - t);
    for (int a = 0; a < across; a++) {
      float k = static_cast<float>(a) / static_cast<float>(across - 1);
      Vec4 p = add(add(lipL, mul(sub(lipR, lipL), k)), off);
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      Vec4 q = add(p, mul(flatF, Terrain::kCell));
      int jx = Terrain::cellOf(q.x), jz = Terrain::cellOf(q.z);
      if (jx == ix && jz == iz) continue;
      pushedThisFrameG += Terrain::moveSnow(ix, iz, jx, jz, p.y, 1 << 28);
    }
  }
  pushedTotalG += pushedThisFrameG;
}

// digdepth: deepest the lip and heel (three across) lie in any ground, metres.
float WheelLoader::bucketDepthM(bool pack, float lipBiteM) {
  float worst = 0.0F;
  for (int k = 0; k < 2; k++) {
    for (int side = -1; side <= 1; side++) {
      Vec4 p = bucketPoint(kProfile[k][0], kProfile[k][1], 0.9F * kBucketHalfW * static_cast<float>(side));
      float d = Dig::depthIn(p.x, p.y, p.z, Dig::kMaskAll, pack);
      if (k == 0) d -= lipBiteM * kUnitsPerM;
      if (d > worst) worst = d;
    }
  }
  return worst / kUnitsPerM;
}

// digdepth: after scoop / push / grade, ground still inside the bucket is
// solid: lift or tilt motion that left it deeper than last frame is undone;
// if the machine drove it in, the arms ride up out of it.
void WheelLoader::clampBucketPost(float lift0, float tilt0) {
  if (!Dig::kEnabled) return;
  const float kTolM = Dig::kTolM;
  // While actively cutting with room, snow/soil under the lip & floor is
  // being carved cleanly by scoop(); only rock is an absolute hard stop.
  // When full or not cutting, all ground is solid and the arms ride cleanly
  // back to kTolM without staying stuck deep.
  if (cuttingNow) {
    float worstRock = 0.0F;
    for (int k = 0; k < 2; k++) {
      for (int side = -1; side <= 1; side++) {
        Vec4 p = bucketPoint(kProfile[k][0], kProfile[k][1], 0.9F * kBucketHalfW * static_cast<float>(side));
        float d = Dig::depthIn(p.x, p.y, p.z, Dig::kMaskRock, false) / kUnitsPerM;
        if (d > worstRock) worstRock = d;
      }
    }
    if (worstRock <= kTolM) {
      penAllPrevM = bucketDepthM(false, kLipBiteM);
      return;
    }
  }
  const float bite = cuttingNow ? kLipBiteM : 0.0F;
  float pen = bucketDepthM(true, bite);
  float allowed = kTolM;
  if (!lipPrevValid || pen <= allowed) {
    penAllPrevM = pen;
    return;
  }
  const float l1 = lift, t1 = tilt;
  float d = pen;
  const float cand[3][2] = {{l1, tilt0}, {lift0, t1}, {lift0, tilt0}};
  bool ok = false;
  for (int i = 0; i < 3 && !ok; i++) {
    if (cand[i][0] == l1 && cand[i][1] == t1) continue;
    lift = cand[i][0];
    tilt = cand[i][1];
    buildPose(axleRoll);
    d = bucketDepthM(false, bite);
    ok = d <= allowed;
  }
  for (int pass = 0; pass < 3 && d > allowed; pass++) {
    float c = cosf(lift);
    if (c < 0.2F) c = 0.2F;
    float up = d - allowed;
    if (up > 0.06F) up = 0.06F;
    lift += up * kUnitsPerM / (kArmLen * c);
    if (lift > kLiftMax) lift = kLiftMax;
    buildPose(axleRoll);
    d = bucketDepthM(false, bite);
  }
  penAllPrevM = d;
  blockedFrames++;
}

void WheelLoader::scoop() {
  cutThisFrameG = 0;
  pushedThisFrameG = 0;
  cutThisFrameM3 = 0.0F;
  int cutSoilG = 0;
  float cutSoilM3 = 0.0F;
  scooping = false;
  if (!lipPrevValid) return;
  Vec4 move = sub(lip, lipPrev);
  Vec4 flatF = norm3(v3(fF.x, 0.0F, fF.z));
  float adv = dot3(move, flatF);
  bool lowering = move.y < -0.0002F;
  // Take material while driven forward or pressed down into ground, not racked or dumping.
  if ((adv <= 0.0002F && !lowering) || tilt > 0.45F || tilt < -0.35F) return;
  float roomM3 = heapedCapacityM3() - loadM3;
  if (roomM3 <= (Dig::kEnabled ? kFullM3 : 0.0F)) {
#ifdef RACER_LOADER_LEGACY
    if (Dig::kEnabled) pushSnow(move);
#endif
    return;
  }
  auto carveAt = [&](const Vec4& p) {
    int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
    for (int layer = 0; layer < 4 && roomM3 > 0.0F; layer++) {
      int snowRoomG = static_cast<int>(roomM3 * 500.0F * 1000.0F) + 1;
      float vol = 0.0F;
      int g = Terrain::carveAbove(ix, iz, p.y, Terrain::MatSnow, snowRoomG, &vol);
      float svol = 0.0F;
      int sg = 0;
      if (roomM3 - vol > 0.0F) {
        int soilRoom = static_cast<int>((roomM3 - vol) * 2000.0F * 1000.0F) + 1;
        sg = Terrain::carveAbove(ix, iz, p.y, Terrain::MatSoil, soilRoom, &svol);
      }
      if (g + sg <= 0) break;
      cutThisFrameM3 += vol + svol;
      roomM3 -= vol + svol;
      cutThisFrameG += g + sg;
      cutSoilG += sg;
      cutSoilM3 += svol;
    }
  };
  float len = sqrtf(move.x * move.x + move.z * move.z);
  int steps = static_cast<int>(len / (Terrain::kCell * 0.9F)) + 1;
  if (steps > 8) steps = 8;
  int across = static_cast<int>(2.0F * kBucketHalfW / (Terrain::kCell * 0.9F)) + 1;
  Vec4 lipL = bucketPoint(kProfile[0][0], kProfile[0][1], -kBucketHalfW);
  Vec4 lipR = bucketPoint(kProfile[0][0], kProfile[0][1], kBucketHalfW);
  Vec4 back = sub(lipPrev, lip);
  for (int s = 0; s < steps && roomM3 > 0.0F; s++) {
    float t = steps > 1 ? static_cast<float>(s) / static_cast<float>(steps - 1) : 0.0F;
    Vec4 off = mul(back, 1.0F - t);  // from the previous lip to the current
    for (int a = 0; a < across && roomM3 > 0.0F; a++) {
      float k = static_cast<float>(a) / static_cast<float>(across - 1);
      Vec4 p = add(add(lipL, mul(sub(lipR, lipL), k)), off);
      carveAt(p);
    }
  }
  // Also clear snow/soil above the bucket floor (lip to heel) when lowering
  // or advancing so the heel never catches on uncut snow behind the lip.
  if (roomM3 > 0.0F) {
    const int kFloorSteps = 4;
    for (int fs = 1; fs <= kFloorSteps && roomM3 > 0.0F; fs++) {
      float u = kProfile[0][0] + (kProfile[1][0] - kProfile[0][0]) * (static_cast<float>(fs) / kFloorSteps);
      float w = kProfile[0][1] + (kProfile[1][1] - kProfile[0][1]) * (static_cast<float>(fs) / kFloorSteps);
      Vec4 fL = bucketPoint(u, w, -0.95F * kBucketHalfW);
      Vec4 fR = bucketPoint(u, w, 0.95F * kBucketHalfW);
      for (int a = 0; a < across && roomM3 > 0.0F; a++) {
        float k = static_cast<float>(a) / static_cast<float>(across - 1);
        carveAt(add(fL, mul(sub(fR, fL), k)));
      }
    }
  }
  if (cutThisFrameG > 0) {
    loadG += cutThisFrameG;
    loadM3 += cutThisFrameM3;  // at the density it was cut at
    loadSoilG += cutSoilG;
    loadSoilM3 += cutSoilM3;
    cutTotalG += cutThisFrameG;
    scooping = true;
  }
}

// Tipped past the dump angle, the load pours off the lip onto the ground
// below it. (Early: plan M2 makes this the tested step.)
void WheelLoader::dump(float dt) {
  dumpedThisFrameG = 0;
  if (loadG <= 0 || tilt > -0.35F) return;
  float rate = (-0.35F - tilt) * 2.5F;  // fraction of the load per second
  int want = static_cast<int>(static_cast<float>(loadG) * rate * dt) + 1500;
  if (want > loadG) want = loadG;
  int across = static_cast<int>(2.0F * kBucketHalfW / Terrain::kCell);
  if (across < 1) across = 1;
  // Dirt and snow come out in proportion, each at its own mean density: a
  // packed bite stays packed.
  int snowG = loadG - loadSoilG;
  float snowM3 = loadM3 - loadSoilM3;
  int wantSoil = loadSoilG > 0 ? static_cast<int>(static_cast<long long>(want) * loadSoilG / loadG) : 0;
  if (wantSoil > loadSoilG) wantSoil = loadSoilG;
  int wantSnow = want - wantSoil;
  if (wantSnow > snowG) wantSnow = snowG;
  float snowDensF = snowM3 > 1e-6F && snowG > 0 ? static_cast<float>(snowG) / (snowM3 * 1000.0F) : kSnowDens;
  float soilDensF = loadSoilM3 > 1e-6F && loadSoilG > 0
                        ? static_cast<float>(loadSoilG) / (loadSoilM3 * 1000.0F) : kSoilDens;
  int outSnow = 0, outSoil = 0;
  for (int m = 0; m < 2; m++) {
    int w = m == 0 ? wantSnow : wantSoil;
    if (w <= 0) continue;
    unsigned char mat = m == 0 ? Terrain::MatSnow : Terrain::MatSoil;
    unsigned short dens = static_cast<unsigned short>((m == 0 ? snowDensF : soilDensF) + 0.5F);
    int each = w / across;
    int rest = w - each * across;
    for (int a = 0; a < across; a++) {
      float k = (static_cast<float>(a) + 0.5F) / static_cast<float>(across);
      Vec4 p = bucketPoint(kProfile[0][0] + 0.06F, kProfile[0][1],
                           -kBucketHalfW + 2.0F * kBucketHalfW * k);
      int g = each + (a == 0 ? rest : 0);
      int put = 0;
      if (bed && bed->containsPour(p.x, p.y, p.z)) {
        put = bed->receive(mat, g, dens);
        int spill = g - put;
        if (spill > 0) put += Terrain::deposit(Terrain::cellOf(p.x), Terrain::cellOf(p.z), mat, spill, dens);
      } else {
        put = Terrain::deposit(Terrain::cellOf(p.x), Terrain::cellOf(p.z), mat, g, dens);
      }
      if (m == 0) outSnow += put; else outSoil += put;
    }
  }
  dumpedThisFrameG = outSnow + outSoil;
  loadG -= dumpedThisFrameG;
  loadSoilG -= outSoil;
  loadM3 -= static_cast<float>(outSnow) / (snowDensF * 1000.0F) +
            static_cast<float>(outSoil) / (soilDensF * 1000.0F);
  loadSoilM3 -= static_cast<float>(outSoil) / (soilDensF * 1000.0F);
  if (loadG <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
  if (loadSoilG <= 0 || loadSoilM3 < 0.0F) loadSoilM3 = 0.0F;
  dumpedTotalG += dumpedThisFrameG;
}

// Back-drag: reversing with the bucket down and the lip forward (level or
// tipped), the cutting edge shaves off whatever snow stands above it and
// carries it along as a windrow in front of the edge (toward the machine),
// leaving the ground level at the lip height. Mass moves cell to cell.
void WheelLoader::grade() {
  gradedThisFrameG = 0;
  grading = false;
  // Only while the machine itself backs up (not when the arms swing the
  // lip back as they lower).
  if (!lipPrevValid || tilt > 0.15F || speed > -0.05F) return;
  Vec4 move = sub(lip, lipPrev);
  Vec4 flatF = norm3(v3(fF.x, 0.0F, fF.z));
  float adv = dot3(move, flatF);
  if (adv >= -0.0005F) return;
  // Carry direction: the way the edge is travelling, one cell (or a bit
  // more on the diagonal) ahead of it.
  float mx = -flatF.x;
  float mz = -flatF.z;
  int stepX = 0;
  int stepZ = 0;
  if (fabsf(mx) > 0.38F) stepX = mx > 0.0F ? 1 : -1;
  if (fabsf(mz) > 0.38F) stepZ = mz > 0.0F ? 1 : -1;
  int across = static_cast<int>(2.0F * kBucketHalfW / (Terrain::kCell * 0.9F)) + 1;
  Vec4 lipL = bucketPoint(kProfile[0][0], kProfile[0][1], -kBucketHalfW);
  Vec4 lipR = bucketPoint(kProfile[0][0], kProfile[0][1], kBucketHalfW);
  int lastX = 0x7fffffff;
  int lastZ = 0x7fffffff;
  for (int a = 0; a < across; a++) {
    float k = static_cast<float>(a) / static_cast<float>(across - 1);
    Vec4 p = add(lipL, mul(sub(lipR, lipL), k));
    int ix = Terrain::cellOf(p.x);
    int iz = Terrain::cellOf(p.z);
    if (ix == lastX && iz == lastZ) continue;
    lastX = ix;
    lastZ = iz;
    int g = Terrain::moveSnow(ix, iz, ix + stepX, iz + stepZ, p.y, 4000);
    gradedThisFrameG += g;
  }
  if (gradedThisFrameG > 0) {
    gradedTotalG += gradedThisFrameG;
    grading = true;
  }
}

// Tires pack the snow they roll over: each contact patch (about 0.3 m
// wide, 0.3 m long) compacts the top snow span to kPackDens, same mass,
// so the machine settles into its own ruts.
void WheelLoader::packUnderWheels() {
  packSinkMilli = 0;
  for (int w = 0; w < 4; w++) {
    // M6: the snow packs until it carries the tire's pressure (load over a
    // ~0.3 x 0.3 m patch): rho = 150 + 400 p / (p + 60 kPa), so a loaded
    // machine leaves deeper, denser ruts. 8.6 kN -> ~395 kg/m^3.
    // machine-feel: the load the tire carries, not this substep's spring
    // force (which spiked to 3x on every bump and packed a deeper rut).
    wheelLoadF[w] += 0.08F * (wheelLoadN[w] - wheelLoadF[w]);
    if (wheelLoadF[w] <= 0.0F) continue;
    float pPa = wheelLoadF[w] / 0.09F;
    float rho = kSnowDens + 400.0F * pPa / (pPa + 60000.0F);
    unsigned short dens = static_cast<unsigned short>(rho);
    const Vec4& axle = w < 2 ? rAxle : fR;
    const Vec4& fwd = w < 2 ? rF : fF;
    for (int a = -1; a <= 1; a++) {
      for (int b = -1; b <= 1; b++) {
        float x = wheel[w].x + axle.x * Terrain::kCell * a + fwd.x * Terrain::kCell * b;
        float z = wheel[w].z + axle.z * Terrain::kCell * a + fwd.z * Terrain::kCell * b;
        int ix = Terrain::cellOf(x);
        int iz = Terrain::cellOf(z);
        // Only where the ground is already stored (prefetch keeps it so
        // around the machine), so packing never forces a chunk fill.
        if (!Terrain::chunkEdited(ix, iz)) continue;
        // Saturating: a parked machine whose load wobbles by a few newtons
        // does not keep packing (and sinking) a kg/m^3 at a time.
#ifdef RACER_LOADER_DEEP_RUTS
        packSinkMilli += Terrain::pack(ix, iz, dens, 8);
#else
        // machine-feel: one pass packs a rut at most 4 cm deep. Packing to
        // the tire pressure took 0.35 m of fresh snow down 20+ cm and the
        // loader sat hub-deep.
        packSinkMilli += Terrain::packCapped(ix, iz, dens, 8, 0.04F);
#endif
      }
    }
  }
}

// Resistance to driving the bucket forward: material standing above the
// lip just ahead of it, across the mouth, is cut (or, with the bucket full,
// shoved). Cutting resistance per square metre of face: loose snow 1.5 kPa,
// rising with the square of density (packed 400 kg/m^3: ~11 kPa); soil
// 25 kPa, compacted 60. A full bucket pushes the face: three times that.
float WheelLoader::digResistance() const {
  if (!lipPrevValid || tilt > 0.35F) return 0.0F;
  Vec4 flatF = norm3(v3(fF.x, 0.0F, fF.z));
  const int kN = 6;
  const float segM = 2.0F * kBucketHalfW / kUnitsPerM / static_cast<float>(kN);
  bool full = heapedCapacityM3() - loadM3 <= (Dig::kEnabled ? kFullM3 : 0.0F);
  float f = 0.0F;
  float faceM = 0.0F;
  for (int a = 0; a < kN; a++) {
    float x = -kBucketHalfW + 2.0F * kBucketHalfW * (static_cast<float>(a) + 0.5F) / kN;
    // Probe just past the edge: the lip has to enter the face before it
    // pushes back, so a stalled bucket has bitten into it.
    Vec4 p = add(bucketPoint(kProfile[0][0], kProfile[0][1], x), mul(flatF, 0.3F * Terrain::kCell));
    int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
    const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
    Terrain::Column gen;
    if (!c) {
      Terrain::columnAt(ix, iz, &gen);
      c = &gen;
    }
    if (c->n == 0) continue;
    const Terrain::Span& t = c->s[c->n - 1];
    float h = (t.top - p.y) / kUnitsPerM;
    if (h <= 0.0F) continue;
    if (h > faceM) faceM = h;
    float sigma;
    if (t.mat == Terrain::MatSnow) {
      float r = static_cast<float>(t.dens) / kSnowDens;
      sigma = 1500.0F * r * r;
    } else if (t.mat == Terrain::MatSoil) {
      sigma = (t.flags & 2) ? 60000.0F : 25000.0F;
    } else {
      sigma = 2.0e6F;  // rock: a wall
    }
    f += segM * h * sigma;
  }
#ifndef RACER_LOADER_LEGACY
  // Full against a face (anything over 5 cm above the lip): the bucket
  // cannot take it and does not shove it, so it is a wall the tires spin
  // against until the operator lifts or racks.
  if (full) return Dig::fullBucketResistN(f, faceM);
#endif
  return full ? 3.0F * f : f;
}

void WheelLoader::update(float dt, const LoaderInput& in) {
  // Articulated steering (kinematic steering cylinders). Stick right turns
  // right, which is decreasing yaw in this world (as with the ute).
  float wantArtic = -clampf(in.steer, -1.0F, 1.0F) * kArticMax;
  float da = wantArtic - artic;
  float step = kArticRate * dt;
  artic += clampf(da, -step, step);

  // Hydrostatic drive: the pedal strokes the pump (servo rate limited);
  // the loop's pressure, the motors and the machine's mass, rolling and
  // digging resistance set the speed (Hydraulics). Lift and tilt spools
  // meter the work pump to the cylinders against their loads.
  float wantSwash = clampf(in.drive, -1.0F, 1.0F) * kSwashLimit;
  float ds = wantSwash - swash;
  float sstep = kSwashRate * dt;
  swash += clampf(ds, -sstep, sstep);
  {
    const float loadKg = static_cast<float>(loadG) * 0.001F;
    const float massKg = kMassKg + loadKg;
    const float armM = kArmLen / kUnitsPerM;
    // Arms: their own weight at mid-length, bucket and load at the tip.
    float tauLift = kG * cosf(lift) * (kArmMassKg * 0.5F * armM + (kBucketMassKg + loadKg) * armM);
    liftLoadPa = tauLift / Hydraulics::kLiftLeverM / Hydraulics::kLiftAreaM2;
    // Bucket and load centre ~0.45 m ahead of the bucket pin: racking back
    // lifts it.
    float tauTilt = kG * (kBucketMassKg + loadKg) * 0.45F * cosf(lift + tilt);
    tiltLoadPa = tauTilt / Hydraulics::kTiltLeverM / Hydraulics::kTiltAreaM2;
    unsigned int td = cyc();
    digResistN = digResistance();
    costCyc[0] = cyc() - td;
    // Rolling on snow: ~5% of the weight.
    rollResistN = 0.05F * massKg * kG;
    HydraulicsInput hi;
    hi.swash = swash;
    hi.liftSpool = clampf(in.lift, -1.0F, 1.0F);
    hi.tiltSpool = clampf(in.tilt, -1.0F, 1.0F);
    hi.liftLoadPa = liftLoadPa;
    hi.tiltLoadPa = tiltLoadPa;
    hi.liftStopHi = lift >= kLiftMax - 1e-4F;
    hi.liftStopLo = lift <= kLiftMin + 1e-4F;
    hi.tiltStopHi = tilt >= kTiltMax - 1e-4F;
    hi.tiltStopLo = tilt <= kTiltMin + 1e-4F;
    hi.massKg = massKg;
    hi.resistN = rollResistN + digResistN;
    // Pedal released: the park brake holds the machine (as a loader's
    // automatic park brake does), so it does not creep through the loop's
    // leakage on a slope.
    if (fabsf(swash) < 0.01F && fabsf(hyd.state().speedMs) < 0.3F) hi.resistN += 30000.0F;
    // Grade from the snow under the tires, not from the bouncing body.
    // A crest that pitches the chassis nose-up must not keep braking the
    // machine after the ground has flattened, and a side-slope has to
    // take its share of the normal load.
    float gh[4];
    for (int w = 0; w < 4; w++) gh[w] = Terrain::heightAt(wheel[w].x, wheel[w].z);
    float pitchG = atan2f(0.5F * (gh[2] + gh[3] - gh[0] - gh[1]), kLr + kLf);
    float rollG = atan2f(0.5F * (gh[0] + gh[2] - gh[1] - gh[3]), 2.0F * kHalfTrack);
    float ny = slopeNy(pitchG, rollG);
    hi.gradeN = -massKg * kG * sinf(pitchG);
    hi.tractionMaxN = 0.62F * massKg * kG * ny;
    // The drive loop already slides the machine along its heading. This
    // only spends the grip the heading did not use, sideways.
    float slideIgnore = 0.0F;
    slopeSlideTick(dt, massKg, hi.tractionMaxN, massKg * kG * sinf(pitchG), massKg * kG * sinf(rollG), 4.0F,
                   slideIgnore, slideLat);
    hi.capLeakCdA = dmg.liftCapLeakCdA();
    hi.liftRestLo = bucketGrounded;
    hyd.step(dt, hi);
    speed = hyd.state().speedMs * kUnitsPerM;
  }

  // Articulated kinematics: the rear axle rolls along its heading, the rear
  // frame yaws so the front axle can follow the bent pin.
  float denom = kLr + kLf * cosf(artic);
  yawR += speed * sinf(artic) / denom * dt;
  rx += sinf(yawR) * speed * dt + cosf(yawR) * slideLat * kUnitsPerM * dt;
  rz += cosf(yawR) * speed * dt - sinf(yawR) * slideLat * kUnitsPerM * dt;
  wheelSpin += speed / tireR * dt;

  const float lift0 = lift, tilt0 = tilt;
  // Cylinder rod speed over its moment arm is the joint's angular rate.
  lift += hyd.state().liftVelMs / Hydraulics::kLiftLeverM * dt;
  lift = clampf(lift, kLiftMin, kLiftMax);
  tilt += hyd.state().tiltVelMs / Hydraulics::kTiltLeverM * dt;
  tilt = clampf(tilt, kTiltMin, kTiltMax);

  // Settle into the snow: pack under the tires (moving or not, once per
  // cell, it only acts on looser snow), then solve on the packed surface.
  unsigned int tc0 = cyc();
  stepBody(dt);
  Terrain::setSimCenter(joint.x, joint.z);
  packUnderWheels();
  groundBucket();
  buildPose(axleRoll);
  costCyc[1] = cyc() - tc0;

  Terrain::setSimCenter(lip.x, lip.z);
  // Have the ground ahead (and around) stored before the bucket or tires
  // need it, a slice per frame.
  Terrain::prefetch(lip.x + sinf(yawR + artic) * 2.0F,
                    lip.z + cosf(yawR + artic) * 2.0F, 3.0F);
  Terrain::prefetch(joint.x, joint.z, 4.5F);
  if (relaxFrames > 0) {
    // The settling box can spill into the next chunk too.
    Terrain::prefetch(Terrain::cellCentre(relaxX), Terrain::cellCentre(relaxZ), 3.2F);
  }
  tc0 = cyc();
  scoop();
  grade();
  dump(dt);
  clampBucketPost(lift0, tilt0);
  stepDamage(dt);
  costCyc[2] = cyc() - tc0;
  lipPrev = lip;
  lipPrevValid = true;

  // Let disturbed snow slump to its angle of repose around the bucket, for
  // a few seconds after the last cut, drag or pour. Two passes while snow
  // is actively moving so a pour settles into a cone as it lands.
  // Keeps going until a pass moves nothing (capped at 15 s).
  bool active = cutThisFrameG > 0 || dumpedThisFrameG > 0 || gradedThisFrameG > 0 || pushedThisFrameG > 0;
  if (active) {
    relaxFrames = 900;
    relaxX = Terrain::cellOf(lip.x);
    relaxZ = Terrain::cellOf(lip.z);
    // M4: cutting under a roof can leave it unsupported. Checked every 8th
    // cutting frame around the lip; debris joins the slump below.
    static unsigned int caveTick = 0;
    if (cutThisFrameG > 0 && (caveTick++ & 7) == 0) {
      Terrain::CollapseStats st;
      if (Terrain::collapse(relaxX - 16, relaxZ - 16, relaxX + 16, relaxZ + 16, &st) > 0) {
        relaxX = (st.x0 + st.x1) / 2;
        relaxZ = (st.z0 + st.z1) / 2;
      }
    }
  }
  costCyc[3] = 0;
  relaxHeavy = false;
  if (relaxFrames <= 0 || !Terrain::simRelaxAllowed()) return;
  // A pass that cost over 1 ms (a whole face slumping) gets the next frame
  // off, so the slump runs at half rate instead of missing frames; the
  // ground's span-detail rebuild waits for that off frame too.
  if (relaxSkip) {
    relaxSkip = false;
    return;
  }
  relaxFrames--;
  tc0 = cyc();
  const int r = 20;
  int x0 = relaxX - r, z0 = relaxZ - r, x1 = relaxX + r, z1 = relaxZ + r;
  if (!active && relaxBoxValid) {
    // Only where snow was still moving last frame, plus a margin.
    if (relaxBox[0] - 2 > x0) x0 = relaxBox[0] - 2;
    if (relaxBox[1] - 2 > z0) z0 = relaxBox[1] - 2;
    if (relaxBox[2] + 2 < x1) x1 = relaxBox[2] + 2;
    if (relaxBox[3] + 2 < z1) z1 = relaxBox[3] + 2;
  }
  // One pass a frame (two used to run after the cut; with the hydraulics
  // and a slumping face in the same frame that went over budget).
  int moved = Terrain::relax(x0, z0, x1, z1, 1, relaxBox);
  relaxBoxValid = moved > 0;
  if (!active && moved == 0) relaxFrames = 0;
  costCyc[3] = cyc() - tc0;
  relaxSkip = costCyc[3] > 294912u;  // 1 ms at 294.912 MHz
  relaxHeavy = relaxSkip;
}

}  // namespace Racer
