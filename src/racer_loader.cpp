#include "racer_loader.hpp"

#include <math.h>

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
constexpr float kAmbientC = -10.0F;     // the snowfield's air
constexpr float kG = 9.81F;
constexpr unsigned short kPackDens = 400;  // kg/m^3 under a loaded tire

Vec4 v3(float x, float y, float z) { return Vec4(x, y, z); }
inline unsigned int cyc() {
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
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
  swash = 0.0F;
  lipPrevValid = false;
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
  float a = 0.0F;
  for (int i = 0; i < kProfileN; i++) {
    const float* p = kProfile[i];
    const float* q = kProfile[(i + 1) % kProfileN];
    a += p[0] * q[1] - q[0] * p[1];
  }
  a = fabsf(a) * 0.5F;
  capStruckM3 = (a / (kUnitsPerM * kUnitsPerM)) *
                (2.0F * kBucketHalfW / kUnitsPerM);
  solvePose();
  groundBucket();
  solvePose();
}

float WheelLoader::fill() const {
  return capStruckM3 > 0.0F ? loadM3 / capStruckM3 : 0.0F;
}

Vec4 WheelLoader::armPoint(float z, float y, float x) const {
  return add(add(add(joint, mul(fF, z)), mul(fU, y)), mul(fR, x));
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

void WheelLoader::solvePose() {
  Vec4 fr(sinf(yawR), 0.0F, cosf(yawR));
  Vec4 rr(cosf(yawR), 0.0F, -sinf(yawR));
  float yawF = yawR + artic;
  Vec4 ff(sinf(yawF), 0.0F, cosf(yawF));
  Vec4 rf(cosf(yawF), 0.0F, -sinf(yawF));
  float jx = rx + fr.x * kLr;
  float jz = rz + fr.z * kLr;
  float fx = jx + ff.x * kLf;
  float fz = jz + ff.z * kLf;
  // Contact heights under the four tires.
  float hRL = Terrain::heightAt(rx - rr.x * kHalfTrack, rz - rr.z * kHalfTrack);
  float hRR = Terrain::heightAt(rx + rr.x * kHalfTrack, rz + rr.z * kHalfTrack);
  float hFL = Terrain::heightAt(fx - rf.x * kHalfTrack, fz - rf.z * kHalfTrack);
  float hFR = Terrain::heightAt(fx + rf.x * kHalfTrack, fz + rf.z * kHalfTrack);
  float ry = 0.5F * (hRL + hRR) + tireR;
  float fy = 0.5F * (hFL + hFR) + tireR;
  float jy = 0.5F * (ry + fy);
  rearAxle = v3(rx, ry, rz);
  joint = v3(jx, jy, jz);
  frontAxle = v3(fx, fy, fz);
  basis(sub(joint, rearAxle),
        v3(rr.x * 2.0F * kHalfTrack, hRR - hRL, rr.z * 2.0F * kHalfTrack),
        &rF, &rR, &rU);
  basis(sub(frontAxle, joint),
        v3(rf.x * 2.0F * kHalfTrack, hFR - hFL, rf.z * 2.0F * kHalfTrack),
        &fF, &fR, &fU);
  wheel[0] = sub(rearAxle, mul(rR, kHalfTrack));
  wheel[1] = add(rearAxle, mul(rR, kHalfTrack));
  wheel[2] = sub(frontAxle, mul(fR, kHalfTrack));
  wheel[3] = add(frontAxle, mul(fR, kHalfTrack));
  lip = bucketPoint(kProfile[0][0], kProfile[0][1], 0.0F);
}

// Keep the lip and heel on (or above) the ground under the snow: the bucket
// rests on the soil and slices through snow.
void WheelLoader::groundBucket() {
  for (int pass = 0; pass < 3; pass++) {
    float worst = 0.0F;
    const int idx[2] = {0, 1};
    for (int k = 0; k < 2; k++) {
      for (int side = -1; side <= 1; side++) {
        Vec4 p = bucketPoint(kProfile[idx[k]][0], kProfile[idx[k]][1],
                             0.9F * kBucketHalfW * static_cast<float>(side));
        float g = Terrain::solidTopAt(p.x, p.z) + 0.02F;
        // A lip point standing well inside dirt (more than the edge can
        // ride up in a frame) is a face, not ground: the edge bites it
        // (scoop cuts it, digResistance pushes back) instead of the bucket
        // jumping onto it. The heel always rides.
        if (k == 0 && g - p.y > kBiteStep) continue;
        if (g - p.y > worst) worst = g - p.y;
      }
    }
    if (worst <= 0.0F) return;
    float c = cosf(lift);
    if (c < 0.2F) c = 0.2F;
    lift += worst / (kArmLen * c);
    if (lift > kLiftMax) lift = kLiftMax;
  }
}

void WheelLoader::scoop() {
  cutThisFrameG = 0;
  cutThisFrameM3 = 0.0F;
  int cutSoilG = 0;
  float cutSoilM3 = 0.0F;
  scooping = false;
  if (!lipPrevValid) return;
  Vec4 move = sub(lip, lipPrev);
  Vec4 flatF = norm3(v3(fF.x, 0.0F, fF.z));
  float adv = dot3(move, flatF);
  // The mouth only takes material while it is driven forward, not racked.
  if (adv <= 0.0005F || tilt > 0.35F) return;
  float roomM3 = heapedCapacityM3() - loadM3;
  if (roomM3 <= 0.0F) return;
  int roomG = static_cast<int>(roomM3 * kSnowDens * 1000.0F);
  float len = sqrtf(move.x * move.x + move.z * move.z);
  int steps = static_cast<int>(len / (Terrain::kCell * 0.9F)) + 1;
  if (steps > 8) steps = 8;
  int across = static_cast<int>(2.0F * kBucketHalfW / (Terrain::kCell * 0.9F)) + 1;
  Vec4 lipL = bucketPoint(kProfile[0][0], kProfile[0][1], -kBucketHalfW);
  Vec4 lipR = bucketPoint(kProfile[0][0], kProfile[0][1], kBucketHalfW);
  Vec4 back = sub(lipPrev, lip);
  for (int s = 0; s < steps && roomG > 0; s++) {
    float t = steps > 1 ? static_cast<float>(s) / static_cast<float>(steps - 1) : 0.0F;
    Vec4 off = mul(back, 1.0F - t);  // from the previous lip to the current
    for (int a = 0; a < across && roomG > 0; a++) {
      float k = static_cast<float>(a) / static_cast<float>(across - 1);
      Vec4 p = add(add(lipL, mul(sub(lipR, lipL), k)), off);
      // Whatever is exposed above the edge, snow or dirt, layer by layer
      // (snow on a dirt bank, dirt dumped on snow).
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      for (int layer = 0; layer < 4 && roomM3 > 0.0F; layer++) {
        float vol = 0.0F;
        int g = Terrain::carveAbove(ix, iz, p.y, Terrain::MatSnow, roomG, &vol);
        float svol = 0.0F;
        int sg = 0;
        if (roomM3 - vol > 0.0F) {
          int soilRoom = static_cast<int>((roomM3 - vol) * kSoilDens * 1000.0F);
          sg = Terrain::carveAbove(ix, iz, p.y, Terrain::MatSoil, soilRoom, &svol);
        }
        if (g + sg <= 0) break;
        // Room is volume: packed material takes less of it than loose.
        cutThisFrameM3 += vol + svol;
        roomM3 -= vol + svol;
        roomG = roomM3 > 0.0F ? static_cast<int>(roomM3 * kSnowDens * 1000.0F) : 0;
        cutThisFrameG += g + sg;
        cutSoilG += sg;
        cutSoilM3 += svol;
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
      int put = Terrain::deposit(Terrain::cellOf(p.x), Terrain::cellOf(p.z), mat, g, dens);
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
  for (int w = 0; w < 4; w++) {
    const Vec4& axle = w < 2 ? rR : fR;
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
        Terrain::pack(ix, iz, kPackDens);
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
  bool full = heapedCapacityM3() - loadM3 <= 0.0F;
  float f = 0.0F;
  for (int a = 0; a < kN; a++) {
    float x = -kBucketHalfW + 2.0F * kBucketHalfW * (static_cast<float>(a) + 0.5F) / kN;
    Vec4 p = add(bucketPoint(kProfile[0][0], kProfile[0][1], x), mul(flatF, Terrain::kCell));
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
    hi.gradeN = -massKg * kG * rF.y;  // uphill slows, downhill pushes
    hyd.step(dt, hi);
    speed = hyd.state().speedMs * kUnitsPerM;
  }

  // Articulated kinematics: the rear axle rolls along its heading, the rear
  // frame yaws so the front axle can follow the bent pin.
  float denom = kLr + kLf * cosf(artic);
  yawR += speed * sinf(artic) / denom * dt;
  rx += sinf(yawR) * speed * dt;
  rz += cosf(yawR) * speed * dt;
  wheelSpin += speed / tireR * dt;

  // Cylinder rod speed over its moment arm is the joint's angular rate.
  lift += hyd.state().liftVelMs / Hydraulics::kLiftLeverM * dt;
  lift = clampf(lift, kLiftMin, kLiftMax);
  tilt += hyd.state().tiltVelMs / Hydraulics::kTiltLeverM * dt;
  tilt = clampf(tilt, kTiltMin, kTiltMax);

  // Settle into the snow: pack under the tires (moving or not, once per
  // cell, it only acts on looser snow), then solve on the packed surface.
  unsigned int tc0 = cyc();
  solvePose();
  Terrain::setSimCenter(joint.x, joint.z);
  packUnderWheels();
  solvePose();
  groundBucket();
  solvePose();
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
  costCyc[2] = cyc() - tc0;
  lipPrev = lip;
  lipPrevValid = true;

  // Let disturbed snow slump to its angle of repose around the bucket, for
  // a few seconds after the last cut, drag or pour. Two passes while snow
  // is actively moving so a pour settles into a cone as it lands.
  // Keeps going until a pass moves nothing (capped at 15 s).
  bool active = cutThisFrameG > 0 || dumpedThisFrameG > 0 || gradedThisFrameG > 0;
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
  if (relaxFrames <= 0) return;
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
