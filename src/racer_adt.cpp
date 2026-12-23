#include "racer_adt.hpp"

#include <math.h>

#include "racer_slope.hpp"
#include "racer_systems.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {

constexpr float kUnitsPerM = Terrain::kUnitsPerMetre;
constexpr float kEngineRpm = 1100.0F;
constexpr float kSwashLimit = 0.55F;
constexpr float kSwashRate = 1.4F;
constexpr float kArticRate = 0.9F;
constexpr float kSnowDens = 150.0F;
constexpr float kSoilDens = 1500.0F;
constexpr float kAmbientC = -10.0F;
constexpr float kG = 9.81F;
constexpr float kHoistLeverM = 0.40F;

Vec4 v3(float x, float y, float z) { return Vec4(x, y, z); }
Vec4 add(const Vec4& a, const Vec4& b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec4 sub(const Vec4& a, const Vec4& b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
Vec4 mul(const Vec4& a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
float dot3(const Vec4& a, const Vec4& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec4 norm3(const Vec4& a) {
  float l = sqrtf(dot3(a, a));
  if (l < 1e-6F) return v3(0.0F, 0.0F, 1.0F);
  return v3(a.x / l, a.y / l, a.z / l);
}
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

void DumpTruck::place(float x, float z, float yaw, float tireRadius) {
  tireR = tireRadius;
  cx = x;
  cz = z;
  yawC = yaw;
  artic = 0.0F;
  speed = 0.0F;
  slideLat = 0.0F;
  swash = 0.0F;
  hoist = 0.0F;
  wheelSpin = 0.0F;
  loadG = loadSoilG = 0;
  loadM3 = loadSoilM3 = 0.0F;
  receivedThisFrameG = dumpedThisFrameG = 0;
  receivedTotalG = dumpedTotalG = 0;
  relaxFrames = 0;
  bodyY = Terrain::heightAt(x, z) + tireR + 0.15F;
  pitch = roll = 0.0F;
  hyd.init(tireR / kUnitsPerM, kAmbientC, kAmbientC);
  buildPose();
  plant();
  buildPose();
}

void DumpTruck::warp(float x, float z, float yaw) {
  cx = x;
  cz = z;
  yawC = yaw;
  speed = 0.0F;
  slideLat = 0.0F;
  swash = 0.0F;
  bodyY = Terrain::heightAt(x, z) + tireR + 0.15F;
  pitch = roll = 0.0F;
  buildPose();
  plant();
  buildPose();
}

void DumpTruck::buildPose() {
  float yawB = yawC + artic;
  Vec4 cf(sinf(yawC), 0.0F, cosf(yawC));
  Vec4 bf(sinf(yawB), 0.0F, cosf(yawB));
  float cp = cosf(pitch), sp = sinf(pitch);
  float cr = cosf(roll), sr = sinf(roll);
  // Cab-forward in 3D, rolled and pitched.
  cF = norm3(v3(cf.x * cp, sp, cf.z * cp));
  Vec4 cr0(cosf(yawC) * cr, -sr, -sinf(yawC) * cr);
  cU = norm3(v3(cF.y * cr0.z - cF.z * cr0.y, cF.z * cr0.x - cF.x * cr0.z,
                cF.x * cr0.y - cF.y * cr0.x));
  if (cU.y < 0.0F) cU = mul(cU, -1.0F);
  cR = norm3(v3(cU.y * cF.z - cU.z * cF.y, cU.z * cF.x - cU.x * cF.z,
                cU.x * cF.y - cU.y * cF.x));
  bF = norm3(v3(bf.x * cp, sp, bf.z * cp));
  Vec4 br0(cosf(yawB) * cr, -sr, -sinf(yawB) * cr);
  bU = norm3(v3(bF.y * br0.z - bF.z * br0.y, bF.z * br0.x - bF.x * br0.z,
                bF.x * br0.y - bF.y * br0.x));
  if (bU.y < 0.0F) bU = mul(bU, -1.0F);
  bR = norm3(v3(bU.y * bF.z - bU.z * bF.y, bU.z * bF.x - bU.x * bF.z,
                bU.x * bF.y - bU.y * bF.x));
  // Pin is behind the cab axle (opposite cab-forward).
  cabAxle = v3(cx, bodyY, cz);
  joint = sub(cabAxle, mul(cF, kLc));
  bodyAxle = sub(joint, mul(bF, kLb));
  wheel[0] = sub(cabAxle, mul(cR, kHalfTrack));
  wheel[1] = add(cabAxle, mul(cR, kHalfTrack));
  wheel[2] = sub(bodyAxle, mul(bR, kHalfTrack));
  wheel[3] = add(bodyAxle, mul(bR, kHalfTrack));
  tail = bedPoint(kTailZ, kFloorY, 0.0F);
}

void DumpTruck::plant() {
  // Kinematic stance: sit the axles on the snow, pitch and roll from the
  // four contact heights. No rigid-body jitter to fight in this slice.
  float h[4];
  for (int i = 0; i < 4; i++) {
    h[i] = Terrain::heightAt(wheel[i].x, wheel[i].z) + tireR;
  }
  float cabH = 0.5F * (h[0] + h[1]);
  float bodyH = 0.5F * (h[2] + h[3]);
  float wheelbase = kLc + kLb;
  pitch = atanf((cabH - bodyH) / wheelbase);
  // buildPose lowers the right side for positive roll (cR.y = -sin roll),
  // so roll is left minus right. Right minus left tipped the truck the
  // wrong way on a side-slope and buried the uphill wheels.
  roll = atanf(((h[0] + h[2]) - (h[1] + h[3])) * 0.5F / (2.0F * kHalfTrack));
  // bodyY is the cab axle height (buildPose puts cabAxle at bodyY), not the
  // pin: the old pin interpolation sat the cab (kLc ahead of the pin) low
  // and put the wheels through the slope.
  bodyY = cabH;
  // A tire resting on a slope has its hub R / cos(slope) above the snow
  // straight below it, not R.
  {
    float ny = slopeNy(pitch, roll);
    bodyY += tireR * (1.0F / ny - 1.0F);
  }
  // A 20 degree clamp put the downhill wheels through a 26 degree face.
  // Past about 50 degrees the model is no longer a truck sitting on its
  // tires; short of that, the axles follow the snow and grip decides
  // whether it climbs.
  if (pitch > 0.95F) pitch = 0.95F;
  if (pitch < -0.95F) pitch = -0.95F;
  if (roll > 0.95F) roll = 0.95F;
  if (roll < -0.95F) roll = -0.95F;
}

Vec4 DumpTruck::bedPoint(float z, float y, float x) const {
  // Hoist: rotate about the tail hinge, so the head (toward the cab, z > tail)
  // rises and the load slides out the tail.
  float z0 = z - kTailZ, y0 = y - kFloorY;
  float c = cosf(hoist), s = sinf(hoist);
  float zr = kTailZ + z0 * c - y0 * s;
  float yr = kFloorY + z0 * s + y0 * c;
  return add(add(add(joint, mul(bF, zr)), mul(bU, yr)), mul(bR, x));
}

Vec4 DumpTruck::cabPoint(float z, float y, float x) const {
  return add(add(add(joint, mul(cF, z)), mul(cU, y)), mul(cR, x));
}

bool DumpTruck::containsPour(float x, float y, float z) const {
  if (hoist > 0.18F) return false;
  Vec4 d = sub(v3(x, y, z), joint);
  float lz = dot3(d, bF), ly = dot3(d, bU), lx = dot3(d, bR);
  // A bucket lip a little below the floor still pours in; 0.20 m of margin
  // was rejecting a valid side-load (lip 10 cm under the floor).
  const float m = 0.40F;
  if (lx < -kBodyHalfW - m || lx > kBodyHalfW + m) return false;
  if (lz < kTailZ - m || lz > kHeadZ + m) return false;
  if (ly < -0.50F || ly > kFloorY + kBodyH + 1.50F) return false;
  return true;
}

int DumpTruck::receive(unsigned char mat, int massG, unsigned short dens) {
  receivedThisFrameG = 0;
  if (massG <= 0 || hoist > 0.18F) return 0;
  float d = dens > 0 ? static_cast<float>(dens) : (mat == Terrain::MatSoil ? kSoilDens : kSnowDens);
  float room = kStruckM3 * 1.20F - loadM3;
  if (room <= 0.0F) return 0;
  int maxG = static_cast<int>(room * d * 1000.0F);
  if (maxG < 0) maxG = 0;
  int take = massG < maxG ? massG : maxG;
  if (take <= 0) return 0;
  float m3 = static_cast<float>(take) / (d * 1000.0F);
  loadG += take;
  loadM3 += m3;
  if (mat == Terrain::MatSoil) {
    loadSoilG += take;
    loadSoilM3 += m3;
  }
  receivedThisFrameG = take;
  receivedTotalG += take;
  return take;
}

float DumpTruck::hoistTau() const {
  // Body and load centres measured from the tail hinge, along the floor.
  const float bodyD = (0.0F - kTailZ) * 0.5F / kUnitsPerM;  // mid-body, metres
  const float loadD = (0.0F - kTailZ) * 0.45F / kUnitsPerM;
  float loadKg = static_cast<float>(loadG) * 0.001F;
  // cos(hoist): at 0 the floor is level and the weight is a full moment;
  // at 90 deg it hangs over the hinge and the hoist is unloaded.
  return kG * cosf(hoist) * (kBodyMassKg * bodyD + loadKg * loadD);
}

void DumpTruck::tip(float dt) {
  dumpedThisFrameG = 0;
  if (loadG <= 0 || hoist < 0.35F) return;
  float rate = (hoist - 0.35F) * 2.2F;  // fraction of the load per second
  int want = static_cast<int>(static_cast<float>(loadG) * rate * dt) + 2000;
  if (want > loadG) want = loadG;
  // Spread the pour so a 2.4 m3 dump does not blow the 16.7 ms frame.
  if (want > 4000) want = 4000;
  int snowG = loadG - loadSoilG;
  float snowM3 = loadM3 - loadSoilM3;
  int wantSoil = loadSoilG > 0 ? static_cast<int>(static_cast<long long>(want) * loadSoilG / loadG) : 0;
  if (wantSoil > loadSoilG) wantSoil = loadSoilG;
  int wantSnow = want - wantSoil;
  if (wantSnow > snowG) wantSnow = snowG;
  float snowDensF = snowM3 > 1e-6F && snowG > 0 ? static_cast<float>(snowG) / (snowM3 * 1000.0F) : kSnowDens;
  float soilDensF = loadSoilM3 > 1e-6F && loadSoilG > 0
                        ? static_cast<float>(loadSoilG) / (loadSoilM3 * 1000.0F) : kSoilDens;
  int across = static_cast<int>(2.0F * kBodyHalfW / Terrain::kCell);
  if (across < 1) across = 1;
  if (across > 5) across = 5;
  int outSnow = 0, outSoil = 0;
  Vec4 lip = bedPoint(kTailZ - 0.08F, kFloorY, 0.0F);
  for (int m = 0; m < 2; m++) {
    int w = m == 0 ? wantSnow : wantSoil;
    if (w <= 0) continue;
    unsigned char mat = m == 0 ? Terrain::MatSnow : Terrain::MatSoil;
    unsigned short dens = static_cast<unsigned short>((m == 0 ? snowDensF : soilDensF) + 0.5F);
    int each = w / across;
    int rest = w - each * across;
    for (int a = 0; a < across; a++) {
      float k = (static_cast<float>(a) + 0.5F) / static_cast<float>(across);
      float x = -kBodyHalfW + 2.0F * kBodyHalfW * k;
      Vec4 p = bedPoint(kTailZ - 0.08F, kFloorY, x);
      int g = each + (a == 0 ? rest : 0);
      int put = Terrain::deposit(Terrain::cellOf(p.x), Terrain::cellOf(p.z), mat, g, dens);
      if (m == 0) outSnow += put; else outSoil += put;
    }
  }
  (void)lip;
  dumpedThisFrameG = outSnow + outSoil;
  loadG -= dumpedThisFrameG;
  loadSoilG -= outSoil;
  loadM3 -= static_cast<float>(outSnow) / (snowDensF * 1000.0F) +
            static_cast<float>(outSoil) / (soilDensF * 1000.0F);
  loadSoilM3 -= static_cast<float>(outSoil) / (soilDensF * 1000.0F);
  if (loadG <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
  if (loadSoilG <= 0 || loadSoilM3 < 0.0F) loadSoilM3 = 0.0F;
  dumpedTotalG += dumpedThisFrameG;
  if (dumpedThisFrameG > 0) {
    relaxFrames = 180;
    relaxX = Terrain::cellOf(tail.x);
    relaxZ = Terrain::cellOf(tail.z);
  }
}

void DumpTruck::update(float dt, const AdtInput& in) {
  receivedThisFrameG = 0;
  float wantArtic = -clampf(in.steer, -1.0F, 1.0F) * kArticMax;
  float da = wantArtic - artic;
  float astep = kArticRate * dt;
  artic += clampf(da, -astep, astep);

  float wantSwash = clampf(in.drive, -1.0F, 1.0F) * kSwashLimit;
  float ds = wantSwash - swash;
  swash += clampf(ds, -kSwashRate * dt, kSwashRate * dt);

  const float loadKg = static_cast<float>(loadG) * 0.001F;
  const float massKg = kMassKg + loadKg;
  hoistLoadPa = hoistTau() / kHoistLeverM / Hydraulics::kLiftAreaM2;
  rollResistN = 0.05F * massKg * kG;
  HydraulicsInput hi{};
  hi.swash = swash;
  hi.liftSpool = clampf(in.hoist, -1.0F, 1.0F);
  hi.tiltSpool = 0.0F;
  hi.liftLoadPa = hoistLoadPa;
  hi.tiltLoadPa = 0.0F;
  hi.liftStopHi = hoist >= kHoistMax - 1e-4F;
  hi.liftStopLo = hoist <= kHoistMin + 1e-4F;
  hi.tiltStopHi = true;
  hi.tiltStopLo = true;
  hi.massKg = massKg;
  hi.resistN = rollResistN;
  if (fabsf(swash) < 0.01F && fabsf(hyd.state().speedMs) < 0.3F) hi.resistN += 30000.0F;
  float ny = slopeNy(pitch, roll);
  hi.gradeN = -massKg * kG * sinf(pitch);
  // Driven winter tires on snow. n.y, not just the heading's cosine, so a
  // side-slope takes grip away from the climb.
  hi.tractionMaxN = 0.62F * massKg * kG * ny;
  float slideIgnore = 0.0F;
  slopeSlideTick(dt, massKg, hi.tractionMaxN, massKg * kG * sinf(pitch), massKg * kG * sinf(roll), 4.0F, slideIgnore,
                 slideLat);
  hyd.step(dt, hi);
  speed = hyd.state().speedMs * kUnitsPerM;

  // Front-driven, pin behind the cab axle (see m11 notes).
  float denom = kLc * cosf(artic) + kLb;
  if (fabsf(denom) < 0.05F) denom = denom < 0.0F ? -0.05F : 0.05F;
  yawC += -speed * sinf(artic) / denom * dt;
  cx += sinf(yawC) * speed * dt + cosf(yawC) * slideLat * kUnitsPerM * dt;
  cz += cosf(yawC) * speed * dt - sinf(yawC) * slideLat * kUnitsPerM * dt;
  wheelSpin += speed / tireR * dt;

  hoist += hyd.state().liftVelMs / kHoistLeverM * dt;
  hoist = clampf(hoist, kHoistMin, kHoistMax);

  plant();
  buildPose();
  Terrain::setSimCenter(joint.x, joint.z);
  tip(dt);
  tail = bedPoint(kTailZ, kFloorY, 0.0F);
  // Don't slump on the pour frame: Terrain::relax over a fresh tip is what
  // blew the 16.7 ms budget (17+ ms inside the vehicle update).
  if (relaxFrames > 0 && dumpedThisFrameG == 0 && Terrain::simRelaxAllowed()) {
    int box[4];
    int moved = Terrain::relax(relaxX - 10, relaxZ - 10, relaxX + 10, relaxZ + 10, 1, box);
    if (moved <= 0) relaxFrames = 0;
    else {
      relaxFrames--;
      relaxX = (box[0] + box[2]) / 2;
      relaxZ = (box[1] + box[3]) / 2;
    }
  }
}

}  // namespace Racer
