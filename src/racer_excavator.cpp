#include "racer_excavator.hpp"
#include "racer_dig.hpp"

#include "racer_rigs.hpp"

#include <math.h>

#include "racer_hydraulics.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

// Side profile of the bucket: pin, teeth, then the shell back to the pin.
// u runs pin -> teeth, v away from the mouth (the shell side).
const float Excavator::kProfile[Excavator::kProfileN][2] = {
    {0.00F, 0.00F},  // pin
    {1.00F, 0.00F},  // teeth
    {0.92F, 0.18F},
    {0.75F, 0.40F},
    {0.45F, 0.50F},
    {0.15F, 0.38F},
};

namespace {

constexpr float kU = Terrain::kUnitsPerMetre;
constexpr float kG = 9.81F;
constexpr float kSnowDens = 150.0F;
constexpr float kSoilDens = 1500.0F;
constexpr float kReliefPa = 300.0e5F;
constexpr float kStandbyPa = 20.0e5F;
constexpr float kPumpLmin = 150.0F;     // two 75 L/min pumps, summed
constexpr float kSwingMax = Excavator::kSwingMaxR;  // rad/s (8.6 rpm)
// M15 swing: the slew motor's torque and its brake (crossover reliefs, a
// little softer, so the house coasts) against the house's inertia, which
// the front's reach and the load raise (about 1.2 rad/s^2 unloaded, near
// half that with a heaped bucket of dirt at full reach).
constexpr float kHouseI = 6000.0F;        // kg m^2, house + counterweight
constexpr float kSwingTorque = 18500.0F;  // N m at the ring
constexpr float kSwingBrake = 14500.0F;
constexpr float kWobW = 7.5F;             // rad/s, the house rocking on the ring
constexpr float kWobZeta = 0.35F;
constexpr float kTrackMax = 1.40F;      // m/s (5 km/h): a walk, not a drive
constexpr float kTrackAcc = 1.50F;      // m/s^2
constexpr float kTrackBrake = 2.60F;    // travel motor brake valves
constexpr float kTurnEff = 0.85F;       // tracks scrub sideways in a turn
// M15 front: spools ease open (lever to full in ~0.2 s) and shut a little
// faster, each joint has its own acceleration (heavier links slower, more so
// loaded), the pump's power is capped (pressure up, flow down) and the
// cylinders cushion the last 0.12 rad of their travel.
constexpr float kSpoolOpen = 5.0F, kSpoolClose = 8.0F;  // per second
constexpr float kJointAcc[3] = {2.4F, 3.4F, 8.0F};      // rad/s^2
constexpr float kPowerW = 42000.0F;
constexpr float kCushion = 0.12F;
// Per joint (boom, stick, bucket): rate at full spool and no load (rad/s),
// cylinder torque about the joint at the relief (N m), flow at full spool.
constexpr float kRateMax[3] = {0.45F, 0.60F, 1.00F};
constexpr float kTorqueMax[3] = {190000.0F, 115000.0F, 60000.0F};
constexpr float kFlowLmin[3] = {120.0F, 100.0F, 80.0F};
constexpr float kOilHeatJK = 260000.0F;  // oil + tank + steel it soaks into
constexpr float kCoolerWK = 800.0F;  // the oil cooler, fully open
constexpr float kTankWK = 60.0F;     // tank, lines and steel to the air
// The cooler's thermostat bypasses it below 50 C and is fully open at 60 C,
// so a working machine on a cold day keeps its oil warm.
constexpr float kThermoOpenC = 50.0F;

Vec4 v3(float x, float y, float z) { return Vec4(x, y, z); }
inline unsigned int cyc() {
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}
Vec4 cross3(const Vec4& a, const Vec4& b) {
  return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
float dot3(const Vec4& a, const Vec4& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec4 norm3(const Vec4& a) {
  float l = sqrtf(dot3(a, a));
  if (l < 1e-6F) return v3(0.0F, 0.0F, 1.0F);
  return v3(a.x / l, a.y / l, a.z / l);
}
Vec4 add(const Vec4& a, const Vec4& b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
Vec4 mul(const Vec4& a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float approach(float v, float target, float step) {
  if (v < target) return v + step < target ? v + step : target;
  return v - step > target ? v - step : target;
}
// Speeding up (same sign, more) uses up, slowing or reversing uses down.
float ease(float v, float target, float up, float down, float dt) {
  bool faster = target * v >= 0.0F && fabsf(target) > fabsf(v);
  return approach(v, target, (faster ? up : down) * dt);
}

}  // namespace

void Excavator::place(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  swing = 0.0F;
  swingRate = 0.0F;
  swingWob = swingWobV = 0.0F;
  for (int j = 0; j < 3; j++) spoolCur[j] = qRate[j] = 0.0F;
  trackV[0] = trackV[1] = 0.0F;
  tipPrevValid = false;
  float a = 0.0F;
  for (int i = 0; i < kProfileN; i++) {
    const float* p = kProfile[i];
    const float* q = kProfile[(i + 1) % kProfileN];
    a += p[0] * q[1] - q[0] * p[1];
  }
  capStruckM3 = fabsf(a) * 0.5F * 2.0F * kBucketHalfWM;
  pitch = roll = 0.0F;
  baseY = Terrain::heightAt(x, z);
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
}

void Excavator::jointsRY(float a1, float a2r, float a3r, float* r1, float* y1, float* r2,
                         float* y2, float* rt, float* yt) const {
  float a2 = a1 + a2r;
  float a3 = a2 + a3r;
  *r1 = kFootR + kBoomM * cosf(a1);
  *y1 = kFootY + kBoomM * sinf(a1);
  *r2 = *r1 + kStickM * cosf(a2);
  *y2 = *y1 + kStickM * sinf(a2);
  *rt = *r2 + kBucketM * cosf(a3);
  *yt = *y2 + kBucketM * sinf(a3);
}

Vec4 Excavator::planePoint(float r, float y, float lat) const {
  return add(add(add(origin, mul(hF, r * kU)), mul(hU, y * kU)), mul(hR, lat * kU));
}

Vec4 Excavator::housePoint(float fwd, float up, float right) const {
  return add(add(add(origin, mul(hF, fwd * kU)), mul(hU, up * kU)), mul(hR, right * kU));
}

Vec4 Excavator::trackPoint(float fwd, float up, float right) const {
  return add(add(add(origin, mul(tF, fwd * kU)), mul(tU, up * kU)), mul(tR, right * kU));
}

Vec4 Excavator::bucketPoint(float u, float v, float lat) const {
  float r1, y1, r2, y2, rt, yt;
  jointsRY(q1, q2, q3, &r1, &y1, &r2, &y2, &rt, &yt);
  float a3 = q1 + q2 + q3;
  float c = cosf(a3), s = sinf(a3);
  // Shell side is the chord turned counter-clockwise in the boom plane.
  return planePoint(r2 + u * c - v * s, y2 + u * s + v * c, lat);
}

bool Excavator::solveIK(float r, float y, float a3, float* o1, float* o2, float* o3) const {
  float pr = r - kBucketM * cosf(a3);
  float py = y - kBucketM * sinf(a3);
  float dx = pr - kFootR;
  float dy = py - kFootY;
  float d0 = sqrtf(dx * dx + dy * dy);
  if (d0 < 1e-4F) d0 = 1e-4F;
  float ux = dx / d0, uy = dy / d0;
  bool ok = true;
  float d = d0;
  const float dMax = kBoomM + kStickM - 0.02F;
  const float dMin = fabsf(kBoomM - kStickM) + 0.02F;
  if (d > dMax) {
    d = dMax;
    ok = false;
  }
  if (d < dMin) {
    d = dMin;
    ok = false;
  }
  pr = kFootR + ux * d;
  py = kFootY + uy * d;
  // Boom above the line to the bucket pin, the stick hanging from it.
  float c = (kBoomM * kBoomM + d * d - kStickM * kStickM) / (2.0F * kBoomM * d);
  float a1 = atan2f(uy, ux) + acosf(clampf(c, -1.0F, 1.0F));
  float r1 = kFootR + kBoomM * cosf(a1);
  float y1 = kFootY + kBoomM * sinf(a1);
  float a2 = atan2f(py - y1, pr - r1);
  float j2 = a2 - a1;
  while (j2 > 3.14159265F) j2 -= 6.2831853F;
  while (j2 < -3.14159265F) j2 += 6.2831853F;
  float j3 = a3 - a2;
  while (j3 > 3.14159265F) j3 -= 6.2831853F;
  while (j3 < -3.14159265F) j3 += 6.2831853F;
  *o1 = clampf(a1, kQ1Min, kQ1Max);
  *o2 = clampf(j2, kQ2Min, kQ2Max);
  *o3 = clampf(j3, kQ3Min, kQ3Max);
  return ok && *o1 == a1 && *o2 == j2 && *o3 == j3;
}

void Excavator::buildPose() {
  Vec4 ff(sinf(yaw), 0.0F, cosf(yaw));
  Vec4 rf(cosf(yaw), 0.0F, -sinf(yaw));
  float cp = cosf(pitch), sp = sinf(pitch);
  float cr = cosf(roll), sr = sinf(roll);
  Vec4 f = v3(ff.x * cp, sp, ff.z * cp);
  Vec4 r0 = v3(rf.x * cr, -sr, rf.z * cr);  // roll > 0: right side down
  Vec4 u = norm3(cross3(f, r0));
  if (u.y < 0.0F) u = mul(u, -1.0F);
  tF = norm3(f);
  tR = norm3(cross3(u, tF));
  if (dot3(tR, rf) < 0.0F) tR = mul(tR, -1.0F);
  tU = u;
  float cs = cosf(swing + swingWob), ss = sinf(swing + swingWob);
  hF = add(mul(tF, cs), mul(tR, ss));
  hR = add(mul(tR, cs), mul(tF, -ss));
  hU = tU;
  origin = v3(x, baseY, z);
  float r1, y1, r2, y2;
  jointsRY(q1, q2, q3, &r1, &y1, &r2, &y2, &tipRm, &tipYm);
  tipW = planePoint(tipRm, tipYm, 0.0F);
}

// The undercarriage is rigid: it rests on the snow top under its four
// track ends (packed by its own weight), pitch and roll following the
// ground (low-passed: a track bridges small bumps).
void Excavator::seatOnGround(float dt) {
  float hc = 0.5F * kContactM * kU;
  float hg = 0.5F * kGaugeM * kU;
  Vec4 ff(sinf(yaw), 0.0F, cosf(yaw));
  Vec4 rf(cosf(yaw), 0.0F, -sinf(yaw));
  float h[4];  // FL, FR, RL, RR
  for (int i = 0; i < 4; i++) {
    float a = i < 2 ? hc : -hc;
    float b = (i & 1) ? hg : -hg;
    float px = x + ff.x * a + rf.x * b;
    float pz = z + ff.z * a + rf.z * b;
    h[i] = Terrain::heightAt(px, pz);
  }
  float wantY = 0.25F * (h[0] + h[1] + h[2] + h[3]);
  float wantP = atanf(((h[0] + h[1]) - (h[2] + h[3])) * 0.5F / (kContactM * kU));
  float wantR = atanf(((h[0] + h[2]) - (h[1] + h[3])) * 0.5F / (kGaugeM * kU));
  {
    // M15: a loaded, reached-out front tips the machine toward it on its
    // track springs and pads (under a degree), the counterweight back when
    // the front is tucked.
    float r1, y1, r2, y2, rt, yt;
    jointsRY(q1, q2, q3, &r1, &y1, &r2, &y2, &rt, &yt);
    float a3 = q1 + q2 + q3;
    float kr = r2 + 0.50F * cosf(a3) - 0.25F * sinf(a3);
    float m = kBoomKg * 0.5F * (kFootR + r1) + kStickKg * 0.5F * (r1 + r2) +
              (kBucketKg + static_cast<float>(loadG) * 0.001F) * kr;
    loadTilt = clampf((m - 2500.0F) / 250000.0F, -0.004F, 0.02F);
    wantP -= loadTilt * cosf(swing);
    wantR += loadTilt * sinf(swing);
  }
  if (dt < 0.0F) {
    baseY = wantY;
    pitch = wantP;
    roll = wantR;
    return;
  }
  float k = 1.0F - expf(-8.0F * dt);
  baseY += (wantY - baseY) * k;
  pitch += (wantP - pitch) * k;
  roll += (wantR - roll) * k;
}

// Each track's contact (2.2 x 0.45 m) packs the snow to carry the machine's
// ground pressure (~40 kPa): rho = 150 + 400 p / (p + 60 kPa), as the tires.
void Excavator::packUnderTracks() {
  packSinkMilli = 0;
  float loadKg = kMassKg + static_cast<float>(loadG) * 0.001F;
  float pPa = loadKg * kG / (2.0F * kContactM * kShoeM);
  float rho = kSnowDens + 400.0F * pPa / (pPa + 60000.0F);
  unsigned short dens = static_cast<unsigned short>(rho);
  Vec4 ff(sinf(yaw), 0.0F, cosf(yaw));
  Vec4 rf(cosf(yaw), 0.0F, -sinf(yaw));
  const int nl = static_cast<int>(kContactM / Terrain::kCellM);
  const int nw = static_cast<int>(kShoeM / Terrain::kCellM);
  for (int side = -1; side <= 1; side += 2) {
    float off = 0.5F * kGaugeM * static_cast<float>(side);
    for (int i = 0; i <= nl; i++) {
      float a = (-0.5F * kContactM + kContactM * static_cast<float>(i) / nl) * kU;
      for (int j = 0; j <= nw; j++) {
        float b = (off - 0.5F * kShoeM + kShoeM * static_cast<float>(j) / nw) * kU;
        int ix = Terrain::cellOf(x + ff.x * a + rf.x * b);
        int iz = Terrain::cellOf(z + ff.z * a + rf.z * b);
        if (!Terrain::chunkEdited(ix, iz)) continue;
        packSinkMilli += Terrain::pack(ix, iz, dens, 8);
      }
    }
  }
}

void Excavator::hydraulics(float dt, const ExcavatorInput& in) {
  // Oil viscosity slows everything when cold (orifice and hose losses).
  viscCst = Hydraulics::viscosityCst(oilC);
  float visc = clampf(sqrtf(60.0F / viscCst), 0.25F, 1.0F);

  // Joint geometry (boom plane, metres).
  float r1, y1, r2, y2, rt, yt;
  jointsRY(q1, q2, q3, &r1, &y1, &r2, &y2, &rt, &yt);
  const float loadKg = static_cast<float>(loadG) * 0.001F;

  // Swing (its own motor circuit): the house's inertia about the ring sets
  // how fast the motor spins it up and how far the brake lets it coast.
  // Countering the swing (lever the other way) brakes and drives together.
  {
    float ca = cosf(q1 + q2 + q3), sa = sinf(q1 + q2 + q3);
    float kr0 = r2 + 0.50F * ca - 0.25F * sa;
    float rb = 0.5F * (kFootR + r1), rs = 0.5F * (r1 + r2);
    swingInertia = kHouseI + kBoomKg * rb * rb + kStickKg * rs * rs + (kBucketKg + loadKg) * kr0 * kr0;
    float aDrive = kSwingTorque / swingInertia;
    swingBrakeA = kSwingBrake / swingInertia;
    float want = clampf(in.swing, -1.0F, 1.0F) * kSwingMax * visc;
    float prev = swingRate;
    float down = want * swingRate < 0.0F ? aDrive + 0.5F * swingBrakeA : swingBrakeA;
    swingRate = ease(swingRate, want, aDrive, down, dt);
    swing += swingRate * dt;
    // The house rocks on the ring's compliance against what the motor and
    // brake do: a small lag spinning up, a little overshoot that dies out
    // after a stop.
    float sAcc = dt > 1e-5F ? (swingRate - prev) / dt : 0.0F;
    swingWobV += (-0.6F * sAcc - kWobW * kWobW * swingWob - 2.0F * kWobZeta * kWobW * swingWobV) * dt;
    swingWob = clampf(swingWob + swingWobV * dt, -0.03F, 0.03F);
  }
  // Travel: each track's motor eases up and brakes harder; counter-rotated
  // tracks pivot the machine on the spot, scrubbing (slower than the track
  // speed difference alone), and a hard turn drags the pair down a little.
  {
    float tl = clampf(in.trackL, -1.0F, 1.0F), tr = clampf(in.trackR, -1.0F, 1.0F);
    float scrub = 1.0F - 0.10F * fabsf(tl - tr);
    for (int s = 0; s < 2; s++) {
      float want = (s == 0 ? tl : tr) * kTrackMax * visc * scrub;
      trackV[s] = ease(trackV[s], want, kTrackAcc, kTrackBrake, dt);
      trackPhase[s] += trackV[s] * dt;
    }
  }
  float v = 0.5F * (trackV[0] + trackV[1]);
  yaw += (trackV[0] - trackV[1]) / kGaugeM * kTurnEff * dt;
  x += sinf(yaw) * v * kU * dt;
  z += cosf(yaw) * v * kU * dt;
  const float pr[3] = {kFootR, r1, r2};
  const float py[3] = {kFootY, y1, y2};
  float a2 = q1 + q2;
  float a3 = a2 + q3;
  const float lever[3] = {clampf(in.boom, -1.0F, 1.0F), clampf(in.stick, -1.0F, 1.0F),
                          -clampf(in.bucket, -1.0F, 1.0F)};  // curl in = q3 down
  // The spools follow the levers, not jump to them (pilot oil, spool mass).
  for (int j = 0; j < 3; j++) spoolCur[j] = ease(spoolCur[j], lever[j], kSpoolOpen, kSpoolClose, dt);
  const float* spool = spoolCur;
  // Flow sharing: the pump gives what it has in proportion to demand.
  float demand = 0.0F;
  for (int j = 0; j < 3; j++) demand += fabsf(spool[j]) * kFlowLmin[j];
  float share = demand > kPumpLmin ? kPumpLmin / demand : 1.0F;
  pumpLmin = demand < kPumpLmin ? demand : kPumpLmin;

  // Commanded (unloaded) tip velocity: sum of each joint's rate times its
  // arm (perpendicular), for the direction the digging force acts in.
  float w0[3];
  for (int j = 0; j < 3; j++) w0[j] = spool[j] * kRateMax[j] * share * visc;
  float vr = 0.0F, vy = 0.0F;
  for (int j = 0; j < 3; j++) {
    vr += -w0[j] * (yt - py[j]);
    vy += w0[j] * (rt - pr[j]);
  }
  float vl = sqrtf(vr * vr + vy * vy);
  float fr = 0.0F, fy = 0.0F;
  digResistN = 0.0F;
  if (vl > 1e-4F) {
    float ur = vr / vl, uy = vy / vl;
    // Cutting only when the teeth lead (along the chord) or the mouth does.
    float er = cosf(a3), ey = sinf(a3);
    float mr = sinf(a3), my = -cosf(a3);
    if (ur * (er + mr) + uy * (ey + my) > 0.0F) {
      // Bucket's vertical extent in the boom plane, about the teeth.
      float c = cosf(a3), s = sinf(a3);
      float ylo = 1e9F, yhi = -1e9F;
      for (int i = 0; i < kProfileN; i++) {
        float yy = y2 + kProfile[i][0] * s + kProfile[i][1] * c;
        if (yy < ylo) ylo = yy;
        if (yy > yhi) yhi = yy;
      }
      if (yhi - ylo > 0.8F) yhi = ylo + 0.8F;
      const int kN = 4;
      const float segM = 2.0F * kBucketHalfWM / kN;
      float f = 0.0F;
      for (int k = 0; k < kN; k++) {
        float lat = -kBucketHalfWM + segM * (static_cast<float>(k) + 0.5F);
        Vec4 p = planePoint(rt + ur * 0.12F, yt + uy * 0.12F, lat);
        float b0 = planePoint(rt + ur * 0.12F, ylo, lat).y;
        float b1 = planePoint(rt + ur * 0.12F, yhi, lat).y;
        int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
        Terrain::Column col;
        Terrain::columnAt(ix, iz, &col);
        for (int sI = 0; sI < col.n; sI++) {
          const Terrain::Span& sp = col.s[sI];
          float lo = sp.bot > b0 ? sp.bot : b0;
          float hi = sp.top < b1 ? sp.top : b1;
          if (hi <= lo) continue;
          float t = (hi - lo) / kU;
          float kc;
          if (sp.mat == Terrain::MatSnow) {
            float rr = static_cast<float>(sp.dens) / kSnowDens;
            kc = 3000.0F * rr * rr;
          } else if (sp.mat == Terrain::MatSoil) {
            kc = (sp.flags & 2) ? 260000.0F : 90000.0F;
          } else {
            kc = 5.0e6F;
          }
          f += segM * t * kc;
        }
      }
      if (heapedCapacityM3() - loadM3 <= 0.0F) f *= 2.5F;
      digResistN = f;
      fr = -ur * f;
      fy = -uy * f;
    }
  }

  // Each cylinder: the torque it must make against gravity and the teeth,
  // as a fraction of what it makes at the relief. Past 1 it stalls and its
  // flow goes over the relief.
  float power = 0.0F;
  float wT[3];
  // Centres: boom mid, stick mid, bucket + load at the bucket centroid.
  float cb = cosf(a3), sb = sinf(a3);
  float kr = r2 + 0.50F * cb - 0.25F * sb;
  const float mr[3] = {0.5F * (kFootR + r1), 0.5F * (r1 + r2), kr};
  const float mm[3] = {kBoomKg, kStickKg, kBucketKg + loadKg};
  float relief = 0.0F;
  float heat = 0.0F;
  float pMax = kStandbyPa;
  for (int j = 0; j < 3; j++) {
    float tauExt = 0.0F;  // counter-clockwise +
    for (int m = j; m < 3; m++) tauExt += -mm[m] * kG * (mr[m] - pr[j]);
    tauExt += (rt - pr[j]) * fy - (yt - py[j]) * fr;
    float dir = spool[j] > 0.0F ? 1.0F : (spool[j] < 0.0F ? -1.0F : 0.0F);
    // Holding: the cylinder takes the static load.
    float lam = dir != 0.0F ? -tauExt * dir / kTorqueMax[j] : fabsf(tauExt) / kTorqueMax[j];
    cylP[j] = kStandbyPa + (lam > 0.0F ? lam : 0.0F) * (kReliefPa - kStandbyPa);
    if (cylP[j] > kReliefPa) cylP[j] = kReliefPa;
    float q = fabsf(spool[j]) * kFlowLmin[j] * share;
    stalled[j] = false;
    float w = 0.0F;
    if (dir != 0.0F) {
      if (lam >= 1.0F) {
        stalled[j] = true;
        relief += q;
        heat += kReliefPa * q / 60000.0F;
      } else {
        float f = lam > 0.0F ? sqrtf(1.0F - lam) : 1.0F;
        w = w0[j] * f;
        power += cylP[j] * q * f / 60000.0F;
        // Metering loss across the valve, a share of the pump's margin.
        heat += 0.35F * (kReliefPa - cylP[j]) * q / 60000.0F * (1.0F - f);
      }
    }
    if (cylP[j] > pMax) pMax = cylP[j];
    wT[j] = w;
  }
  // The pump's regulator holds its power under the engine's: pressure up,
  // flow down, so a hard dig or a heavy lift slows every function.
  powerW = power;
  float pScale = power > kPowerW ? kPowerW / power : 1.0F;
  powerLimited = pScale < 1.0F;
  const float qMin[3] = {kQ1Min, kQ2Min, kQ3Min}, qMax[3] = {kQ1Max, kQ2Max, kQ3Max};
  const float qNow[3] = {q1, q2, q3};
  float heavy = 1.0F / (1.0F + loadKg / 600.0F);  // a loaded front speeds up slower
  for (int j = 0; j < 3; j++) {
    float w = wT[j] * pScale;
    // End-of-travel cushions: the last kCushion rad slows to a quarter.
    float room = w > 0.0F ? qMax[j] - qNow[j] : qNow[j] - qMin[j];
    if (w != 0.0F && room < kCushion) w *= 0.25F + 0.75F * (room > 0.0F ? room : 0.0F) / kCushion;
    if (stalled[j]) {
      qRate[j] = 0.0F;  // a cylinder over its relief stops dead
    } else {
      float acc = kJointAcc[j] * (j < 2 ? heavy : 1.0F) * visc;
      qRate[j] = ease(qRate[j], w, acc, acc * 1.5F, dt);
    }
  }
  reliefLmin = relief;
  // Hoses and standby: a few kW whenever oil moves.
  heat += 0.08F * pMax * pumpLmin / 60000.0F + 1500.0F;
  heatW = heat;
  float open = clampf((oilC - kThermoOpenC) * 0.1F, 0.0F, 1.0F);
  oilC += (heat - (kTankWK + kCoolerWK * open) * (oilC - ambientC)) / kOilHeatJK * dt;

  {
    // Selfclip: the stick and bucket slow and stop short of the house, cab
    // and undercarriage instead of passing through them.
    float qs[3] = {q1, q2, q3};
    const float qn[3] = {clampf(q1 + qRate[0] * dt, kQ1Min, kQ1Max), clampf(q2 + qRate[1] * dt, kQ2Min, kQ2Max),
                         clampf(q3 + qRate[2] * dt, kQ3Min, kQ3Max)};
    bodyHeld = Clear::guardStep<3>(qs, qn, [this](const float* q) { return bodyClearance(q[0], q[1], q[2]); });
    if (bodyHeld && dt > 0.0F) {
      const float was[3] = {q1, q2, q3};
      for (int j = 0; j < 3; j++) {
        if (qs[j] != qn[j]) qRate[j] = (qs[j] - was[j]) / dt;
      }
    }
    q1 = qs[0];
    q2 = qs[1];
    q3 = qs[2];
  }
  const float qAfter[3] = {q1, q2, q3};
  for (int j = 0; j < 3; j++) {
    if ((qAfter[j] <= qMin[j] && qRate[j] < 0.0F) || (qAfter[j] >= qMax[j] && qRate[j] > 0.0F)) qRate[j] = 0.0F;
  }
}

float Excavator::bodyClearance(float a1, float a2r, float a3r) const {
  using namespace Rig::Excav;
  float r1, y1, r2, y2, rt, yt;
  jointsRY(a1, a2r, a3r, &r1, &y1, &r2, &y2, &rt, &yt);
  // Body: everything from the deck front back, up to the cab roof (the
  // bucket's width overlaps the cab), and the undercarriage at any swing.
  auto sd = [](float r, float y) {
    float a = r - kHouseFrontR;
    if (y - kCabTopY > a) a = y - kCabTopY;
    float b = r - kUnderR;
    if (y - kUnderTopY > b) b = y - kUnderTopY;
    return a < b ? a : b;
  };
  float c = 9.0F;
  // Bucket profile corners and edge midpoints.
  float a3 = a1 + a2r + a3r;
  float cs = cosf(a3), sn = sinf(a3);
  for (int i = 0; i < kProfileN; i++) {
    const float* p = kProfile[i];
    const float* q = kProfile[(i + 1) % kProfileN];
    float u = p[0], v = p[1];
    float d = sd(r2 + u * cs - v * sn, y2 + u * sn + v * cs);
    if (d < c) c = d;
    u = 0.5F * (p[0] + q[0]);
    v = 0.5F * (p[1] + q[1]);
    d = sd(r2 + u * cs - v * sn, y2 + u * sn + v * cs);
    if (d < c) c = d;
  }
  // Stick from its heel to the bucket pin.
  float a2 = a1 + a2r;
  float hr = r1 - kStickHeelM * cosf(a2), hy = y1 - kStickHeelM * sinf(a2);
  for (int k = 0; k < 4; k++) {
    float t = 0.25F * static_cast<float>(k);
    float d = sd(hr + (r2 - hr) * t, hy + (y2 - hy) * t);
    if (d < c) c = d;
  }
  return c;
}

float Excavator::holdCapacityM3() const {
  // Mouth-up component of the mouth's normal: 1 curled right in, 0 with the
  // mouth vertical, below -0.15 it pours (dump).
  float my = -cosf(q1 + q2 + q3);
  return clampf((my + 0.25F) / 0.80F, 0.0F, 1.0F) * heapedCapacityM3();
}

// Whatever solid lies inside the bucket's side profile, across its width,
// goes into the bucket while the teeth or the mouth lead, up to a heaped
// load. Past that, the same band is overflow: it is taken out of the shell
// and shed beside the lip (placeSpill), not left wrapped around the bucket.
// In each column the band between the profile's bottom and top is cut
// (Terrain carveBand), so material above the bucket stays as a roof.
void Excavator::cut() {
  cutThisFrameG = 0;
  spilledThisFrameG = 0;
  if (!tipPrevValid) return;
  float dr = tipRm - tipPrevRm, dy = tipYm - tipPrevYm;
  float a3 = q1 + q2 + q3;
  float er = cosf(a3), ey = sinf(a3);
  float mr = sinf(a3), my = -cosf(a3);
  if (dr * (er + mr) + dy * (ey + my) <= 0.0005F) return;
  // Room left in the heap. At zero the bucket still sweeps: the snow it
  // cannot hold is overflow and is shed after the loop, not left inside
  // the shell.
  float roomM3 = heapedCapacityM3() - loadM3;
  if (roomM3 < 0.0F) roomM3 = 0.0F;
  float r1, y1, r2, y2, rt, yt;
  jointsRY(q1, q2, q3, &r1, &y1, &r2, &y2, &rt, &yt);
  float c = er, s = ey;
  float pr[kProfileN], py[kProfileN];
  float rmin = 1e9F, rmax = -1e9F;
  for (int i = 0; i < kProfileN; i++) {
    pr[i] = r2 + kProfile[i][0] * c - kProfile[i][1] * s;
    py[i] = y2 + kProfile[i][0] * s + kProfile[i][1] * c;
    if (pr[i] < rmin) rmin = pr[i];
    if (pr[i] > rmax) rmax = pr[i];
  }
  const float step = 0.08F;
  int nr = static_cast<int>((rmax - rmin) / step) + 1;
  int nx = static_cast<int>(2.0F * kBucketHalfWM / step) + 1;
  int cutSoilG = 0;
  float cutM3 = 0.0F, cutSoilM3 = 0.0F;
  int ovG[2] = {0, 0};
  float ovV[2] = {0.0F, 0.0F};
  // Time-slice: once the bucket is full, the overflow sweep only visits every
  // other radial slice; the parity alternates each frame, so every slice is
  // swept within two frames.
  static int ovParity = 0;
  const bool slicing = roomM3 <= 0.0F || loadM3 >= heapedCapacityM3() - 0.02F;
  if (slicing) ovParity ^= 1;
  for (int a = 0; a <= nr; a++) {
    float rs = rmin + (rmax - rmin) * (static_cast<float>(a) + 0.5F) / static_cast<float>(nr + 1);
    // Vertical extent of the profile at rs.
    float lo = 1e9F, hi = -1e9F;
    for (int i = 0; i < kProfileN; i++) {
      int j = (i + 1) % kProfileN;
      float r0 = pr[i], r1e = pr[j];
      if ((rs < r0) == (rs < r1e)) continue;
      float t = (rs - r0) / (r1e - r0);
      float yy = py[i] + (py[j] - py[i]) * t;
      if (yy < lo) lo = yy;
      if (yy > hi) hi = yy;
    }
    if (hi <= lo) continue;
    for (int b = 0; b < nx; b++) {
      float lat = -kBucketHalfWM + 2.0F * kBucketHalfWM * (static_cast<float>(b) + 0.5F) / nx;
      Vec4 pl = planePoint(rs, lo, lat);
      Vec4 ph = planePoint(rs, hi, lat);
      int ix = Terrain::cellOf(0.5F * (pl.x + ph.x));
      int iz = Terrain::cellOf(0.5F * (pl.z + ph.z));
      for (int m = 0; m < 2; m++) {
        unsigned char mat = m == 0 ? Terrain::MatSnow : Terrain::MatSoil;
        if (roomM3 > 0.0F) {
          float vol = 0.0F;
          int maxG = static_cast<int>(roomM3 * 1000.0F * (m == 0 ? 450.0F : 1800.0F)) + 1;
          int g = Terrain::carveBand(ix, iz, pl.y, ph.y, mat, maxG, &vol);
          if (g > 0) {
            cutThisFrameG += g;
            cutM3 += vol;
            roomM3 -= vol;
            if (roomM3 < 0.0F) roomM3 = 0.0F;
            if (m == 1) {
              cutSoilG += g;
              cutSoilM3 += vol;
            }
          }
        }
        // Full. The rest of this band is overflow: take it out of the shell
        // and shed it after the sweep. Leaving it here is the bucket buried
        // in the snow it should have spilled over the lip.
        if (roomM3 <= 0.0F && (!slicing || (a & 1) == ovParity)) {
          float vol = 0.0F;
          int g = Terrain::carveBand(ix, iz, pl.y, ph.y, mat, 1 << 28, &vol);
          if (g > 0) {
            ovG[m] += g;
            ovV[m] += vol;
          }
        }
      }
    }
  }
  if (cutThisFrameG > 0) {
    loadG += cutThisFrameG;
    loadM3 += cutM3;
    loadSoilG += cutSoilG;
    loadSoilM3 += cutSoilM3;
    cutTotalG += cutThisFrameG;
    cutSoilTotalG += cutSoilG;
  }
  for (int m = 0; m < 2; m++) {
    if (ovG[m] <= 0) continue;
    unsigned char mat = m == 0 ? Terrain::MatSnow : Terrain::MatSoil;
    unsigned short dens = ovV[m] > 1e-8F
                              ? static_cast<unsigned short>(static_cast<float>(ovG[m]) / (ovV[m] * 1000.0F) + 0.5F)
                              : static_cast<unsigned short>(m == 0 ? kSnowDens : kSoilDens);
    if (dens < 1) dens = 1;
    int put = placeSpill(mat, ovG[m], dens);
    spilledThisFrameG += put;
    spilledTotalG += put;
    int rest = ovG[m] - put;
    if (rest > 0) {
      // Every cell beside and in front is already 0.30 m above its lowest
      // neighbour. Keep the rest in the bucket: putting it back on a shell
      // cell buries the bucket, and dropping it loses the mass.
      float restV = static_cast<float>(rest) / (static_cast<float>(dens) * 1000.0F);
      loadG += rest;
      loadM3 += restV;
      if (m == 1) {
        loadSoilG += rest;
        loadSoilM3 += restV;
      }
    }
  }
}

// digdepth: deepest any shell point (teeth and the underside, three across
// the width) lies inside material in mask, metres, for joints (a1, a2, a3).
float Excavator::bucketDepthM(float a1, float a2, float a3, unsigned mask, bool pack) {
  float r1, y1, r2, y2, rt, yt;
  jointsRY(a1, a2, a3, &r1, &y1, &r2, &y2, &rt, &yt);
  float ch = a1 + a2 + a3;
  float c = cosf(ch), s = sinf(ch);
  float worst = 0.0F;
  for (int i = 1; i <= 4; i++) {
    float pr = r2 + kProfile[i][0] * c - kProfile[i][1] * s;
    float pyy = y2 + kProfile[i][0] * s + kProfile[i][1] * c;
    for (int k = -1; k <= 1; k++) {
      Vec4 p = planePoint(pr, pyy, 0.85F * kBucketHalfWM * static_cast<float>(k));
      float d = Dig::depthIn(p.x, p.y, p.z, mask, pack);
      if (d > worst) worst = d;
    }
  }
  return worst / kU;
}

// digdepth: the bucket only goes into ground it takes. After cut() has
// taken what the profile swept (up to the room left), whatever ground is
// still inside the shell is solid: a joint motion that left the shell
// deeper in it than last frame is undone (that cylinder dead-heads, as
// against a rock) and the other joints keep moving. So a full bucket, one
// pushed shell first, or one driven into rock stops at the ground instead
// of sinking through it; loose snow packs under a pressing shell first.
void Excavator::clampBucket(float q1o, float q2o, float q3o) {
  bucketBlocked = false;
  if (!Dig::kEnabled) return;
  const float kTolM = Dig::kTolM;
  float pen = bucketDepthM(q1, q2, q3, Dig::kMaskAll, true);
  float allowed = penAllPrevM > kTolM ? penAllPrevM : kTolM;
  if (!tipPrevValid || pen <= allowed || (q1 == q1o && q2 == q2o && q3 == q3o)) {
    penAllPrevM = pen;
    return;
  }
  // Keep as many joints moving as can move without going deeper: drop one,
  // then two, then hold all three.
  const float qn[3] = {q1, q2, q3}, qo[3] = {q1o, q2o, q3o};
  static const unsigned char kKeep[6] = {6, 5, 3, 4, 2, 1};  // bit j: joint j keeps its motion
  unsigned keep = 0;
  float best = -1.0F;
  for (int t = 0; t < 6; t++) {
    unsigned m = kKeep[t];
    bool moved = false;  // skip combos that only keep joints that did not move
    for (int j = 0; j < 3; j++) if (((m >> j) & 1u) && qn[j] != qo[j]) moved = true;
    if (!moved) continue;
    float a = (m & 1u) ? qn[0] : qo[0], b = (m & 2u) ? qn[1] : qo[1], cc = (m & 4u) ? qn[2] : qo[2];
    float d = bucketDepthM(a, b, cc, Dig::kMaskAll, false);
    if (d <= allowed) {
      keep = m;
      best = d;
      break;
    }
  }
  q1 = (keep & 1u) ? qn[0] : qo[0];
  q2 = (keep & 2u) ? qn[1] : qo[1];
  q3 = (keep & 4u) ? qn[2] : qo[2];
  for (int j = 0; j < 3; j++) {
    if (!((keep >> j) & 1u) && qn[j] != qo[j]) {
      qRate[j] = 0.0F;
      stalled[j] = true;
    }
  }
  buildPose();
  penAllPrevM = best >= 0.0F ? best : bucketDepthM(q1, q2, q3, Dig::kMaskAll, false);
  bucketBlocked = true;
  blockedFrames++;
}

// Mouth turned down past level: the load pours out of it onto the ground
// below, snow and dirt in proportion, each at its own mean density.
// A mouth that still faces up only sheds what it cannot hold, and that
// overflow goes beside the lip (spillOver), not onto the shell.
void Excavator::dump(float dt) {
  dumpedThisFrameG = 0;
  // cut() may already have shed ground the full bucket pushed over the lip.
  const int groundSpill = spilledThisFrameG;
  spilledThisFrameG = 0;
  if (cutThisFrameG > 0 || groundSpill > 0) cutHoldT = 0.30F;
  else if (cutHoldT > 0.0F) cutHoldT -= dt;
  float a3 = q1 + q2 + q3;
  float my = -cosf(a3);
  if (loadG > 0 && my > -0.15F) {
    // M15: tipped past what it holds (heaped curled in, about a third of
    // that with the mouth vertical), the top of the load spills off the lip.
    // Not while cutting: the face packs the load in.
    if (!(cutHoldT > 0.0F || loadM3 <= 0.0F)) {
      float excess = loadM3 - holdCapacityM3();
      if (excess > 0.002F) {
        float k = 4.0F * dt;
        if (k > 1.0F) k = 1.0F;
        int want = static_cast<int>(static_cast<float>(loadG) * (excess / loadM3) * k) + 300;
        if (want > loadG) want = loadG;
        int out = spillOver(want);
        spilledThisFrameG += out;
        spilledTotalG += out;
      }
    }
  } else if (loadG > 0) {
    float rate = (-0.15F - my) * 2.5F;
    int want = static_cast<int>(static_cast<float>(loadG) * rate * dt) + 1500;
    if (want > loadG) want = loadG;
    pour(want, 0.55F, 0.05F);
  }
  spilledThisFrameG += groundSpill;
}

// Pours want grams of the load (snow and dirt in proportion, each at its
// own mean density) across the bucket's width below the bucket point
// (u, v); returns what went out (books exact: deposit's return).
int Excavator::pour(int want, float u, float v) {
  const int across = static_cast<int>(2.0F * kBucketHalfWM / Terrain::kCellM);
  int snowG = loadG - loadSoilG;
  float snowM3 = loadM3 - loadSoilM3;
  int wantSoil = loadSoilG > 0 ? static_cast<int>(static_cast<long long>(want) * loadSoilG / loadG) : 0;
  if (wantSoil > loadSoilG) wantSoil = loadSoilG;
  int wantSnow = want - wantSoil;
  if (wantSnow > snowG) wantSnow = snowG;
  float snowDens = snowM3 > 1e-6F && snowG > 0 ? static_cast<float>(snowG) / (snowM3 * 1000.0F) : kSnowDens;
  float soilDens = loadSoilM3 > 1e-6F && loadSoilG > 0
                       ? static_cast<float>(loadSoilG) / (loadSoilM3 * 1000.0F) : kSoilDens;
  int outSnow = 0, outSoil = 0;
  for (int m = 0; m < 2; m++) {
    int w = m == 0 ? wantSnow : wantSoil;
    if (w <= 0) continue;
    unsigned char mat = m == 0 ? Terrain::MatSnow : Terrain::MatSoil;
    unsigned short dens = static_cast<unsigned short>((m == 0 ? snowDens : soilDens) + 0.5F);
    int each = w / across;
    int rest = w - each * across;
    for (int a = 0; a < across; a++) {
      float lat = -kBucketHalfWM + 2.0F * kBucketHalfWM * (static_cast<float>(a) + 0.5F) / across;
      Vec4 p = bucketPoint(u, v, lat);
      int g = each + (a == 0 ? rest : 0);
      int put = Terrain::deposit(Terrain::cellOf(p.x), Terrain::cellOf(p.z), mat, g, dens);
      if (m == 0) outSnow += put; else outSoil += put;
    }
  }
  dumpedThisFrameG = outSnow + outSoil;
  loadG -= dumpedThisFrameG;
  loadSoilG -= outSoil;
  loadM3 -= static_cast<float>(outSnow) / (snowDens * 1000.0F) +
            static_cast<float>(outSoil) / (soilDens * 1000.0F);
  loadSoilM3 -= static_cast<float>(outSoil) / (soilDens * 1000.0F);
  if (loadG <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
  if (loadSoilG <= 0 || loadSoilM3 < 0.0F) loadSoilM3 = 0.0F;
  dumpedTotalG += dumpedThisFrameG;
  return dumpedThisFrameG;
}

// Grams of one material that will not stay in the bucket. depositPile keeps
// each cell within 0.30 m of its lowest neighbour; cells the shell occupies
// are skipped, so the pile cannot climb back up through the bucket. Unplaced
// grams stay with the caller (still in the bucket, or accounted there).
namespace {
int spillFrame = 0;
constexpr int kSpillDepositsPerFrame = 24;
}  // namespace

int Excavator::placeSpill(unsigned char mat, int massG, unsigned short dens) {
  if (massG <= 0 || dens == 0) return 0;
  // Shell cells marked in a small grid around the tip. The old version
  // sampled the shell 17 x 9 x 9 and searched lists linearly (ms per call).
  constexpr int kG = 40;  // cells, +-2 m around the tip
  static unsigned char shellM[kG * kG], triedM[kG * kG];
  static unsigned char stamp = 0;
  stamp++;
  if (stamp == 0) {
    for (int i = 0; i < kG * kG; i++) shellM[i] = triedM[i] = 0;
    stamp = 1;
  }
  const int cx = Terrain::cellOf(tipW.x), cz = Terrain::cellOf(tipW.z);
  auto idx = [&](int ix, int iz) {
    int gx = ix - cx + kG / 2, gz = iz - cz + kG / 2;
    if (gx < 0 || gz < 0 || gx >= kG || gz >= kG) return -1;
    return gz * kG + gx;
  };
  auto inside = [](float u, float v) {
    bool in = false;
    for (int e = 0; e < kProfileN; e++) {
      int f = (e + 1) % kProfileN;
      float x0 = kProfile[e][0], y0 = kProfile[e][1];
      float x1 = kProfile[f][0], y1 = kProfile[f][1];
      if ((y0 > v) == (y1 > v)) continue;
      float x = x0 + (v - y0) / (y1 - y0) * (x1 - x0);
      if (u < x) in = !in;
    }
    return in;
  };
  for (int iu = 0; iu <= 10; iu++) {
    float u = -0.02F + 1.08F * static_cast<float>(iu) / 10.0F;
    for (int iv = 0; iv <= 5; iv++) {
      float v = -0.02F + 0.56F * static_cast<float>(iv) / 5.0F;
      if (!inside(u, v) && !(iv == 0 && u >= 0.0F && u <= 1.0F)) continue;
      for (int k = -4; k <= 4; k++) {
        Vec4 p = bucketPoint(u, v, kBucketHalfWM * 0.25F * static_cast<float>(k));
        int id = idx(Terrain::cellOf(p.x), Terrain::cellOf(p.z));
        if (id >= 0) shellM[id] = stamp;
      }
    }
  }
  int left = massG;
  static int budgetFrame = -1, budget = 0;
  if (budgetFrame != spillFrame) {
    budgetFrame = spillFrame;
    budget = kSpillDepositsPerFrame;
  }
  auto consider = [&](float u, float v, float lat) {
    if (left <= 0 || budget <= 0) return;
    Vec4 p = bucketPoint(u, v, lat);
    int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
    int id = idx(ix, iz);
    if (id >= 0) {
      if (shellM[id] == stamp || triedM[id] == stamp) return;
      triedM[id] = stamp;
    }
    budget--;
    int put = Terrain::depositPile(ix, iz, mat, left, dens);
    if (put > 0) left -= put;
  };
  // Cheeks first (the lip sheds sideways), then a strip in front of the teeth.
  const float hw = kBucketHalfWM;
  for (int ring = 0; ring < 8 && left > 0; ring++) {
    float out = 0.16F + 0.18F * static_cast<float>(ring);
    float ahead = 0.22F + 0.18F * static_cast<float>(ring);
    for (int s = 0; s < 6 && left > 0; s++) {
      float u = 0.30F + 0.28F * static_cast<float>(s);
      consider(u, 0.0F, hw + out);
      consider(u, 0.0F, -(hw + out));
    }
    for (int s = -4; s <= 4 && left > 0; s++) {
      consider(1.02F + ahead, -0.06F, 0.20F * static_cast<float>(s));
    }
  }
  return massG - left;
}

// The part of the load the mouth can no longer hold. Same books as pour
// (only grams that landed leave the bucket) but the landing is placeSpill.
int Excavator::spillOver(int want) {
  if (want <= 0 || loadG <= 0) return 0;
  int snowG = loadG - loadSoilG;
  float snowM3 = loadM3 - loadSoilM3;
  int wantSoil = loadSoilG > 0 ? static_cast<int>(static_cast<long long>(want) * loadSoilG / loadG) : 0;
  if (wantSoil > loadSoilG) wantSoil = loadSoilG;
  int wantSnow = want - wantSoil;
  if (wantSnow > snowG) wantSnow = snowG;
  float snowDens = snowM3 > 1e-6F && snowG > 0 ? static_cast<float>(snowG) / (snowM3 * 1000.0F) : kSnowDens;
  float soilDens = loadSoilM3 > 1e-6F && loadSoilG > 0
                       ? static_cast<float>(loadSoilG) / (loadSoilM3 * 1000.0F) : kSoilDens;
  unsigned short sd = static_cast<unsigned short>(snowDens + 0.5F);
  unsigned short od = static_cast<unsigned short>(soilDens + 0.5F);
  if (sd < 1) sd = 1;
  if (od < 1) od = 1;
  int outSnow = placeSpill(Terrain::MatSnow, wantSnow, sd);
  int outSoil = placeSpill(Terrain::MatSoil, wantSoil, od);
  dumpedThisFrameG = outSnow + outSoil;
  loadG -= dumpedThisFrameG;
  loadSoilG -= outSoil;
  loadM3 -= static_cast<float>(outSnow) / (snowDens * 1000.0F) +
            static_cast<float>(outSoil) / (soilDens * 1000.0F);
  loadSoilM3 -= static_cast<float>(outSoil) / (soilDens * 1000.0F);
  if (loadG <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
  if (loadSoilG <= 0 || loadSoilM3 < 0.0F) loadSoilM3 = 0.0F;
  dumpedTotalG += dumpedThisFrameG;
  return dumpedThisFrameG;
}

void Excavator::update(float dt, const ExcavatorInput& in) {
  spillFrame++;
  unsigned int t0 = cyc();
  const float q1o = q1, q2o = q2, q3o = q3;
  hydraulics(dt, in);
  costCyc[0] = cyc() - t0;

  t0 = cyc();
  bool moving = fabsf(trackV[0]) > 0.005F || fabsf(trackV[1]) > 0.005F;
  Terrain::setSimCenter(x, z);
  if (moving || packSinkMilli != 0 || !tipPrevValid) packUnderTracks();
  buildPose();
  seatOnGround(dt);
  buildPose();
  costCyc[1] = cyc() - t0;

  Terrain::setSimCenter(tipW.x, tipW.z);
  Terrain::prefetch(tipW.x, tipW.z, 2.5F);
  Terrain::prefetch(x, z, 4.5F);
  if (relaxFrames > 0) Terrain::prefetch(Terrain::cellCentre(relaxX), Terrain::cellCentre(relaxZ), 3.2F);
  t0 = cyc();
  cut();
  clampBucket(q1o, q2o, q3o);
  dump(dt);
  costCyc[2] = cyc() - t0;
  tipPrevRm = tipRm;
  tipPrevYm = tipYm;
  tipPrevW = tipW;
  tipPrevValid = true;

  // Cut walls of snow and the dump pile slump to repose (disturbed
  // material only; undisturbed trench walls stand), and roofs left without
  // support cave in (checked every 8th cutting frame around the bucket).
  bool active = cutThisFrameG > 0 || dumpedThisFrameG > 0 || spilledThisFrameG > 0;
  if (active) {
    relaxFrames = 900;
    Vec4 c = cutThisFrameG > 0 ? tipW : bucketPoint(0.55F, 0.05F, 0.0F);
    relaxX = Terrain::cellOf(c.x);
    relaxZ = Terrain::cellOf(c.z);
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
  relaxFrames--;
  t0 = cyc();
  // The settling box is swept a band of rows per frame (the band sized to
  // ~1.2 ms from the last frame's cost), so a long trench wall plus a big
  // spoil pile slumping together never costs a whole frame. One full sweep
  // of the box is one relax pass; the next pass covers only where material
  // still moved, plus a margin, and a pass that moves nothing ends it.
  const int r = 20;
  int x0 = relaxX - r, z0 = relaxZ - r, x1 = relaxX + r, z1 = relaxZ + r;
  if (!active && relaxBoxValid) {
    if (relaxBox[0] - 2 > x0) x0 = relaxBox[0] - 2;
    if (relaxBox[1] - 2 > z0) z0 = relaxBox[1] - 2;
    if (relaxBox[2] + 2 < x1) x1 = relaxBox[2] + 2;
    if (relaxBox[3] + 2 < z1) z1 = relaxBox[3] + 2;
  }
  if (relaxRow < z0 || relaxRow > z1) relaxRow = z0;
  int bz1 = relaxRow + relaxBand - 1;
  if (bz1 > z1) bz1 = z1;
  int box[4];
  int moved = Terrain::relax(x0, relaxRow, x1, bz1, 1, box);
  if (moved > 0) {
    if (!relaxAccValid) {
      for (int i = 0; i < 4; i++) relaxAcc[i] = box[i];
      relaxAccValid = true;
    } else {
      if (box[0] < relaxAcc[0]) relaxAcc[0] = box[0];
      if (box[1] < relaxAcc[1]) relaxAcc[1] = box[1];
      if (box[2] > relaxAcc[2]) relaxAcc[2] = box[2];
      if (box[3] > relaxAcc[3]) relaxAcc[3] = box[3];
    }
  }
  relaxRow = bz1 + 1;
  if (relaxRow > z1) {
    // A full pass over the box.
    for (int i = 0; i < 4; i++) relaxBox[i] = relaxAcc[i];
    relaxBoxValid = relaxAccValid;
    if (!active && !relaxAccValid) relaxFrames = 0;
    relaxAccValid = false;
  }
  costCyc[3] = cyc() - t0;
  // Band for the next frame: aim at 1.2 ms (353 894 EE cycles).
  unsigned int c = costCyc[3] > 1000u ? costCyc[3] : 1000u;
  int band = static_cast<int>(static_cast<float>(relaxBand) * 353894.0F / static_cast<float>(c));
  if (band > relaxBand * 2) band = relaxBand * 2;
  relaxBand = band < 4 ? 4 : (band > 2 * r + 1 ? 2 * r + 1 : band);
  relaxHeavy = costCyc[3] > 294912u;
}

}  // namespace Racer
