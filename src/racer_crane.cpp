#include "racer_crane.hpp"

#include "racer_rigs.hpp"

#include <math.h>

#include "racer_slope.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {

constexpr float kU = Terrain::kUnitsPerMetre;
constexpr float kG = 9.81F;
constexpr float kFwdMax = 8.0F, kRevMax = 4.0F;
constexpr float kAcc = 2.0F, kDec = 3.5F;
constexpr float kSlewRate = 0.30F, kBoomRate = 0.22F, kExtRate = 0.15F, kJibRate = 0.30F, kWinchRate = 0.80F;
constexpr float kBeamRate = 0.5F, kJackRate = 0.4F;
constexpr float kStandbyPa = 20.0e5F, kReliefPa = 250.0e5F;

inline unsigned int cyc() {
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}
Vec4 v3(float x, float y, float z) { return Vec4(x, y, z); }
Vec4 cross3(const Vec4& a, const Vec4& b) {
  return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
float dot3(const Vec4& a, const Vec4& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
Vec4 norm3(const Vec4& a) {
  float l = sqrtf(dot3(a, a));
  if (l < 1e-6F) return v3(0.0F, 0.0F, 1.0F);
  return v3(a.x / l, a.y / l, a.z / l);
}
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float approach(float v, float t, float d) {
  if (v < t) return v + d < t ? v + d : t;
  return v - d > t ? v - d : t;
}

}  // namespace

void CraneTruck::place(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  v = 0.0F;
  slideV = slideLat = 0.0F;
  steerA = 0.0F;
  yawRate = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

void CraneTruck::warp(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  v = 0.0F;
  slideV = slideLat = 0.0F;
  yawRate = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

Vec4 CraneTruck::trackPoint(float f, float u, float r) const {
  return Vec4(origin.x + (tF.x * f + tU.x * u + tR.x * r) * kU, origin.y + (tF.y * f + tU.y * u + tR.y * r) * kU,
              origin.z + (tF.z * f + tU.z * u + tR.z * r) * kU);
}

float CraneTruck::reachM() const {
  float L = kBoomBaseM + ext * kBoomExtM;
  return L * cosf(elev) + kJibM * cosf(elev - jibA);
}

float CraneTruck::tipHeightM() const {
  float L = kBoomBaseM + ext * kBoomExtM;
  return kSlewU + L * sinf(elev) + kJibM * sinf(elev - jibA);
}

Vec4 CraneTruck::boomTip() const {
  float R = reachM();
  return trackPoint(kSlewF + R * cosf(slew), tipHeightM(), R * sinf(slew));
}

Vec4 CraneTruck::hookPoint() const {
  Vec4 t = boomTip();
  float h2 = rope * rope - swingX * swingX - swingZ * swingZ;
  float drop = sqrtf(h2 > 0.04F ? h2 : 0.04F);
  return Vec4(t.x + swingX * kU, t.y - drop * kU, t.z + swingZ * kU);
}

float CraneTruck::bodyClearance(float slewA, float elevA, float extA, float jibAng) const {
  using namespace Rig::Crane;
  const float cs = cosf(slewA), sn = sinf(slewA);
  auto sd = [&](float along, float up, float rad) {
    // Truck frame of a point 'along' the slewed azimuth and 'up' above the
    // slew axis's foot.
    float f = kSlewF + along * cs, r = along * sn, u = kSlewU + up;
    float d = Clear::box3(f, u, r, kCabF0, kCabF1, kCabU0, kCabU1, -kCabHalfW, kCabHalfW);
    float e = Clear::box3(f, u, r, kDeckF0, kDeckF1, -9.0F, kDeckU1, -kDeckHalfW, kDeckHalfW);
    return (d < e ? d : e) - rad;
  };
  const float L = kBoomBaseM + extA * kBoomExtM;
  const float ce = cosf(elevA), se = sinf(elevA);
  float c = 9.0F;
  // Boom from clear of the slew house to the tip (base section, then fly).
  for (float a = 1.2F; a < L + 0.01F; a += 0.6F) {
    float d = sd(a * ce, a * se, a < kBoomBaseM ? kBoomRadM : kFlyRadM);
    if (d < c) c = d;
  }
  float d = sd(L * ce, L * se, kFlyRadM);
  if (d < c) c = d;
  // Jib.
  const float je = elevA - jibAng;
  const float cj = cosf(je), sj = sinf(je);
  for (int k = 1; k <= 3; k++) {
    float b = kJibM * static_cast<float>(k) / 3.0F;
    d = sd(L * ce + b * cj, L * se + b * sj, kJibRadM);
    if (d < c) c = d;
  }
  return c;
}

float CraneTruck::marginFor(float slewA, float elevA, float extA, float jibAng, float loadKg) const {
  float L = kBoomBaseM + extA * kBoomExtM;
  float R = L * cosf(elevA) + kJibM * cosf(elevA - jibAng);
  float cs = cosf(slewA), sn = sinf(slewA);
  float mBoom = (L + kJibM) * kBoomKgPerM;
  float mHook = loadKg + kHookKg;
  float mT = kMassKg, mC = kCraneKg;
  float M = mT + mC + mBoom + mHook;
  float cgF = (mT * 0.2F + mC * kSlewF + mBoom * (kSlewF + 0.5F * R * cs) + mHook * (kSlewF + R * cs)) / M;
  float cgR = (mBoom * 0.5F * R * sn + mHook * R * sn) / M;
  float f0, f1, w;
  if (jack >= 0.995F) {
    f0 = kOutF0;
    f1 = kOutF1;
    w = 1.05F + 1.40F * beam;
  } else {
    f0 = kRearF;
    f1 = kFrontF;
    w = 0.5F * kTrackM;
  }
  float m = cgF - f0;
  float t = f1 - cgF;
  if (t < m) m = t;
  t = w - fabsf(cgR);
  if (t < m) m = t;
  return m;
}

void CraneTruck::buildPose() {
  Vec4 ff(sinf(yaw), 0.0F, cosf(yaw));
  Vec4 rf(cosf(yaw), 0.0F, -sinf(yaw));
  float cp = cosf(pitch), sp = sinf(pitch);
  float cr = cosf(roll), sr = sinf(roll);
  Vec4 f = v3(ff.x * cp, sp, ff.z * cp);
  Vec4 r0 = v3(rf.x * cr, -sr, rf.z * cr);
  Vec4 u = norm3(cross3(f, r0));
  if (u.y < 0.0F) u = Vec4(-u.x, -u.y, -u.z);
  tF = norm3(f);
  tR = norm3(cross3(u, tF));
  if (dot3(tR, rf) < 0.0F) tR = Vec4(-tR.x, -tR.y, -tR.z);
  tU = u;
  origin = v3(x, baseY, z);
}

// Four wheels fix the pose. The old pitch formula halved the slope twice,
// so the frame could not follow a grade and the uphill tires sank; and the
// low-pass floated the truck over a crest. Set outriggers level it and
// lift the wheels clear.
void CraneTruck::seatOnGround(float dt) {
  (void)dt;
  SlopeFrame s = slopeTracks(x, z, yaw, kFrontF * kU, 0.5F * kTrackM * kU);
  float level = 1.0F - jack;
  if (level < 0.0F) level = 0.0F;
  s.pitch *= level;
  s.roll *= level;
  s.y += jack * 0.14F * kU;
  baseY = s.y;
  pitch = s.pitch;
  roll = s.roll;
}

void CraneTruck::drive(float dt, const CraneInput& in) {
  steerA = approach(steerA, clampf(in.steer, -1.0F, 1.0F) * 0.55F, 1.0F * dt);
  float cmd = clampf(in.drive, -1.0F, 1.0F);
  if (beam > 0.01F || jack > 0.01F) cmd = 0.0F;  // outriggers out: no driving
  float vmax = cmd >= 0.0F ? kFwdMax : kRevMax;
  float want = cmd * vmax;
  SlopeFrame s = slopeTracks(x, z, yaw, kFrontF * kU, 0.5F * kTrackM * kU);
  float mass = kMassKg + kCraneKg;
  float muN = 0.58F * mass * kG * s.ny;
  float gradeN = mass * kG * sinf(s.pitch);
  float rollN = 0.045F * mass * kG * s.ny;
  float latN = mass * kG * sinf(s.roll);
  if (jack > 0.20F) {
    v = 0.0F;
    slideV = slideLat = 0.0F;
  } else {
    bool fwd = cmd > 0.02F, rev = cmd < -0.02F;
    float res = fwd ? rollN + gradeN : (rev ? rollN - gradeN : 0.0F);
    if (res < 0.0F) res = 0.0F;
    if ((fwd || rev) && res >= muN) want = 0.0F;
    else if ((fwd || rev) && muN > 1.0F) {
      float scale = (muN - res) / muN;
      if (scale < 0.15F) scale = 0.15F;
      want *= scale;
    }
    v = approach(v, want, (fabsf(want) < fabsf(v) ? kDec : kAcc) * dt);
    if ((fwd || rev) && res >= muN) v = 0.0F;
    slopeSlideTick(dt, mass, muN, gradeN, latN, kDec, slideV, slideLat);
  }
  float gv = v + slideV;
  yawRate = gv * tanf(steerA) / kWheelbaseM;
  Vec4 dirOld(sinf(yaw), 0.0F, cosf(yaw));
  float rx = x + dirOld.x * kRearF * kU, rz = z + dirOld.z * kRearF * kU;
  yaw += yawRate * dt;
  Vec4 dirNew(sinf(yaw), 0.0F, cosf(yaw));
  rx += dirNew.x * gv * kU * dt + cosf(yaw) * slideLat * kU * dt;
  rz += dirNew.z * gv * kU * dt - sinf(yaw) * slideLat * kU * dt;
  x = rx - dirNew.x * kRearF * kU;
  z = rz - dirNew.z * kRearF * kU;
  wheelPhase += v * dt;
  travelM += fabsf(v) * dt;
  driveP = kStandbyPa + (kReliefPa - kStandbyPa) * clampf(fabsf(cmd) * 0.4F, 0.0F, 1.0F);
}

void CraneTruck::crane(float dt, const CraneInput& in) {
  refused = false;
  float o = clampf(in.outrig, -1.0F, 1.0F);
  if (o > 0.0F) {
    if (beam < 1.0F) beam = clampf(beam + o * kBeamRate * dt, 0.0F, 1.0F);
    else jack = clampf(jack + o * kJackRate * dt, 0.0F, 1.0F);
  } else if (o < 0.0F && hookLoadKg <= 0.0F) {
    if (jack > 0.0F) jack = clampf(jack + o * kJackRate * dt, 0.0F, 1.0F);
    else beam = clampf(beam + o * kBeamRate * dt, 0.0F, 1.0F);
  }
  const bool set = outriggersSet();
  float cur = marginFor(slew, elev, ext, jibA, hookLoadKg);
  lastMargin = cur;
  if (cur < minMargin) minMargin = cur;
  if (!set) {
    // Stowing: only the rope and a stowed boom move without outriggers.
    return;
  }
  float ns = slew + clampf(in.slew, -1.0F, 1.0F) * kSlewRate * dt;
  float ne = clampf(elev + clampf(in.boom, -1.0F, 1.0F) * kBoomRate * dt, kElevMin, kElevMax);
  float nx = clampf(ext + clampf(in.extend, -1.0F, 1.0F) * kExtRate * dt, 0.0F, 1.0F);
  float nj = clampf(jibA - clampf(in.jib, -1.0F, 1.0F) * kJibRate * dt, kJibMin, kJibMax);
  bool any = false;
  // Each axis on its own against the limiter: a motion that makes a short margin worse is refused.
  float ts = slew, te = elev, tx = ext, tj = jibA;
  float m;
  if (ns != slew) {
    m = marginFor(ns, te, tx, tj, hookLoadKg);
    if (m >= kMinMarginM || m >= cur) ts = ns; else any = true;
  }
  if (ne != elev) {
    m = marginFor(ts, ne, tx, tj, hookLoadKg);
    if (m >= kMinMarginM || m >= marginFor(ts, te, tx, tj, hookLoadKg)) te = ne; else any = true;
  }
  if (nx != ext) {
    m = marginFor(ts, te, nx, tj, hookLoadKg);
    if (m >= kMinMarginM || m >= marginFor(ts, te, tx, tj, hookLoadKg)) tx = nx; else any = true;
  }
  if (nj != jibA) {
    m = marginFor(ts, te, tx, nj, hookLoadKg);
    if (m >= kMinMarginM || m >= marginFor(ts, te, tx, tj, hookLoadKg)) tj = nj; else any = true;
  }
  {
    // Selfclip: the boom and jib slow and stop short of the cab and deck.
    float qs[4] = {slew, elev, ext, jibA};
    const float qn[4] = {ts, te, tx, tj};
    bodyHeld = Clear::guardStep<4>(qs, qn, [this](const float* q) { return bodyClearance(q[0], q[1], q[2], q[3]); });
    ts = qs[0];
    te = qs[1];
    tx = qs[2];
    tj = qs[3];
  }
  slew = ts;
  elev = te;
  ext = tx;
  jibA = tj;
  if (any) {
    refused = true;
    refusals++;
  }
  rope = clampf(rope + clampf(in.winch, -1.0F, 1.0F) * kWinchRate * dt, kRopeMin, kRopeMax);
  float mom = (kBoomKgPerM * (kBoomBaseM + ext * kBoomExtM + kJibM) * 0.5F + hookLoadKg + kHookKg) * kG * reachM();
  boomP = clampf(mom / 3.0e4F * 1.0e5F + 30.0e5F, 0.0F, 320.0e5F);
  slewP = clampf(fabsf(in.slew) * (60.0F + 0.02F * hookLoadKg * reachM()) * 1.0e5F + 20.0e5F, 0.0F, 250.0e5F);
}

// The hook hangs on the rope below the jib tip: a damped pendulum driven by
// the tip's acceleration.
void CraneTruck::swing(float dt) {
  Vec4 tip = boomTip();
  Vec4 vel((tip.x - prevTip.x) / kU / dt, 0.0F, (tip.z - prevTip.z) / kU / dt);
  if (prevValid) {
    float ax = clampf((vel.x - tipVel.x) / dt, -6.0F, 6.0F), az = clampf((vel.z - tipVel.z) / dt, -6.0F, 6.0F);
    float l = rope > kRopeMin ? rope : kRopeMin;
    float w2 = kG / l;
    const float c = 0.60F;
    swingVX += (-w2 * swingX - ax - c * swingVX) * dt;
    swingVZ += (-w2 * swingZ - az - c * swingVZ) * dt;
    swingX += swingVX * dt;
    swingZ += swingVZ * dt;
    float s2 = swingX * swingX + swingZ * swingZ, lim = 0.6F * l;
    if (s2 > lim * lim) {
      float k = lim / sqrtf(s2);
      swingX *= k;
      swingZ *= k;
    }
  }
  tipVel = vel;
  prevTip = tip;
}

void CraneTruck::update(float dt, const CraneInput& in) {
  unsigned int t0 = cyc();
  drive(dt, in);
  costCyc[0] = cyc() - t0;
  t0 = cyc();
  Terrain::setSimCenter(x, z);
  buildPose();
  seatOnGround(dt);
  buildPose();
  costCyc[1] = cyc() - t0;
  t0 = cyc();
  crane(dt, in);
  costCyc[2] = cyc() - t0;
  t0 = cyc();
  swing(dt);
  costCyc[3] = cyc() - t0;
  prevValid = true;
}

}  // namespace Racer
