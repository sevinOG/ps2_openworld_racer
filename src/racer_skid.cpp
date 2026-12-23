#include "racer_skid.hpp"
#include "racer_dig.hpp"

#include "racer_rigs.hpp"

#include <math.h>

#include "racer_slope.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {

constexpr float kU = Terrain::kUnitsPerMetre;
constexpr float kG = 9.81F;
constexpr float kReliefPa = 240.0e5F;     // track drive relief
constexpr float kStandbyPa = 20.0e5F;
constexpr float kDrawbarMaxN = 30000.0F;  // tractive effort at the relief (~0.85 W)
constexpr float kDrawbarW = 50000.0F;     // engine power reaching the drawbar
constexpr float kFwdMax = 3.00F;          // m/s
constexpr float kRevMax = 3.00F;
constexpr float kAcc = 3.0F, kDec = 6.0F; // m/s^2
constexpr float kDrivePumpLmin = 100.0F;
constexpr float kAuxPumpLmin = 80.0F;     // lift, curl and aux share this
constexpr float kLiftRate = 0.55F;        // m/s of pivot height at full stroke
constexpr float kCurlRate = 1.10F;        // rad/s
constexpr float kAngleRate = 0.45F;       // rad/s
constexpr float kLiftLmin = 55.0F, kCurlLmin = 40.0F, kAuxLmin = 25.0F;  // demand at full stroke
constexpr float kLiftAreaM2 = 2.0F * 3.80e-3F;
constexpr float kCurlAreaM2 = 1.0F * 4.90e-3F;
constexpr float kAuxAreaM2 = 1.0F * 3.80e-3F;
constexpr float kImpReliefPa = 230.0e5F;
constexpr float kSoilKc = 45000.0F, kSoilPackedKc = 110000.0F, kRubbleKc = 30000.0F, kRockKc = 5.0e6F;
constexpr float kLoadMu[3] = {0.30F, 0.60F, 0.70F};
constexpr float kLeakPerM = 0.012F;

inline unsigned int cyc() {
#ifdef _EE
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
#else
  return 0;
#endif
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
int matSlot(unsigned char m) {
  return m == Terrain::MatSnow ? 0 : (m == Terrain::MatSoil ? 1 : (m == Terrain::MatRubble ? 2 : -1));
}
const unsigned char kSlotMat[3] = {Terrain::MatSnow, Terrain::MatSoil, Terrain::MatRubble};

}  // namespace

void SkidSteer::place(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  trackV[0] = trackV[1] = 0.0F;
  groundV = 0.0F;
  yawRate = 0.0F;
  armH = 0.0F;
  rideM = 0.0F;
  slideV = 0.0F;
  slideLat = 0.0F;
  curl = 0.0F;
  angle = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

void SkidSteer::warp(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  trackV[0] = trackV[1] = 0.0F;
  groundV = 0.0F;
  yawRate = 0.0F;
  slideV = 0.0F;
  slideLat = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

Vec4 SkidSteer::trackPoint(float f, float u, float r) const {
  return Vec4(origin.x + (tF.x * f + tU.x * u + tR.x * r) * kU, origin.y + (tF.y * f + tU.y * u + tR.y * r) * kU,
              origin.z + (tF.z * f + tU.z * u + tR.z * r) * kU);
}

float SkidSteer::edgeF() const {
  float pf = kPivotF0 + kPivotFRise * sinf(3.14159265F * clampf(armH / kArmMaxM, 0.0F, 1.0F));
  return attach == Bucket ? pf + kLipReachM * cosf(curl) : pf + kBladeReachM;
}

float SkidSteer::bucketClearance(float armM, float curlA) const {
  using namespace Rig::Skid;
  // Bucket side profile (pivot frame: u along the floor, w up), as drawn.
  static const float kU[5] = {0.85F, 0.12F, -0.05F, -0.05F, 0.30F};
  static const float kW[5] = {0.0F, -0.03F, 0.10F, 0.58F, 0.66F};
  float pf = kPivotF0 + kPivotFRise * sinf(3.14159265F * clampf(armM / kArmMaxM, 0.0F, 1.0F));
  float cs = cosf(curlA), sn = sinf(curlA);
  float c = 9.0F;
  for (int i = 0; i < 10; i++) {
    int a = i >> 1, b = (a + 1) % 5;
    float u = (i & 1) ? 0.5F * (kU[a] + kU[b]) : kU[a];
    float w = (i & 1) ? 0.5F * (kW[a] + kW[b]) : kW[a];
    float f = pf + u * cs - w * sn, h = armM + u * sn + w * cs;
    // Tracks (a stadium: rounded ends), body, cab; all span the bucket's width.
    float d = Clear::box2(f, h, -kTrackEndF, kTrackEndF, 0.0F, kTrackTopU);
    float e = Clear::disc2(f, h, kTrackEndF, kTrackEndM, kTrackEndM);
    if (e < d) d = e;
    e = Clear::box2(f, h, -1.0F, kBodyFrontF, kBodyLoU, kBodyTopU);
    if (e < d) d = e;
    e = Clear::box2(f, h, -1.0F, kCabFrontF, kBodyTopU, kCabTopU);
    if (e < d) d = e;
    if (d < c) c = d;
  }
  return c;
}

float SkidSteer::edgeUpM() const { return attach == Bucket ? armH + kLipReachM * sinf(curl) : armH; }

Vec4 SkidSteer::edgePoint(float lat) const {
  if (attach == Bucket) return trackPoint(edgeF(), edgeUpM(), lat);
  return trackPoint(edgeF() - lat * sinf(angle), edgeUpM(), lat * cosf(angle));
}

bool SkidSteer::setAttach(Attach a) {
  if (a == attach) return true;
  if (loadTotalG() > kSwapResidueG) return false;  // empty it first: nothing may vanish
  if (loadTotalG() > 0) {
    // A scrape left on the edge: set it down in front of the machine.
    const float f = edgeF();
    for (int m = 0; m < 3; m++) {
      if (loadG[m] <= 0) continue;
      int put = 0;
      depositStrip(m, loadG[m], f - 0.05F, f + 0.75F, -0.5F * kBucketWM + 0.1F, 0.5F * kBucketWM - 0.1F, &put);
      subLoad(m, put);
      dumpedG += put;
    }
    if (loadTotalG() > 0) return false;
  }
  attach = a;
  armH = 0.0F;
  curl = 0.0F;
  angle = 0.0F;
  loadM3Slot[0] = loadM3Slot[1] = loadM3Slot[2] = 0.0F;
  loadM3 = 0.0F;
  return true;
}

void SkidSteer::addLoad(int m, int g, float vol) {
  if (g <= 0) return;
  loadG[m] += g;
  loadM3Slot[m] += vol > 0.0F ? vol : static_cast<float>(g) / (loadDens[m] * 1000.0F);
  if (loadM3Slot[m] > 1e-6F) loadDens[m] = clampf(static_cast<float>(loadG[m]) / (loadM3Slot[m] * 1000.0F), 100.0F, 2600.0F);
  loadM3 = loadM3Slot[0] + loadM3Slot[1] + loadM3Slot[2];
}

void SkidSteer::subLoad(int m, int put) {
  if (put <= 0) return;
  if (put >= loadG[m]) {
    loadG[m] = 0;
    loadM3Slot[m] = 0.0F;
  } else {
    float frac = static_cast<float>(put) / static_cast<float>(loadG[m]);
    loadG[m] -= put;
    loadM3Slot[m] *= (1.0F - frac);
    if (loadM3Slot[m] < 0.0F) loadM3Slot[m] = 0.0F;
  }
  loadM3 = loadM3Slot[0] + loadM3Slot[1] + loadM3Slot[2];
}

void SkidSteer::buildPose() {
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

// hill-sweep: planted on the plane through the four track ends (slopeTracks,
// crest lift included), not low-passed, like the dozer on hill-sweep.
void SkidSteer::seatOnGround(float dt) {
  // machine-feel: fitted track plane, followed (see trackSeat).
  SlopeFrame sf = slopeTracksFit(x, z, yaw, 0.5F * kContactM * kU, 0.5F * kGaugeM * kU);
  trackSeat(seat, sf, dt, baseY, pitch, roll);
}

// Arms at or above travel height (not lowered to dig, armH >= 0): the
// bucket's bottom or the blade rides up the natural ground it meets, the
// way an operator eases it over a rise, so a climb is driven, not dug
// into. Only the undisturbed surface counts (the lower of the ground and
// the generator), so a pile above it is still bitten and scooped. What
// riding added is given back as the ground falls away; working the lift
// hands the arms back to the operator.
void SkidSteer::rideAttachment(float liftCmd) {
  if (fabsf(liftCmd) > 0.05F) {
    rideM = 0.0F;
    return;
  }
  if (armH < 0.25F) {
    rideM = 0.0F;
    return;
  }
  const float w = widthM();
  float worst = -1.0e9F;
  for (int k = -1; k <= 1; k++) {
    Vec4 e = edgePoint(0.42F * w * static_cast<float>(k));
    float g = Terrain::heightAt(e.x, e.z);
    float n = Terrain::generator(e.x, e.z);
    if (n < g) g = n;
    float pen = (g - e.y) / kU;
    if (pen > worst) worst = pen;
  }
  if (worst > 0.0F) {
    float up = worst;
    if (armH + up > kArmMaxM) up = kArmMaxM - armH;
    armH += up;
    rideM += up;
  } else if (rideM > 0.0F) {
    float back = -worst < rideM ? -worst : rideM;
    armH -= back;
    rideM -= back;
  }
}

void SkidSteer::packUnderTracks() {
  packSinkMilli = 0;
  float pPa = kMassKg * kG / (2.0F * kContactM * kShoeM);
  float rho = 150.0F + 400.0F * pPa / (pPa + 60000.0F);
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
        // machine-feel: one pass packs at most 6 cm (deep loose snow took
        // the tracks down a metre and the frame bucked on the rut's front wall).
        packSinkMilli += Terrain::packCapped(ix, iz, dens, 8, 0.06F);
      }
    }
  }
}

// The face just ahead of the edge: every span between the edge and the top
// of the attachment (and a little over it) resists by its material.
float SkidSteer::faceResistance() {
  const int kN = 12;
  const float w = widthM();
  const float seg = w / kN;
  const float hgt = attach == Bucket ? 0.45F : kBladeHM;
  float f = 0.0F;
  float gapSum = 0.0F;
  for (int k = 0; k < kN; k++) {
    float lat = -0.5F * w + seg * (static_cast<float>(k) + 0.5F);
    Vec4 e0 = edgePoint(lat);
    Vec4 e = Vec4(e0.x + tF.x * 0.12F * kU, e0.y, e0.z + tF.z * 0.12F * kU);
    float y0 = e.y, y1 = e.y + 1.2F * hgt * kU;
    Terrain::Column col;
    Terrain::columnAt(Terrain::cellOf(e.x), Terrain::cellOf(e.z), &col);
    if (k == kN / 2 || k == kN / 2 - 1) gapSum += (y0 - Terrain::columnTop(col)) / kU;
    for (int s = 0; s < col.n; s++) {
      const Terrain::Span& sp = col.s[s];
      float lo = sp.bot > y0 ? sp.bot : y0;
      float hi = sp.top < y1 ? sp.top : y1;
      if (hi <= lo) continue;
      float t = (hi - lo) / kU;
      float kc;
      if (sp.mat == Terrain::MatSnow) {
        float rr = static_cast<float>(sp.dens) / 150.0F;
        kc = 2000.0F * rr * rr;
      } else if (sp.mat == Terrain::MatSoil) {
        kc = (sp.flags & 2) ? kSoilPackedKc : ((sp.flags & 1) ? 0.5F * kSoilKc : kSoilKc);
      } else if (sp.mat == Terrain::MatRubble) {
        kc = kRubbleKc;
      } else {
        kc = kRockKc;
      }
      f += seg * t * kc;
    }
  }
  edgeGapM = 0.5F * gapSum;
  return f;
}

void SkidSteer::drive(float dt, const SkidInput& in) {
  // Arms, curl and aux share the pump: each runs at its share of the flow.
  float lift = clampf(in.lift, -1.0F, 1.0F), tilt = clampf(in.tilt, -1.0F, 1.0F);
  float aux = attach == Blade ? clampf(in.aux, -1.0F, 1.0F) : 0.0F;
  float demand = fabsf(lift) * kLiftLmin + fabsf(tilt) * kCurlLmin + fabsf(aux) * kAuxLmin;
  flowShare = demand > kAuxPumpLmin ? kAuxPumpLmin / demand : 1.0F;
  auxFlowLmin = demand < kAuxPumpLmin ? demand : kAuxPumpLmin;
  {
    float qs[2] = {armH, curl};
    const float qn[2] = {clampf(armH + lift * kLiftRate * flowShare * dt, kArmMinM, kArmMaxM),
                         attach == Bucket ? clampf(curl + tilt * kCurlRate * flowShare * dt, kCurlMin, kCurlMax) : curl};
    if (attach == Bucket) {
      // Selfclip: a racked-back bucket slows and stops short of the track
      // fronts, body and cab instead of passing into them.
      bodyHeld = Clear::guardStep<2>(qs, qn, [this](const float* q) { return bucketClearance(q[0], q[1]); });
    } else {
      bodyHeld = false;
      qs[0] = qn[0];
    }
    armH = qs[0];
    curl = qs[1];
  }
  angle = clampf(angle + aux * kAngleRate * flowShare * dt, -kAngleMax, kAngleMax);

  float cmd[2] = {clampf(in.trackL, -1.0F, 1.0F), clampf(in.trackR, -1.0F, 1.0F)};
  float cm = 0.5F * (cmd[0] + cmd[1]);
  scrub = 0.5F * fabsf(cmd[0] - cmd[1]);
  float totalKg = kMassKg + attachKg() + (attach == Bucket ? loadKg() : 0.0F);
  float W = totalKg * kG;
  fLoadN = 0.0F;
  if (attach == Blade) {
    for (int m = 0; m < 3; m++) fLoadN += static_cast<float>(loadG[m]) * 0.001F * kG * kLoadMu[m];
  }
  fCutN = faceResistance();
  // skid-dig: a full bucket takes nothing more, so a face ahead is a wall:
  // it stalls the tracks instead of riding up and shoving snow (same rule
  // as the loader, Dig::fullBucketResistN).
  if (attach == Bucket && Dig::kEnabled && kBucketCapM3 - loadM3 <= 0.002F) {
    fCutN = Dig::fullBucketResistN(fCutN, -edgeGapM);
  }
  float mu = 0.0F, rollK = 0.0F;
  for (int s = 0; s < 2; s++) {
    Vec4 p = trackPoint(0.0F, 0.0F, (s == 0 ? -0.5F : 0.5F) * kGaugeM);
    Terrain::Column col;
    Terrain::columnAt(Terrain::cellOf(p.x), Terrain::cellOf(p.z), &col);
    int ti = col.n > 0 ? col.n - 1 : 0;
    if (col.n > 1 && col.s[ti].mat == Terrain::MatSnow && col.s[ti].top - col.s[ti].bot < 0.10F * kU &&
        col.s[ti - 1].top >= col.s[ti].bot - 0.001F)
      ti--;
    const Terrain::Span& t = col.s[ti];
    if (t.mat == Terrain::MatSnow) {
      // Rubber tracks with their lugs shear the snow: about 30 degrees of
      // climb on loose snow, a little more where it is packed.
      mu += (t.flags & 2) ? 0.78F : 0.68F;
      rollK += 0.08F;
    } else if (t.mat == Terrain::MatSoil) {
      mu += (t.flags & 1) ? 0.80F : 0.85F;
      rollK += 0.05F;
    } else if (t.mat == Terrain::MatRubble) {
      mu += 0.70F;
      rollK += 0.07F;
    } else {
      mu += 0.60F;
      rollK += 0.04F;
    }
  }
  mu *= 0.5F;
  rollK *= 0.5F;
  // hill-sweep: normal force from the real slope (pitch and roll together).
  float ny = slopeNy(pitch, roll);
  // Skid steering scrubs the tracks sideways: less grip, more rolling drag.
  fTracN = mu * W * ny * (1.0F - 0.30F * scrub);
  fRollN = rollK * W * ny * (1.0F + 1.5F * scrub);
  fGradeN = W * sinf(pitch);
  float fwd = cm > 0.02F ? 1.0F : (cm < -0.02F ? -1.0F : 0.0F);
  bool turning = scrub > 0.05F;
  if (fwd > 0.0F) {
    fResN = fLoadN + fCutN + fRollN + fGradeN;
  } else if (fwd < 0.0F) {
    fResN = fRollN - fGradeN;
  } else {
    fResN = turning ? fRollN : 0.0F;
  }
  if (fResN < 0.0F) fResN = 0.0F;
  float avail = kDrawbarMaxN < fTracN ? kDrawbarMaxN : fTracN;
  stalled = false;
  slipping = false;
  float scale = 1.0F;
  bool pushing = fwd != 0.0F || turning;
  if (pushing && fResN >= avail) {
    scale = 0.0F;
    if (kDrawbarMaxN <= fTracN) stalled = true; else slipping = true;
  } else if (pushing && fResN > 1.0F) {
    float vmax = fwd >= 0.0F ? kFwdMax : kRevMax;
    float vp = kDrawbarW / fResN;
    float want = (fabsf(cm) > 0.02F ? fabsf(cm) : scrub) * vmax;
    if (vp < want) scale = vp / want;
  }
  for (int s = 0; s < 2; s++) {
    float vmax = cmd[s] >= 0.0F ? kFwdMax : kRevMax;
    float want = cmd[s] * vmax * (slipping ? 0.6F : scale);
    trackV[s] = approach(trackV[s], want, (fabsf(want) < fabsf(trackV[s]) ? kDec : kAcc) * dt);
    trackPhase[s] += trackV[s] * dt;
  }
  float gv[2] = {trackV[0], trackV[1]};
  if (slipping) gv[0] = gv[1] = 0.0F;
  // hill-sweep: steeper than the tracks can hold, the unbalanced weight
  // slides down the fall line, along the heading and off to the side.
  slopeSlideTick(dt, totalKg, fTracN, fGradeN, W * sinf(roll), kDec, slideV, slideLat);
  groundV = 0.5F * (gv[0] + gv[1]) + slideV;
  yawRate = (gv[0] - gv[1]) / kGaugeM * 0.80F;  // 20 % lost to the sideways scrub
  yaw += yawRate * dt;
  slopeMove(yaw, groundV, slideLat, dt, x, z);
  travelM += fabsf(groundV) * dt;

  float use = pushing ? (slipping ? fTracN : fResN) : 0.0F;
  driveP = kStandbyPa + (kReliefPa - kStandbyPa) * clampf(use / kDrawbarMaxN, 0.0F, 1.0F);
  float carried = attach == Bucket ? loadKg() * kG : 0.35F * fLoadN;
  float fl = attachKg() * kG + carried + 0.35F * (fCutN < 40000.0F ? fCutN : 40000.0F);
  liftP = clampf(fl * 1.4F / kLiftAreaM2, 0.0F, kImpReliefPa);
  tiltP = attach == Bucket
              ? clampf((0.5F * attachKg() * kG + 0.6F * loadKg() * kG + 0.25F * fCutN) / kCurlAreaM2, 0.0F, kImpReliefPa)
              : 0.0F;
  auxP = attach == Blade ? clampf((0.12F * fCutN + 0.25F * fLoadN) / kAuxAreaM2 + 20.0e5F, 0.0F, kImpReliefPa) : 0.0F;
  reliefLmin = stalled ? kDrivePumpLmin * (fabsf(cm) > 0.02F ? fabsf(cm) : scrub) : 0.0F;
}

// Spread `g` grams of `mat` over the cells of a strip in the frame
// (forward f0..f1, lateral lat0..lat1 metres) at the load's density.
void SkidSteer::depositStrip(int m, int g, float f0, float f1, float lat0, float lat1, int* placed, bool pile) {
  *placed = 0;
  if (g <= 0) return;
  const float st = Terrain::kCellM;
  int nf = static_cast<int>((f1 - f0) / st) + 1;
  int nl = static_cast<int>((lat1 - lat0) / st) + 1;
  // A small amount goes into few cells (a cell refuses a film of a few grams).
  {
    int maxCells = g / 400;
    if (maxCells < 1) maxCells = 1;
    if (nf * nl > maxCells) {
      nl = nl < maxCells ? nl : maxCells;
      nf = maxCells / nl;
      if (nf < 1) nf = 1;
    }
  }
  int n = nf * nl;
  int each = g / n, rest = g - each * n;
  unsigned short dens = static_cast<unsigned short>(loadDens[m] + 0.5F);
  int carry = 0;
  for (int i = 0; i < nf; i++) {
    for (int j = 0; j < nl; j++) {
      int want = each + (i == 0 && j == 0 ? rest : 0) + carry;
      if (want <= 0) continue;
      Vec4 p = trackPoint(f0 + st * (static_cast<float>(i) + 0.5F), 0.0F, lat0 + st * (static_cast<float>(j) + 0.5F));
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      int put = pile ? Terrain::depositPile(ix, iz, kSlotMat[m], want, dens)
                     : Terrain::deposit(ix, iz, kSlotMat[m], want, dens);
      *placed += put;
      carry = want - put;
    }
  }
}

// skiddig: lowering the bucket while standing still cuts nothing at the lip
// (cut() only takes the lip cells), so the floor's heel, 3 cm under the lip
// line, ends up inside uncut snow and clampEdge refused to lower past ~0.17 m.
// Before cb9ee17 the heel sat over snow the bucket had packed (and that stayed
// packed); with the pivot 0.28 m further ahead the packed spot slumps back.
// So the bucket floor itself takes what lies above it inside the shell, from
// the back corner to the lip, up to the room left: the bucket only sits in
// ground it took, and lowering digs a bite under the floor.
void SkidSteer::floorCut(float armH0, float curl0) {
  const float lipNow = armH + kLipReachM * sinf(curl), lipWas = armH0 + kLipReachM * sinf(curl0);
  bool pressing = (armH < armH0 - 1e-4F || lipNow < lipWas - 1e-4F);
  bool driving = groundV > 0.01F;
  if (!pressing && !driving) return;
  if (!Dig::kEnabled || attach != Bucket || curl < -0.45F || curl > 0.35F) return;
  if (kBucketCapM3 - loadM3 <= 1e-4F) return;
  {
    Vec4 e = edgePoint(0.0F);
    if (!driving && e.y >= Terrain::heightAt(e.x, e.z) - 0.01F * kU && armH > -0.05F) return;
  }
  const float prof[3][2] = {{-0.05F, 0.10F}, {0.12F, -0.03F}, {0.85F, 0.0F}};
  const float pf = edgeF() - kLipReachM * cosf(curl);
  const float cc = cosf(curl), sn = sinf(curl);
  float fs[3], us[3];
  for (int k = 0; k < 3; k++) {
    fs[k] = pf + prof[k][0] * cc - prof[k][1] * sn;
    us[k] = armH + prof[k][0] * sn + prof[k][1] * cc;
  }
  // perf: visit each terrain cell under the floor once, at its centre,
  // instead of sampling the footprint on a grid (samples near cell borders
  // hit the same cell several times, and each visit reads the column and,
  // when it cuts, marks chunks dirty). The floor height is taken at the
  // cell centre's position along the bucket.
  const float w = kBucketWM - 0.1F;
  // world (metres, relative to origin) -> frame: f along tF, lat along tR
  const float ox = origin.x / kU, oz = origin.z / kU;
  float bx0 = 1e9F, bx1 = -1e9F, bz0 = 1e9F, bz1 = -1e9F;
  for (int k = 0; k < 3; k++) {
    for (int s = -1; s <= 1; s += 2) {
      const float lat = 0.5F * w * static_cast<float>(s);
      const Vec4 p = trackPoint(fs[k], us[k], lat);
      const float px = p.x / kU, pz = p.z / kU;
      if (px < bx0) bx0 = px;
      if (px > bx1) bx1 = px;
      if (pz < bz0) bz0 = pz;
      if (pz > bz1) bz1 = pz;
    }
  }
  const int ix0 = Terrain::cellOf(bx0 * kU), ix1 = Terrain::cellOf(bx1 * kU);
  const int iz0 = Terrain::cellOf(bz0 * kU), iz1 = Terrain::cellOf(bz1 * kU);
  for (int ix = ix0; ix <= ix1; ix++) {
    for (int iz = iz0; iz <= iz1; iz++) {
      const float px = Terrain::cellCentre(ix) / kU - ox, pz = Terrain::cellCentre(iz) / kU - oz;
      // horizontal frame axes: forward (sin yaw, cos yaw), right (cos yaw, -sin yaw)
      const float f = px * sinf(yaw) + pz * cosf(yaw);
      const float lat = px * cosf(yaw) - pz * sinf(yaw);
      if (f < fs[0] || f > fs[2] || fabsf(lat) > 0.5F * w) continue;
      float u;
      if (f < fs[1]) {
        u = us[0] + (us[1] - us[0]) * (f - fs[0]) / (fs[1] - fs[0]);
      } else {
        u = us[1] + (us[2] - us[1]) * (f - fs[1]) / (fs[2] - fs[1]);
      }
      const float py = trackPoint(f, u, lat).y;
      // perf: never make an edit fill a whole chunk on the spot (that was a
      // 12.6 ms frame the first time the floor reached a new chunk). A cell
      // whose chunk is not there yet is left for a later frame; the chunks
      // around the bucket are prefetched in the background.
      for (int k = 0; k < 3; k++) {
        Terrain::Column col;
        Terrain::columnAt(ix, iz, &col);
        if (col.n == 0 || Terrain::columnTop(col) <= py) break;
        int m = matSlot(col.s[col.n - 1].mat);
        if (m < 0) break;
        float rem = kBucketCapM3 - loadM3;
        if (rem <= 1e-5F) return;
        float capDens = m == 0 ? 500.0F : 2000.0F;
        int maxG = static_cast<int>(rem * capDens * 1000.0F) + 1;
        float vol = 0.0F;
        int g = Terrain::carveAbove(ix, iz, py, kSlotMat[m], maxG, &vol);
        if (g <= 0) break;
        addLoad(m, g, vol);
        cutG[m] += g;
        cutThisFrameG += g;
      }
    }
  }
}

// digdepth: deepest the lip, the floor's heel and the back corner (three
// across the width; the blade: its edge) lie inside material in mask, metres.
float SkidSteer::edgeDepthM(float ah, float cu, unsigned mask, bool pack) {
  const float sa = armH, sc0 = curl;
  armH = ah;
  curl = cu;
  float worst = 0.0F;
  if (attach == Bucket) {
    const float prof[3][2] = {{0.85F, 0.0F}, {0.12F, -0.03F}, {-0.05F, 0.10F}};
    float pf = edgeF() - kLipReachM * cosf(curl);
    const float cc = cosf(curl), sn = sinf(curl);
    const float hw = 0.45F * kBucketWM;
    for (int k = 0; k < 3; k++) {
      for (int s = -1; s <= 1; s++) {
        Vec4 p = trackPoint(pf + prof[k][0] * cc - prof[k][1] * sn, armH + prof[k][0] * sn + prof[k][1] * cc,
                            hw * static_cast<float>(s));
        float d = Dig::depthIn(p.x, p.y, p.z, mask, pack);
        if (d > worst) worst = d;
      }
    }
  } else {
    for (int s = -1; s <= 1; s++) {
      Vec4 p = edgePoint(0.45F * kBladeWM * static_cast<float>(s));
      float d = Dig::depthIn(p.x, p.y, p.z, mask, pack);
      if (d > worst) worst = d;
    }
  }
  armH = sa;
  curl = sc0;
  return worst / kU;
}

// digdepth: the bucket may only be in ground it took. After cut() (which
// takes what lies above the lip, up to the room left), any ground still inside the bucket is solid: arm or curl motion
// that left it deeper than last frame is undone. If the machine itself
// carried it in (driving on, reversing, pitching), the arms float up out
// of it: the bucket rides over what it cannot take. Loose snow packs under
// a pressing bucket first.
void SkidSteer::clampEdge(float armH0, float curl0) {
  edgeBlocked = false;
  // Buckets only: the blade carries no limit and back-drags below grade.
  if (!Dig::kEnabled || attach != Bucket) {
    penAllPrevM = 0.0F;
    return;
  }
  const float kTolM = Dig::kTolM;
  bool cuttingActive = (kBucketCapM3 - loadM3 > 0.005F) && curl >= -0.45F && curl <= 0.35F && groundV >= -0.02F;
  unsigned mask = cuttingActive ? Dig::kMaskRock : Dig::kMaskAll;
  float pen = edgeDepthM(armH, curl, mask, mask == Dig::kMaskAll);
  float allowed = kTolM;
  if (!prevValid || pen <= allowed) {
    penAllPrevM = pen;
    return;
  }
  const float ah = armH, cu = curl;
  float d;
  if (cu != curl0 && (d = edgeDepthM(ah, curl0, mask, false)) <= allowed) {
    curl = curl0;
  } else if (ah != armH0 && (d = edgeDepthM(armH0, cu, mask, false)) <= allowed) {
    armH = armH0;
  } else {
    armH = armH0;
    curl = curl0;
    d = edgeDepthM(armH, curl, mask, false);
    if (d > allowed) {
      // Ride smoothly up out of uncut ground (e.g. when bucket just filled).
      float up = d - allowed;
      if (up > 0.06F) up = 0.06F;
      armH += up;
      if (armH > kArmMaxM) armH = kArmMaxM;
      d -= up;
    }
  }
  penAllPrevM = d;
  edgeBlocked = true;
  blockedFrames++;
}

// Whatever lies above the edge in the cells it passed this frame goes in:
// snow, soil and rubble, in the order they are exposed, up to the capacity.
void SkidSteer::cut() {
  cutThisFrameG = 0;
  if (!prevValid) return;
  if (attach == Bucket && curl < -0.45F) return;  // tipped forward past digging range: dumping
  float moved = groundV * (1.0F / 60.0F);
  // Buckets only scoop going forward. A lowered blade back-drags: cut the
  // ground just in front of the edge, the same as the dozer.
  if (moved < 0.0F && attach != Blade) return;
  const bool reverse = moved < 0.0F;
  const float dist = reverse ? -moved : moved;
  const float st = 0.07F;
  const float w = widthM();
  int nr = static_cast<int>(dist / st) + 2;
  int nx = static_cast<int>(w / st) + 1;
  const bool bucket = attach == Bucket;
  const float sign = reverse ? 1.0F : -1.0F;
  for (int a = 0; a < nr; a++) {
    for (int b = 0; b < nx; b++) {
      float lat = -0.5F * w + w * (static_cast<float>(b) + 0.5F) / nx;
      Vec4 p0 = edgePoint(lat);
      Vec4 p = Vec4(p0.x + tF.x * sign * st * static_cast<float>(a) * kU,
                    p0.y + tF.y * sign * st * static_cast<float>(a) * kU,
                    p0.z + tF.z * sign * st * static_cast<float>(a) * kU);
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      for (int k = 0; k < 3; k++) {
        Terrain::Column col;
        Terrain::columnAt(ix, iz, &col);
        if (col.n == 0 || Terrain::columnTop(col) <= p.y) break;
        int m = matSlot(col.s[col.n - 1].mat);
        if (m < 0) break;
        int maxG = 1 << 28;
        if (bucket) {
          float rem = kBucketCapM3 - loadM3;
          if (rem <= 1e-5F) break;
          float capDens = m == 0 ? 500.0F : 2000.0F;
          maxG = static_cast<int>(rem * capDens * 1000.0F) + 1;
        }
        float vol = 0.0F;
        int g = Terrain::carveAbove(ix, iz, p.y, kSlotMat[m], maxG, &vol);
        if (g <= 0) break;
        addLoad(m, g, vol);
        cutG[m] += g;
        cutThisFrameG += g;
      }
    }
  }
}

// Tipped forward, the bucket pours its load over the lip.
void SkidSteer::dump(float dt) {
  dumpThisFrameG = 0;
  bool dumpAngle = curl < -0.45F || (curl < -0.25F && edgeGapM > 0.15F);
  if (attach != Bucket || !dumpAngle || loadTotalG() <= 0) return;
  float frac = clampf(3.0F * dt * (-curl - 0.15F), 0.0F, 1.0F);
  const float f = edgeF();
  for (int m = 0; m < 3; m++) {
    if (loadG[m] <= 0) continue;
    int g = static_cast<int>(static_cast<float>(loadG[m]) * frac) + 3000;
    if (g > loadG[m]) g = loadG[m];
    int put = 0;
    depositStrip(m, g, f - 0.05F, f + 0.75F, -0.5F * kBucketWM + 0.1F, 0.5F * kBucketWM - 0.1F, &put);
    subLoad(m, put);
    dumpThisFrameG += put;
  }
  dumpedG += dumpThisFrameG;
}

// Blade: past its capacity the load spills off the ends (just the trailing
// end when angled); angled, the load also slides along the blade and is
// cast off the trailing end every metre it is pushed, into a windrow.
void SkidSteer::castAndSpill(float movedM) {
  spillThisFrameG = 0;
  castThisFrameG = 0;
  if (attach != Blade) return;
  if (loadTotalG() <= 0 || loadM3 <= 1e-6F) return;
  const float sa = sinf(angle), ca = cosf(angle);
  const bool angled = fabsf(sa) > 0.05F;
  const float e = 0.5F * kBladeWM;
  float spillM3 = loadM3 > kBladeCapM3 ? loadM3 - kBladeCapM3 : 0.0F;
  float castM3 = 0.0F;
  if (movedM > 0.0F) {
    if (angled) castM3 = loadM3 * clampf(movedM * fabsf(sa) / 0.9F, 0.0F, 0.6F);
    else spillM3 += loadM3 * kLeakPerM * movedM;
  }
  if (spillM3 + castM3 <= 1e-5F) return;
  float fSpill = clampf(spillM3 / loadM3, 0.0F, 1.0F);
  float fCast = clampf(castM3 / loadM3, 0.0F, 1.0F);
  const int tr = angle >= 0.0F ? 1 : 0;  // trailing end: + angle puts the right end back
  const float fEnd[2] = {edgeF() + e * sa, edgeF() - e * sa};  // forward position of the ends
  const float latEnd[2] = {-e * ca, e * ca};
  for (int m = 0; m < 3; m++) {
    int gs = static_cast<int>(static_cast<float>(loadG[m]) * fSpill);
    int gc = static_cast<int>(static_cast<float>(loadG[m]) * fCast);
    if (gs + gc <= 0) continue;
    int placed = 0;
    if (angled) {
      float l0 = tr ? latEnd[1] + 0.05F : latEnd[0] - 0.85F;
      float l1 = tr ? latEnd[1] + 0.85F : latEnd[0] - 0.05F;
      depositStrip(m, gs + gc, fEnd[tr] - 0.45F, fEnd[tr] + 0.35F, l0, l1, &placed, true);
      int fromCast = placed < gc ? placed : gc;
      castThisFrameG += fromCast;
      spillThisFrameG += placed - fromCast;
    } else {
      int half = gs / 2, pl = 0, pr = 0;
      depositStrip(m, half, fEnd[0] - 0.45F, fEnd[0] + 0.35F, latEnd[0] - 0.85F, latEnd[0] - 0.05F, &pl, true);
      depositStrip(m, gs - half, fEnd[1] - 0.45F, fEnd[1] + 0.35F, latEnd[1] + 0.05F, latEnd[1] + 0.85F, &pr, true);
      placed = pl + pr;
      spillThisFrameG += placed;
    }
    subLoad(m, placed);
  }
  spilledG += spillThisFrameG;
  castG += castThisFrameG;
}

// Blade lifted clear of the load's footing: the load stays behind as a
// pile in front of where the blade was. Backing with the blade down is a
// back-drag, not a dump (see Dozer::drop).
void SkidSteer::dropBlade(float dt) {
  dropThisFrameG = 0;
  if (attach != Blade || loadTotalG() <= 0) return;
  bool lifted = edgeGapM > 0.30F;
  if (!lifted) return;
  float frac = clampf(3.0F * dt, 0.0F, 1.0F);
  const float f = edgeF();
  for (int m = 0; m < 3; m++) {
    if (loadG[m] <= 0) continue;
    int g = static_cast<int>(static_cast<float>(loadG[m]) * frac) + 3000;
    if (g > loadG[m]) g = loadG[m];
    int put = 0;
    depositStrip(m, g, f + 0.05F, f + 0.85F, -0.5F * kBladeWM, 0.5F * kBladeWM, &put);
    subLoad(m, put);
    dropThisFrameG += put;
  }
  droppedG += dropThisFrameG;
}

namespace {
void growBox(int* b, bool* valid, int x0, int z0, int x1, int z1) {
  if (!*valid) {
    b[0] = x0; b[1] = z0; b[2] = x1; b[3] = z1;
    *valid = true;
    return;
  }
  if (x0 < b[0]) b[0] = x0;
  if (z0 < b[1]) b[1] = z0;
  if (x1 > b[2]) b[2] = x1;
  if (z1 > b[3]) b[3] = z1;
}
}  // namespace

// Slumping: relax() sweeps a box of cells that are still settling, a band of
// rows per frame (sized to ~1 ms). The box grows with everything the blade
// and ripper touch (blade, both spill strips, the drop strip); after a full
// sweep it shrinks to what still moved, plus a margin, so windrows left
// behind keep settling until they stand at repose. Ridges are checked a band
// of rows per frame around the frame.
void SkidSteer::settle() {
  bool active = cutThisFrameG > 0 || spillThisFrameG > 0 || dropThisFrameG > 0 || dumpThisFrameG > 0 || castThisFrameG > 0;
  if (active) {
    float xs[4], zs[4];
    const float hw = 0.5F * widthM() + 1.0F;
    const float fr[2] = {edgeF() - 0.8F, edgeF() + 1.4F};
    for (int i = 0; i < 4; i++) {
      Vec4 p = trackPoint(fr[i & 1], 0.0F, (i >> 1) ? hw : -hw);
      xs[i] = p.x;
      zs[i] = p.z;
    }
    float x0 = xs[0], x1 = xs[0], z0 = zs[0], z1 = zs[0];
    for (int i = 1; i < 4; i++) {
      if (xs[i] < x0) x0 = xs[i];
      if (xs[i] > x1) x1 = xs[i];
      if (zs[i] < z0) z0 = zs[i];
      if (zs[i] > z1) z1 = zs[i];
    }
    growBox(sBox, &sValid, Terrain::cellOf(x0) - 2, Terrain::cellOf(z0) - 2, Terrain::cellOf(x1) + 2,
            Terrain::cellOf(z1) + 2);
    relaxFrames = 900;
  }
  relaxHeavy = false;
  costCyc[3] = 0;
  unsigned int t0 = cyc();
  {
    const int r = 34;
    int cx = Terrain::cellOf(x), cz = Terrain::cellOf(z);
    if (ridgeRow < cz - r || ridgeRow > cz + r) ridgeRow = cz - r;
    int z1 = ridgeRow + 2;
    int box[4];
    int n = Terrain::ridgeFail(cx - r, ridgeRow, cx + r, z1, box);
    if (n > 0) {
      if (ridgeFailed == 0) {
        for (int i = 0; i < 4; i++) ridgeBox[i] = box[i];
      } else {
        if (box[0] < ridgeBox[0]) ridgeBox[0] = box[0];
        if (box[1] < ridgeBox[1]) ridgeBox[1] = box[1];
        if (box[2] > ridgeBox[2]) ridgeBox[2] = box[2];
        if (box[3] > ridgeBox[3]) ridgeBox[3] = box[3];
      }
      ridgeFailed += n;
      growBox(sBox, &sValid, box[0] - 3, box[1] - 3, box[2] + 3, box[3] + 3);
      relaxFrames = 900;
    }
    ridgeRow = z1 + 1;
  }
  if (relaxFrames > 0 && sValid && Terrain::simRelaxAllowed()) {
    relaxFrames--;
    if (relaxRow < sBox[1] || relaxRow > sBox[3]) relaxRow = sBox[1];
    int bz1 = relaxRow + relaxBand - 1;
    if (bz1 > sBox[3]) bz1 = sBox[3];
    unsigned int tr = cyc();
    int moved[4];
    if (Terrain::relax(sBox[0], relaxRow, sBox[2], bz1, 1, moved) > 0)
      growBox(sAcc, &sAccValid, moved[0], moved[1], moved[2], moved[3]);
    unsigned int cr = cyc() - tr;
    relaxRow = bz1 + 1;
    if (relaxRow > sBox[3]) {
      // A full sweep: next time only where material still moved.
      if (sAccValid) {
        if (!active) {
          sBox[0] = sAcc[0] - 2; sBox[1] = sAcc[1] - 2; sBox[2] = sAcc[2] + 2; sBox[3] = sAcc[3] + 2;
        }
      } else if (!active) {
        sValid = false;
        relaxFrames = 0;
      }
      sAccValid = false;
    }
    int w = sBox[2] - sBox[0] + 1;
    if (cr < 1000u) cr = 1000u;
    int band = static_cast<int>(static_cast<float>(relaxBand) * 300000.0F / static_cast<float>(cr));
    if (band > relaxBand + 1 + relaxBand / 4) band = relaxBand + 1 + relaxBand / 4;  // grow slowly, shrink at once
    int maxBand = 600 / (w > 1 ? w : 1);  // a sweep that moves every cell must still fit (d4: 10 ms)
    relaxBand = band < 1 ? 1 : (band > maxBand ? maxBand : band);
    if (relaxBand < 1) relaxBand = 1;
  }
  costCyc[3] = cyc() - t0;
  relaxHeavy = costCyc[3] > 294912u;
}

void SkidSteer::update(float dt, const SkidInput& in) {
  unsigned int t0 = cyc();
  const float armH0 = armH, curl0 = curl;
  drive(dt, in);
  costCyc[0] = cyc() - t0;

  t0 = cyc();
  bool moving = fabsf(trackV[0]) > 0.005F || fabsf(trackV[1]) > 0.005F;
  Terrain::setSimCenter(x, z);
  if (moving || !prevValid) packUnderTracks();
  buildPose();
  seatOnGround(dt);
  buildPose();
  rideAttachment(in.lift);
  costCyc[1] = cyc() - t0;

  Vec4 bc = trackPoint(edgeF(), 0.0F, 0.0F);
  Terrain::prefetch(bc.x, bc.z, 3.0F);
  Terrain::prefetch(x, z, 5.0F);
  t0 = cyc();
  float moved = groundV > 0.0F ? groundV * dt : 0.0F;
  cut();
  floorCut(armH0, curl0);
  clampEdge(armH0, curl0);
  dump(dt);
  castAndSpill(moved);
  dropBlade(dt);
  costCyc[2] = cyc() - t0;
  prevValid = true;
  settle();
}

}  // namespace Racer
