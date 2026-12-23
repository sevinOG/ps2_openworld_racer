#include "racer_grader.hpp"

#include <math.h>

#include "racer_slope.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {

constexpr float kU = Terrain::kUnitsPerMetre;
constexpr float kG = 9.81F;
constexpr float kReliefPa = 250.0e5F;
constexpr float kStandbyPa = 20.0e5F;
constexpr float kDrawbarMaxN = 85000.0F;  // tractive effort at the relief
constexpr float kDrawbarW = 100000.0F;    // engine power reaching the drawbar
constexpr float kFwdMax = 6.00F;          // m/s
constexpr float kRevMax = 4.00F;
constexpr float kAcc = 1.6F, kDec = 3.5F; // m/s^2
constexpr float kBladeLiftRate = 0.35F;   // m/s
constexpr float kTiltRate = 0.18F;        // rad/s
constexpr float kCircleRate = 0.65F;      // rad/s
constexpr float kWingRate = 0.50F;        // m/s
constexpr float kLiftAreaM2 = 2.0F * 4.5e-3F;
constexpr float kCircleAreaM2 = 3.0e-3F;
constexpr float kWingAreaM2 = 3.8e-3F;
constexpr float kImpReliefPa = 230.0e5F;
constexpr float kSoilKc = 90000.0F, kSoilPackedKc = 260000.0F, kRubbleKc = 40000.0F, kRockKc = 5.0e6F;
constexpr float kLoadMu[3] = {0.30F, 0.60F, 0.70F};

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
int matSlot(unsigned char m) {
  return m == Terrain::MatSnow ? 0 : (m == Terrain::MatSoil ? 1 : (m == Terrain::MatRubble ? 2 : -1));
}
const unsigned char kSlotMat[3] = {Terrain::MatSnow, Terrain::MatSoil, Terrain::MatRubble};

}  // namespace

void Grader::place(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  v = 0.0F;
  slideV = 0.0F;
  slideLat = 0.0F;
  steerA = 0.0F;
  yawRate = 0.0F;
  bladeH = 0.40F;
  tilt = 0.0F;
  circle = 0.0F;
  wingH = kWingMaxM;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

void Grader::warp(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  v = 0.0F;
  slideV = 0.0F;
  slideLat = 0.0F;
  yawRate = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

Vec4 Grader::trackPoint(float f, float u, float r) const {
  return Vec4(origin.x + (tF.x * f + tU.x * u + tR.x * r) * kU, origin.y + (tF.y * f + tU.y * u + tR.y * r) * kU,
              origin.z + (tF.z * f + tU.z * u + tR.z * r) * kU);
}

float Grader::edgeLat(float s) const { return s * cosf(circle); }
float Grader::edgeF(float s) const { return kBladeF - s * sinf(circle); }
float Grader::edgeUp(float s) const { return bladeH + tilt * edgeLat(s); }
Vec4 Grader::edgePoint(float s) const { return trackPoint(edgeF(s), edgeUp(s), edgeLat(s)); }
Vec4 Grader::wingEdgePoint(float lat) const {
  float k = (lat - kWingLat0) / (kWingLat1 - kWingLat0);
  return trackPoint(kWingF - 1.4F * k, wingH, lat);
}

void Grader::buildPose() {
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

// The frame rests on the front axle (two wheels) and the rear tandem (four
// wheels): pitch from the two axle heights, roll from left against right.
void Grader::seatOnGround(float dt) {
  Vec4 ff(sinf(yaw), 0.0F, cosf(yaw));
  Vec4 rf(cosf(yaw), 0.0F, -sinf(yaw));
  const float hg = 0.5F * kTrackM;
  const float fw[6] = {kFrontF, kFrontF, -2.8F, -2.8F, -4.0F, -4.0F};
  float h[6];
  for (int i = 0; i < 6; i++) {
    float b = (i & 1) ? hg : -hg;
    h[i] = Terrain::heightAt(x + (ff.x * fw[i] + rf.x * b) * kU, z + (ff.z * fw[i] + rf.z * b) * kU);
  }
  float hF = 0.5F * (h[0] + h[1]);
  float hR = 0.25F * (h[2] + h[3] + h[4] + h[5]);
  float wantY = hR + (hF - hR) * ((0.0F - kRearF) / (kFrontF - kRearF));
  float wantP = atanf((hF - hR) / (kWheelbaseM * kU));
  float hL = (h[0] + h[2] + h[4]) / 3.0F, hRt = (h[1] + h[3] + h[5]) / 3.0F;
  float wantR = atanf((hL - hRt) / (kTrackM * kU));
  // Plant on the axle plane. The old low-pass sank the frame into a
  // rising grade and left it hanging after a crest. A high spot between
  // the axles lifts the whole plane.
  (void)dt;
  // No belly lift: the frame arches high between the axles, only the six
  // tires touch. A belly probe 2 m ahead floated every wheel over a crest.
  // The axle plane is a fit; on a curving face a tandem wheel between the
  // fit points ended under it. Lift the plane so no wheel is.
  {
    float tp = tanf(wantP), tr = tanf(wantR);
    for (int i = 0; i < 6; i++) {
      float b = (i & 1) ? hg : -hg;
      float plane = wantY + tp * fw[i] * kU - tr * b * kU;
      if (h[i] > plane) wantY += h[i] - plane;
    }
  }
  // Follow the six-tire plane instead of snapping to it: the snapped
  // height kinked every time a different tire set the lift, and that
  // chatter was 8-20 vertical spikes a run (94 over the crest).
  baseY = seatFollow(seat, wantY, dt, 0.045F * kU, 0.25F * kU, 9.0F);
  pitch = wantP;
  roll = wantR;
}

void Grader::packUnderWheels() {
  packSinkMilli = 0;
  const float fw[6] = {kFrontF, kFrontF, -2.8F, -2.8F, -4.0F, -4.0F};
  const float share[6] = {0.15F, 0.15F, 0.175F, 0.175F, 0.175F, 0.175F};
  Vec4 ff(sinf(yaw), 0.0F, cosf(yaw));
  Vec4 rf(cosf(yaw), 0.0F, -sinf(yaw));
  const float patchL = 0.50F, patchW = 0.45F;
  const int nl = static_cast<int>(patchL / Terrain::kCellM);
  const int nw = static_cast<int>(patchW / Terrain::kCellM);
  for (int i = 0; i < 6; i++) {
    float pPa = (kMassKg + kBladeKg) * kG * share[i] / (patchL * patchW);
    float rho = 150.0F + 400.0F * pPa / (pPa + 60000.0F);
    unsigned short dens = static_cast<unsigned short>(rho);
    float cx = (i & 1) ? 0.5F * kTrackM : -0.5F * kTrackM;
    for (int a = 0; a <= nl; a++) {
      float aa = (fw[i] - 0.5F * patchL + patchL * static_cast<float>(a) / nl) * kU;
      for (int b = 0; b <= nw; b++) {
        float bb = (cx - 0.5F * patchW + patchW * static_cast<float>(b) / nw) * kU;
        int ix = Terrain::cellOf(x + ff.x * aa + rf.x * bb);
        int iz = Terrain::cellOf(z + ff.z * aa + rf.z * bb);
        if (!Terrain::chunkEdited(ix, iz)) continue;
        packSinkMilli += Terrain::pack(ix, iz, dens, 8);
      }
    }
  }
}

namespace {
// Resistance of what lies between an edge point's height and 1.2 x hgt
// above it, one cell column per sample.
float spanForce(const Vec4& e, float seg, float hgt, float* gapOut, bool* wantGap, bool snowOnly = false) {
  float y0 = e.y, y1 = e.y + 1.2F * hgt * kU;
  Terrain::Column col;
  Terrain::columnAt(Terrain::cellOf(e.x), Terrain::cellOf(e.z), &col);
  if (wantGap) *gapOut += (y0 - Terrain::columnTop(col)) / kU;
  float f = 0.0F;
  for (int s = 0; s < col.n; s++) {
    const Terrain::Span& sp = col.s[s];
    float lo = sp.bot > y0 ? sp.bot : y0;
    float hi = sp.top < y1 ? sp.top : y1;
    if (hi <= lo) continue;
    if (snowOnly && sp.mat != Terrain::MatSnow) continue;
    float t = (hi - lo) / kU;
    float kc;
    if (sp.mat == Terrain::MatSnow) {
      float rr = static_cast<float>(sp.dens) / 150.0F;
      kc = 3000.0F * rr * rr;
    } else if (sp.mat == Terrain::MatSoil) {
      kc = (sp.flags & 2) ? kSoilPackedKc : ((sp.flags & 1) ? 0.5F * kSoilKc : kSoilKc);
    } else if (sp.mat == Terrain::MatRubble) {
      kc = kRubbleKc;
    } else {
      kc = kRockKc;
    }
    f += seg * t * kc;
  }
  return f;
}
}  // namespace

float Grader::faceResistance() {
  const int kN = 14;
  const float seg = kBladeWM / kN;
  float f = 0.0F, gapSum = 0.0F;
  for (int k = 0; k < kN; k++) {
    float s = -0.5F * kBladeWM + seg * (static_cast<float>(k) + 0.5F);
    Vec4 e0 = edgePoint(s);
    Vec4 e = Vec4(e0.x + tF.x * 0.12F * kU, e0.y, e0.z + tF.z * 0.12F * kU);
    bool mid = k == kN / 2 || k == kN / 2 - 1;
    float g = 0.0F;
    f += spanForce(e, seg * cosf(circle) + 0.02F, kBladeHM, &g, &mid);
    if (mid) gapSum += g;
  }
  edgeGapM = 0.5F * gapSum;
  return f;
}

float Grader::wingResistance() {
  if (wingH > kWingMaxM - 0.05F) return 0.0F;
  const int kN = 8;
  const float seg = (kWingLat1 - kWingLat0) / kN;
  float f = 0.0F;
  for (int k = 0; k < kN; k++) {
    float lat = kWingLat0 + seg * (static_cast<float>(k) + 0.5F);
    Vec4 e0 = wingEdgePoint(lat);
    Vec4 e = Vec4(e0.x + tF.x * 0.12F * kU, e0.y, e0.z + tF.z * 0.12F * kU);
    float g = 0.0F;
    f += spanForce(e, seg * 0.6F, 0.75F, &g, nullptr, true);
  }
  return f;
}

void Grader::drive(float dt, const GraderInput& in) {
  bladeH = clampf(bladeH + clampf(in.lift, -1.0F, 1.0F) * kBladeLiftRate * dt, kBladeMinM, kBladeMaxM);
  tilt = clampf(tilt + clampf(in.tilt, -1.0F, 1.0F) * kTiltRate * dt, -kTiltMax, kTiltMax);
  circle = clampf(circle + clampf(in.circle, -1.0F, 1.0F) * kCircleRate * dt, -kCircleMax, kCircleMax);
  wingH = clampf(wingH - clampf(in.wing, -1.0F, 1.0F) * kWingRate * dt, kWingMinM, kWingMaxM);
  steerA = approach(steerA, clampf(in.steer, -1.0F, 1.0F) * kSteerMax, 0.9F * dt);

  float cmd = clampf(in.drive, -1.0F, 1.0F);
  float W = (kMassKg + kBladeKg + loadKg()) * kG;
  fLoadN = 0.0F;
  for (int m = 0; m < 3; m++) fLoadN += static_cast<float>(loadG[m]) * 0.001F * kG * kLoadMu[m];
  fCutN = faceResistance();
  fWingN = wingResistance();
  float mu = 0.0F, rollK = 0.0F;
  for (int s = 0; s < 2; s++) {
    Vec4 p = trackPoint(-3.4F, 0.0F, (s == 0 ? -0.5F : 0.5F) * kTrackM);
    Terrain::Column col;
    Terrain::columnAt(Terrain::cellOf(p.x), Terrain::cellOf(p.z), &col);
    int ti = col.n > 0 ? col.n - 1 : 0;
    if (col.n > 1 && col.s[ti].mat == Terrain::MatSnow && col.s[ti].top - col.s[ti].bot < 0.10F * kU &&
        col.s[ti - 1].top >= col.s[ti].bot - 0.001F)
      ti--;
    const Terrain::Span& t = col.s[ti];
    if (t.mat == Terrain::MatSnow) {
      // Winter tires on snow (as the loader and the truck).
      mu += (t.flags & 2) ? 0.66F : 0.60F;
      rollK += 0.06F;
    } else if (t.mat == Terrain::MatSoil) {
      mu += (t.flags & 1) ? 0.70F : 0.75F;
      rollK += 0.04F;
    } else if (t.mat == Terrain::MatRubble) {
      mu += 0.65F;
      rollK += 0.06F;
    } else {
      mu += 0.55F;
      rollK += 0.03F;
    }
  }
  mu *= 0.5F;
  rollK *= 0.5F;
  float ny = slopeNy(pitch, roll);
  // All-wheel drive (front wheel motors assist the tandem): every tire pulls.
  fTracN = mu * W * ny;
  fRollN = rollK * W * ny;
  fGradeN = W * sinf(pitch);
  float fwd = cmd > 0.02F ? 1.0F : (cmd < -0.02F ? -1.0F : 0.0F);
  if (fwd > 0.0F) fResN = fLoadN + fCutN + fWingN + fRollN + fGradeN;
  else if (fwd < 0.0F) fResN = fRollN - fGradeN;
  else fResN = 0.0F;
  if (fResN < 0.0F) fResN = 0.0F;
  float avail = kDrawbarMaxN < fTracN ? kDrawbarMaxN : fTracN;
  stalled = false;
  slipping = false;
  float scale = 1.0F;
  bool pushing = fwd != 0.0F;
  if (pushing && fResN >= avail) {
    scale = 0.0F;
    if (kDrawbarMaxN <= fTracN) stalled = true; else slipping = true;
  } else if (pushing && fResN > 1.0F) {
    float vmax = fwd >= 0.0F ? kFwdMax : kRevMax;
    float vp = kDrawbarW / fResN;
    float want = fabsf(cmd) * vmax;
    if (vp < want) scale = vp / want;
  }
  float vmax = cmd >= 0.0F ? kFwdMax : kRevMax;
  float want = cmd * vmax * (slipping ? 0.6F : scale);
  v = approach(v, want, (fabsf(want) < fabsf(v) ? kDec : kAcc) * dt);
  float gv = slipping ? 0.0F : v;
  // Steeper than the tires can hold: slide down the fall line, including
  // sideways on a side-slope the heading does not point down.
  slopeSlideTick(dt, W / kG, fTracN, fGradeN, W * sinf(roll), kDec, slideV, slideLat);
  gv += slideV;
  wheelPhase += v * dt;
  yawRate = gv * tanf(steerA) / kWheelbaseM;
  // The rear tandem's centre follows its heading; the circle's centre rides ahead of it.
  Vec4 dirOld(sinf(yaw), 0.0F, cosf(yaw));
  float rx = x + dirOld.x * kRearF * kU, rz = z + dirOld.z * kRearF * kU;
  yaw += yawRate * dt;
  Vec4 dirNew(sinf(yaw), 0.0F, cosf(yaw));
  rx += dirNew.x * gv * kU * dt + cosf(yaw) * slideLat * kU * dt;
  rz += dirNew.z * gv * kU * dt - sinf(yaw) * slideLat * kU * dt;
  x = rx - dirNew.x * kRearF * kU;
  z = rz - dirNew.z * kRearF * kU;
  travelM += fabsf(gv) * dt;

  float use = pushing ? (slipping ? fTracN : fResN) : 0.0F;
  driveP = kStandbyPa + (kReliefPa - kStandbyPa) * clampf(use / kDrawbarMaxN, 0.0F, 1.0F);
  float fl = kBladeKg * kG + 0.35F * fLoadN + 0.30F * (fCutN < 60000.0F ? fCutN : 60000.0F);
  liftP = clampf(fl * 1.3F / kLiftAreaM2, 0.0F, kImpReliefPa);
  circleP = clampf((0.15F * fCutN + 0.30F * fLoadN) * fabsf(sinf(circle) + 0.3F) / kCircleAreaM2 + 25.0e5F, 0.0F, kImpReliefPa);
  wingP = clampf(0.30F * fWingN / kWingAreaM2 + 18.0e5F, 0.0F, kImpReliefPa);
}

void Grader::depositStrip(int m, int g, float f0, float f1, float lat0, float lat1, int* placed, bool pile) {
  *placed = 0;
  if (g <= 0) return;
  const float st = Terrain::kCellM;
  int nf = static_cast<int>((f1 - f0) / st) + 1;
  int nl = static_cast<int>((lat1 - lat0) / st) + 1;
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

// The blade plane: whatever lies above the edge in the cells it passed goes
// into the load; a cell below the edge is filled up to it from the load.
void Grader::work(float dt) {
  cutThisFrameG = 0;
  fillThisFrameG = 0;
  if (!prevValid) return;
  float moved = v * dt;
  if (moved < 0.0F) return;
  const float st = 0.08F;
  const int nr = static_cast<int>(moved / st) + 2;
  const int nx = static_cast<int>(kBladeWM / st) + 1;
  const float cellA = Terrain::kCellM * Terrain::kCellM;
  for (int a = 0; a < nr; a++) {
    for (int b = 0; b < nx; b++) {
      float s = -0.5F * kBladeWM + kBladeWM * (static_cast<float>(b) + 0.5F) / nx;
      Vec4 p0 = edgePoint(s);
      Vec4 p = Vec4(p0.x - tF.x * st * static_cast<float>(a) * kU, p0.y, p0.z - tF.z * st * static_cast<float>(a) * kU);
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      Terrain::Column col;
      Terrain::columnAt(ix, iz, &col);
      float top = Terrain::columnTop(col);
      if (top > p.y) {
        for (int k = 0; k < 3; k++) {
          if (col.n == 0 || Terrain::columnTop(col) <= p.y) break;
          int m = matSlot(col.s[col.n - 1].mat);
          if (m < 0) break;
          float vol = 0.0F;
          int g = Terrain::carveAbove(ix, iz, p.y, kSlotMat[m], 1 << 28, &vol);
          if (g <= 0) break;
          loadG[m] += g;
          loadM3 += static_cast<float>(g) / (loadDens[m] * 1000.0F);
          cutG[m] += g;
          cutThisFrameG += g;
          Terrain::columnAt(ix, iz, &col);
        }
      } else if (loadTotalG() > 0 && (p.y - top) > 0.004F * kU) {
        int m = 0;
        for (int k = 1; k < 3; k++)
          if (loadG[k] > loadG[m]) m = k;
        float gapM = (p.y - top) / kU;
        int want = static_cast<int>(gapM * cellA * loadDens[m] * 1000.0F + 0.5F);
        if (want > loadG[m]) want = loadG[m];
        if (want <= 0) continue;
        int put = Terrain::deposit(ix, iz, kSlotMat[m], want, static_cast<unsigned short>(loadDens[m] + 0.5F));
        if (put <= 0) continue;
        loadG[m] -= put;
        loadM3 -= static_cast<float>(put) / (loadDens[m] * 1000.0F);
        filledG[m] += put;
        fillThisFrameG += put;
      }
    }
  }
  if (loadTotalG() <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
}

// Past what the blade holds, the load slides off: off the trailing end when
// angled, off both ends when square.
void Grader::shed(float movedM) {
  spillThisFrameG = 0;
  castThisFrameG = 0;
  if (loadTotalG() <= 0 || loadM3 <= 1e-6F || movedM <= 0.0F) return;
  float excess = loadM3 - kHoldM3;
  if (excess <= 1e-5F) return;
  const float sa = sinf(circle), ca = cosf(circle);
  const bool angled = fabsf(sa) > 0.05F;
  const float e = 0.5F * kBladeWM;
  float shedM3 = excess * clampf(movedM * (0.15F + fabsf(sa)) / 0.6F, 0.0F, 1.0F);
  if (shedM3 <= 1e-6F) return;
  float fShed = clampf(shedM3 / loadM3, 0.0F, 1.0F);
  const int tr = circle >= 0.0F ? 1 : 0;
  const float fEnd[2] = {edgeF(-e), edgeF(e)};
  const float latEnd[2] = {edgeLat(-e), edgeLat(e)};
  for (int m = 0; m < 3; m++) {
    int gs = static_cast<int>(static_cast<float>(loadG[m]) * fShed);
    if (gs <= 0) continue;
    int placed = 0;
    if (angled) {
      float l0 = tr ? latEnd[1] + 0.05F : latEnd[0] - 0.85F;
      float l1 = tr ? latEnd[1] + 0.85F : latEnd[0] - 0.05F;
      depositStrip(m, gs, fEnd[tr] - 0.45F, fEnd[tr] + 0.35F, l0, l1, &placed, true);
      castThisFrameG += placed;
    } else {
      int half = gs / 2, pl = 0, pr = 0;
      depositStrip(m, half, fEnd[0] - 0.45F, fEnd[0] + 0.35F, latEnd[0] - 0.85F, latEnd[0] - 0.05F, &pl, true);
      depositStrip(m, gs - half, fEnd[1] - 0.45F, fEnd[1] + 0.35F, latEnd[1] + 0.05F, latEnd[1] + 0.85F, &pr, true);
      placed = pl + pr;
      spillThisFrameG += placed;
    }
    loadG[m] -= placed;
    loadM3 -= static_cast<float>(placed) / (loadDens[m] * 1000.0F);
  }
  if (loadTotalG() <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
  spilledG += spillThisFrameG;
  castG += castThisFrameG;
}

// Blade lifted clear, or backing away: the load stays behind as a pile.
void Grader::dropBlade(float dt) {
  dropThisFrameG = 0;
  if (loadTotalG() <= 0) return;
  bool lifted = edgeGapM > 0.30F;
  bool backing = v < -0.05F;
  if (!lifted && !backing) return;
  float frac = clampf(3.0F * dt, 0.0F, 1.0F);
  const float f = kBladeF;
  const float hw = 0.5F * kBladeWM * cosf(circle);
  for (int m = 0; m < 3; m++) {
    if (loadG[m] <= 0) continue;
    int g = static_cast<int>(static_cast<float>(loadG[m]) * frac) + 3000;
    if (g > loadG[m]) g = loadG[m];
    int put = 0;
    depositStrip(m, g, f + 0.05F, f + 0.85F, -hw, hw, &put);
    loadG[m] -= put;
    loadM3 -= static_cast<float>(put) / (loadDens[m] * 1000.0F);
    dropThisFrameG += put;
  }
  if (loadTotalG() <= 0 || loadM3 < 0.0F) loadM3 = 0.0F;
  droppedG += dropThisFrameG;
}

// The wing plow: its edge cuts everything above it along its strip; what it
// takes slides off its outer end into a windrow beyond it.
void Grader::wingWork() {
  wingCutThisFrameG = 0;
  wingPlacedThisFrameG = 0;
  const bool down = wingH < kWingMaxM - 0.05F;
  if (down && prevValid && v > 0.0F) {
    const float st = 0.08F;
    const int nr = static_cast<int>(v * (1.0F / 60.0F) / st) + 2;
    const int nx = static_cast<int>((kWingLat1 - kWingLat0) / st) + 1;
    for (int a = 0; a < nr; a++) {
      for (int b = 0; b < nx; b++) {
        float lat = kWingLat0 + (kWingLat1 - kWingLat0) * (static_cast<float>(b) + 0.5F) / nx;
        Vec4 p0 = wingEdgePoint(lat);
        Vec4 p = Vec4(p0.x - tF.x * st * static_cast<float>(a) * kU, p0.y, p0.z - tF.z * st * static_cast<float>(a) * kU);
        int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
        for (int k = 0; k < 3; k++) {
          Terrain::Column col;
          Terrain::columnAt(ix, iz, &col);
          if (col.n == 0 || Terrain::columnTop(col) <= p.y) break;
          int m = matSlot(col.s[col.n - 1].mat);
          if (m != 0) break;  // a snow plow: it rides on the ground
          float vol = 0.0F;
          int g = Terrain::carveAbove(ix, iz, p.y, kSlotMat[m], 1 << 28, &vol);
          if (g <= 0) break;
          wingG[m] += g;
          wingCutG += g;
          wingCutThisFrameG += g;
        }
      }
    }
  }
  for (int m = 0; m < 3; m++) {
    if (wingG[m] <= 0) continue;
    int placed = 0;
    // Beyond the outer end, a windrow.
    depositStrip(m, wingG[m], kWingF - 1.4F - 0.45F, kWingF - 1.4F + 0.35F, kWingLat1 + 0.05F, kWingLat1 + 1.25F, &placed, true);
    wingG[m] -= placed;
    wingPlacedG += placed;
    wingPlacedThisFrameG += placed;
  }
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
void Grader::settle() {
  bool active = cutThisFrameG > 0 || fillThisFrameG > 0 || spillThisFrameG > 0 || dropThisFrameG > 0 || castThisFrameG > 0 ||
                wingCutThisFrameG > 0 || wingPlacedThisFrameG > 0;
  if (active) {
    float xs[4], zs[4];
    const float hw = 0.5F * kBladeWM + 1.0F;
    const float fr[2] = {kBladeF - 2.0F, kBladeF + 2.0F};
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
    if (wingCutThisFrameG > 0 || wingPlacedThisFrameG > 0) {
      Vec4 w0 = trackPoint(kWingF - 3.0F, 0.0F, kWingLat1 - 0.5F), w1 = trackPoint(kWingF + 1.0F, 0.0F, kWingLat1 + 2.0F);
      Vec4 w2 = trackPoint(kWingF - 3.0F, 0.0F, kWingLat1 + 2.0F), w3 = trackPoint(kWingF + 1.0F, 0.0F, kWingLat1 - 0.5F);
      float wx0 = w0.x, wx1 = w0.x, wz0 = w0.z, wz1 = w0.z;
      const Vec4* ws[3] = {&w1, &w2, &w3};
      for (int i = 0; i < 3; i++) {
        if (ws[i]->x < wx0) wx0 = ws[i]->x;
        if (ws[i]->x > wx1) wx1 = ws[i]->x;
        if (ws[i]->z < wz0) wz0 = ws[i]->z;
        if (ws[i]->z > wz1) wz1 = ws[i]->z;
      }
      growBox(sBox, &sValid, Terrain::cellOf(wx0) - 2, Terrain::cellOf(wz0) - 2, Terrain::cellOf(wx1) + 2,
              Terrain::cellOf(wz1) + 2);
    }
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
  if (relaxFrames > 0 && sValid) {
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
    int maxBand = 150 / (w > 1 ? w : 1);  // a band that moves every cell must stay under ~6 ms (300 gave a 12.6 ms wing-plow peak once M14 slump moved trimmed deposits too)
    relaxBand = band < 1 ? 1 : (band > maxBand ? maxBand : band);
    if (relaxBand < 1) relaxBand = 1;
  }
  costCyc[3] = cyc() - t0;
  relaxHeavy = costCyc[3] > 294912u;
}

void Grader::update(float dt, const GraderInput& in) {
  unsigned int t0 = cyc();
  drive(dt, in);
  costCyc[0] = cyc() - t0;

  t0 = cyc();
  bool moving = fabsf(v) > 0.005F;
  Terrain::setSimCenter(x, z);
  if (moving || !prevValid) packUnderWheels();
  buildPose();
  seatOnGround(dt);
  buildPose();
  costCyc[1] = cyc() - t0;

  Vec4 bc = trackPoint(kBladeF, 0.0F, 0.0F);
  Terrain::prefetch(bc.x, bc.z, 3.0F);
  Terrain::prefetch(x, z, 5.0F);
  Vec4 wc = trackPoint(kWingF, 0.0F, 2.5F);
  Terrain::prefetch(wc.x, wc.z, 3.0F);
  t0 = cyc();
  float moved = v > 0.0F ? v * dt : 0.0F;
  work(dt);
  shed(moved);
  dropBlade(dt);
  wingWork();
  costCyc[2] = cyc() - t0;
  prevValid = true;
  settle();
}

}  // namespace Racer
