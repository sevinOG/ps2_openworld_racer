#include "racer_dozer.hpp"

#include <math.h>

#include "racer_slope.hpp"
#include "racer_terrain.hpp"

namespace Racer {

using Tyra::Vec4;

namespace {

constexpr float kU = Terrain::kUnitsPerMetre;
constexpr float kG = 9.81F;
constexpr float kReliefPa = 450.0e5F;     // hydrostatic drive relief
constexpr float kStandbyPa = 25.0e5F;
constexpr float kDrawbarMaxN = 157000.0F; // tractive effort at the relief (0.8 W)
constexpr float kDrawbarW = 110000.0F;    // engine power reaching the drawbar
constexpr float kFwdMax = 1.80F;          // m/s (6.5 km/h, low range)
constexpr float kRevMax = 2.20F;
constexpr float kAcc = 1.2F, kDec = 4.0F; // m/s^2
constexpr float kPumpLmin = 220.0F;       // two drive pumps
constexpr float kLiftRate = 0.35F;        // m/s
constexpr float kTiltRate = 0.25F;
constexpr float kRipRate = 0.30F;
constexpr float kLiftAreaM2 = 2.0F * 7.09e-3F;  // two 95 mm bores
constexpr float kRipAreaM2 = 2.0F * 1.13e-2F;   // two 120 mm bores
constexpr float kImpReliefPa = 210.0e5F;
// Cutting-face resistance per square metre of face (N/m^2), as the
// excavator's bucket: loose soil 90 kPa, compacted 260, rubble 40, rock
// effectively uncuttable; snow 3 kPa rising with density squared.
constexpr float kSoilKc = 90000.0F, kSoilPackedKc = 260000.0F, kRubbleKc = 40000.0F, kRockKc = 5.0e6F;
// Ripping: tearing resistance per square metre of fracture (shank depth x
// its 1 m share of the width).
constexpr float kRipRockKc = 40000.0F, kRipSoilKc = 15000.0F, kRipRubbleKc = 8000.0F;
// Load sliding on the ground, per newton of its weight.
constexpr float kLoadMu[3] = {0.30F, 0.60F, 0.70F};
constexpr float kLeakPerM = 0.012F;  // of the load, per metre carried, off the ends
constexpr float kOilHeatJK = 300000.0F, kCoolerWK = 900.0F, kTankWK = 70.0F, kThermoOpenC = 50.0F;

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

void Dozer::place(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  trackV[0] = trackV[1] = 0.0F;
  groundV = 0.0F;
  slideV = 0.0F;
  slideLat = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

void Dozer::warp(float px, float pz, float pyaw) {
  x = px;
  z = pz;
  yaw = pyaw;
  trackV[0] = trackV[1] = 0.0F;
  groundV = 0.0F;
  slideV = 0.0F;
  slideLat = 0.0F;
  buildPose();
  seatOnGround(-1.0F);
  buildPose();
  prevValid = false;
}

Vec4 Dozer::trackPoint(float f, float u, float r) const {
  return Vec4(origin.x + (tF.x * f + tU.x * u + tR.x * r) * kU, origin.y + (tF.y * f + tU.y * u + tR.y * r) * kU,
              origin.z + (tF.z * f + tU.z * u + tR.z * r) * kU);
}

Vec4 Dozer::edgePoint(float lat) const { return trackPoint(kBladeF, edgeUpM(lat), lat); }

void Dozer::buildPose() {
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

// The frame rests on the plane through its four track ends. Planted, not
// low-passed: a lagging height sinks the tracks into a rising slope and
// leaves them in the air over a crest. A crest under the middle lifts the
// plane so the belly stays on the snow.
void Dozer::seatOnGround(float dt) {
#ifdef RACER_DOZER_LEGACY_SEAT
  (void)dt;
  SlopeFrame s = slopeTracks(x, z, yaw, 0.5F * kContactM * kU, 0.5F * kGaugeM * kU);
  baseY = s.y;
  pitch = s.pitch;
  roll = s.roll;
#else
  // machine-feel: fitted track plane, followed (see trackSeat).
  SlopeFrame s = slopeTracksFit(x, z, yaw, 0.5F * kContactM * kU, 0.5F * kGaugeM * kU);
  trackSeat(seat, s, dt, baseY, pitch, roll);
#endif
}

void Dozer::packUnderTracks() {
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
// of the blade (and a little over it) resists by its material.
float Dozer::faceResistance() {
  const int kN = 16;
  const float seg = kBladeWM / kN;
  float f = 0.0F;
  rockPenM = 0.0F;
  float gapSum = 0.0F;
  for (int k = 0; k < kN; k++) {
    float lat = -0.5F * kBladeWM + seg * (static_cast<float>(k) + 0.5F);
    Vec4 e = trackPoint(kBladeF + 0.12F, edgeUpM(lat), lat);
    float y0 = e.y, y1 = e.y + 1.2F * kBladeHM * kU;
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
        kc = 3000.0F * rr * rr;
      } else if (sp.mat == Terrain::MatSoil) {
        kc = (sp.flags & 2) ? kSoilPackedKc : ((sp.flags & 1) ? 0.5F * kSoilKc : kSoilKc);
      } else if (sp.mat == Terrain::MatRubble) {
        kc = kRubbleKc;
      } else {
        kc = kRockKc;
        if (t > rockPenM) rockPenM = t;
      }
      f += seg * t * kc;
    }
  }
  edgeGapM = 0.5F * gapSum;
  return f;
}

float Dozer::ripResistance() {
  if (ripD <= 0.02F) return 0.0F;
  float f = 0.0F;
  for (int s = 0; s < kShanks; s++) {
    float lat = (static_cast<float>(s) - 0.5F * (kShanks - 1)) * kShankSpacingM;
    Vec4 tip = trackPoint(kRipF + 0.15F, -ripD, lat);
    Terrain::Column col;
    Terrain::columnAt(Terrain::cellOf(tip.x), Terrain::cellOf(tip.z), &col);
    for (int k = 0; k < col.n; k++) {
      const Terrain::Span& sp = col.s[k];
      float lo = sp.bot > tip.y ? sp.bot : tip.y;
      float hi = sp.top;
      if (hi <= lo) continue;
      float t = (hi - lo) / kU;
      float kc = sp.mat == Terrain::MatRock ? kRipRockKc
                 : sp.mat == Terrain::MatSoil ? kRipSoilKc
                 : sp.mat == Terrain::MatRubble ? kRipRubbleKc : 2000.0F;
      f += kShankSpacingM * t * kc;
    }
  }
  return f;
}

void Dozer::drive(float dt, const DozerInput& in) {
  // Implements (their own small pump; rates only).
  bladeH = clampf(bladeH + clampf(in.lift, -1.0F, 1.0F) * kLiftRate * dt, kLiftMinM, kLiftMaxM);
  tiltM = clampf(tiltM + clampf(in.tilt, -1.0F, 1.0F) * kTiltRate * dt, -kTiltMaxM, kTiltMaxM);
  ripD = clampf(ripD - clampf(in.ripper, -1.0F, 1.0F) * kRipRate * dt, 0.0F, kRipMaxM);

  float cmd[2] = {clampf(in.trackL, -1.0F, 1.0F), clampf(in.trackR, -1.0F, 1.0F)};
  float cm = 0.5F * (cmd[0] + cmd[1]);
  float W = kMassKg * kG;
  float lk = 0.0F;
  fLoadN = 0.0F;
  for (int m = 0; m < 3; m++) {
    float kg = static_cast<float>(loadG[m]) * 0.001F;
    fLoadN += kg * kG * kLoadMu[m];
    lk += kg;
  }
  fCutN = faceResistance();
  fRipN = ripResistance();
  // Grip and rolling: what the tracks stand on.
  float mu = 0.0F, rollK = 0.0F;
  for (int s = 0; s < 2; s++) {
    Vec4 p = trackPoint(0.0F, 0.0F, (s == 0 ? -0.5F : 0.5F) * kGaugeM);
    Terrain::Column col;
    Terrain::columnAt(Terrain::cellOf(p.x), Terrain::cellOf(p.z), &col);
    int ti = col.n > 0 ? col.n - 1 : 0;
    // A thin film of snow (under 0.10 m) on soil: the grousers bite through.
    if (col.n > 1 && col.s[ti].mat == Terrain::MatSnow && col.s[ti].top - col.s[ti].bot < 0.10F * kU &&
        col.s[ti - 1].top >= col.s[ti].bot - 0.001F)
      ti--;
    const Terrain::Span& t = col.s[ti];
    if (t.mat == Terrain::MatSnow) {
      // Grousers shear the snow: about 30 degrees of climb on loose snow.
      mu += (t.flags & 2) ? 0.78F : 0.68F;
      rollK += 0.08F;
    } else if (t.mat == Terrain::MatSoil) {
      mu += (t.flags & 1) ? 0.85F : 0.90F;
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
  // Normal force uses the real slope (pitch and roll), not pitch alone,
  // so a side-slope does not keep a flat-ground's worth of grip.
  float ny = slopeNy(pitch, roll);
  fTracN = mu * W * ny;
  fRollN = rollK * W * ny;
  fGradeN = W * sinf(pitch);
  float fwd = cm > 0.02F ? 1.0F : (cm < -0.02F ? -1.0F : 0.0F);
  if (fwd > 0.0F) {
    fResN = fLoadN + fCutN + fRipN + fRollN + fGradeN;
  } else if (fwd < 0.0F) {
    fResN = fRollN - fGradeN + 0.25F * fRipN;
  } else {
    fResN = 0.0F;
  }
  if (fResN < 0.0F) fResN = 0.0F;
  float avail = kDrawbarMaxN < fTracN ? kDrawbarMaxN : fTracN;
  stalled = false;
  slipping = false;
  float scale = 1.0F;  // ground speed over commanded
  if (fwd != 0.0F && fResN >= avail) {
    scale = 0.0F;
    if (kDrawbarMaxN <= fTracN) stalled = true; else slipping = true;
  } else if (fwd != 0.0F && fResN > 1.0F) {
    float vmax = fwd > 0.0F ? kFwdMax : kRevMax;
    float vp = kDrawbarW / fResN;
    float want = fabsf(cm) * vmax;
    if (vp < want) scale = vp / want;
  }
  float vtop[2];
  for (int s = 0; s < 2; s++) {
    float vmax = cmd[s] >= 0.0F ? kFwdMax : kRevMax;
    vtop[s] = cmd[s] * vmax;
  }
  for (int s = 0; s < 2; s++) {
    float want = vtop[s] * (slipping ? 0.6F : scale);
    trackV[s] = approach(trackV[s], want, (fabsf(want) < fabsf(trackV[s]) ? kDec : kAcc) * dt);
    trackPhase[s] += trackV[s] * dt;
  }
  float gv[2] = {trackV[0], trackV[1]};
  if (slipping) gv[0] = gv[1] = 0.0F;  // spinning in place
  // Steeper than the tracks can hold: the unbalanced part of the weight
  // slides down the fall line, along the heading and off to the side.
  slopeSlideTick(dt, W / kG, fTracN, fGradeN, W * sinf(roll), kDec, slideV, slideLat);
  groundV = 0.5F * (gv[0] + gv[1]) + slideV;
  yaw += (gv[0] - gv[1]) / kGaugeM * dt;
  slopeMove(yaw, groundV, slideLat, dt, x, z);
  travelM += fabsf(groundV) * dt;

  // Pressures. Drive: the push over the relief's share. Blade lift: its
  // weight plus the drag of the load and the face down the moldboard.
  float use = fwd != 0.0F ? (slipping ? fTracN : fResN) : 0.0F;
  driveP = kStandbyPa + (kReliefPa - kStandbyPa) * clampf(use / kDrawbarMaxN, 0.0F, 1.0F);
  float fl = kBladeKg * kG + 0.35F * (fLoadN + (fCutN < 400000.0F ? fCutN : 400000.0F));
  liftP = clampf(fl / kLiftAreaM2, 0.0F, kImpReliefPa);
  ripP = clampf((ripD > 0.02F ? fRipN * 0.5F : 0.0F) / kRipAreaM2 + 15.0e5F, 0.0F, kImpReliefPa);
  reliefLmin = stalled ? kPumpLmin * fabsf(cm) : 0.0F;
  float heat = 3000.0F + (stalled ? kReliefPa * reliefLmin / 60000.0F : 0.1F * driveP * kPumpLmin * fabsf(cm) / 60000.0F);
  heatW = heat;
  float open = clampf((oilC - kThermoOpenC) * 0.1F, 0.0F, 1.0F);
  oilC += (heat - (kTankWK + kCoolerWK * open) * (oilC - ambientC)) / kOilHeatJK * dt;
  (void)lk;
}

// Spread `g` grams of `mat` over the cells of a strip in the frame
// (forward f0..f1, lateral lat0..lat1 metres) at the load's density.
void Dozer::depositStrip(int m, int g, float f0, float f1, float lat0, float lat1, int* placed, bool pile,
                         float wallM) {
  *placed = 0;
  if (g <= 0) return;
  const float st = Terrain::kCellM;
  int nf = static_cast<int>((f1 - f0) / st) + 1;
  int nl = static_cast<int>((lat1 - lat0) / st) + 1;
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
      int put = pile ? Terrain::depositPile(ix, iz, kSlotMat[m], want, dens, wallM)
                     : Terrain::deposit(ix, iz, kSlotMat[m], want, dens);
      *placed += put;
      carry = want - put;
    }
  }
}

// Whatever lies above the edge in the cells it passed this frame goes into
// the load: snow, soil and rubble, in the order they are exposed.
// Forward, those cells sit just behind the edge. Reverse (back-dragging
// with the blade down), they sit just in front: the ground the blade has
// just left, levelled to the edge rather than left as a spike.
void Dozer::cut() {
  cutThisFrameG = 0;
  const float edgeY = edgePoint(0.0F).y;
  if (!prevValid) {
    prevEdgeY = edgeY;
    return;
  }
  float moved = groundV * (1.0F / 60.0F);
  const bool reverse = moved < 0.0F;
  const float dist = reverse ? -moved : moved;
#ifndef RACER_DOZER_LEGACY
  // Standing still (or the tracks spinning), the blade only takes what it
  // presses into on the way down. It used to re-cut the same cells every
  // frame, so whatever slumped back into them went into the load: a stalled
  // blade dug a pit under the machine's nose and fed the windrows from it
  // until one pass had piled a hill.
  const bool lowering = edgeY < prevEdgeY - 0.002F * kU;
  prevEdgeY = edgeY;
  if (dist < 0.002F && !lowering) return;
#endif
  const float st = 0.07F;
  int nr = static_cast<int>(dist / st) + 2;
  int nx = static_cast<int>(kBladeWM / st) + 1;
  for (int a = 0; a < nr; a++) {
    float f = kBladeF + (reverse ? st : -st) * static_cast<float>(a);
    for (int b = 0; b < nx; b++) {
      float lat = -0.5F * kBladeWM + kBladeWM * (static_cast<float>(b) + 0.5F) / nx;
      Vec4 p = trackPoint(f, edgeUpM(lat), lat);
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      for (int k = 0; k < 3; k++) {
        Terrain::Column col;
        Terrain::columnAt(ix, iz, &col);
        if (col.n == 0 || Terrain::columnTop(col) <= p.y) break;
        int m = matSlot(col.s[col.n - 1].mat);
        if (m < 0) break;  // rock: the blade rides on it (face resistance stalls it)
        float vol = 0.0F;
        int g = Terrain::carveAbove(ix, iz, p.y, kSlotMat[m], 1 << 28, &vol);
        if (g <= 0) break;
        addLoad(m, g, vol);
        cutG[m] += g;
        cutThisFrameG += g;
      }
    }
  }
}

// Past the blade's capacity the load spills off both ends; carried, a
// little leaks off the ends every metre.
void Dozer::spill(float dt, float movedM) {
  spillThisFrameG = 0;
  (void)dt;
  int tot = loadTotalG();
  if (tot <= 0 || loadM3 <= 1e-6F) return;
  float outM3 = loadM3 > kBladeCapM3 ? loadM3 - kBladeCapM3 : 0.0F;
  if (movedM > 0.0F) outM3 += loadM3 * kLeakPerM * movedM;
  if (outM3 <= 1e-5F) return;
  float frac = clampf(outM3 / loadM3, 0.0F, 1.0F);
  const float e = 0.5F * kBladeWM;
  for (int m = 0; m < 3; m++) {
    int g = static_cast<int>(static_cast<float>(loadG[m]) * frac);
    if (g <= 0) continue;
    int half = g / 2;
    int pl = 0, pr = 0;
#ifndef RACER_DOZER_LEGACY
    // Windrows: a strip beside each blade end reaching back along the
    // machine, each cell at most 0.15 m over its lowest neighbour (0.30 m
    // stacked 72-degree fins that slumping could not keep up with).
    depositStrip(m, half, kBladeF - 0.85F, kBladeF + 0.25F, -e - 0.95F, -e - 0.05F, &pl, true, 0.15F);
    depositStrip(m, g - half, kBladeF - 0.85F, kBladeF + 0.25F, e + 0.05F, e + 0.95F, &pr, true, 0.15F);
#else
    depositStrip(m, half, kBladeF - 0.45F, kBladeF + 0.35F, -e - 0.85F, -e - 0.05F, &pl, true);
    depositStrip(m, g - half, kBladeF - 0.45F, kBladeF + 0.35F, e + 0.05F, e + 0.85F, &pr, true);
#endif
    int put = pl + pr;
    subLoad(m, put);
    spillThisFrameG += put;
  }
  spilledG += spillThisFrameG;
}

void Dozer::addLoad(int m, int g, float vol) {
  if (g <= 0) return;
  loadG[m] += g;
  loadM3Slot[m] += vol > 0.0F ? vol : static_cast<float>(g) / (loadDens[m] * 1000.0F);
  if (loadM3Slot[m] > 1e-6F) loadDens[m] = clampf(static_cast<float>(loadG[m]) / (loadM3Slot[m] * 1000.0F), 100.0F, 2600.0F);
  loadM3 = loadM3Slot[0] + loadM3Slot[1] + loadM3Slot[2];
}

void Dozer::subLoad(int m, int put) {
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

// Blade lifted clear of the load's footing: the load stays behind as a
// pile in front of where the blade was. Backing with the blade still down
// is a back-drag (cut() grades the path) and must not dump the load into
// the same cells every frame — that stacked skyline spikes.
void Dozer::drop(float dt) {
  dropThisFrameG = 0;
  int tot = loadTotalG();
#ifndef RACER_DOZER_LEGACY
  // The load is laid down once as a heap at repose (startHeap / heapRows).
  // The strip below only takes what the heap could not place (rounding,
  // refused cells). It used to pour the whole load into a 0.8 m strip in
  // front of the edge: up to 2 m of slab, trimmed into a blocky mound.
  // Driving on with the edge above the ground ahead, the load flows under
  // it as a layer that thick (spreading). It used to be dumped as a heap
  // the moment the edge rode 0.30 m high (cresting a bump, climbing out of
  // the cut), and the machine then drove into and over that heap.
  const bool fwd = groundV > 0.05F;
  if (!heapOn && tot > 0 && edgeGapM > 0.30F && !fwd) startHeap();
  if (heapOn) {
    heapRows();
    droppedG += dropThisFrameG;
    return;
  }
  if (fwd) {
    if (tot > 0 && edgeGapM > 0.05F && loadM3 > 1e-5F) {
      float dist = groundV * dt;
      float t = 0.9F * (edgeGapM < 0.6F ? edgeGapM : 0.6F);
      float frac = clampf(t * kBladeWM * dist / loadM3, 0.0F, 1.0F);
      if (loadM3 < 0.05F) frac = 1.0F;
      const float f1 = kBladeF - 0.15F;  // behind the rows cut() takes
      for (int m = 0; m < 3; m++) {
        int g = static_cast<int>(static_cast<float>(loadG[m]) * frac + 0.5F);
        if (g > loadG[m]) g = loadG[m];
        if (g <= 0) continue;
        int put = 0;
        depositStrip(m, g, f1 - dist - 0.1F, f1, -0.5F * kBladeWM, 0.5F * kBladeWM, &put);
        subLoad(m, put);
        dropThisFrameG += put;
      }
      droppedG += dropThisFrameG;
    }
    return;
  }
  tot = loadTotalG();
#endif
  if (tot <= 0) return;
  bool lifted = edgeGapM > 0.30F;
  if (!lifted) return;
  float frac = clampf(3.0F * dt, 0.0F, 1.0F);
  for (int m = 0; m < 3; m++) {
    if (loadG[m] <= 0) continue;
    int g = static_cast<int>(static_cast<float>(loadG[m]) * frac) + 3000;
    if (g > loadG[m]) g = loadG[m];
    int put = 0;
    depositStrip(m, g, kBladeF + 0.05F, kBladeF + 0.85F, -0.5F * kBladeWM, 0.5F * kBladeWM, &put);
    subLoad(m, put);
    dropThisFrameG += put;
  }
  droppedG += dropThisFrameG;
}

// The heap a lifted blade leaves: a ridge across the blade's middle (60% of
// its width) with conical ends, every face at a little under the load's
// repose, holding the load's loose volume; its back toe at the edge. Shape
// and place are frozen when the drop starts.
void Dozer::startHeap() {
  static const float kRepose[3] = {0.53F, 0.70F, 0.78F};
  float v = 0.0F, sv = 0.0F;
  for (int m = 0; m < 3; m++) {
    float vm = static_cast<float>(loadG[m]) / (loadDens[m] * 1000.0F);
    v += vm;
    sv += vm * kRepose[m];
  }
  if (v < 0.02F) return;  // a few shovels: the strip takes them
  heapS = 0.85F * sv / v;
  heapLc = 0.30F * kBladeWM;
  float lo = 0.0F, hi = 3.0F;
  for (int i = 0; i < 24; i++) {
    float h = 0.5F * (lo + hi);
    float vh = 2.0F * heapLc * h * h / heapS + 1.0471976F * h * h * h / (heapS * heapS);
    if (vh < v) lo = h; else hi = h;
  }
  heapH = hi;
  heapVol = v;
  float r = heapH / heapS;
  Vec4 c = trackPoint(kBladeF + 0.05F + r, 0.0F, 0.0F);
  heapCx = c.x;
  heapCz = c.z;
  heapFx = sinf(yaw);
  heapFz = cosf(yaw);
  float ex = (fabsf(heapFx) * r + fabsf(heapFz) * (heapLc + r)) * kU;
  float ez = (fabsf(heapFz) * r + fabsf(heapFx) * (heapLc + r)) * kU;
  heapBox[0] = Terrain::cellOf(heapCx - ex) - 1;
  heapBox[1] = Terrain::cellOf(heapCz - ez) - 1;
  heapBox[2] = Terrain::cellOf(heapCx + ex) + 1;
  heapBox[3] = Terrain::cellOf(heapCz + ez) + 1;
  for (int m = 0; m < 3; m++) {
    heapG[m] = loadG[m];
    heapAcc[m] = 0.0F;
  }
  heapRow = heapBox[1];
  heapOn = true;
}

// A band of the heap's rows per frame: each cell gets its share of every
// material (rubble, soil, then snow on top); grams a cell refuses carry on.
void Dozer::heapRows() {
  const int kRows = 4;
  int z1 = heapRow + kRows - 1;
  if (z1 > heapBox[3]) z1 = heapBox[3];
  const float rx = heapFz, rz = -heapFx;
  const float inv = 1.0F / kU;
  for (int iz = heapRow; iz <= z1; iz++) {
    float wz = Terrain::cellCentre(iz) - heapCz;
    for (int ix = heapBox[0]; ix <= heapBox[2]; ix++) {
      float wx = Terrain::cellCentre(ix) - heapCx;
      float f = (wx * heapFx + wz * heapFz) * inv;
      float l = fabsf((wx * rx + wz * rz) * inv) - heapLc;
      if (l < 0.0F) l = 0.0F;
      float h = heapH - heapS * sqrtf(f * f + l * l);
      if (h <= 0.0F) continue;
      float share = h * Terrain::kCellAreaM2 / heapVol;
      for (int k = 2; k >= 0; k--) {
        if (heapG[k] <= 0 || loadG[k] <= 0) continue;
        heapAcc[k] += static_cast<float>(heapG[k]) * share;
        int g = static_cast<int>(heapAcc[k]);
        if (g > loadG[k]) g = loadG[k];
        if (g <= 0) continue;
        unsigned short dens = static_cast<unsigned short>(loadDens[k] + 0.5F);
        int put = Terrain::deposit(ix, iz, kSlotMat[k], g, dens);
        heapAcc[k] -= static_cast<float>(put);
        subLoad(k, put);
        dropThisFrameG += put;
      }
    }
  }
  heapRow = z1 + 1;
  if (heapRow > heapBox[3]) heapOn = false;
}

// Each shank tears a 1 m share of the width, deepest at the shank and
// 0.25 m shallower midway to the next (the fracture's V).
void Dozer::ripCells() {
  ripThisFrameG = 0;
  if (ripD <= 0.02F || !prevValid) return;
  float moved = groundV * (1.0F / 60.0F);
  if (moved <= 0.0F) return;
  const float st = 0.08F;
  int nr = static_cast<int>(moved / st) + 2;
  for (int s = 0; s < kShanks; s++) {
    float lat0 = (static_cast<float>(s) - 0.5F * (kShanks - 1)) * kShankSpacingM;
    for (int a = 0; a < nr; a++) {
      float f = kRipF - st * static_cast<float>(a);
      for (int j = 0; j < 13; j++) {
        float e = -0.5F * kShankSpacingM + kShankSpacingM * (static_cast<float>(j) + 0.5F) / 13.0F;
        float d = ripD - 0.5F * fabsf(e);
        if (d <= 0.0F) continue;
        Vec4 p = trackPoint(f, -d, lat0 + e);
        ripThisFrameG += Terrain::rip(Terrain::cellOf(p.x), Terrain::cellOf(p.z), p.y);
      }
    }
  }
  rippedG += ripThisFrameG;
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
void Dozer::settle() {
  bool active = cutThisFrameG > 0 || spillThisFrameG > 0 || dropThisFrameG > 0 || ripThisFrameG > 0;
  if (active) {
    float xs[4], zs[4];
#ifndef RACER_DOZER_LEGACY
    const float hw = 0.5F * kBladeWM + 1.0F;  // the windrow strips reach 0.95 m past the ends
    const float fr[2] = {kBladeF - 0.9F, kBladeF + 1.2F};
#else
    const float hw = 0.5F * kBladeWM + 0.7F;
    const float fr[2] = {kBladeF - 0.6F, kBladeF + 1.2F};
#endif
    for (int i = 0; i < 4; i++) {
      Vec4 p = trackPoint(fr[i & 1], 0.0F, (i >> 1) ? hw : -hw);
      xs[i] = p.x;
      zs[i] = p.z;
    }
    if (ripThisFrameG > 0) {
      Vec4 p = trackPoint(kRipF, 0.0F, 0.0F);
      xs[0] = xs[0] < p.x ? xs[0] : p.x;
      zs[0] = zs[0] < p.z ? zs[0] : p.z;
      xs[3] = xs[3] > p.x ? xs[3] : p.x;
      zs[3] = zs[3] > p.z ? zs[3] : p.z;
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
    growBox(sPass, &sPassValid, Terrain::cellOf(x0) - 2, Terrain::cellOf(z0) - 2, Terrain::cellOf(x1) + 2,
            Terrain::cellOf(z1) + 2);
    relaxFrames = 900;
  }
  if (dropThisFrameG > 0 && heapH > 0.0F) {
    growBox(sBox, &sValid, heapBox[0] - 2, heapBox[1] - 2, heapBox[2] + 2, heapBox[3] + 2);
    growBox(sPass, &sPassValid, heapBox[0] - 2, heapBox[1] - 2, heapBox[2] + 2, heapBox[3] + 2);
  }
  sIdle = active ? 0 : sIdle + 1;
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
#ifndef RACER_DOZER_LEGACY
      // dozer-perf: once the blade has been idle for 0.5 s, ridge cracks that
      // (the track ridges that crack behind the machine as it drives away)
      // no longer grow or restart the pass-wide slump,
      // which otherwise ran on every frame for the rest of the drive and kept
      // the ground meshes rebuilding. While the blade works or has just
      // stopped, cracks feed the slump as before.
      const bool feedSlump = sIdle < 30;
#else
      const bool feedSlump = true;
#endif
      if (feedSlump) {
        growBox(sBox, &sValid, box[0] - 3, box[1] - 3, box[2] + 3, box[3] + 3);
        growBox(sPass, &sPassValid, box[0] - 3, box[1] - 3, box[2] + 3, box[3] + 3);
        relaxFrames = 900;
      }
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
#ifndef RACER_DOZER_LEGACY
      if (sAccValid) {
        if (!active) {
          sBox[0] = sAcc[0] - 2; sBox[1] = sAcc[1] - 2; sBox[2] = sAcc[2] + 2; sBox[3] = sAcc[3] + 2;
          if (relaxFrames < 300 && sIdle < 1350) relaxFrames = 300;  // dozer-perf: still moving: keep going (22.5 s cap, was 60 s)
        }
        sOnPass = false;
      } else if (!active) {
        if (!sOnPass && sPassValid) {
          // The shrunken box is at rest: check the whole pass once more.
          for (int i = 0; i < 4; i++) sBox[i] = sPass[i];
          sOnPass = true;
          if (relaxFrames < 300 && sIdle < 1350) relaxFrames = 300;  // dozer-perf: 22.5 s cap (was 60 s)
        } else {
          sValid = false;
          sPassValid = false;
          sOnPass = false;
          relaxFrames = 0;
        }
      }
      // The next sweep starts at the top of the (new) box. relaxRow sat one
      // past the old box's end, which after a shrink is often still inside
      // the new one: that "sweep" was the last row or two, found nothing
      // moving and ended the slump with most of the pass still unsettled.
      relaxRow = sBox[1];
#else
      if (sAccValid) {
        if (!active) {
          sBox[0] = sAcc[0] - 2; sBox[1] = sAcc[1] - 2; sBox[2] = sAcc[2] + 2; sBox[3] = sAcc[3] + 2;
        }
      } else if (!active) {
        sValid = false;
        relaxFrames = 0;
      }
#endif
      sAccValid = false;
    }
    int w = sBox[2] - sBox[0] + 1;
    if (cr < 1000u) cr = 1000u;
    int band = static_cast<int>(static_cast<float>(relaxBand) * 300000.0F / static_cast<float>(cr));
    if (band > relaxBand + 1 + relaxBand / 4) band = relaxBand + 1 + relaxBand / 4;  // grow slowly, shrink at once
    int maxBand = 300 / (w > 1 ? w : 1);  // a sweep that moves every cell must still fit (600 gave a 9.4 ms slump peak in the 1800 s run once M14 slump moved trimmed deposits too)
    relaxBand = band < 1 ? 1 : (band > maxBand ? maxBand : band);
    if (relaxBand < 1) relaxBand = 1;
  }
  costCyc[3] = cyc() - t0;
  relaxHeavy = costCyc[3] > 294912u;
}

void Dozer::update(float dt, const DozerInput& in) {
  unsigned int t0 = cyc();
  drive(dt, in);
  costCyc[0] = cyc() - t0;

  t0 = cyc();
  bool moving = fabsf(trackV[0]) > 0.005F || fabsf(trackV[1]) > 0.005F;
  Terrain::setSimCenter(x, z);
  if (moving || !prevValid) packUnderTracks();
  buildPose();
  seatOnGround(dt);
  buildPose();
  costCyc[1] = cyc() - t0;

  Vec4 bc = trackPoint(kBladeF, 0.0F, 0.0F);
  Terrain::prefetch(bc.x, bc.z, 3.0F);
  Terrain::prefetch(x, z, 5.0F);
  t0 = cyc();
  float moved = groundV > 0.0F ? groundV * dt : 0.0F;
  cut();
  spill(dt, moved);
  drop(dt);
  ripCells();
  costCyc[2] = cyc() - t0;
  prevValid = true;
  settle();
}

}  // namespace Racer
