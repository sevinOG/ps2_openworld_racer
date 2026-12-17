// RacerGame side of the crawler dozer (plan M8): getting in and out, its pad
// mapping, its camera, its line drawing, and the RACER_TEST_DOZER script
// (a 20 m pass cut to 1 m below the surface, snow then dirt, through a rock
// bench that stalls the blade until the ripper turns it to rubble; an
// overload stall; and a second slot beside the first that leaves a thin
// ridge, which cracks and slumps).
#include <math.h>

#include "racer_game.hpp"
#include "racer_rigs.hpp"
#ifdef RACER_TEST_HILL
#include "racer_hilltest.hpp"
#endif
#include "racer_solidkit.hpp"
#include "racer_terrain.hpp"
#if defined(RACER_LOADER_TEST) || defined(RACER_TEST_DOZER) || defined(RACER_TEST_BACKDRAG)
#include <stdio.h>
#endif

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kDzU = Terrain::kUnitsPerMetre;
float clampD(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

Vec4 RacerGame::dozerDoorPoint() const {
  Vec4 p = dozer.trackPoint(-0.3F, 0.0F, -1.75F);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearDozer() const {
  Vec4 d = dozerDoorPoint();
  float dx = playerPos.x - d.x, dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < 2.6F * 2.6F) return true;
  dx = playerPos.x - dozer.x;
  dz = playerPos.z - dozer.z;
  return dx * dx + dz * dz < 3.2F * 3.2F;
}

void RacerGame::enterDozer() {
  inDozer = true;
  dozer.trackV[0] = dozer.trackV[1] = 0.0F;
  camYaw = dozer.yaw;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitDozer() {
  playerPos = dozerDoorPoint();
  playerVelY = 0.0F;
  playerYaw = dozer.yaw;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  inDozer = false;
  dozer.trackV[0] = dozer.trackV[1] = 0.0F;
}

void RacerGame::updateInDozer(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  DozerInput in{};
#ifdef RACER_TEST_DOZER
  testDozerInput(dt, &in);
#else
  // Left stick drives (forward / back, left / right steers the tracks),
  // right stick runs the blade (forward lowers, back raises; left / right
  // tilts), L1 raises and L2 lowers the ripper.
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  float v = -analog(l.v), s = analog(l.h);
  in.trackL = clampD(v + s, -1.0F, 1.0F);
  in.trackR = clampD(v - s, -1.0F, 1.0F);
  in.lift = analog(r.v);
  in.tilt = analog(r.h);
  in.ripper = (held.L1 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
#endif
#ifdef RACER_TEST_VIEWS
  if (viewsDozerOn) in = viewsDozerIn;
#endif
#ifdef RACER_TEST_SELFCLIP
  if (scOn) in = scDz;
#endif
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) {
      dozer.place(hx, hz, hyaw * 0.017453292F);
      dozer.bladeH = Dozer::kLiftMaxM;
    }
  }
  in.trackL = in.trackR = 1.0F;
#endif
  dozer.update(dt, in);
#ifdef RACER_TEST_HILL
  {
    const float kU = Terrain::kUnitsPerMetre;
    float sx = cosf(dozer.yaw), sz = -sinf(dozer.yaw), d = 2.2F * kU;
    float ref = 0.5F * (Terrain::heightAt(dozer.x + sx * d, dozer.z + sz * d) + Terrain::heightAt(dozer.x - sx * d, dozer.z - sz * d));
    hillSink((ref - dozer.baseY) / kU);
  }
  hillPitch(dozer.pitch, dt);
  hillRecord("DOZER", dozer.x, dozer.baseY, dozer.z, dozer.groundV,
             hillPlaneClear(dozer.x, dozer.baseY, dozer.z, dozer.yaw, dozer.pitch, dozer.roll,
                            0.5F * Dozer::kContactM * Terrain::kUnitsPerMetre,
                            0.5F * Dozer::kGaugeM * Terrain::kUnitsPerMetre),
             dt);
#endif
  if (dozer.relaxHeavy) ground.holdDetail();
#ifdef RACER_LOADER_TEST
  for (int i = 0; i < 4; i++) {
    float m = static_cast<float>(dozer.costCyc[i]) * 1000.0F / 294912000.0F;
    if (m > testLoaderMs[i]) testLoaderMs[i] = m;
  }
#endif
}

void RacerGame::updateDozerCamera(float dt) {
  const Dozer& D = dozer;
  if (firstPerson) {
    // C1: eye at the cab roof line, pitched less down, so the blade sits in
    // the lower third and the ground ahead of it is visible.
    Vec4 eye = D.trackPoint(-0.3F, 2.85F, 0.0F);
    float pitch = -0.08F;
    float cp = cosf(pitch);
    camPos = eye;
    camLook = Vec4(eye.x + sinf(D.yaw) * cp * 4.0F, eye.y + sinf(pitch) * 4.0F, eye.z + cosf(D.yaw) * cp * 4.0F);
    camYaw = D.yaw;
    return;
  }
#ifdef RACER_TERRAIN_AWAY
  if (scoopClock > 40.0F) {
    // Look at the worked lane from behind the retreating dozer.
    camLook = Vec4(dzStartX, Terrain::heightAt(dzStartX, dzStartZ), dzStartZ);
    float dx = dozer.x - dzStartX, dz = dozer.z - dzStartZ;
    float d = sqrtf(dx * dx + dz * dz);
    if (d < 1.0F) d = 1.0F;
#ifdef RACER_TERRAIN_FP
    camPos = Vec4(dozer.x - dx / d * 3.0F, Terrain::heightAt(dozer.x, dozer.z) + 4.5F, dozer.z - dz / d * 3.0F);
#else
    camPos = Vec4(dozer.x + dx / d * 6.0F, Terrain::heightAt(dozer.x, dozer.z) + 10.0F, dozer.z + dz / d * 6.0F);
#endif
    static float sLast = -1.0F;
    if (scoopClock - sLast > 1.0F) {
      sLast = scoopClock;
      printf("AWAY t=%.1f dist=%.1f dozer %.1f %.1f site %.1f %.1f\n", scoopClock, d, dozer.x, dozer.z, dzStartX, dzStartZ);
    }
    return;
  }
#endif
#if defined(RACER_TEST_DOZER) && !defined(RACER_TEST_DOZERPASS)
  {
    if (testCamOverride) {
      camPos = testCamPos;
      camLook = testCamLook;
      return;
    }
    // Off the left rear, high, looking down the pass ahead of the blade.
    Vec4 look = D.trackPoint(D.kBladeF + 1.5F, 0.3F, 0.0F);
    Vec4 want = look + D.tR * -8.5F + D.tF * -9.0F;
    want.y = look.y + 9.5F;
    if (!testCamInit) {
      camPos = want;
      testCamInit = true;
    }
    camPos += (want - camPos) * (1.0F - expf(-2.0F * dt));
    camLook = look;
    keepDozerOutOfNearClip();
    return;
  }
#endif
  float d = D.yaw - camYaw;
  while (d > 3.14159265F) d -= 6.2831853F;
  while (d < -3.14159265F) d += 6.2831853F;
  camYaw += d * (1.0F - expf(-5.0F * dt));
  const float dist = 15.0F;
  Vec4 target = D.trackPoint(0.0F, 1.6F, 0.0F);
  Vec4 desired(target.x - sinf(camYaw) * dist, target.y + 6.5F, target.z - cosf(camYaw) * dist);
  camPos += (desired - camPos) * (1.0F - expf(-5.0F * dt));
  Vec4 ahead = D.trackPoint(D.kBladeF + 1.0F, 0.6F, 0.0F);
  camLook = ahead;
  keepDozerOutOfNearClip();
}

void RacerGame::keepDozerOutOfNearClip() {
  const Dozer& D = dozer;
  const float kMinCam = 11.5F;
  Vec4 pts[5] = {D.trackPoint(0.0F, 2.6F, 0.0F), D.edgePoint(-1.6F), D.edgePoint(1.6F),
                 D.trackPoint(D.kRipF, 0.5F, 0.0F), D.trackPoint(1.6F, 0.0F, 0.0F)};
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < 5; i++) {
      Vec4 dd = camPos - pts[i];
      float len = sqrtf(dd.x * dd.x + dd.y * dd.y + dd.z * dd.z);
      if (len >= kMinCam || len < 1e-3F) continue;
      float k = kMinCam / len;
      camPos = Vec4(pts[i].x + dd.x * k, pts[i].y + dd.y * k, pts[i].z + dd.z * k);
    }
  }
}

#ifndef RACER_DOZER_WIRE
// M17: rounded solid dozer (Solid kit). -DRACER_DOZER_WIRE keeps lines.
void RacerGame::drawDozerSolid() {
  using namespace Solid;
  const Dozer& D = dozer;
  const Color yellow(236.0F, 172.0F, 28.0F), yellowD(196.0F, 138.0F, 22.0F);
  const Color dark(70.0F, 68.0F, 78.0F), black(34.0F, 34.0F, 40.0F);
  const Color steel(176.0F, 176.0F, 186.0F), chrome(222.0F, 226.0F, 236.0F);
  const Color glass(92.0F, 128.0F, 160.0F), lipC(150.0F, 150.0F, 160.0F);
  const Color snowC(246.0F, 250.0F, 255.0F), dirtC(150.0F, 110.0F, 70.0F), rubC(150.0F, 144.0F, 140.0F);
  setLowDetail(!inDozer && isFar(D.origin, 26.0F));
  Key key;
  key.add(D.origin); key.add(D.tF); key.add(D.tU); key.add(D.tR);
  key.add(D.edgeUpM(-1.0F)); key.add(D.edgeUpM(1.0F)); key.add(D.ripD);
  key.add(D.trackPhase[0]); key.add(D.trackPhase[1]); key.add(D.fill());
  key.add(static_cast<float>(D.loadG[0])); key.add(static_cast<float>(D.loadG[1])); key.add(static_cast<float>(D.loadG[2]));
  key.add(lowDetail() ? 1.0F : 0.0F); key.add(inDozer && firstPerson ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheDozer, key.v, key.n)) {
  Frame F;
  F.set(D.origin, D.tF, D.tU, D.tR, Terrain::kUnitsPerMetre);
  const float k = Terrain::kUnitsPerMetre;
  auto TP = [&](float f, float u, float r) { return F.p(f, u, r); };
  shadow(F, 2.6F, 1.7F);
  const float hl = 0.5F * Dozer::kTrackLenM, th = Dozer::kTrackHM;
  for (int s = -1; s <= 1; s += 2) {
    float cx = 0.5F * Dozer::kGaugeM * static_cast<float>(s);
    float r0 = cx - 0.5F * Dozer::kShoeM, r1 = cx + 0.5F * Dozer::kShoeM;
    track(F, hl - 0.5F * th, 0.5F * th, th, r0, r1, D.trackPhase[s < 0 ? 0 : 1], black, steel);
    if (!lowDetail()) {
      // burn/realism: bottom rollers and a carrier roller on the outer face.
      float ro = (s > 0 ? r1 : r0) + 0.012F * static_cast<float>(s);
      for (int q = 0; q < 6; q++) {
        float fr = q < 5 ? -0.95F + 0.475F * static_cast<float>(q) : 0.0F;
        float ur = q < 5 ? 0.17F : th - 0.14F;
        float rr = q < 5 ? 0.11F : 0.07F;
        V3 ctr = TP(fr, ur, ro);
        for (int e = 0; e < 6; e++) {
          float c0, s0, c1, s1;
          circ(6, e, &c0, &s0);
          circ(6, e + 1, &c1, &s1);
          tri(Body, ctr, TP(fr + rr * c0, ur + rr * s0, ro), TP(fr + rr * c1, ur + rr * s1, ro), dark);
        }
      }
    }
  }
  // Engine hood (rounded nose), cab and ROPS behind.
  // burn/realism: hood stepping down to a radiator guard with a grille,
  // side louvres, lift-ram lugs on the guard sides.
  cbox(F, -0.9F, 1.6F, 0.75F, 1.30F, -0.75F, 0.75F, 0.08F, yellow, true);
  {
    const float hf[5] = {-0.9F, 1.62F, 1.62F, 1.40F, -0.9F};
    const float hu[5] = {1.28F, 1.28F, 1.62F, 1.72F, 1.78F};
    extrude(F, hf, hu, 5, -0.70F, 0.70F, 0.07F, yellow);
  }
  quad(Body, TP(1.625F, 0.85F, -0.55F), TP(1.625F, 0.85F, 0.55F), TP(1.625F, 1.58F, 0.55F), TP(1.625F, 1.58F, -0.55F), black);
  for (int g = 0; g < 4; g++) {
    float u0 = 0.95F + 0.16F * static_cast<float>(g);
    quad(Body, TP(1.632F, u0, -0.55F), TP(1.632F, u0, 0.55F), TP(1.632F, u0 + 0.04F, 0.55F), TP(1.632F, u0 + 0.04F, -0.55F), dark);
  }
  for (int s = -1; s <= 1; s += 2) {
    for (int g = 0; g < 3; g++) {
      float f0 = -0.4F + 0.35F * static_cast<float>(g);
      quad(Body, TP(f0, 1.38F, 0.705F * s), TP(f0 + 0.25F, 1.38F, 0.705F * s), TP(f0 + 0.25F, 1.62F, 0.705F * s),
           TP(f0, 1.62F, 0.705F * s), dark);
    }
    cbox(F, 1.15F, 1.45F, 1.30F, 1.62F, s > 0 ? 0.70F : -0.88F, s > 0 ? 0.88F : -0.70F, 0.0F, yellowD);
  }
  cbox(F, -1.5F, -0.2F, 0.75F, 1.85F, -0.85F, 0.85F, 0.10F, yellow, true);
  if (!(inDozer && firstPerson)) cabin(F, -1.45F, -0.25F, 1.85F, 2.85F, -0.80F, 0.80F, dark, glass, 2.0F);
  prism(TP(1.2F, 1.75F, 0.3F), TP(1.2F, 2.3F, 0.3F), 0.06F, k, 6, F.f, black, false, true);  // exhaust
  // Blade: curved moldboard across the (tilted) edge, push arms, lift rams.
  const float hw = 0.5F * Dozer::kBladeWM, bF = Dozer::kBladeF;
  V3 e0 = TP(bF, D.edgeUpM(-hw), -hw), e1 = TP(bF, D.edgeUpM(hw), hw);
  Frame B;
  B.set((e0 + e1) * 0.5F, F.f, F.u, unit(e1 - e0), k);
  {
    const float bf[4] = {0.0F, -0.25F, -0.30F, -0.05F};
    const float bu[4] = {0.0F, 0.45F, 0.95F, Dozer::kBladeHM};
    openShell(B, bf, bu, 4, -hw, hw, yellow, lipC);
  }
  for (int s = -1; s <= 1; s += 2) {
    float lat = 1.2F * static_cast<float>(s);
    prism(TP(0.2F, 0.45F, lat), B.p(-0.35F, 0.3F, lat), 0.09F, k, 6, F.u, yellowD);  // push arm
    ramL(TP(Rig::Dozer::kLiftBaseF, Rig::Dozer::kLiftBaseU, Rig::Dozer::kLiftBaseR * s),
         B.p(Rig::Dozer::kLiftRodF, Rig::Dozer::kLiftRodU, Rig::Dozer::kLiftRodR * s), 0.07F, k, Rig::Dozer::kLiftBarrel,
         dark, chrome);
    cbox(B, -0.40F, -0.315F, 0.90F, 1.10F, Rig::Dozer::kLiftRodR * s - 0.09F, Rig::Dozer::kLiftRodR * s + 0.09F, 0.0F,
         yellowD);  // ram lug on the blade
  }
  // Tilt ram (right side): push arm to the blade's upper back corner; braces.
  ramP(TP(0.75F, 0.62F, 1.2F), B.p(-0.30F, 1.20F, 1.25F), 0.06F, k, 0.75F, dark, chrome);
  beam(TP(0.75F, 0.50F, -1.2F), B.p(-0.30F, 1.20F, -1.25F), 0.05F, k, yellowD);
  // Ripper: beam and shanks.
  float rd = D.ripD;
  prism(TP(-hl, 0.9F, -1.1F), TP(-hl, 0.9F, 1.1F), 0.08F, k, 6, F.u, yellowD);
  for (int i = 0; i < Dozer::kShanks; i++) {
    float lat = (static_cast<float>(i) - 0.5F * (Dozer::kShanks - 1)) * Dozer::kShankSpacingM;
    V3 top = TP(-hl - 0.2F, 0.95F, lat);
    V3 tip = TP(Dozer::kRipF, -rd, lat);
    beam(TP(-hl, 0.9F, lat), top, 0.06F, k, yellowD);
    beam(top, tip, 0.05F, k, steel);
    beam(tip, TP(Dozer::kRipF + 0.18F, -rd + 0.05F, lat), 0.04F, k, lipC);
  }
  float f = D.fill();
  if (f > 0.01F) {
    float hgt = clampD(f, 0.0F, 1.2F) * 1.2F;
    const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
    const float lf[3] = {0.05F, 0.05F, 0.9F * hgt + 0.1F};
    const float lu[3] = {0.0F, hgt, 0.0F};
    Frame L;
    L.set(B.o, F.f, F.u, B.r, k);
    for (int i = 0; i < 2; i++) {
      float la = -hw + 0.2F + (2.0F * hw - 0.4F) * static_cast<float>(i);
      tri(Body, L.p(lf[0], lu[0], la), L.p(lf[1], lu[1] * 0.5F, la), L.p(lf[2] * 0.7F, lu[2], la), lc);
    }
    quad(Body, L.p(lf[1], hgt, -0.3F), L.p(lf[2], 0.0F, -hw + 0.2F), L.p(lf[2], 0.0F, hw - 0.2F), L.p(lf[1], hgt, 0.3F), lc);
    quad(Body, L.p(lf[1], hgt, -0.3F), L.p(lf[1], 0.5F * hgt, -hw + 0.2F), L.p(lf[2], 0.0F, -hw + 0.2F), L.p(lf[1], hgt, -0.3F), lc);
    quad(Body, L.p(lf[1], hgt, 0.3F), L.p(lf[1], 0.5F * hgt, hw - 0.2F), L.p(lf[2], 0.0F, hw - 0.2F), L.p(lf[1], hgt, 0.3F), lc);
  }
  cacheEnd(kCacheDozer);
  }
  setLowDetail(false);
  if (!inDozer && !inExcav && !inLoader && !inCar && !atBench && nearDozer()) doorHint(dozerDoorPoint());
}
#endif

void RacerGame::drawDozer() {
  // M14: a parked machine wholly outside the view cone is skipped.
  if (!inDozer && !machineInView(dozer.origin, 8.0F, nullptr)) return;
  const Dozer& D = dozer;
#ifndef RACER_DOZER_WIRE
  drawDozerSolid();
  return;
#endif
  Color yellow(250.0F, 186.0F, 30.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color track(60.0F, 60.0F, 72.0F);
  Color steel(170.0F, 168.0F, 182.0F);
  Color lipC(255.0F, 120.0F, 60.0F);
  Color snowC(246.0F, 250.0F, 255.0F);
  Color dirtC(150.0F, 110.0F, 70.0F);
  Color rubC(150.0F, 144.0F, 140.0F);
  auto TP = [&](float f, float u, float r) { return D.trackPoint(f, u, r); };
  auto box = [&](float f0, float f1, float u0, float u1, float r0, float r1, const Color& c) {
    Vec4 v[8];
    int n = 0;
    for (int yi = 0; yi < 2; yi++)
      for (int zi = 0; zi < 2; zi++)
        for (int xi = 0; xi < 2; xi++) v[n++] = TP(zi ? f1 : f0, yi ? u1 : u0, xi ? r1 : r0);
    static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
                                 {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(v[e[k][0]], v[e[k][1]], c);
  };
  // Tracks (elevated sprocket: a triangle-ish outline), grousers moving.
  const float hl = 0.5F * Dozer::kTrackLenM, hc = 0.5F * Dozer::kContactM, th = Dozer::kTrackHM;
  for (int s = -1; s <= 1; s += 2) {
    float cx = 0.5F * Dozer::kGaugeM * static_cast<float>(s);
    float r0 = cx - 0.5F * Dozer::kShoeM, r1 = cx + 0.5F * Dozer::kShoeM;
    for (int w = 0; w < 2; w++) {
      float rr = w ? r1 : r0;
      Vec4 o[6] = {TP(-hc, 0.0F, rr), TP(hc, 0.0F, rr), TP(hl, 0.3F * th, rr),
                   TP(hl - 0.3F, th, rr), TP(-hl + 0.6F, 1.25F * th, rr), TP(-hl, 0.3F * th, rr)};
      for (int k = 0; k < 6; k++) line(o[k], o[(k + 1) % 6], track);
    }
    line(TP(hl, 0.3F * th, r0), TP(hl, 0.3F * th, r1), track);
    line(TP(-hl, 0.3F * th, r0), TP(-hl, 0.3F * th, r1), track);
    const float pitchM = 0.20F;
    float ph = D.trackPhase[s < 0 ? 0 : 1];
    float off = ph - floorf(ph / pitchM) * pitchM;
    for (float f = -hc + off; f <= hc; f += pitchM) line(TP(-f, 0.0F, r0), TP(-f, 0.0F, r1), dark);
  }
  // Body: engine hood ahead, cab behind, ROPS.
  box(-0.9F, 1.6F, 0.75F, 1.75F, -0.75F, 0.75F, yellow);
  box(-1.5F, -0.2F, 0.75F, 2.85F, -0.85F, 0.85F, yellow);
  line(TP(-0.2F, 1.9F, -0.85F), TP(-0.2F, 2.7F, 0.85F), dark);
  line(TP(-0.2F, 1.9F, 0.85F), TP(-0.2F, 2.7F, -0.85F), dark);
  line(TP(1.2F, 1.75F, 0.3F), TP(1.2F, 2.3F, 0.3F), steel);  // exhaust
  // Blade: edge, moldboard top (curved back), ends; push arms and lift rams.
  const float hw = 0.5F * Dozer::kBladeWM;
  const float bF = Dozer::kBladeF;
  auto BP = [&](float back, float up, float lat) { return TP(bF - back, D.edgeUpM(lat) + up, lat); };
  Vec4 e0 = BP(0.0F, 0.0F, -hw), e1 = BP(0.0F, 0.0F, hw);
  line(e0, e1, lipC);
  const float prof[4][2] = {{0.0F, 0.0F}, {0.25F, 0.45F}, {0.30F, 0.95F}, {0.05F, Dozer::kBladeHM}};
  for (int k = 0; k < 3; k++) {
    line(BP(prof[k][0], prof[k][1], -hw), BP(prof[k + 1][0], prof[k + 1][1], -hw), yellow);
    line(BP(prof[k][0], prof[k][1], hw), BP(prof[k + 1][0], prof[k + 1][1], hw), yellow);
  }
  line(BP(prof[3][0], prof[3][1], -hw), BP(prof[3][0], prof[3][1], hw), yellow);
  line(BP(prof[2][0], prof[2][1], -hw), BP(prof[2][0], prof[2][1], hw), yellow);
  for (int s = -1; s <= 1; s += 2) {
    float lat = 1.2F * static_cast<float>(s);
    line(TP(0.2F, 0.45F, lat), BP(0.35F, 0.3F, lat), dark);           // push arm
    Vec4 base = TP(1.3F, 1.5F, 0.55F * static_cast<float>(s));
    Vec4 rod = BP(0.30F, 1.0F, 0.9F * static_cast<float>(s));
    Vec4 mid(base.x + (rod.x - base.x) * 0.55F, base.y + (rod.y - base.y) * 0.55F, base.z + (rod.z - base.z) * 0.55F);
    line(base, mid, dark);
    line(mid, rod, steel);
  }
  // Ripper: beam and three shanks.
  float rd = D.ripD;
  line(TP(-hl, 0.9F, -1.1F), TP(-hl, 0.9F, 1.1F), yellow);
  for (int k = 0; k < Dozer::kShanks; k++) {
    float lat = (static_cast<float>(k) - 0.5F * (Dozer::kShanks - 1)) * Dozer::kShankSpacingM;
    Vec4 top = TP(-hl - 0.2F, 0.95F, lat);
    Vec4 tip = TP(Dozer::kRipF, -rd, lat);
    line(TP(-hl, 0.9F, lat), top, yellow);
    line(top, tip, steel);
    line(tip, TP(Dozer::kRipF + 0.18F, -rd + 0.05F, lat), lipC);
  }
  // The load: a heap ahead of the blade, its height from the fill.
  float f = D.fill();
  if (f > 0.01F) {
    float hgt = clampD(f, 0.0F, 1.2F) * 1.2F;
    const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
    for (int k = 0; k <= 4; k++) {
      float lat = -hw + 0.2F + (2.0F * hw - 0.4F) * static_cast<float>(k) / 4.0F;
      float hk = hgt * (1.0F - 0.5F * fabsf(lat) / hw);
      line(TP(bF + 0.05F, D.edgeUpM(lat) + hk, lat), TP(bF + 0.9F * hk + 0.1F, D.edgeUpM(lat), lat), lc);
    }
    line(TP(bF + 0.05F, D.edgeUpM(0.0F) + hgt, -hw + 0.2F), TP(bF + 0.05F, D.edgeUpM(0.0F) + hgt, hw - 0.2F), lc);
  }
  if (!inDozer && !inExcav && !inLoader && !inCar && !atBench && nearDozer()) {
    Vec4 d = dozerDoorPoint();
    Color hint(255.0F, 210.0F, 140.0F);
    const float r = 0.9F;
    for (int i = 0; i < 16; i++) {
      float a0 = (static_cast<float>(i) / 16.0F) * 6.2831853F;
      float a1 = (static_cast<float>(i + 1) / 16.0F) * 6.2831853F;
      line(Vec4(d.x + cosf(a0) * r, d.y + 0.08F, d.z + sinf(a0) * r),
           Vec4(d.x + cosf(a1) * r, d.y + 0.08F, d.z + sinf(a1) * r), hint);
    }
  }
}

}  // namespace Racer

#ifdef RACER_TEST_DOZER
namespace Racer {
namespace {
constexpr float kRampM = 3.0F;     // the pass ramps down over its first 3 m
constexpr float kFullEndT = 23.0F; // full depth from 3 m to 23 m: 20 m
constexpr float kDropT = 27.5F;    // carried loads go past the end, up the spoil
constexpr float kStartT = -3.6F;   // machine centre, pass metres, between passes
const float kLayers[2][5] = {{0.0F, 0.60F, 0.75F, 0.90F, 1.00F}, {0.0F, 0.65F, 0.90F, 0.0F, 0.0F}};
const int kLayerN[2] = {5, 3};
const float kSlotEnd[2] = {kFullEndT, 12.0F};
const float kSlotDrop[2] = {kDropT, 15.0F};
constexpr float kSlot2Line = 3.56F;  // blade 3.26 m + a 0.30 m ridge
constexpr float kRockT0 = 14.0F, kRockT1 = 18.0F, kRockHalfW = 1.3F, kRockDepthM = 0.80F;
float wrapA(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}
double pearson(double n, double sx, double sy, double sxx, double syy, double sxy) {
  double vx = n * sxx - sx * sx, vy = n * syy - sy * sy;
  if (vx <= 0.0 || vy <= 0.0) return 0.0;
  return (n * sxy - sx * sy) / sqrt(vx * vy);
}
}  // namespace

Vec4 RacerGame::dzPoint(float t, float lat) const {
  return Vec4(dzStartX + (dzAxisX * t + dzAxisZ * lat) * kDzU, 0.0F, dzStartZ + (dzAxisZ * t - dzAxisX * lat) * kDzU);
}
float RacerGame::dzAlong() const {
  Vec4 e = dozer.edgePoint(0.0F);
  return ((e.x - dzStartX) * dzAxisX + (e.z - dzStartZ) * dzAxisZ) / kDzU;
}
float RacerGame::dzLateral() const {
  return ((dozer.x - dzStartX) * dzAxisZ - (dozer.z - dzStartZ) * dzAxisX) / kDzU;
}
int RacerGame::dzSample(float t) const {
  int i = static_cast<int>(t / 0.1F + 0.5F);
  return i < 0 ? 0 : (i > kDzSamples - 1 ? kDzSamples - 1 : i);
}

// Edge height wanted at pass metre t for the current layer (world y). The
// original surfaces are those on the main slot's line; the second slot is
// on the same generated ground a few metres over, close enough at 0.1 m.
float RacerGame::dzTargetY(float t) const {
  int i = dzSample(t);
  float solid = dzSolid0[i] - 0.01F * kDzU;
  float d = kLayers[dzSlot][dzLayer];
  if (d <= 0.0F) return solid;  // the snow layer: down to the soil
  float ramp = clampD(t / kRampM, 0.0F, 1.0F);
  float y = dzTop0[i] - d * ramp * kDzU;
  return y < solid ? y : solid;
}

void RacerGame::dzPhase(int p, const char* name) {
  dzStep = p;
  dzStepClock = 0.0F;
  testPhase = p;
  testPhaseClock = 0.0F;
  say(name);
  printf("DOZER step %d %s t=%.2f edge %.2f m lat %.2f layer %d slot %d\n", p, name, scoopClock, dzAlong(),
         dzLateral(), dzLayer, dzSlot);
}

void RacerGame::dzBooks(long long* out) {
  for (int m = 0; m < 4; m++) out[m] = 0;
  for (int iz = dzBox[1]; iz <= dzBox[3]; iz++) {
    for (int ix = dzBox[0]; ix <= dzBox[2]; ix++) {
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      for (int s = 0; s < c.n; s++) out[c.s[s].mat & 3] += c.s[s].massG;
    }
  }
}

float RacerGame::dzRidgeH(float t) {
  Vec4 a = dzPoint(t, 1.78F), b = dzPoint(t, 0.0F);
  return (Terrain::heightAt(a.x, a.z) - Terrain::heightAt(b.x, b.z)) / kDzU;
}

void RacerGame::testDozerSetup() {
  testSkipNext = true;
  dzAxisX = sinf(dozer.yaw);
  dzAxisZ = cosf(dozer.yaw);
  // Pass metre 0 is 1 m ahead of the blade.
  Vec4 e = dozer.edgePoint(0.0F);
  dzStartX = e.x + dzAxisX * 1.0F * kDzU;
  dzStartZ = e.z + dzAxisZ * 1.0F * kDzU;
  float xs[4], zs[4];
  const float tc[2] = {-7.0F, 31.0F}, lc[2] = {-7.0F, 10.0F};
  for (int i = 0; i < 4; i++) {
    Vec4 p = dzPoint(tc[i & 1], lc[i >> 1]);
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
  dzBox[0] = Terrain::cellOf(x0);
  dzBox[1] = Terrain::cellOf(z0);
  dzBox[2] = Terrain::cellOf(x1);
  dzBox[3] = Terrain::cellOf(z1);
  for (int i = 0; i < kDzSamples; i++) {
    Vec4 p = dzPoint(0.1F * static_cast<float>(i), 0.0F);
    dzTop0[i] = Terrain::heightAt(p.x, p.z);
    dzSolid0[i] = Terrain::solidTopAt(p.x, p.z);
  }
  // Rock bench under the pass: rock from 0.80 m below the surface.
  Vec4 mid = dzPoint(0.5F * (kRockT0 + kRockT1), 0.0F);
  Terrain::setSimCenter(mid.x, mid.z);
  int rockCells = 0;
  for (float t = kRockT0; t <= kRockT1; t += 0.05F) {
    for (float w = -kRockHalfW; w <= kRockHalfW; w += 0.05F) {
      Vec4 p = dzPoint(t, w);
      int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
      // Level across the pass: 0.80 m under the centre line's surface.
      float top = dzTop0[dzSample(t)];
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      if (c.n >= 2 && c.s[0].mat == Terrain::MatRock && c.s[0].top < top - kRockDepthM * kDzU - 0.01F)
        rockCells += Terrain::setRockTop(ix, iz, top - kRockDepthM * kDzU);
    }
  }
  Terrain::setSimCenter(dozer.x, dozer.z);
  dzBooks(dzBooks0);
  dzRock0 = dzBooks0[Terrain::MatRock] + dzBooks0[Terrain::MatRubble];
  printf("DOZER site: pass %.0f m (+%.0f m ramp) along (%.2f,%.2f) from (%.2f,%.2f), target 1.00 m; rock bench "
         "t %.0f..%.0f m +-%.1f m from %.2f m down over %d cells; box %d..%d x %d..%d; books snow %lld soil %lld "
         "rock %lld rubble %lld g; blade %.1f m3 %.2f m wide\n",
         kFullEndT - kRampM, kRampM, dzAxisX, dzAxisZ, dzStartX, dzStartZ, kRockT0, kRockT1, kRockHalfW, kRockDepthM,
         rockCells, dzBox[0], dzBox[2], dzBox[1], dzBox[3], dzBooks0[2], dzBooks0[1], dzBooks0[0], dzBooks0[3],
         Dozer::kBladeCapM3, Dozer::kBladeWM);
}

void RacerGame::testDozerReport(const char* tag, bool books) {
  testHashReport(tag);
  testSkipNext = true;
  const Dozer& D = dozer;
  long long now = Terrain::snowMassNowG();
  long long base = Terrain::snowMassBaseG();
  long long err = now + D.loadG[0] - base + Terrain::lostG();
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("MASS %s t=%.2f ground=%lldg blade=%dg base=%lldg err=%lldg cut=%lld/%lld/%lldg spilled=%lldg dropped=%lldg "
         "ripped=%lldg lost=%dg fill=%.0f%% chunks=%d refused=%d sync=%d frame avg=%.2fms max=%.2fms (%.1f fps) "
         "cpu avg=%.2fms max=%.2fms over %d frames (+%d report frames not timed)\n",
         tag, scoopClock, now, D.loadG[0], base, err, D.cutG[0], D.cutG[1], D.cutG[2], D.spilledG, D.droppedG,
         D.rippedG, Terrain::lostG(), D.fill() * 100.0F, Terrain::chunksInUse(), Terrain::refusedEdits(),
         Terrain::syncFills(), avgMs, testFrameMsMax, avgMs > 0.0F ? 1000.0F / avgMs : 0.0F, cpuMs, testCpuMsMax,
         testFrames, testSkippedFrames);
  {
    float k = 1000.0F / 294912000.0F;
    const unsigned int* w = testCostWorst;
    printf("COST %s worst-cpu frame ms: upd=%.2f dozer=%.2f service=%.2f misc=%.2f ground=%.2f world=%.2f "
           "edits=%.2f draw=%.2f flush=%.2f (cubes=%.2f car=%.2f machines=%.2f) | dozer max ms: drive %.2f "
           "pose+tracks %.2f blade+ripper %.2f slump+ridges %.2f\n",
           tag, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k, w[5] * k, w[6] * k, w[7] * k, w[8] * k, w[9] * k,
           w[10] * k, w[11] * k, testLoaderMs[0], testLoaderMs[1], testLoaderMs[2], testLoaderMs[3]);
    for (int i = 0; i < kCostN; i++) testCostWorst[i] = 0;
    for (int i = 0; i < 4; i++) testLoaderMs[i] = 0.0F;
  }
  printf("DZHYD %s push %.0f bar lift %.0f bar rip %.0f bar%s%s | load %.0f kg (%.2f m3) | forces kN: load %.1f "
         "cut %.1f rip %.1f roll %.1f grade %.1f = %.1f, grip %.1f | v %.2f m/s rock %.2f m | oil %.1f C relief "
         "%.0f L/min | blade %.2f tilt %.2f rip %.2f m | ridges cracked %d\n",
         tag, D.driveP * 1e-5F, D.liftP * 1e-5F, D.ripP * 1e-5F, D.stalled ? " STALL" : "", D.slipping ? " SLIP" : "",
         D.loadKg(), D.loadM3, D.fLoadN * 1e-3F, D.fCutN * 1e-3F, D.fRipN * 1e-3F, D.fRollN * 1e-3F,
         D.fGradeN * 1e-3F, D.fResN * 1e-3F, D.fTracN * 1e-3F, D.groundV, D.rockPenM, D.oilC, D.reliefLmin, D.bladeH,
         D.tiltM, D.ripD, D.ridgeFailed);
  if (books) {
    long long b[4];
    dzBooks(b);
    long long soil = b[1] + D.loadG[1];
    long long rock = b[0] + b[3] + D.loadG[2];
    printf("BOOKS %s (work box + blade) soil %lld -> %lld g (err %lldg); rock+rubble %lld -> %lld g (err %lldg), "
           "rubble now %lld g; snow box %lld + blade %d; evictions %d\n",
           tag, dzBooks0[1], soil, soil - dzBooks0[1], dzRock0, rock, rock - dzRock0, b[3] + D.loadG[2], b[2],
           D.loadG[0], Terrain::evictions());
  }
  testFrameMsSum = 0.0F;
  testFrameMsMax = 0.0F;
  testCpuMsSum = 0.0F;
  testCpuMsMax = 0.0F;
  testFrames = 0;
}

// The pass's profile: depth below the original surface on the centre line,
// width at half the target depth, what the floor is.
void RacerGame::dzProfile(const char* tag) {
  testSkipNext = true;
  float sum = 0.0F, mn = 1e9F, mx = -1e9F, wsum = 0.0F;
  int n = 0, snowTop = 0, wn = 0;
  for (float t = kRampM; t <= kFullEndT + 0.001F; t += 0.1F) {
    Vec4 p = dzPoint(t, 0.0F);
    float d = (dzTop0[dzSample(t)] - Terrain::heightAt(p.x, p.z)) / kDzU;
    sum += d;
    n++;
    if (d < mn) mn = d;
    if (d > mx) mx = d;
    Terrain::Column c;
    Terrain::columnAt(Terrain::cellOf(p.x), Terrain::cellOf(p.z), &c);
    if (c.n > 0 && c.s[c.n - 1].mat == Terrain::MatSnow) snowTop++;
    if (static_cast<int>(t * 10.0F + 0.5F) % 10 == 0) {
      float w = 0.0F;
      for (int side = -1; side <= 1; side += 2) {
        for (float l = 0.0F; l < 4.0F; l += 0.1F) {
          Vec4 q = dzPoint(t, l * static_cast<float>(side));
          float dq = (Terrain::heightAt(dzPoint(t, 0).x, dzPoint(t, 0).z) * 0.0F + dzTop0[dzSample(t)] -
                      Terrain::heightAt(q.x, q.z)) / kDzU;
          if (dq < 0.5F) break;
          w += 0.1F;
        }
      }
      wsum += w;
      wn++;
    }
  }
  printf("PROFILE %s pass t %.0f..%.0f m: depth mean %.2f min %.2f max %.2f m (target 1.00), width at 0.5 m "
         "depth %.2f m, snow on the floor %d of %d samples\n",
         tag, kRampM, kFullEndT, n ? sum / n : 0.0F, mn, mx, wn ? wsum / wn : 0.0F, snowTop, n);
  char buf[400];
  int off = 0;
  for (int t = 0; t <= 24 && off < 360; t += 2) {
    Vec4 p = dzPoint(static_cast<float>(t), 0.0F);
    off += snprintf(buf + off, sizeof(buf) - off, " %d:%.2f", t,
                    (dzTop0[dzSample(static_cast<float>(t))] - Terrain::heightAt(p.x, p.z)) / kDzU);
  }
  printf("PROFILE %s depth by metre:%s\n", tag, buf);
}

float RacerGame::dzSteer(float latT, float yawT) {
  float v = 0.5F * (dozer.trackV[0] + dozer.trackV[1]);
  float e = dzLateral() - latT;
  float sgn = v < -0.05F ? -1.0F : 1.0F;
  float want = clampD(-0.6F * e * sgn, -0.25F, 0.25F);
  float ye = wrapA(dozer.yaw - yawT) - want;
  return clampD(-2.5F * ye, -0.4F, 0.4F);
}

#ifdef RACER_TEST_DOZERPASS
// One straight pass as a player drives it: blade lowered into the ground,
// full forward for a fixed distance, blade lifted (the load stays as a pile),
// back off, let it slump. Books in a fixed world box: cut volume (ground now
// below where it was) against filled volume (above), max pile height, max
// step to the lowest neighbour, and mass (box + blade) per material.
// RACER_TEST_DOZERPASS=1: edge held at -0.55 m (stick held down);
// =2: edge held 0.25 m under the surface ahead (a feathering operator).
#ifndef RACER_DOZERPASS_MODE
#define RACER_DOZERPASS_MODE 1
#define RACER_DOZERPASS_RELAXALL
#endif
namespace {
constexpr int kPassMax = 70000;
float gPass0[kPassMax];
int gPassBox[4];
long long gPassMass0[4];
float gPassStartTravel = 0.0F;
void passBooks(long long* out) {
  for (int m = 0; m < 4; m++) out[m] = 0;
  for (int iz = gPassBox[1]; iz <= gPassBox[3]; iz++)
    for (int ix = gPassBox[0]; ix <= gPassBox[2]; ix++) {
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      for (int s = 0; s < c.n; s++) out[c.s[s].mat & 3] += c.s[s].massG;
    }
}
float passTop(int ix, int iz) {
  Terrain::Column c;
  Terrain::columnAt(ix, iz, &c);
  return c.n > 0 ? Terrain::columnTop(c) : Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
}
void passSnap(const Dozer& D) {
  const float u = Terrain::kUnitsPerMetre;
  float xs[4], zs[4];
  const float fa[2] = {-8.0F, 30.0F}, la[2] = {-7.0F, 7.0F};
  for (int i = 0; i < 4; i++) {
    Vec4 p = D.trackPoint(fa[i & 1], 0.0F, la[i >> 1]);
    xs[i] = p.x; zs[i] = p.z;
  }
  float x0 = xs[0], x1 = xs[0], z0 = zs[0], z1 = zs[0];
  for (int i = 1; i < 4; i++) {
    if (xs[i] < x0) x0 = xs[i];
    if (xs[i] > x1) x1 = xs[i];
    if (zs[i] < z0) z0 = zs[i];
    if (zs[i] > z1) z1 = zs[i];
  }
  gPassBox[0] = Terrain::cellOf(x0); gPassBox[1] = Terrain::cellOf(z0);
  gPassBox[2] = Terrain::cellOf(x1); gPassBox[3] = Terrain::cellOf(z1);
  int w = gPassBox[2] - gPassBox[0] + 1;
  while (w * (gPassBox[3] - gPassBox[1] + 1) > kPassMax) gPassBox[3]--;
  for (int iz = gPassBox[1]; iz <= gPassBox[3]; iz++)
    for (int ix = gPassBox[0]; ix <= gPassBox[2]; ix++)
      gPass0[(iz - gPassBox[1]) * w + (ix - gPassBox[0])] = passTop(ix, iz);
  passBooks(gPassMass0);
  (void)u;
}
void passScan(const Dozer& D, const char* tag, float t) {
  const float u = Terrain::kUnitsPerMetre;
  int w = gPassBox[2] - gPassBox[0] + 1;
  double cutV = 0.0, fillV = 0.0;
  float maxUp = 0.0F, maxDown = 0.0F, maxStep = 0.0F;
  int steep = 0, raised = 0;
  for (int iz = gPassBox[1] + 1; iz < gPassBox[3]; iz++)
    for (int ix = gPassBox[0] + 1; ix < gPassBox[2]; ix++) {
      float h = passTop(ix, iz);
      float d = (h - gPass0[(iz - gPassBox[1]) * w + (ix - gPassBox[0])]) / u;
      if (d < -0.005F) { cutV -= d * Terrain::kCellAreaM2; if (-d > maxDown) maxDown = -d; }
      if (d > 0.005F) { fillV += d * Terrain::kCellAreaM2; if (d > maxUp) maxUp = d; raised++; }
      if (d > 0.05F) {
        static const int ox[4] = {1, -1, 0, 0};
        static const int oz[4] = {0, 0, 1, -1};
        float mn = h;
        for (int k = 0; k < 4; k++) { float th = passTop(ix + ox[k], iz + oz[k]); if (th < mn) mn = th; }
        float st = (h - mn) / u;
        if (st > maxStep) maxStep = st;
        if (st > 0.10F) steep++;  // steeper than 45 deg cell to cell
      }
    }
  long long b[4];
  passBooks(b);
  printf("PASS %s t=%.2f travel=%.2fm cutV=%.2fm3 fillV=%.2fm3 fill/cut=%.2f maxPile=%.2fm maxCut=%.2fm "
         "maxStep=%.2fm steep=%d raised=%d | blade load %.0fkg %.2fm3 | mass snow %lld soil %lld rubble %lld "
         "(d snow %lld soil %lld rubble %lld g incl blade) cut %lld/%lld/%lld spilled %lld dropped %lld lost %d "
         "blade %.2f gap %.2f pitch %.3f v %.2f%s\n",
         tag, t, D.travelM - gPassStartTravel, cutV, fillV, cutV > 1e-6 ? fillV / cutV : 0.0, maxUp, maxDown,
         maxStep, steep, raised, D.loadKg(), D.loadM3, b[2], b[1], b[3],
         b[2] + D.loadG[0] - gPassMass0[2], b[1] + D.loadG[1] - gPassMass0[1], b[3] + D.loadG[2] - gPassMass0[3],
         D.cutG[0], D.cutG[1], D.cutG[2], D.spilledG, D.droppedG, Terrain::lostG(), D.bladeH, D.edgeGapM, D.pitch,
         D.groundV, D.stalled ? " STALL" : (D.slipping ? " SLIP" : ""));
}
}  // namespace
#endif

#ifdef RACER_TEST_BACKDRAG
// Short script: push a load forward with the blade down, then reverse still
// down (a back-drag). Logs the max surface height in a fixed box around the
// start so a spike would show up in the emulog.
namespace {
void backdragScan(const Dozer& D, const char* tag, float t) {
  const float u = Terrain::kUnitsPerMetre;
  // Fixed world box around the start pose (yaw 0: +Z), so later scans still
  // cover the push and the back-drag, not only the machine's new position.
  static float ox = 0.0F, oz = 0.0F;
  static bool origin = false;
  if (!origin) {
    ox = D.x;
    oz = D.z;
    origin = true;
  }
  const float x0 = ox - 5.0F * u, x1 = ox + 5.0F * u;
  const float z0 = oz - 6.0F * u, z1 = oz + 14.0F * u;
  int ix0 = Terrain::cellOf(x0), ix1 = Terrain::cellOf(x1);
  int iz0 = Terrain::cellOf(z0), iz1 = Terrain::cellOf(z1);
  float maxH = -1e9F, minH = 1e9F, maxEx = 0.0F, maxStep = 0.0F;
  int n = 0, spikes = 0;
  for (int iz = iz0; iz <= iz1; iz++) {
    for (int ix = ix0; ix <= ix1; ix++) {
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      if (c.n == 0) continue;
      float h = Terrain::columnTop(c);
      float gen = Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
      float ex = h - gen;
      if (h > maxH) maxH = h;
      if (h < minH) minH = h;
      if (ex > maxEx) maxEx = ex;
      float neigh = h;
      static const int ox[4] = {1, -1, 0, 0};
      static const int oz[4] = {0, 0, 1, -1};
      for (int k = 0; k < 4; k++) {
        Terrain::Column nb;
        Terrain::columnAt(ix + ox[k], iz + oz[k], &nb);
        float th = nb.n > 0 ? Terrain::columnTop(nb)
                            : Terrain::generator(Terrain::cellCentre(ix + ox[k]),
                                                 Terrain::cellCentre(iz + oz[k]));
        if (th < neigh) neigh = th;
      }
      float step = h - neigh;
      if (step > maxStep) maxStep = step;
      // A skyline column: more than 1.5 m above the generated surface and
      // more than 1.2 m above its lowest neighbour.
      if (ex > 1.5F * u && step > 1.2F * u) spikes++;
      n++;
    }
  }
  printf("BACKDRAG %s t=%.2f cells=%d maxH=%.2fm minH=%.2fm maxExcess=%.2fm maxStep=%.2fm spikes=%d "
         "load=%.0fkg dropped=%lldg cutG=%d dropG=%d v=%.2f gap=%.2fm blade=%.2fm\n",
         tag, t, n, maxH / u, minH / u, maxEx / u, maxStep / u, spikes, D.loadKg(),
         D.droppedG, D.cutThisFrameG, D.dropThisFrameG, D.groundV, D.edgeGapM, D.bladeH);
}
}  // namespace
#endif

void RacerGame::testDozerInput(float dt, DozerInput* in) {
  scoopClock += dt;
#ifdef RACER_TERRAIN_AWAY
  // terrain-track test only: after the first passes, blade up and reverse
  // away from the worked lane.
  if (scoopClock > 40.0F) {
    in->trackL = in->trackR = -1.0F;
    in->lift = 1.0F;
    in->tilt = 0.0F;
    in->ripper = 1.0F;
    if (scoopClock > 40.0F && scoopClock < 40.1F) printf("AWAY start dozer %.1f %.1f\n", dozer.x, dozer.z);
    return;
  }
#endif
  dzStepClock += dt;
  testPhaseClock += dt;
  Dozer& D = dozer;
#ifdef RACER_TEST_DOZERPASS
  {
    const float kPassM = 15.0F;
    if (dzStep < 0) {
      dzStep = 0;
      dzStepClock = 0.0F;
      passSnap(D);
      gPassStartTravel = D.travelM;
      printf("PASS mode %d start at (%.2f,%.2f) yaw %.2f\n", RACER_TEST_DOZERPASS, D.x, D.z, D.yaw);
      passScan(D, "start", scoopClock);
    }
    in->trackL = in->trackR = 0.0F;
    in->lift = in->tilt = in->ripper = 0.0F;
    static float sX0 = 0.0F, sZ0 = 0.0F;
    if (dzStep == 0 && dzStepClock < 0.02F) { sX0 = D.x; sZ0 = D.z; }
    float trav = ((D.x - sX0) * sinf(D.yaw) + (D.z - sZ0) * cosf(D.yaw)) / kDzU;
    static float sLast = 0.0F;
    auto next = [&](int s, const char* tag) {
      passScan(D, tag, scoopClock);
      dzStep = s;
      dzStepClock = 0.0F;
    };
    if (dzStep == 0) {
#if RACER_DOZERPASS_MODE == 1
      in->lift = -1.0F;
      if (D.bladeH <= Dozer::kLiftMinM + 0.01F || dzStepClock > 6.0F) next(1, "blade-down");
#else
      in->lift = -1.0F;
      if (D.edgeGapM <= -0.25F || dzStepClock > 6.0F) next(1, "blade-down");
#endif
    } else if (dzStep == 1) {
      in->trackL = in->trackR = 1.0F;
#if RACER_DOZERPASS_MODE == 1
      in->lift = -1.0F;
#else
      if (D.edgeGapM > -0.20F) in->lift = -0.5F;
      if (D.edgeGapM < -0.30F) in->lift = 0.5F;
#endif
      if (scoopClock - sLast >= 2.0F) {
        char tag[16];
        snprintf(tag, sizeof(tag), "push%.0f", trav);
        passScan(D, tag, scoopClock);
        sLast = scoopClock;
      }
      if (trav >= kPassM || dzStepClock > 25.0F) next(2, "end-push");
    } else if (dzStep == 2) {
      in->lift = 1.0F;
      if (dzStepClock > 2.5F) next(3, "lifted");
    } else if (dzStep == 3) {
      in->trackL = in->trackR = -0.8F;
      if (dzStepClock > 4.0F) next(4, "backed");
    } else if (dzStep == 4) {
      if (scoopClock - sLast >= 3.0F) {
        passScan(D, "settle", scoopClock);
        sLast = scoopClock;
      }
      if (dzStepClock > 25.0F) {
        next(5, "final");
#ifdef RACER_DOZERPASS_RELAXALL
        // Diagnostic after the final scan: how much is still above repose.
        for (int i = 0; i < 6; i++) {
          int mv = Terrain::relax(gPassBox[0], gPassBox[1], gPassBox[2], gPassBox[3], 10, nullptr);
          printf("RELAXALL round %d moved %d g\n", i, mv);
        }
        passScan(D, "relaxall", scoopClock);
#endif
        printf("PASS done\n");
      }
    }
    return;
  }
#endif
#ifdef RACER_TEST_BACKDRAG
  // 0-2 s: lower the blade into the snow.
  // 2-8 s: push forward and pick up a load.
  // 8-20 s: reverse with the blade still down (the back-drag).
  // 20-24 s: sit and let slump finish, then final scan.
  if (dzStep < 0) {
    dzStep = 0;
    printf("BACKDRAG start at (%.2f,%.2f) yaw %.2f bladeH %.2f\n", D.x, D.z, D.yaw, D.bladeH);
    backdragScan(D, "before", scoopClock);
  }
  in->trackL = in->trackR = 0.0F;
  in->lift = 0.0F;
  in->tilt = 0.0F;
  in->ripper = 0.0F;
  if (scoopClock < 2.0F) {
    in->lift = -1.0F;
  } else if (scoopClock < 8.0F) {
    in->trackL = in->trackR = 1.0F;
    if (D.edgeGapM > 0.05F) in->lift = -0.4F;
    if (D.edgeGapM < -0.25F) in->lift = 0.4F;
  } else if (scoopClock < 20.0F) {
    in->trackL = in->trackR = -1.0F;
    if (D.edgeGapM > 0.05F) in->lift = -0.4F;
    if (D.edgeGapM < -0.25F) in->lift = 0.4F;
  }
  static float sLastScan = -1.0F;
  if (dzStep == 0 && scoopClock >= 2.0F) {
    backdragScan(D, "blade-down", scoopClock);
    dzStep = 1;
  }
  if (dzStep == 1 && scoopClock >= 8.0F) {
    backdragScan(D, "after-push", scoopClock);
    dzStep = 2;
  }
  if (dzStep == 2 && scoopClock >= 20.0F) {
    backdragScan(D, "after-backdrag", scoopClock);
    dzStep = 3;
  }
  if (dzStep == 3 && scoopClock >= 24.0F) {
    backdragScan(D, "final", scoopClock);
    dzStep = 4;
    printf("BACKDRAG done\n");
  }
  if (scoopClock - sLastScan >= 2.0F && dzStep >= 1 && dzStep < 4) {
    char tag[16];
    snprintf(tag, sizeof(tag), "t%.0f", scoopClock);
    backdragScan(D, tag, scoopClock);
    sLastScan = scoopClock;
  }
  return;
#endif
  if (dzStep < 0) {
    testDozerSetup();
    testDozerReport("start", true);
    dzLine = 0.0F;
    dzPhase(10, "SNOW PASS");
    return;
  }
  const float yaw0 = atan2f(dzAxisX, dzAxisZ);
  float edgeT = dzAlong();
  float machT = edgeT - Dozer::kBladeF;
  auto drive = [&](float v, float latT, float yawT) {
    float s = dzSteer(latT, yawT);
    in->trackL = clampD(v + s, -1.0F, 1.0F);
    in->trackR = clampD(v - s, -1.0F, 1.0F);
  };
  // Edge height rate, so the operator leads pitch swings (d8: cresting a pile
  // the nose dropped and the edge dove 0.45 m under the target).
  static float sEdgePrev = 0.0F, sEdgeV = 0.0F;
  static bool sEdgeInit = false;
  {
    float ye0 = D.edgePoint(0.0F).y;
    if (!sEdgeInit) { sEdgePrev = ye0; sEdgeInit = true; }
    if (dt > 0.0F) sEdgeV = 0.8F * sEdgeV + 0.2F * (ye0 - sEdgePrev) / dt;
    sEdgePrev = ye0;
  }
  auto bladeTo = [&](float yWant) {
    float ye = D.edgePoint(0.0F).y + sEdgeV * 0.35F;
    in->lift = clampD((yWant - ye) / kDzU * 5.0F, -1.0F, 1.0F);
    // Keep the edge level across the pass whatever the machine's roll (d6:
    // a 7 degree roll put one blade end 0.39 m deeper than the other).
    float yl = D.edgePoint(-1.6F).y, yr = D.edgePoint(1.6F).y;
    in->tilt = clampD((yl - yr) / kDzU * 6.0F, -1.0F, 1.0F);
  };
  auto ahead = [&]() {
    Vec4 p = D.trackPoint(Dozer::kBladeF + 0.25F, 0.0F, 0.0F);
    return Terrain::heightAt(p.x, p.z);
  };
  // Load vs pressure samples while pushing forward.
  if (dzStep == 10 && D.groundV > 0.2F) {
    dzSampleT += dt;
    if (dzSampleT >= 0.25F) {
      dzSampleT = 0.0F;
      double xk = D.loadKg(), yp = D.driveP * 1e-5, yl = D.liftP * 1e-5;
      if (D.cutThisFrameG < 500) {
        dzSx += xk; dzSy += yp; dzSxx += xk * xk; dzSyy += yp * yp; dzSxy += xk * yp; dzSamplesN++;
      }
      dzLx += xk; dzLy += yp; dzLxx += xk * xk; dzLyy += yp * yp; dzLxy += xk * yp; dzLn++;
      dzKx += xk; dzKy += yl; dzKxx += xk * xk; dzKyy += yl * yl; dzKxy += xk * yl; dzKn++;
    }
  }
  if (D.stalled) dzStallT += dt;
  if (D.driveP > dzPeakP) dzPeakP = D.driveP;
  // Progress every 5 s.
  if (scoopClock - testLastPrint >= 5.0F) {
    testLastPrint = scoopClock;
    printf("DZ t=%.1f step %d layer %d edge %.2f lat %.2f v %.2f load %.0f kg fill %.0f%% push %.0f bar lift %.0f "
           "bar cut %.1f kN%s%s gap %.2f edge depth %.2f target %.2f m pitch %.3f\n",
           scoopClock, dzStep, dzLayer, edgeT, dzLateral(), D.groundV, D.loadKg(), D.fill() * 100.0F,
           D.driveP * 1e-5F, D.liftP * 1e-5F, D.fCutN * 1e-3F, D.stalled ? " STALL" : "", D.slipping ? " SLIP" : "",
           D.edgeGapM, (dzTop0[dzSample(edgeT)] - D.edgePoint(0.0F).y) / kDzU,
           (dzTop0[dzSample(edgeT)] - dzTargetY(edgeT)) / kDzU, D.pitch);
  }
  const float endT = kSlotEnd[dzSlot], dropT = kSlotDrop[dzSlot];
  switch (dzStep) {
    case 10: {  // forward: cut from where the layer got to, then carry
      bool cutting = !dzCarry && edgeT >= dzCutFrom - 0.05F;
      float ty = dzTargetY(edgeT + 0.1F);
      float carryY = ty;
      // Rock found and not ripped yet: carry the cover over the bench at the
      // rock top and on to the drop, so the ripper works on clean rock (d7:
      // the load dropped at the bench front buried it 0.39 m and the rip
      // barely reached it).
      if (dzRockHit && !dzRipped && edgeT + 0.1F > kRockT0 - 0.4F && edgeT + 0.1F < kRockT1 + 0.4F) {
        float over = dzTop0[dzSample(edgeT + 0.1F)] - (kRockDepthM - 0.04F) * kDzU;
        if (ty < over) ty = over;
      }
      if (cutting) {
        bladeTo(ty);
        if (D.groundV < 0.30F && dzStepClock > 3.0F && D.rockPenM < 0.02F) in->lift = 0.6F;  // ease off
        if (dzRipPasses >= 3 && D.rockPenM > 0.02F) in->lift = 0.8F;  // rips used up: ride over what is left
        if (D.fill() >= 0.92F) {
          dzCarry = true;
          dzCutFrom = edgeT - 0.2F;
        }
      } else {
        float y = ahead() - 0.02F * kDzU;
        if (y < ty) y = ty;
        if (y > ty + 0.30F * kDzU && edgeT < endT) y = ty + 0.30F * kDzU;  // past the end: up the spoil
        carryY = y;
        bladeTo(y);
      }
      // Carrying and stuck before the drop: lift up to 0.3 m and keep pushing over
      // the top rather than dropping the load in the slot (d8: drops at 20.8 m
      // grew a pile that stopped every later pass there).
      static float sCarryLift = 0.0F, sStuckT = 0.0F;
      if (dzStepClock < 0.05F) sCarryLift = sStuckT = 0.0F;
      bool stuck = D.stalled || D.slipping || D.groundV < 0.10F;
      sStuckT = stuck && dzStepClock > 2.0F ? sStuckT + dt : 0.0F;
      if (!cutting) {
        bool pushing = dzCarry && D.fill() > 0.3F && dzStepClock > 2.0F;
        sCarryLift = clampD(sCarryLift + (stuck && pushing ? 0.25F : -0.10F) * dt, 0.0F, 0.30F);
        if (sCarryLift > 0.0F) bladeTo(carryY + sCarryLift * kDzU);
      }
      drive(cutting ? 0.6F : 0.8F, dzLine, yaw0);
      if (!(dzRockHit && !dzRipped) && D.rockPenM > 0.02F && (D.stalled || D.slipping || D.groundV < 0.15F) &&
          dzStepClock > 1.0F && dzRipPasses < 3) {
        dzRockHit = true;
        dzRipped = false;
        dzRockT = edgeT;
        dzStalls++;
        testDozerReport("rock", false);
        printf("DOZER blade on rock at %.2f m: edge %.2f m into rock, push %.0f bar (relief 450)%s%s, v %.2f m/s\n",
               edgeT, D.rockPenM, D.driveP * 1e-5F, D.stalled ? " STALL" : "", D.slipping ? " SLIP" : "", D.groundV);
        // Keep going: the blade rides up to the rock top for the rest of the pass.
      }
      if (cutting && edgeT >= endT) dzLayerDone = true;
      if (edgeT >= dropT || sStuckT > 8.0F || dzStepClock > 150.0F) {
        if (sStuckT > 8.0F) printf("DOZER stuck 8 s at %.2f m (%s, fill %.0f%%): drop here\n", edgeT, cutting ? "cutting" : "carrying", D.fill() * 100.0F);
        if (dzStepClock > 150.0F) printf("DOZER pass timed out\n");
        dzPhase(11, "DROP");
      }
      break;
    }
    case 11:  // lift the blade: the load stays as a pile
      in->lift = 1.0F;
      if (dzStepClock > 1.6F) dzPhase(12, "BACK");
      break;
    case 12: {  // reverse to the start, blade carried
      bladeTo(ahead() + 0.45F * kDzU);
      in->ripper = 1.0F;
      drive(-0.8F, dzLine, yaw0);
      if (machT <= kStartT || dzStepClock > 60.0F) {
        in->trackL = in->trackR = 0.0F;
        dzPass++;
        char tag[32];
        snprintf(tag, sizeof(tag), "s%d-pass%d-L%d", dzSlot + 1, dzPass, dzLayer);
        testDozerReport(tag, true);
        dzCarry = false;
        // A layer that will not finish (stuck short of the end every pass) is
        // closed after 7 passes and reported, not retried forever (d8).
        static int sLayerOf = -1, sLayerPasses = 0;
        int key = dzSlot * 16 + dzLayer;
        if (key != sLayerOf) { sLayerOf = key; sLayerPasses = 0; }
        if (++sLayerPasses >= 7 && !dzLayerDone && !(dzRockHit && !dzRipped)) {
          printf("DOZER layer %d of slot %d closed after %d passes (did not reach the end)\n", dzLayer, dzSlot + 1, sLayerPasses);
          dzLayerDone = true;
        }
        if (dzRockHit && !dzRipped) {
          dzPhase(20, "RIP");
          break;
        }
        if (dzLayerDone) {
          dzLayerDone = false;
          dzCutFrom = 0.0F;
          dzLayer++;
          dzProfile(tag);
          if (dzSlot == 0 && dzLayer == 2 && !dzOverDone) {
            dzPhase(30, "OVERLOAD");
            break;
          }
          if (dzLayer >= kLayerN[dzSlot]) {
            if (dzSlot == 0) {
              dzProfile("main-done");
              for (int i = 0; i < 3; i++) dzRidge0[i] = dzRidgeH(6.0F + 2.0F * i);
              printf("RIDGE before: right rim height above the main floor at 6/8/10 m: %.2f %.2f %.2f m, cracked "
                     "so far %d\n", dzRidge0[0], dzRidge0[1], dzRidge0[2], D.ridgeFailed);
              dzPhase(40, "TO SLOT 2");
            } else {
              dzPhase(50, "SETTLE");
            }
            break;
          }
        }
        dzPhase(10, dzLayer == 0 ? "SNOW PASS" : "DIRT PASS");
      }
      break;
    }
    case 20: {  // ripper through the rock bench, blade up
      bladeTo(ahead() + 0.45F * kDzU);
      float shankT = machT + Dozer::kRipF;
      // Shanks fully down before the bench's front edge (they take ~2 s to go down).
      bool inRock = shankT >= kRockT0 - 2.5F && shankT <= kRockT1 + 0.6F;
      in->ripper = inRock ? (D.ripD < 0.60F ? -1.0F : 0.0F) : 1.0F;
      if (inRock && (D.slipping || D.stalled)) in->ripper = 0.6F;  // too deep to pull: ease the shanks up
      drive(0.45F, dzLine, yaw0);
      if (inRock && D.ripD > 0.3F && static_cast<int>(dzStepClock * 4.0F) % 8 == 0 && dzStepClock - dzOverT > 1.9F) {
        dzOverT = dzStepClock;
        printf("RIP t=%.1f shank %.2f m depth %.2f rip %.1f kN push %.0f bar v %.2f%s%s rubble %lld g\n", scoopClock,
               shankT, D.ripD, D.fRipN * 1e-3F, D.driveP * 1e-5F, D.groundV, D.stalled ? " STALL" : "",
               D.slipping ? " SLIP" : "", D.rippedG);
      }
      if (shankT > kRockT1 + 0.7F || dzStepClock > 90.0F) {
        dzRipped = true;
        dzRockHit = false;
        dzRipPasses++;
        testDozerReport("ripped", true);
        dzPhase(12, "BACK");
      }
      break;
    }
    case 30: {  // overload: push the blade deep into the bank and hold
      float ty = dzTargetY(edgeT + 0.1F);
      if (edgeT < 6.0F) {
        bladeTo(ty);
      } else {
        // Just above the final floor, but stay over the rock bench (0.80 m) so the stall
        // comes from the soil load and the cut, not from rock (d7 stalled on the bench at 2.9 MN).
        float dep = edgeT < kRockT0 - 2.5F ? 1.00F : 0.72F;  // 0.40 m of virgin soil + load > 157 kN
        bladeTo(dzTop0[dzSample(edgeT)] - dep * kDzU);
      }
      drive(0.6F, dzLine, yaw0);
      if (D.stalled && dzOverV == 0.0F) {
        dzOverV = 1.0F;
        dzOverT = dzStallT;
        dzStalls++;
        testDozerReport("overload", false);
        printf("OVERLOAD stall at %.2f m: push %.0f bar = relief, cut %.1f kN load %.0f kg, relief %.0f L/min, v %.2f\n",
               edgeT, D.driveP * 1e-5F, D.fCutN * 1e-3F, D.loadKg(), D.reliefLmin, D.groundV);
      }
      if ((dzOverV > 0.0F && dzStallT - dzOverT > 3.0F) || dzStepClock > 40.0F) {
        printf("OVERLOAD held %.1f s stalled (%s), peak push %.0f bar\n", dzStallT - dzOverT,
               dzOverV > 0.0F ? "stalled" : "NO STALL", dzPeakP * 1e-5F);
        dzOverDone = true;
        dzPhase(31, "OVERLOAD: LIFT");
      }
      break;
    }
    case 31:  // lift: the machine moves again
      in->lift = 1.0F;
      drive(0.6F, dzLine, yaw0);
      if (dzStepClock > 2.0F) {
        printf("OVERLOAD recovered: v %.2f m/s push %.0f bar%s\n", D.groundV, D.driveP * 1e-5F,
               D.stalled ? " STILL STALLED" : "");
        dzPhase(11, "DROP");
      }
      break;
    case 40: {  // pivot right, cross over to the second slot's line, pivot back
      bladeTo(ahead() + 0.45F * kDzU);
      float lat = dzLateral();
      float yawR = yaw0 + 1.5707963F;
      if (dzMode == 0) {
        float e = wrapA(yawR - D.yaw);
        in->trackL = clampD(e * 2.0F, -0.6F, 0.6F);
        in->trackR = -in->trackL;
        if (fabsf(e) < 0.02F) dzMode = 1;
      } else if (dzMode == 1) {
        float ye = wrapA(D.yaw - yawR);
        float s = clampD(-2.5F * ye, -0.4F, 0.4F);
        in->trackL = 0.6F + s;
        in->trackR = 0.6F - s;
        if (lat >= kSlot2Line) dzMode = 2;
      } else {
        float e = wrapA(yaw0 - D.yaw);
        in->trackL = clampD(e * 2.0F, -0.6F, 0.6F);
        in->trackR = -in->trackL;
        if (fabsf(e) < 0.02F) {
          dzMode = 0;
          dzSlot = 1;
          dzLayer = 0;
          dzLine = kSlot2Line;
          dzCutFrom = 0.0F;
          dzPhase(12, "BACK");
        }
      }
      if (dzStepClock > 60.0F) dzPhase(50, "SETTLE");
      break;
    }
    case 50:
      in->trackL = in->trackR = 0.0F;
      if (dzStepClock > 10.0F) {
        testDozerReport("final", true);
        dzProfile("final");
        float r[3];
        for (int i = 0; i < 3; i++) r[i] = dzRidgeH(6.0F + 2.0F * i);
        printf("RIDGE after: ridge (0.30 m wide) height above the main floor at 6/8/10 m: %.2f %.2f %.2f m (was "
               "%.2f %.2f %.2f), columns cracked %d in box %d..%d x %d..%d\n",
               r[0], r[1], r[2], dzRidge0[0], dzRidge0[1], dzRidge0[2], D.ridgeFailed, D.ridgeBox[0], D.ridgeBox[2],
               D.ridgeBox[1], D.ridgeBox[3]);
        printf("PRESSURE vs load: push r=%.3f over %d carry samples, push r=%.3f over %d forward samples, lift "
               "r=%.3f; stalls %d (%.1f s at relief), peak push %.0f bar, rip passes %d\n",
               pearson(dzSamplesN, dzSx, dzSy, dzSxx, dzSyy, dzSxy), dzSamplesN,
               pearson(dzLn, dzLx, dzLy, dzLxx, dzLyy, dzLxy), dzLn, pearson(dzKn, dzKx, dzKy, dzKxx, dzKyy, dzKxy),
               dzStalls, dzStallT, dzPeakP * 1e-5F, dzRipPasses);
        dzPhase(90, "DONE");
      }
      break;
    default:
      in->trackL = in->trackR = 0.0F;
      break;
  }
}

}  // namespace Racer
#endif
