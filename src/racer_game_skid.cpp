// RacerGame side of the skid steer / compact track loader (plan M13a):
// getting in and out, its pad mapping, its camera, its line drawing, and the
// RACER_TEST_SKID script (scoop, carry and dump with the bucket; a pivot
// turn and sidestep; then the angle blade pushes a snow road and casts the
// windrow off its trailing end).
#include <math.h>

#include "racer_game.hpp"
#include "racer_prof.hpp"
#include "racer_rigs.hpp"
#ifdef RACER_TEST_HILL
#include "racer_hilltest.hpp"
#endif
#include "racer_solidkit.hpp"
#include "racer_terrain.hpp"
#ifdef RACER_LOADER_TEST
#include <stdio.h>
#endif

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kSkU = Terrain::kUnitsPerMetre;
float clampS(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

Vec4 RacerGame::skidDoorPoint() const {
  Vec4 p = skid.trackPoint(-0.2F, 0.0F, -1.35F);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearSkid() const {
  Vec4 d = skidDoorPoint();
  float dx = playerPos.x - d.x, dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < 2.4F * 2.4F) return true;
  dx = playerPos.x - skid.x;
  dz = playerPos.z - skid.z;
  return dx * dx + dz * dz < 2.6F * 2.6F;
}

void RacerGame::enterSkid() {
  inSkid = true;
  skid.trackV[0] = skid.trackV[1] = 0.0F;
  camYaw = skid.yaw;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitSkid() {
  playerPos = skidDoorPoint();
  playerVelY = 0.0F;
  playerYaw = skid.yaw;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  inSkid = false;
  skid.trackV[0] = skid.trackV[1] = 0.0F;
}

void RacerGame::updateInSkid(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  SkidInput in{};
#ifdef RACER_TEST_SKID
  testSkidInput(dt, &in);
#elif defined(RACER_TEST_DIGDEPTH)
  digTestSkidInput(dt, &in);
#else
  // Left stick drives (the tracks skid-steer), right stick: forward lowers
  // and back raises the arms, left curls / racks back, right dumps (same
  // as the wheel loader and excavator). L1 / L2 swing
  // the blade's angle (the aux circuit). R3 swaps bucket and blade when
  // parked with the arms down and the attachment empty.
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  float v = -analog(l.v), s = analog(l.h);
  in.trackL = clampS(v + s, -1.0F, 1.0F);
  in.trackR = clampS(v - s, -1.0F, 1.0F);
  in.lift = analog(r.v);
  in.tilt = -analog(r.h);
  in.aux = (held.L1 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
  if (engine->pad.getClicked().L3 && !RACER_PROF_BLOCK_STICKS()) challengeKey(skid.x, skid.z, skid.yaw);
  if (engine->pad.getClicked().R3 && !RACER_PROF_BLOCK_STICKS()) {
    if (skid.loadTotalG() <= SkidSteer::kSwapResidueG && skid.armH < 0.1F && fabsf(skid.groundV) < 0.15F) {
      skid.setAttach(skid.attach == SkidSteer::Bucket ? SkidSteer::Blade : SkidSteer::Bucket);
      say(skid.attach == SkidSteer::Bucket ? "BUCKET FITTED" : "ANGLE BLADE FITTED");
    } else {
      say("PARK, ARMS DOWN, EMPTY TO SWAP");
    }
  }
#endif
#ifdef RACER_TEST_SELFCLIP
  if (scOn) in = scSk;
#endif
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) {
      skid.place(hx, hz, hyaw * 0.017453292F);
      skid.armH = 1.00F;  // travel height, as the dozer test raises its blade: a climb is driven, not dug
    }
  }
  in.trackL = in.trackR = 1.0F;
#endif
  skid.update(dt, in);
#ifdef RACER_TEST_HILL
  {
    const float kU = Terrain::kUnitsPerMetre;
    float sx = cosf(skid.yaw), sz = -sinf(skid.yaw), d = 1.9F * kU;
    float ref = 0.5F * (Terrain::heightAt(skid.x + sx * d, skid.z + sz * d) + Terrain::heightAt(skid.x - sx * d, skid.z - sz * d));
    hillSink((ref - skid.baseY) / kU);
  }
  hillPitch(skid.pitch, dt);
  hillRecord("SKID", skid.x, skid.baseY, skid.z, skid.groundV,
             hillPlaneClear(skid.x, skid.baseY, skid.z, skid.yaw, skid.pitch, skid.roll,
                            0.5F * SkidSteer::kContactM * Terrain::kUnitsPerMetre,
                            0.5F * SkidSteer::kGaugeM * Terrain::kUnitsPerMetre),
             dt);
#endif
  if (skid.relaxHeavy) ground.holdDetail();
#ifdef RACER_LOADER_TEST
  for (int i = 0; i < 4; i++) {
    float m = static_cast<float>(skid.costCyc[i]) * 1000.0F / 294912000.0F;
    if (m > testLoaderMs[i]) testLoaderMs[i] = m;
  }
#endif
}

void RacerGame::updateSkidCamera(float dt) {
  const SkidSteer& D = skid;
  if (firstPerson) {
    // C1: eye at the cab roof line, looking less steeply down, so the bucket
    // back sits low in the view and the lip and ground ahead are visible.
    // C1b: eye back a little and pitched down a touch so the bucket lip
    // reaches the bottom edge while the horizon stays in view.
    Vec4 eye = D.trackPoint(-0.5F, 2.05F, 0.0F);
    float pitch = -0.28F;
    float cp = cosf(pitch);
    camPos = eye;
    camLook = Vec4(eye.x + sinf(D.yaw) * cp * 4.0F, eye.y + sinf(pitch) * 4.0F, eye.z + cosf(D.yaw) * cp * 4.0F);
    camYaw = D.yaw;
    return;
  }
#ifdef RACER_TEST_SKID
  {
    if (testCamOverride) {
      camPos = testCamPos;
      camLook = testCamLook;
      return;
    }
    // Off the left rear, high, looking at the attachment.
    Vec4 look = D.trackPoint(D.edgeF() + 0.8F, 0.2F, 0.0F);
    Vec4 want = look + D.tR * -5.5F + D.tF * -6.0F;
    want.y = look.y + 6.0F;
    if (!testCamInit) {
      camPos = want;
      testCamInit = true;
    }
    camPos += (want - camPos) * (1.0F - expf(-2.0F * dt));
    camLook = look;
    keepSkidOutOfNearClip();
    return;
  }
#endif
  float d = D.yaw - camYaw;
  while (d > 3.14159265F) d -= 6.2831853F;
  while (d < -3.14159265F) d += 6.2831853F;
  camYaw += d * (1.0F - expf(-5.0F * dt));
  const float dist = 10.0F;
  Vec4 target = D.trackPoint(0.0F, 1.2F, 0.0F);
  Vec4 desired(target.x - sinf(camYaw) * dist, target.y + 4.5F, target.z - cosf(camYaw) * dist);
  camPos += (desired - camPos) * (1.0F - expf(-5.0F * dt));
  camLook = D.trackPoint(D.edgeF() + 0.6F, 0.4F, 0.0F);
  keepSkidOutOfNearClip();
}

void RacerGame::keepSkidOutOfNearClip() {
  const SkidSteer& D = skid;
  const float kMinCam = 7.5F;
  Vec4 pts[4] = {D.trackPoint(0.0F, 2.1F, 0.0F), D.edgePoint(-1.0F), D.edgePoint(1.0F), D.trackPoint(-1.1F, 0.6F, 0.0F)};
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < 4; i++) {
      Vec4 dd = camPos - pts[i];
      float len = sqrtf(dd.x * dd.x + dd.y * dd.y + dd.z * dd.z);
      if (len >= kMinCam || len < 1e-3F) continue;
      float k = kMinCam / len;
      camPos = Vec4(pts[i].x + dd.x * k, pts[i].y + dd.y * k, pts[i].z + dd.z * k);
    }
  }
}

#ifndef RACER_SKID_WIRE
// M17: rounded solid skid steer (Solid kit). -DRACER_SKID_WIRE keeps lines.
void RacerGame::drawSkidSolid() {
  using namespace Solid;
  const SkidSteer& D = skid;
  const Color yellow(236.0F, 172.0F, 28.0F), yellowD(196.0F, 138.0F, 22.0F);
  const Color dark(70.0F, 68.0F, 78.0F), black(34.0F, 34.0F, 40.0F);
  const Color steel(176.0F, 176.0F, 186.0F), chrome(222.0F, 226.0F, 236.0F);
  const Color glass(92.0F, 128.0F, 160.0F), lipC(150.0F, 150.0F, 160.0F);
  const Color snowC(246.0F, 250.0F, 255.0F), dirtC(150.0F, 110.0F, 70.0F), rubC(150.0F, 144.0F, 140.0F);
  setLowDetail(!inSkid && isFar(D.origin, 24.0F));
  Key key;
  key.add(D.origin); key.add(D.tF); key.add(D.tU); key.add(D.tR);
  key.add(D.armH); key.add(D.curl); key.add(D.angle); key.add(static_cast<float>(D.attach));
  key.add(D.trackPhase[0]); key.add(D.trackPhase[1]); key.add(D.fill());
  key.add(static_cast<float>(D.loadG[0])); key.add(static_cast<float>(D.loadG[1])); key.add(static_cast<float>(D.loadG[2]));
  key.add(lowDetail() ? 1.0F : 0.0F); key.add(inSkid && firstPerson ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheSkid, key.v, key.n)) {
  Frame F;
  F.set(D.origin, D.tF, D.tU, D.tR, Terrain::kUnitsPerMetre);
  const float k = Terrain::kUnitsPerMetre;
  auto TP = [&](float f, float u, float r) { return F.p(f, u, r); };
  shadow(F, 1.5F, 1.2F);
  const float th = SkidSteer::kTrackHM;
  for (int s = -1; s <= 1; s += 2) {
    float cx = 0.5F * SkidSteer::kGaugeM * static_cast<float>(s);
    float r0 = cx - 0.5F * SkidSteer::kShoeM, r1 = cx + 0.5F * SkidSteer::kShoeM;
    track(F, 1.0F - 0.5F * th, 0.5F * th, th, r0, r1, D.trackPhase[s < 0 ? 0 : 1], black, steel);
  }
  // burn/realism: lower chassis, sloped rear engine bonnet with grille and
  // tail lamps, side towers carrying the arm pivots, step, exhaust.
  const Color redL(220.0F, 40.0F, 40.0F);
  cbox(F, -1.00F, 0.75F, 0.35F, 1.02F, -0.60F, 0.60F, 0.07F, yellow, true);
  {
    const float bf[6] = {-1.04F, -0.28F, -0.28F, -0.52F, -0.90F, -1.04F};
    const float bu[6] = {1.00F, 1.00F, 1.36F, 1.47F, 1.45F, 1.28F};
    extrude(F, bf, bu, 6, -0.56F, 0.56F, 0.04F, yellowD);
  }
  quad(Body, TP(-1.045F, 1.06F, -0.30F), TP(-1.045F, 1.06F, 0.30F), TP(-1.045F, 1.24F, 0.30F), TP(-1.045F, 1.24F, -0.30F), black);
  for (int s = -1; s <= 1; s += 2) {
    float r = 0.46F * static_cast<float>(s);
    quad(Body, TP(-1.012F, 0.80F, r - 0.07F), TP(-1.012F, 0.80F, r + 0.07F), TP(-1.012F, 0.92F, r + 0.07F),
         TP(-1.012F, 0.92F, r - 0.07F), redL);
    const float tf[4] = {-1.00F, -0.22F, -0.42F, -0.70F};
    const float tu[4] = {0.98F, 0.98F, 1.82F, 1.82F};
    extrude(F, tf, tu, 4, s > 0 ? 0.60F : -0.94F, s > 0 ? 0.94F : -0.60F, 0.0F, yellow, true);
  }
  cbox(F, 0.60F, 0.80F, 0.35F, 0.52F, -0.52F, 0.52F, 0.0F, dark);  // step
  prism(TP(-0.80F, 1.44F, 0.32F), TP(-0.80F, 1.78F, 0.32F), 0.045F, k, 6, F.f, black, false, true);  // exhaust
  if (!(inSkid && firstPerson)) cabin(F, -0.20F, 0.70F, 1.02F, 2.05F, -0.56F, 0.56F, dark, glass, 1.18F);
  float pf = D.edgeF() - (D.attach == SkidSteer::Bucket ? SkidSteer::kLipReachM * cosf(D.curl) : SkidSteer::kBladeReachM);
  float pu = D.armH;
  // Arms: dog-leg box section from the tower pivot (-0.55, 1.70) to the
  // attachment pivot (pf, pu), knee bowed up 0.28 m at 62 %. Same pivots
  // as the line rig.
  const float aF = -0.55F, aU = 1.70F;
  float adf = pf - aF, adu = pu - aU;
  float aL = sqrtf(adf * adf + adu * adu);
  if (aL < 1e-3F) aL = 1e-3F;
  float anf = -adu / aL, anu = adf / aL;  // perpendicular, up side
  auto armPt = [&](float t, float off) {
    float bow = t < 0.62F ? 0.28F * t / 0.62F : 0.28F * (1.0F - t) / 0.38F;
    float of = off + bow;
    return V3(aF + adf * t + anf * of, aU + adu * t + anu * of, 0.0F);
  };
  V3 tiltBase[2];
  for (int s = -1; s <= 1; s += 2) {
    float r = 1.0F * static_cast<float>(s);  // arms outside the tracks (0.615..0.935)
    const float ts[4] = {-0.05F, 0.30F, 0.62F, 1.0F};
    const float th[4] = {0.10F, 0.11F, 0.11F, 0.08F};
    float tf[4], tu[4], bf[4], bu[4];
    for (int i = 0; i < 4; i++) {
      V3 t = armPt(ts[i] < 0.0F ? 0.0F : ts[i], th[i]);
      V3 bt = armPt(ts[i] < 0.0F ? 0.0F : ts[i], -th[i]);
      float ex = ts[i] < 0.0F ? ts[i] * aL : 0.0F;
      tf[i] = t.x + ex * adf / aL;
      tu[i] = t.y + ex * adu / aL;
      bf[i] = bt.x + ex * adf / aL;
      bu[i] = bt.y + ex * adu / aL;
    }
    sectionBeam(F, tf, tu, bf, bu, 4, r - 0.06F, r + 0.06F, yellow);
    prism(TP(aF, aU, r - 0.08F * s), TP(aF, aU, r + 0.06F * s), 0.09F, k, 6, F.f, steel);
    {
      // Selfclip rig: body side -> a point on the arm (it rides the arm
      // instead of a fixed offset from the bucket pivot); lug on the body.
      using namespace Rig::Skid;
      float df = pf - kTowerF, du = pu - kTowerU;
      float dl = sqrtf(df * df + du * du);
      if (dl < 1e-4F) dl = 1e-4F;
      float nf = -du / dl, nu = df / dl;
      float ef = kTowerF + df * kLiftRodT + nf * kLiftRodN, eu = kTowerU + du * kLiftRodT + nu * kLiftRodN;
      lug(TP(kLiftBaseF, kLiftBaseU, kBodySideR * static_cast<float>(s) * 0.95F), TP(kLiftBaseF, kLiftBaseU, r + 0.06F * static_cast<float>(s)), 0.05F, k, dark);
      lug(TP(ef, eu, r - 0.08F * static_cast<float>(s)), TP(ef, eu, r + 0.08F * static_cast<float>(s)), 0.035F, k, steel);
      ramL(TP(kLiftBaseF, kLiftBaseU, r), TP(ef, eu, r), 0.05F, k, kLiftBarrel, dark, chrome);
    }
    V3 tb = armPt(0.84F, 0.0F);
    tiltBase[s < 0 ? 0 : 1] = TP(tb.x, tb.y, 0.45F * s);
  }
  {
    V3 tb = armPt(0.84F, 0.0F);
    prism(TP(tb.x, tb.y, -0.96F), TP(tb.x, tb.y, 0.96F), 0.05F, k, 6, F.u, yellowD);  // arm crossmember
  }
  prism(TP(pf, pu, -1.04F), TP(pf, pu, 1.04F), 0.05F, k, 6, F.f, yellowD);
  if (D.attach == SkidSteer::Bucket) {
    const float cc = cosf(D.curl), sc = sinf(D.curl);
    Frame B;
    B.set(TP(pf, pu, 0.0F), F.f * cc + F.u * sc, F.f * (-sc) + F.u * cc, F.r, k);
    const float pfA[5] = {0.85F, 0.12F, -0.05F, -0.05F, 0.30F};
    const float puA[5] = {0.0F, -0.03F, 0.10F, 0.58F, 0.66F};
    const float hw = 0.5F * SkidSteer::kBucketWM;
    openShell(B, pfA, puA, 5, -hw, hw, yellowD, lipC);
    cbox(B, -0.11F, -0.04F, 0.06F, 0.62F, -0.56F, 0.56F, 0.0F, dark);  // quick-attach plate
    for (int t = 0; t < 2; t++) {
      float r = t ? 0.45F : -0.45F;
      ramP(tiltBase[t], B.p(-0.10F, 0.52F, r), 0.045F, k, 0.42F, dark, chrome);
    }
    float f = D.fill();
    if (f > 0.01F) {
      float fs = f > 1.0F ? 1.0F : f;
      float hgt = 0.05F + fs * 0.34F;
      const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
      quad(Body, B.p(0.34F, 0.06F, -hw + 0.12F), B.p(0.48F, hgt, -hw + 0.12F), B.p(0.48F, hgt, hw - 0.12F),
           B.p(0.34F, 0.06F, hw - 0.12F), lc);
      quad(Body, B.p(0.48F, hgt, -hw + 0.12F), B.p(0.66F, 0.07F, -hw + 0.12F), B.p(0.66F, 0.07F, hw - 0.12F),
           B.p(0.48F, hgt, hw - 0.12F), lc);
    }
  } else {
    const float hw = 0.5F * SkidSteer::kBladeWM;
    const float sa = sinf(D.angle), ca = cosf(D.angle);
    const float ef = D.edgeF(), eu = D.edgeUpM();
    Frame B;
    B.set(TP(ef, eu, 0.0F), F.f, F.u, unit(F.r * ca - F.f * sa), k);
    const float bf[3] = {0.0F, -0.18F, -0.05F};
    const float bu[3] = {0.0F, 0.45F, SkidSteer::kBladeHM};
    openShell(B, bf, bu, 3, -hw, hw, yellow, lipC);
    beam(TP(pf, pu, 0.0F), B.p(-0.30F, 0.35F, 0.0F), 0.05F, k, dark);
    for (int t = 0; t < 2; t++) ramP(tiltBase[t], TP(pf - 0.08F, pu + 0.45F, t ? 0.45F : -0.45F), 0.045F, k, 0.42F, dark, chrome);
    beam(TP(pf, pu, -0.78F), B.p(-0.30F, 0.35F, -0.5F), 0.05F, k, dark);
    beam(TP(pf, pu, 0.78F), B.p(-0.30F, 0.35F, 0.5F), 0.05F, k, dark);
    float f = D.fill();
    if (f > 0.01F) {
      float hgt = clampS(f, 0.0F, 1.2F) * 0.7F;
      const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
      tri(Body, B.p(0.05F, hgt, -hw + 0.15F), B.p(0.85F * hgt + 0.05F, 0.0F, -hw + 0.15F), B.p(0.05F, 0.0F, -hw + 0.15F), lc);
      quad(Body, B.p(0.05F, hgt, -hw + 0.15F), B.p(0.85F * hgt + 0.05F, 0.0F, -hw + 0.15F),
           B.p(0.85F * hgt + 0.05F, 0.0F, hw - 0.15F), B.p(0.05F, hgt, hw - 0.15F), lc);
    }
  }
  cacheEnd(kCacheSkid);
  }
  setLowDetail(false);
  if (!inDozer && !inExcav && !inLoader && !inCar && !inAdt && !inSkid && !inGrader && !inCrane && !atBench && nearSkid())
    doorHint(skidDoorPoint());
}
#endif

void RacerGame::drawSkid() {
  // M14: a parked machine wholly outside the view cone is skipped.
  if (!inSkid && !machineInView(skid.origin, 5.5F, nullptr)) return;
  const SkidSteer& D = skid;
#ifndef RACER_SKID_WIRE
  drawSkidSolid();
  return;
#endif
  Color yellow(250.0F, 186.0F, 30.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color track(40.0F, 40.0F, 48.0F);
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
  // Tracks: a rounded outline each side, cleats moving.
  const float hl = 1.00F, hc = 0.5F * SkidSteer::kContactM, th = SkidSteer::kTrackHM;
  for (int s = -1; s <= 1; s += 2) {
    float cx = 0.5F * SkidSteer::kGaugeM * static_cast<float>(s);
    float r0 = cx - 0.5F * SkidSteer::kShoeM, r1 = cx + 0.5F * SkidSteer::kShoeM;
    for (int w = 0; w < 2; w++) {
      float rr = w ? r1 : r0;
      Vec4 o[6] = {TP(-hc, 0.0F, rr), TP(hc, 0.0F, rr), TP(hl, 0.35F * th, rr),
                   TP(hl - 0.25F, th, rr), TP(-hl + 0.25F, th, rr), TP(-hl, 0.35F * th, rr)};
      for (int k = 0; k < 6; k++) line(o[k], o[(k + 1) % 6], track);
    }
    const float pitchM = 0.16F;
    float ph = D.trackPhase[s < 0 ? 0 : 1];
    float off = ph - floorf(ph / pitchM) * pitchM;
    for (float f = -hc + off; f <= hc; f += pitchM) line(TP(-f, 0.0F, r0), TP(-f, 0.0F, r1), dark);
  }
  // Body, engine at the rear, cab with its lift-arm tower beside it.
  box(-1.00F, 0.75F, 0.35F, 1.05F, -0.70F, 0.70F, yellow);
  box(-1.00F, -0.35F, 1.05F, 1.45F, -0.55F, 0.55F, yellow);
  box(-0.20F, 0.70F, 1.05F, 2.05F, -0.58F, 0.58F, yellow);
  line(TP(-0.20F, 2.05F, -0.58F), TP(0.70F, 2.05F, 0.58F), dark);
  line(TP(-0.20F, 2.05F, 0.58F), TP(0.70F, 2.05F, -0.58F), dark);
  // Lift arms: tower to the pivot, which rises on the vertical-lift path.
  float pf = D.edgeF() - (D.attach == SkidSteer::Bucket ? SkidSteer::kLipReachM * cosf(D.curl) : SkidSteer::kBladeReachM);
  float pu = D.attach == SkidSteer::Bucket ? D.armH : D.armH;
  for (int s = -1; s <= 1; s += 2) {
    float r = 0.78F * static_cast<float>(s);
    line(TP(-0.55F, 1.70F, r), TP(pf, pu, r), yellow);
    line(TP(-0.55F, 0.60F, r), TP(-0.20F, 1.30F, r), dark);       // lift ram
    line(TP(-0.20F, 1.30F, r), TP(pf - 0.35F, pu + 0.15F, r), steel);
  }
  line(TP(pf, pu, -0.78F), TP(pf, pu, 0.78F), yellow);
  if (D.attach == SkidSteer::Bucket) {
    // Side profile in bucket-local (a forward, b up), rotated by the curl.
    const float prof[5][2] = {{0.85F, 0.0F}, {0.12F, -0.03F}, {-0.05F, 0.10F}, {-0.05F, 0.58F}, {0.30F, 0.66F}};
    const float cc = cosf(D.curl), sc = sinf(D.curl);
    auto BP = [&](int k, float r) {
      return TP(pf + prof[k][0] * cc - prof[k][1] * sc, pu + prof[k][0] * sc + prof[k][1] * cc, r);
    };
    const float hw = 0.5F * SkidSteer::kBucketWM;
    for (int s = -1; s <= 1; s += 2) {
      float r = hw * static_cast<float>(s);
      for (int k = 0; k < 4; k++) line(BP(k, r), BP(k + 1, r), yellow);
    }
    line(BP(0, -hw), BP(0, hw), lipC);
    line(BP(2, -hw), BP(2, hw), yellow);
    line(BP(3, -hw), BP(3, hw), yellow);
    line(BP(4, -hw), BP(4, hw), yellow);
    float f = D.fill();
    if (f > 0.01F) {
      // Bucket-local, rotated by the same curl as the side plates, and
      // inset from the lip, the floor and the sides.
      float fs = f > 1.0F ? 1.0F : f;
      float hgt = 0.05F + fs * 0.34F;
      const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
      auto BL = [&](float a, float b, float r) {
        return TP(pf + a * cc - b * sc, pu + a * sc + b * cc, r);
      };
      for (int k = 0; k <= 4; k++) {
        float r = -hw + 0.12F + (2.0F * hw - 0.24F) * static_cast<float>(k) / 4.0F;
        float crown = hgt * (1.0F - 0.15F * fabsf(r) / hw);
        // Inside prof: above the floor, short of the lip, under the mouth.
        line(BL(0.34F, 0.06F, r), BL(0.48F, crown, r), lc);
        line(BL(0.48F, crown, r), BL(0.66F, 0.07F, r), lc);
      }
    }
  } else {
    // Angle blade: the moldboard's edge and top follow the swing.
    const float hw = 0.5F * SkidSteer::kBladeWM;
    const float sa = sinf(D.angle), ca = cosf(D.angle);
    const float ef = D.edgeF(), eu = D.edgeUpM();
    auto B = [&](float back, float up, float lat) { return TP(ef - lat * sa - back, eu + up, lat * ca); };
    line(B(0.0F, 0.0F, -hw), B(0.0F, 0.0F, hw), lipC);
    line(B(0.18F, 0.45F, -hw), B(0.18F, 0.45F, hw), yellow);
    line(B(0.05F, SkidSteer::kBladeHM, -hw), B(0.05F, SkidSteer::kBladeHM, hw), yellow);
    for (int s = -1; s <= 1; s += 2) {
      float lat = hw * static_cast<float>(s);
      line(B(0.0F, 0.0F, lat), B(0.18F, 0.45F, lat), yellow);
      line(B(0.18F, 0.45F, lat), B(0.05F, SkidSteer::kBladeHM, lat), yellow);
    }
    line(TP(pf, pu, 0.0F), B(0.30F, 0.35F, 0.0F), dark);   // push frame to the blade's centre
    line(TP(pf, pu, -0.78F), B(0.30F, 0.35F, -0.5F), dark);
    line(TP(pf, pu, 0.78F), B(0.30F, 0.35F, 0.5F), dark);
    float f = D.fill();
    if (f > 0.01F) {
      float hgt = clampS(f, 0.0F, 1.2F) * 0.7F;
      const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
      for (int k = 0; k <= 4; k++) {
        float lat = -hw + 0.15F + (2.0F * hw - 0.3F) * static_cast<float>(k) / 4.0F;
        float hk = hgt * (1.0F - 0.5F * fabsf(lat) / hw);
        line(B(-0.05F, hk, lat), B(-0.85F * hk - 0.05F, 0.0F, lat), lc);
      }
      line(B(-0.05F, hgt, -hw + 0.15F), B(-0.05F, hgt, hw - 0.15F), lc);
    }
  }
  if (!inDozer && !inExcav && !inLoader && !inCar && !inAdt && !inSkid && !inGrader && !inCrane && !atBench && nearSkid()) {
    Vec4 d = skidDoorPoint();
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

#ifdef RACER_TEST_SKID
namespace Racer {
namespace {
float wrapA(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}
constexpr int kPileW = 28, kPileL = 20;  // pile sample grid: 2.8 m across, 2.0 m deep, 0.1 m
constexpr int kProfN = 66;               // windrow profile across the pushed road: -3.0 .. +3.5 m
struct SkTest {
  int step = -1;
  float clock = 0.0F;
  float yaw0 = 0.0F, x0 = 0.0F, z0 = 0.0F;
  float trav0 = 0.0F;
  float scoopFill = 0.0F, scoopKg = 0.0F, scoopM3 = 0.0F;
  float carryKg0 = 0.0F, carryKg1 = 0.0F, carryM = 0.0F;
  int dumpedG0 = 0;
  long long dump0 = 0;
  float pileBefore[kPileW * kPileL] = {};
  float pileX = 0.0F, pileZ = 0.0F;
  float pileMax = 0.0F, pileVol = 0.0F;
  float turnPeak = 0.0F, turnT = 0.0F, turnErr = 0.0F;
  float turnDisp = 0.0F;
  float side0 = 0.0F, sideM = 0.0F, sideErr = 0.0F;
  float profBefore[kProfN] = {};
  float roadX = 0.0F, roadZ0 = 0.0F;
  float pushLoadPeak = 0.0F;
  float pathDepth = 0.0F, rightRise = 0.0F, leftRise = 0.0F;
  bool pass[8] = {false, false, false, false, false, false, false, false};
  float lastPrint = 0.0F;
};
SkTest sk;
#ifdef RACER_TEST_CHALLENGE
// A pad nobody works on, with a goal that cannot be met: it must time out
// with nothing changed (the scoring never fires by itself).
Challenge chNeg;
struct ChRes {
  bool stockWon = false, laneWon = false;
  int stockMedal = 0, laneMedal = 0;
  float stockT = 0.0F, laneT = 0.0F;
  long long stockBase = 0, stockNow = 0, stockFull = 0, laneBase = 0, laneNow = 0;
};
ChRes chRes;
#endif
}  // namespace

void RacerGame::testSkidReport(const char* tag) {
  testHashReport(tag);
  testSkipNext = true;
  const SkidSteer& D = skid;
  long long now = Terrain::snowMassNowG();
  long long base = Terrain::snowMassBaseG();
  long long err = now + D.loadG[0] - base + Terrain::lostG();
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("MASS %s t=%.2f ground=%lldg load=%dg base=%lldg err=%lldg cut=%lld/%lld/%lldg dumped=%lldg cast=%lldg "
         "spilled=%lldg dropped=%lldg lost=%dg fill=%.0f%% chunks=%d refused=%d sync=%d frame avg=%.2fms max=%.2fms "
         "(%.1f fps) cpu avg=%.2fms max=%.2fms over %d frames (+%d report frames not timed)\n",
         tag, scoopClock, now, D.loadG[0], base, err, D.cutG[0], D.cutG[1], D.cutG[2], D.dumpedG, D.castG, D.spilledG,
         D.droppedG, Terrain::lostG(), D.fill() * 100.0F, Terrain::chunksInUse(), Terrain::refusedEdits(),
         Terrain::syncFills(), avgMs, testFrameMsMax, avgMs > 0.0F ? 1000.0F / avgMs : 0.0F, cpuMs, testCpuMsMax,
         testFrames, testSkippedFrames);
  {
    float k = 1000.0F / 294912000.0F;
    const unsigned int* w = testCostWorst;
    printf("COST %s worst-cpu frame ms: upd=%.2f skid=%.2f service=%.2f misc=%.2f ground=%.2f world=%.2f edits=%.2f "
           "draw=%.2f flush=%.2f (cubes=%.2f car=%.2f machines=%.2f) | skid max ms: drive %.2f pose+tracks %.2f "
           "attachment %.2f slump %.2f\n",
           tag, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k, w[5] * k, w[6] * k, w[7] * k, w[8] * k, w[9] * k,
           w[10] * k, w[11] * k, testLoaderMs[0], testLoaderMs[1], testLoaderMs[2], testLoaderMs[3]);
    for (int i = 0; i < kCostN; i++) testCostWorst[i] = 0;
    for (int i = 0; i < 4; i++) testLoaderMs[i] = 0.0F;
  }
  printf("SKHYD %s %s drive %.0f bar lift %.0f bar curl %.0f bar aux %.0f bar%s%s | aux pump %.0f L/min share %.2f | "
         "load %.0f kg (%.2f m3) | forces kN: load %.1f cut %.1f roll %.1f grade %.1f = %.1f grip %.1f | v %.2f m/s "
         "yaw rate %.2f rad/s scrub %.2f | arms %.2f m curl %.2f rad angle %.2f rad\n",
         tag, D.attach == SkidSteer::Bucket ? "BUCKET" : "BLADE", D.driveP * 1e-5F, D.liftP * 1e-5F, D.tiltP * 1e-5F,
         D.auxP * 1e-5F, D.stalled ? " STALL" : "", D.slipping ? " SLIP" : "", D.auxFlowLmin, D.flowShare, D.loadKg(),
         D.loadM3, D.fLoadN * 1e-3F, D.fCutN * 1e-3F, D.fRollN * 1e-3F, D.fGradeN * 1e-3F, D.fResN * 1e-3F,
         D.fTracN * 1e-3F, D.groundV, D.yawRate, D.scrub, D.armH, D.curl, D.angle);
  testFrameMsSum = 0.0F;
  testFrameMsMax = 0.0F;
  testCpuMsSum = 0.0F;
  testCpuMsMax = 0.0F;
  testFrames = 0;
}

void RacerGame::testSkidInput(float dt, SkidInput* in) {
  scoopClock += dt;
  sk.clock += dt;
  testPhaseClock += dt;
  SkidSteer& D = skid;
  auto phase = [&](int p, const char* name) {
#ifdef RACER_TEST_CHALLENGE
    // The pad is laid out ahead of the pose when the carry starts, the lane when the push starts.
    if (p == 12) challengeStart(Challenge::Stockpile, D.x, D.z, sk.yaw0);
    if (p == 22) {
      chRes.stockWon = challenge.state == Challenge::Won;
      chRes.stockMedal = challenge.medal();
      chRes.stockT = challenge.doneAt;
      chRes.stockBase = challenge.baseG;
      chRes.stockNow = challenge.nowG;
      testSkipNext = true;
      chRes.stockFull = challenge.measureNowG();
      challengeStart(Challenge::ClearLane, D.x, D.z, sk.yaw0);
    }
#endif
    sk.step = p;
    sk.clock = 0.0F;
    testPhase = p;
    testPhaseClock = 0.0F;
    say(name);
    printf("SKID step %d %s t=%.2f at (%.2f,%.2f) yaw %.2f arms %.2f curl %.2f angle %.2f load %.0f kg\n", p, name,
           scoopClock, D.x, D.z, D.yaw, D.armH, D.curl, D.angle, D.loadKg());
  };
  auto steer = [&](float v, float yawT) {
    float s = clampS(-2.5F * wrapA(D.yaw - yawT), -0.4F, 0.4F);
    in->trackL = clampS(v + s, -1.0F, 1.0F);
    in->trackR = clampS(v - s, -1.0F, 1.0F);
  };
  auto edgeTo = [&](float yWant) {
    float ye = D.edgePoint(0.0F).y;
    in->lift = clampS((yWant - ye) / kSkU * 5.0F, -1.0F, 1.0F);
  };
  auto solidAhead = [&]() {
    Vec4 p = D.trackPoint(D.edgeF() + 0.3F, 0.0F, 0.0F);
    return Terrain::solidTopAt(p.x, p.z);
  };
  auto armsTo = [&](float h) { in->lift = clampS((h - D.armH) * 4.0F, -1.0F, 1.0F); };
  auto curlTo = [&](float c) { in->tilt = clampS((c - D.curl) * 4.0F, -1.0F, 1.0F); };
  auto travelled = [&]() { return D.travelM - sk.trav0; };

#ifdef RACER_TEST_CHALLENGE
  if (chNeg.state == Challenge::Running) chNeg.update(dt);
#endif
  if (sk.step < 0) {
    testSkipNext = true;
    sk.yaw0 = D.yaw;
    sk.x0 = D.x;
    sk.z0 = D.z;
    Vec4 p = D.trackPoint(D.edgeF() + 1.0F, 0.0F, 0.0F);
    float top = Terrain::heightAt(p.x, p.z), solid = Terrain::solidTopAt(p.x, p.z);
    printf("SKID site: (%.2f,%.2f) yaw %.2f; snow depth ahead %.2f m; bucket %.2f m wide %.1f m3 heaped, blade %.2f m "
           "wide %.1f m3; mass %.0f kg; ground slope pitch %.3f roll %.3f\n",
           D.x, D.z, D.yaw, (top - solid) / kSkU, SkidSteer::kBucketWM, SkidSteer::kBucketCapM3, SkidSteer::kBladeWM,
           SkidSteer::kBladeCapM3, SkidSteer::kMassKg, D.pitch, D.roll);
    // Convert the work area's chunks to edited ones now, in a frame that is not timed.
    {
      Terrain::setSimCenter(D.x, D.z);
      for (int a = -8; a <= 26; a += 4)
        for (int b = -10; b <= 10; b += 4) {
          Vec4 q = D.trackPoint(static_cast<float>(a), 0.0F, static_cast<float>(b));
          Terrain::editColumn(Terrain::cellOf(q.x), Terrain::cellOf(q.z));
        }
    }
#ifdef RACER_TEST_CHALLENGE
    {
      float fx = sinf(sk.yaw0), fz = cosf(sk.yaw0), rx = cosf(sk.yaw0), rz = -sinf(sk.yaw0);
      float cx = D.x + (fx * 8.0F - rx * 9.0F) * kSkU, cz = D.z + (fz * 8.0F - rz * 9.0F) * kSkU;
      Terrain::editColumn(Terrain::cellOf(cx), Terrain::cellOf(cz));
      chNeg.setup(Challenge::Stockpile, cx, cz, sk.yaw0, 1.5F, 1.4F, 25.0F, 1000000, 0.0F);
      chNeg.begin();
    }
#endif
    testSkidReport("start");
    sk.trav0 = D.travelM;
    phase(10, "SCOOP SNOW");
    return;
  }
  if (scoopClock - sk.lastPrint >= 5.0F) {
    sk.lastPrint = scoopClock;
    printf("SK t=%.1f step %d at (%.2f,%.2f) yaw %.2f v %.2f arms %.2f curl %.2f angle %.2f load %.0f kg fill %.0f%% "
           "drive %.0f bar lift %.0f bar cut %.1f kN%s%s in lift %.2f tilt %.2f share %.2f loadG %d\n",
           scoopClock, sk.step, D.x, D.z, D.yaw, D.groundV, D.armH, D.curl, D.angle, D.loadKg(), D.fill() * 100.0F,
           D.driveP * 1e-5F, D.liftP * 1e-5F, D.fCutN * 1e-3F, D.stalled ? " STALL" : "", D.slipping ? " SLIP" : "",
           in->lift, in->tilt, D.flowShare, D.loadTotalG());
  }
  switch (sk.step) {
    case 10:  // bucket flat on the soil under the snow, drive in until it is full
      curlTo(0.0F);
      edgeTo(solidAhead() - 0.01F * kSkU);
      steer(0.45F, sk.yaw0);
      if (D.fill() >= 0.96F || travelled() > 9.0F || sk.clock > 40.0F) {
        sk.scoopFill = D.fill();
        sk.scoopKg = D.loadKg();
        sk.scoopM3 = D.loadM3;
        printf("SKID scooped %.0f kg (%.2f m3, %.0f%% of the heaped bucket) in %.1f m, cut force %.1f kN\n", sk.scoopKg,
               sk.scoopM3, sk.scoopFill * 100.0F, travelled(), D.fCutN * 1e-3F);
        testSkidReport("scooped");
        phase(11, "CURL");
      }
      break;
    case 11:  // stop, rack the bucket back to hold the load
      in->trackL = in->trackR = 0.0F;
      curlTo(0.50F);
      in->lift = 0.25F;
      if (D.curl >= 0.46F && sk.clock > 0.8F) {
        sk.carryKg0 = D.loadKg();
        sk.trav0 = D.travelM;
        phase(12, "CARRY");
      }
      break;
    case 12:  // arms up to carry height, then drive 4 m with the bucket held
      curlTo(0.50F);
      armsTo(0.80F);
      if (D.armH < 0.75F) {
        in->trackL = in->trackR = 0.0F;
        sk.trav0 = D.travelM;
      } else {
        steer(0.5F, sk.yaw0);
      }
      if (D.armH >= 0.75F && travelled() >= 4.0F) {
        sk.carryKg1 = D.loadKg();
        sk.carryM = travelled();
        printf("SKID carried %.1f m: %.0f kg -> %.0f kg (%.2f%% lost), lift %.0f bar\n", sk.carryM, sk.carryKg0,
               sk.carryKg1, sk.carryKg0 > 0.0F ? 100.0F * (sk.carryKg0 - sk.carryKg1) / sk.carryKg0 : 0.0F,
               D.liftP * 1e-5F);
        testSkidReport("carried");
        phase(13, "RAISE");
      }
      break;
    case 13:  // stop, raise to dump height
      in->trackL = in->trackR = 0.0F;
      curlTo(0.50F);
      armsTo(1.80F);
      if (D.armH >= 1.75F) {
        // Snapshot the ground where the load will land.
        sk.pileX = D.x;
        sk.pileZ = D.z;
        float f0 = D.edgeF() - 0.5F;
        for (int i = 0; i < kPileL; i++)
          for (int j = 0; j < kPileW; j++) {
            Vec4 p = D.trackPoint(f0 + 0.1F * static_cast<float>(i), 0.0F, -1.4F + 0.1F * static_cast<float>(j));
            sk.pileBefore[i * kPileW + j] = Terrain::heightAt(p.x, p.z);
          }
        sk.dump0 = D.dumpedG;
        phase(14, "DUMP");
      }
      break;
    case 14: {  // tip forward until the bucket is empty
      in->trackL = in->trackR = 0.0F;
      armsTo(1.80F);
      in->tilt = -1.0F;
      if (D.loadTotalG() == 0 || sk.clock > 10.0F) {
        in->tilt = 0.0F;
        // Let the pile settle a moment, then measure it against the snapshot.
        phase(15, "PILE SETTLES");
      }
      break;
    }
    case 15: {
      in->trackL = in->trackR = 0.0F;
      armsTo(1.80F);
      curlTo(-0.5F);
      if (sk.clock > 4.0F) {
        float f0 = D.edgeF() - 0.5F;
        float mx = 0.0F, vol = 0.0F;
        for (int i = 0; i < kPileL; i++)
          for (int j = 0; j < kPileW; j++) {
            Vec4 p = D.trackPoint(f0 + 0.1F * static_cast<float>(i), 0.0F, -1.4F + 0.1F * static_cast<float>(j));
            float rise = (Terrain::heightAt(p.x, p.z) - sk.pileBefore[i * kPileW + j]) / kSkU;
            if (rise > mx) mx = rise;
            if (rise > 0.0F) vol += rise * 0.01F;
          }
        sk.pileMax = mx;
        sk.pileVol = vol;
        printf("SKID dumped %lld g (%.0f kg): pile peak %.2f m, %.2f m3 above the snapshot in the 2.8 x 2.0 m patch\n",
               D.dumpedG - sk.dump0, static_cast<float>(D.dumpedG - sk.dump0) * 0.001F, mx, vol);
        testSkidReport("dumped");
        phase(16, "CLEAR");
      }
      break;
    }
    case 16:  // curl level, arms up out of the snow, back away from the pile, then stop
      curlTo(0.0F);
      armsTo(0.80F);
      if (sk.clock < 3.0F) {
        in->trackL = in->trackR = -0.5F;
      } else {
        in->trackL = in->trackR = 0.0F;
        if (fabsf(D.groundV) < 0.05F) {
          sk.x0 = D.x;
          sk.z0 = D.z;
          sk.turnPeak = 0.0F;
          phase(17, "TURN LEFT");
        }
      }
      break;
    case 17: {  // pivot turn to the left 90 degrees
      curlTo(0.0F);
      armsTo(0.80F);
      float e = wrapA(sk.yaw0 - 1.5707963F - D.yaw);
      in->trackL = clampS(e * 2.0F, -0.75F, 0.75F);
      in->trackR = -in->trackL;
      if (fabsf(D.yawRate) > sk.turnPeak) sk.turnPeak = fabsf(D.yawRate);
      if ((fabsf(e) < 0.03F && fabsf(D.yawRate) < 0.05F && sk.clock > 0.5F) || sk.clock > 12.0F) {
        sk.turnT = sk.clock;
        sk.turnErr = fabsf(e);
        float dx = (D.x - sk.x0) / kSkU, dz = (D.z - sk.z0) / kSkU;
        sk.turnDisp = sqrtf(dx * dx + dz * dz);
        printf("SKID pivot turn 90 deg in %.2f s: peak yaw rate %.2f rad/s, error %.3f rad, drifted %.2f m, drive "
               "%.0f bar\n", sk.turnT, sk.turnPeak, sk.turnErr, sk.turnDisp, D.driveP * 1e-5F);
        sk.trav0 = D.travelM;
        sk.side0 = 0.0F;
        phase(18, "SIDESTEP");
      }
      break;
    }
    case 18:  // 3 m along the new heading
      curlTo(0.0F);
      armsTo(0.80F);
      steer(0.6F, sk.yaw0 - 1.5707963F);
      if (travelled() >= 3.0F || sk.clock > 15.0F) {
        sk.sideM = travelled();
        phase(19, "TURN RIGHT");
      }
      break;
    case 19: {  // stop, then pivot back to the original heading
      curlTo(0.0F);
      armsTo(0.80F);
      float e = wrapA(sk.yaw0 - D.yaw);
      if (sk.clock < 0.8F || (sk.clock < 2.0F && fabsf(D.groundV) > 0.05F)) {
        in->trackL = in->trackR = 0.0F;
        break;
      }
      in->trackL = clampS(e * 2.0F, -0.75F, 0.75F);
      in->trackR = -in->trackL;
      if ((fabsf(e) < 0.03F && fabsf(D.yawRate) < 0.05F && sk.clock > 0.5F) || sk.clock > 12.0F) {
        sk.sideErr = fabsf(e);
        float dx = (D.x - sk.x0) / kSkU, dz = (D.z - sk.z0) / kSkU;
        printf("SKID sidestep: moved %.2f m along the row, %.2f m in total from the start, heading error %.3f rad\n",
               sk.sideM, sqrtf(dx * dx + dz * dz), sk.sideErr);
        testSkidReport("sidestep");
        phase(20, "SWAP TO BLADE");
      }
      break;
    }
    case 20:  // empty what the bucket scooped on the way, arms down, fit the angle blade
      in->trackL = in->trackR = 0.0F;
      if (D.loadTotalG() > SkidSteer::kSwapResidueG) {
        armsTo(1.60F);
        curlTo(0.30F);
        if (D.armH > 1.5F) in->tilt = -1.0F;
        if (sk.clock > 15.0F) {
          printf("SKID could not empty the bucket\n");
          phase(90, "DONE");
        }
      } else {
        curlTo(0.0F);
        armsTo(0.0F);
        if (D.armH < 0.05F && fabsf(D.curl) < 0.05F) {
          if (!D.setAttach(SkidSteer::Blade)) printf("SKID swap refused\n");
          phase(21, "ANGLE BLADE");
        }
      }
      break;
    case 21:  // swing the blade to 20 degrees (aux circuit), edge down
      in->trackL = in->trackR = 0.0F;
      in->aux = clampS((0.35F - D.angle) * 4.0F, -1.0F, 1.0F);
      edgeTo(solidAhead() - 0.01F * kSkU);
      if (D.angle >= 0.34F && sk.clock > 1.0F) {
        // The road: snapshot the surface across it 8 m on, -3.0 .. +3.5 m.
        sk.roadX = D.x;
        sk.roadZ0 = D.z;
        float fwdx = sinf(sk.yaw0), fwdz = cosf(sk.yaw0), rx = cosf(sk.yaw0), rz = -sinf(sk.yaw0);
        for (int k = 0; k < kProfN; k++) {
          float lat = -3.0F + 0.1F * static_cast<float>(k);
          float px = D.x + (fwdx * 9.5F + rx * lat) * kSkU, pz = D.z + (fwdz * 9.5F + rz * lat) * kSkU;
          sk.profBefore[k] = Terrain::heightAt(px, pz);
        }
        sk.trav0 = D.travelM;
        phase(22, "PUSH ROAD");
      }
      break;
    case 22:  // push 16 m: the angled blade casts the load off its right end
      in->aux = clampS((0.35F - D.angle) * 4.0F, -1.0F, 1.0F);
      edgeTo(solidAhead() - 0.01F * kSkU);
      steer(0.5F, sk.yaw0);
      if (D.loadKg() > sk.pushLoadPeak) sk.pushLoadPeak = D.loadKg();
      if (travelled() >= 16.0F || sk.clock > 60.0F) {
        printf("SKID pushed %.1f m: cut %lld g, cast %lld g off the trailing end, spilled %lld g, blade load peak "
               "%.0f kg, push %.0f bar, aux %.0f bar\n", travelled(), D.cutG[0] + D.cutG[1] + D.cutG[2], D.castG,
               D.spilledG, sk.pushLoadPeak, D.driveP * 1e-5F, D.auxP * 1e-5F);
        phase(23, "LIFT AND SETTLE");
      }
      break;
    case 23:
      in->trackL = in->trackR = 0.0F;
      in->lift = sk.clock < 1.2F ? 1.0F : 0.0F;
      if (sk.clock > 8.0F) {
        // Profile across the road at the sampled station.
        float fwdx = sinf(sk.yaw0), fwdz = cosf(sk.yaw0), rx = cosf(sk.yaw0), rz = -sinf(sk.yaw0);
        float depthSum = 0.0F;
        int depthN = 0;
        float rmax = -1e9F, lmax = -1e9F;
        for (int k = 0; k < kProfN; k++) {
          float lat = -3.0F + 0.1F * static_cast<float>(k);
          float px = sk.roadX + (fwdx * 9.5F + rx * lat) * kSkU, pz = sk.roadZ0 + (fwdz * 9.5F + rz * lat) * kSkU;
          float rise = (Terrain::heightAt(px, pz) - sk.profBefore[k]) / kSkU;
          if (fabsf(lat) <= 0.8F) {
            depthSum += rise;
            depthN++;
          }
          if (lat >= 1.3F && lat <= 3.0F && rise > rmax) rmax = rise;
          if (lat <= -1.3F && lat >= -3.0F && rise > lmax) lmax = rise;
        }
        sk.pathDepth = depthN ? depthSum / static_cast<float>(depthN) : 0.0F;
        sk.rightRise = rmax;
        sk.leftRise = lmax;
        char buf[420];
        int off = 0;
        for (int k = 0; k < kProfN && off < 380; k += 5) {
          float lat = -3.0F + 0.1F * static_cast<float>(k);
          float px = sk.roadX + (fwdx * 9.5F + rx * lat) * kSkU, pz = sk.roadZ0 + (fwdz * 9.5F + rz * lat) * kSkU;
          off += snprintf(buf + off, sizeof(buf) - off, " %.1f:%+.2f", lat, (Terrain::heightAt(px, pz) - sk.profBefore[k]) / kSkU);
        }
        printf("SKID road profile 9.5 m on (rise by lateral m, + = right):%s\n", buf);
        printf("SKID road: path (|lat|<=0.8 m) mean change %.2f m, right windrow peak +%.2f m, left peak +%.2f m\n",
               sk.pathDepth, sk.rightRise, sk.leftRise);
        testSkidReport("final");
        phase(90, "DONE");
      }
      break;
    case 90: {
      in->trackL = in->trackR = 0.0F;
      if (sk.clock < 0.1F) break;
      long long err = Terrain::snowMassNowG() + D.loadG[0] - Terrain::snowMassBaseG() + Terrain::lostG();
      bool bucketFull = sk.scoopFill >= 0.90F;
      bool carryOk = sk.carryKg0 > 0.0F && (sk.carryKg0 - sk.carryKg1) <= 0.01F * sk.carryKg0;
      bool dumpOk = (D.dumpedG - sk.dump0) >= static_cast<long long>(0.99F * sk.carryKg0 * 1000.0F) && sk.pileMax >= 0.10F;
      bool turnOk = sk.turnErr < 0.05F && sk.turnDisp < 0.6F && sk.turnPeak >= 1.0F;
      bool sideOk = fabsf(sk.sideM - 3.0F) < 0.4F && sk.sideErr < 0.05F;
      bool roadOk = sk.pathDepth <= -0.15F && sk.rightRise >= 0.08F && sk.leftRise < 0.5F * sk.rightRise && D.castG > 0;
      bool booksOk = err == 0;
      printf("SKID SUMMARY bucket fill %.0f%% %s | carry %.1f m, %.2f%% lost %s | dump %lld g, pile +%.2f m %s | pivot "
             "turn %.2f s at %.2f rad/s, drift %.2f m %s | sidestep %.2f m %s | angle blade %.2f rad, road mean %.2f m, "
             "windrow right +%.2f m left +%.2f m, cast %lld g %s | books err %lld g %s\n",
             sk.scoopFill * 100.0F, bucketFull ? "PASS" : "FAIL", sk.carryM,
             sk.carryKg0 > 0.0F ? 100.0F * (sk.carryKg0 - sk.carryKg1) / sk.carryKg0 : 0.0F, carryOk ? "PASS" : "FAIL",
             D.dumpedG - sk.dump0, sk.pileMax, dumpOk ? "PASS" : "FAIL", sk.turnT, sk.turnPeak, sk.turnDisp,
             turnOk ? "PASS" : "FAIL", sk.sideM, sideOk ? "PASS" : "FAIL", D.angle, sk.pathDepth, sk.rightRise,
             sk.leftRise, D.castG, roadOk ? "PASS" : "FAIL", err, booksOk ? "PASS" : "FAIL");
#ifdef RACER_TEST_CHALLENGE
      {
        testSkipNext = true;
        chRes.laneWon = challenge.state == Challenge::Won;
        chRes.laneMedal = challenge.medal();
        chRes.laneT = challenge.doneAt;
        chRes.laneBase = challenge.baseG;
        chRes.laneNow = challenge.nowG;
        bool stockOk = chRes.stockWon && chRes.stockMedal >= 1 && chRes.stockFull - chRes.stockBase >= 200000;
        bool laneOk = chRes.laneWon && chRes.laneMedal >= 1 &&
                      static_cast<float>(challenge.measureNowG()) <= challenge.frac * static_cast<float>(challenge.baseG);
        bool negOk = chNeg.state == Challenge::Failed && chNeg.baseG > 0 && chNeg.nowG == chNeg.baseG && chNeg.passes >= 2;
        printf("CHALLENGE SUMMARY stockpile %s in %.1f s medal %d (+%lld g, full re-measure +%lld g, goal %d g) | lane %s in %.1f s medal %d "
               "(%lld -> %lld g, full re-measure %lld g, goal %.0f%%) | untouched pad %s (%lld -> %lld g, %d passes)\n",
               stockOk ? "PASS" : "FAIL", chRes.stockT, chRes.stockMedal, chRes.stockNow - chRes.stockBase,
               chRes.stockFull - chRes.stockBase, 200000,
               laneOk ? "PASS" : "FAIL", chRes.laneT, chRes.laneMedal, chRes.laneBase, chRes.laneNow,
               challenge.measureNowG(), challenge.frac * 100.0F, negOk ? "PASS" : "FAIL", chNeg.baseG, chNeg.nowG,
               chNeg.passes);
      }
#endif
      phase(91, "SKID DONE");
      break;
    }
    default:
      in->trackL = in->trackR = 0.0F;
      break;
  }
}

}  // namespace Racer
#endif
