// RacerGame side of the motor grader (plan M13b): getting in and out, its pad
// mapping, camera and line drawing, and the RACER_TEST_GRADER script: the
// front wing plow clears a snow berm into a windrow, then the blade circle
// planes a 24 m strip of lumpy subgrade to a grade line (cut the mounds, fill
// the ruts) with the surplus cast to the shoulder.
#include <math.h>

#include "racer_game.hpp"
#include "racer_prof.hpp"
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
constexpr float kGrU = Terrain::kUnitsPerMetre;
float clampG(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

Vec4 RacerGame::graderDoorPoint() const {
  Vec4 p = grader.trackPoint(-2.0F, 0.0F, -2.1F);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearGrader() const {
  Vec4 d = graderDoorPoint();
  float dx = playerPos.x - d.x, dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < 2.6F * 2.6F) return true;
  dx = playerPos.x - grader.x;
  dz = playerPos.z - grader.z;
  return dx * dx + dz * dz < 3.0F * 3.0F;
}

void RacerGame::enterGrader() {
  inGrader = true;
  grader.v = 0.0F;
  camYaw = grader.yaw;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitGrader() {
  playerPos = graderDoorPoint();
  playerVelY = 0.0F;
  playerYaw = grader.yaw;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  inGrader = false;
  grader.v = 0.0F;
}

void RacerGame::updateInGrader(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  GraderInput in{};
#ifdef RACER_TEST_GRADER
  testGraderInput(dt, &in);
#else
  // Left stick: forward / back drives, left / right steers the front wheels.
  // Right stick: forward lowers and back raises the blade, left / right
  // swings the circle. L1 / L2 tilt the blade, R1 / R2 lower / raise the wing.
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  in.drive = -analog(l.v);
  in.steer = analog(l.h);
  in.lift = analog(r.v);
  in.circle = analog(r.h);
  in.tilt = (held.L1 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
  in.wing = (held.R1 ? 1.0F : 0.0F) - (held.R2 ? 1.0F : 0.0F);
  if (engine->pad.getClicked().L3 && !RACER_PROF_BLOCK_STICKS()) challengeKey(grader.x, grader.z, grader.yaw);
#endif
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) {
      grader.place(hx, hz, hyaw * 0.017453292F);
      grader.bladeH = Grader::kBladeMaxM;
    }
  }
  in.drive = 1.0F;
#endif
  grader.update(dt, in);
#ifdef RACER_TEST_HILL
  {
    // Clearance at the six tire contacts (the axle plane is at contact
    // height). The old probe was a 4 m half-length box whose front corners
    // sat 1.4 m ahead of the front axle, out over the slope.
    const float kU = Terrain::kUnitsPerMetre;
    const float fw[6] = {Grader::kFrontF, Grader::kFrontF, -2.8F, -2.8F, -4.0F, -4.0F};
    const float hg = 0.5F * Grader::kTrackM;
    float sy = sinf(grader.yaw), cy = cosf(grader.yaw);
    float worst = 1.0e9F;
    for (int i = 0; i < 6; i++) {
      float b = (i & 1) ? hg : -hg;
      float px = grader.x + (sy * fw[i] + cy * b) * kU;
      float pz = grader.z + (cy * fw[i] - sy * b) * kU;
      float plane = grader.baseY + tanf(grader.pitch) * fw[i] * kU - tanf(grader.roll) * b * kU;
      float c = (plane - Terrain::heightAt(px, pz)) / kU;
      if (c < worst) worst = c;
    }
    hillRecord("GRADER", grader.x, grader.baseY, grader.z, grader.v, worst, dt);
  }
#endif
  if (grader.relaxHeavy) ground.holdDetail();
#ifdef RACER_LOADER_TEST
  for (int i = 0; i < 4; i++) {
    float m = static_cast<float>(grader.costCyc[i]) * 1000.0F / 294912000.0F;
    if (m > testLoaderMs[i]) testLoaderMs[i] = m;
  }
#endif
}

void RacerGame::updateGraderCamera(float dt) {
  const Grader& D = grader;
  if (firstPerson) {
    Vec4 eye = D.trackPoint(-2.0F, 3.0F, -0.45F);
    float pitch = -0.28F;
    float cp = cosf(pitch);
    camPos = eye;
    camLook = Vec4(eye.x + sinf(D.yaw) * cp * 4.0F, eye.y + sinf(pitch) * 4.0F, eye.z + cosf(D.yaw) * cp * 4.0F);
    camYaw = D.yaw;
    return;
  }
#ifdef RACER_TEST_GRADER
  {
    if (testCamOverride) {
      camPos = testCamPos;
      camLook = testCamLook;
      return;
    }
    // Off the left rear, high, looking at the blade.
    Vec4 look = D.trackPoint(1.5F, 0.2F, 0.0F);
    Vec4 want = look + D.tR * -7.5F + D.tF * -9.0F;
    want.y = look.y + 7.0F;
    if (!testCamInit) {
      camPos = want;
      testCamInit = true;
    }
    camPos += (want - camPos) * (1.0F - expf(-2.0F * dt));
    camLook = look;
    keepGraderOutOfNearClip();
    return;
  }
#endif
  float d = D.yaw - camYaw;
  while (d > 3.14159265F) d -= 6.2831853F;
  while (d < -3.14159265F) d += 6.2831853F;
  camYaw += d * (1.0F - expf(-5.0F * dt));
  const float dist = 15.0F;
  Vec4 target = D.trackPoint(0.0F, 1.5F, 0.0F);
  Vec4 desired(target.x - sinf(camYaw) * dist, target.y + 6.0F, target.z - cosf(camYaw) * dist);
  camPos += (desired - camPos) * (1.0F - expf(-5.0F * dt));
  camLook = D.trackPoint(1.0F, 0.4F, 0.0F);
  keepGraderOutOfNearClip();
}

void RacerGame::keepGraderOutOfNearClip() {
  const Grader& D = grader;
  const float kMinCam = 9.5F;
  Vec4 pts[5] = {D.trackPoint(-2.0F, 3.2F, 0.0F), D.edgePoint(-1.8F), D.edgePoint(1.8F), D.trackPoint(-5.0F, 1.0F, 0.0F),
                 D.trackPoint(3.5F, 1.0F, 0.0F)};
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

// M14: the parked grader past 20 units: frame, engine, cab, blade and the
// six wheels as squares, about 70 lines instead of several hundred.
#ifndef RACER_GRADER_WIRE
// M17: rounded solid motor grader (Solid kit). -DRACER_GRADER_WIRE keeps lines.
void RacerGame::drawGraderSolid(bool far) {
  using namespace Solid;
  const Grader& D = grader;
  const Color yellow(236.0F, 180.0F, 28.0F), yellowD(196.0F, 146.0F, 22.0F);
  const Color dark(70.0F, 68.0F, 78.0F), tire(36.0F, 36.0F, 44.0F), hub(200.0F, 198.0F, 206.0F);
  const Color steel(176.0F, 176.0F, 186.0F), glass(92.0F, 128.0F, 160.0F), lipC(150.0F, 150.0F, 160.0F);
  const Color snowC(246.0F, 250.0F, 255.0F), dirtC(150.0F, 110.0F, 70.0F), rubC(150.0F, 144.0F, 140.0F);
  setLowDetail(far);
  const float hw = 0.5F * Grader::kBladeWM;
  Key key;
  key.add(D.origin); key.add(D.tF); key.add(D.tU); key.add(D.tR);
  key.add(D.steerA); key.add(D.wheelPhase); key.add(D.circle); key.add(D.wingH);
  key.add(D.edgeF(-hw)); key.add(D.edgeUp(-hw)); key.add(D.edgeLat(-hw));
  key.add(D.edgeF(hw)); key.add(D.edgeUp(hw)); key.add(D.edgeLat(hw));
  key.add(D.fill()); key.add(static_cast<float>(D.loadG[0] + 3 * D.loadG[1] + 7 * D.loadG[2]));
  key.add(far ? 1.0F : 0.0F); key.add(inGrader && firstPerson ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheGrader, key.v, key.n)) {
    const float k = kGrU;
    Frame F;
    F.set(D.origin, D.tF, D.tU, D.tR, k);
    auto TP = [&](float f, float u, float r) { return F.p(f, u, r); };
    shadow(F, 4.6F, 1.6F);
    const float wr = Grader::kWheelR;
    float spin = D.wheelPhase / wr;
    for (int s = -1; s <= 1; s += 2) {
      float rc = 1.15F * static_cast<float>(s);
      const float wf[3] = {Grader::kFrontF, -2.8F, -4.0F};
      for (int w = 0; w < 3; w++) {
        float ang = w == 0 ? D.steerA : 0.0F;
        V3 ax = unit(F.r * cosf(ang) - F.f * sinf(ang)) * static_cast<float>(s);
        wheel(TP(wf[w], wr, rc), ax, wr * k, 0.22F * k, spin, tire, hub);
      }
      cbox(F, -4.25F, -2.55F, wr - 0.12F, wr + 0.12F, rc - 0.42F * s - 0.08F, rc - 0.42F * s + 0.08F, 0.04F, dark);  // tandem
    }
    prism(TP(Grader::kFrontF, wr, -1.0F), TP(Grader::kFrontF, wr, 1.0F), 0.08F, k, 6, F.u, dark, false, false);
    // burn/realism: arched gooseneck main frame, front push plate, rear
    // engine with a hood sloping to the back, grille, lamps, rear block,
    // blade lift rams from the frame saddle to the circle.
    const Color black(34.0F, 34.0F, 40.0F), redL(220.0F, 40.0F, 40.0F);
    {
      const float tf[6] = {-1.0F, 0.8F, 2.0F, 3.0F, 3.9F, 4.25F};
      const float tu[6] = {1.50F, 1.55F, 1.85F, 1.95F, 1.75F, 1.40F};
      const float bf[6] = {-1.0F, 0.4F, 1.6F, 2.8F, 3.6F, 4.25F};
      const float bu[6] = {1.15F, 1.15F, 1.35F, 1.45F, 1.18F, 1.05F};
      sectionBeam(F, tf, tu, bf, bu, 6, -0.28F, 0.28F, yellow);
    }
    cbox(F, 4.20F, 4.36F, 0.60F, 1.38F, -0.85F, 0.85F, 0.0F, yellowD);
    cbox(F, -5.4F, -3.0F, 0.85F, 1.72F, -1.0F, 1.0F, 0.10F, yellow, true);
    {
      const float hf[5] = {-5.35F, -3.0F, -3.0F, -5.0F, -5.35F};
      const float hu[5] = {1.70F, 1.70F, 2.35F, 2.22F, 2.02F};
      extrude(F, hf, hu, 5, -0.90F, 0.90F, 0.08F, yellow);
    }
    quad(Body, TP(-5.405F, 1.00F, -0.60F), TP(-5.405F, 1.00F, 0.60F), TP(-5.405F, 1.62F, 0.60F), TP(-5.405F, 1.62F, -0.60F), black);
    for (int s = -1; s <= 1; s += 2) {
      float r = 0.82F * static_cast<float>(s);
      quad(Body, TP(-5.405F, 1.30F, r - 0.08F), TP(-5.405F, 1.30F, r + 0.08F), TP(-5.405F, 1.42F, r + 0.08F),
           TP(-5.405F, 1.42F, r - 0.08F), redL);
    }
    cbox(F, -5.65F, -5.38F, 0.55F, 1.00F, -0.95F, 0.95F, 0.0F, dark);
    prism(TP(-3.5F, 2.25F, 0.55F), TP(-3.5F, 2.80F, 0.55F), 0.05F, k, 6, F.f, black, false, true);
    cbox(F, 0.72F, 1.08F, 1.15F, 1.66F, -0.46F, 0.46F, 0.0F, yellowD);  // lift saddle
    for (int s = -1; s <= 1; s += 2)
      ramP(TP(0.90F, 1.56F, 0.46F * s), TP(0.45F, 0.99F, 0.72F * s), 0.065F, k, 0.45F, dark, steel, &F.f);
    if (!(inGrader && firstPerson)) cabin(F, -2.95F, -1.15F, 1.45F, 3.35F, -1.0F, 1.0F, dark, glass, 1.80F);
    prism(TP(Grader::kFrontF, wr, 0.0F), TP(3.6F, 1.30F, 0.0F), 0.13F, k, 6, F.r, yellow);
    const float cu = 0.95F;
    prism(TP(3.6F, 1.25F, 0.0F), TP(0.0F, cu + 0.05F, 0.0F), 0.08F, k, 6, F.r, yellowD);
    {
      // Circle: a short 16-sided drum.
      prism(TP(0.0F, cu - 0.08F, 0.0F), TP(0.0F, cu + 0.04F, 0.0F), 0.85F, k, 16, F.f, steel, false, true);
    }
    Frame B;
    {
      V3 b0 = TP(D.edgeF(-hw), D.edgeUp(-hw), D.edgeLat(-hw)), b1 = TP(D.edgeF(hw), D.edgeUp(hw), D.edgeLat(hw));
      B.set((b0 + b1) * 0.5F, F.f, F.u, unit(b1 - b0), k);
      const float bh = Grader::kBladeHM;
      const float bf[3] = {0.0F, -0.22F, -0.05F};
      const float bu[3] = {0.0F, 0.55F * bh, bh};
      openShell(B, bf, bu, 3, -hw, hw, yellow, lipC);
      float a = D.circle + 1.5708F;
      beam(TP(0.85F * sinf(a), cu, 0.85F * cosf(a)), B.p(-0.35F, 0.40F, 1.0F), 0.05F, k, dark);
      beam(TP(-0.85F * sinf(a), cu, -0.85F * cosf(a)), B.p(-0.35F, 0.40F, -1.0F), 0.05F, k, dark);
      float f = D.fill();
      if (f > 0.01F) {
        float hgt = clampG(f, 0.0F, 1.3F) * 0.5F;
        const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
        quad(Body, B.p(0.05F, hgt, -hw + 0.25F), B.p(0.85F * hgt + 0.05F, 0.0F, -hw + 0.25F),
             B.p(0.85F * hgt + 0.05F, 0.0F, hw - 0.25F), B.p(0.05F, hgt, hw - 0.25F), lc);
      }
    }
    {
      const float l0 = Grader::kWingLat0, l1 = Grader::kWingLat1;
      V3 e0 = v3(D.wingEdgePoint(l0)), e1 = v3(D.wingEdgePoint(l1));
      V3 t0 = e0 + F.u * (0.75F * k), t1 = e1 + F.u * (0.75F * k);
      quad(Body, e0, e1, t1, t0, yellow);
      beam(TP(3.6F, 1.30F, 0.0F), t0, 0.04F, k, dark);
      beam(TP(3.6F, 1.30F, 0.3F), TP(Grader::kWingF, D.wingH + 0.4F, 1.05F), 0.04F, k, dark);
    }
    cacheEnd(kCacheGrader);
  }
  setLowDetail(false);
  if (!inDozer && !inExcav && !inLoader && !inCar && !inAdt && !inSkid && !inGrader && !inCrane && !atBench && nearGrader())
    doorHint(graderDoorPoint());
}
#endif

void RacerGame::drawGraderFar() {
  const Grader& D = grader;
  Color yellow(240.0F, 190.0F, 30.0F);
  Color tire(36.0F, 36.0F, 44.0F);
  Color lipC(255.0F, 120.0F, 60.0F);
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
  const float wr = Grader::kWheelR;
  const float wf[3] = {Grader::kFrontF, -2.8F, -4.0F};
  for (int s = -1; s <= 1; s += 2) {
    float rc = 1.15F * static_cast<float>(s);
    for (int w = 0; w < 3; w++) {
      Vec4 a = TP(wf[w] - wr, 0.0F, rc), b = TP(wf[w] + wr, 0.0F, rc);
      Vec4 c = TP(wf[w] + wr, 2.0F * wr, rc), d = TP(wf[w] - wr, 2.0F * wr, rc);
      line(a, b, tire);
      line(b, c, tire);
      line(c, d, tire);
      line(d, a, tire);
    }
  }
  box(-1.0F, 4.2F, 1.15F, 1.45F, -0.30F, 0.30F, yellow);
  box(-5.4F, -3.0F, 0.85F, 2.35F, -1.0F, 1.0F, yellow);
  box(-2.95F, -1.15F, 1.45F, 3.35F, -1.0F, 1.0F, yellow);
  line(TP(Grader::kFrontF, wr, 0.0F), TP(3.6F, 1.30F, 0.0F), yellow);
  const float hw = 0.5F * Grader::kBladeWM;
  Vec4 e0 = TP(D.edgeF(-hw), D.edgeUp(-hw), D.edgeLat(-hw));
  Vec4 e1 = TP(D.edgeF(hw), D.edgeUp(hw), D.edgeLat(hw));
  Vec4 t0 = TP(D.edgeF(-hw) - 0.05F, D.edgeUp(-hw) + Grader::kBladeHM, D.edgeLat(-hw));
  Vec4 t1 = TP(D.edgeF(hw) - 0.05F, D.edgeUp(hw) + Grader::kBladeHM, D.edgeLat(hw));
  line(e0, e1, lipC);
  line(t0, t1, yellow);
  line(e0, t0, yellow);
  line(e1, t1, yellow);
}

void RacerGame::drawGrader() {
#ifndef RACER_GRADER_WIRE
  {
    float camD = 0.0F;
    if (!inGrader && !machineInView(grader.origin, 10.0F, &camD)) return;
    drawGraderSolid(!inGrader && camD > 20.0F);
    return;
  }
#endif
  // A parked machine far from the camera is not worth its few hundred lines
  // a frame (they cost the busy test scenes about half a millisecond), but
  // it must not vanish either (M13's 20 unit cut made it pop in and out as
  // the camera swung): outside the view cone it is skipped, past 20 units
  // it is drawn as a cheap outline (M14).
  if (!inGrader) {
    float camD = 0.0F;
    if (!machineInView(grader.origin, 10.0F, &camD)) return;
    if (camD > 20.0F) {
      drawGraderFar();
      return;
    }
  }
  const Grader& D = grader;
  Color yellow(240.0F, 190.0F, 30.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color tire(36.0F, 36.0F, 44.0F);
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
  // Wheels: a 12-gon each, the front pair turned by the steering, spokes turning.
  const float wr = Grader::kWheelR;
  auto wheel = [&](float fc, float rc, float ang, float spin) {
    float ca = cosf(ang), sa = sinf(ang);
    Vec4 o[12];
    for (int k = 0; k < 12; k++) {
      float a = static_cast<float>(k) / 12.0F * 6.2831853F;
      float lf = cosf(a) * wr, lu = sinf(a) * wr + wr;
      o[k] = TP(fc + lf * ca, lu, rc + lf * sa);
    }
    for (int k = 0; k < 12; k++) line(o[k], o[(k + 1) % 12], tire);
    Vec4 c = TP(fc, wr, rc);
    float a = spin;
    line(TP(fc + cosf(a) * wr * ca, wr + sinf(a) * wr, rc + cosf(a) * wr * sa), c, dark);
    line(TP(fc - cosf(a) * wr * ca, wr - sinf(a) * wr, rc - cosf(a) * wr * sa), c, dark);
    // tread width
    Vec4 t0 = TP(fc, 0.0F, rc - 0.22F), t1 = TP(fc, 0.0F, rc + 0.22F);
    line(t0, t1, tire);
  };
  float spin = D.wheelPhase / wr;
  for (int s = -1; s <= 1; s += 2) {
    float rc = 1.15F * static_cast<float>(s);
    wheel(Grader::kFrontF, rc, D.steerA, spin);
    wheel(-2.8F, rc, 0.0F, spin);
    wheel(-4.0F, rc, 0.0F, spin);
    // Tandem case joining the two rear wheels.
    line(TP(-2.8F, wr, rc), TP(-4.0F, wr, rc), dark);
  }
  line(TP(Grader::kFrontF, wr, -1.15F), TP(Grader::kFrontF, wr, 1.15F), dark);
  line(TP(-2.8F, wr, -1.15F), TP(-2.8F, wr, 1.15F), dark);
  line(TP(-4.0F, wr, -1.15F), TP(-4.0F, wr, 1.15F), dark);
  // Frame beam from the rear engine to the front, rear engine, cab over the tandem.
  box(-1.0F, 4.2F, 1.15F, 1.45F, -0.30F, 0.30F, yellow);
  box(-5.4F, -3.0F, 0.85F, 2.35F, -1.0F, 1.0F, yellow);
  box(-2.95F, -1.15F, 1.45F, 3.35F, -1.0F, 1.0F, yellow);
  line(TP(-2.95F, 3.35F, -1.0F), TP(-1.15F, 3.35F, 1.0F), dark);
  line(TP(-2.95F, 3.35F, 1.0F), TP(-1.15F, 3.35F, -1.0F), dark);
  // Front frame down to the axle.
  line(TP(Grader::kFrontF, wr, 0.0F), TP(3.6F, 1.30F, 0.0F), yellow);
  // Drawbar to the circle, the circle ring, the blade.
  const float cu = 0.95F;
  line(TP(3.6F, 1.25F, 0.0F), TP(0.0F, cu + 0.05F, 0.0F), yellow);
  {
    float cc = cosf(D.circle), sc = sinf(D.circle);
    Vec4 ring[16];
    for (int k = 0; k < 16; k++) {
      float a = static_cast<float>(k) / 16.0F * 6.2831853F;
      float lat = cosf(a) * 0.85F, fw = sinf(a) * 0.85F;
      ring[k] = TP(fw, cu, lat);
    }
    for (int k = 0; k < 16; k++) line(ring[k], ring[(k + 1) % 16], steel);
    const float hw = 0.5F * Grader::kBladeWM;
    // Moldboard: edge, top, ends and uprights, following the circle and tilt.
    auto B = [&](float s, float back, float up) {
      return TP(D.edgeF(s) - back, D.edgeUp(s) + up, D.edgeLat(s));
    };
    const float bh = Grader::kBladeHM;
    line(B(-hw, 0.0F, 0.0F), B(hw, 0.0F, 0.0F), lipC);
    line(B(-hw, 0.22F, 0.55F * bh), B(hw, 0.22F, 0.55F * bh), yellow);
    line(B(-hw, 0.05F, bh), B(hw, 0.05F, bh), yellow);
    for (int k = 0; k <= 6; k++) {
      float s = -hw + 2.0F * hw * static_cast<float>(k) / 6.0F;
      line(B(s, 0.0F, 0.0F), B(s, 0.22F, 0.55F * bh), yellow);
      line(B(s, 0.22F, 0.55F * bh), B(s, 0.05F, bh), yellow);
    }
    // Circle to the moldboard.
    line(TP(0.85F * sc * 0.0F + 0.85F * sinf(D.circle + 1.5708F), cu, 0.85F * cosf(D.circle + 1.5708F)),
         B(1.0F, 0.35F, 0.40F), dark);
    line(TP(-0.85F * sinf(D.circle + 1.5708F), cu, -0.85F * cosf(D.circle + 1.5708F)), B(-1.0F, 0.35F, 0.40F), dark);
    (void)cc;
    float f = D.fill();
    if (f > 0.01F) {
      float hgt = clampG(f, 0.0F, 1.3F) * 0.5F;
      const Color& lc = D.loadG[2] > D.loadG[1] ? rubC : (D.loadG[1] > D.loadG[0] / 4 ? dirtC : snowC);
      for (int k = 0; k <= 5; k++) {
        float s = -hw + 0.25F + (2.0F * hw - 0.5F) * static_cast<float>(k) / 5.0F;
        float hk = hgt * (1.0F - 0.5F * fabsf(s) / hw);
        line(B(s, -0.05F, hk), B(s, -0.85F * hk - 0.05F, 0.0F), lc);
      }
    }
  }
  // Wing plow on the right of the front: a strut to its inner end, edge and top.
  {
    const float l0 = Grader::kWingLat0, l1 = Grader::kWingLat1;
    Vec4 e0 = D.wingEdgePoint(l0), e1 = D.wingEdgePoint(l1);
    Vec4 t0 = Vec4(e0.x + D.tU.x * 0.75F * kGrU, e0.y + D.tU.y * 0.75F * kGrU, e0.z + D.tU.z * 0.75F * kGrU);
    Vec4 t1 = Vec4(e1.x + D.tU.x * 0.75F * kGrU, e1.y + D.tU.y * 0.75F * kGrU, e1.z + D.tU.z * 0.75F * kGrU);
    line(e0, e1, lipC);
    line(t0, t1, yellow);
    line(e0, t0, yellow);
    line(e1, t1, yellow);
    line(TP(3.6F, 1.30F, 0.0F), t0, dark);
    line(TP(3.6F, 1.30F, 0.3F), TP(Grader::kWingF, D.wingH + 0.4F, 1.05F), dark);
  }
  if (!inDozer && !inExcav && !inLoader && !inCar && !inAdt && !inSkid && !inGrader && !inCrane && !atBench && nearGrader()) {
    Vec4 d = graderDoorPoint();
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

#ifdef RACER_TEST_GRADER
namespace Racer {
namespace {
float wrapG(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}
// Lane frame (metres): f along the lane from the grader's start, r to the right.
constexpr float kX0 = 34.0F, kZ0 = -18.0F;           // world units of f = 0, r = 0
constexpr float kBermF0 = 3.0F, kBermF1 = 15.0F;     // snow berm along the wing's path
constexpr float kBermR0 = 1.3F, kBermR1 = 3.1F;
constexpr float kBermM = 0.40F;                      // berm height
constexpr float kStripF0 = 10.0F, kStripF1 = 52.0F;  // stripped to the soil, lumps inside
constexpr float kStripR0 = -2.4F, kStripR1 = 2.9F;
constexpr float kWinF0 = 24.0F, kWinF1 = 46.0F;      // graded window (the blade is down from 22)
constexpr float kWinR = 1.5F;
constexpr float kPlaneBelowM = 0.02F;                // the grade line sits this far below the natural subgrade
constexpr float kSlabM = 3.2F;
constexpr int kWinNF = 89, kWinNR = 13;              // 0.25 m samples
constexpr int kWingNF = 25, kWingNR = 19;            // wing window: f 5..11 step 0.25, r 0.5..5.0 step 0.25

float lumpM(float f, float r) {
  float h = 0.0F;
  static const float mf[4] = {26.0F, 31.5F, 37.0F, 42.5F};
  static const float mr[4] = {-0.7F, 0.6F, -0.4F, 0.8F};
  for (int j = 0; j < 4; j++) {
    float df = f - mf[j], dr = r - mr[j];
    float d2 = (df * df + dr * dr) / (1.1F * 1.1F);
    if (d2 < 1.0F) h += 0.12F * (1.0F - d2) * (1.0F - d2);
    float c = mf[j] + 2.6F;
    float af = fabsf(f - c);
    if (af < 0.45F && fabsf(r) < 1.9F) {
      float t = (0.45F - af) / 0.1F;
      if (t > 1.0F) t = 1.0F;
      float e = (1.9F - fabsf(r)) / 0.2F;
      if (e > 1.0F) e = 1.0F;
      h -= 0.06F * t * e;
    }
  }
  return h;
}

struct GrTest {
  int step = -1;
  float clock = 0.0F;
  int slab = 0, nSlab = 0;
  float lastPrint = 0.0F;
  // Setup books.
  long long relaxedG = 0;
  int relaxPassMax = 0;
  long long stripG = 0;            // snow removed from the work lane before the test
  long long soilBase = 0;
  double sumF = 0, sumR = 0, sumH = 0, sumFH = 0, sumRH = 0, sumFF = 0, sumRR = 0;
  int sumN = 0;
  float planeY = 0.0F, planeSf = 0.0F, planeSr = 0.0F;  // world units, units per metre
  float fCen = 0.5F * (kWinF0 + kWinF1);
  float before[kWinNF * kWinNR] = {};
  float snowBefore[kWingNF * kWingNR] = {};
  float errBeforeRms = 0.0F, errBeforeMax = 0.0F;
  // Results.
  float errAfterRms = 0.0F, errAfterMax = 0.0F, within5 = 0.0F;
  float laneSnowM = 0.0F, windrowRise = 0.0F, laneBefore = 0.0F;
  long long cut0[3] = {0, 0, 0}, fill0[3] = {0, 0, 0};
  long long soilErr = 0, snowErr = 0;
  float gradeV0 = 0.0F;
  bool pass[8] = {false, false, false, false, false, false, false, false};
};
GrTest gt;

// The grade line: the natural subgrade (the generated ground under the snow) less 2 cm.
float planeAt(float wx, float wz) {
  float snow = 0.45F + 0.10F * sinf(wx * 0.21F) * cosf(wz * 0.17F);
  return Terrain::generator(wx, wz) - (snow + kPlaneBelowM) * kGrU;
}

long long soilMassBox() {
  int ix0 = Terrain::cellOf(kX0 + kStripR0 * kGrU), ix1 = Terrain::cellOf(kX0 + kStripR1 * kGrU);
  int iz0 = Terrain::cellOf(kZ0 + kStripF0 * kGrU), iz1 = Terrain::cellOf(kZ0 + kStripF1 * kGrU);
  long long sum = 0;
  Terrain::Column col;
  for (int iz = iz0; iz <= iz1; iz++)
    for (int ix = ix0; ix <= ix1; ix++) {
      Terrain::columnAt(ix, iz, &col);
      for (int k = 0; k < col.n; k++)
        if (col.s[k].mat == Terrain::MatSoil) sum += col.s[k].massG;
    }
  return sum;
}

// Snow depth over the soil at a world point (m).
float snowDepthAt(float wx, float wz) { return (Terrain::heightAt(wx, wz) - Terrain::solidTopAt(wx, wz)) / kGrU; }

void prepSlab(int k) {
  float fA = kStripF0 + kSlabM * static_cast<float>(k), fB = fA + kSlabM;
  float fMid = 0.5F * (fA + fB);
  if (fA >= kStripF1) return;
  Terrain::setSimCenter(kX0 + 0.5F * (kStripR0 + kStripR1) * kGrU, kZ0 + fMid * kGrU);
  int ix0 = Terrain::cellOf(kX0 + kStripR0 * kGrU), ix1 = Terrain::cellOf(kX0 + kStripR1 * kGrU);
  int iz0 = Terrain::cellOf(kZ0 + fA * kGrU), iz1 = Terrain::cellOf(kZ0 + fB * kGrU) - 1;
  const float cellA = Terrain::kCellAreaM2;
  for (int iz = iz0; iz <= iz1; iz++) {
    float zc = Terrain::cellCentre(iz);
    float f = (zc - kZ0) / kGrU;
    if (f > kStripF1) break;
    for (int ix = ix0; ix <= ix1; ix++) {
      float xc = Terrain::cellCentre(ix);
      float r = (xc - kX0) / kGrU;
      // Strip the snow to the soil.
      float top = Terrain::solidTopAt(xc, zc);
      int g = Terrain::carveAbove(ix, iz, top, Terrain::MatSnow, 1 << 28);
      gt.stripG += g;
      float lh = lumpM(f, r);
      if (lh > 0.002F) {
        int want = static_cast<int>(lh * cellA * 1500.0F * 1000.0F + 0.5F);
        Terrain::deposit(ix, iz, Terrain::MatSoil, want, 1500);
      } else if (lh < -0.002F) {
        float y = Terrain::heightAt(xc, zc) + lh * kGrU;
        Terrain::carveAbove(ix, iz, y, Terrain::MatSoil, 1 << 28);
      }
    }
  }
}

// Settle what the prep left standing (the berm, the snow walls at the cut lane's edges) so the game's own ridge
// check finds nothing to slump during the timed run.
int relaxSlab(int k, int* passes) {
  float fA = 2.5F + kSlabM * static_cast<float>(k), fB = fA + kSlabM + 0.5F;
  Terrain::setSimCenter(kX0 + 0.4F * kGrU, kZ0 + 0.5F * (fA + fB) * kGrU);
  int ix0 = Terrain::cellOf(kX0 - 3.0F * kGrU), ix1 = Terrain::cellOf(kX0 + 3.7F * kGrU);
  int iz0 = Terrain::cellOf(kZ0 + fA * kGrU), iz1 = Terrain::cellOf(kZ0 + fB * kGrU);
  int total = 0;
  for (int p = 0; p < 40; p++) {
    int n1 = Terrain::ridgeFail(ix0, iz0, ix1, iz1);
    int n2 = Terrain::relax(ix0, iz0, ix1, iz1, 4);
    total += n2;
    if (passes) *passes = p + 1;
    if (n1 == 0 && n2 == 0) break;
  }
  return total;
}

void prepBerm(int k) {
  float fA = kBermF0 + kSlabM * static_cast<float>(k), fB = fA + kSlabM;
  if (fA >= kBermF1) return;
  if (fB > kBermF1) fB = kBermF1;
  Terrain::setSimCenter(kX0 + 2.2F * kGrU, kZ0 + 0.5F * (fA + fB) * kGrU);
  int ix0 = Terrain::cellOf(kX0 + kBermR0 * kGrU), ix1 = Terrain::cellOf(kX0 + kBermR1 * kGrU);
  int iz0 = Terrain::cellOf(kZ0 + fA * kGrU), iz1 = Terrain::cellOf(kZ0 + fB * kGrU) - 1;
  int want = static_cast<int>(kBermM * Terrain::kCellAreaM2 * 250.0F * 1000.0F + 0.5F);
  for (int iz = iz0; iz <= iz1; iz++)
    for (int ix = ix0; ix <= ix1; ix++) gt.stripG -= Terrain::deposit(ix, iz, Terrain::MatSnow, want, 250);
}
}  // namespace

void RacerGame::testGraderReport(const char* tag) {
  testSkipNext = true;
  const Grader& D = grader;
  long long now = Terrain::snowMassNowG();
  long long base = Terrain::snowMassBaseG();
  long long err = now + D.loadG[0] + D.wingG[0] - base + gt.stripG + Terrain::lostG();
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("MASS %s t=%.2f ground=%lldg load=%dg base=%lldg err=%lldg cut=%lld/%lld/%lldg filled=%lld/%lld/%lldg "
         "cast=%lldg spilled=%lldg dropped=%lldg wing=%lld/%lldg lost=%dg fill=%.0f%% chunks=%d refused=%d sync=%d "
         "frame avg=%.2fms max=%.2fms (%.1f fps) cpu avg=%.2fms max=%.2fms over %d frames (+%d report frames not timed)\n",
         tag, scoopClock, now, D.loadG[0], base, err, D.cutG[0], D.cutG[1], D.cutG[2], D.filledG[0], D.filledG[1],
         D.filledG[2], D.castG, D.spilledG, D.droppedG, D.wingCutG, D.wingPlacedG, Terrain::lostG(), D.fill() * 100.0F,
         Terrain::chunksInUse(), Terrain::refusedEdits(), Terrain::syncFills(), avgMs, testFrameMsMax,
         avgMs > 0.0F ? 1000.0F / avgMs : 0.0F, cpuMs, testCpuMsMax, testFrames, testSkippedFrames);
  {
    float k = 1000.0F / 294912000.0F;
    const unsigned int* w = testCostWorst;
    printf("COST %s worst-cpu frame ms: upd=%.2f grader=%.2f service=%.2f misc=%.2f ground=%.2f world=%.2f edits=%.2f "
           "draw=%.2f flush=%.2f (cubes=%.2f car=%.2f machines=%.2f) | grader max ms: drive %.2f pose+wheels %.2f "
           "blade+wing %.2f slump %.2f\n",
           tag, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k, w[5] * k, w[6] * k, w[7] * k, w[8] * k, w[9] * k,
           w[10] * k, w[11] * k, testLoaderMs[0], testLoaderMs[1], testLoaderMs[2], testLoaderMs[3]);
    for (int i = 0; i < kCostN; i++) testCostWorst[i] = 0;
    for (int i = 0; i < 4; i++) testLoaderMs[i] = 0.0F;
  }
  printf("GRHYD %s drive %.0f bar lift %.0f bar circle %.0f bar wing %.0f bar%s%s | load %.0f kg (%.2f m3) | forces kN: "
         "load %.1f cut %.1f wing %.1f roll %.1f grade %.1f = %.1f grip %.1f | v %.2f m/s steer %.2f rad yaw rate "
         "%.3f | blade %.2f m tilt %.3f circle %.2f wing %.2f\n",
         tag, D.driveP * 1e-5F, D.liftP * 1e-5F, D.circleP * 1e-5F, D.wingP * 1e-5F, D.stalled ? " STALL" : "",
         D.slipping ? " SLIP" : "", D.loadKg(), D.loadM3, D.fLoadN * 1e-3F, D.fCutN * 1e-3F, D.fWingN * 1e-3F,
         D.fRollN * 1e-3F, D.fGradeN * 1e-3F, D.fResN * 1e-3F, D.fTracN * 1e-3F, D.v, D.steerA, D.yawRate, D.bladeH,
         D.tilt, D.circle, D.wingH);
  testFrameMsSum = 0.0F;
  testFrameMsMax = 0.0F;
  testCpuMsSum = 0.0F;
  testCpuMsMax = 0.0F;
  testFrames = 0;
}

void RacerGame::testGraderInput(float dt, GraderInput* in) {
  scoopClock += dt;
  gt.clock += dt;
  testPhaseClock += dt;
  Grader& D = grader;
  auto phase = [&](int p, const char* name) {
    gt.step = p;
    gt.clock = 0.0F;
    testPhase = p;
    testPhaseClock = 0.0F;
    say(name);
    printf("GRADER step %d %s t=%.2f at (%.2f,%.2f) yaw %.2f f=%.1f m blade %.2f circle %.2f wing %.2f load %.0f kg\n", p,
           name, scoopClock, D.x, D.z, D.yaw, (D.z - kZ0) / kGrU, D.bladeH, D.circle, D.wingH, D.loadKg());
  };
  auto fNow = [&]() { return (D.z - kZ0) / kGrU; };
  auto rNow = [&]() { return (D.x - kX0) / kGrU; };
  auto hold = [&](float v) {
    in->drive = v;
    in->steer = clampG(-(2.0F * wrapG(D.yaw) + 0.25F * rNow()), -0.30F, 0.30F);
  };
  auto circleTo = [&](float c) { in->circle = clampG((c - D.circle) * 4.0F, -1.0F, 1.0F); };
  // The blade follows the grade line: the mean of the two end errors drives
  // the lift, their difference the tilt.
  auto graded = [&](float* eMid) {
    Vec4 pl = D.edgePoint(-1.7F), pr = D.edgePoint(1.7F);
    float eL = (pl.y - planeAt(pl.x, pl.z)) / kGrU, eR = (pr.y - planeAt(pr.x, pr.z)) / kGrU;
    float em = 0.5F * (eL + eR), ed = eR - eL;
    in->lift = fabsf(em) < 0.002F ? 0.0F : clampG(-em * 12.0F, -1.0F, 1.0F);
    in->tilt = fabsf(ed) < 0.004F ? 0.0F : clampG(-ed * 5.0F, -1.0F, 1.0F);
    if (eMid) *eMid = em;
  };
  if (gt.step < 0) {
    testSkipNext = true;
    gt.nSlab = static_cast<int>((kStripF1 - kStripF0) / kSlabM) + 1;
    gt.slab = 0;
    printf("GRADER site: lane from (%.2f,%.2f), %.0f m strip (f %.0f..%.0f) graded window f %.0f..%.0f, lumps 4 mounds "
           "+ 4 ruts, berm %.0f m of snow %.2f m high; blade %.2f m, wing %.2f m; mass %.0f kg\n",
           kX0, kZ0, kStripF1 - kStripF0, kStripF0, kStripF1, kWinF0, kWinF1, kBermF1 - kBermF0, kBermM,
           Grader::kBladeWM, Grader::kWingLat1 - Grader::kWingLat0, Grader::kMassKg);
    // The berm first (snow), then the strip slabs, one per untimed frame.
    for (int k = 0; k < 5; k++) prepBerm(k);
    gt.step = 1;
    return;
  }
  if (gt.step == 1) {
    testSkipNext = true;
    prepSlab(gt.slab);
    gt.slab++;
    if (gt.slab >= gt.nSlab) {
      // Plane through the natural subgrade (least squares, before the lumps matter: the lumps are
      // excluded by sampling them as well, so it is fitted to the stripped heights).
      gt.slab = 0;
      phase(3, "SETTLE THE SNOW");
    }
    return;
  }
  if (gt.step == 3) {
    testSkipNext = true;
    int passes = 0;
    long long g = relaxSlab(gt.slab, &passes);
    gt.relaxedG += g;
    if (passes > gt.relaxPassMax) gt.relaxPassMax = passes;
    gt.slab++;
    if (gt.slab * kSlabM + 2.5F >= kStripF1 + 1.0F) {
      printf("GRADER snow settled: %lld g slumped in the prep, worst slab took %d passes\n", gt.relaxedG, gt.relaxPassMax);
      phase(2, "MEASURE");
    }
    return;
  }
  if (gt.step == 2) {
    testSkipNext = true;
    Terrain::setSimCenter(kX0 + 0.0F, kZ0 + 0.5F * (kWinF0 + kWinF1) * kGrU);
    float s2 = 0.0F;
    float mx = 0.0F;
    for (int i = 0; i < kWinNF; i++)
      for (int j = 0; j < kWinNR; j++) {
        float f = kWinF0 + 0.25F * static_cast<float>(i), r = -kWinR + 0.25F * static_cast<float>(j);
        float wx = kX0 + r * kGrU, wz = kZ0 + f * kGrU;
        float h = Terrain::heightAt(wx, wz);
        gt.before[i * kWinNR + j] = h;
        float e = (h - planeAt(wx, wz)) / kGrU;
        s2 += e * e;
        if (fabsf(e) > mx) mx = fabsf(e);
      }
    gt.errBeforeRms = sqrtf(s2 / static_cast<float>(kWinNF * kWinNR));
    gt.errBeforeMax = mx;
    float sn = 0.0F;
    for (int i = 0; i < kWingNF; i++)
      for (int j = 0; j < kWingNR; j++) {
        float f = 5.0F + 0.25F * static_cast<float>(i), r = 0.5F + 0.25F * static_cast<float>(j);
        gt.snowBefore[i * kWingNR + j] = snowDepthAt(kX0 + r * kGrU, kZ0 + f * kGrU);
      }
    for (int i = 0; i < kWingNF; i++)
      for (int j = 0; j < 7; j++) sn += gt.snowBefore[i * kWingNR + 3 + j];  // r 1.25..3.0
    gt.laneBefore = sn / static_cast<float>(kWingNF * 7);
    gt.soilBase = soilMassBox();
    Terrain::setSimCenter(D.x, D.z);
    printf("GRADER prepared: stripped %lld g of snow, grade line %.0f mm under the natural subgrade; before: rms %.1f "
           "mm max %.1f mm over the %.0f m x %.1f m window; berm lane snow %.2f m; soil in the strip %lld g\n",
           gt.stripG, kPlaneBelowM * 1000.0F, gt.errBeforeRms * 1000.0F,
           gt.errBeforeMax * 1000.0F, kWinF1 - kWinF0, 2.0F * kWinR, gt.laneBefore, gt.soilBase);
    testGraderReport("start");
    phase(10, "ARM WING AND CIRCLE");
    return;
  }
  if (scoopClock - gt.lastPrint >= 5.0F) {
    gt.lastPrint = scoopClock;
    printf("GR t=%.1f step %d f %.1f r %.2f yaw %.3f v %.2f blade %.2f tilt %.3f circle %.2f wing %.2f load %.0f kg fill "
           "%.0f%% drive %.0f bar cut %.1f wing %.1f kN%s%s\n",
           scoopClock, gt.step, fNow(), rNow(), D.yaw, D.v, D.bladeH, D.tilt, D.circle, D.wingH, D.loadKg(),
           D.fill() * 100.0F, D.driveP * 1e-5F, D.fCutN * 1e-3F, D.fWingN * 1e-3F, D.stalled ? " STALL" : "",
           D.slipping ? " SLIP" : "");
  }
  if (gt.step >= 11 && gt.step <= 14 && gt.clock > 60.0F) {
    printf("GRADER step %d timed out at f %.1f\n", gt.step, fNow());
    phase(15, "LIFT AND SETTLE");
  }
  switch (gt.step) {
    case 10:  // wing down, circle to 30 degrees, blade up
      in->drive = 0.0F;
      in->wing = 1.0F;
      in->lift = clampG((0.45F - D.bladeH) * 4.0F, -1.0F, 1.0F);
      circleTo(0.52F);
      if (D.wingH <= Grader::kWingMinM + 0.01F && fabsf(D.circle - 0.52F) < 0.02F) phase(11, "PLOW THE BERM");
      break;
    case 11:  // wing plow the berm
      hold(0.45F);
      in->wing = 1.0F;
      circleTo(0.52F);
      in->lift = clampG((0.45F - D.bladeH) * 4.0F, -1.0F, 1.0F);
      if (fNow() >= 12.0F) {
        printf("GRADER plowed: wing cut %lld g, placed %lld g, wing resistance peak seen %.1f kN, drive %.0f bar\n",
               D.wingCutG, D.wingPlacedG, D.fWingN * 1e-3F, D.driveP * 1e-5F);
        testGraderReport("plowed");
        phase(12, "WING UP, BLADE DOWN");
      }
      break;
    case 12:  // wing up, blade down onto the grade line, carry on to the window
      hold(0.30F);
      in->wing = -1.0F;
      circleTo(0.52F);
      if (fNow() < 15.5F) in->lift = clampG((0.45F - D.bladeH) * 4.0F, -1.0F, 1.0F);
      else graded(nullptr);
      if (fNow() >= kWinF0 - 1.5F) {
        gt.cut0[0] = D.cutG[0]; gt.cut0[1] = D.cutG[1]; gt.cut0[2] = D.cutG[2];
        gt.fill0[0] = D.filledG[0]; gt.fill0[1] = D.filledG[1]; gt.fill0[2] = D.filledG[2];
        testGraderReport("blade down");
        phase(13, "GRADE THE STRIP");
      }
      break;
    case 13: {  // grade
      hold(0.30F);
      in->wing = -1.0F;
      circleTo(0.52F);
      float em = 0.0F;
      graded(&em);
      if (fNow() >= kWinF1 + 0.5F) {
        printf("GRADER graded: cut %lld g, filled %lld g, cast %lld g, in the blade %.0f kg, drive %.0f bar\n",
               D.cutG[1] - gt.cut0[1], D.filledG[1] - gt.fill0[1], D.castG, D.loadKg(), D.driveP * 1e-5F);
        testGraderReport("graded");
        phase(14, "FINISH PASS");
      }
      break;
    }
    case 14:  // carry on a few metres past the window, blade still on the line
      hold(0.30F);
      in->wing = -1.0F;
      circleTo(0.52F);
      graded(nullptr);
      if (fNow() >= kWinF1 + 3.5F) phase(15, "LIFT AND SETTLE");
      break;
    case 15:  // stop, lift the blade clear, let the windrow settle
      in->drive = 0.0F;
      in->lift = clampG((0.40F - D.bladeH) * 4.0F, -1.0F, 1.0F);
      if (gt.clock > 5.0F) phase(16, "MEASURE");
      break;
    case 16: {
      testSkipNext = true;
      float s2 = 0.0F, mx = 0.0F, worstF = 0.0F, worstR = 0.0F, worstE = 0.0F;
      int ok = 0, nSamp = 0;
      for (int i = 0; i < kWinNF; i++)
        for (int j = 0; j < kWinNR; j++) {
          float f = kWinF0 + 0.25F * static_cast<float>(i), r = -kWinR + 0.25F * static_cast<float>(j);
          float wx = kX0 + r * kGrU, wz = kZ0 + f * kGrU;
          float e = (Terrain::heightAt(wx, wz) - planeAt(wx, wz)) / kGrU;
          s2 += e * e;
          if (fabsf(e) > mx) {
            mx = fabsf(e);
            worstF = f;
            worstR = r;
            worstE = e;
          }
          if (fabsf(e) <= 0.05F) ok++;
          nSamp++;
        }
      gt.errAfterRms = sqrtf(s2 / static_cast<float>(nSamp));
      gt.errAfterMax = mx;
      printf("GRADER worst sample f=%.2f r=%.2f e=%+.1f mm\n", worstF, worstR, worstE * 1000.0F);
      gt.within5 = 100.0F * static_cast<float>(ok) / static_cast<float>(nSamp);
      // Wing: snow depth in the lane the wing swept, and the windrow beyond it.
      float lane = 0.0F, wmax = 0.0F, wbefore = 0.0F;
      for (int i = 0; i < kWingNF; i++)
        for (int j = 0; j < kWingNR; j++) {
          float f = 5.0F + 0.25F * static_cast<float>(i), r = 0.5F + 0.25F * static_cast<float>(j);
          float d = snowDepthAt(kX0 + r * kGrU, kZ0 + f * kGrU);
          if (j >= 3 && j < 10) lane += d;
          if (j >= 11) {
            if (d > wmax) wmax = d;
            if (gt.snowBefore[i * kWingNR + j] > wbefore) wbefore = gt.snowBefore[i * kWingNR + j];
          }
        }
      gt.laneSnowM = lane / static_cast<float>(kWingNF * 7);
      gt.windrowRise = wmax - wbefore;
      gt.soilErr = soilMassBox() + D.loadG[1] + D.wingG[1] - gt.soilBase;
      gt.snowErr = Terrain::snowMassNowG() + D.loadG[0] + D.wingG[0] - Terrain::snowMassBaseG() + gt.stripG + Terrain::lostG();
      printf("GRADER result: grade error rms %.1f mm (was %.1f), max %.1f mm (was %.1f), %.1f%% of samples within 50 mm; "
             "lane snow %.2f m (was %.2f), windrow rose %.2f m; soil books %lld g, snow books %lld g\n",
             gt.errAfterRms * 1000.0F, gt.errBeforeRms * 1000.0F, gt.errAfterMax * 1000.0F, gt.errBeforeMax * 1000.0F,
             gt.within5, gt.laneSnowM, gt.laneBefore, gt.windrowRise, gt.soilErr, gt.snowErr);
      testGraderReport("end");
      phase(90, "SUMMARY");
      break;
    }
    case 90: {
      testSkipNext = true;
      bool wingOk = gt.laneSnowM <= 0.12F && gt.windrowRise >= 0.25F && D.wingCutG > 0;
      bool gradeOk = gt.errAfterMax <= 0.06F && gt.within5 >= 99.0F && gt.errAfterRms <= 0.025F && gt.errAfterRms * 2.0F <= gt.errBeforeRms && gt.errAfterMax * 2.0F <= gt.errBeforeMax;
      bool moveOk = (D.cutG[1] - gt.cut0[1]) > 0 && (D.filledG[1] - gt.fill0[1]) > 0;
      bool booksOk = gt.soilErr >= -50 && gt.soilErr <= 50 && gt.snowErr == 0;
      printf("GRADER SUMMARY wing plow: lane snow %.2f m (was %.2f), windrow +%.2f m, %lld g moved %s | blade grade: rms "
             "%.1f mm max %.1f mm (was %.1f / %.1f), %.0f%% within 50 mm %s | cut %lld g filled %lld g cast %lld g %s | "
             "books soil %lld g snow %lld g %s\n",
             gt.laneSnowM, gt.laneBefore, gt.windrowRise, D.wingCutG, wingOk ? "PASS" : "FAIL", gt.errAfterRms * 1000.0F,
             gt.errAfterMax * 1000.0F, gt.errBeforeRms * 1000.0F, gt.errBeforeMax * 1000.0F, gt.within5,
             gradeOk ? "PASS" : "FAIL", D.cutG[1] - gt.cut0[1], D.filledG[1] - gt.fill0[1], D.castG,
             moveOk ? "PASS" : "FAIL", gt.soilErr, gt.snowErr, booksOk ? "PASS" : "FAIL");
      phase(91, "GRADER DONE");
      break;
    }
    default:
      in->drive = 0.0F;
      break;
  }
}

}  // namespace Racer
#endif
