// RacerGame side of the crane service truck (plan M13c): getting in and out,
// its pad mapping, camera and line drawing, the spare-parts crate that rides
// on its bed (hooked, swung and set down by the crane), and the
// RACER_TEST_CRANE script: drive to a loader with a burst hose, set the
// outriggers, lift the crate off the bed to a spot beside the loader, show
// the load limiter refusing an over-reach, and field-service the hose.
#include <math.h>

#include "racer_game.hpp"
#ifdef RACER_TEST_HILL
#include "racer_hilltest.hpp"
#endif
#include "racer_rigs.hpp"
#include "racer_solidkit.hpp"
#include "racer_terrain.hpp"
#ifdef RACER_LOADER_TEST
#include <stdio.h>
#endif

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kCU = Terrain::kUnitsPerMetre;
constexpr float kCrateKg = 120.0F;
constexpr float kCrateHalfM = 0.30F;   // half the crate's footprint
constexpr float kCrateHM = 0.50F;
constexpr float kSling = 0.55F;        // hook to the crate's centre, m
float clampC(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
float wrapC(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}
struct Crate {
  int state = 0;       // 0 on the bed, 1 on the hook, 2 on the ground
  Vec4 pos;            // centre, world (state 2)
  float yaw = 0.0F;
};
Crate gCrate;
}  // namespace

Vec4 RacerGame::craneDoorPoint() const {
  Vec4 p = crane.trackPoint(1.6F, 0.0F, -1.9F);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearCrane() const {
  Vec4 d = craneDoorPoint();
  float dx = playerPos.x - d.x, dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < 2.4F * 2.4F) return true;
  dx = playerPos.x - crane.x;
  dz = playerPos.z - crane.z;
  return dx * dx + dz * dz < 3.0F * 3.0F;
}

void RacerGame::enterCrane() {
  inCrane = true;
  crane.v = 0.0F;
  camYaw = crane.yaw;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitCrane() {
  playerPos = craneDoorPoint();
  playerVelY = 0.0F;
  playerYaw = crane.yaw;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  inCrane = false;
  crane.v = 0.0F;
}

// The crate follows its state: on the bed it rides with the truck, on the hook
// it hangs below it, on the ground it stays.
static Vec4 crateCentre(const CraneTruck& C) {
  if (gCrate.state == 0) return C.trackPoint(CraneTruck::kBedF, CraneTruck::kBedU + kCrateHM * 0.5F, 0.0F);
  if (gCrate.state == 1) {
    Vec4 h = C.hookPoint();
    return Vec4(h.x, h.y - kSling * kCU, h.z);
  }
  return gCrate.pos;
}

void RacerGame::updateInCrane(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  CraneInput in{};
  craneHookClick = false;
#ifdef RACER_TEST_CRANE
  testCraneInput(dt, &in);
#else
  // Left stick: drive and steer. Right stick: back / forward raises / lowers the
  // boom, left / right slews. L1 / L2 telescope out / in, R1 / R2 pay out / reel in
  // the rope, D-pad up / down the jib, SQUARE holds the outriggers out, CIRCLE
  // stows them, CROSS hooks the crate or lets it go.
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  in.drive = -analog(l.v);
  in.steer = analog(l.h);
  in.boom = analog(r.v);
  in.slew = analog(r.h);
  in.extend = (held.L1 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
  in.winch = (held.R1 ? 1.0F : 0.0F) - (held.R2 ? 1.0F : 0.0F);
  in.jib = (held.DpadUp ? 1.0F : 0.0F) - (held.DpadDown ? 1.0F : 0.0F);
  in.outrig = (held.Square ? 1.0F : 0.0F) - (held.Circle ? 1.0F : 0.0F);
  craneHookClick = engine->pad.getClicked().Cross;
#endif
#ifdef RACER_TEST_SELFCLIP
  if (scOn) in = scCr;
#endif
  // Hook or release.
  if (craneHookClick) {
    Vec4 hk = crane.hookPoint();
    if (gCrate.state == 1) {
      gCrate.pos = crateCentre(crane);
      gCrate.pos.y = Terrain::heightAt(gCrate.pos.x, gCrate.pos.z) + kCrateHM * 0.5F * kCU;
      gCrate.yaw = crane.yaw;
      gCrate.state = 2;
      say("CRATE DOWN");
    } else {
      Vec4 c = crateCentre(crane);
      float dx = hk.x - c.x, dz = hk.z - c.z, dy = hk.y - (c.y + 0.5F * kCrateHM * kCU);
      if (dx * dx + dz * dz < 0.35F * 0.35F * kCU * kCU && fabsf(dy) < 0.40F * kCU) {
        gCrate.state = 1;
        say("CRATE HOOKED");
      } else {
        say("HOOK OVER THE CRATE FIRST");
      }
    }
  }
  crane.hookLoadKg = gCrate.state == 1 ? kCrateKg : 0.0F;
  crane.hookLoadKg += craneTestLoadKg;
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) crane.place(hx, hz, hyaw * 0.017453292F);
  }
  in.drive = 1.0F;
  in.outrig = 0.0F;
#endif
  crane.update(dt, in);
#ifdef RACER_TEST_HILL
  hillRecord("CRANE", crane.x, crane.baseY, crane.z, crane.v + crane.slideV,
             hillPlaneClear(crane.x, crane.baseY, crane.z, crane.yaw, crane.pitch, crane.roll,
                            CraneTruck::kFrontF * Terrain::kUnitsPerMetre,
                            0.5F * CraneTruck::kTrackM * Terrain::kUnitsPerMetre),
             dt);
#endif
  if (gCrate.state == 2) {
    // Stays where it was set down, on the ground.
    gCrate.pos.y = Terrain::heightAt(gCrate.pos.x, gCrate.pos.z) + kCrateHM * 0.5F * kCU;
  }
#ifdef RACER_LOADER_TEST
  for (int i = 0; i < 4; i++) {
    float m = static_cast<float>(crane.costCyc[i]) * 1000.0F / 294912000.0F;
    if (m > testLoaderMs[i]) testLoaderMs[i] = m;
  }
#endif
}

void RacerGame::updateCraneCamera(float dt) {
  const CraneTruck& D = crane;
  if (firstPerson) {
    // C1: driving (outriggers in): forward truck-cab view. Operating
    // (outriggers set): look from the cab toward the hook, pitch kept
    // moderate so the ground and load stay in view. Blend over ~0.4 s.
    static float craneOp = 0.0F;
    const float target = D.outriggersSet() ? 1.0F : 0.0F;
    const float step = dt / 0.4F;
    if (craneOp < target) craneOp = fminf(target, craneOp + step);
    if (craneOp > target) craneOp = fmaxf(target, craneOp - step);
    const float b = craneOp * craneOp * (3.0F - 2.0F * craneOp);
    Vec4 eye = D.trackPoint(1.6F, 2.9F, -0.45F);
    float yawD = D.yaw;
    float pitchD = -0.25F;
    float yawO = yawD, pitchO = pitchD;
    if (b > 0.0F) {
      Vec4 hook = D.hookPoint();
      float dx = hook.x - eye.x, dy = hook.y - eye.y, dz = hook.z - eye.z;
      float hd = sqrtf(dx * dx + dz * dz);
      if (hd > 0.05F) yawO = atan2f(dx, dz);
      pitchO = atan2f(dy, hd > 0.05F ? hd : 0.05F) - 0.30F;
      if (pitchO > 0.45F) pitchO = 0.45F;
      if (pitchO < -0.30F) pitchO = -0.30F;
    }
    float dyaw = yawO - yawD;
    while (dyaw > 3.14159265F) dyaw -= 6.2831853F;
    while (dyaw < -3.14159265F) dyaw += 6.2831853F;
    float yaw = yawD + dyaw * b;
    float pitch = pitchD + (pitchO - pitchD) * b;
    float cp = cosf(pitch);
    camPos = eye;
    camLook = Vec4(eye.x + sinf(yaw) * cp * 4.0F, eye.y + sinf(pitch) * 4.0F, eye.z + cosf(yaw) * cp * 4.0F);
    camYaw = yaw;
    return;
  }
#ifdef RACER_TEST_CRANE
  {
    if (testCamOverride) {
      camPos = testCamPos;
      camLook = testCamLook;
      return;
    }
    // Off the left rear, high, looking at the hook.
    Vec4 look = D.hookPoint();
    Vec4 want = D.trackPoint(-2.0F, 0.0F, -9.0F);
    want.y = D.origin.y + 8.5F * kCU;
    if (!testCamInit) {
      camPos = want;
      testCamInit = true;
    }
    camPos += (want - camPos) * (1.0F - expf(-2.0F * dt));
    camLook = look;
    keepCraneOutOfNearClip();
    return;
  }
#endif
  float d = D.yaw - camYaw;
  while (d > 3.14159265F) d -= 6.2831853F;
  while (d < -3.14159265F) d += 6.2831853F;
  camYaw += d * (1.0F - expf(-5.0F * dt));
  const float dist = 14.0F;
  Vec4 target = D.trackPoint(-0.5F, 1.8F, 0.0F);
  Vec4 desired(target.x - sinf(camYaw) * dist, target.y + 5.5F, target.z - cosf(camYaw) * dist);
  camPos += (desired - camPos) * (1.0F - expf(-5.0F * dt));
  camLook = D.trackPoint(0.0F, 2.5F, 0.0F);
  keepCraneOutOfNearClip();
}

void RacerGame::keepCraneOutOfNearClip() {
  const CraneTruck& D = crane;
  const float kMinCam = 8.0F;
  Vec4 pts[4] = {D.trackPoint(0.0F, 2.5F, 0.0F), D.boomTip(), D.hookPoint(), D.trackPoint(-3.0F, 1.5F, 0.0F)};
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

// M14: the parked crane truck past 20 units: chassis, cab, pedestal, the six
// wheels as squares and the boom, jib and rope, about 70 lines.
#ifndef RACER_CRANE_WIRE
// M17: rounded solid crane truck (Solid kit). -DRACER_CRANE_WIRE keeps lines.
void RacerGame::drawCraneSolid(bool far) {
  using namespace Solid;
  const CraneTruck& D = crane;
  const Color yellow(236.0F, 180.0F, 28.0F), yellowD(196.0F, 146.0F, 22.0F);
  const Color dark(70.0F, 68.0F, 78.0F), tire(36.0F, 36.0F, 44.0F), hub(200.0F, 198.0F, 206.0F);
  const Color steel(176.0F, 176.0F, 186.0F), chrome(222.0F, 226.0F, 236.0F), glass(92.0F, 128.0F, 160.0F);
  const Color lipC(230.0F, 110.0F, 50.0F), crateC(210.0F, 120.0F, 56.0F);
  setLowDetail(far);
  const float k = kCU;
  Frame F;
  F.set(D.origin, D.tF, D.tU, D.tR, k);
  auto TP = [&](float f, float u, float r) { return F.p(f, u, r); };
  Tyra::Vec4 hk = D.hookPoint();
  Key key;
  key.add(D.origin); key.add(D.tF); key.add(D.tU); key.add(D.tR);
  key.add(D.steerA); key.add(D.wheelPhase); key.add(D.jack); key.add(D.beam);
  key.add(D.slew); key.add(D.elev); key.add(D.ext); key.add(D.jibA); key.add(hk);
  key.add(far ? 1.0F : 0.0F); key.add(inCrane && firstPerson ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheCrane, key.v, key.n)) {
    shadow(F, 4.0F, 1.5F);
    const float wr = 0.55F;
    const float lift = -0.14F * D.jack;
    float spin = D.wheelPhase / wr;
    const float wf[3] = {CraneTruck::kFrontF, CraneTruck::kRearF, CraneTruck::kRearF + 1.1F};
    for (int s = -1; s <= 1; s += 2) {
      float rc = 1.05F * static_cast<float>(s);
      for (int w = 0; w < 3; w++) {
        float ang = w == 0 ? D.steerA : 0.0F;
        V3 ax = unit(F.r * cosf(ang) - F.f * sinf(ang)) * static_cast<float>(s);
        wheel(TP(wf[w], wr + lift, rc), ax, wr * k, 0.20F * k, spin, tire, hub);
      }
    }
    cbox(F, -3.4F, 2.7F, 0.9F, 1.15F, -1.0F, 1.0F, 0.05F, yellowD);
    if (!(inCrane && firstPerson)) cabin(F, 0.7F, 2.7F, 1.15F, 2.9F, -1.0F, 1.0F, yellow, glass, 1.9F);
    for (int s = -1; s <= 1; s += 2) {
      float r = 0.97F * static_cast<float>(s);
      beam(TP(-1.8F, 1.15F, r), TP(-1.8F, 1.55F, r), 0.03F, k, dark);
      beam(TP(0.5F, 1.15F, r), TP(0.5F, 1.55F, r), 0.03F, k, dark);
      beam(TP(-1.8F, 1.55F, r), TP(0.5F, 1.55F, r), 0.03F, k, dark);
    }
    cbox(F, -3.2F, -2.0F, 1.15F, 1.75F, -0.6F, 0.6F, 0.10F, yellow, true);
    // burn/realism: truck front (bumper, grille, lamps, mirrors), fuel tank
    // and tool box on the chassis.
    {
      const Color black(34.0F, 34.0F, 40.0F), lamp(255.0F, 250.0F, 200.0F);
      cbox(F, 2.68F, 2.86F, 0.55F, 0.88F, -1.05F, 1.05F, 0.0F, dark);
      if (!(inCrane && firstPerson)) {  // grille/lamps sit on the cab face, which the seated view skips
      quad(Body, TP(2.705F, 1.22F, -0.55F), TP(2.705F, 1.22F, 0.55F), TP(2.705F, 1.72F, 0.55F), TP(2.705F, 1.72F, -0.55F), black);
      for (int g = 0; g < 3; g++) {
        float u0 = 1.30F + 0.14F * static_cast<float>(g);
        quad(Body, TP(2.712F, u0, -0.55F), TP(2.712F, u0, 0.55F), TP(2.712F, u0 + 0.04F, 0.55F), TP(2.712F, u0 + 0.04F, -0.55F), steel);
      }
      for (int s = -1; s <= 1; s += 2) {
        float r = 0.80F * static_cast<float>(s);
        quad(Body, TP(2.705F, 1.25F, r - 0.13F), TP(2.705F, 1.25F, r + 0.13F), TP(2.705F, 1.42F, r + 0.13F),
             TP(2.705F, 1.42F, r - 0.13F), lamp);
        beam(TP(2.2F, 2.2F, 1.0F * s), TP(2.2F, 2.2F, 1.22F * s), 0.02F, k, dark);
        cbox(F, 2.12F, 2.22F, 1.95F, 2.45F, 1.18F * s - 0.08F, 1.18F * s + 0.08F, 0.0F, dark);  // mirror
      }
      }
      prism(TP(-0.3F, 0.72F, 0.80F), TP(0.45F, 0.72F, 0.80F), 0.22F, k, 8, F.u, steel);  // fuel tank
      cbox(F, -0.4F, 0.4F, 0.50F, 0.88F, -1.00F, -0.62F, 0.0F, dark);  // tool box
    }
    {
      float w = 1.05F + 1.40F * D.beam;
      float jd = 0.75F * (1.0F - D.jack) + 0.05F;
      for (int fi = 0; fi < 2; fi++) {
        float f = fi ? CraneTruck::kOutF1 : CraneTruck::kOutF0;
        for (int s = -1; s <= 1; s += 2) {
          cbox(F, f - 0.09F, f + 0.09F, 0.66F, 0.84F, s * 0.9F, s * w, 0.03F, steel);
          prism(TP(f, 0.75F, s * w), TP(f, jd, s * w), 0.06F, k, 6, F.f, steel);
          cbox(F, f - 0.2F, f + 0.2F, jd - 0.05F, jd, s * w - 0.2F, s * w + 0.2F, 0.02F, dark);
        }
      }
    }
    {
      float cs = cosf(D.slew), sn = sinf(D.slew);
      float L = CraneTruck::kBoomBaseM + D.ext * CraneTruck::kBoomExtM;
      auto BP = [&](float along, float elevA) {
        return TP(CraneTruck::kSlewF + along * cosf(elevA) * cs, CraneTruck::kSlewU + along * sinf(elevA),
                  along * cosf(elevA) * sn);
      };
      prism(TP(CraneTruck::kSlewF, 1.15F, 0.0F), TP(CraneTruck::kSlewF, 1.62F, 0.0F), 0.45F, k, 12, F.f, yellowD, false,
            true);
      V3 side = unit(F.r * cs - F.f * sn);
      // burn/realism: slewing plate with boom-foot cheeks and a ram lug;
      // box-section telescopic boom (chamfered), boom head with sheave,
      // box jib. Pivots as before (foot at kSlewF/kSlewU).
      Frame Tf;
      Tf.set(TP(CraneTruck::kSlewF, 0.0F, 0.0F), F.f * cs + F.r * sn, F.u, side, k);
      cbox(Tf, -0.75F, 0.72F, 1.60F, 1.66F + 0.12F, -0.56F, 0.56F, 0.05F, yellow);
      for (int s = -1; s <= 1; s += 2) {
        const float cf[4] = {-0.55F, 0.45F, 0.15F, -0.25F};
        const float cu[4] = {1.70F, 1.70F, 2.02F, 2.02F};
        extrude(Tf, cf, cu, 4, s > 0 ? 0.26F : -0.33F, s > 0 ? 0.33F : -0.26F, 0.0F, yellowD, true);
      }
      cbox(Tf, 0.48F, 0.74F, 1.70F, 1.92F, -0.15F, 0.15F, 0.0F, yellowD);
      float ce = cosf(D.elev), se = sinf(D.elev);
      V3 dB = F.f * (ce * cs) + F.u * se + F.r * (ce * sn);
      V3 uB = F.f * (-se * cs) + F.u * ce + F.r * (-se * sn);
      Frame Bm;
      Bm.set(BP(0.0F, D.elev), dB, uB, side, k);
      cbox(Bm, -0.45F, CraneTruck::kBoomBaseM, -0.28F, 0.28F, -0.23F, 0.23F, 0.07F, yellow, true);
      cbox(Bm, CraneTruck::kBoomBaseM - 0.3F, L, -0.20F, 0.20F, -0.17F, 0.17F, 0.05F, lipC);
      cbox(Bm, L - 0.12F, L + 0.18F, -0.20F, 0.24F, -0.16F, 0.16F, 0.0F, yellowD);
      prism(Bm.p(L + 0.12F, 0.0F, -0.10F), Bm.p(L + 0.12F, 0.0F, 0.10F), 0.20F, k, 8, dB, dark);
      prism(Bm.p(0.0F, 0.0F, -0.34F), Bm.p(0.0F, 0.0F, 0.34F), 0.08F, k, 6, dB, steel);  // foot pin
      float rb = L * cosf(D.elev), hb = L * sinf(D.elev);
      float je = D.elev - D.jibA;
      V3 bt = BP(L, D.elev);
      V3 jt = TP(CraneTruck::kSlewF + (rb + CraneTruck::kJibM * cosf(je)) * cs,
                 CraneTruck::kSlewU + hb + CraneTruck::kJibM * sinf(je), (rb + CraneTruck::kJibM * cosf(je)) * sn);
      {
        float cj = cosf(je), sj = sinf(je);
        Frame Jb;
        Jb.set(bt, F.f * (cj * cs) + F.u * sj + F.r * (cj * sn), F.f * (-sj * cs) + F.u * cj + F.r * (-sj * sn), side, k);
        cbox(Jb, 0.0F, CraneTruck::kJibM, -0.12F, 0.12F, -0.10F, 0.10F, 0.0F, yellow);
      }
      ramL(TP(CraneTruck::kSlewF + Rig::Crane::kLuffBaseAlong * cs, Rig::Crane::kLuffBaseU,
              Rig::Crane::kLuffBaseAlong * sn),
           BP(Rig::Crane::kLuffRodAlong, D.elev), 0.11F, k, Rig::Crane::kLuffBarrel, dark, chrome);
      V3 h = v3(hk);
      line(Tyra::Vec4(jt.x, jt.y, jt.z), hk, steel);
      Frame H;
      H.set(h, F.f, F.u, F.r, k);
      cbox(H, -0.12F, 0.12F, -0.05F, 0.25F, -0.08F, 0.08F, 0.03F, lipC);
    }
    cacheEnd(kCacheCrane);
  } else {
    // The rope stays a line (lines are not cached).
    float cs = cosf(D.slew), sn = sinf(D.slew);
    float L = CraneTruck::kBoomBaseM + D.ext * CraneTruck::kBoomExtM;
    float rb = L * cosf(D.elev), hb = L * sinf(D.elev);
    float je = D.elev - D.jibA;
    V3 jt = TP(CraneTruck::kSlewF + (rb + CraneTruck::kJibM * cosf(je)) * cs,
               CraneTruck::kSlewU + hb + CraneTruck::kJibM * sinf(je), (rb + CraneTruck::kJibM * cosf(je)) * sn);
    line(Tyra::Vec4(jt.x, jt.y, jt.z), hk, steel);
  }
  {
    Tyra::Vec4 c = crateCentre(D);
    float yw = gCrate.state == 2 ? gCrate.yaw : D.yaw;
    if (gCrate.state != 3) {
      float cy = cosf(yw), sy = sinf(yw);
      float h = kCrateHalfM * kCU, hv = 0.5F * kCrateHM * kCU;
      Frame C;
      C.set(v3(c), V3(sy, 0.0F, cy), V3(0.0F, 1.0F, 0.0F), V3(cy, 0.0F, -sy), 1.0F);
      cbox(C, -h, h, -hv, hv, -h, h, 0.06F * h, crateC, true);
      if (gCrate.state == 1) {
        line(hk, Tyra::Vec4(c.x, c.y + hv, c.z), steel);
      }
    }
  }
  setLowDetail(false);
  if (!inDozer && !inExcav && !inLoader && !inCar && !inAdt && !inSkid && !inGrader && !inCrane && !atBench &&
      nearCrane())
    doorHint(craneDoorPoint());
}
#endif

void RacerGame::drawCraneFar() {
  const CraneTruck& D = crane;
  Color yellow(240.0F, 190.0F, 30.0F);
  Color tire(36.0F, 36.0F, 44.0F);
  Color steel(170.0F, 168.0F, 182.0F);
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
  const float wr = 0.55F;
  const float wf[3] = {CraneTruck::kFrontF, CraneTruck::kRearF, CraneTruck::kRearF + 1.1F};
  const float lift = -0.14F * D.jack;
  for (int s = -1; s <= 1; s += 2) {
    float rc = 1.05F * static_cast<float>(s);
    for (int w = 0; w < 3; w++) {
      Vec4 a = TP(wf[w] - wr, lift, rc), b = TP(wf[w] + wr, lift, rc);
      Vec4 c = TP(wf[w] + wr, 2.0F * wr + lift, rc), d = TP(wf[w] - wr, 2.0F * wr + lift, rc);
      line(a, b, tire);
      line(b, c, tire);
      line(c, d, tire);
      line(d, a, tire);
    }
  }
  box(-3.4F, 2.7F, 0.9F, 1.15F, -1.0F, 1.0F, yellow);
  box(0.7F, 2.7F, 1.15F, 2.9F, -1.0F, 1.0F, yellow);
  box(-3.2F, -2.0F, 1.15F, 1.75F, -0.6F, 0.6F, yellow);
  {
    float cs = cosf(D.slew), sn = sinf(D.slew);
    float L = CraneTruck::kBoomBaseM + D.ext * CraneTruck::kBoomExtM;
    float rb = L * cosf(D.elev), hb = L * sinf(D.elev);
    Vec4 foot = TP(CraneTruck::kSlewF, CraneTruck::kSlewU, 0.0F);
    Vec4 bt = TP(CraneTruck::kSlewF + rb * cs, CraneTruck::kSlewU + hb, rb * sn);
    float je = D.elev - D.jibA;
    Vec4 jt = TP(CraneTruck::kSlewF + (rb + CraneTruck::kJibM * cosf(je)) * cs,
                 CraneTruck::kSlewU + hb + CraneTruck::kJibM * sinf(je),
                 (rb + CraneTruck::kJibM * cosf(je)) * sn);
    line(foot, bt, lipC);
    line(bt, jt, yellow);
    Vec4 hk = D.hookPoint();
    line(jt, hk, steel);
  }
}

void RacerGame::drawCrane() {
#ifndef RACER_CRANE_WIRE
  {
    float camD = 0.0F;
    if (!inCrane && !machineInView(crane.origin, 20.0F, &camD)) return;
    drawCraneSolid(!inCrane && camD > 20.0F);
    return;
  }
#endif
  // A parked machine far from the camera is not worth its few hundred lines
  // a frame (they cost the busy test scenes about half a millisecond), but
  // it must not vanish either (M13's 20 unit cut made it pop in and out as
  // the camera swung): outside the view cone it is skipped, past 20 units
  // it is drawn as a cheap outline (M14).
  if (!inCrane) {
    float camD = 0.0F;
    if (!machineInView(crane.origin, 20.0F, &camD)) return;
    if (camD > 20.0F) {
      drawCraneFar();
      return;
    }
  }
  const CraneTruck& D = crane;
  Color yellow(240.0F, 190.0F, 30.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color tire(36.0F, 36.0F, 44.0F);
  Color steel(170.0F, 168.0F, 182.0F);
  Color lipC(255.0F, 120.0F, 60.0F);
  Color crateC(230.0F, 120.0F, 50.0F);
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
  const float wr = 0.55F;
  auto wheel = [&](float fc, float rc, float ang, float spin) {
    float ca = cosf(ang), sa = sinf(ang);
    Vec4 o[12];
    for (int k = 0; k < 12; k++) {
      float a = static_cast<float>(k) / 12.0F * 6.2831853F;
      float lf = cosf(a) * wr, lu = sinf(a) * wr + wr;
      o[k] = TP(fc + lf * ca, lu - 0.14F * D.jack, rc + lf * sa);
    }
    for (int k = 0; k < 12; k++) line(o[k], o[(k + 1) % 12], tire);
    Vec4 c = TP(fc, wr - 0.14F * D.jack, rc);
    line(TP(fc + cosf(spin) * wr * ca, wr + sinf(spin) * wr - 0.14F * D.jack, rc + cosf(spin) * wr * sa), c, dark);
    line(TP(fc - cosf(spin) * wr * ca, wr - sinf(spin) * wr - 0.14F * D.jack, rc - cosf(spin) * wr * sa), c, dark);
  };
  float spin = D.wheelPhase / wr;
  for (int s = -1; s <= 1; s += 2) {
    float rc = 1.05F * static_cast<float>(s);
    wheel(CraneTruck::kFrontF, rc, D.steerA, spin);
    wheel(CraneTruck::kRearF, rc, 0.0F, spin);
    wheel(CraneTruck::kRearF + 1.1F, rc, 0.0F, spin);
  }
  // Chassis, cab, bed with its rails, the crane pedestal at the rear.
  box(-3.4F, 2.7F, 0.9F, 1.15F, -1.0F, 1.0F, yellow);
  box(0.7F, 2.7F, 1.15F, 2.9F, -1.0F, 1.0F, yellow);
  line(TP(2.7F, 2.9F, -1.0F), TP(2.7F, 1.9F, -1.0F), dark);
  line(TP(2.7F, 2.9F, 1.0F), TP(2.7F, 1.9F, 1.0F), dark);
  for (int s = -1; s <= 1; s += 2) {
    float r = 1.0F * static_cast<float>(s);
    line(TP(-1.8F, 1.15F, r), TP(-1.8F, 1.55F, r), dark);
    line(TP(0.5F, 1.15F, r), TP(0.5F, 1.55F, r), dark);
    line(TP(-1.8F, 1.55F, r), TP(0.5F, 1.55F, r), dark);
  }
  box(-3.2F, -2.0F, 1.15F, 1.75F, -0.6F, 0.6F, yellow);
  // Outriggers: beams out to the side, jacks down to the ground.
  {
    float w = 1.05F + 1.40F * D.beam;
    for (int fi = 0; fi < 2; fi++) {
      float f = fi ? CraneTruck::kOutF1 : CraneTruck::kOutF0;
      line(TP(f, 0.75F, -1.05F), TP(f, 0.75F, -w), steel);
      line(TP(f, 0.75F, 1.05F), TP(f, 0.75F, w), steel);
      float jd = 0.75F * (1.0F - D.jack) + 0.05F;
      line(TP(f, 0.75F, -w), TP(f, jd, -w), steel);
      line(TP(f, 0.75F, w), TP(f, jd, w), steel);
      line(TP(f, jd, -w - 0.2F), TP(f, jd, -w + 0.2F), dark);
      line(TP(f, jd, w - 0.2F), TP(f, jd, w + 0.2F), dark);
    }
  }
  // Crane: slewing base, main boom to its tip (telescope shows), the jib, the rope to the hook.
  {
    float cs = cosf(D.slew), sn = sinf(D.slew);
    float L = CraneTruck::kBoomBaseM + D.ext * CraneTruck::kBoomExtM;
    auto BP = [&](float along, float up, float elevA, float baseR, float baseU) {
      return TP(CraneTruck::kSlewF + (baseR + along * cosf(elevA)) * cs, baseU + up + along * sinf(elevA),
                (baseR + along * cosf(elevA)) * sn);
    };
    Vec4 foot = TP(CraneTruck::kSlewF, CraneTruck::kSlewU, 0.0F);
    line(TP(CraneTruck::kSlewF, 1.75F, -0.3F), TP(CraneTruck::kSlewF, 1.75F, 0.3F), dark);
    Vec4 b0 = foot;
    Vec4 bm = BP(CraneTruck::kBoomBaseM, 0.0F, D.elev, 0.0F, CraneTruck::kSlewU);
    Vec4 bt = BP(L, 0.0F, D.elev, 0.0F, CraneTruck::kSlewU);
    line(b0, bm, yellow);
    line(bm, bt, lipC);
    float rb = L * cosf(D.elev), hb = L * sinf(D.elev);
    float je = D.elev - D.jibA;
    Vec4 jt = TP(CraneTruck::kSlewF + (rb + CraneTruck::kJibM * cosf(je)) * cs,
                 CraneTruck::kSlewU + hb + CraneTruck::kJibM * sinf(je),
                 (rb + CraneTruck::kJibM * cosf(je)) * sn);
    line(bt, jt, yellow);
    // boom lift ram
    line(TP(CraneTruck::kSlewF + 0.6F * cs, 1.8F, 0.6F * sn), BP(1.8F, 0.0F, D.elev, 0.0F, CraneTruck::kSlewU), dark);
    Vec4 hk = D.hookPoint();
    line(jt, hk, steel);
    line(Vec4(hk.x - 0.12F, hk.y, hk.z), Vec4(hk.x + 0.12F, hk.y, hk.z), lipC);
    line(Vec4(hk.x, hk.y, hk.z - 0.12F), Vec4(hk.x, hk.y, hk.z + 0.12F), lipC);
  }
  // The crate: a box with its sling to the hook while it hangs.
  {
    Vec4 c = crateCentre(D);
    float yw = gCrate.state == 2 ? gCrate.yaw : D.yaw;
    if (gCrate.state != 3) {
    float cy = cosf(yw), sy = sinf(yw);
    float h = kCrateHalfM * kCU, hv = 0.5F * kCrateHM * kCU;
    Vec4 v[8];
    int n = 0;
    for (int yi = 0; yi < 2; yi++)
      for (int zi = 0; zi < 2; zi++)
        for (int xi = 0; xi < 2; xi++) {
          float lx = xi ? h : -h, lz = zi ? h : -h;
          v[n++] = Vec4(c.x + lx * cy + lz * sy, c.y + (yi ? hv : -hv), c.z - lx * sy + lz * cy);
        }
    static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
                                 {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(v[e[k][0]], v[e[k][1]], crateC);
    if (gCrate.state == 1) {
      Vec4 hk = D.hookPoint();
      line(hk, v[4], steel);
      line(hk, v[5], steel);
      line(hk, v[6], steel);
      line(hk, v[7], steel);
    }
    }
  }
  if (!inDozer && !inExcav && !inLoader && !inCar && !inAdt && !inSkid && !inGrader && !inCrane && !atBench &&
      nearCrane()) {
    Vec4 d = craneDoorPoint();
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

#ifdef RACER_TEST_CRANE
namespace Racer {
namespace {
struct CrTest {
  int step = -1;
  float clock = 0.0F;
  float lastPrint = 0.0F;
  Vec4 target;                 // ground point beside the loader's hose
  float parkX = 0.0F, parkZ = 0.0F;
  float tgtSlew = 0.0F, tgtElev = 0.0F, tgtExt = 0.0F, tgtJib = 0.0F;
  float settleT = 0.0F, dbgT = 0.0F;
  float setTime = 0.0F;
  float marginSet = 0.0F, marginLift = 99.0F;
  float hookStartY = 0.0F;
  float errPlace = 99.0F;
  float hoseDist = 99.0F;
  float liftedM = 0.0F;
  float swingPeak = 0.0F;
  float overMinMargin = 99.0F, overReach = 0.0F, overLoad = 0.0F;
  int refusals0 = 0;
  bool pass[8] = {false, false, false, false, false, false, false, false};
  bool serviced = false;
  int hoseStageBefore = 0, hoseStageAfter = 0;
  float hoseHealthAfter = 0.0F, leakAfter = 0.0F;
  bool hooked = false;
};
CrTest ct;
}  // namespace

void RacerGame::testCraneReport(const char* tag) {
  testSkipNext = true;
  const CraneTruck& D = crane;
  long long now = Terrain::snowMassNowG();
  long long base = Terrain::snowMassBaseG();
  long long err = now - base + Terrain::lostG();
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("MASS %s t=%.2f ground=%lldg load=0g base=%lldg err=%lldg lost=%dg chunks=%d refused=%d sync=%d frame "
         "avg=%.2fms max=%.2fms (%.1f fps) cpu avg=%.2fms max=%.2fms over %d frames (+%d report frames not timed)\n",
         tag, scoopClock, now, base, err, Terrain::lostG(), Terrain::chunksInUse(), Terrain::refusedEdits(),
         Terrain::syncFills(), avgMs, testFrameMsMax, avgMs > 0.0F ? 1000.0F / avgMs : 0.0F, cpuMs, testCpuMsMax,
         testFrames, testSkippedFrames);
  {
    float k = 1000.0F / 294912000.0F;
    const unsigned int* w = testCostWorst;
    printf("COST %s worst-cpu frame ms: upd=%.2f crane=%.2f service=%.2f misc=%.2f ground=%.2f world=%.2f edits=%.2f "
           "draw=%.2f flush=%.2f (cubes=%.2f car=%.2f machines=%.2f) | crane max ms: drive %.2f pose %.2f crane %.2f "
           "swing %.2f\n",
           tag, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k, w[5] * k, w[6] * k, w[7] * k, w[8] * k, w[9] * k,
           w[10] * k, w[11] * k, testLoaderMs[0], testLoaderMs[1], testLoaderMs[2], testLoaderMs[3]);
    for (int i = 0; i < kCostN; i++) testCostWorst[i] = 0;
    for (int i = 0; i < 4; i++) testLoaderMs[i] = 0.0F;
  }
  printf("CRHYD %s drive %.0f bar slew %.0f bar boom %.0f bar | v %.2f m/s | outriggers beam %.2f jack %.2f | slew %.3f "
         "elev %.3f ext %.2f jib %.3f rope %.2f | reach %.2f m tip %.2f m | margin %.2f m (min %.2f) refusals %d "
         "load %.0f kg swing %.3f,%.3f m\n",
         tag, D.driveP * 1e-5F, D.slewP * 1e-5F, D.boomP * 1e-5F, D.v, D.beam, D.jack, D.slew, D.elev, D.ext, D.jibA,
         D.rope, D.reachM(), D.tipHeightM(), D.margin(), D.minMargin, D.refusals, D.hookLoadKg, D.swingX, D.swingZ);
  testFrameMsSum = 0.0F;
  testFrameMsMax = 0.0F;
  testCpuMsSum = 0.0F;
  testCpuMsMax = 0.0F;
  testFrames = 0;
}

void RacerGame::testCraneInput(float dt, CraneInput* in) {
  scoopClock += dt;
  ct.clock += dt;
  testPhaseClock += dt;
  CraneTruck& D = crane;
  auto phase = [&](int p, const char* name) {
    ct.step = p;
    ct.clock = 0.0F;
    ct.settleT = 0.0F;
    testPhase = p;
    testPhaseClock = 0.0F;
    say(name);
    printf("CRANE step %d %s t=%.2f at (%.2f,%.2f) yaw %.2f slew %.2f elev %.2f ext %.2f jib %.2f rope %.2f margin %.2f\n",
           p, name, scoopClock, D.x, D.z, D.yaw, D.slew, D.elev, D.ext, D.jibA, D.rope, D.margin());
  };
  const float U = kCU;
  auto solve = [&](float Rt, float Ht) {
    float best = 1e9F;
    for (int a = 0; a <= 36; a++) {
      float el = CraneTruck::kElevMin + (CraneTruck::kElevMax - CraneTruck::kElevMin) * static_cast<float>(a) / 36.0F;
      for (int b = 0; b <= 12; b++) {
        float ex = static_cast<float>(b) / 12.0F;
        float L = CraneTruck::kBoomBaseM + ex * CraneTruck::kBoomExtM;
        for (int c = 0; c <= 30; c++) {
          float ji = CraneTruck::kJibMin + (CraneTruck::kJibMax - CraneTruck::kJibMin) * static_cast<float>(c) / 30.0F;
          float R = L * cosf(el) + CraneTruck::kJibM * cosf(el - ji);
          float H = CraneTruck::kSlewU + L * sinf(el) + CraneTruck::kJibM * sinf(el - ji);
          float cost = fabsf(R - Rt) * 10.0F + fabsf(H - Ht) * 6.0F + 0.05F * ex + 0.03F * fabsf(ji - 0.3F);
          if (cost < best) {
            best = cost;
            ct.tgtElev = el;
            ct.tgtExt = ex;
            ct.tgtJib = ji;
          }
        }
      }
    }
  };
  auto axesTo = [&]() {
    in->slew = clampC(wrapC(ct.tgtSlew - D.slew) * 4.0F, -1.0F, 1.0F);
    in->boom = clampC((ct.tgtElev - D.elev) * 5.0F, -1.0F, 1.0F);
    in->extend = clampC((ct.tgtExt - D.ext) * 8.0F, -1.0F, 1.0F);
    in->jib = clampC((D.jibA - ct.tgtJib) * 5.0F, -1.0F, 1.0F);
  };
  auto axesErr = [&]() {
    float e = fabsf(wrapC(ct.tgtSlew - D.slew));
    float e2 = fabsf(ct.tgtElev - D.elev) + fabsf(ct.tgtExt - D.ext) * 0.5F + fabsf(ct.tgtJib - D.jibA);
    return e + e2;
  };
  // Trim the hook over a world point: tangential error by slew, radial error by the telescope.
  auto trim = [&](float tx, float tz) {
    Vec4 hk = D.boomTip();  // position the jib tip, not the swinging hook
    Vec4 ax = D.trackPoint(CraneTruck::kSlewF, 0.0F, 0.0F);
    float rx = hk.x - ax.x, rz = hk.z - ax.z;
    float R = sqrtf(rx * rx + rz * rz) / U;
    if (R < 0.5F) R = 0.5F;
    float ux = rx / U / R, uz = rz / U / R;
    float ex = (hk.x - tx) / U, ez = (hk.z - tz) / U;
    float radial = ex * ux + ez * uz, tang = -ex * uz + ez * ux;  // tang + : hook is counter-clockwise (left) of target
    float el = clampC(tang / R * 3.0F, -1.0F, 1.0F);
    // slew + moves the boom to the right (clockwise seen from above with r right, f forward)
    (void)el;
    in->slew = clampC(-tang / R * 0.0F, -1.0F, 1.0F);
    float tx2 = tx - ax.x, tz2 = tz - ax.z;
    float tgtAz = atan2f(tx2 / U * cosf(D.yaw) - tz2 / U * sinf(D.yaw), tx2 / U * sinf(D.yaw) + tz2 / U * cosf(D.yaw));
    float hkAz = atan2f(rx / U * cosf(D.yaw) - rz / U * sinf(D.yaw), rx / U * sinf(D.yaw) + rz / U * cosf(D.yaw));
    in->slew = clampC(wrapC(tgtAz - hkAz) * 3.0F, -1.0F, 1.0F);
    in->extend = clampC(-radial / (6.0F * cosf(D.elev) + 0.5F) * 3.0F, -1.0F, 1.0F);
    return sqrtf(ex * ex + ez * ez);
  };
  auto groundAt = [&](const Vec4& p) { return Terrain::heightAt(p.x, p.z); };
  auto hookErrTo = [&](float tx, float tz) {
    Vec4 hk = D.hookPoint();
    float ex = (hk.x - tx) / U, ez = (hk.z - tz) / U;
    return sqrtf(ex * ex + ez * ez);
  };
  if (ct.step < 0) {
    testSkipNext = true;
    const WheelLoader& L = loader;
    ct.target = Vec4(L.joint.x - 3.5F * U, 0.0F, L.joint.z);
    ct.target.y = groundAt(ct.target);
    ct.parkX = ct.target.x - 6.5F * U;
    ct.parkZ = ct.target.z + 2.6F * U;  // the slew axis (2.6 m behind the origin) ends up abeam the target
    crane.place(ct.parkX, ct.parkZ - 14.0F * U, 0.0F);
    int st = 0;
    for (int k = 0; k < 6 && st < HoseBurst; k++) st = loader.dmg.hit(0, 4000.0F);
    ct.hoseStageBefore = loader.dmg.hose[0].stage;
    Vec4 ha, hb;
    loader.hoseEnds(0, &ha, &hb);
    Vec4 mid((ha.x + hb.x) * 0.5F, 0.0F, (ha.z + hb.z) * 0.5F);
    ct.hoseDist = sqrtf((mid.x - ct.target.x) * (mid.x - ct.target.x) + (mid.z - ct.target.z) * (mid.z - ct.target.z)) / U;
    printf("CRANE site: loader at (%.2f,%.2f), burst hose %s (%s), crate drop point (%.2f,%.2f), %.1f m from the hose; "
           "truck %.0f kg + crane %.0f kg, crate %.0f kg on the bed; park at (%.2f,%.2f)\n",
           L.joint.x, L.joint.z, hoseStageName(ct.hoseStageBefore), ct.hoseStageBefore == HoseBurst ? "burst" : "NOT burst",
           ct.target.x, ct.target.z, ct.hoseDist, CraneTruck::kMassKg, CraneTruck::kCraneKg, kCrateKg, ct.parkX, ct.parkZ);
    testCraneReport("start");
    phase(10, "DRIVE TO THE LOADER");
    return;
  }
  if (scoopClock - ct.lastPrint >= 5.0F) {
    ct.lastPrint = scoopClock;
    printf("CR t=%.1f step %d at (%.2f,%.2f) v %.2f yaw %.3f slew %.2f elev %.2f ext %.2f jib %.2f rope %.2f reach %.2f "
           "margin %.2f hook err %.2f m swing %.3f,%.3f%s\n",
           scoopClock, ct.step, D.x, D.z, D.v, D.yaw, D.slew, D.elev, D.ext, D.jibA, D.rope, D.reachM(), D.margin(),
           hookErrTo(ct.target.x, ct.target.z), D.swingX, D.swingZ, D.refused ? " REFUSED" : "");
  }
  float swingMag = sqrtf(D.swingX * D.swingX + D.swingZ * D.swingZ);
  if (swingMag > ct.swingPeak) ct.swingPeak = swingMag;
  if (D.margin() < D.minMargin) D.minMargin = D.margin();
  if (ct.step >= 11 && ct.step <= 17 && ct.clock > 90.0F) {
    printf("CRANE step %d timed out\n", ct.step);
    phase(ct.step < 17 ? 17 : 18, ct.step < 17 ? "OVER-REACH" : "FIELD SERVICE");
  }
  switch (ct.step) {
    case 10: {  // drive straight to the park spot
      float dz = (ct.parkZ - D.z) / U;
      in->steer = clampC(-(2.0F * wrapC(D.yaw) + 0.25F * (D.x - ct.parkX) / U), -0.3F, 0.3F);
      in->drive = dz > 3.0F ? 0.55F : (dz > 1.5F ? 0.35F : (dz > 0.7F ? 0.25F : 0.0F));
      if (dz <= 0.8F && fabsf(D.v) < 0.05F) {
        printf("CRANE parked at (%.2f,%.2f), yaw %.3f, %.2f m from the spot\n", D.x, D.z, D.yaw, dz);
        phase(11, "SET OUTRIGGERS");
      }
      break;
    }
    case 11:
      in->outrig = 1.0F;
      if (D.outriggersSet() && ct.clock > 0.5F) {
        ct.setTime = ct.clock;
        ct.marginSet = D.margin();
        printf("CRANE outriggers set in %.1f s, margin %.2f m, truck level pitch %.3f roll %.3f\n", ct.setTime, ct.marginSet,
               D.pitch, D.roll);
        testCraneReport("set");
        // The crate's pick: over the bed at reach 2.6 m, azimuth 0; hook at the crate top, tip 2.2 m above it.
        testSkipNext = true;
        ct.tgtSlew = 0.0F;
        solve(CraneTruck::kBedF - CraneTruck::kSlewF, CraneTruck::kBedU + kCrateHM + 2.2F);
        phase(12, "HOOK THE CRATE");
      }
      break;
    case 12: {
      axesTo();
      Vec4 top = D.trackPoint(CraneTruck::kBedF, CraneTruck::kBedU + kCrateHM, 0.0F);
      Vec4 hk = D.hookPoint();
      bool coarse = axesErr() < 0.05F;
      float err = hookErrTo(top.x, top.z);
      if (coarse) {
        trim(top.x, top.z);
        // Lower the hook onto the crate top once it is over it.
        in->winch = err < 0.15F ? clampC((hk.y - top.y) / U * 3.0F, -1.0F, 1.0F) : 0.0F;
        if (err < 0.12F && fabsf(hk.y - top.y) < 0.03F * U && swingMag < 0.05F) {
          craneHookClick = true;
          ct.hookStartY = hk.y;
          ct.hooked = true;
          printf("CRANE hooked: hook %.3f m off the crate top, rope %.2f m, swing %.3f m\n", err, D.rope, swingMag);
          phase(13, "LIFT OFF THE BED");
        }
      }
      break;
    }
    case 13: {
      in->winch = -1.0F;
      Vec4 hk = D.hookPoint();
      if ((hk.y - ct.hookStartY) / U >= 1.0F) {
        ct.liftedM = (hk.y - ct.hookStartY) / U;
        ct.marginLift = D.margin();
        // Over to the drop point: azimuth and reach from the slew axis, hovering 0.9 m above the ground.
        testSkipNext = true;
        Vec4 ax = D.trackPoint(CraneTruck::kSlewF, 0.0F, 0.0F);
        float rx = (ct.target.x - ax.x) / U, rz = (ct.target.z - ax.z) / U;
        float fr = rx * sinf(D.yaw) + rz * cosf(D.yaw), rr = rx * cosf(D.yaw) - rz * sinf(D.yaw);
        ct.tgtSlew = atan2f(rr, fr);
        float Rt = sqrtf(fr * fr + rr * rr);
        float hoverFrame = (ct.target.y - D.origin.y) / U + 0.9F;
        solve(Rt, hoverFrame + D.rope + 0.8F);
        printf("CRANE lifted %.2f m, margin %.2f m; drop point %.2f m out at azimuth %.2f rad; solution elev %.2f ext %.2f "
               "jib %.2f\n", ct.liftedM, ct.marginLift, Rt, ct.tgtSlew, ct.tgtElev, ct.tgtExt, ct.tgtJib);
        testCraneReport("lifted");
        phase(14, "SWING OVER");
      }
      break;
    }
    case 14:
      axesTo();
      if (axesErr() < 0.05F) phase(15, "SETTLE THE SWING");
      break;
    case 15: {
      float err = trim(ct.target.x, ct.target.z);
      float sv = sqrtf(D.swingVX * D.swingVX + D.swingVZ * D.swingVZ);
      if (err < 0.03F && sv < 0.03F) ct.settleT += dt; else ct.settleT = 0.0F;
      if (ct.settleT > 1.0F) {
        printf("CRANE over the drop point within %.3f m, swing speed %.3f m/s\n", err, sv);
        phase(16, "LOWER AND SET DOWN");
      }
      break;
    }
    case 16: {
      trim(ct.target.x, ct.target.z);
      Vec4 hk = D.hookPoint();
      float wantY = ct.target.y + 0.80F * U + 0.01F * U;  // crate bottom just on the ground
      in->winch = clampC((hk.y - wantY) / U * 3.0F, -1.0F, 1.0F);
      if (ct.clock - ct.dbgT > 5.0F) {
        ct.dbgT = ct.clock;
        Vec4 tp = D.boomTip();
        printf("CRANE dbg lower: tip y %.2f m hook y %.2f m want %.2f m ground %.2f m origin %.2f m rope %.2f\n", tp.y / U,
               hk.y / U, wantY / U, ct.target.y / U, D.origin.y / U, D.rope);
      }
      if (hk.y - wantY < 0.004F * U && ct.clock > 1.0F) {
        Vec4 c = crateCentre(D);
        ct.errPlace = sqrtf((c.x - ct.target.x) * (c.x - ct.target.x) + (c.z - ct.target.z) * (c.z - ct.target.z)) / U;
        craneHookClick = true;
        printf("CRANE crate set down %.3f m from the drop point (limit 0.10), margin %.2f m\n", ct.errPlace, D.margin());
        testCraneReport("set down");
        ct.refusals0 = D.refusals;
        phase(17, "OVER-REACH");
      }
      break;
    }
    case 17: {  // a 2.5 t test mass on the hook, boom out and down: the limiter refuses
      craneTestLoadKg = 2500.0F;
      ct.overLoad = craneTestLoadKg;
      ct.tgtSlew = D.slew;
      in->extend = 1.0F;
      in->boom = -1.0F;
      in->jib = 1.0F;  // unfold the jib (+ raises it toward the boom line)
      float m = D.margin();
      if (m < ct.overMinMargin) ct.overMinMargin = m;
      if (D.refused) ct.overReach = D.reachM();
      if ((D.refusals - ct.refusals0) > 30 || ct.clock > 40.0F) {
        printf("CRANE over-reach with %.0f kg: refused %d frames at reach %.2f m, margin %.2f m (min %.2f), limit %.2f m\n",
               ct.overLoad, D.refusals - ct.refusals0, D.reachM(), D.margin(), ct.overMinMargin, CraneTruck::kMinMarginM);
        testCraneReport("over-reach");
        phase(18, "BACK IN, THEN SERVICE");
      }
      break;
    }
    case 18: {  // off with the test mass, boom back in a little, then the field service
      craneTestLoadKg = 0.0F;
      in->extend = -1.0F;
      if (ct.clock > 4.0F) {
        ct.serviced = false;
        const bool delivered = gCrate.state == 2 && ct.errPlace <= 0.10F;
        printf("CRANE field service: crate %s, %.1f m from the hose (reach 6.0 m)\n", delivered ? "delivered" : "NOT delivered",
               ct.hoseDist);
        if (delivered && ct.hoseDist <= 6.0F) {
          loader.dmg.removeHose(0);
          loader.dmg.installHose(0);
          gCrate.state = 3;  // the crate's hose is on the loader
          ct.serviced = true;
        }
        ct.hoseStageAfter = loader.dmg.hose[0].stage;
        ct.hoseHealthAfter = loader.dmg.hose[0].health;
        ct.leakAfter = loader.dmg.liftCapLeakCdA();
        printf("CRANE hose after service: %s health %.3f leak CdA %.2e removed %d\n", hoseStageName(ct.hoseStageAfter),
               ct.hoseHealthAfter, ct.leakAfter, loader.dmg.hose[0].removed ? 1 : 0);
        phase(19, "STOW");
      }
      break;
    }
    case 19:  // stow the outriggers (the hook is empty)
      in->outrig = -1.0F;
      if (D.beam <= 0.01F && D.jack <= 0.01F) phase(90, "SUMMARY");
      break;
    case 90: {
      testSkipNext = true;
      bool setOk = ct.setTime > 0.0F && ct.marginSet > 1.0F;
      bool liftOk = ct.liftedM >= 0.95F && ct.marginLift >= CraneTruck::kMinMarginM;
      bool placeOk = ct.errPlace <= 0.10F;
      bool overOk = (D.refusals - ct.refusals0) > 0 && ct.overMinMargin >= 0.0F;
      bool hoseOk = ct.hoseStageBefore == HoseBurst && ct.serviced && ct.hoseStageAfter == HoseOk && ct.hoseHealthAfter == 1.0F &&
                    ct.leakAfter == 0.0F;
      printf("CRANE SUMMARY outriggers set in %.1f s, margin %.2f m %s | crate lifted %.2f m, margin %.2f m %s | set down "
             "%.3f m from the drop point %s | over-reach with %.0f kg refused %d frames, margin never under %.2f m %s | "
             "burst hose %s -> %s %s | swing peak %.2f m\n",
             ct.setTime, ct.marginSet, setOk ? "PASS" : "FAIL", ct.liftedM, ct.marginLift, liftOk ? "PASS" : "FAIL",
             ct.errPlace, placeOk ? "PASS" : "FAIL", ct.overLoad, D.refusals - ct.refusals0, ct.overMinMargin,
             overOk ? "PASS" : "FAIL", hoseStageName(ct.hoseStageBefore), hoseStageName(ct.hoseStageAfter),
             hoseOk ? "PASS" : "FAIL", ct.swingPeak);
      phase(91, "CRANE DONE");
      break;
    }
    default:
      in->drive = 0.0F;
      break;
  }
}

}  // namespace Racer
#endif
