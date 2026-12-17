// RacerGame side of the wheel loader (plan M1): driving it, its camera, its
// line drawing, the edited-terrain overlay, and the RACER_TEST_SCOOP script.
#include <math.h>

#include "racer_game.hpp"
#include "racer_rigs.hpp"
#ifdef RACER_TEST_HILL
#include "racer_hilltest.hpp"
#endif
#include "racer_solidkit.hpp"
#include "racer_profile.hpp"
#include "racer_terrain.hpp"
#ifdef RACER_LOADER_TEST
#include <stdio.h>
#endif

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kLoaderDoorSide = 1.7F;
constexpr float kLoaderReach = 2.6F;
constexpr float kEeHzL = 294912000.0F;

Vec4 lerp3(const Vec4& a, const Vec4& b, float t) {
  return Vec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t,
              a.z + (b.z - a.z) * t);
}
}  // namespace

Vec4 RacerGame::loaderDoorPoint() const {
  const WheelLoader& L = loader;
  Vec4 p(L.rearAxle.x + L.rF.x * 0.55F - L.rR.x * kLoaderDoorSide, 0.0F,
         L.rearAxle.z + L.rF.z * 0.55F - L.rR.z * kLoaderDoorSide);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearLoader() const {
  Vec4 d = loaderDoorPoint();
  float dx = playerPos.x - d.x;
  float dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < kLoaderReach * kLoaderReach) return true;
  dx = playerPos.x - loader.joint.x;
  dz = playerPos.z - loader.joint.z;
  return dx * dx + dz * dz < 3.0F * 3.0F;
}

// R3 on foot: bring the loader to you, parked ahead and to the right with
// its cab door just in front of you, so Triangle gets straight in.
void RacerGame::summonLoader() {
  float s = sinf(playerYaw);
  float c = cosf(playerYaw);
  const float ahead = 1.8F - 0.55F;  // door sits 0.55 ahead of the rear axle
  float x = playerPos.x + s * ahead + c * kLoaderDoorSide;
  float z = playerPos.z + c * ahead - s * kLoaderDoorSide;
  loader.place(x, z, playerYaw, corners[2].tire.radius);
  say("LOADER HERE");
}

void RacerGame::enterLoader() {
  inLoader = true;
  loader.speed = 0.0F;
  loader.swash = 0.0F;
  loader.hyd.halt();
  camYaw = loader.yawR;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitLoader() {
  playerPos = loaderDoorPoint();
  playerVelY = 0.0F;
  playerYaw = loader.yawR;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  inLoader = false;
  loader.speed = 0.0F;
  loader.swash = 0.0F;
  loader.hyd.halt();
}

void RacerGame::updateInLoader(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  LoaderInput in{};
#ifdef RACER_LOADER_TEST
  testLoaderInput(dt, &in);
#elif defined(RACER_TEST_DIGDEPTH)
  digTestLoaderInput(dt, &in);
#else
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  in.steer = turnShape(analog(l.h));
  in.drive = (held.R2 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
  // One joystick, ISO loader pattern: forward lowers, back raises; left
  // racks the bucket back, right dumps.
  in.lift = analog(r.v);
  in.tilt = -analog(r.h);
#endif
#ifdef RACER_TEST_SELFCLIP
  if (scOn) in = scLd;
#endif
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) {
      loader.lift = 0.25F;
      loader.tilt = 0.35F;
      loader.place(hx, hz, hyaw * 0.017453292F, loader.tireR > 0.05F ? loader.tireR : corners[2].tire.radius);
      loader.hyd.setOilC(40.0F);
    }
  }
  in.drive = 1.0F;
#endif
  loader.update(dt, in);
#ifdef RACER_TEST_HILL
  {
    float worst = 1.0e9F;
    const float kU = Terrain::kUnitsPerMetre;
    for (int w = 0; w < 4; w++) {
      float c = hillTireClear(loader.wheel[w].x, loader.wheel[w].y, loader.wheel[w].z, loader.tireR);
      (void)kU;
      if (c < worst) worst = c;
    }
    {
      // machine-feel sink: untouched snow 2.2 m either side vs the tire bottoms.
      float sx = cosf(loader.yawR), sz = -sinf(loader.yawR), d = 2.2F * kU;
      float ref = 0.5F * (Terrain::heightAt(loader.joint.x + sx * d, loader.joint.z + sz * d) +
                          Terrain::heightAt(loader.joint.x - sx * d, loader.joint.z - sz * d));
      float bot = 0.0F;
      for (int w = 0; w < 4; w++) bot += 0.25F * (loader.wheel[w].y - loader.tireR);
      hillSink((ref - bot) / kU);
    }
    hillPitch(loader.pitch, dt);
    hillRecord("LOADER", loader.joint.x, loader.joint.y, loader.joint.z, loader.hyd.state().speedMs, worst, dt);
  }
#endif
  if (loader.relaxHeavy) ground.holdDetail();
  // M9: tell the operator what the hoses and the pump are doing.
  if (loader.dmg.stageChanged >= 0) {
    int st = loader.dmg.hose[loader.dmg.stageChanged].stage;
    say(st == HoseBurst ? "LIFT HOSE BURST" : (st == HosePinhole ? "LIFT HOSE LEAKING" : "LIFT HOSE WEEPING"));
  }
  {
    bool cav = loader.hyd.state().cavitating;
    if (cav && !loaderCavWarned) say("LOW OIL - PUMP CAVITATING");
    loaderCavWarned = cav;
  }
#ifdef RACER_LOADER_TEST
  {
    float ms = static_cast<float>(loader.hyd.state().stepCycles) * 1000.0F / kEeHzL;
    if (ms > testHydMsMax) testHydMsMax = ms;
    for (int i = 0; i < 4; i++) {
      float m = static_cast<float>(loader.costCyc[i]) * 1000.0F / kEeHzL;
      if (m > testLoaderMs[i]) testLoaderMs[i] = m;
    }
  }
#endif
}

void RacerGame::updateLoaderCamera(float dt) {
  const WheelLoader& L = loader;
  if (firstPerson) {
    Vec4 eye = L.rearAxle + L.rF * 0.6F + L.rU * 1.95F;
    float yaw = L.yawR + 0.5F * L.artic;
    float pitch = -0.18F;
    float cp = cosf(pitch);
    camPos = Vec4(eye.x, eye.y, eye.z);
    camLook = Vec4(eye.x + sinf(yaw) * cp * 4.0F, eye.y + sinf(pitch) * 4.0F,
                   eye.z + cosf(yaw) * cp * 4.0F);
    camYaw = yaw;
    return;
  }
#ifdef RACER_LOADER_TEST
  // Test camera: off the loader's left front, far enough out for the ~10
  // unit line clip, looking between the cab and the bucket.
  {
    Vec4 look = lerp3(L.joint, L.lip, 0.55F);
    look.y += 0.4F;
    Vec4 side = L.rR * -10.5F;
    Vec4 ahead = L.rF * 5.0F;
    Vec4 want(look.x + side.x + ahead.x, look.y + 6.5F, look.z + side.z + ahead.z);
    if (testCamOverride) {
      camPos = testCamPos;
      camLook = testCamLook;
      return;
    }
    if (!testCamInit) {
      camPos = want;
      testCamInit = true;
    }
    camPos += (want - camPos) * (1.0F - expf(-3.0F * dt));
    camLook = look;
    return;
  }
#endif
  float facing = L.yawR + 0.35F * L.artic;
  float d = facing - camYaw;
  while (d > 3.14159265F) d -= 6.2831853F;
  while (d < -3.14159265F) d += 6.2831853F;
  camYaw += d * (1.0F - expf(-6.0F * dt));
  const float dist = 15.0F;
  float cy = cosf(camYaw);
  float sy = sinf(camYaw);
  Vec4 target = L.joint;
  Vec4 desired(target.x - sy * dist, target.y + 6.0F, target.z - cy * dist);
  camPos += (desired - camPos) * (1.0F - expf(-5.0F * dt));
  camLook = Vec4(target.x + sy * 2.0F, target.y + 1.2F, target.z + cy * 2.0F);
  keepLoaderOutOfNearClip();
}

// Tyra drops lines nearer than ~10 units in third person, so keep the
// chase camera at least kMinCam from every part of the loader (pushing it
// straight away from the nearest one).
void RacerGame::keepLoaderOutOfNearClip() {
  const WheelLoader& L = loader;
  const float kMinCam = 11.5F;
  Vec4 pts[5] = {L.rearAxle + L.rF * -1.4F, L.joint, L.lip,
                 L.rearAxle + L.rU * 2.35F, L.frontAxle};
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < 5; i++) {
      Vec4 d = camPos - pts[i];
      float len = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
      if (len >= kMinCam || len < 1e-3F) continue;
      float k = kMinCam / len;
      camPos = Vec4(pts[i].x + d.x * k, pts[i].y + d.y * k, pts[i].z + d.z * k);
    }
  }
}

#ifndef RACER_LOADER_WIRE
// M17: rounded solid wheel loader (Solid kit). -DRACER_LOADER_WIRE keeps lines.
void RacerGame::drawLoaderSolid() {
  using namespace Solid;
  const WheelLoader& L = loader;
  const Color yellow(236.0F, 180.0F, 34.0F), yellowD(196.0F, 146.0F, 26.0F);
  const Color dark(70.0F, 68.0F, 78.0F), rubber(36.0F, 36.0F, 44.0F), hub(206.0F, 204.0F, 214.0F);
  const Color steel(176.0F, 176.0F, 186.0F), chrome(222.0F, 226.0F, 236.0F);
  const Color glass(92.0F, 128.0F, 160.0F), lipC(150.0F, 150.0F, 160.0F), snowC(246.0F, 250.0F, 255.0F);
  // Driven: low detail from the chase distance (it rebuilds every frame while digging).
  setLowDetail(inLoader ? (!firstPerson && isFar(L.joint, 9.0F)) : isFar(L.joint, 24.0F));
  Key key;
  key.add(L.joint); key.add(L.rearAxle); key.add(L.rF); key.add(L.rU); key.add(L.fF); key.add(L.fU); key.add(L.rAxle);
  for (int i = 0; i < 4; i++) key.add(L.wheel[i]);
  key.add(L.lift); key.add(L.tilt); key.add(L.wheelSpin); key.add(L.fill());
  key.add(static_cast<float>(L.loadSoilG)); key.add(static_cast<float>(L.loadG));
  key.add(lowDetail() ? 1.0F : 0.0F); key.add(inLoader && firstPerson ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheLoader, key.v, key.n)) {
    Frame R, Fr;
    R.set(L.rearAxle, L.rF, L.rU, L.rR, 1.0F);
    Fr.set(L.joint, L.fF, L.fU, L.fR, 1.0F);
    const float k = 1.0F;
    shadow(R, 2.6F, 1.5F);
    {
      Frame S;
      S.set((L.wheel[0] + L.wheel[3]) * 0.5F, L.fF, L.fU, L.fR, 1.0F);
    }
    for (int i = 0; i < 4; i++) {
      Tyra::Vec4 ax4 = i < 2 ? L.rAxle : L.fR;
      V3 c = v3(L.wheel[i]);
      V3 other = v3(L.wheel[i ^ 1]);
      V3 ax = v3(ax4);
      if (dot(ax, c - other) < 0.0F) ax = ax * -1.0F;
      wheel(c, ax, L.tireR, 0.30F, L.wheelSpin, rubber, hub, true);
      // burn/realism: arched fenders (rear over the top, front over the top-front).
      if (i < 2) fender(c, v3(L.rF), v3(L.rU), ax, L.tireR * 1.14F, -0.34F, 0.34F, 0.25F, 2.75F, yellowD);
      else fender(c, v3(L.fF), v3(L.fU), ax, L.tireR * 1.14F, -0.34F, 0.34F, 0.55F, 2.35F, yellowD);
    }
    prism(v3(L.wheel[0]), v3(L.wheel[1]), 0.10F, k, 6, v3(L.rU), dark, false, false);
    prism(v3(L.wheel[2]), v3(L.wheel[3]), 0.10F, k, 6, v3(L.fU), dark, false, false);
    // Rear frame: rounded counterweight, engine hood, cab, fenders.
    // burn/realism: rounded counterweight with grille and lamps, engine bay
    // with a hood that slopes down to the rear, exhaust and pre-cleaner.
    const Color redL(220.0F, 40.0F, 40.0F), black(34.0F, 34.0F, 40.0F);
    cbox(R, -1.40F, -1.05F, -0.20F, 0.70F, -0.78F, 0.78F, 0.14F, yellow, true);
    quad(Body, R.p(-1.405F, 0.05F, -0.45F), R.p(-1.405F, 0.05F, 0.45F), R.p(-1.405F, 0.48F, 0.45F), R.p(-1.405F, 0.48F, -0.45F), black);
    for (int s = -1; s <= 1; s += 2) {
      float r = 0.62F * static_cast<float>(s);
      quad(Body, R.p(-1.405F, 0.52F, r - 0.08F), R.p(-1.405F, 0.52F, r + 0.08F), R.p(-1.405F, 0.62F, r + 0.08F),
           R.p(-1.405F, 0.62F, r - 0.08F), redL);
    }
    cbox(R, -1.10F, 0.12F, 0.00F, 0.56F, -0.56F, 0.56F, 0.06F, yellow, true);
    {
      const float hf[5] = {-1.08F, 0.12F, 0.12F, -0.80F, -1.08F};
      const float hu[5] = {0.54F, 0.54F, 0.98F, 0.92F, 0.80F};
      extrude(R, hf, hu, 5, -0.50F, 0.50F, 0.06F, yellow);
      for (int g = 0; g < 3; g++) {  // side louvres
        float f0 = -0.85F + 0.22F * g;
        for (int s = -1; s <= 1; s += 2)
          quad(Body, R.p(f0, 0.66F, 0.505F * s), R.p(f0 + 0.14F, 0.66F, 0.505F * s), R.p(f0 + 0.14F, 0.82F, 0.505F * s),
               R.p(f0, 0.82F, 0.505F * s), dark);
      }
    }
    prism(R.p(-0.45F, 0.92F, 0.25F), R.p(-0.45F, 1.30F, 0.25F), 0.045F, k, 6, v3(L.rF), black, false, true);
    prism(R.p(-0.20F, 0.94F, -0.25F), R.p(-0.20F, 1.16F, -0.25F), 0.08F, k, 8, v3(L.rF), dark, false, true);
    if (!(inLoader && firstPerson)) cabin(R, 0.10F, 1.05F, 0.30F, 2.35F, -0.62F, 0.62F, dark, glass, 1.25F);
    // Front frame, articulation pin, ram lugs and the tilt-ram tower.
    cbox(Fr, 0.00F, 1.70F, -0.15F, 0.35F, -0.45F, 0.45F, 0.06F, yellow);
    cbox(Fr, Rig::Loader::kTiltBaseZ - 0.10F, Rig::Loader::kTiltBaseZ + 0.10F, 0.35F, Rig::Loader::kTiltBaseY - 0.04F, -0.12F, 0.12F, 0.0F, yellow);  // tilt-ram tower under the cross tube
    const float pz = WheelLoader::kArmPivotZ, py = WheelLoader::kArmPivotY;
    for (int s = -1; s <= 1; s += 2) {
      float x = 0.48F * static_cast<float>(s);
      const float tf[3] = {0.05F, 0.95F, pz};
      const float tu[3] = {0.35F, 0.35F, py};
      extrude(Fr, tf, tu, 3, x - 0.04F, x + 0.04F, 0.015F, yellow, true);
    }
    prism(v3(L.joint) + v3(L.fU) * -0.2F, v3(L.joint) + v3(L.fU) * 0.6F, 0.06F, k, 6, v3(L.fF), steel);
    // Lift arms: bevelled bars, lift rams, cross tube.
    float az = pz + WheelLoader::kArmLen * cosf(L.lift), ay = py + WheelLoader::kArmLen * sinf(L.lift);
    float dz = az - pz, dy = ay - py;
    float nz = -dy / WheelLoader::kArmLen, ny = dz / WheelLoader::kArmLen;
    auto AZ = [&](float t, float off) { return pz + dz * t + nz * off; };
    auto AY = [&](float t, float off) { return py + dy * t + ny * off; };
    for (int s = -1; s <= 1; s += 2) {
      float x = 0.58F * static_cast<float>(s);
      const float af[4] = {AZ(-0.04F, -0.08F), AZ(1.02F, -0.07F), AZ(0.92F, 0.13F), AZ(-0.04F, 0.15F)};
      const float au[4] = {AY(-0.04F, -0.08F), AY(1.02F, -0.07F), AY(0.92F, 0.13F), AY(-0.04F, 0.15F)};
      extrude(Fr, af, au, 4, x - 0.07F, x + 0.07F, 0.03F, yellow);
      {
        // Selfclip rig: frame nose -> under the arm, in line with it; a lug
        // from the frame side carries the base pin.
        using namespace Rig::Loader;
        float rx = kArmX * static_cast<float>(s);
        V3 b0 = Fr.p(kLiftBaseZ, kLiftBaseY, rx);
        lug(Fr.p(kLiftBaseZ, kLiftBaseY, kFrameSideX * static_cast<float>(s) * 0.9F), Fr.p(kLiftBaseZ, kLiftBaseY, rx + 0.10F * static_cast<float>(s)), 0.06F, k, dark);
        ramL(b0, Fr.p(AZ(kLiftRodT, kLiftRodN), AY(kLiftRodT, kLiftRodN), rx), 0.08F, k, kLiftBarrel, dark, chrome);
      }
    }
    prism(Fr.p(AZ(0.62F, 0.0F), AY(0.62F, 0.0F), -0.58F), Fr.p(AZ(0.62F, 0.0F), AY(0.62F, 0.0F), 0.58F), 0.07F, k, 6,
          Fr.u, yellowD);
    // Z-bar: crank, link and tilt ram.
    {
      float cz = AZ(0.62F, 0.32F), cy = AY(0.62F, 0.32F);
      float lz, ly;
      L.bucketLocal(-0.18F, 0.40F, &lz, &ly);
      const float r1 = 0.50F, r2 = 1.15F;
      float ex = lz - cz, ey = ly - cy;
      float d = sqrtf(ex * ex + ey * ey);
      float tz, ty;
      if (d < 1e-4F || d > r1 + r2 || d < fabsf(r1 - r2)) {
        float kk = d > 1e-4F ? r1 / d : 0.0F;
        tz = cz + ex * kk;
        ty = cy + ey * kk;
      } else {
        float a = (r1 * r1 - r2 * r2 + d * d) / (2.0F * d);
        float h = sqrtf(r1 * r1 - a * a);
        float mz = cz + ex * a / d, my = cy + ey * a / d;
        float t1z = mz - ey * h / d, t1y = my + ex * h / d;
        float t2z = mz + ey * h / d, t2y = my - ex * h / d;
        bool first = t1y > t2y;
        tz = first ? t1z : t2z;
        ty = first ? t1y : t2y;
      }
      float bz = cz - (tz - cz) * 0.9F, by = cy - (ty - cy) * 0.9F;
      prism(Fr.p(tz, ty, 0.0F), Fr.p(bz, by, 0.0F), 0.08F, k, 6, Fr.r, yellowD);
      prism(Fr.p(cz, cy, -0.12F), Fr.p(cz, cy, 0.12F), 0.06F, k, 6, Fr.u, steel);
      beam(Fr.p(tz, ty, 0.0F), Fr.p(lz, ly, 0.0F), 0.045F, k, steel);
      {
        // Selfclip rig: a cross tube between the arm towers carries the
        // tilt ram's base.
        using namespace Rig::Loader;
        lug(Fr.p(kTiltBaseZ, kTiltBaseY, -kTowerX), Fr.p(kTiltBaseZ, kTiltBaseY, kTowerX), 0.06F, k, yellowD);
        ramL(Fr.p(kTiltBaseZ, kTiltBaseY, 0.0F), Fr.p(bz, by, 0.0F), 0.09F, k, kTiltBarrel, dark, chrome);
      }
    }
    // Bucket shell in its own frame (bucketPoint is affine in u, w, x).
    const float hw = WheelLoader::kBucketHalfW;
    Frame B;
    {
      V3 o = v3(L.bucketPoint(0.0F, 0.0F, 0.0F));
      V3 fu = v3(L.bucketPoint(1.0F, 0.0F, 0.0F)) - o, fw = v3(L.bucketPoint(0.0F, 1.0F, 0.0F)) - o;
      B.set(o, unit(fu), unit(fw), v3(L.fR), 1.0F);
    }
    {
      float pf[WheelLoader::kProfileN], pu[WheelLoader::kProfileN];
      for (int i = 0; i < WheelLoader::kProfileN; i++) {
        pf[i] = WheelLoader::kProfile[i][0];
        pu[i] = WheelLoader::kProfile[i][1];
      }
      openShell(B, pf, pu, WheelLoader::kProfileN, -hw, hw, yellowD, lipC);
    }
    float f = L.fill();
    if (f > 0.01F) {
      const float* lip = WheelLoader::kProfile[0];
      const float* heel = WheelLoader::kProfile[1];
      const float* backLo = WheelLoader::kProfile[2];
      const float* backHi = WheelLoader::kProfile[3];
      const float* spill = WheelLoader::kProfile[4];
      const float kOff = 0.06F;
      float fs = f > 1.0F ? 1.0F : f;
      float wLo = lip[1] + kOff, wHi = backHi[1] - kOff;
      float level = wLo + fs * (wHi - wLo - 0.10F);
      float heap = f > 1.0F ? (f - 1.0F) * 0.40F : 0.0F;
      if (heap > 0.10F) heap = 0.10F;
      const float xIn = hw - 0.08F;
      Color dirtC(150.0F, 110.0F, 70.0F);
      const Color& lc = L.loadSoilG * 2 > L.loadG ? dirtC : snowC;
      auto surf = [&](float un, float xn) {
        float peak = un < 0.70F ? un / 0.70F : (1.0F - un) / 0.30F;
        if (peak < 0.0F) peak = 0.0F;
        float w = level + heap * peak * (1.0F - xn * xn);
        if (w > wHi) w = wHi;
        if (w < wLo) w = wLo;
        float uWall = backLo[0];
        if (w < backLo[1]) {
          float dw = backLo[1] - heel[1];
          float t = dw > 1.0e-4F ? (w - heel[1]) / dw : 0.0F;
          t = t < 0.0F ? 0.0F : (t > 1.0F ? 1.0F : t);
          uWall = heel[0] + t * (backLo[0] - heel[0]);
        }
        float u0 = uWall + kOff;
        float dwm = spill[1] - lip[1];
        float tm = dwm > 1.0e-4F ? (w - lip[1]) / dwm : 0.0F;
        tm = tm < 0.0F ? 0.0F : (tm > 1.0F ? 1.0F : tm);
        float u1 = lip[0] + tm * (spill[0] - lip[0]) - kOff;
        if (u1 < u0) u1 = u0;
        return B.p(u0 + (u1 - u0) * un, w, xn * xIn);
      };
      for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 4; b++) {
          float u0 = a / 3.0F, u1 = (a + 1) / 3.0F, x0 = -1.0F + b * 0.5F, x1 = x0 + 0.5F;
          quad(Body, surf(u0, x0), surf(u1, x0), surf(u1, x1), surf(u0, x1), lc);
        }
      }
    }
    cacheEnd(kCacheLoader);
  }
  setLowDetail(false);
}
#endif

void RacerGame::drawLoader() {
  // M14: a parked machine wholly outside the view cone is skipped.
  if (!inLoader && !machineInView(loader.joint, 8.0F, nullptr)) return;
  const WheelLoader& L = loader;
  Color yellow(250.0F, 196.0F, 40.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color rubber(40.0F, 40.0F, 52.0F);
  Color hub(206.0F, 204.0F, 214.0F);
  Color steel(170.0F, 168.0F, 182.0F);
  Color lipC(255.0F, 120.0F, 60.0F);
  Color snowC(246.0F, 250.0F, 255.0F);

#ifndef RACER_LOADER_WIRE
  drawLoaderSolid();
  (void)yellow;
  (void)dark;
  (void)rubber;
  (void)hub;
  (void)steel;
  (void)lipC;
  (void)snowC;
#else
  for (int i = 0; i < 4; i++) {
    Vec4 axle = i < 2 ? L.rAxle : L.fR;
    drawWheel(L.wheel[i], axle, L.wheelSpin, L.tireR, rubber, hub);
  }
  line(L.wheel[0], L.wheel[1], dark);
  line(L.wheel[2], L.wheel[3], dark);

  auto rearP = [&](float z, float y, float x) {
    return L.rearAxle + L.rF * z + L.rU * y + L.rR * x;
  };
  auto box = [&](auto P, float z0, float z1, float y0, float y1, float hx,
                 const Color& c) {
    Vec4 v[8];
    int n = 0;
    for (int yi = 0; yi < 2; yi++) {
      for (int zi = 0; zi < 2; zi++) {
        for (int xi = 0; xi < 2; xi++) {
          v[n++] = P(zi ? z1 : z0, yi ? y1 : y0, xi ? hx : -hx);
        }
      }
    }
    static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
                                 {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(v[e[k][0]], v[e[k][1]], c);
  };
  // Rear frame: counterweight, engine hood, cab (ROPS) over the pin end.
  box(rearP, -1.40F, -1.10F, -0.20F, 0.70F, 0.78F, yellow);
  box(rearP, -1.10F, 0.10F, 0.00F, 0.95F, 0.55F, yellow);
  box(rearP, 0.10F, 1.05F, 0.30F, 2.35F, 0.62F, dark);
  line(rearP(0.10F, 1.30F, -0.62F), rearP(1.05F, 2.35F, -0.62F), dark);
  line(rearP(0.10F, 1.30F, 0.62F), rearP(1.05F, 2.35F, 0.62F), dark);
  // Rear fenders.
  box(rearP, -0.45F, 0.45F, 0.45F, 0.50F, 1.10F, yellow);

  auto frontP = [&](float z, float y, float x) { return L.armPoint(z, y, x); };
  // Front frame and the arm towers.
  box(frontP, 0.00F, 1.70F, -0.15F, 0.35F, 0.45F, yellow);
  box(frontP, -0.45F, 0.45F, 0.45F, 0.50F, 1.10F, yellow);  // front fenders
  for (int s = -1; s <= 1; s += 2) {
    float x = 0.48F * static_cast<float>(s);
    Vec4 piv = frontP(WheelLoader::kArmPivotZ, WheelLoader::kArmPivotY, x);
    line(frontP(0.05F, 0.35F, x), piv, yellow);
    line(frontP(0.95F, 0.35F, x), piv, yellow);
  }
  // Articulation pin.
  line(L.joint + L.fU * -0.2F, L.joint + L.fU * 0.6F, steel);

  // Lift arms (both sides) and lift cylinders.
  float pz = WheelLoader::kArmPivotZ;
  float py = WheelLoader::kArmPivotY;
  float az = pz + WheelLoader::kArmLen * cosf(L.lift);
  float ay = py + WheelLoader::kArmLen * sinf(L.lift);
  float dz = az - pz;
  float dy = ay - py;
  float nz = -dy / WheelLoader::kArmLen;  // arm normal (up side)
  float ny = dz / WheelLoader::kArmLen;
  auto onArm = [&](float t, float off, float x) {
    return frontP(pz + dz * t + nz * off, py + dy * t + ny * off, x);
  };
  for (int s = -1; s <= 1; s += 2) {
    float x = 0.58F * static_cast<float>(s);
    line(onArm(0.0F, 0.0F, x), onArm(1.0F, 0.0F, x), yellow);
    line(onArm(0.0F, 0.12F, x), onArm(0.85F, 0.12F, x), yellow);
    Vec4 base = frontP(1.15F, 0.05F, 0.68F * static_cast<float>(s));
    Vec4 rod = onArm(0.42F, -0.10F, 0.68F * static_cast<float>(s));
    line(base, lerp3(base, rod, 0.6F), dark);
    line(lerp3(base, rod, 0.6F), rod, steel);
  }
  line(onArm(0.62F, 0.0F, -0.58F), onArm(0.62F, 0.0F, 0.58F), yellow);

  // Z-bar: bell crank on the cross tube, link to the bucket, tilt cylinder
  // to the frame. The crank top is solved from the link length.
  {
    float cz = pz + dz * 0.62F + nz * 0.32F;
    float cy = py + dy * 0.62F + ny * 0.32F;
    float lz, ly;
    L.bucketLocal(-0.18F, 0.40F, &lz, &ly);
    const float r1 = 0.50F;  // crank top arm
    const float r2 = 1.15F;  // link
    float ex = lz - cz;
    float ey = ly - cy;
    float d = sqrtf(ex * ex + ey * ey);
    float tz, ty;
    if (d < 1e-4F || d > r1 + r2 || d < fabsf(r1 - r2)) {
      float k = d > 1e-4F ? r1 / d : 0.0F;
      tz = cz + ex * k;
      ty = cy + ey * k;
    } else {
      float a = (r1 * r1 - r2 * r2 + d * d) / (2.0F * d);
      float h = sqrtf(r1 * r1 - a * a);
      float mz = cz + ex * a / d;
      float my = cy + ey * a / d;
      float t1z = mz - ey * h / d, t1y = my + ex * h / d;
      float t2z = mz + ey * h / d, t2y = my - ex * h / d;
      bool first = t1y > t2y;
      tz = first ? t1z : t2z;
      ty = first ? t1y : t2y;
    }
    float bz = cz - (tz - cz) * 0.9F;
    float by = cy - (ty - cy) * 0.9F;
    Vec4 C = frontP(cz, cy, 0.0F);
    Vec4 T = frontP(tz, ty, 0.0F);
    Vec4 B = frontP(bz, by, 0.0F);
    Vec4 Lg = frontP(lz, ly, 0.0F);
    line(T, B, yellow);
    line(C + L.fR * -0.1F, C + L.fR * 0.1F, steel);
    line(T, Lg, steel);
    Vec4 A0 = frontP(0.70F, 1.20F, -0.06F);
    Vec4 A1 = frontP(0.70F, 1.20F, 0.06F);
    Vec4 B0 = frontP(bz, by, -0.06F);
    Vec4 B1 = frontP(bz, by, 0.06F);
    line(A0, lerp3(A0, B0, 0.55F), dark);
    line(A1, lerp3(A1, B1, 0.55F), dark);
    line(lerp3(A0, B0, 0.55F), B0, steel);
    line(lerp3(A1, B1, 0.55F), B1, steel);
  }

  // Bucket: both side plates, cross members at every profile vertex.
  const float hw = WheelLoader::kBucketHalfW;
  for (int i = 0; i < WheelLoader::kProfileN; i++) {
    int j = (i + 1) % WheelLoader::kProfileN;
    const float* p = WheelLoader::kProfile[i];
    const float* q = WheelLoader::kProfile[j];
    line(L.bucketPoint(p[0], p[1], -hw), L.bucketPoint(q[0], q[1], -hw), yellow);
    line(L.bucketPoint(p[0], p[1], hw), L.bucketPoint(q[0], q[1], hw), yellow);
    if (i != 4) {
      line(L.bucketPoint(p[0], p[1], -hw), L.bucketPoint(p[0], p[1], hw),
           i == 0 ? lipC : yellow);
    }
  }
  // Floor and back wall ribs so the bucket reads as a shell.
  for (int k = 1; k < 4; k++) {
    float x = -hw + 2.0F * hw * static_cast<float>(k) / 4.0F;
    line(L.bucketPoint(1.05F, -0.42F, x), L.bucketPoint(0.08F, -0.42F, x), dark);
    line(L.bucketPoint(-0.12F, -0.22F, x), L.bucketPoint(-0.12F, 0.32F, x), dark);
  }

  // The load, in the bucket frame (bucketPoint applies lift and tilt).
  // Every sample is inset from the shell taken from kProfile: above the
  // floor, in front of the back wall, under the spill guard, short of the
  // mouth, and inside the side plates. Past struck capacity a low crown
  // sits in that opening. Dirt is the soil share of the load; the rest is snow.
  float f = L.fill();
  if (f > 0.01F) {
    const float* lip = WheelLoader::kProfile[0];
    const float* heel = WheelLoader::kProfile[1];
    const float* backLo = WheelLoader::kProfile[2];
    const float* backHi = WheelLoader::kProfile[3];
    const float* spill = WheelLoader::kProfile[4];
    const float kOff = 0.06F;
    float fs = f > 1.0F ? 1.0F : f;
    float wLo = lip[1] + kOff;
    float wHi = backHi[1] - kOff;
    float level = wLo + fs * (wHi - wLo - 0.10F);
    float heap = f > 1.0F ? (f - 1.0F) * 0.40F : 0.0F;
    if (heap > 0.10F) heap = 0.10F;
    const float xIn = hw - 0.08F;
    Color dirtC(150.0F, 110.0F, 70.0F);
    const Color& lc = L.loadSoilG * 2 > L.loadG ? dirtC : snowC;
    auto surf = [&](float un, float xn) {
      float peak = un < 0.70F ? un / 0.70F : (1.0F - un) / 0.30F;
      if (peak < 0.0F) peak = 0.0F;
      float w = level + heap * peak * (1.0F - xn * xn);
      if (w > wHi) w = wHi;
      if (w < wLo) w = wLo;
      // Back: slant from the heel up to the low back, then the vertical wall.
      float uWall = backLo[0];
      if (w < backLo[1]) {
        float dw = backLo[1] - heel[1];
        float t = dw > 1.0e-4F ? (w - heel[1]) / dw : 0.0F;
        if (t < 0.0F) t = 0.0F;
        if (t > 1.0F) t = 1.0F;
        uWall = heel[0] + t * (backLo[0] - heel[0]);
      }
      float u0 = uWall + kOff;
      // Mouth: lip up to the spill guard, pulled back inside the edge.
      float dwm = spill[1] - lip[1];
      float tm = dwm > 1.0e-4F ? (w - lip[1]) / dwm : 0.0F;
      if (tm < 0.0F) tm = 0.0F;
      if (tm > 1.0F) tm = 1.0F;
      float u1 = lip[0] + tm * (spill[0] - lip[0]) - kOff;
      if (u1 < u0) u1 = u0;
      return L.bucketPoint(u0 + (u1 - u0) * un, w, xn * xIn);
    };
    const int nu = 5;
    const int nx = 8;
    for (int a = 0; a <= nu; a++) {
      float un = static_cast<float>(a) / static_cast<float>(nu);
      for (int b = 0; b < nx; b++) {
        float x0 = -1.0F + 2.0F * static_cast<float>(b) / static_cast<float>(nx);
        float x1 = -1.0F + 2.0F * static_cast<float>(b + 1) / static_cast<float>(nx);
        line(surf(un, x0), surf(un, x1), lc);
      }
    }
    for (int b = 0; b <= 4; b++) {
      float xn = -1.0F + 2.0F * static_cast<float>(b) / 4.0F;
      for (int a = 0; a < nu; a++) {
        float u0n = static_cast<float>(a) / static_cast<float>(nu);
        float u1n = static_cast<float>(a + 1) / static_cast<float>(nu);
        line(surf(u0n, xn), surf(u1n, xn), lc);
      }
    }
  }

#endif
  // M9: the lift cap hoses (black; amber weeping, red split), the oil
  // spraying out of a leak, and a loose rock.
  {
    Color hoseC(30.0F, 30.0F, 36.0F);
    Color weepC(220.0F, 150.0F, 40.0F);
    Color splitC(235.0F, 40.0F, 30.0F);
    Color oilC(70.0F, 46.0F, 20.0F);
    const HydraulicsState& h = L.hyd.state();
    for (int i = 0; i < Damage::kHoseN; i++) {
      Vec4 a, b;
      L.hoseEnds(i, &a, &b);
      int st = L.dmg.hose[i].stage;
      line(a, b, st == HoseOk ? hoseC : (st == HoseWeep ? weepC : splitC));
      if (st >= HosePinhole && h.leakQ > 1e-7F) {
        // A fan of spray from the split to the ground, longer with flow.
        Vec4 m = lerp3(a, b, 0.6F);
        float lpm = h.leakQ * 60000.0F;
        float reach = 0.15F + (lpm > 60.0F ? 60.0F : lpm) * 0.02F;
        for (int k = -2; k <= 2; k++) {
          float ang = L.yawR + L.artic + 0.35F * static_cast<float>(k) + 3.1416F * 0.5F *
                      (i == 0 ? -1.0F : 1.0F);
          Vec4 e(m.x + sinf(ang) * reach, 0.0F, m.z + cosf(ang) * reach);
          e.y = Terrain::heightAt(e.x, e.z) + 0.02F;
          line(m, e, oilC);
        }
      }
    }
    const Rock& r = L.dmg.rock;
    if (r.live) {
      Color rockC(120.0F, 112.0F, 108.0F);
      drawBoxYaw(Vec4(r.pos.x, r.pos.y - r.radiusU, r.pos.z), 0.6F, r.radiusU * 0.9F,
                 r.radiusU * 0.9F, r.radiusU * 0.9F, rockC);
    }
  }

  if (!inLoader && !inCar && !atBench && nearLoader()) {
    Vec4 d = loaderDoorPoint();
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

// Edited ground: a fine line grid over the dirty box at the cell heights.
// Scraped cells (little or no snow left) draw in shade, piled snow bright.
void RacerGame::drawTerrainEdits() {
  int x0, z0, x1, z1;
  if (!Terrain::dirtyBox(&x0, &z0, &x1, &z1)) return;
  x0 -= 4;
  z0 -= 4;
  x1 += 4;
  z1 += 4;
  // Only the part near the action, so the grid stays fine.
  {
    const Vec4& f = inLoader ? loader.joint : (inCar ? carPos : playerPos);
    const int kReach = 48;
    int fx = Terrain::cellOf(f.x);
    int fz = Terrain::cellOf(f.z);
    if (x0 < fx - kReach) x0 = fx - kReach;
    if (x1 > fx + kReach) x1 = fx + kReach;
    if (z0 < fz - kReach) z0 = fz - kReach;
    if (z1 > fz + kReach) z1 = fz + kReach;
    if (x0 > x1 || z0 > z1) return;
  }
  // Keep the overlay near the focus and within a fixed line budget.
  int span = (x1 - x0) > (z1 - z0) ? (x1 - x0) : (z1 - z0);
  int stride = span / 22 + 1;
  if (stride < 2) stride = 2;
  const int kMax = 30;
  int nx = (x1 - x0) / stride + 1;
  int nz = (z1 - z0) / stride + 1;
  if (nx > kMax) nx = kMax;
  if (nz > kMax) nz = kMax;
  static float hts[kMax][kMax];
  static unsigned char kind[kMax][kMax];  // 0 none, 1 snow, 2 scraped, 3 piled, 4 packed
  for (int j = 0; j < nz; j++) {
    for (int i = 0; i < nx; i++) {
      int ix = x0 + i * stride;
      int iz = z0 + j * stride;
      if (!Terrain::chunkEdited(ix, iz)) {
        kind[j][i] = 0;
        continue;
      }
      const Terrain::Column* cp = Terrain::storedColumnAt(ix, iz);
      if (!cp) {
        kind[j][i] = 0;
        continue;
      }
      const Terrain::Column& c = *cp;
      hts[j][i] = Terrain::columnTop(c) + 0.03F;
      float snowT = 0.0F;
      bool touched = false;
      if (c.n > 0 && c.s[c.n - 1].mat == Terrain::MatSnow) {
        snowT = c.s[c.n - 1].top - c.s[c.n - 1].bot;
        touched = (c.s[c.n - 1].flags & 1) != 0;
      } else if (c.n > 0) {
        touched = true;
      }
      bool packed = c.n > 0 && c.s[c.n - 1].mat == Terrain::MatSnow &&
                    (c.s[c.n - 1].flags & 2) != 0;
      if (packed) {
        kind[j][i] = 4;
      } else if (!touched) {
        kind[j][i] = 1;
      } else if (snowT < 0.30F) {
        kind[j][i] = 2;
      } else if (snowT > 0.72F) {
        kind[j][i] = 3;
      } else {
        kind[j][i] = 1;
      }
    }
  }
  Color snowC(236.0F, 228.0F, 236.0F);
  Color cutC(150.0F, 132.0F, 210.0F);
  Color pileC(255.0F, 255.0F, 255.0F);
  Color packC(176.0F, 168.0F, 196.0F);
  auto colorOf = [&](int a, int b) -> const Color& {
    if (a == 4 && b == 4) return packC;
    if (a == 2 || b == 2) return cutC;
    if (a == 3 || b == 3) return pileC;
    return snowC;
  };
  for (int j = 0; j < nz; j++) {
    for (int i = 0; i < nx; i++) {
      if (kind[j][i] == 0) continue;
      float x = Terrain::cellCentre(x0 + i * stride);
      float z = Terrain::cellCentre(z0 + j * stride);
      if (i + 1 < nx && kind[j][i + 1] != 0) {
        float x2 = Terrain::cellCentre(x0 + (i + 1) * stride);
        line(Vec4(x, hts[j][i], z), Vec4(x2, hts[j][i + 1], z),
             colorOf(kind[j][i], kind[j][i + 1]));
      }
      if (j + 1 < nz && kind[j + 1][i] != 0) {
        float z2 = Terrain::cellCentre(z0 + (j + 1) * stride);
        line(Vec4(x, hts[j][i], z), Vec4(x, hts[j + 1][i], z2),
             colorOf(kind[j][i], kind[j + 1][i]));
      }
    }
  }
}

#ifdef RACER_LOADER_TEST
// Scripted scoop: settle, lower the bucket, drive into the snow until the
// bucket is full (or the time runs out), rack back, lift, back off so the
// dent is in view, hold, then tip it out (early dump, plan M2) and hold.
// Masses and frame times go to the EE console.
void RacerGame::testScoopReport(const char* tag) {
  testHashReport(tag);
  testSkipNext = true;  // this frame does test-only scans and printing
  long long now = Terrain::snowMassNowG();
  long long base = Terrain::snowMassBaseG();
  // Snow books: the bucket's snow (its dirt is checked by the tests that
  // dig dirt, against a box of the ground around them).
  long long bucket = loader.loadG - loader.loadSoilG;
  long long err = now + bucket - base + Terrain::lostG();
  long long moved = loader.cutTotalG > 0 ? loader.cutTotalG : 1;
  float errPctMoved = 100.0F * static_cast<float>(err) / static_cast<float>(moved);
  float errPctBase = base > 0 ? 100.0F * static_cast<float>(err) / static_cast<float>(base) : 0.0F;
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("MASS %s t=%.2f ground=%lldg bucket=%lldg base=%lldg err=%lldg "
         "(%.4f%% of moved, %.6f%% of base) cut=%lldg dumped=%lldg graded=%lldg lost=%dg fill=%.0f%% "
         "lift=%.2f tilt=%.2f sink=%.3fu tris=%d remesh=%d quadsmax=%d chunks=%d refused=%d sync=%d frame avg=%.2fms max=%.2fms "
         "(%.1f fps) cpu avg=%.2fms max=%.2fms over %d frames (+%d report frames "
         "not timed)\n",
         tag, scoopClock, now, bucket, base, err, errPctMoved, errPctBase,
         loader.cutTotalG, loader.dumpedTotalG, loader.gradedTotalG,
         Terrain::lostG(), loader.fill() * 100.0F,
         loader.lift, loader.tilt,
         Terrain::generator(loader.rx, loader.rz) + loader.tireR - loader.rearAxle.y,
         ground.lastTris(), testRemeshSum, testQuadsMax, Terrain::chunksInUse(),
         Terrain::refusedEdits(), Terrain::syncFills(), avgMs, testFrameMsMax,
         avgMs > 0.0F ? 1000.0F / avgMs : 0.0F, cpuMs, testCpuMsMax,
         testFrames, testSkippedFrames);
  {
    float k = 1000.0F / kEeHzL;
    const unsigned int* w = testCostWorst;
    printf("COST %s worst-cpu frame ms: upd=%.2f loader=%.2f service=%.2f misc=%.2f ground=%.2f "
           "world=%.2f edits=%.2f draw=%.2f flush=%.2f (cubes=%.2f car=%.2f loader=%.2f) gq=%d [tops=%.2f corners=%.2f colours=%.2f quads=%.2f detail=%.2f]\n",
           tag, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k, w[5] * k, w[6] * k,
           w[7] * k, w[8] * k, w[9] * k, w[10] * k, w[11] * k, testWorstQuads, testWorstPhase[0] * k, testWorstPhase[1] * k,
           testWorstPhase[2] * k, testWorstPhase[3] * k, testWorstPhase[4] * k);
    for (int i = 0; i < kCostN; i++) testCostWorst[i] = 0;
  }
  printf("BODY %s pitch %.2f deg roll %.2f deg axle %.2f deg heave %.4f m/s rates %.4f %.4f rad/s "
         "tires RL %.1f RR %.1f FL %.1f FR %.1f kN\n",
         tag, loader.pitch * 57.2958F, loader.roll * 57.2958F, loader.axleRoll * 57.2958F, loader.bodyVy,
         loader.pitchRate, loader.rollRate, loader.wheelLoadN[0] * 1e-3F, loader.wheelLoadN[1] * 1e-3F,
         loader.wheelLoadN[2] * 1e-3F, loader.wheelLoadN[3] * 1e-3F);
  {
    const HydraulicsState& h = loader.hyd.state();
    printf("HYD %s drive %.0f bar relief %.1f L/min v %.2f m/s trac %.1f kN dig %.1f kN | work %.0f bar "
           "lift %.0f tilt %.0f bypass %.0f relief %.1f L/min (lift load %.0f bar) | oil %.1f C %.0f cSt "
           "heat %.1f kW cool %.2f kW hydcost %.3f ms\n",
           tag, h.driveP * 1e-5F, h.driveQReliefM3s * 60000.0F, h.speedMs, h.tractionN * 1e-3F,
           loader.digResistN * 1e-3F, h.workP * 1e-5F, h.liftQ * 60000.0F, h.tiltQ * 60000.0F,
           h.bypassQ * 60000.0F, h.workQReliefM3s * 60000.0F, loader.liftLoadPa * 1e-5F, h.oilC,
           h.viscCst, h.heatW * 1e-3F, h.coolW * 1e-3F, testHydMsMax);
    printf("LOADCOST %s max ms: dig %.2f pose+tires %.2f cut/dump/grade %.2f slump %.2f\n", tag,
           testLoaderMs[0], testLoaderMs[1], testLoaderMs[2], testLoaderMs[3]);
    for (int i = 0; i < 4; i++) testLoaderMs[i] = 0.0F;
    testHydMsMax = 0.0F;
  }
  testRemeshSum = 0;
  testQuadsMax = 0;
  testFrameMsSum = 0.0F;
  testFrameMsMax = 0.0F;
  testCpuMsSum = 0.0F;
  testCpuMsMax = 0.0F;
  testFrames = 0;
}

void RacerGame::testCost(int i) {
  unsigned int now;
  asm volatile("mfc0 %0, $9" : "=r"(now));
  testCostCur[i] += now - testCostStamp;
  testCostStamp = now;
}

void RacerGame::testScoopNoteFrame(unsigned int frameCycles,
                                   unsigned int cpuCycles) {
  // Frames that ran a report (stats scans over thousands of columns and
  // console printing) are test instrumentation, counted apart. The timing
  // noted now is the previous loop's, so the flag is delayed one loop.
  bool skip = testSkipPending;
  testSkipPending = testSkipNext;
  testSkipNext = false;
  if (skip) {
    testSkippedFrames++;
    return;
  }
  float ms = static_cast<float>(frameCycles) * 1000.0F / kEeHzL;
  float cpu = static_cast<float>(cpuCycles) * 1000.0F / kEeHzL;
  if (ms > 0.0F && ms < 500.0F) {
    testFrameMsSum += ms;
    if (ms > testFrameMsMax) testFrameMsMax = ms;
    if (ms > 17.5F) {
      const float k = 1000.0F / kEeHzL;
      const unsigned int* w = testCostPrev;
      printf("SLOW frame %.2fms cpu %.2fms phase %d t=%.2f: upd=%.2f loader=%.2f service=%.2f misc=%.2f "
             "ground=%.2f world=%.2f edits=%.2f draw=%.2f flush=%.2f [tops=%.2f corners=%.2f colours=%.2f "
             "quads=%.2f detail=%.2f] (cubes=%.2f car=%.2f loaderdraw=%.2f) loader: dig=%.2f pose=%.2f cut=%.2f slump=%.2f hyd=%.2f\n",
             ms, cpu, testPhase, testPhaseClock, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k,
             w[5] * k, w[6] * k, w[7] * k, w[8] * k, testPrevPhase[0] * k, testPrevPhase[1] * k,
             testPrevPhase[2] * k, testPrevPhase[3] * k, testPrevPhase[4] * k, w[9] * k, w[10] * k,
             w[11] * k, testLoaderPrev[0] * k,
             testLoaderPrev[1] * k, testLoaderPrev[2] * k, testLoaderPrev[3] * k, testLoaderPrev[4] * k);
      testSkipPending = true;  // this loop prints: not a game frame
    }
    testCpuMsSum += cpu;
    if (cpu > testCpuMsMax) {
      testCpuMsMax = cpu;
      for (int i = 0; i < kCostN; i++) testCostWorst[i] = testCostPrev[i];
      testWorstQuads = testPrevQuads;
      for (int i = 0; i < 5; i++) testWorstPhase[i] = testPrevPhase[i];
    }
    testFrames++;
  }
}

void RacerGame::testPhaseTo(int p, const char* name) {
  if (testPhase == p) return;
  testPhase = p;
  testPhaseClock = 0.0F;
  say(name);
  printf("LOADER phase %d %s t=%.2f\n", p, name, scoopClock);
}

void RacerGame::testPileReport(const char* tag, float tx, float tz) {
  testSkipNext = true;
  Terrain::PileStats st = Terrain::pileStats(tx, tz, 28);
  float dx = st.cx - tx;
  float dz = st.cz - tz;
  printf("PILE %s target=(%.2f,%.2f) centroid=(%.2f,%.2f) off=%.2fu (%.2fm) "
         "peak=%.3fu (%.2fm) volume=%.3fm3 cells=%d maxSlope=%.2f "
         "(repose %.2f) steep=%.1f%% lost=%dg\n",
         tag, tx, tz, st.cx, st.cz, sqrtf(dx * dx + dz * dz),
         sqrtf(dx * dx + dz * dz) / Terrain::kUnitsPerMetre, st.peak,
         st.peak / Terrain::kUnitsPerMetre, st.volumeM3, st.cells, st.maxSlope,
         Terrain::kMaterials[Terrain::MatSnow].reposeTan, st.steepFrac * 100.0F,
         Terrain::lostG());
}

#ifdef RACER_TEST_SCOOPCARRY
// Scoop and carry: a heap of snow on soil ahead (mode 1) or flat ground
// with the lip tipped down (mode 2). Drive in with the bucket down until it
// is full, rack back, lift, back off, carry, tip it out. Books in a fixed
// box: volume cut (ground now below where it was) against the bucket's
// load, volume raised elsewhere while scooping (spray / pushed), mass.
#ifndef RACER_SCOOPCARRY_MODE
#define RACER_SCOOPCARRY_MODE 1
#endif
namespace {
constexpr int kScMax = 60000;
float gSc0[kScMax];
int gScBox[4];
float scTop(int ix, int iz) {
  Terrain::Column c;
  Terrain::columnAt(ix, iz, &c);
  return c.n > 0 ? Terrain::columnTop(c) : Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
}
void scSnap() {
  int w = gScBox[2] - gScBox[0] + 1;
  for (int iz = gScBox[1]; iz <= gScBox[3]; iz++)
    for (int ix = gScBox[0]; ix <= gScBox[2]; ix++) gSc0[(iz - gScBox[1]) * w + (ix - gScBox[0])] = scTop(ix, iz);
}
long long scMass() {
  long long m = 0;
  for (int iz = gScBox[1]; iz <= gScBox[3]; iz++)
    for (int ix = gScBox[0]; ix <= gScBox[2]; ix++) {
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      for (int s = 0; s < c.n; s++)
        if (c.s[s].mat != Terrain::MatRock) m += c.s[s].massG;
    }
  return m;
}
long long gScMass0 = 0;
void scScan(const WheelLoader& L, const char* tag, float t) {
  const float u = Terrain::kUnitsPerMetre;
  int w = gScBox[2] - gScBox[0] + 1;
  double cutV = 0.0, upV = 0.0;
  float maxUp = 0.0F, maxDown = 0.0F;
  for (int iz = gScBox[1]; iz <= gScBox[3]; iz++)
    for (int ix = gScBox[0]; ix <= gScBox[2]; ix++) {
      float d = (scTop(ix, iz) - gSc0[(iz - gScBox[1]) * w + (ix - gScBox[0])]) / u;
      if (d < -0.005F) { cutV -= d * Terrain::kCellAreaM2; if (-d > maxDown) maxDown = -d; }
      if (d > 0.005F) { upV += d * Terrain::kCellAreaM2; if (d > maxUp) maxUp = d; }
    }
  long long m = scMass() + L.loadG;
  Vec4 lip = L.bucketPoint(WheelLoader::kProfile[0][0], WheelLoader::kProfile[0][1], 0.0F);
  float lipGap = (lip.y - scTop(Terrain::cellOf(lip.x), Terrain::cellOf(lip.z))) / u;
  printf("SC %s t=%.2f cutV=%.3fm3 upV=%.3fm3 net=%.3fm3 load=%.3fm3 (%dg, %.0f%% of heaped %.2f) maxCut=%.2fm maxUp=%.2fm "
         "pushed=%lldg cutTot=%lldg dumped=%lldg dmass=%lldg lost=%d lift=%.2f tilt=%.2f lipGap=%.2fm v=%.2f dig=%.1fkN\n",
         tag, t, cutV, upV, cutV - upV, L.loadM3, L.loadG, 100.0F * L.loadM3 / L.heapedCapacityM3(), L.heapedCapacityM3(),
         maxDown, maxUp, L.pushedTotalG, L.cutTotalG, L.dumpedTotalG, m - gScMass0, Terrain::lostG(), L.lift, L.tilt, lipGap,
         L.speed / u, L.digResistN * 1e-3F);
}
}  // namespace
#endif

void RacerGame::testLoaderInput(float dt, LoaderInput* in) {
  scoopClock += dt;
  testPhaseClock += dt;
#ifdef RACER_DETAIL_FORCE_MISS
  // The t=24 15-flag rebuild occurs during DUMP (phase 9, ~22.7-25.3),
  // first reported at t=24.03. Arm after 23.5s; GroundRenderer consumes
  // this on the first subsequent draw that has stale span detail.
  if (scoopClock >= 23.5F) ground.armDetailMiss();
#endif
  if (testPhase < 0) {
    printf("LOADER start: loader at %.2f %.2f yaw %.2f, bucket struck %.3f m3 "
           "heaped %.3f m3, top speed %.2f u/s per stroke, cell %.3f u "
           "(%.2f m), sim disc %.1f u\n",
           loader.rx, loader.rz, loader.yawR, loader.struckCapacityM3(),
           loader.heapedCapacityM3(), loader.vMaxPerSwash, Terrain::kCell,
           Terrain::kCellM, Terrain::kSimDiscRadius);
    testPhaseTo(0, "SETTLE");
  }
#if defined(RACER_TEST_STREAM)
  // Scoop and dump first (phases 0-8), then the save/load script (10+).
  if (testPhase < 10) {
    testScoopScript(in);
    if (testPhase == 8 && testPhaseClock > 3.0F) testPhaseTo(10, "EDITS SETTLE");
  } else {
    testStreamScript(in);
  }
  bool done = testPhase >= 40;
#elif defined(RACER_TEST_ADT)
  { AdtInput ain{}; testAdtScript(in, &ain, 0.0F); }
  bool done = testPhase >= 50;
#elif defined(RACER_TEST_DEPOT)
  testDepotScript(in);
  bool done = testPhase >= 20;
#elif defined(RACER_TEST_DAMAGE)
  testDamageScript(in);
  bool done = testPhase >= 20;
#elif defined(RACER_TEST_LOADER)
  testLoaderScript(in);
  bool done = testPhase >= 20;
#elif defined(RACER_TEST_DUMP)
  testDumpScript(in);
  bool done = testPhase >= 20;
#elif defined(RACER_TEST_SCOOPCARRY)
  {
    WheelLoader& L = loader;
    const float u = Terrain::kUnitsPerMetre;
    float level = -L.tilt * 3.0F;
    static float sLast = 0.0F;
    static float sX0 = 0.0F, sZ0 = 0.0F;
    auto go = [&](int p, const char* name) {
      scScan(L, name, scoopClock);
      testPhaseTo(p, name);
      sLast = scoopClock;
    };
    switch (testPhase) {
      case 0:
        if (testPhaseClock > 1.0F) {
          float fx = sinf(L.yawR), fz = cosf(L.yawR);
          float cx = L.rx + fx * 2.0F * u, cz = L.rz + fz * 2.0F * u;
          gScBox[0] = Terrain::cellOf(cx - 9.0F * u); gScBox[2] = Terrain::cellOf(cx + 9.0F * u);
          gScBox[1] = Terrain::cellOf(cz - 9.0F * u); gScBox[3] = Terrain::cellOf(cz + 9.0F * u);
          while ((gScBox[2] - gScBox[0] + 1) * (gScBox[3] - gScBox[1] + 1) > kScMax) { gScBox[1]++; gScBox[3]--; }
#if RACER_SCOOPCARRY_MODE == 1
          // A heap of loose snow (1.0 m high, 2.2 m radius, about 5 m3) whose
          // near toe is 1.5 m ahead of the lip.
          {
            Vec4 lip = L.bucketPoint(WheelLoader::kProfile[0][0], WheelLoader::kProfile[0][1], 0.0F);
            float hx = lip.x + fx * 3.7F * u, hz = lip.z + fz * 3.7F * u;
            Terrain::setSimCenter(hx, hz);
            int placed = 0;
            for (int iz = Terrain::cellOf(hz - 2.4F * u); iz <= Terrain::cellOf(hz + 2.4F * u); iz++)
              for (int ix = Terrain::cellOf(hx - 2.4F * u); ix <= Terrain::cellOf(hx + 2.4F * u); ix++) {
                float dx = (Terrain::cellCentre(ix) - hx) / u, dz = (Terrain::cellCentre(iz) - hz) / u;
                float h = 1.0F - 0.4545F * sqrtf(dx * dx + dz * dz);
                if (h <= 0.0F) continue;
                int g = static_cast<int>(h * Terrain::kCellAreaM2 * 150.0F * 1000.0F);
                placed += Terrain::deposit(ix, iz, Terrain::MatSnow, g, 150);
              }
            Terrain::setSimCenter(L.rx, L.rz);
            printf("SC heap placed %d g (%.2f m3 at 150)\n", placed, placed / 150000.0F);
          }
#endif
#if RACER_SCOOPCARRY_MODE == 3
          // Bare dirt: the snow on a 3 m x 7 m strip ahead is lifted off and
          // laid in a row 4 m to the right (mass moves, books balance).
          {
            Vec4 lip = L.bucketPoint(WheelLoader::kProfile[0][0], WheelLoader::kProfile[0][1], 0.0F);
            float rxv = cosf(L.yawR), rzv = -sinf(L.yawR);
            Terrain::setSimCenter(lip.x + fx * 3.0F * u, lip.z + fz * 3.0F * u);
            long long moved = 0;
            for (float t = -0.5F; t <= 7.0F; t += 0.05F)
              for (float l = -1.5F; l <= 1.5F; l += 0.05F) {
                float px = lip.x + (fx * t + rxv * l) * u, pz = lip.z + (fz * t + rzv * l) * u;
                int ix = Terrain::cellOf(px), iz = Terrain::cellOf(pz);
                float st = Terrain::solidTopAt(px, pz);
                float vol = 0.0F;
                int g = Terrain::carveAbove(ix, iz, st, Terrain::MatSnow, 1 << 28, &vol);
                if (g <= 0) continue;
                moved += g;
                float qx = px + rxv * 4.0F * u, qz = pz + rzv * 4.0F * u;
                Terrain::deposit(Terrain::cellOf(qx), Terrain::cellOf(qz), Terrain::MatSnow, g, 150);
              }
            Terrain::setSimCenter(L.rx, L.rz);
            printf("SC bared dirt: moved %lld g of snow\n", moved);
          }
#endif
          scSnap();
          gScMass0 = scMass();
          sX0 = L.rx; sZ0 = L.rz;
          go(1, "LOWER BUCKET");
        }
        break;
      case 1:
        in->lift = -1.0F;
#if RACER_SCOOPCARRY_MODE == 1
        in->tilt = level;
#else
        in->tilt = (-0.12F - L.tilt) * 3.0F;  // lip tipped down a little
#endif
        if (testPhaseClock > 1.8F) go(2, "SCOOP");
        break;
      case 2:
        in->drive = 0.55F;
        in->lift = -0.3F;
#if RACER_SCOOPCARRY_MODE == 1
        in->tilt = level;
#else
        in->tilt = (-0.12F - L.tilt) * 3.0F;
#endif
        if (scoopClock - sLast > 1.0F) { scScan(L, "scoop", scoopClock); sLast = scoopClock; }
        if (L.loadM3 >= L.heapedCapacityM3() - 0.003F) { if (testPhaseClock > 0.0F) go(3, "FULL"); }
        else if (testPhaseClock > 10.0F) go(3, "TIMEOUT");
        break;
      case 3:
        // A real operator keeps driving a moment after it is full: does the
        // full bucket shove the heap around?
        in->drive = 0.55F;
        in->lift = -0.3F;
        in->tilt = level;
        if (testPhaseClock > 1.5F) go(4, "RACK+LIFT");
        break;
      case 4:
        in->tilt = L.tilt < 0.55F ? 1.0F : 0.0F;
        in->lift = testPhaseClock > 0.6F ? 1.0F : 0.0F;
        if (L.lift > 0.3F) go(5, "CARRY");
        break;
      case 5:
        in->drive = -0.5F;
        if (testPhaseClock > 3.0F) go(6, "STOP");
        break;
      case 6:
        if (testPhaseClock > 1.0F) go(7, "DUMP");
        break;
      case 7:
        in->tilt = -1.0F;
        if (testPhaseClock > 3.0F) go(8, "DUMPED");
        break;
      case 8:
        if (testPhaseClock > 4.0F) go(9, "FINAL");
        break;
      default:
        break;
    }
    (void)sX0; (void)sZ0;
  }
  bool done = testPhase >= 9;
#else
  testScoopScript(in);
  bool done = testPhase == 8;
#endif
  if (done && scoopClock - testLastPrint > 6.0F) {
    testScoopReport("hold");
    testLastPrint = scoopClock;
  } else if (!done && scoopClock - testLastPrint > 1.0F) {
    testScoopReport("tick");
    testLastPrint = scoopClock;
  }
}

// Scripted scoop: settle, lower the bucket, drive into the snow until the
// bucket is full (or the time runs out), rack back, lift, back off so the
// dent is in view, hold, then tip it out and hold.
void RacerGame::testScoopScript(LoaderInput* in) {
  float level = -loader.tilt * 3.0F;
  switch (testPhase) {
    case 0:
      if (testPhaseClock > 1.0F) testPhaseTo(1, "LOWER BUCKET");
      break;
    case 1:
      in->lift = -1.0F;
      in->tilt = level;
      if (testPhaseClock > 1.8F) {
        testScoopReport("before");
        testPhaseTo(2, "SCOOP SNOW");
      }
      break;
    case 2:
      in->drive = 0.55F;
      in->lift = -0.3F;
      in->tilt = level;
      if (loader.fill() >= 1.20F || testPhaseClock > 6.0F) testPhaseTo(3, "STOP");
      break;
    case 3:
      in->tilt = 1.0F;  // rack back as it stops
      if (testPhaseClock > 0.9F) testPhaseTo(4, "LIFT");
      break;
    case 4:
      in->lift = 1.0F;
      in->tilt = loader.tilt < 0.55F ? 1.0F : 0.0F;
      if (loader.lift > 0.55F) testPhaseTo(5, "BACK OFF");
      break;
    case 5:
      in->drive = -0.45F;
      if (testPhaseClock > 1.6F) testPhaseTo(6, "HOLDING SNOW");
      break;
    case 6:
      if (testPhaseClock > 0.5F && !testReported) {
        testScoopReport("lifted");
        testReported = true;
      }
      if (testPhaseClock > 8.0F) testPhaseTo(7, "DUMP");
      break;
    case 7:
      in->tilt = -1.0F;
      if (testPhaseClock > 2.5F) testPhaseTo(8, "DUMPED");
      break;
    case 8:
      if (testPhaseClock > 3.0F && testReported) {
        testScoopReport("dumped");
        testReported = false;
      }
      break;
    default:
      break;
  }
}

#if defined(RACER_TEST_DUMP) || defined(RACER_TEST_LOADER) || defined(RACER_TEST_ADT) || defined(RACER_TEST_STREAM)
// Scripted dump (plan M2): scoop as in the scoop test, carry the load to a
// target spot off to the side, tip it out there, let it settle into a pile
// at the angle of repose, then drive past it, set the edge down at the old
// snow level and back-drag the pile flat. Mass and pile shape are printed.
namespace {
constexpr float kDumpTx = 31.5F;
constexpr float kDumpTz = 11.0F;
float wrapPi(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}
}  // namespace

void RacerGame::testBuildUndercutCam() {
  // In the trench, looking +x at the bank (the loader is behind it).
  float bxw = Terrain::cellCentre(testSiteX);
  float bzw = Terrain::cellCentre(testSiteZ);
  testCamPos = Vec4(bxw - 3.9F, testFloorY + 0.85F, bzw - 0.3F);
  testCamLook = Vec4(bxw + 1.0F, testFloorY + 0.35F, bzw);
}

void RacerGame::testBuildUndercut() {
  const WheelLoader& L = loader;
  // Bank face 7 units on the loader's -x side; trench beyond it, spoil
  // beyond that. The camera sits in the trench looking +x, so the bank is
  // between it and the loader.
  int bx = Terrain::cellOf(L.joint.x - 7.0F);
  int bz = Terrain::cellOf(L.joint.z);
  testSiteX = bx;
  testSiteZ = bz;
  long long snowMoved = 0, soilCut = 0, soilPlaced = 0, soilUnder = 0;
  // Snow and soil go to separate spoil rows (a column holds 4 spans, so
  // alternating materials on one spot would run out).
  for (int dz = -8; dz <= 8; dz++) {
    for (int dx = -44; dx < 0; dx++) {
      int ix = bx + dx, iz = bz + dz;
      float soilTop = Terrain::solidTopAt(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
      int g;
      while ((g = Terrain::moveSnow(ix, iz, bx - 56 + (dx & 3), iz, soilTop - 0.01F, 200000)) > 0) {
        snowMoved += g;
      }
    }
  }
  for (int dz = -8; dz <= 8; dz++) {
    for (int dx = -44; dx < 0; dx++) {
      int ix = bx + dx, iz = bz + dz;
      float soilTop = Terrain::solidTopAt(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
      int cut = Terrain::carveAbove(ix, iz, soilTop - 0.6F, Terrain::MatSoil, 2000000);
      soilCut += cut;
      soilPlaced += Terrain::deposit(bx - 62 + (dx & 3), iz, Terrain::MatSoil, cut);
    }
    if (dz < -6 || dz > 6) continue;
    for (int dx = 0; dx < 7; dx++) {
      int ix = bx + dx, iz = bz + dz;
      float soilTop = Terrain::solidTopAt(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
      int g = Terrain::undercut(ix, iz, soilTop - 0.55F, Terrain::MatSoil, 2000000);
      soilUnder += g;
      soilPlaced += Terrain::deposit(bx - 62 + (dx & 3), iz, Terrain::MatSoil, g);
    }
  }
  float floorY = Terrain::heightAt(Terrain::cellCentre(bx) - 3.9F, Terrain::cellCentre(bz) - 0.3F);
  testFloorY = floorY;
  float ex = Terrain::cellCentre(bx) - 3.9F;
  float ez = Terrain::cellCentre(bz) - 0.3F;
  (void)ex;
  (void)ez;
  testBuildUndercutCam();
  testCamOverride = true;
  printf("UNDERCUT bank at cell (%d,%d): trench snow moved %lldg, soil cut %lldg + undercut "
         "%lldg, soil placed %lldg (%s)\n",
         bx, bz, snowMoved, soilCut, soilUnder, soilPlaced,
         soilPlaced == soilCut + soilUnder ? "soil conserved" : "SOIL MISMATCH");
}

// M4 step 2 test: three dirt lintels side by side, each 30 cells (3 m)
// between solid ends, 6 cells wide, 15 kg of soil per cell (1.0 m loose,
// 0.79 m compacted), resting on the snow, which is then dug out from under
// them (to the spoil row) and the ground beside them cut away so only the
// ends carry them. Lintel soil is brought in for the test.
void RacerGame::testBuildBridges() {
  testBridgeX0 = testSiteX - 40;
  testBridgeZ0 = testSiteZ + 20;
  const int kSoilG = 15000;
  long long snowOut = 0, sideOut = 0;
  for (int b = 0; b < 3; b++) {
    int z0 = testBridgeZ0 + b * kBridgePitch;
    for (int dz = 0; dz < 6; dz++) {
      for (int dx = 0; dx <= 31; dx++) {
        int ix = testBridgeX0 + dx, iz = z0 + dz;
        Terrain::deposit(ix, iz, Terrain::MatSoil, kSoilG);
        if (b == 0) Terrain::setSoilTop(ix, iz, 1900, 2);
        if (b == 2) Terrain::setSoilTop(ix, iz, 1900, 2 | 4);
      }
    }
    for (int dz = 0; dz < 6; dz++) {
      for (int dx = 1; dx <= 30; dx++) {
        int ix = testBridgeX0 + dx, iz = z0 + dz;
        const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
        if (!c || c->n < 2) continue;
        const Terrain::Span& sn = c->s[c->n - 2];
        if (sn.mat != Terrain::MatSnow) continue;
        int g = Terrain::undercut(ix, iz, sn.bot + 0.002F, Terrain::MatSnow, 2000000);
        snowOut += g;
        Terrain::deposit(testSiteX - 70 + (dx & 3), iz, Terrain::MatSnow, g);
      }
    }
    // Cut the ground beside the lintel below its underside.
    for (int side = 0; side < 2; side++) {
      int iz = side == 0 ? z0 - 1 : z0 + 6;
      for (int dx = 1; dx <= 30; dx++) {
        int ix = testBridgeX0 + dx;
        float soilTop = Terrain::solidTopAt(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
        int g;
        while ((g = Terrain::moveSnow(ix, iz, testSiteX - 70 + (dx & 3), iz, soilTop - 0.01F,
                                      200000)) > 0) {
          snowOut += g;
        }
        int cut = Terrain::carveAbove(ix, iz, soilTop - 0.3F, Terrain::MatSoil, 2000000);
        sideOut += cut;
        Terrain::deposit(testSiteX - 74 + (dx & 3), iz, Terrain::MatSoil, cut);
      }
    }
  }
  // Store every chunk the slump box can reach now (test setup), so the
  // slump never has to fill one on the spot mid-run.
  for (int iz = testBridgeZ0 - 4; iz <= testBridgeZ0 + 2 * kBridgePitch + 10; iz++) {
    for (int ix = testBridgeX0 - 3; ix <= testBridgeX0 + 34; ix++) Terrain::editColumn(ix, iz);
  }
  float bx = Terrain::cellCentre(testBridgeX0), bz = Terrain::cellCentre(testBridgeZ0);
  float y = Terrain::heightAt(bx - 1.0F, bz + 1.5F);
  testCamPos = Vec4(bx - 2.2F, y + 1.6F, bz - 1.4F);
  testCamLook = Vec4(bx + 2.5F, y - 0.2F, bz + 1.4F);
  testSkipNext = true;
  printf("BRIDGES built at cell (%d,%d): 3 lintels 30x6 cells, %dg soil per cell; snow dug out %lldg, "
         "side soil cut %lldg\n",
         testBridgeX0, testBridgeZ0, kSoilG, snowOut, sideOut);
}

// Dirt within +-90 cells of a cell (the stall site and its borrow strip),
// read through columnAt so cells not yet stored count as generated.
long long RacerGame::testSoilBoxMass(int cx, int cz) {
  long long m = 0;
  Terrain::Column c;
  for (int iz = cz - 90; iz <= cz + 90; iz++) {
    for (int ix = cx - 90; ix <= cx + 90; ix++) {
      Terrain::columnAt(ix, iz, &c);
      for (int k = 0; k < c.n; k++) {
        if (c.s[k].mat == Terrain::MatSoil) m += c.s[k].massG;
      }
    }
  }
  return m;
}

long long RacerGame::testBridgeBoxMass() {
  long long m = 0;
  // One cell wider than the slump box: relax can push edge cells outward.
  for (int iz = testBridgeZ0 - 4; iz <= testBridgeZ0 + 2 * kBridgePitch + 10; iz++) {
    for (int ix = testBridgeX0 - 3; ix <= testBridgeX0 + 34; ix++) {
      // Through columnAt: a chunk first stored mid-test counts the same
      // generated ground it held before.
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      for (int k = 0; k < c.n; k++) {
        if (c.s[k].mat != Terrain::MatRock) m += c.s[k].massG;
      }
    }
  }
  return m;
}

// M5 stall test: a 1.0 m bank of dirt (loose, 1500 kg/m^3, settled so it
// stands) across the bucket's path, a metre ahead of the lip. The dirt is
// dug from a borrow strip beside the site: each borrow cell's snow is lifted
// off, up to 0.5 m of dirt taken from under it, and the snow put back (mass
// moves, the books stay balanced). The camera goes back to the loader.
void RacerGame::testBuildBank() {
  const WheelLoader& L = loader;
  float fx = sinf(L.yawR + L.artic), fz = cosf(L.yawR + L.artic);
  float rx = fz, rz = -fx;
  int n = 0;
  long long moved = 0;
  int bx = Terrain::cellOf(L.lip.x + rx * 6.0F), bz = Terrain::cellOf(L.lip.z + rz * 6.0F);
  testSoilX = Terrain::cellOf(L.lip.x);
  testSoilZ = Terrain::cellOf(L.lip.z);
  testSoil0 = testSoilBoxMass(testSoilX, testSoilZ) + loader.loadSoilG;
  int borrow = 0;
  const int perCell = static_cast<int>(0.5F * Terrain::kCellAreaM2 * 1500.0F * 1000.0F);
  int cellLeft = 0;
  for (float a = 1.0F; a <= 2.4F; a += Terrain::kCell * 0.7F) {
    for (float b = -1.6F; b <= 1.6F; b += Terrain::kCell * 0.7F) {
      float x = L.lip.x + fx * a + rx * b, z = L.lip.z + fz * a + rz * b;
      int ix = Terrain::cellOf(x), iz = Terrain::cellOf(z);
      float top = Terrain::heightAt(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
      float want = L.lip.y + 1.0F * Terrain::kUnitsPerMetre;
      if (top >= want - 0.01F) continue;
      float tM = (want - top) / Terrain::kUnitsPerMetre;
      int g = static_cast<int>(tM * Terrain::kCellAreaM2 * 1500.0F * 1000.0F);
      int got = 0;
      while (got < g && borrow < 6000) {
        int cx = bx + (borrow % 40) - 20, cz = bz + borrow / 40;
        if (cellLeft <= 0) cellLeft = perCell;
        float sv = 0.0F;
        int snow = Terrain::carveAbove(cx, cz, -1e9F, Terrain::MatSnow, 1 << 30, &sv);
        int t = Terrain::carveAbove(cx, cz, -1e9F, Terrain::MatSoil,
                                    (g - got) < cellLeft ? (g - got) : cellLeft);
        if (snow > 0) {
          unsigned short d = static_cast<unsigned short>(snow / (sv * 1000.0F) + 0.5F);
          Terrain::deposit(cx, cz, Terrain::MatSnow, snow, d);
          Terrain::settleTop(cx, cz);
        }
        got += t;
        cellLeft -= t;
        if (got < g || cellLeft <= 0) {
          borrow++;
          cellLeft = 0;
        }
      }
      if (got > 0 && Terrain::deposit(ix, iz, Terrain::MatSoil, got) == got) {
        Terrain::settleTop(ix, iz);  // a bank that stands, not a fresh tip
        n++;
        moved += got;
      }
    }
  }
  testHydT0 = loader.hyd.state().oilC;
  testCamOverride = false;
  testCamInit = false;
  testSkipNext = true;
  printf("BANK %d cells of dirt (1500 kg/m^3), 1.0 m above the lip, 1.0-2.4 units ahead; "
         "%lldg moved from %d borrow cells\n", n, moved, borrow + 1);
}

void RacerGame::testDumpScript(LoaderInput* in) {
  const WheelLoader& L = loader;
  float level = -L.tilt * 3.0F;
  // Front-frame heading and the lip's along-track distance to the target.
  float fx = sinf(L.yawR + L.artic);
  float fz = cosf(L.yawR + L.artic);
  float toTx = kDumpTx - L.lip.x;
  float toTz = kDumpTz - L.lip.z;
  float along = toTx * fx + toTz * fz;
  float flatDist = sqrtf(toTx * toTx + toTz * toTz);
  // Tipping the bucket from carry to full dump swings the lip back toward
  // the machine (~0.6 units at carry height), and the snow leaves the lip
  // during that swing. Drive the carried lip to a point that far past the
  // target so the pour lands on it.
  const float kPourLead = 0.55F;
  float aimX = kDumpTx + fx * kPourLead;
  float aimZ = kDumpTz + fz * kPourLead;
  float aimAlong = (aimX - L.lip.x) * fx + (aimZ - L.lip.z) * fz;
  float aimDist = sqrtf((aimX - L.lip.x) * (aimX - L.lip.x) + (aimZ - L.lip.z) * (aimZ - L.lip.z));
  auto steerTo = [&](float tx, float tz) {
    float want = atan2f(tx - L.joint.x, tz - L.joint.z);
    float err = wrapPi(want - (L.yawR + L.artic));
    float st = -2.5F * err;
    return st > 1.0F ? 1.0F : (st < -1.0F ? -1.0F : st);
  };
  auto holdLip = [&](float aboveOriginal) {
    float want = Terrain::generator(L.lip.x, L.lip.z) + aboveOriginal;
    float u = (want - L.lip.y) * 6.0F;
    return u > 1.0F ? 1.0F : (u < -1.0F ? -1.0F : u);
  };
  switch (testPhase) {
    case 0:
      if (testPhaseClock > 1.0F) testPhaseTo(1, "LOWER BUCKET");
      break;
    case 1:
      in->lift = -1.0F;
      in->tilt = level;
#ifdef RACER_TEST_PACKED
      // Variant: the snow ahead of the bucket is packed (400 kg/m^3), as on
      // a run the machine has driven over, so the bite is compacted.
      if (!testPackedDone) {
        testPackedDone = true;
        int cx = Terrain::cellOf(L.lip.x), cz = Terrain::cellOf(L.lip.z);
        int n = 0;
        for (int iz = cz - 45; iz <= cz + 45; iz++) {
          for (int ix = cx - 45; ix <= cx + 45; ix++) n += Terrain::pack(ix, iz, 400) > 0;
        }
        printf("PACKED %d snow cells to 400 kg/m^3 around the lip\n", n);
        testSkipNext = true;  // test setup, not a game frame
      }
#endif
      if (testPhaseClock > 1.8F) testPhaseTo(2, "SCOOP SNOW");
      break;
    case 2:
      in->drive = 0.55F;
      in->lift = -0.3F;
      in->tilt = level;
      if (L.fill() >= 1.20F || testPhaseClock > 6.0F) testPhaseTo(3, "RACK BACK");
      break;
    case 3:
      in->tilt = 1.0F;
      if (testPhaseClock > 0.9F) testPhaseTo(4, "CARRY HEIGHT");
      break;
    case 4:
      in->lift = L.lift < 0.15F ? 1.0F : 0.0F;
      in->tilt = L.tilt < 0.6F ? 1.0F : 0.0F;
      if (L.lift >= 0.15F) {
        testScoopReport("loaded");
        printf("BUCKET load %dg in %.3fm3: mean density %.0f kg/m^3, fill %.0f%%\n", L.loadG,
               L.loadM3, L.loadM3 > 0.0F ? L.loadG / (L.loadM3 * 1000.0F) : 0.0F,
               L.fill() * 100.0F);
        testPhaseTo(5, "REVERSE");
      }
      break;
    case 5:
      in->drive = -0.5F;
      if (testPhaseClock > 2.2F) testPhaseTo(6, "TO TARGET");
      break;
    case 6:
      {
        // Ease off on the way in: the machine now has mass and coasts, so
        // aim for a speed that falls with the distance left, with a little
        // feedback on the actual speed (units/s).
        // A speed it can stop from in the distance left at ~0.8 units/s^2.
        float left = aimAlong - 0.15F;
        float wantV = left > 0.0F ? sqrtf(1.6F * left) : 0.0F;
        if (wantV > 1.4F) wantV = 1.4F;
        if (wantV < 0.2F) wantV = 0.2F;
        float full = L.vMaxPerSwash * 0.55F;  // speed at full pedal
        float d = (wantV + 2.0F * (wantV - L.speed)) / full;
        in->drive = d < 0.0F ? 0.0F : (d > 0.42F ? 0.42F : d);
      }
      in->steer = steerTo(kDumpTx, kDumpTz);
      in->lift = L.lift < 0.15F ? 0.5F : 0.0F;
      if (aimDist < 0.35F || aimAlong < 0.0F || testPhaseClock > 12.0F) {
        printf("LOADER at target: lip (%.2f,%.2f) %.2fu from the pour aim point, %.2fu from target, "
               "after %.2fs\n",
               L.lip.x, L.lip.z, aimDist, flatDist, testPhaseClock);
        testPhaseTo(7, "STOP");
      }
      break;
    case 7:
      // Hold the wheel where it is: a released stick would swing the front
      // frame (and the bucket) back to straight while stopped.
      in->steer = -L.artic / WheelLoader::kArticMax;
      if (testPhaseClock > 0.6F) testPhaseTo(8, "DUMP");
      break;
    case 8:
      in->steer = -L.artic / WheelLoader::kArticMax;
      in->tilt = -1.0F;
      if (testPhaseClock > 2.6F) testPhaseTo(9, "SETTLE PILE");
      break;
    case 9:
      in->tilt = 0.0F;
      in->steer = -L.artic / WheelLoader::kArticMax;
      if (testPhaseClock > 3.5F) {
        testScoopReport("dumped");
        testPileReport("dumped", kDumpTx, kDumpTz);
        {
          // Snow added at the dump site, by mass and by volume.
          long long g = 0;
          float v = 0.0F;
          int cx = Terrain::cellOf(kDumpTx), cz = Terrain::cellOf(kDumpTz);
          for (int iz = cz - 14; iz <= cz + 14; iz++) {
            for (int ix = cx - 14; ix <= cx + 14; ix++) {
              const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
              if (!c || c->n == 0) continue;
              const Terrain::Span& t = c->s[c->n - 1];
              if (t.mat != Terrain::MatSnow || !(t.flags & 1)) continue;
              g += t.massG;
              v += static_cast<float>(t.massG) / (static_cast<float>(t.dens) * 1000.0F);
            }
          }
          printf("DUMP SITE disturbed snow tops %lldg in %.3fm3: mean density %.0f kg/m^3\n", g, v,
                 v > 0.0F ? static_cast<float>(g) / (v * 1000.0F) : 0.0F);
        }
        testPeakBefore = Terrain::pileStats(kDumpTx, kDumpTz, 12).peak;
        testPhaseTo(10, "LEVEL BUCKET");
      }
      break;
    case 10:
      in->steer = -L.artic / WheelLoader::kArticMax;
      in->tilt = level;
      in->drive = -0.4F;
      in->lift = L.lift < 0.35F ? 1.0F : 0.0F;  // clear the pile
      if (testPhaseClock > 1.2F) testPhaseTo(11, "PAST PILE");
      break;
    case 11:
      in->tilt = level;
      in->drive = 0.40F;
      // Line the front frame up on the pile so the drag back crosses its
      // middle (the frame straightened while the bucket was levelled).
      if (along > -1.2F) in->steer = steerTo(kDumpTx, kDumpTz);
      else in->steer = -L.artic / WheelLoader::kArticMax;
      in->lift = L.lift < 0.35F ? 1.0F : 0.0F;
      if (along < -2.1F || testPhaseClock > 8.0F) testPhaseTo(12, "SET EDGE");
      break;
    case 12:
      in->steer = -L.artic / WheelLoader::kArticMax;
      in->lift = holdLip(0.04F);
      in->tilt = (-0.12F - L.tilt) * 3.0F;
      if (testPhaseClock > 1.6F) testPhaseTo(13, "BACK DRAG");
      break;
    case 13:
      in->steer = -L.artic / WheelLoader::kArticMax;
      in->drive = -0.35F;
      in->lift = holdLip(0.04F);
      in->tilt = (-0.12F - L.tilt) * 3.0F;
      if (along > 2.6F || testPhaseClock > 7.0F) testPhaseTo(14, "LIFT CLEAR");
      break;
    case 14:
      in->lift = 0.6F;
      if (testPhaseClock > 1.0F) testPhaseTo(15, "SETTLE");
      break;
    case 15:
      if (testPhaseClock > 3.0F) {
        testScoopReport("dragged");
        testPileReport("dragged", kDumpTx, kDumpTz);
        float after = Terrain::pileStats(kDumpTx, kDumpTz, 12).peak;
        printf("DRAG peak within 1.5u of target %.3fu -> %.3fu (%.0f%% lower), "
               "graded %lldg\n",
               testPeakBefore, after,
               testPeakBefore > 0.0F ? 100.0F * (1.0F - after / testPeakBefore) : 0.0F,
               L.gradedTotalG);
        testPeakBefore = Terrain::pileStats(kDumpTx, kDumpTz, 28).peak;
        testPhaseTo(16, "EVICT ALL");
      }
      break;
    case 16: {
      // Chunk persistence: push every stored chunk out to the arena, check
      // the books still balance and the ground reads as generated, then let
      // service() bring them back and compare the pile.
      int n = Terrain::evictAll();
      float h = Terrain::heightAt(kDumpTx, kDumpTz);
      printf("EVICT %d chunks -> arena %d bytes, %d records; height at target "
             "%.3f (generator %.3f)\n",
             n, Terrain::arenaBytes(), Terrain::evictedChunks(), h,
             Terrain::generator(kDumpTx, kDumpTz));
      testScoopReport("evicted");
      testPhaseTo(17, "RESTORE");
      break;
    }
    case 17:
      if (Terrain::evictedChunks() == 0 || testPhaseClock > 6.0F) {
        float after = Terrain::pileStats(kDumpTx, kDumpTz, 28).peak;
        printf("RESTORE %d left after %.2fs, %d restores; pile peak %.3fu "
               "before evict, %.3fu after restore\n",
               Terrain::evictedChunks(), testPhaseClock, Terrain::restores(),
               testPeakBefore, after);
        testScoopReport("restored");
        testPhaseTo(21, "UNDERCUT");
      }
      break;
    case 21:
      // Bank undercut (plan M3): cut a trench to make a bank, then take the
      // soil out from under the bank's snow, leaving a snow roof. The ground
      // must draw the cave mouth, the roof's underside and the cave floor.
      testBuildUndercut();
      testSkipNext = true;  // a test-only bulk edit, not gameplay
      testPhaseTo(22, "ROOF VIEW");
      break;
    case 22:
      if (testPhaseClock > 1.4F) {
        // Second view: up on the trench side, looking across at the bank
        // face and under the roof.
        float bxw = Terrain::cellCentre(testSiteX);
        float bzw = Terrain::cellCentre(testSiteZ);
        testCamPos = Vec4(bxw - 2.4F, testFloorY + 2.4F, bzw - 2.8F);
        testCamLook = Vec4(bxw + 0.3F, testFloorY + 0.7F, bzw);
        if (ground.lastDetailDropped() > testSideDropped) testSideDropped = ground.lastDetailDropped();
#ifdef RACER_TEST_TOPVIEW
        if (testPhaseClock > 2.1F) {  // debug: straight down over the side camera
          testCamPos = Vec4(bxw - 2.4F, testFloorY + 9.0F, bzw - 2.79F);
          testCamLook = Vec4(bxw - 2.39F, testFloorY, bzw - 2.8F);
        }
#endif
      }
      if (testPhaseClock > 2.8F) {
        {
          int ccx = static_cast<int>(floorf(testCamPos.x / (Terrain::kCell * 32.0F)));
          int ccz = static_cast<int>(floorf(testCamPos.z / (Terrain::kCell * 32.0F)));
          printf("SIDE VIEW camera (%.2f,%.2f,%.2f) ground there %.3f, chunk (%d,%d); chunks z rows "
                 "(cam at centre, x -> right):\n",
                 testCamPos.x, testCamPos.y, testCamPos.z,
                 Terrain::heightAt(testCamPos.x, testCamPos.z), ccx, ccz);
          for (int dz = 3; dz >= -3; dz--) {
            char row[16];
            for (int dx = -3; dx <= 3; dx++) {
              char g = ground.debugChunk(ccx + dx, ccz + dz);
              bool st = Terrain::chunkColumns(ccx + dx, ccz + dz) != nullptr;
              row[(dx + 3) * 2] = g;
              row[(dx + 3) * 2 + 1] = st ? '*' : ' ';
            }
            row[14] = 0;
            printf("  %s\n", row);
          }
        }
        printf("SIDE VIEW span detail: %d quads, %d tris, worst overflow %d quads dropped\n",
               ground.lastDetailQuads(), ground.lastDetailTris(), testSideDropped);
        testBuildUndercutCam();
        // Count what the renderer drew for it this frame.
        int gaps = 0;
        float roofBot = 0.0F, roofTop = 0.0F, floorTop = 0.0F;
        for (int dz = -6; dz <= 6; dz++) {
          for (int dx = 0; dx < 7; dx++) {
            const Terrain::Column* c = Terrain::storedColumnAt(testSiteX + dx, testSiteZ + dz);
            if (!c) continue;
            for (int k = 1; k < c->n; k++) {
              if (c->s[k].bot > c->s[k - 1].top + 0.01F) {
                gaps++;
                roofBot = c->s[k].bot;
                roofTop = c->s[c->n - 1].top;
                floorTop = c->s[k - 1].top;
              }
            }
          }
        }
        printf("ROOF undercut cells=%d cave floor %.3fu, roof %.3f..%.3fu (gap %.2fm, roof %.2fm "
               "snow); span detail drawn: %d quads, %d tris; trench floor %.3fu\n",
               gaps, floorTop, roofBot, roofTop, (roofBot - floorTop) / 1.22F,
               (roofTop - roofBot) / 1.22F, ground.lastDetailQuads(), ground.lastDetailTris(),
               testFloorY);
        testScoopReport("roof");
        testLinesNoDepth = true;
        printf("LINES depth test OFF (loader behind the bank shows through)\n");
        testPhaseTo(23, "LINES NO DEPTH");
      }
      break;
    case 23:
      if (testPhaseClock > 2.0F) {
        testLinesNoDepth = false;
        printf("LINES depth test ON (bank hides the loader's lower half)\n");
        testPhaseTo(24, "LINES DEPTH");
      }
      break;
    case 24:
      if (testPhaseClock > 2.5F) {
        testScoopReport("lines");
        // M4: look down on the bank top over the cave before it goes.
        float bxw = Terrain::cellCentre(testSiteX);
        float bzw = Terrain::cellCentre(testSiteZ);
        testCamPos = Vec4(bxw - 2.6F, testFloorY + 3.6F, bzw - 3.4F);
        testCamLook = Vec4(bxw + 0.5F, testFloorY + 0.9F, bzw + 0.1F);
        testPhaseTo(25, "CAVE-IN");
      }
      break;
    case 25:
      // Scripted cave-in: dig the cave deeper and wider (0.55 u under bank
      // cells dx 0..11, dz -10..10), so the middle of the snow roof is more
      // than 0.7 m from anything that carries it; Terrain::collapse drops
      // it and relax() slumps the debris to repose.
      if (testCaveStep == 0 && testPhaseClock > 1.2F) {
        testCaveStep = 1;
        testCaveSnow0 = Terrain::snowMassNowG() - Terrain::snowMassBaseG();
        long long under = 0, placed = 0;
        for (int dz = -10; dz <= 10; dz++) {
          for (int dx = 0; dx < 12; dx++) {
            int ix = testSiteX + dx, iz = testSiteZ + dz;
            const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
            if (c && c->n > 1) {
              bool gap = false;
              for (int k = 1; k < c->n; k++) gap |= c->s[k].bot > c->s[k - 1].top + 0.01F;
              if (gap) continue;  // already under the roof
            }
            float soilTop = Terrain::solidTopAt(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
            int g = Terrain::undercut(ix, iz, soilTop - 0.55F, Terrain::MatSoil, 2000000);
            under += g;
            placed += Terrain::deposit(testSiteX - 66 + (dx & 3), iz, Terrain::MatSoil, g);
          }
        }
        testSkipNext = true;
        printf("CAVE-IN dig: cave widened to dx 0..11, dz -10..10: soil undercut %lldg, placed %lldg "
               "(%s)\n", under, placed, under == placed ? "soil conserved" : "SOIL MISMATCH");
      } else if (testCaveStep == 1 && testPhaseClock > 1.8F) {
        testCaveStep = 2;
        unsigned int t0, t1;
        asm volatile("mfc0 %0, $9" : "=r"(t0));
        Terrain::CollapseStats st;
        int fell = Terrain::collapse(testSiteX - 6, testSiteZ - 16, testSiteX + 18, testSiteZ + 16, &st);
        asm volatile("mfc0 %0, $9" : "=r"(t1));
        testCaveBox[0] = st.x0;
        testCaveBox[1] = st.z0;
        testCaveBox[2] = st.x1;
        testCaveBox[3] = st.z1;
        testCaveFell = fell;
        testCaveRelaxG = 0;
        testCaveRelaxT = 0.0F;
        long long now = Terrain::snowMassNowG() - Terrain::snowMassBaseG();
        testSkipNext = true;
        printf("COLLAPSE roofed cells %d, unsupported (> %d cells from support) %d fell: %d spans, "
               "%lldg (snow %lldg), cells x %d..%d z %d..%d; check %.2fms; snow mass %lld -> %lldg "
               "(err %lldg), lost %dg\n",
               st.roofCells, Terrain::kMaxOverhangCells, fell, st.spans, st.fellG, st.fellSnowG,
               st.x0 - testSiteX, st.x1 - testSiteX, st.z0 - testSiteZ, st.z1 - testSiteZ,
               static_cast<float>(t1 - t0) / 294912.0F, testCaveSnow0, now, now - testCaveSnow0,
               Terrain::lostG());
      } else if (testCaveStep == 2 && Terrain::fallingCount() > 0) {
        testCaveFallT += 1.0F / 60.0F;  // the roof is still coming down
      } else if (testCaveStep == 2) {
        // Slump: two relax passes a frame over the debris and its rim.
        int m = Terrain::relax(testCaveBox[0] - 6, testCaveBox[1] - 6, testCaveBox[2] + 6,
                               testCaveBox[3] + 6, 2);
        testCaveRelaxG += m;
        testCaveRelaxT += 1.0F / 60.0F;
        if ((m == 0 && testCaveRelaxT > 0.3F) || testCaveRelaxT > 8.0F) {
          testCaveStep = 3;
          // Steepest snow step between two cells that both fell.
          float worst = 0.0F, lo = 1e9F, hi = -1e9F;
          for (int iz = testCaveBox[1]; iz <= testCaveBox[3]; iz++) {
            for (int ix = testCaveBox[0]; ix <= testCaveBox[2]; ix++) {
              const Terrain::Column* a = Terrain::storedColumnAt(ix, iz);
              if (!a || a->n == 0) continue;
              float ta = a->s[a->n - 1].top;
              if (ta < lo) lo = ta;
              if (ta > hi) hi = ta;
              const Terrain::Column* b = Terrain::storedColumnAt(ix + 1, iz);
              const Terrain::Column* d = Terrain::storedColumnAt(ix, iz + 1);
              if (b && b->n && ix + 1 <= testCaveBox[2]) {
                float t = fabsf(b->s[b->n - 1].top - ta) / Terrain::kCell;
                if (t > worst) worst = t;
              }
              if (d && d->n && iz + 1 <= testCaveBox[3]) {
                float t = fabsf(d->s[d->n - 1].top - ta) / Terrain::kCell;
                if (t > worst) worst = t;
              }
            }
          }
          long long now = Terrain::snowMassNowG() - Terrain::snowMassBaseG();
          printf("FELL in %.2fs (falling animation)\n", testCaveFallT);
          printf("SETTLED after %.2fs, relax moved %lldg; debris tops %.3f..%.3fu, steepest step %.2f "
                 "(repose %.2f); snow held (ground - base) %lld -> %lldg (err %lldg), lost %dg\n",
                 testCaveRelaxT, testCaveRelaxG, lo, hi, worst,
                 Terrain::kMaterials[Terrain::MatSnow].reposeTan, testCaveSnow0, now,
                 now - testCaveSnow0, Terrain::lostG());
          testScoopReport("cave-in");
        }
      } else if (testCaveStep == 3 && testCaveRelaxT > 0.0F) {
        testCaveRelaxT = -1.0F;
        testCaveHold = 0.0F;
      } else if (testCaveStep == 3) {
        testCaveHold += 1.0F / 60.0F;
        if (testCaveHold > 2.0F) {
          // LOD: up high, looking out past the ring toward the horizon.
          testCamPos = Vec4(testCamPos.x, testFloorY + 9.0F, testCamPos.z);
          testCamLook = Vec4(testCamPos.x + 40.0F, testFloorY + 2.0F, testCamPos.z + 25.0F);
          testPhaseTo(26, "LOD VIEW");
        }
      }
      break;
    case 26:
      if (testPhaseClock > 2.5F) {
        printf("LOD fine %d chunks, ring %d coarse quads (3.9u) to %.1fu, outer %d quads (7.8u) to "
               "%.1fu, near-cut quads %d\n",
               ground.lastFinePatches(), ground.lastRingQuads(), 14.0F * Terrain::kCell * 32.0F, ground.lastOuterQuads(),
               28.0F * Terrain::kCell * 32.0F, ground.lastNearQuads());
        testScoopReport("lod");
        testBuildBridges();
        testPhaseTo(27, "DIRT BRIDGES");
      }
      break;
    case 27:
      // Three 3 m dirt lintels: compacted dry, loose dry, compacted wet.
      if (testBridgeStep == 0 && testPhaseClock > 1.5F) {
        testBridgeStep = 1;
        testBridgeMass0 = testBridgeBoxMass();
        Terrain::CollapseStats st;
        Terrain::collapse(testBridgeX0 - 2, testBridgeZ0 - 3, testBridgeX0 + 33,
                          testBridgeZ0 + 2 * kBridgePitch + 9, &st);
        int fell[3] = {0, 0, 0};
        for (int b = 0; b < 3; b++) {
          for (int dz = 0; dz < 6; dz++) {
            for (int dx = 1; dx <= 30; dx++) {
              int ix = testBridgeX0 + dx, iz = testBridgeZ0 + b * kBridgePitch + dz;
              if (ix >= st.x0 && ix <= st.x1 && iz >= st.z0 && iz <= st.z1) {
                // falling right now?
                const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
                (void)c;
              }
            }
          }
        }
        (void)fell;
        testSkipNext = true;
        printf("BRIDGES collapse check: %d roofed cells, %d fell (%d spans, %lldg)\n", st.roofCells,
               st.cells, st.spans, st.fellG);
        testBridgeFallT = 0.0F;
      } else if (testBridgeStep == 1) {
        testBridgeFallT += 1.0F / 60.0F;
        if (Terrain::fallingCount() == 0 && testBridgeFallT > 0.2F) {
          testBridgeStep = 2;
          const char* names[3] = {"compacted dry (200 kPa)", "loose dry (10 kPa)",
                                  "compacted wet (50 kPa)"};
          for (int b = 0; b < 3; b++) {
            int gaps = 0;
            for (int dz = 0; dz < 6; dz++) {
              for (int dx = 1; dx <= 30; dx++) {
                const Terrain::Column* c = Terrain::storedColumnAt(
                    testBridgeX0 + dx, testBridgeZ0 + b * kBridgePitch + dz);
                if (!c) continue;
                for (int k = 1; k < c->n; k++) gaps += c->s[k].bot > c->s[k - 1].top + 0.01F;
              }
            }
            printf("BRIDGE %d %s: %d of 180 cells still spanning -> %s\n", b, names[b], gaps,
                   gaps == 180 ? "HOLDS" : (gaps == 0 ? "FAILED" : "PARTLY FAILED"));
          }
          long long m1 = testBridgeBoxMass();
          printf("BRIDGES fell in %.2fs; box mass %lld -> %lldg (err %lldg), lost %dg\n",
                 testBridgeFallT, testBridgeMass0, m1, m1 - testBridgeMass0, Terrain::lostG());
          testScoopReport("bridges");
        }
      } else if (testBridgeStep == 2) {
        // Fallen dirt slumps to its own repose: one relax pass a frame over
        // the cells that still moved last frame (plus a 2-cell rim), as the
        // loader's settling does.
        int x0 = testBridgeX0 - 2, z0 = testBridgeZ0 - 3, x1 = testBridgeX0 + 33,
            z1 = testBridgeZ0 + 2 * kBridgePitch + 9;
        int rx0 = x0, rz0 = z0, rx1 = x1, rz1 = z1;
        if (testBridgeBoxValid) {
          rx0 = testBridgeBox[0] - 2 > x0 ? testBridgeBox[0] - 2 : x0;
          rz0 = testBridgeBox[1] - 2 > z0 ? testBridgeBox[1] - 2 : z0;
          rx1 = testBridgeBox[2] + 2 < x1 ? testBridgeBox[2] + 2 : x1;
          rz1 = testBridgeBox[3] + 2 < z1 ? testBridgeBox[3] + 2 : z1;
        }
        // Every other frame, and no span-detail rebuild on those frames:
        // the slump and the re-mesh it causes alternate, so neither frame
        // goes over budget.
        testBridgeRelaxT += 1.0F / 60.0F;
        testBridgeOdd = !testBridgeOdd;
        int m = -1;
        if (testBridgeOdd) {
          m = Terrain::relax(rx0, rz0, rx1, rz1, 1, testBridgeBox);
          testBridgeBoxValid = m > 0;
          testBridgeRelaxG += m;
          ground.holdDetail();
        }
        if ((m == 0 && testBridgeRelaxT > 0.3F) || testBridgeRelaxT > 12.0F) {
          testBridgeStep = 3;
          // Steepest step between two neighbouring loose, disturbed soil tops.
          float worst = 0.0F;
          int loose = 0;
          auto looseSoil = [](const Terrain::Column* c) {
            return c && c->n && c->s[c->n - 1].mat == Terrain::MatSoil &&
                   (c->s[c->n - 1].flags & 3) == 1;
          };
          for (int iz = z0; iz <= z1; iz++) {
            for (int ix = x0; ix <= x1; ix++) {
              const Terrain::Column* a = Terrain::storedColumnAt(ix, iz);
              if (!looseSoil(a)) continue;
              loose++;
              float ta = a->s[a->n - 1].top;
              const Terrain::Column* nb[2] = {ix + 1 <= x1 ? Terrain::storedColumnAt(ix + 1, iz) : nullptr,
                                              iz + 1 <= z1 ? Terrain::storedColumnAt(ix, iz + 1) : nullptr};
              for (int k = 0; k < 2; k++) {
                if (!looseSoil(nb[k])) continue;
                float t = fabsf(nb[k]->s[nb[k]->n - 1].top - ta) / Terrain::kCell;
                if (t > worst) worst = t;
              }
            }
          }
          long long m1 = testBridgeBoxMass();
          printf("DIRT SLUMP settled after %.2fs, relax moved %lldg; %d loose soil tops, steepest "
                 "loose-loose step %.2f (soil repose %.2f); box mass %lld -> %lldg (err %lldg), lost %dg\n",
                 testBridgeRelaxT, testBridgeRelaxG, loose, worst,
                 Terrain::kMaterials[Terrain::MatSoil].reposeTan, testBridgeMass0, m1,
                 m1 - testBridgeMass0, Terrain::lostG());
          testScoopReport("slump");
          testBridgeFallT = 0.0F;
        }
      } else if (testBridgeStep == 3) {
        testBridgeFallT += 1.0F / 60.0F;
        if (testBridgeFallT > 2.5F) {
          testBuildBank();
          testPhaseTo(28, "STALL");
        }
      }
      break;
    case 28: {
      // M5: bucket down, full pedal into a 1.0 m dirt bank. Cutting
      // resistance beats the motors' torque: the machine stalls, the drive
      // loop sits on its 420 bar relief and the oil heats.
      const HydraulicsState& h = loader.hyd.state();
      in->lift = testPhaseClock < 1.5F ? -1.0F : -0.2F;
      in->tilt = level;
      in->drive = testPhaseClock < 1.5F ? 0.0F : 1.0F;
      if (testPhaseClock > 1.5F && testPhaseClock - testHydLast >= 0.5F) {
        testHydLast = testPhaseClock;
        printf("STALL t=%.1fs drive %.0f bar, relief %.1f L/min, v %.2f m/s, traction %.1f kN vs dig "
               "%.1f + roll %.1f kN, oil %.2f C, heat %.1f kW (relief %.1f kW)\n",
               testPhaseClock - 1.5F, h.driveP * 1e-5F, h.driveQReliefM3s * 60000.0F, h.speedMs,
               h.tractionN * 1e-3F, loader.digResistN * 1e-3F, loader.rollResistN * 1e-3F, h.oilC,
               h.heatW * 1e-3F, h.reliefHeatW * 1e-3F);
      }
      if (testPhaseClock > 7.5F) {
        printf("STALL result: %s; drive pressure %.0f bar (relief 420), oil %.2f -> %.2f C (+%.2f K in "
               "6 s); bucket bit %dg of dirt (%.3f m3), %dg in all\n",
               fabsf(h.speedMs) < 0.02F ? "STALLED" : "still moving", h.driveP * 1e-5F, testHydT0,
               h.oilC, h.oilC - testHydT0, loader.loadSoilG, loader.loadSoilM3, loader.loadG);
        {
          long long m1 = testSoilBoxMass(testSoilX, testSoilZ) + loader.loadSoilG;
          printf("DIRT books (ground + bucket) %lld -> %lldg (err %lldg)\n", testSoil0, m1, m1 - testSoil0);
        }
        testScoopReport("stall");
        testHydLast = 0.0F;
        testPhaseTo(29, "LIFT TO STOP");
      }
      break;
    }
    case 29: {
      // Arms raised against the top stop: the work pump goes over its relief.
      const HydraulicsState& h = loader.hyd.state();
      in->lift = 1.0F;
      if (testPhaseClock - testHydLast >= 0.5F) {
        testHydLast = testPhaseClock;
        printf("LIFT t=%.1fs arm %.3f rad, work %.0f bar, lift flow %.1f L/min, relief %.1f L/min, oil "
               "%.2f C\n",
               testPhaseClock, loader.lift, h.workP * 1e-5F, h.liftQ * 60000.0F,
               h.workQReliefM3s * 60000.0F, h.oilC);
      }
      if (testPhaseClock > 5.0F) {
        testScoopReport("lift-stop");
        testHydStep = 0;
        testPhaseTo(30, "COLD OIL");
      }
      break;
    }
    case 30: {
      // Cold vs warm oil: the same full-stick raise, from the bucket resting
      // on the ground through 0.5 rad, timed at -20 C and at 50 C.
      const HydraulicsState& h = loader.hyd.state();
      const float temps[2] = {-20.0F, 50.0F};
      int run = testHydStep / 2;
      loader.hyd.setOilC(temps[run]);
      if (testHydStep == 0 && testPhaseClock < 2.0F) {
        // Back off the bank first so the bucket comes down on flat ground.
        in->drive = -0.5F;
        in->lift = 0.0F;
        break;
      }
      if (testHydStep % 2 == 0) {
        // Lower until the arms stop moving (bucket on the ground).
        in->lift = -1.0F;
        testHydClock += 1.0F / 60.0F;
        if (fabsf(loader.lift - testHydPrevLift) < 1e-4F) testHydStill++; else testHydStill = 0;
        testHydPrevLift = loader.lift;
        if ((testHydStill > 20 && testHydClock > 0.5F) || testHydClock > 20.0F) {
          testHydStep++;
          testHydClock = 0.0F;
          testHydPeakP = 0.0F;
          testHydLift0 = loader.lift;
        }
      } else {
        in->lift = 1.0F;
        testHydClock += 1.0F / 60.0F;
        if (h.workP > testHydPeakP) testHydPeakP = h.workP;
        if (loader.lift >= testHydLift0 + 0.5F || testHydClock > 20.0F) {
          testHydRaise[run] = testHydClock;
          printf("RAISE at %.0f C (%.0f cSt): 0.5 rad from %.3f in %.2fs; pump filling %.0f%%, work "
                 "pressure up to %.0f bar (lift load %.0f bar), lift flow %.1f L/min, relief %.1f "
                 "L/min\n",
                 temps[run], h.viscCst, testHydLift0, testHydClock, h.pumpFill * 100.0F,
                 testHydPeakP * 1e-5F, loader.liftLoadPa * 1e-5F, h.liftQ * 60000.0F,
                 h.workQReliefM3s * 60000.0F);
          testHydStep++;
          testHydClock = 0.0F;
          testHydStill = 0;
          if (testHydStep >= 4) {
            printf("COLD OIL result: raise %.2fs at -20 C vs %.2fs at 50 C (%.1fx slower)\n",
                   testHydRaise[0], testHydRaise[1],
                   testHydRaise[1] > 0.0F ? testHydRaise[0] / testHydRaise[1] : 0.0F);
            testScoopReport("cold-oil");
            testPhaseTo(20, "DONE");
          }
        }
      }
      break;
    }
    default:
      break;
  }
}

// M6 RACER_TEST_LOADER: the rigid-body loader on its own job. Sit still
// (jitter), fill from a snow pile, carry ~8 m over fresh snow (pitch, roll,
// sinkage, ruts logged), dump a new pile, measure the ruts, sit still again.
void RacerGame::testStillSample(bool start) {
  const WheelLoader& L = loader;
  if (start) {
    testStillN = 0;
    testStillMin[0] = testStillMax[0] = L.pitch;
    testStillMin[1] = testStillMax[1] = L.roll;
    testStillMin[2] = testStillMax[2] = L.bodyY;
    testStillRate = 0.0F;
    testStillSpeed = 0.0F;
    testStillFlips = 0;
    testStillRelaxFrames = 0;
    testStillPackMilli = 0;
    testStillSign[0] = testStillSign[1] = 0;
    testStillLift0 = L.lift;
    testStillTilt0 = L.tilt;
    testStillAxle0 = L.axleRoll;
    testStillAxleD = 0.0F;
    testStillLiftD = 0.0F;
    return;
  }
  const float v[3] = {L.pitch, L.roll, L.bodyY};
  for (int k = 0; k < 3; k++) {
    if (v[k] < testStillMin[k]) testStillMin[k] = v[k];
    if (v[k] > testStillMax[k]) testStillMax[k] = v[k];
  }
  float r = fabsf(L.pitchRate);
  if (fabsf(L.rollRate) > r) r = fabsf(L.rollRate);
  if (fabsf(L.bodyVy) > r) r = fabsf(L.bodyVy);
  if (r > testStillRate) testStillRate = r;
  if (L.relaxFrames > 0) testStillRelaxFrames++;
  testStillPackMilli += L.packSinkMilli;
  if (fabsf(L.speed) > testStillSpeed) testStillSpeed = fabsf(L.speed);
  // Jitter is the body rocking back and forth: count reversals of the
  // pitch or roll rate that are bigger than numerical noise.
  const float rates[2] = {L.pitchRate, L.rollRate};
  for (int k = 0; k < 2; k++) {
    if (fabsf(rates[k]) > 2e-4F) {
      int sg = rates[k] > 0.0F ? 1 : -1;
      if (testStillSign[k] != 0 && sg != testStillSign[k]) testStillFlips++;
      testStillSign[k] = sg;
    }
  }
  if (fabsf(L.lift - testStillLift0) > testStillLiftD) testStillLiftD = fabsf(L.lift - testStillLift0);
  if (fabsf(L.tilt - testStillTilt0) > testStillLiftD) testStillLiftD = fabsf(L.tilt - testStillTilt0);
  if (fabsf(L.axleRoll - testStillAxle0) > testStillAxleD) testStillAxleD = fabsf(L.axleRoll - testStillAxle0);
  testStillN++;
}

void RacerGame::testStillReport(const char* tag) {
  printf("STILL %s over %d frames: pitch %.3f..%.3f deg (span %.4f), roll %.3f..%.3f deg (span %.4f), "
         "height span %.5f m, max rate %.5f (rad/s or m/s), speed max %.4f u/s, arms moved %.5f rad, rear axle moved %.5f rad, rate reversals %d, slump-active frames %d, tire packing %d milli-units -> %s\n",
         tag, testStillN, testStillMin[0] * 57.2958F, testStillMax[0] * 57.2958F,
         (testStillMax[0] - testStillMin[0]) * 57.2958F, testStillMin[1] * 57.2958F,
         testStillMax[1] * 57.2958F, (testStillMax[1] - testStillMin[1]) * 57.2958F,
         (testStillMax[2] - testStillMin[2]) / Terrain::kUnitsPerMetre, testStillRate, testStillSpeed,
         testStillLiftD, testStillAxleD, testStillFlips, testStillRelaxFrames, testStillPackMilli,
         testStillFlips == 0 && testStillRate < 0.001F
             ? ((testStillMax[0] - testStillMin[0]) * 57.2958F < 0.01F ? "NO JITTER, still"
                                                                       : "NO JITTER, settling into the snow")
             : "JITTER");
}

// A cone of loose snow (0.7 m high, 1.6 m radius, under snow's repose)
// centred 3.4 units ahead of the lip, from a borrow strip to the side.
void RacerGame::testBuildPile() {
  const WheelLoader& L = loader;
  float fx = sinf(L.yawR + L.artic), fz = cosf(L.yawR + L.artic);
  float rx = fz, rz = -fx;
  testPileX = L.lip.x + fx * 3.4F;
  testPileZ = L.lip.z + fz * 3.4F;
  const float rU = 1.6F * Terrain::kUnitsPerMetre, hU = 0.7F * Terrain::kUnitsPerMetre;
  int bx = Terrain::cellOf(L.lip.x - rx * 7.0F), bz = Terrain::cellOf(L.lip.z - rz * 7.0F);
  int borrow = 0, cells = 0;
  long long moved = 0;
  int c0x = Terrain::cellOf(testPileX), c0z = Terrain::cellOf(testPileZ);
  int rc = static_cast<int>(rU / Terrain::kCell) + 1;
  for (int iz = c0z - rc; iz <= c0z + rc; iz++) {
    for (int ix = c0x - rc; ix <= c0x + rc; ix++) {
      float dx = Terrain::cellCentre(ix) - testPileX, dz = Terrain::cellCentre(iz) - testPileZ;
      float d = sqrtf(dx * dx + dz * dz);
      if (d >= rU) continue;
      float tM = hU * (1.0F - d / rU) / Terrain::kUnitsPerMetre;
      int g = static_cast<int>(tM * Terrain::kCellAreaM2 * 150.0F * 1000.0F);
      int got = 0;
      while (got < g && borrow < 8000) {
        int cx = bx + (borrow % 60) - 30, cz = bz + borrow / 60;
        int t = Terrain::carveAbove(cx, cz, -1e9F, Terrain::MatSnow, g - got);
        got += t;
        if (got < g) borrow++;
      }
      if (got > 0 && Terrain::deposit(ix, iz, Terrain::MatSnow, got, 150) == got) {
        Terrain::settleTop(ix, iz);
        moved += got;
        cells++;
      }
    }
  }
  testSkipNext = true;
  printf("PILE built: %d cells, %lldg of loose snow, 0.7 m high, 1.6 m radius at (%.2f,%.2f), from %d "
         "borrow cells\n", cells, moved, testPileX, testPileZ, borrow + 1);
}

void RacerGame::testLoaderScript(LoaderInput* in) {
  const WheelLoader& L = loader;
  float level = -L.tilt * 3.0F;
  float fx = sinf(L.yawR + L.artic);
  float fz = cosf(L.yawR + L.artic);
  auto steerTo = [&](float tx, float tz) {
    float want = atan2f(tx - L.joint.x, tz - L.joint.z);
    float err = wrapPi(want - (L.yawR + L.artic));
    float st = -2.5F * err;
    return st > 1.0F ? 1.0F : (st < -1.0F ? -1.0F : st);
  };
  auto holdSteer = [&]() { return -L.artic / WheelLoader::kArticMax; };
  switch (testPhase) {
    case 0:
      // Parked on fresh snow: the tires pack the snow under them and the
      // machine settles into it; then, does it sit still?
      if (testPhaseClock < 0.02F) testSink0 = L.bodyY;
      if (testPhaseClock < 3.0F) {
        testStillSample(true);
      } else {
        testStillSample(false);
      }
      if (testPhaseClock > 5.0F) {
        printf("SINK parked on fresh snow: the body settled %.3f m as the tires packed the snow under them\n",
               (testSink0 - L.bodyY) / Terrain::kUnitsPerMetre);
        testStillReport("parked");
        testScoopReport("parked");
        testPhaseTo(1, "BUILD PILE");
      }
      break;
    case 1:
      testBuildPile();
      testPhaseTo(2, "LOWER BUCKET");
      break;
    case 2:
      in->lift = -1.0F;
      in->tilt = level;
      if (testPhaseClock > 1.8F) testPhaseTo(3, "INTO PILE");
      break;
    case 3:
      in->drive = 0.5F;
      in->lift = -0.3F;
      in->tilt = level;
      if (testPhaseClock - testHydLast >= 0.25F) {
        testHydLast = testPhaseClock;
        printf("RIDE fill t=%.2f v %.2f u/s fill %.0f%% pitch %.2f roll %.2f deg tires F %.1f/%.1f R %.1f/%.1f "
               "kN dig %.1f kN\n",
               testPhaseClock, L.speed, L.fill() * 100.0F, L.pitch * 57.2958F, L.roll * 57.2958F,
               L.wheelLoadN[2] * 1e-3F, L.wheelLoadN[3] * 1e-3F, L.wheelLoadN[0] * 1e-3F,
               L.wheelLoadN[1] * 1e-3F, L.digResistN * 1e-3F);
      }
      if (L.fill() >= 1.15F || testPhaseClock > 8.0F) {
        testHydLast = 0.0F;
        testPhaseTo(4, "RACK BACK");
      }
      break;
    case 4:
      in->tilt = 1.0F;
      if (testPhaseClock > 0.9F) testPhaseTo(5, "CARRY HEIGHT");
      break;
    case 5:
      in->lift = L.lift < 0.15F ? 1.0F : 0.0F;
      in->tilt = L.tilt < 0.6F ? 1.0F : 0.0F;
      if (L.lift >= 0.15F) {
        testScoopReport("loaded");
        printf("BUCKET load %dg in %.3fm3: mean density %.0f kg/m^3, fill %.0f%%\n", L.loadG, L.loadM3,
               L.loadM3 > 0.0F ? L.loadG / (L.loadM3 * 1000.0F) : 0.0F, L.fill() * 100.0F);
        // The dump site: ~8 m away, off to the right of the pile, on fresh snow.
        float rx = fz, rz = -fx;
        testLdTx = testPileX + rx * 7.0F + fx * 5.0F;
        testLdTz = testPileZ + rz * 7.0F + fz * 5.0F;
        testRutN = 0;
        testPhaseTo(6, "REVERSE");
      }
      break;
    case 6:
      in->drive = -0.5F;
      in->steer = -0.6F;
      if (testPhaseClock > 2.4F) testPhaseTo(7, "CARRY");
      break;
    case 7: {
      const float kPourLead = 0.55F;
      float aimX = testLdTx + fx * kPourLead, aimZ = testLdTz + fz * kPourLead;
      float aimAlong = (aimX - L.lip.x) * fx + (aimZ - L.lip.z) * fz;
      float aimDist = sqrtf((aimX - L.lip.x) * (aimX - L.lip.x) + (aimZ - L.lip.z) * (aimZ - L.lip.z));
      float left = aimAlong - 0.15F;
      float wantV = left > 0.0F ? sqrtf(1.6F * left) : 0.0F;
      if (wantV > 1.8F) wantV = 1.8F;
      if (wantV < 0.2F) wantV = 0.2F;
      float full = L.vMaxPerSwash * 0.55F;
      float d = (wantV + 2.0F * (wantV - L.speed)) / full;
      in->drive = d < 0.0F ? 0.0F : (d > 0.5F ? 0.5F : d);
      in->steer = steerTo(testLdTx, testLdTz);
      in->lift = L.lift < 0.15F ? 0.5F : 0.0F;
      // Rut samples under the rear tires, every ~0.2 s while rolling.
      if (testPhaseClock - testHydLast >= 0.2F) {
        testHydLast = testPhaseClock;
        if (testRutN < kRutMax && fabsf(L.speed) > 0.2F) {
          testRutX[testRutN] = L.wheel[testRutN & 1].x;
          testRutZ[testRutN] = L.wheel[testRutN & 1].z;
          testRutN++;
        }
        if (static_cast<int>(testPhaseClock * 5.0F) % 3 == 0) {
          printf("RIDE carry t=%.2f v %.2f u/s pitch %.2f roll %.2f axle %.2f deg heave %.3f m/s tires F "
                 "%.1f/%.1f R %.1f/%.1f kN\n",
                 testPhaseClock, L.speed, L.pitch * 57.2958F, L.roll * 57.2958F, L.axleRoll * 57.2958F,
                 L.bodyVy, L.wheelLoadN[2] * 1e-3F, L.wheelLoadN[3] * 1e-3F, L.wheelLoadN[0] * 1e-3F,
                 L.wheelLoadN[1] * 1e-3F);
        }
      }
      if (aimDist < 0.35F || aimAlong < 0.0F || testPhaseClock > 16.0F) {
        printf("LOADER at dump site: lip %.2fu from the pour aim point after %.2fs\n", aimDist,
               testPhaseClock);
        testHydLast = 0.0F;
        testPhaseTo(8, "STOP");
      }
      break;
    }
    case 8:
      in->steer = holdSteer();
      if (testPhaseClock > 0.6F) testPhaseTo(9, "DUMP");
      break;
    case 9:
      in->steer = holdSteer();
      in->tilt = -1.0F;
      if (testPhaseClock > 2.6F) testPhaseTo(10, "SETTLE PILE");
      break;
    case 10:
      in->steer = holdSteer();
      if (testPhaseClock > 3.5F) {
        testScoopReport("dumped");
        testPileReport("dumped", testLdTx, testLdTz);
        testPhaseTo(11, "BACK OFF");
      }
      break;
    case 11:
      in->drive = -0.4F;
      in->tilt = level;
      in->lift = L.lift < 0.35F ? 1.0F : 0.0F;
      if (testPhaseClock > 2.0F) {
        // Ruts: the snow under the rear tires against the untouched surface.
        float sumD = 0.0F, maxD = 0.0F, sumRho = 0.0F, sumSnow = 0.0F;
        int n = 0;
        for (int i = 0; i < testRutN; i++) {
          int ix = Terrain::cellOf(testRutX[i]), iz = Terrain::cellOf(testRutZ[i]);
          const Terrain::Column* c = Terrain::storedColumnAt(ix, iz);
          if (!c || c->n == 0 || c->s[c->n - 1].mat != Terrain::MatSnow) continue;
          float gen = Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
          float d = (gen - c->s[c->n - 1].top) / Terrain::kUnitsPerMetre;
          sumD += d;
          if (d > maxD) maxD = d;
          sumRho += c->s[c->n - 1].dens;
          sumSnow += (c->s[c->n - 1].top - c->s[c->n - 1].bot) / Terrain::kUnitsPerMetre;
          n++;
        }
        if (n > 0) {
          float rho = sumRho / n, depth = sumD / n, snowNow = sumSnow / n;
          // Same mass packed from 150 to rho: the fresh layer was
          // snowNow * rho / 150 thick, so the rut should be that minus now.
          float expect = snowNow * rho / 150.0F - snowNow;
          printf("RUTS %d samples under the rear tires: depth mean %.3f m (max %.3f), snow packed to %.0f "
                 "kg/m^3, %.3f m of snow left under the rut; same mass at 150 kg/m^3 predicts %.3f m\n",
                 n, depth, maxD, rho, snowNow, expect);
        }
        testScoopReport("ruts");
        testHydLast = 0.0F;
        testPhaseTo(12, "PARK");
      }
      break;
    case 12:
      // Parked in its own ruts: the snow under the tires packs to the new
      // (unloaded) stance for a moment, then it sits.
      if (testPhaseClock < 5.0F) {
        testStillSample(true);
        if (testPhaseClock - testHydLast >= 0.5F) {
          testHydLast = testPhaseClock;
          printf("PARK t=%.1f pitch %.3f roll %.3f deg height %.4f u\n", testPhaseClock,
                 L.pitch * 57.2958F, L.roll * 57.2958F, L.bodyY);
        }
      } else {
        testStillSample(false);
      }
      if (testPhaseClock > 7.0F) {
        testStillReport("after the job");
        testPhaseTo(20, "DONE");
      }
      break;
    default:
      break;
  }
}
#endif
#endif

#ifdef RACER_TEST_DAMAGE
// M9 RACER_TEST_DAMAGE: parked, arms raised (empty bucket), a 38 kg rock
// dropped 3 m onto the left lift cap hose. Then: hold (the arms drift down
// through the split), raise (the weakened hose bursts at relief pressure,
// pressure falls, the tank drains, the pump cavitates), release. Oil books
// (tank + leaked = fill, whole mL) and the snow books are checked as it goes.
void RacerGame::testDamageLine(const char* tag) {
  testSkipNext = true;
  const WheelLoader& L = loader;
  const HydraulicsState& h = L.hyd.state();
  bool book = h.tankMl + h.leakedMl == Hydraulics::kTankMl + h.refilledMl && h.tankMl >= 0;
  if (!book) dmBookOk = false;
  printf("DMG %s t=%.2f lift %.4f rad work %.1f bar cap %.1f bar (load %.1f) leak %.2f L/min%s "
         "tank %d mL leaked %lld mL book %s fill %.2f%s hose L %s %.3f R %s %.3f stain %d cells "
         "rock y %.2f%s\n",
         tag, testPhaseClock, L.lift, h.workP * 1e-5F, h.capP * 1e-5F, L.liftLoadPa * 1e-5F,
         h.leakQ * 60000.0F, h.capSink ? " (into leak)" : "", h.tankMl, h.leakedMl,
         book ? "OK" : "BAD", h.tankFill, h.cavitating ? " CAVITATING" : "",
         hoseStageName(L.dmg.hose[0].stage), L.dmg.hose[0].health, hoseStageName(L.dmg.hose[1].stage),
         L.dmg.hose[1].health, L.dmg.stainCells, L.dmg.rock.pos.y / Terrain::kUnitsPerMetre,
         L.dmg.rock.resting ? " (resting)" : "");
}

void RacerGame::testDamageScript(LoaderInput* in) {
  const WheelLoader& L = loader;
  const HydraulicsState& h = L.hyd.state();
  float level = -L.tilt * 3.0F;
  in->tilt = level;
  switch (testPhase) {
    case 0:
      if (testPhaseClock > 3.0F) {
        dmTank0 = h.tankMl;
        testDamageLine("start");
        testPhaseTo(1, "RAISE ARMS");
      }
      break;
    case 1:
      in->lift = 1.0F;
      if (L.lift >= 0.15F) testPhaseTo(2, "HOLD");
      break;
    case 2:
      if (testPhaseClock > 2.0F) {
        Vec4 a, b;
        loader.hoseEnds(0, &a, &b);
        Vec4 m = lerp3(a, b, 0.5F);
        const float u = Terrain::kUnitsPerMetre;
        const float r = 0.15F * u;
        loader.dmg.dropRock(Vec4(m.x, m.y + 3.0F * u + r, m.z), r, 38.0F);
        dmLift0 = L.lift;
        testDamageLine("rock dropped");
        printf("DMG rock: 38 kg, r 0.15 m, from 3.00 m above the %s hose at (%.2f, %.2f, %.2f)\n",
               L.dmg.hose[0].name, m.x, m.y, m.z);
        testPhaseTo(3, "ROCK FALLS");
      }
      break;
    case 3:
      if (L.dmg.rock.hits > 0 && dmHitNs == 0.0F) {
        dmHitNs = L.dmg.lastHitNs;
        dmHitStage = L.dmg.hose[L.dmg.lastHitHose].stage;
        printf("DMG HIT t=%.2f: %s hose, impulse %.0f N s (threshold %.0f) -> health %.3f, %s\n",
               testPhaseClock, L.dmg.hose[L.dmg.lastHitHose].name, dmHitNs,
               Damage::kHitThresholdNs, L.dmg.hose[L.dmg.lastHitHose].health, hoseStageName(dmHitStage));
        dmLiftHit = L.lift;
        dmDriftT0 = scoopClock;
      }
      if (L.dmg.rock.resting || testPhaseClock > 4.0F) {
        testDamageLine("rock down");
        dmLast = 0.0F;
        testPhaseTo(4, "HOLD - DRIFT");
      }
      break;
    case 4:
      if (testPhaseClock - dmLast >= 1.0F) {
        dmLast = testPhaseClock;
        testDamageLine("drift");
      }
      if (testPhaseClock > 10.0F) {
        dmDrift10 = dmLiftHit - L.lift;
        printf("DMG drift over 10 s held: %.4f rad (%.2f deg), %.4f rad/s\n", dmDrift10,
               dmDrift10 * 57.2958F, dmDrift10 / 10.0F);
        dmLast = 0.0F;
        testPhaseTo(5, "RAISE - FIGHT THE LEAK");
      }
      break;
    case 5:
      in->lift = 1.0F;
      if (h.workP > dmPeakP) dmPeakP = h.workP;
      if (h.capP > dmPeakCapP) dmPeakCapP = h.capP;
      if (h.leakQ > dmLeakMax) dmLeakMax = h.leakQ;
      if (dmBurstT < 0.0F && L.dmg.worstStage() == HoseBurst) {
        dmBurstT = testPhaseClock;
        dmLeakedAtBurst = h.leakedMl;
        testDamageLine("BURST");
      }
      if (dmBurstT >= 0.0F && testPhaseClock > dmBurstT + 1.5F && h.workP < dmLowPAfterBurst) {
        dmLowPAfterBurst = h.workP;
      }
      if (dmCavT < 0.0F && h.cavitating) {
        dmCavT = testPhaseClock;
        dmStainAtCav = L.dmg.stainCells;
        testDamageLine("CAVITATION");
      }
      if (testPhaseClock - dmLast >= 1.0F) {
        dmLast = testPhaseClock;
        testDamageLine("raise");
      }
      if ((dmCavT >= 0.0F && testPhaseClock > dmCavT + 4.0F) || testPhaseClock > 40.0F) {
        dmLast = 0.0F;
        testPhaseTo(6, "RELEASE");
      }
      break;
    case 6:
      if (testPhaseClock - dmLast >= 1.0F) {
        dmLast = testPhaseClock;
        testDamageLine("released");
      }
      if (testPhaseClock > 4.0F) {
        testScoopReport("final");
        const long long want = h.leakedMl / Damage::kStainMlPerCell;
        const long long wantC = want > Damage::kStainMax ? Damage::kStainMax : want;
        bool hitOk = dmHitStage == HosePinhole;
        bool driftOk = dmDrift10 > 0.05F;
        bool burstOk = dmBurstT >= 0.0F;
        bool pFell = burstOk && dmLowPAfterBurst < 0.25F * dmPeakP;
        bool drained = h.leakedMl > 9000;
        bool cavOk = dmCavT >= 0.0F;
        bool stainOk = L.dmg.stainCells == wantC && L.dmg.stainCells > 50;
        bool bookOk = dmBookOk && h.tankMl + h.leakedMl == Hydraulics::kTankMl;
        printf("DAMAGE SUMMARY hit %.0f N s -> %s [%s]; held drift %.3f rad in 10 s [%s]; raise: peak work "
               "%.0f bar, cap %.0f bar, burst at +%.2f s (leaked %lld mL by then) [%s]; work pressure after "
               "the burst %.1f bar [%s]; peak leak %.1f L/min; tank %d -> %d mL, leaked %lld mL [%s]; "
               "cavitation at +%.2f s [%s]; stain %d cells (want %lld) [%s]; oil book tank+leaked=%lld of %d "
               "[%s]\n",
               dmHitNs, hoseStageName(dmHitStage), hitOk ? "PASS" : "FAIL", dmDrift10, driftOk ? "PASS" : "FAIL",
               dmPeakP * 1e-5F, dmPeakCapP * 1e-5F, dmBurstT, dmLeakedAtBurst, burstOk ? "PASS" : "FAIL",
               dmLowPAfterBurst * 1e-5F, pFell ? "PASS" : "FAIL", dmLeakMax * 60000.0F, dmTank0, h.tankMl,
               h.leakedMl, drained ? "PASS" : "FAIL", dmCavT, cavOk ? "PASS" : "FAIL", L.dmg.stainCells, wantC,
               stainOk ? "PASS" : "FAIL", h.tankMl + h.leakedMl, Hydraulics::kTankMl, bookOk ? "PASS" : "FAIL");
        testPhaseTo(20, "DONE");
      }
      break;
    default:
      break;
  }
}
#endif

}  // namespace Racer
