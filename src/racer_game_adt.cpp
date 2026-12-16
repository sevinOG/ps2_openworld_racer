// RacerGame side of the compact articulated dump truck (plan M11):
// driving it, its camera, its line drawing, and the RACER_TEST_ADT script.
#include <math.h>

#include "racer_game.hpp"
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
constexpr float kAdtDoorSide = 1.7F;
constexpr float kAdtReach = 2.6F;
constexpr float kEeHzA = 294912000.0F;

Vec4 lerp3(const Vec4& a, const Vec4& b, float t) {
  return Vec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
}
float wrapA(float a) {
  while (a > 3.14159265F) a -= 6.2831853F;
  while (a < -3.14159265F) a += 6.2831853F;
  return a;
}
float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

Vec4 RacerGame::adtDoorPoint() const {
  const DumpTruck& T = adt;
  Vec4 p(T.cabAxle.x + T.cF.x * 0.4F - T.cR.x * kAdtDoorSide, 0.0F,
         T.cabAxle.z + T.cF.z * 0.4F - T.cR.z * kAdtDoorSide);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearAdt() const {
  Vec4 d = adtDoorPoint();
  float dx = playerPos.x - d.x, dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < kAdtReach * kAdtReach) return true;
  dx = playerPos.x - adt.joint.x;
  dz = playerPos.z - adt.joint.z;
  return dx * dx + dz * dz < 3.0F * 3.0F;
}

void RacerGame::enterAdt() {
  inAdt = true;
  adt.speed = 0.0F;
  adt.swash = 0.0F;
  adt.hyd.halt();
  camYaw = adt.yawC;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = lookWasHeld = lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitAdt() {
  playerPos = adtDoorPoint();
  playerVelY = 0.0F;
  playerYaw = adt.yawC;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = lookWasHeld = lookReturning = false;
  inAdt = false;
  adt.speed = 0.0F;
  adt.swash = 0.0F;
  adt.hyd.halt();
}

void RacerGame::updateInAdt(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  AdtInput in{};
#ifdef RACER_TEST_ADT
  LoaderInput lin{};
  testAdtScript(&lin, &in, dt);
#else
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  in.steer = turnShape(analog(l.h));
  in.drive = (held.R2 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
  in.hoist = analog(r.v);  // forward lowers the body, back hoists it
#endif
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) {
      float tire = adt.tireR > 0.05F ? adt.tireR : 0.40F;
      adt.place(hx, hz, hyaw * 0.017453292F, tire);
      adt.hyd.setOilC(40.0F);
    }
  }
  in.drive = 1.0F;
#endif
  adt.update(dt, in);
#ifdef RACER_TEST_HILL
  {
    float worst = 1.0e9F;
    const float kU = Terrain::kUnitsPerMetre;
    for (int w = 0; w < 4; w++) {
      float c = hillTireClear(adt.wheel[w].x, adt.wheel[w].y, adt.wheel[w].z, adt.tireR);
      (void)kU;
      if (c < worst) worst = c;
    }
    hillRecord("TRUCK", adt.joint.x, adt.joint.y, adt.joint.z, adt.hyd.state().speedMs, worst, dt);
  }
#endif
}

void RacerGame::updateAdtCamera(float dt) {
  const DumpTruck& T = adt;
#ifdef RACER_LOADER_TEST
  {
    Vec4 look = lerp3(T.cabAxle, T.tail, 0.5F);
    look.y += 0.5F;
    Vec4 side = T.cR * -11.0F;
    Vec4 ahead = T.cF * 3.0F;
    Vec4 want(look.x + side.x + ahead.x, look.y + 7.0F, look.z + side.z + ahead.z);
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
  if (firstPerson) {
    // C1: driver's eye in the cab (cab shell is skipped in this view), looking
    // forward over the hood. cabPoint takes cab-frame units (frame scale 1).
    (void)dt;
    // High and to the left, back in the cab, looking over the hood.
    Vec4 eye = T.cabPoint(-0.20F, 1.35F, -0.18F);
    Vec4 fwd = T.cF, up = T.cU;
    const float pitch = -0.10F;  // horizon around the upper-middle third on level ground
    float cp = cosf(pitch), sp = sinf(pitch);
    camPos = eye;
    camLook = Vec4(eye.x + (fwd.x * cp + up.x * sp) * 4.0F, eye.y + (fwd.y * cp + up.y * sp) * 4.0F,
                   eye.z + (fwd.z * cp + up.z * sp) * 4.0F);
    camYaw = T.yawC;
    return;
  }
  (void)dt;
  float facing = T.yawC + 0.3F * T.artic;
  camYaw = facing;
  const float dist = 15.0F;
  float cy = cosf(camYaw), sy = sinf(camYaw);
  camLook = Vec4(T.joint.x, T.joint.y + 1.2F, T.joint.z);
  camPos = Vec4(camLook.x - sy * dist * 0.7F, camLook.y + 6.0F, camLook.z - cy * dist * 0.7F);
}

#ifndef RACER_ADT_WIRE
// M17: rounded solid articulated dump truck (Solid kit). -DRACER_ADT_WIRE keeps lines.
void RacerGame::drawAdtSolid() {
  using namespace Solid;
  const DumpTruck& T = adt;
  const Color yellow(236.0F, 180.0F, 34.0F), yellowD(196.0F, 146.0F, 26.0F);
  const Color dark(70.0F, 68.0F, 78.0F), rubber(36.0F, 36.0F, 44.0F), hub(206.0F, 204.0F, 214.0F);
  const Color steel(176.0F, 176.0F, 186.0F), glass(92.0F, 128.0F, 160.0F), bedC(196.0F, 92.0F, 52.0F);
  const Color snowC(246.0F, 250.0F, 255.0F), dirtC(128.0F, 98.0F, 78.0F);
  setLowDetail(!inAdt && isFar(T.joint, 24.0F));
  Tyra::Vec4 bo = T.bedPoint(0.0F, 0.0F, 0.0F), bz = T.bedPoint(1.0F, 0.0F, 0.0F), by = T.bedPoint(0.0F, 1.0F, 0.0F);
  Key key;
  key.add(T.joint); key.add(T.cF); key.add(T.cU); key.add(T.bF); key.add(T.bU);
  for (int i = 0; i < 4; i++) key.add(T.wheel[i]);
  key.add(bo); key.add(bz); key.add(by); key.add(T.wheelSpin); key.add(T.fill());
  key.add(static_cast<float>(T.loadG)); key.add(static_cast<float>(T.loadSoilG));
  key.add(lowDetail() ? 1.0F : 0.0F); key.add(inAdt && firstPerson ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheAdt, key.v, key.n)) {
    Frame C, Bd;
    C.set(T.joint, T.cF, T.cU, T.cR, 1.0F);
    Bd.set(v3(bo), unit(v3(bz) - v3(bo)), unit(v3(by) - v3(bo)), v3(T.bR), 1.0F);
    shadow(C, 1.6F, 1.5F);
    shadow(Bd, 2.0F, 1.5F);
    for (int i = 0; i < 4; i++) {
      V3 c = v3(T.wheel[i]);
      V3 ax = v3(i < 2 ? T.cR : T.bR);
      if (dot(ax, c - v3(T.wheel[i ^ 1])) < 0.0F) ax = ax * -1.0F;
      wheel(c, ax, T.tireR, 0.28F, T.wheelSpin, rubber, hub, true);
      if (i < 2) fender(c, v3(T.cF), v3(T.cU), ax, T.tireR * 1.15F, -0.32F, 0.32F, 0.35F, 2.60F, yellowD);
    }
    prism(v3(T.wheel[0]), v3(T.wheel[1]), 0.09F, 1.0F, 6, v3(T.cU), dark, false, false);
    prism(v3(T.wheel[2]), v3(T.wheel[3]), 0.09F, 1.0F, 6, v3(T.bU), dark, false, false);
    prism(v3(T.cabAxle), v3(T.joint), 0.07F, 1.0F, 6, v3(T.cU), steel);
    prism(v3(T.joint), v3(T.bodyAxle), 0.07F, 1.0F, 6, v3(T.bU), steel);
    prism(v3(T.joint) + v3(T.cU) * -0.2F, v3(T.joint) + v3(T.cU) * 0.6F, 0.08F, 1.0F, 6, v3(T.cF), steel);
    cbox(C, 0.15F, 1.85F, 0.15F, 0.55F, -0.70F, 0.70F, 0.10F, yellow, true);
    {
      // burn/realism: grille, lamps, bumper, exhaust stack on the tractor unit.
      const Color black(34.0F, 34.0F, 40.0F), lamp(255.0F, 250.0F, 200.0F);
      if (!(inAdt && firstPerson)) {
      quad(Body, C.p(1.855F, 0.22F, -0.42F), C.p(1.855F, 0.22F, 0.42F), C.p(1.855F, 0.50F, 0.42F), C.p(1.855F, 0.50F, -0.42F), black);
      for (int g = 0; g < 3; g++) {
        float u0 = 0.27F + 0.08F * static_cast<float>(g);
        quad(Body, C.p(1.862F, u0, -0.42F), C.p(1.862F, u0, 0.42F), C.p(1.862F, u0 + 0.025F, 0.42F), C.p(1.862F, u0 + 0.025F, -0.42F), dark);
      }
      for (int s = -1; s <= 1; s += 2) {
        float r = 0.56F * static_cast<float>(s);
        quad(Body, C.p(1.856F, 0.40F, r - 0.07F), C.p(1.856F, 0.40F, r + 0.07F), C.p(1.856F, 0.49F, r + 0.07F),
             C.p(1.856F, 0.49F, r - 0.07F), lamp);
      }
      }
      cbox(C, 1.85F, 1.97F, 0.10F, 0.24F, -0.72F, 0.72F, 0.0F, dark);
      prism(C.p(0.85F, 0.50F, -0.70F), C.p(0.85F, 1.38F, -0.70F), 0.04F, 1.0F, 6, v3(T.cF), black, false, true);
    }
    if (!(inAdt && firstPerson)) cabin(C, 0.70F, 1.55F, 0.55F, 1.25F, -0.62F, 0.62F, yellow, glass, 0.80F);
    if (inAdt && firstPerson) {
      // C1: minimal cab frame in the seat view: dash top and two A-pillars.
      const Color cabDark(52.0F, 50.0F, 58.0F);
      cbox(C, 1.46F, 1.56F, 0.50F, 0.64F, -0.62F, 0.62F, 0.02F, cabDark);
      for (int s = -1; s <= 1; s += 2) {
        float r = 0.58F * static_cast<float>(s);
        beam(C.p(1.52F, 0.60F, r), C.p(1.46F, 1.25F, r), 0.05F, 1.0F, yellowD);
      }
    }
    // Dump body: a tub (floor, two sides, head board), tail open.
    const float t0 = DumpTruck::kTailZ, h0 = DumpTruck::kHeadZ, fy = DumpTruck::kFloorY;
    const float hb = DumpTruck::kBodyH, hw = DumpTruck::kBodyHalfW, w = 0.06F;
    // burn/realism: tub with flared side walls (one swept section), top
    // rails, outside ribs, a ski-slope tail lip, head board with canopy.
    {
      Frame Tb;
      Tb.set(Bd.o, Bd.r, Bd.u, Bd.f, 1.0F);
      const float sf[4] = {-hw - 0.08F, -hw + 0.10F, hw - 0.10F, hw + 0.08F};
      const float su[4] = {fy + hb, fy - w, fy - w, fy + hb};
      openShell(Tb, sf, su, 4, t0, h0, bedC, bedC, false);
      for (int s = -1; s <= 1; s += 2) {
        float x = static_cast<float>(s);
        cbox(Bd, t0, h0, fy + hb - 0.07F, fy + hb + 0.02F, s > 0 ? hw + 0.02F : -hw - 0.14F, s > 0 ? hw + 0.14F : -hw - 0.02F,
             0.02F, bedC);
        for (int r = 0; r < 3; r++) {
          float z = t0 + 0.55F + (h0 - t0 - 1.1F) * 0.5F * static_cast<float>(r);
          V3 p0 = Bd.p(z - 0.05F, fy + hb - 0.07F, x * (hw + 0.09F)), p1 = Bd.p(z + 0.05F, fy + hb - 0.07F, x * (hw + 0.09F));
          V3 p2 = Bd.p(z + 0.05F, fy + 0.05F, x * (hw - 0.05F)), p3 = Bd.p(z - 0.05F, fy + 0.05F, x * (hw - 0.05F));
          quad(Body, p0, p1, p2, p3, bedC);
        }
      }
      quad(Body, Bd.p(t0, fy - w, -hw + 0.10F), Bd.p(t0, fy - w, hw - 0.10F), Bd.p(t0 - 0.30F, fy + 0.20F, hw - 0.02F),
           Bd.p(t0 - 0.30F, fy + 0.20F, -hw + 0.02F), bedC);
    }
    cbox(Bd, h0 - w, h0 + 0.10F, fy, fy + hb + 0.25F, -hw, hw, 0.04F, bedC);
    cbox(Bd, h0 - 0.05F, h0 + 0.45F, fy + hb + 0.15F, fy + hb + 0.25F, -hw + 0.05F, hw - 0.05F, 0.0F, bedC);
    cbox(Bd, t0 + 0.4F, h0 - 0.3F, fy - 0.30F, fy - w, -0.30F, 0.30F, 0.04F, dark);  // sub-frame
    if (T.loadG > 0) {
      float t = T.fill();
      if (t > 1.0F) t = 1.0F;
      float y = fy + 0.08F + t * (hb - 0.15F);
      const Color& fillC = T.loadSoilG > T.loadG / 2 ? dirtC : snowC;
      quad(Body, Bd.p(t0 + 0.08F, y, -hw + 0.08F), Bd.p(h0 - 0.05F, y, -hw + 0.08F), Bd.p(h0 - 0.05F, y, hw - 0.08F),
           Bd.p(t0 + 0.08F, y, hw - 0.08F), fillC);
      quad(Body, Bd.p(t0 + 0.08F, y, -hw + 0.08F), Bd.p(t0 + 0.08F, y, hw - 0.08F), Bd.p(t0 + 0.08F, fy, hw - 0.08F),
           Bd.p(t0 + 0.08F, fy, -hw + 0.08F), fillC);
    }
    // Twin hoist rams: rear frame lugs to lugs under the tub floor.
    for (int s = -1; s <= 1; s += 2) {
      V3 base = v3(T.joint) + (v3(T.bodyAxle) - v3(T.joint)) * 0.12F + v3(T.bU) * 0.12F + v3(T.bR) * (0.42F * s);
      ramP(base, Bd.p(h0 - 0.75F, fy - w - 0.04F, 0.42F * s), 0.07F, 1.0F, 0.50F, dark, steel);
      cbox(Bd, h0 - 0.85F, h0 - 0.65F, fy - w - 0.10F, fy - w, 0.42F * s - 0.08F, 0.42F * s + 0.08F, 0.0F, dark);
    }
    cacheEnd(kCacheAdt);
  }
  setLowDetail(false);
  if (!inAdt && !inLoader && !inCar && !inExcav && !inDozer && !atBench && nearAdt()) doorHint(adtDoorPoint());
}
#endif

void RacerGame::drawAdt() {
  // M14: a parked machine wholly outside the view cone is skipped.
  if (!inAdt && !machineInView(adt.joint, 10.0F, nullptr)) return;
#ifndef RACER_ADT_WIRE
  drawAdtSolid();
  return;
#endif
  const DumpTruck& T = adt;
  Color yellow(250.0F, 196.0F, 40.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color rubber(40.0F, 40.0F, 52.0F);
  Color hub(206.0F, 204.0F, 214.0F);
  Color steel(170.0F, 168.0F, 182.0F);
  Color bedC(200.0F, 90.0F, 50.0F);
  Color snowC(246.0F, 250.0F, 255.0F);
  Color dirtC(128.0F, 98.0F, 78.0F);

  for (int i = 0; i < 4; i++) {
    Vec4 axle = i < 2 ? T.cR : T.bR;
    drawWheel(T.wheel[i], axle, T.wheelSpin, T.tireR, rubber, hub);
  }
  line(T.wheel[0], T.wheel[1], dark);
  line(T.wheel[2], T.wheel[3], dark);
  line(T.cabAxle, T.joint, steel);
  line(T.joint, T.bodyAxle, steel);
  line(T.joint + T.cU * -0.2F, T.joint + T.cU * 0.6F, steel);

  auto box = [&](auto P, float z0, float z1, float y0, float y1, float hx, const Color& c) {
    Vec4 v[8] = {P(z0, y0, -hx), P(z1, y0, -hx), P(z1, y0, hx), P(z0, y0, hx),
                 P(z0, y1, -hx), P(z1, y1, -hx), P(z1, y1, hx), P(z0, y1, hx)};
    int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6},
                    {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int i = 0; i < 12; i++) line(v[e[i][0]], v[e[i][1]], c);
  };
  auto cabP = [&](float z, float y, float x) { return T.cabPoint(z, y, x); };
  auto bedP = [&](float z, float y, float x) { return T.bedPoint(z, y, x); };
  // Cab and a short hood (cab-forward is +z from the pin, cab sits at +z).
  box(cabP, 0.15F, 1.85F, 0.15F, 0.55F, 0.70F, yellow);
  box(cabP, 0.70F, 1.55F, 0.55F, 1.25F, 0.62F, dark);
  // Tipping body.
  box(bedP, DumpTruck::kTailZ, DumpTruck::kHeadZ, DumpTruck::kFloorY,
      DumpTruck::kFloorY + DumpTruck::kBodyH, DumpTruck::kBodyHalfW, bedC);
  // Floor lines and the load in the bed.
  line(bedP(DumpTruck::kTailZ, DumpTruck::kFloorY, -DumpTruck::kBodyHalfW),
       bedP(DumpTruck::kTailZ, DumpTruck::kFloorY, DumpTruck::kBodyHalfW), bedC);
  if (T.loadG > 0) {
    float t = T.fill();
    if (t > 1.0F) t = 1.0F;
    float y = DumpTruck::kFloorY + 0.08F + t * (DumpTruck::kBodyH - 0.15F);
    Color fillC = T.loadSoilG > T.loadG / 2 ? dirtC : snowC;
    box(bedP, DumpTruck::kTailZ + 0.08F, DumpTruck::kHeadZ - 0.05F, DumpTruck::kFloorY + 0.04F, y,
        DumpTruck::kBodyHalfW - 0.08F, fillC);
  }
  // Hoist ram: frame at the pin to the head of the body.
  line(T.joint + T.bU * 0.15F, bedP(DumpTruck::kHeadZ, DumpTruck::kFloorY, 0.0F), steel);

  if (!inAdt && !inLoader && !inCar && !inExcav && !inDozer && !atBench && nearAdt()) {
    Vec4 d = adtDoorPoint();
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

#ifdef RACER_TEST_ADT
long long RacerGame::testAdtSoilBox() {
  // Fixed box covering the load site and both tip sites (~15 m radius).
  long long m = 0;
  int cx = Terrain::cellOf(32.0F), cz = Terrain::cellOf(20.0F);
  Terrain::Column c;
  for (int iz = cz - 160; iz <= cz + 160; iz++) {
    for (int ix = cx - 160; ix <= cx + 160; ix++) {
      Terrain::columnAt(ix, iz, &c);
      for (int k = 0; k < c.n; k++) {
        if (c.s[k].mat == Terrain::MatSoil) m += c.s[k].massG;
      }
    }
  }
  return m;
}

void RacerGame::testAdtReport(const char* tag) {
  testSkipNext = true;
  long long snowNow = Terrain::snowMassNowG();
  long long snowBase = Terrain::snowMassBaseG();
  long long loaderSnow = loader.loadG - loader.loadSoilG;
  long long adtSnow = adt.loadG - adt.loadSoilG;
  long long snowErr = snowNow + loaderSnow + adtSnow - snowBase + Terrain::lostG();
  long long soilNow = testAdtSoilBox();
  long long soilErr = soilNow + loader.loadSoilG + adt.loadSoilG - adtSoil0;
  // Soil is only booked after the dirt bank is built (adtJob == 1); the
  // first box read can run before columns exist and would false-fail.
  if (snowErr != 0 || (adtJob == 1 && soilErr != 0)) adtBookOk = false;
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("ADT %s t=%.2f job %s pass %d truck fill %.0f%% (%.3f m3 of 2.50) snow %dg soil %dg | "
         "loader fill %.0f%% snow %lldg soil %dg | snow books ground %lld + machines %lld err %lldg | "
         "soil books ground %lld + machines %d err %lldg lost %dg frame avg=%.2fms max=%.2fms cpu max=%.2fms "
         "over %d frames\n",
         tag, scoopClock, adtJob == 0 ? "snow" : "dirt", adtPass, adt.fill() * 100.0F, adt.loadM3,
         adt.loadG - adt.loadSoilG, adt.loadSoilG, loader.fill() * 100.0F, loaderSnow, loader.loadSoilG, snowNow,
         loaderSnow + adtSnow, snowErr, soilNow, loader.loadSoilG + adt.loadSoilG, soilErr, Terrain::lostG(),
         avgMs, testFrameMsMax, testCpuMsMax, testFrames);
  testRemeshSum = 0;
  testQuadsMax = 0;
  testFrameMsSum = testFrameMsMax = testCpuMsSum = testCpuMsMax = 0.0F;
  testFrames = 0;
}


// A standing dirt cone south of the truck bed, same plan as the snow pile,
// borrowed from a strip to the west so the truck is not sitting in the bank.
static void testBuildAdtDirtPile(float px, float pz) {
  const float rU = 1.7F * Terrain::kUnitsPerMetre, hU = 1.1F * Terrain::kUnitsPerMetre;
  int bx = Terrain::cellOf(px - 8.0F), bz = Terrain::cellOf(pz);
  int borrow = 0, cells = 0;
  long long moved = 0;
  int c0x = Terrain::cellOf(px), c0z = Terrain::cellOf(pz);
  int rc = static_cast<int>(rU / Terrain::kCell) + 1;
  const int perCell = static_cast<int>(0.5F * Terrain::kCellAreaM2 * 1500.0F * 1000.0F);
  int cellLeft = 0;
  for (int iz = c0z - rc; iz <= c0z + rc; iz++) {
    for (int ix = c0x - rc; ix <= c0x + rc; ix++) {
      float dx = Terrain::cellCentre(ix) - px, dz = Terrain::cellCentre(iz) - pz;
      float d = sqrtf(dx * dx + dz * dz);
      if (d >= rU) continue;
      float tM = hU * (1.0F - d / rU) / Terrain::kUnitsPerMetre;
      int g = static_cast<int>(tM * Terrain::kCellAreaM2 * 1500.0F * 1000.0F);
      int got = 0;
      while (got < g && borrow < 8000) {
        int cx = bx + (borrow % 40) - 20, cz = bz + borrow / 40;
        if (cellLeft <= 0) cellLeft = perCell;
        float sv = 0.0F;
        int snow = Terrain::carveAbove(cx, cz, -1e9F, Terrain::MatSnow, 1 << 30, &sv);
        int take = (g - got) < cellLeft ? (g - got) : cellLeft;
        int t = Terrain::carveAbove(cx, cz, -1e9F, Terrain::MatSoil, take);
        if (snow > 0) {
          unsigned short dens = static_cast<unsigned short>(snow / (sv * 1000.0F) + 0.5F);
          Terrain::deposit(cx, cz, Terrain::MatSnow, snow, dens);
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
        Terrain::settleTop(ix, iz);
        cells++;
        moved += got;
      }
    }
  }
  printf("ADT DIRT PILE %d cells, %lldg, 1.1 m high, 1.7 m radius at (%.2f,%.2f), from %d borrow cells\n",
         cells, moved, px, pz, borrow + 1);
}

void RacerGame::testAdtScript(LoaderInput* lin, AdtInput* ain, float dt) {
  // testLoaderInput already advanced the clocks when the loader is active.
  if (dt > 0.0F) {
    scoopClock += dt;
    testPhaseClock += dt;
  }
  if (testPhase < 0) {
    adtSnow0 = Terrain::snowMassNowG();
    adtSoil0 = testAdtSoilBox();
    printf("ADT start: truck at %.2f %.2f yaw %.2f, struck %.2f m3, loader at %.2f %.2f yaw %.2f, "
           "bucket struck %.3f m3 heaped %.3f m3\n",
           adt.cx, adt.cz, adt.yawC, adt.struckCapacityM3(), loader.rx, loader.rz, loader.yawR,
           loader.struckCapacityM3(), loader.heapedCapacityM3());
    testAdtReport("start");
    testPhaseTo(0, "SETTLE");
  }

  const WheelLoader& L = loader;
  const DumpTruck& T = adt;
  auto steerTo = [&](float x, float z, float yaw) {
    float want = atan2f(x - L.joint.x, z - L.joint.z);
    (void)yaw;
    float err = wrapA(want - (L.yawR + L.artic));
    return clampf(-2.5F * err, -1.0F, 1.0F);
  };
  auto level = [&]() { return -L.tilt * 3.0F; };
  auto bedCentre = [&]() {
    Vec4 a = T.bedPoint((DumpTruck::kHeadZ + DumpTruck::kTailZ) * 0.5F, DumpTruck::kFloorY + 0.4F, 0.0F);
    return a;
  };

  // Shared "one pass of fill into the truck" starting at phase `base`.
  // base+0 LOWER, +1 INTO PILE, +2 RACK, +3 LIFT, +4 TO TRUCK, +5 DUMP, +6 BACK.
  auto fillPass = [&](int base) {
    int p = testPhase - base;
    switch (p) {
      case 0:
        lin->lift = -1.0F;
        lin->tilt = level();
        if (testPhaseClock > 1.8F || L.lift < -0.55F) testPhaseTo(base + 1, "INTO PILE");
        break;
      case 1:
        lin->drive = 0.45F;
        lin->steer = steerTo(adtPileX, adtPileZ, 0);
        lin->lift = -0.25F;
        lin->tilt = level();
        if (L.fill() >= 1.10F || testPhaseClock > 9.0F) testPhaseTo(base + 2, "RACK BACK");
        break;
      case 2:
        lin->tilt = 1.0F;
        if (L.tilt > 0.45F || testPhaseClock > 1.6F) testPhaseTo(base + 3, "LIFT");
        break;
      case 3:
        lin->lift = 1.0F;
        lin->tilt = 0.4F;
        if (L.lift > 0.35F || testPhaseClock > 2.5F) testPhaseTo(base + 4, "TO THE TRUCK");
        break;
      case 4: {
        Vec4 b = bedCentre();
        // Pathfinding to the bed was circling; re-spot the loaded machine
        // west of the floor, arms up, then creep in until the lip pours.
        if (testPhaseClock < 0.02F) {
          loader.rx = b.x - 5.2F;
          loader.rz = b.z;
          loader.yawR = 1.5708F;
          loader.artic = 0.0F;
          loader.speed = 0.0F;
          loader.swash = 0.0F;
          printf("ADT dump station (%.2f,%.2f) bed (%.2f,%.2f)\n", loader.rx, loader.rz, b.x, b.z);
        }
        float ax = b.x - 0.05F, az = b.z;
        lin->steer = steerTo(ax, az, 0);
        float dx = ax - L.lip.x, dz = az - L.lip.z;
        float d = sqrtf(dx * dx + dz * dz);
        lin->drive = d > 1.6F ? 0.22F : 0.08F;
        lin->lift = L.lift < 0.50F ? 0.5F : 0.0F;
        lin->tilt = 0.3F;
        bool pour = T.containsPour(L.lip.x, L.lip.y, L.lip.z);
        if (pour || testPhaseClock > 8.0F) {
          printf("ADT to-dump d=%.2f pour=%d lip=%.2f,%.2f,%.2f bed=%.2f,%.2f t=%.2f\n", d, pour ? 1 : 0,
                 L.lip.x, L.lip.y, L.lip.z, b.x, b.z, testPhaseClock);
          testPhaseTo(base + 5, "DUMP IN");
        }
        break;
      }
      case 5:
        lin->tilt = -1.0F;
        lin->lift = 0.0F;
        if ((L.loadG <= 50 && testPhaseClock > 0.8F) || testPhaseClock > 5.0F) {
          printf("ADT dumped pass %d job %s: truck now %.3f m3 (%d g), loader left %d g\n", adtPass,
                 adtJob == 0 ? "snow" : "dirt", T.loadM3, T.loadG, L.loadG);
          testPhaseTo(base + 6, "BACK TO PILE");
        }
        break;
      case 6:
        lin->drive = -0.45F;
        lin->steer = steerTo(adtPileX, adtPileZ, 0);
        lin->tilt = 0.6F;
        if (testPhaseClock > 3.5F) {
          adtPass++;
          if (adtPass >= 3) testPhaseTo(base + 7, "LOAD DONE");
          else testPhaseTo(base, "LOWER BUCKET");
        }
        break;
      default:
        break;
    }
  };

  switch (testPhase) {
    case 0:
      if (testPhaseClock > 2.0F) {
        adtSoil0 = testAdtSoilBox();
        testPhaseTo(1, "BUILD SNOW PILE");
      }
      break;
    case 1:
      testBuildPile();
      adtPileX = testPileX;
      adtPileZ = testPileZ;
      adtPass = 0;
      adtJob = 0;
      testPhaseTo(10, "LOWER BUCKET");
      break;
    // Snow fills: phases 10..16
    case 10: case 11: case 12: case 13: case 14: case 15: case 16:
      fillPass(10);
      break;
    case 17:
      adtFillM3[0] = T.loadM3;
      testAdtReport("snow loaded");
      if (T.fill() < 0.70F || T.fill() > 1.25F) adtFillOk = false;
      exitLoader();
      enterAdt();
      testCamInit = false;
      testPhaseTo(18, "HAUL SNOW");
      break;
    case 18:
      // Drive forward (+z) to a tip site ~10 m on.
      ain->drive = 0.55F;
      ain->steer = -T.artic / DumpTruck::kArticMax;
      if (T.cz > 26.0F || testPhaseClock > 12.0F) {
        adtTipX = T.tail.x;
        adtTipZ = T.tail.z;
        printf("ADT haul snow done cz=%.2f speed=%.2f t=%.2f\n", T.cz, T.speed, testPhaseClock);
        testPhaseTo(19, "TIP SNOW");
      }
      break;
    case 19:
      if (testPhaseClock < 0.05F) {
        testSkipNext = true;
        int cx = Terrain::cellOf(T.tail.x), cz = Terrain::cellOf(T.tail.z);
        for (int iz = cz - 16; iz <= cz + 16; iz++)
          for (int ix = cx - 16; ix <= cx + 16; ix++) Terrain::editColumn(ix, iz);
      }
      ain->hoist = 1.0F;
      if ((T.loadG <= 50 && T.hoist > 0.7F && testPhaseClock > 3.0F) || testPhaseClock > 12.0F) {
        adtEmptyOk = adtEmptyOk && T.loadG < 200;
        testPhaseTo(20, "SETTLE SNOW PILE");
      }
      break;
    case 20:
      ain->hoist = T.hoist > 0.05F ? -1.0F : 0.0F;
      if (testPhaseClock > 6.0F) {
        testPileReport("snow tip", adtTipX, adtTipZ);
        testAdtReport("snow tipped");
        // Backing through the fresh pile stalls the hydrostatic drive (rear
        // wheels climb the 0.9 m cone and grade fights reverse). Re-spot the
        // empty truck at the pad; this slice is fill / haul / tip / mass.
        adt.place(32.0F, 16.0F, 0.0F, adt.tireR);
        printf("ADT return to pad at %.2f %.2f hoist %.2f load %d\n", adt.cx, adt.cz, adt.hoist, adt.loadG);
        exitAdt();
        enterLoader();
        testCamInit = false;
        testPhaseTo(22, "BUILD DIRT");
      }
      break;
    case 21:
      testPhaseTo(22, "BUILD DIRT");
      break;
    case 22:
      // Re-spot both machines in the snow-load geometry, then plant a dirt
      // cone where the snow pile was (south of the bed), not under the truck.
      adt.place(32.0F, 16.0F, 0.0F, adt.tireR);
      loader.place(24.0F, 9.6F, 1.5708F, loader.tireR);
      loader.bed = &adt;
      adtPileX = 32.60F;
      adtPileZ = 9.60F;
      testBuildAdtDirtPile(adtPileX, adtPileZ);
      adtPass = 0;
      adtJob = 1;
      adtSoil0 = testAdtSoilBox() + loader.loadSoilG + adt.loadSoilG;
      testCamInit = false;
      testAdtReport("dirt bank");
      testPhaseTo(30, "LOWER BUCKET");
      break;
    case 30: case 31: case 32: case 33: case 34: case 35: case 36:
      fillPass(30);
      break;
    case 37:
      adtFillM3[1] = T.loadM3;
      testAdtReport("dirt loaded");
      if (T.fill() < 0.70F || T.fill() > 1.25F) adtFillOk = false;
      exitLoader();
      enterAdt();
      testCamInit = false;
      testPhaseTo(38, "HAUL DIRT");
      break;
    case 38:
      ain->drive = 0.55F;
      ain->steer = 0.15F;  // a little right, past the snow tip
      if (T.cz > 28.0F || testPhaseClock > 14.0F) {
        adtTipX = T.tail.x;
        adtTipZ = T.tail.z;
        printf("ADT haul dirt done cz=%.2f speed=%.2f t=%.2f\n", T.cz, T.speed, testPhaseClock);
        testPhaseTo(39, "TIP DIRT");
      }
      break;
    case 39:
      if (testPhaseClock < 0.05F) {
        testSkipNext = true;
        int cx = Terrain::cellOf(T.tail.x), cz = Terrain::cellOf(T.tail.z);
        for (int iz = cz - 16; iz <= cz + 16; iz++)
          for (int ix = cx - 16; ix <= cx + 16; ix++) Terrain::editColumn(ix, iz);
      }
      ain->hoist = 1.0F;
      if ((T.loadG <= 50 && T.hoist > 0.7F && testPhaseClock > 3.0F) || testPhaseClock > 12.0F) {
        adtEmptyOk = adtEmptyOk && T.loadG < 200;
        testPhaseTo(40, "SETTLE DIRT PILE");
      }
      break;
    case 40:
      ain->hoist = T.hoist > 0.05F ? -1.0F : 0.0F;
      if (testPhaseClock > 6.0F) {
        testPileReport("dirt tip", adtTipX, adtTipZ);
        testAdtReport("final");
        testScoopReport("final");
        bool fillOk = adtFillOk && adtFillM3[0] > 1.6F && adtFillM3[1] > 1.6F;
        printf("ADT SUMMARY snow fill %.3f m3 [%s]; dirt fill %.3f m3 [%s]; body empty after each tip [%s]; "
               "snow and dirt books exact [%s]; piles on the ground [%s]\n",
               adtFillM3[0], adtFillM3[0] > 1.6F && adtFillM3[0] < 3.1F ? "PASS" : "FAIL", adtFillM3[1],
               adtFillM3[1] > 1.6F && adtFillM3[1] < 3.1F ? "PASS" : "FAIL", adtEmptyOk ? "PASS" : "FAIL",
               adtBookOk ? "PASS" : "FAIL", "see PILE lines");
        testPhaseTo(50, "DONE");
      }
      break;
    default:
      break;
  }
  if (testPhase >= 50 && scoopClock - testLastPrint > 6.0F) {
    testAdtReport("hold");
    testLastPrint = scoopClock;
  }
}
#endif

}  // namespace Racer
