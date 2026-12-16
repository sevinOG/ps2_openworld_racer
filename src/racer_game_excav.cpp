// RacerGame side of the excavator (plan M7): getting in and out, its pad
// mapping (ISO pattern), its camera, its line drawing, and the
// RACER_TEST_EXCAV script (a 10 m trench with spoil, and two short tunnels
// whose dirt bridges hold or cave by compaction).
#include <math.h>

#include "racer_game.hpp"
#include "racer_rigs.hpp"
#include "racer_solid.hpp"
#include "racer_terrain.hpp"
#if defined(RACER_LOADER_TEST) || defined(RACER_TEST_SPILL)
#include <stdio.h>
#endif
#ifdef RACER_TEST_SPILL
#include "racer_dig.hpp"
#endif

namespace Racer {

using Tyra::Color;
using Tyra::Vec4;

namespace {
constexpr float kExU = Terrain::kUnitsPerMetre;
constexpr float kExReach = 2.6F;

Vec4 lerpE(const Vec4& a, const Vec4& b, float t) {
  return Vec4(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
}
float clampE(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace

Vec4 RacerGame::excavDoorPoint() const {
  // Cab door: left side of the house, a step outside the tracks.
  Vec4 p = excav.housePoint(0.35F, 0.0F, -1.75F);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

bool RacerGame::nearExcav() const {
  Vec4 d = excavDoorPoint();
  float dx = playerPos.x - d.x;
  float dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < kExReach * kExReach) return true;
  dx = playerPos.x - excav.x;
  dz = playerPos.z - excav.z;
  return dx * dx + dz * dz < 3.2F * 3.2F;
}

void RacerGame::enterExcav() {
  inExcav = true;
  excav.trackV[0] = excav.trackV[1] = 0.0F;
  excav.swingRate = 0.0F;
  camYaw = excav.yaw + excav.swing;
  camPitch = 0.42F;
  fpYaw = 0.0F;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  // M14: the controls bubble lists every button (drawBubbles).
  helpHold = 0.0F;
}

void RacerGame::exitExcav() {
  playerPos = excavDoorPoint();
  playerVelY = 0.0F;
  playerYaw = excav.yaw + excav.swing;
  camYaw = playerYaw;
  camPitch = 0.42F;
  fpYaw = playerYaw;
  fpPitch = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  inExcav = false;
  excav.trackV[0] = excav.trackV[1] = 0.0F;
  excav.swingRate = 0.0F;
}

void RacerGame::updateInExcav(float dt) {
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  ExcavatorInput in{};
#ifdef RACER_TEST_SPILL
  testSpillInput(dt, &in);
#elif defined(RACER_TEST_EXCAV)
  testExcavInput(dt, &in);
#elif defined(RACER_TEST_DIGDEPTH)
  digTestExcavInput(dt, &in);
#else
  // ISO pattern: left stick swings (left/right) and runs the stick
  // (forward out, back in); right stick runs the boom (forward down, back
  // up) and the bucket (left curls in, right dumps). L1/L2 and R1/R2 drive
  // the left and right track forward/back.
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& r = engine->pad.getRightJoyPad();
  const auto& held = engine->pad.getPressed();
  in.swing = analog(l.h);
  in.stick = -analog(l.v);
  in.boom = analog(r.v);
  in.bucket = -analog(r.h);
  in.trackL = (held.L1 ? 1.0F : 0.0F) - (held.L2 ? 1.0F : 0.0F);
  in.trackR = (held.R1 ? 1.0F : 0.0F) - (held.R2 ? 1.0F : 0.0F);
#endif
#ifdef RACER_TEST_SELFCLIP
  if (scOn) in = scEx;
#endif
  excav.update(dt, in);
  if (excav.relaxHeavy) ground.holdDetail();
#ifdef RACER_LOADER_TEST
  for (int i = 0; i < 4; i++) {
    float m = static_cast<float>(excav.costCyc[i]) * 1000.0F / 294912000.0F;
    if (m > testLoaderMs[i]) testLoaderMs[i] = m;
  }
#endif
}

void RacerGame::updateExcavCamera(float dt) {
  const Excavator& E = excav;
  if (firstPerson) {
    Vec4 eye = E.housePoint(0.55F, 2.35F, -0.65F);
    float yaw = E.yaw + E.swing;
    float pitch = -0.30F;
    float cp = cosf(pitch);
    camPos = eye;
    camLook = Vec4(eye.x + sinf(yaw) * cp * 4.0F, eye.y + sinf(pitch) * 4.0F,
                   eye.z + cosf(yaw) * cp * 4.0F);
    camYaw = yaw;
    return;
  }
#ifdef RACER_TEST_SPILL
  {
    // Side-on to the bucket so the lip and the spill beside it are in frame.
    Vec4 look = E.tipW;
    look.y += 0.35F;
    Vec4 want = look + E.hR * 5.5F + E.hU * 1.6F - E.hF * 2.2F;
    camPos += (want - camPos) * (1.0F - expf(-2.5F * dt));
    camLook = look;
    keepExcavOutOfNearClip();
    return;
  }
#endif
#ifdef RACER_TEST_EXCAV
  {
    if (testCamOverride) {
      camPos = testCamPos;
      camLook = testCamLook;
      return;
    }
    // Off the right rear of the tracks (the spoil goes left), high enough
    // to look down into the trench.
    Vec4 look = lerpE(E.origin, E.tipW, 0.55F);
    look.y += 0.6F;
    Vec4 want = look + E.tR * 9.5F + E.tF * -7.0F;
    want.y = look.y + 8.5F;
    if (!testCamInit) {
      camPos = want;
      testCamInit = true;
    }
    camPos += (want - camPos) * (1.0F - expf(-2.5F * dt));
    camLook = look;
    keepExcavOutOfNearClip();
    return;
  }
#endif
  float facing = E.yaw + E.swing;
  float d = facing - camYaw;
  while (d > 3.14159265F) d -= 6.2831853F;
  while (d < -3.14159265F) d += 6.2831853F;
  camYaw += d * (1.0F - expf(-5.0F * dt));
  const float dist = 15.0F;
  float cy = cosf(camYaw);
  float sy = sinf(camYaw);
  Vec4 target = E.housePoint(0.0F, 1.4F, 0.0F);
  Vec4 desired(target.x - sy * dist, target.y + 6.5F, target.z - cy * dist);
  camPos += (desired - camPos) * (1.0F - expf(-5.0F * dt));
  Vec4 ahead = lerpE(target, E.tipW, 0.5F);
  camLook = Vec4(ahead.x, ahead.y + 0.6F, ahead.z);
  keepExcavOutOfNearClip();
}

// Lines nearer than ~10 units are dropped by Tyra's near clip in third
// person: keep the camera kMinCam from every part of the machine.
void RacerGame::keepExcavOutOfNearClip() {
  const Excavator& E = excav;
  const float kMinCam = 11.5F;
  float r1, y1, r2, y2, rt, yt;
  E.jointsRY(E.q1, E.q2, E.q3, &r1, &y1, &r2, &y2, &rt, &yt);
  Vec4 pts[6] = {E.housePoint(-1.5F, 1.9F, 0.0F), E.housePoint(0.6F, 2.8F, -0.7F),
                 E.planePoint(r1, y1, 0.0F), E.planePoint(r2, y2, 0.0F), E.tipW,
                 E.trackPoint(1.4F, 0.0F, 0.0F)};
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < 6; i++) {
      Vec4 d = camPos - pts[i];
      float len = sqrtf(d.x * d.x + d.y * d.y + d.z * d.z);
      if (len >= kMinCam || len < 1e-3F) continue;
      float k = kMinCam / len;
      camPos = Vec4(pts[i].x + d.x * k, pts[i].y + d.y * k, pts[i].z + d.z * k);
    }
  }
}

void RacerGame::drawExcavator() {
  // M14: a parked machine wholly outside the view cone is skipped.
  if (!inExcav && !machineInView(excav.origin, 15.0F, nullptr)) return;
  const Excavator& E = excav;
#ifndef RACER_EXCAV_WIRE
  // M16: solid model (drawExcavatorSolid); only the door hint stays lines.
  (void)E;
  drawExcavatorSolid();
#else
  Color yellow(250.0F, 186.0F, 30.0F);
  Color dark(90.0F, 86.0F, 104.0F);
  Color track(60.0F, 60.0F, 72.0F);
  Color steel(170.0F, 168.0F, 182.0F);
  Color lipC(255.0F, 120.0F, 60.0F);
  Color snowC(246.0F, 250.0F, 255.0F);
  Color dirtC(150.0F, 110.0F, 70.0F);

  auto box = [&](auto P, float f0, float f1, float u0, float u1, float r0, float r1,
                 const Color& c) {
    Vec4 v[8];
    int n = 0;
    for (int yi = 0; yi < 2; yi++)
      for (int zi = 0; zi < 2; zi++)
        for (int xi = 0; xi < 2; xi++) v[n++] = P(zi ? f1 : f0, yi ? u1 : u0, xi ? r1 : r0);
    static const int e[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3},
                                 {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(v[e[k][0]], v[e[k][1]], c);
  };
  auto TP = [&](float f, float u, float r) { return E.trackPoint(f, u, r); };
  auto HP = [&](float f, float u, float r) { return E.housePoint(f, u, r); };

  // Tracks: side outline (idler and sprocket ends rounded with a chamfer),
  // and grousers along the bottom run that move with the track.
  const float hl = 0.5F * Excavator::kTrackLenM;
  const float hc = 0.5F * Excavator::kContactM;
  const float th = Excavator::kTrackHM;
  for (int s = -1; s <= 1; s += 2) {
    float cx = 0.5F * Excavator::kGaugeM * static_cast<float>(s);
    for (int w = -1; w <= 1; w += 2) {
      float rr = cx + 0.5F * Excavator::kShoeM * static_cast<float>(w);
      Vec4 o[6] = {TP(-hc, 0.0F, rr), TP(hc, 0.0F, rr), TP(hl, 0.35F * th, rr),
                   TP(hl - 0.2F, th, rr), TP(-hl + 0.2F, th, rr), TP(-hl, 0.35F * th, rr)};
      for (int k = 0; k < 6; k++) line(o[k], o[(k + 1) % 6], track);
    }
    float r0 = cx - 0.5F * Excavator::kShoeM, r1 = cx + 0.5F * Excavator::kShoeM;
    line(TP(hl, 0.35F * th, r0), TP(hl, 0.35F * th, r1), track);
    line(TP(-hl, 0.35F * th, r0), TP(-hl, 0.35F * th, r1), track);
    {
      // M15: idler (front) and sprocket (rear) wheels on the outer face,
      // turning with the track, and the bottom rollers between them.
      float ro = cx + 0.5F * Excavator::kShoeM * static_cast<float>(s) * 1.02F;
      const float wr = 0.26F;
      float spin = E.trackPhase[s < 0 ? 0 : 1] / wr;
      for (int e = -1; e <= 1; e += 2) {
        float fc = (hl - 0.30F) * static_cast<float>(e);
        float uc = 0.36F * th;
        Vec4 prev = TP(fc + wr * cosf(spin), uc + wr * sinf(spin), ro);
        for (int k = 1; k <= 6; k++) {
          float a = spin + 1.0471976F * static_cast<float>(k);
          Vec4 p = TP(fc + wr * cosf(a), uc + wr * sinf(a), ro);
          line(prev, p, dark);
          prev = p;
        }
      }
      for (int k = 0; k < 4; k++) {
        float fr = -0.75F + 0.5F * static_cast<float>(k);
        line(TP(fr - 0.08F, 0.10F, ro), TP(fr + 0.08F, 0.10F, ro), dark);
      }
    }
    const float pitchM = 0.22F;
    float ph = E.trackPhase[s < 0 ? 0 : 1];
    float off = ph - floorf(ph / pitchM) * pitchM;
    for (float f = -hc + off; f <= hc; f += pitchM) {
      line(TP(-f, 0.0F, r0), TP(-f, 0.0F, r1), dark);
      line(TP(f, th, r0), TP(f, th, r1), dark);
    }
  }
  // Carbody and swing ring.
  box(TP, -0.6F, 0.6F, 0.45F, Excavator::kRingM, -0.75F, 0.75F, dark);

  // House: deck, engine hood, counterweight, cab (left front).
  box(HP, -1.25F, 0.95F, Excavator::kRingM, 1.75F, -1.1F, 1.1F, yellow);
  box(HP, -1.70F, -1.25F, Excavator::kRingM, 1.80F, -1.05F, 1.05F, yellow);
  box(HP, -0.15F, 0.95F, 1.75F, 2.85F, -1.1F, -0.25F, dark);
  line(HP(0.95F, 2.85F, -1.1F), HP(0.95F, 1.75F, -0.25F), dark);
  line(HP(0.95F, 2.85F, -0.25F), HP(0.95F, 1.75F, -1.1F), dark);
  line(HP(-1.2F, 1.75F, 0.2F), HP(-1.2F, 2.1F, 0.2F), steel);  // exhaust

  // Boom (banana: a knee above the straight pin line), stick and the three
  // cylinders.
  float r1, y1, r2, y2, rt, yt;
  E.jointsRY(E.q1, E.q2, E.q3, &r1, &y1, &r2, &y2, &rt, &yt);
  float bx = r1 - Excavator::kFootR, by = y1 - Excavator::kFootY;
  float nbx = -by / Excavator::kBoomM, nby = bx / Excavator::kBoomM;  // boom normal (up)
  float kr = Excavator::kFootR + bx * 0.45F + nbx * 0.45F;
  float ky = Excavator::kFootY + by * 0.45F + nby * 0.45F;
  for (int s = -1; s <= 1; s += 2) {
    float lat = 0.17F * static_cast<float>(s);
    Vec4 foot = E.planePoint(Excavator::kFootR, Excavator::kFootY, lat);
    Vec4 knee = E.planePoint(kr, ky, lat);
    Vec4 tip = E.planePoint(r1, y1, lat);
    line(foot, knee, yellow);
    line(knee, tip, yellow);
    Vec4 kneeLo = E.planePoint(kr - nbx * 0.3F, ky - nby * 0.3F, lat);
    line(foot, kneeLo, yellow);
    line(kneeLo, tip, yellow);
  }
  line(E.planePoint(kr, ky, -0.17F), E.planePoint(kr, ky, 0.17F), yellow);
  for (int s = -1; s <= 1; s += 2) {
    // M15: twin boom cylinders, house front to the boom's underside, the
    // chrome rod showing more as the boom rises.
    float lat = 0.24F * static_cast<float>(s);
    Vec4 base = E.housePoint(0.95F, 1.05F, lat);
    Vec4 rod = E.planePoint(Excavator::kFootR + bx * 0.40F - nbx * 0.25F,
                            Excavator::kFootY + by * 0.40F - nby * 0.25F, lat);
    line(base, lerpE(base, rod, 0.55F), dark);
    line(lerpE(base, rod, 0.55F), rod, steel);
  }
  // Hoses: house front over the boom knee to the stick cylinder's base.
  line(E.housePoint(0.80F, 1.55F, 0.0F), E.planePoint(kr + nbx * 0.12F, ky + nby * 0.12F, 0.08F), dark);
  // Stick, with its heel past the boom pin, and the stick cylinder from the
  // top of the boom knee to the heel.
  float a2 = E.q1 + E.q2;
  float hr = r1 - 0.45F * cosf(a2), hy = y1 - 0.45F * sinf(a2);
  for (int s = -1; s <= 1; s += 2) {
    float lat = 0.12F * static_cast<float>(s);
    line(E.planePoint(hr, hy, lat), E.planePoint(r2, y2, lat), yellow);
  }
  {
    Vec4 base = E.planePoint(kr + nbx * 0.1F, ky + nby * 0.1F, 0.0F);
    Vec4 rod = E.planePoint(hr, hy, 0.0F);
    line(base, lerpE(base, rod, 0.55F), dark);
    line(lerpE(base, rod, 0.55F), rod, steel);
  }
  {
    // Bucket cylinder along the stick's back to the bucket's link.
    float sr = r1 + 0.35F * cosf(a2) - 0.22F * sinf(a2);
    float sy = y1 + 0.35F * sinf(a2) + 0.22F * cosf(a2);
    Vec4 base = E.planePoint(sr, sy, 0.0F);
    Vec4 link = E.bucketPoint(0.12F, -0.22F, 0.0F);
    line(base, lerpE(base, link, 0.55F), dark);
    line(lerpE(base, link, 0.55F), link, steel);
    line(link, E.planePoint(r2 - 0.3F * cosf(a2), y2 - 0.3F * sinf(a2), 0.0F), steel);
  }

  // Bucket: both side plates, ribs at every profile vertex, the teeth.
  const float hw = Excavator::kBucketHalfWM;
  for (int i = 0; i < Excavator::kProfileN; i++) {
    int j = (i + 1) % Excavator::kProfileN;
    const float* p = Excavator::kProfile[i];
    const float* q = Excavator::kProfile[j];
    if (i != 0) {  // the mouth (pin -> teeth chord) is open
      line(E.bucketPoint(p[0], p[1], -hw), E.bucketPoint(q[0], q[1], -hw), yellow);
      line(E.bucketPoint(p[0], p[1], hw), E.bucketPoint(q[0], q[1], hw), yellow);
    } else {
      line(E.bucketPoint(p[0], p[1], -hw), E.bucketPoint(q[0], q[1], -hw), dark);
      line(E.bucketPoint(p[0], p[1], hw), E.bucketPoint(q[0], q[1], hw), dark);
    }
    line(E.bucketPoint(p[0], p[1], -hw), E.bucketPoint(p[0], p[1], hw), i == 1 ? lipC : yellow);
  }
  for (int k = 0; k < 4; k++) {
    float lat = -hw + 2.0F * hw * (static_cast<float>(k) + 0.5F) / 4.0F;
    line(E.bucketPoint(1.0F, 0.0F, lat), E.bucketPoint(1.12F, -0.03F, lat), lipC);
  }
  // The load: a surface across the mouth, sunk into the bucket when part
  // full, heaped past the chord when over struck.
  float f = E.fill();
  if (f > 0.01F) {
    float fs = f > 1.0F ? 1.0F : f;
    float v = 0.42F * (1.0F - fs) - (f > 1.0F ? (f - 1.0F) * 0.6F : 0.0F);
    bool dirt = E.loadSoilG * 2 > E.loadG;
    const Color& lc = dirt ? dirtC : snowC;
    for (int k = 0; k <= 3; k++) {
      float u = 0.15F + 0.7F * static_cast<float>(k) / 3.0F;
      float vv = v + (0.06F * (k == 1 || k == 2 ? -1.0F : 0.0F)) * (f > 1.0F ? 1.0F : 0.0F);
      line(E.bucketPoint(u, vv, -hw + 0.05F), E.bucketPoint(u, vv, hw - 0.05F), lc);
    }
    for (int k = 0; k < 3; k++) {
      float lat = -hw + 0.05F + (2.0F * hw - 0.1F) * static_cast<float>(k) / 2.0F;
      line(E.bucketPoint(0.15F, v, lat), E.bucketPoint(0.85F, v, lat), lc);
    }
  }

#endif  // RACER_EXCAV_WIRE
  if (!inExcav && !inLoader && !inCar && !atBench && nearExcav()) {
    Vec4 d = excavDoorPoint();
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


#ifndef RACER_EXCAV_WIRE
// ---------------------------------------------------------------------------
// M16/M17 round: the excavator as a solid, smooth-lit low-poly model (Solid
// batches), posed from the same joint state the wireframe used. Chamfered
// boxes (hard panel edges stay hard, bevels blend the two face normals),
// an arc-shaped counterweight, a rounded cab with a domed roof, stadium
// track loops, 6-8 sided cylinders and pins. Lighting per vertex on the EE.
namespace {
inline unsigned cycE() {
  unsigned c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}
// Unit circle points for the few segment counts used (4, 6, 8, 12).
void circ(int n, int i, float* c, float* s) {
  static float tab[4][12][2];
  static bool init = false;
  if (!init) {
    const int ns[4] = {4, 6, 8, 12};
    for (int t = 0; t < 4; t++) {
      for (int k = 0; k < ns[t]; k++) {
        float a = 6.2831853F * static_cast<float>(k) / static_cast<float>(ns[t]);
        tab[t][k][0] = cosf(a);
        tab[t][k][1] = sinf(a);
      }
    }
    init = true;
  }
  int t = n == 4 ? 0 : (n == 6 ? 1 : (n == 8 ? 2 : 3));
  *c = tab[t][i][0];
  *s = tab[t][i][1];
}
// Track loop in the (forward, up) plane: half-ellipse ends round the idler
// and sprocket, flat top and bottom runs. 14 points, normals, arc length.
struct TrackLoop {
  float f[14], u[14], nf[14], nu[14], cum[15];
  bool ok;
};
TrackLoop gLoop = {};
void buildLoop() {
  if (gLoop.ok) return;
  const float hc = 0.5F * Excavator::kContactM, rx = 0.30F, ry = 0.5F * Excavator::kTrackHM;
  for (int k = 0; k < 7; k++) {
    float a = -1.5707963F + 0.5235988F * static_cast<float>(k);
    float c = cosf(a), s = sinf(a);
    float nx = c / rx, ny = s / ry;
    float l = sqrtf(nx * nx + ny * ny);
    gLoop.f[k] = hc + rx * c;
    gLoop.u[k] = ry + ry * s;
    gLoop.nf[k] = nx / l;
    gLoop.nu[k] = ny / l;
    gLoop.f[13 - k] = -gLoop.f[k];
    gLoop.u[13 - k] = gLoop.u[k];
    gLoop.nf[13 - k] = -gLoop.nf[k];
    gLoop.nu[13 - k] = gLoop.nu[k];
  }
  gLoop.cum[0] = 0.0F;
  for (int k = 0; k < 14; k++) {
    int j = (k + 1) % 14;
    float df = gLoop.f[j] - gLoop.f[k], du = gLoop.u[j] - gLoop.u[k];
    gLoop.cum[k + 1] = gLoop.cum[k] + sqrtf(df * df + du * du);
  }
  gLoop.ok = true;
}
}  // namespace

unsigned gSecCyc[10];
unsigned gSecWorst[10];
unsigned long long gSecSum[10];
int gSecFrames = 0;
void RacerGame::drawExcavatorSolid() {
  using namespace Solid;
  unsigned tStart = cycE();
  unsigned tSec = tStart;
  int secN = 0;
#ifdef RACER_TEST_EXCAV  // per-section build timers: test builds only
#define SEC() do { unsigned tn_ = cycE(); gSecCyc[secN] = tn_ - tSec; gSecSum[secN] += gSecCyc[secN]; if (gSecCyc[secN] > gSecWorst[secN]) gSecWorst[secN] = gSecCyc[secN]; secN++; tSec = tn_; } while (0)
#else
#define SEC() do { } while (0)
#endif
  const Excavator& E = excav;
  const bool seatedFp = inExcav && firstPerson;  // camera is inside the cab
  Key key;
  key.add(E.origin); key.add(E.hF); key.add(E.hU); key.add(E.hR); key.add(E.tF); key.add(E.tU); key.add(E.tR);
  key.add(E.q1); key.add(E.q2); key.add(E.q3); key.add(E.trackPhase[0]); key.add(E.trackPhase[1]);
  key.add(E.fill()); key.add(static_cast<float>(E.loadSoilG)); key.add(static_cast<float>(E.loadG));
  key.add(seatedFp ? 1.0F : 0.0F);
  if (!cacheBegin(kCacheExcav, key.v, key.n)) {
  const Color yellow(236.0F, 172.0F, 28.0F);
  const Color yellowD(196.0F, 138.0F, 22.0F);
  const Color dark(70.0F, 68.0F, 78.0F);
  const Color black(34.0F, 34.0F, 40.0F);
  const Color steel(176.0F, 176.0F, 186.0F);
  const Color chrome(222.0F, 226.0F, 236.0F);
  const Color glass(92.0F, 128.0F, 160.0F);
  const Color tint(128.0F, 128.0F, 128.0F);
  const Color snowC(240.0F, 244.0F, 252.0F);
  const Color dirtC(132.0F, 96.0F, 62.0F);

  auto g3 = [](const Vec4& v) { return V3(v.x, v.y, v.z); };
  const V3 hF = g3(E.hF), hU = g3(E.hU), hR = g3(E.hR), tF = g3(E.tF), tU = g3(E.tU), tR = g3(E.tR);
  const V3 org = g3(E.origin);
  const V3 hFk = hF * kExU, hUk = hU * kExU, hRk = hR * kExU, tFk = tF * kExU, tUk = tU * kExU, tRk = tR * kExU;
  auto HP = [&](float f, float u, float r) {
    return V3(org.x + hFk.x * f + hUk.x * u + hRk.x * r, org.y + hFk.y * f + hUk.y * u + hRk.y * r,
              org.z + hFk.z * f + hUk.z * u + hRk.z * r);
  };
  auto TP = [&](float f, float u, float r) {
    return V3(org.x + tFk.x * f + tUk.x * u + tRk.x * r, org.y + tFk.y * f + tUk.y * u + tRk.y * r,
              org.z + tFk.z * f + tUk.z * u + tRk.z * r);
  };
  auto dot = [](const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
  auto cross = [](const V3& a, const V3& b) {
    return V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
  };
  auto unit = [](const V3& v) {
    float l = sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
    if (l < 1e-6F) return V3(0.0F, 1.0F, 0.0F);
    float i = 1.0F / l;
    return V3(v.x * i, v.y * i, v.z * i);
  };

  // Chamfered box in a frame P(f, u, r) with unit axes ax[3] (f, u, r).
  // Each face is flat (hard edge to the next panel), the bevel strips run
  // from one face's normal to the other's, the corners blend three. sides:
  // the four side faces take the worn-paint texture.
  auto cbox = [&](auto P, const V3* ax, const float* lo, const float* hi, float bv, const Color& c,
                  bool sides) {
    auto pt = [&](const float* a) { return P(a[0], a[1], a[2]); };
    for (int k = 0; k < 3; k++) {
      int l = (k + 1) % 3, m = (k + 2) % 3;
      for (int s = 0; s < 2; s++) {
        float a[4][3];
        const float cl[4] = {lo[l] + bv, hi[l] - bv, hi[l] - bv, lo[l] + bv};
        const float cm[4] = {lo[m] + bv, lo[m] + bv, hi[m] - bv, hi[m] - bv};
        V3 p[4];
        for (int i = 0; i < 4; i++) {
          a[i][k] = s ? hi[k] : lo[k];
          a[i][l] = cl[i];
          a[i][m] = cm[i];
          p[i] = pt(a[i]);
        }
        if (sides && k != 1) {
          int h = k == 0 ? 2 : 0;
          float uv[8];
          for (int i = 0; i < 4; i++) {
            uv[i * 2] = (a[i][h] - lo[h]) * 0.6F;
            uv[i * 2 + 1] = (hi[1] - a[i][1]) / (hi[1] - lo[1]) * 0.72F;
          }
          quadUV(Paint, p[0], p[1], p[2], p[3], uv, tint);
        } else {
          quad(Body, p[0], p[1], p[2], p[3], c);
        }
      }
    }
    for (int k = 0; k < 3; k++) {
      for (int l = k + 1; l < 3; l++) {
        int m = 3 - k - l;
        for (int sk = 0; sk < 2; sk++) {
          for (int sl = 0; sl < 2; sl++) {
            float a[4][3];
            V3 p[4], n[4];
            V3 nk = ax[k] * (sk ? 1.0F : -1.0F), nl = ax[l] * (sl ? 1.0F : -1.0F);
            for (int i = 0; i < 4; i++) {
              bool end = i == 1 || i == 2;
              bool onK = i < 2;  // vertices 0,1 on face k; 2,3 on face l
              a[i][m] = end ? hi[m] - bv : lo[m] + bv;
              if (onK) {
                a[i][k] = sk ? hi[k] : lo[k];
                a[i][l] = sl ? hi[l] - bv : lo[l] + bv;
                n[i] = nk;
              } else {
                a[i][l] = sl ? hi[l] : lo[l];
                a[i][k] = sk ? hi[k] - bv : lo[k] + bv;
                n[i] = nl;
              }
              p[i] = pt(a[i]);
            }
            // order: k-side start, k-side end, l-side end, l-side start
            V3 q[4] = {p[0], p[1], p[2], p[3]};
            V3 qn[4] = {n[0], n[1], n[2], n[3]};
            quadN(Body, q, qn, c);
          }
        }
      }
    }
    for (int sx = 0; sx < 2; sx++) {
      for (int sy = 0; sy < 2; sy++) {
        for (int sz = 0; sz < 2; sz++) {
          const int sg[3] = {sx, sy, sz};
          V3 p[3], n[3];
          for (int f = 0; f < 3; f++) {
            float a[3];
            for (int k = 0; k < 3; k++) {
              if (k == f) a[k] = sg[k] ? hi[k] : lo[k];
              else a[k] = sg[k] ? hi[k] - bv : lo[k] + bv;
            }
            p[f] = pt(a);
            n[f] = ax[f] * (sg[f] ? 1.0F : -1.0F);
          }
          triN(Body, p, n, c);
        }
      }
    }
  };

  // Cylinder / prism between world points a and b, n sides, radial normals.
  auto prismS = [&](const V3& a, const V3& b, float rad, int n, const V3& axIn, const Color& c,
                    bool capA, bool capB) {
    V3 d = b - a;
    float dl = sqrtf(dot(d, d));
    if (dl < 1e-4F) return;
    V3 dh = d * (1.0F / dl);
    V3 ax = unit(axIn - dh * dot(axIn, dh));
    V3 w = cross(dh, ax);
    float rr = rad * kExU;
    V3 pa[12], pb[12], nr[12];
    for (int i = 0; i < n; i++) {
      float cc, ss;
      circ(n, i, &cc, &ss);
      nr[i] = ax * cc + w * ss;
      pa[i] = a + nr[i] * rr;
      pb[i] = b + nr[i] * rr;
    }
    for (int i = 0; i < n; i++) {
      int j = (i + 1) % n;
      V3 q[4] = {pa[i], pb[i], pb[j], pa[j]};
      V3 qn[4] = {nr[i], nr[i], nr[j], nr[j]};
      quadN(Body, q, qn, c);
    }
    V3 na = dh * -1.0F;
    for (int i = 0; i < n; i++) {
      int j = (i + 1) % n;
      if (capA) {
        V3 q[3] = {a, pa[i], pa[j]};
        V3 qn[3] = {na, na, na};
        triN(Body, q, qn, c);
      }
      if (capB) {
        V3 q[3] = {b, pb[i], pb[j]};
        V3 qn[3] = {dh, dh, dh};
        triN(Body, q, qn, c);
      }
    }
  };
  auto pin = [&](float r, float y, float halfLat, float rad, const Color& c) {
    prismS(HP(r, y, -halfLat), HP(r, y, halfLat), rad, 6, hU, c, true, true);
  };

  // Blob shadow: a 5x5 grid on the ground under the machine, darkest under
  // the house, fading out at the rim.
  {
    const int G = 5;
    V3 p[G][G];
    Color c[G][G];
    for (int i = 0; i < G; i++) {
      for (int j = 0; j < G; j++) {
        float a = -1.0F + 2.0F * static_cast<float>(i) / (G - 1);
        float b = -1.0F + 2.0F * static_cast<float>(j) / (G - 1);
        V3 q = TP(a * 2.1F, 0.0F, b * 1.75F);
        q.y = Terrain::heightAt(q.x, q.z) + 0.07F;
        p[i][j] = q;
        float rr = a * a + b * b;
        float al = rr >= 1.0F ? 0.0F : 52.0F * (1.0F - rr);
        c[i][j] = Color(10.0F, 8.0F, 20.0F, al);
      }
    }
    for (int i = 0; i + 1 < G; i++) {
      for (int j = 0; j + 1 < G; j++) {
        triRaw(Shadow, p[i][j], p[i + 1][j], p[i + 1][j + 1], c[i][j], c[i + 1][j], c[i + 1][j + 1]);
        triRaw(Shadow, p[i][j], p[i + 1][j + 1], p[i][j + 1], c[i][j], c[i + 1][j + 1], c[i][j + 1]);
      }
    }
  }

  SEC();
  // Tracks: stadium loop (half-circle ends), side plates, a textured shoe
  // band that moves with the track, turning idler / sprocket cylinders and
  // roller bolts.
  buildLoop();
  const float hc = 0.5F * Excavator::kContactM;
  const float ry = 0.5F * Excavator::kTrackHM;
  for (int s = -1; s <= 1; s += 2) {
    float cx = 0.5F * Excavator::kGaugeM * static_cast<float>(s);
    float r0 = cx - 0.5F * Excavator::kShoeM, r1 = cx + 0.5F * Excavator::kShoeM;
    float ph = E.trackPhase[s < 0 ? 0 : 1];
    for (int w = 0; w < 2; w++) {
      float rr = w == 0 ? r0 + 0.02F : r1 - 0.02F;
      V3 ctr = TP(0.0F, ry, rr);
      for (int k = 0; k < 14; k++) {
        int j = (k + 1) % 14;
        tri(Body, ctr, TP(gLoop.f[k] * 0.9F, ry + (gLoop.u[k] - ry) * 0.9F, rr),
            TP(gLoop.f[j] * 0.9F, ry + (gLoop.u[j] - ry) * 0.9F, rr), black);
      }
    }
    for (int k = 0; k < 14; k++) {
      int j = (k + 1) % 14;
      float u0 = (gLoop.cum[k] + ph) / 0.88F, u1 = (gLoop.cum[k + 1] + ph) / 0.88F;
      V3 p[4] = {TP(gLoop.f[k], gLoop.u[k], r0), TP(gLoop.f[j], gLoop.u[j], r0),
                   TP(gLoop.f[j], gLoop.u[j], r1), TP(gLoop.f[k], gLoop.u[k], r1)};
      V3 nk = tF * gLoop.nf[k] + tU * gLoop.nu[k];
      V3 nj = tF * gLoop.nf[j] + tU * gLoop.nu[j];
      V3 n[4] = {nk, nj, nj, nk};
      float uv[8] = {u0, 0.0F, u1, 0.0F, u1, 1.0F, u0, 1.0F};
      quadUVN(Tread, p, n, uv, tint);
    }
    // Idler (front) and sprocket (rear): short 8-sided cylinders on the
    // outer face, spokes alternating light and dark so the turning shows.
    float rin = s > 0 ? r1 : r0;
    float rout = rin + static_cast<float>(s) * 0.08F;
    const float wr = 0.22F;
    float spin = ph / wr;
    float cs = cosf(spin), sn = sinf(spin);
    for (int e = -1; e <= 1; e += 2) {
      float fc = static_cast<float>(e) * hc;
      V3 ctrOut = TP(fc, ry, rout);
      V3 pi[8], po[8], nr[8];
      for (int i = 0; i < 8; i++) {
        float c8, s8;
        circ(8, i, &c8, &s8);
        float c = c8 * cs - s8 * sn, sv = s8 * cs + c8 * sn;
        nr[i] = tF * c + tU * sv;
        pi[i] = TP(fc + wr * c, ry + wr * sv, rin);
        po[i] = TP(fc + wr * c, ry + wr * sv, rout);
      }
      V3 no = tR * static_cast<float>(s);
      for (int i = 0; i < 8; i++) {
        int j = (i + 1) & 7;
        V3 q[4] = {pi[i], po[i], po[j], pi[j]};
        V3 qn[4] = {nr[i], nr[i], nr[j], nr[j]};
        quadN(Body, q, qn, dark);
        V3 t[3] = {ctrOut, po[i], po[j]};
        V3 tn[3] = {no, no, no};
        triN(Body, t, tn, (i & 1) ? dark : steel);
      }
    }
    for (int k = 0; k < 4; k++) {
      float fr = -0.75F + 0.5F * static_cast<float>(k);
      V3 ctr = TP(fr, 0.17F, rin + static_cast<float>(s) * 0.012F);
      for (int q = 0; q < 6; q++) {
        int q2 = (q + 1) % 6;
        float c0, s0, c1, s1;
        circ(6, q, &c0, &s0);
        circ(6, q2, &c1, &s1);
        tri(Body, ctr, TP(fr + 0.09F * c0, 0.17F + 0.09F * s0, rin + static_cast<float>(s) * 0.012F),
            TP(fr + 0.09F * c1, 0.17F + 0.09F * s1, rin + static_cast<float>(s) * 0.012F), dark);
      }
    }
  }

  SEC();
  // Carbody and swing ring.
  {
    const V3 tax[3] = {tF, tU, tR};
    const float lo[3] = {-0.6F, 0.42F, -0.75F}, hi[3] = {0.6F, Excavator::kRingM - 0.08F, 0.75F};
    cbox(TP, tax, lo, hi, 0.05F, dark, false);
  }
  prismS(HP(0.0F, Excavator::kRingM - 0.08F, 0.0F), HP(0.0F, Excavator::kRingM, 0.0F), 0.62F, 8, hF, black,
         false, false);

  SEC();
  // House: deck and engine hood chamfered; the counterweight's rear is a
  // half-ellipse arc (hazard band low, worn paint above, rounded top edge).
  const V3 hax[3] = {hF, hU, hR};
  {
    const float lo[3] = {-1.25F, Excavator::kRingM, -1.1F}, hi[3] = {0.95F, 1.75F, 1.1F};
    cbox(HP, hax, lo, hi, 0.07F, yellow, true);
  }
  {
    const float lo[3] = {-1.20F, 1.75F, 0.05F}, hi[3] = {-0.20F, 2.05F, 1.05F};
    cbox(HP, hax, lo, hi, 0.06F, yellowD, false);
  }
  {
    const int N = 8;
    const float fa = -1.25F, fb = 0.45F, rw = 1.1F, bv = 0.07F;
    const float h0 = Excavator::kRingM, h1 = h0 + 0.50F, h2 = 1.80F - bv, h3 = 1.80F;
    V3 w0[N + 1], w1[N + 1], w2[N + 1], tp[N + 1], wn[N + 1];
    float arc[N + 1];
    float prevF = 0.0F, prevR = 0.0F, acc = 0.0F;
    for (int i = 0; i <= N; i++) {
      float t = -1.5707963F + 3.1415927F * static_cast<float>(i) / static_cast<float>(N);
      float c = cosf(t), sv = sinf(t);
      float f = fa - fb * c, r = rw * sv;
      float nf = -c / fb, nr = sv / rw;
      float nl = sqrtf(nf * nf + nr * nr);
      nf /= nl;
      nr /= nl;
      wn[i] = hF * nf + hR * nr;
      w0[i] = HP(f, h0, r);
      w1[i] = HP(f, h1, r);
      w2[i] = HP(f, h2, r);
      tp[i] = HP(f - nf * bv, h3, r - nr * bv);
      if (i > 0) acc += sqrtf((f - prevF) * (f - prevF) + (r - prevR) * (r - prevR));
      arc[i] = acc * 0.6F;
      prevF = f;
      prevR = r;
    }
    const V3 up = hU;
    for (int i = 0; i < N; i++) {
      int j = i + 1;
      {  // hazard band
        V3 p[4] = {w0[i], w0[j], w1[j], w1[i]};
        V3 n[4] = {wn[i], wn[j], wn[j], wn[i]};
        float uv[8] = {arc[i], 1.0F, arc[j], 1.0F, arc[j], 0.78F, arc[i], 0.78F};  // hazard band, lower half
        quadUVN(Paint, p, n, uv, tint);
      }
      {  // worn panel
        V3 p[4] = {w1[i], w1[j], w2[j], w2[i]};
        V3 n[4] = {wn[i], wn[j], wn[j], wn[i]};
        float uv[8] = {arc[i], 0.72F, arc[j], 0.72F, arc[j], 0.0F, arc[i], 0.0F};
        quadUVN(Paint, p, n, uv, tint);
      }
      {  // rounded top edge
        V3 p[4] = {w2[i], w2[j], tp[j], tp[i]};
        V3 n[4] = {wn[i], wn[j], up, up};
        quadN(Body, p, n, yellow);
      }
      V3 ctr = HP(fa, h3, 0.0F);
      V3 t[3] = {ctr, tp[i], tp[j]};
      V3 tn[3] = {up, up, up};
      triN(Body, t, tn, yellow);
    }
  }

  SEC();
  // Cab: rounded-corner plan, glass panes between yellow pillars, a domed
  // roof. Skipped in the seated first-person view (the camera is inside it
  // and would see its back faces).
  if (!seatedFp) {
    const float cf0 = -0.15F, cf1 = 0.95F, cr0 = -1.10F, cr1 = -0.25F, rc = 0.18F;
    const float cu0 = 1.75F, cu1 = 2.66F, cu2 = 2.74F, cu3 = 2.86F;
    const Color cabC = yellowD;
    float of[16], orr[16], nf[16], nr[16];
    {
      const float cenF[4] = {cf1 - rc, cf1 - rc, cf0 + rc, cf0 + rc};
      const float cenR[4] = {cr0 + rc, cr1 - rc, cr1 - rc, cr0 + rc};
      const float a0[4] = {-1.5707963F, 0.0F, 1.5707963F, 3.1415927F};
      for (int q = 0; q < 4; q++) {
        for (int k = 0; k < 4; k++) {
          float a = a0[q] + 0.5235988F * 3.0F * static_cast<float>(k) / 3.0F;
          int i = q * 4 + k;
          nf[i] = cosf(a);
          nr[i] = sinf(a);
          of[i] = cenF[q] + rc * nf[i];
          orr[i] = cenR[q] + rc * nr[i];
        }
      }
    }
    // (0.5235988 * 3 = a quarter turn: 4 points per corner, 3 segments)
    V3 wallLo[16], wallHi[16], eave[16], cn[16], rn[16];
    for (int i = 0; i < 16; i++) {
      cn[i] = hF * nf[i] + hR * nr[i];
      wallLo[i] = HP(of[i], cu0, orr[i]);
      wallHi[i] = HP(of[i], cu1, orr[i]);
      eave[i] = HP(of[i] - nf[i] * 0.06F, cu2, orr[i] - nr[i] * 0.06F);
      rn[i] = unit(cn[i] * 0.55F + hU * 0.83F);
    }
    for (int i = 0; i < 16; i++) {
      int j = (i + 1) % 16;
      V3 p[4] = {wallLo[i], wallLo[j], wallHi[j], wallHi[i]};
      V3 n[4] = {cn[i], cn[j], cn[j], cn[i]};
      quadN(Body, p, n, cabC);
      V3 e[4] = {wallHi[i], wallHi[j], eave[j], eave[i]};
      V3 en[4] = {cn[i], cn[j], rn[j], rn[i]};
      quadN(Body, e, en, cabC);
      V3 t[3] = {HP(0.5F * (cf0 + cf1), cu3, 0.5F * (cr0 + cr1)), eave[i], eave[j]};
      V3 tn[3] = {hU, rn[i], rn[j]};
      triN(Body, t, tn, cabC);
    }
    // Glass on the flat runs: segment (ia -> ib), t0..t1 of its length.
    auto pane = [&](int ia, int ib, float t0, float t1) {
      float f0 = of[ia] + (of[ib] - of[ia]) * t0, r0 = orr[ia] + (orr[ib] - orr[ia]) * t0;
      float f1 = of[ia] + (of[ib] - of[ia]) * t1, r1 = orr[ia] + (orr[ib] - orr[ia]) * t1;
      const float e = 0.012F;
      float ef = nf[ia] * e, er = nr[ia] * e;
      quad(Body, HP(f0 + ef, 1.98F, r0 + er), HP(f1 + ef, 1.98F, r1 + er), HP(f1 + ef, 2.60F, r1 + er),
           HP(f0 + ef, 2.60F, r0 + er), glass);
    };
    pane(3, 4, 0.12F, 0.88F);    // front
    pane(15, 0, 0.06F, 0.46F);   // door side, two panes with a pillar
    pane(15, 0, 0.54F, 0.94F);
    pane(7, 8, 0.08F, 0.92F);    // right
    pane(11, 12, 0.12F, 0.88F);  // rear
  }
  prismS(HP(-1.0F, 2.05F, 0.75F), HP(-1.0F, 2.45F, 0.75F), 0.06F, 6, hF, black, false, true);  // exhaust

  SEC();
  // Boom: banana, knee above the straight pin line, one bevelled ribbon.
  float r1, y1, r2, y2, rt, yt;
  E.jointsRY(E.q1, E.q2, E.q3, &r1, &y1, &r2, &y2, &rt, &yt);
  float bx = r1 - Excavator::kFootR, by = y1 - Excavator::kFootY;
  float nbx = -by / Excavator::kBoomM, nby = bx / Excavator::kBoomM;
  float kr = Excavator::kFootR + bx * 0.45F + nbx * 0.45F;
  float ky = Excavator::kFootY + by * 0.45F + nby * 0.45F;
  // Ribbon of m cross sections (top and bottom points in the boom plane),
  // half-width w, chamfer bv: caps, bevel strips, smooth-normal wall.
  auto ribbon = [&](const float* tr, const float* ty, const float* br, const float* byy, int m, float w,
                    float bv, const Color& c) {
    const int K = 2 * m;
    float pr[8], py[8];
    for (int i = 0; i < m; i++) {
      pr[i] = tr[i];
      py[i] = ty[i];
      pr[K - 1 - i] = br[i];
      py[K - 1 - i] = byy[i];
    }
    float area = 0.0F;
    for (int k = 0; k < K; k++) {
      int j = (k + 1) % K;
      area += pr[k] * py[j] - pr[j] * py[k];
    }
    float sg = area > 0.0F ? 1.0F : -1.0F;
    float ir[8], iy[8];
    V3 wn[8];
    for (int k = 0; k < K; k++) {
      int p = (k + K - 1) % K, j = (k + 1) % K;
      float dx = pr[j] - pr[p], dy = py[j] - py[p];
      float nx = sg * dy, ny = -sg * dx;
      float l = sqrtf(nx * nx + ny * ny);
      if (l < 1e-6F) l = 1.0F;
      nx /= l;
      ny /= l;
      ir[k] = pr[k] - nx * bv;
      iy[k] = py[k] - ny * bv;
      wn[k] = hF * nx + hU * ny;
    }
    for (int sd = -1; sd <= 1; sd += 2) {
      float lc = static_cast<float>(sd) * w, lw = static_cast<float>(sd) * (w - bv);
      V3 nc = hR * static_cast<float>(sd);
      for (int i = 0; i + 1 < m; i++) {
        quad(Body, HP(ir[i], iy[i], lc), HP(ir[i + 1], iy[i + 1], lc),
             HP(ir[K - 2 - i], iy[K - 2 - i], lc), HP(ir[K - 1 - i], iy[K - 1 - i], lc), c);
      }
      for (int k = 0; k < K; k++) {
        int j = (k + 1) % K;
        V3 p[4] = {HP(pr[k], py[k], lw), HP(pr[j], py[j], lw),
                     HP(ir[j], iy[j], lc), HP(ir[k], iy[k], lc)};
        V3 n[4] = {wn[k], wn[j], nc, nc};
        quadN(Body, p, n, c);
      }
    }
    for (int k = 0; k < K; k++) {
      int j = (k + 1) % K;
      V3 p[4] = {HP(pr[k], py[k], -(w - bv)), HP(pr[j], py[j], -(w - bv)),
                   HP(pr[j], py[j], w - bv), HP(pr[k], py[k], w - bv)};
      V3 n[4] = {wn[k], wn[j], wn[j], wn[k]};
      quadN(Body, p, n, c);
    }
  };
  {
    float fr = Excavator::kFootR, fy = Excavator::kFootY;
    const float tr[3] = {fr + nbx * 0.16F, kr, r1 + nbx * 0.13F};
    const float ty[3] = {fy + nby * 0.16F, ky, y1 + nby * 0.13F};
    const float br[3] = {fr - nbx * 0.16F, kr - nbx * 0.32F, r1 - nbx * 0.13F};
    const float bby[3] = {fy - nby * 0.16F, ky - nby * 0.32F, y1 - nby * 0.13F};
    ribbon(tr, ty, br, bby, 3, 0.17F, 0.045F, yellow);
  }
  // Stick: heel past the boom pin to the bucket pin, tapering.
  float a2 = E.q1 + E.q2;
  float hr = r1 - 0.45F * cosf(a2), hy = y1 - 0.45F * sinf(a2);
  {
    float nx = -sinf(a2), ny = cosf(a2);
    const float tr[2] = {hr + nx * 0.17F, r2 + nx * 0.10F};
    const float ty[2] = {hy + ny * 0.17F, y2 + ny * 0.10F};
    const float br[2] = {hr - nx * 0.17F, r2 - nx * 0.10F};
    const float bby[2] = {hy - ny * 0.17F, y2 - ny * 0.10F};
    ribbon(tr, ty, br, bby, 2, 0.13F, 0.04F, yellow);
  }
  SEC();
  // Cylinders (selfclip rig, racer_rigs.hpp): an 8-sided barrel of fixed
  // length and a 6-sided chrome rod sliding out of it, on the pin-to-pin line.
  auto cyl = [&](const V3& base, const V3& end, float rad, float barrelM) {
    V3 d = end - base;
    float L = sqrtf(dot(d, d));
    if (L < 1e-4F) return;
    V3 u = d * (1.0F / L);
    float bl = barrelM * kExU;
    if (bl > L - 0.06F * kExU) bl = L - 0.06F * kExU;
    if (bl < 0.35F * L) bl = 0.35F * L;
    V3 mid = base + u * bl;
    prismS(base, mid, rad, 8, hR, yellowD, true, true);
    prismS(base + u * (bl * 0.9F), end, rad * 0.5F, 6, hR, chrome, false, true);
  };
  {
    using namespace Rig::Excav;
    float rr = Excavator::kFootR + bx * kBoomCylT + nbx * kBoomCylN;
    float ry = Excavator::kFootY + by * kBoomCylT + nby * kBoomCylN;
    for (int s = -1; s <= 1; s += 2) {
      float lat = kBoomCylLat * static_cast<float>(s);
      cyl(HP(kBoomCylBaseR, kBoomCylBaseY, lat), HP(rr, ry, lat), 0.085F, kBoomCylBarrel);
    }
    // Cross pin through the boom carrying both rod eyes.
    pin(rr, ry, kBoomCylLat + 0.05F, 0.05F, steel);
    // Stick cylinder: lug on the boom knee's top -> stick heel.
    float sbr = kr + nbx * kStickCylBaseN, sby = ky + nby * kStickCylBaseN;
    pin(sbr, sby, 0.10F, 0.06F, steel);
    cyl(HP(sbr, sby, 0.0F), HP(hr, hy, 0.0F), 0.08F, kStickCylBarrel);
  }

  SEC();
  // Bucket frame: same mapping as Excavator::bucketPoint, without its trig.
  float a3 = E.q1 + E.q2 + E.q3;
  float bc = cosf(a3), bs = sinf(a3);
  auto bk = [&](float u, float v, float lat) {
    return HP(r2 + u * bc - v * bs, y2 + u * bs + v * bc, lat);
  };
  {
    using namespace Rig::Excav;
    // Bucket cylinder: stick back -> H; side links stick -> H; H-link H ->
    // the bucket's link pin. H solves the four-bar, so every pin stays put.
    float c2 = cosf(a2), s2 = sinf(a2);
    float snx = -s2, sny = c2;  // stick's back normal
    float sr = r1 + kBucketCylT * c2 + kBucketCylN * snx;
    float sy = y1 + kBucketCylT * s2 + kBucketCylN * sny;
    float kr2 = r2 - kSideLinkBack * c2, ky2 = y2 - kSideLinkBack * s2;
    float lr = r2 + kLinkPinU * bc - kLinkPinV * bs, ly = y2 + kLinkPinU * bs + kLinkPinV * bc;
    float hx, hy2;
    Rig::linkJoint(kr2, ky2, kSideLinkM, lr, ly, kHLinkM, snx, sny, &hx, &hy2);
    pin(sr, sy, 0.10F, 0.055F, steel);
    cyl(HP(sr, sy, 0.0F), HP(hx, hy2, 0.0F), 0.07F, kBucketCylBarrel);
    for (int s = -1; s <= 1; s += 2) {
      float o = 0.11F * static_cast<float>(s);
      prismS(HP(kr2, ky2, o), HP(hx, hy2, o), 0.03F, 4, hU, steel, false, false);  // side links
      prismS(HP(hx, hy2, o * 0.7F), HP(lr, ly, o * 0.7F), 0.035F, 4, hU, steel, false, false);  // H-link
    }
    pin(kr2, ky2, 0.14F, 0.04F, steel);
    pin(hx, hy2, 0.14F, 0.04F, steel);
  }
  // Pins: boom foot, boom/stick, stick/bucket, bucket link.
  pin(Excavator::kFootR, Excavator::kFootY, 0.30F, 0.085F, steel);
  pin(r1, y1, 0.26F, 0.075F, steel);
  pin(r2, y2, 0.34F, 0.07F, steel);
  {
    float lr = r2 + 0.12F * bc + 0.22F * bs, ly = y2 + 0.12F * bs - 0.22F * bc;
    pin(lr, ly, 0.14F, 0.045F, steel);
  }

  SEC();
  // Bucket: side plates, shell with averaged normals, cutting edge, teeth.
  const float hw = Excavator::kBucketHalfWM;
  {
    constexpr int PN = Excavator::kProfileN;
    V3 L[PN], R[PN], PNw[PN];
    for (int i = 0; i < PN; i++) {
      L[i] = bk(Excavator::kProfile[i][0], Excavator::kProfile[i][1], -hw);
      R[i] = bk(Excavator::kProfile[i][0], Excavator::kProfile[i][1], hw);
    }
    // Outward profile normals (CCW profile: edge (dx, dy) -> (dy, -dx)),
    // averaged at shared vertices; the cutting-edge corner and the pin keep
    // their one shell edge.
    float en[PN][2];
    for (int i = 0; i < PN; i++) {
      int j = (i + 1) % PN;
      float dx = Excavator::kProfile[j][0] - Excavator::kProfile[i][0];
      float dy = Excavator::kProfile[j][1] - Excavator::kProfile[i][1];
      float l = sqrtf(dx * dx + dy * dy);
      en[i][0] = dy / l;
      en[i][1] = -dx / l;
    }
    for (int i = 0; i < PN; i++) {
      int pe = (i + PN - 1) % PN;
      float nu = en[i][0], nv = en[i][1];
      if (i != 1 && i != 0) {
        nu += en[pe][0];
        nv += en[pe][1];
      } else if (i == 1) {
        // teeth corner: just the first shell edge
      } else {
        nu = en[pe][0];
        nv = en[pe][1];
      }
      float l = sqrtf(nu * nu + nv * nv);
      nu /= l;
      nv /= l;
      PNw[i] = unit(hF * (nu * bc - nv * bs) + hU * (nu * bs + nv * bc));
    }
    for (int i = 1; i + 1 < PN; i++) {
      tri(Body, L[0], L[i], L[i + 1], yellow);
      tri(Body, R[0], R[i], R[i + 1], yellow);
    }
    for (int i = 1; i < PN; i++) {
      int j = (i + 1) % PN;
      V3 p[4] = {L[i], L[j], R[j], R[i]};
      V3 n[4] = {PNw[i], PNw[j], PNw[j], PNw[i]};
      quadN(Body, p, n, i == 1 ? dark : yellowD);
    }
    for (int k = 0; k < 4; k++) {
      float lat = -hw + 2.0F * hw * (static_cast<float>(k) + 0.5F) / 4.0F;
      V3 tip = bk(1.13F, -0.03F, lat);
      tri(Body, bk(0.98F, 0.0F, lat - 0.05F), bk(0.98F, 0.0F, lat + 0.05F), tip, steel);
      tri(Body, bk(0.98F, 0.06F, lat), bk(0.98F, 0.0F, lat - 0.05F), tip, steel);
      tri(Body, bk(0.98F, 0.06F, lat), bk(0.98F, 0.0F, lat + 0.05F), tip, steel);
    }
    // The load: a surface across the mouth, heaped past the chord when full.
    float f = E.fill();
    if (f > 0.01F) {
      float fs = f > 1.0F ? 1.0F : f;
      float v = 0.42F * (1.0F - fs) - (f > 1.0F ? (f - 1.0F) * 0.6F : 0.0F);
      bool dirt = E.loadSoilG * 2 > E.loadG;
      const Color& lc = dirt ? dirtC : snowC;
      V3 a = bk(0.12F, v + 0.02F, -hw + 0.03F), b = bk(0.88F, v + 0.02F, -hw + 0.03F);
      V3 c = bk(0.88F, v + 0.02F, hw - 0.03F), d = bk(0.12F, v + 0.02F, hw - 0.03F);
      if (f > 1.0F) {
        V3 m0 = bk(0.5F, v - 0.12F, -hw + 0.1F), m1 = bk(0.5F, v - 0.12F, hw - 0.1F);
        quad(Body, a, m0, m1, d, lc);
        quad(Body, m0, b, c, m1, lc);
      } else {
        quad(Body, a, b, c, d, lc);
      }
    }
  }
  cacheEnd(kCacheExcav);
  }
  SEC();
  gSecFrames++;
  addBuildCycles(cycE() - tStart);
}
#endif

#ifdef RACER_TEST_EXCAV
// ---------------------------------------------------------------------------
// RACER_TEST_EXCAV: an operator script digs a 10 m trench 1.2 m deep along
// the machine's heading (snow first, then dirt), spoils to the left, backs
// up between stations, and tunnels under two 0.9 m dirt bridges left in the
// trench: one in native loose soil, one under an old haul road whose top
// 0.25 m of soil is compacted. Mass books, fill per pass, stalls and frame
// times go to the console.
namespace {
constexpr float kTrenchLenM = 10.0F;
constexpr float kTrenchDepthM = 1.20F;
constexpr float kTunStrokeM = 0.25F;  // longest cut of one tunnel stroke
constexpr float kTunnelHM = 0.40F;  // tunnel chord height above the floor: stays under a 0.2 m lintel
constexpr float kRFar = 5.0F, kRNear = 2.4F;
#ifndef RACER_EXCAV_STATIONS
#define RACER_EXCAV_STATIONS 4
#endif
constexpr int kStations = RACER_EXCAV_STATIONS;
#ifndef RACER_EXCAV_FIRST
#define RACER_EXCAV_FIRST 0
#endif
constexpr int kFirstStation = RACER_EXCAV_FIRST;  // test variant: start further back
#ifndef RACER_EXCAV_DIG_FROM
#define RACER_EXCAV_DIG_FROM 0
#endif
constexpr int kDigFrom = RACER_EXCAV_DIG_FROM;  // test variant: drive past earlier stations
const float kStationT[4] = {5.0F, 7.5F, 10.0F, 12.5F};  // machine centre, trench metres
// Bridges: trench metres [t0, t1], compacted road or not.
const float kBridgeT[2][2] = {{3.6F, 4.2F}, {6.1F, 6.7F}};
constexpr float kSpoilSwing = -1.25F;  // rad, to the left
constexpr float kDragA3 = -2.20F;      // bucket chord while dragging
constexpr float kTunnelA3 = -3.14159265F + 0.20F;
// Next to a bridge's near face the bucket digs steeper (chord nearly
// vertical) and starts this far from the face, so its shell never reaches
// over the bridge.
constexpr float kSteepA3 = -1.75F;
constexpr float kDirtLayerM = 0.35F;  // depth of one dirt cut
constexpr float kSnowLaneM = 0.60F;   // snow side lanes, either side of the trench line
constexpr float kFaceClear = 0.62F;
}  // namespace

// World point at trench metre t on the centre line.
Vec4 RacerGame::exTrenchPoint(float t) const {
  return Vec4(exFarX - exAxisX * t * kExU, 0.0F, exFarZ - exAxisZ * t * kExU);
}

// Boom-plane height (metres above the bottom of the tracks) of a world y.
float RacerGame::exPlaneY(float wy) const { return (wy - excav.origin.y) / kExU; }

int RacerGame::exSample(float t) const {
  int i = static_cast<int>(t / 0.1F + 0.5F);
  return i < 0 ? 0 : (i > kExSamples - 1 ? kExSamples - 1 : i);
}

bool RacerGame::exInBridge(float t, float margin) const {
  for (int b = 0; b < 2; b++) {
    if (t > kBridgeT[b][0] - margin && t < kBridgeT[b][1] + margin) return true;
  }
  return false;
}

// Steer the joints toward the pose that puts the teeth at (r, y) with the
// chord at a3, and the house toward swingT. Returns the tip error (m).
float RacerGame::exOperate(float r, float y, float a3, float swingT, ExcavatorInput* in) {
  float t1, t2, t3;
  excav.solveIK(r, y, a3, &t1, &t2, &t3);
  return exJoints(t1, t2, t3, swingT, in, r, y);
}

float RacerGame::exJoints(float t1, float t2, float t3, float swingT, ExcavatorInput* in, float r,
                          float y) {
  const float k = 5.0F;
  in->boom = clampE((t1 - excav.q1) * k, -1.0F, 1.0F);
  in->stick = clampE((t2 - excav.q2) * k, -1.0F, 1.0F);
  in->bucket = clampE(-(t3 - excav.q3) * k, -1.0F, 1.0F);
  // M15: the house coasts on its brake, so the operator feathers the lever
  // to the speed it can still stop from (80% of the brake) at the target.
  float se = swingT - excav.swing;
  float vStop = sqrtf(2.0F * 0.8F * excav.swingBrakeAcc() * fabsf(se));
  if (vStop > 3.0F * fabsf(se)) vStop = 3.0F * fabsf(se);
  in->swing = clampE((se < 0.0F ? -vStop : vStop) / Excavator::kSwingMaxR, -1.0F, 1.0F);
  if (fabsf(se) > 0.25F) {
    // Swinging a long way: keep the attachment where it is meanwhile.
  }
  float dr = excav.tipR() - r, dy = excav.tipY() - y;
  return sqrtf(dr * dr + dy * dy);
}

void RacerGame::exPhase(int p, const char* name) {
  exStep = p;
  exStepClock = 0.0F;
  testPhase = p;
  testPhaseClock = 0.0F;
  say(name);
  printf("EXCAV step %d %s t=%.2f\n", p, name, scoopClock);
}

long long RacerGame::exSoilBoxG() {
  long long g = 0;
  for (int iz = exBox[1]; iz <= exBox[3]; iz++) {
    for (int ix = exBox[0]; ix <= exBox[2]; ix++) {
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      for (int s = 0; s < c.n; s++) {
        if (c.s[s].mat == Terrain::MatSoil) g += c.s[s].massG;
      }
    }
  }
  return g;
}

void RacerGame::testExcavReport(const char* tag, bool books) {
  testHashReport(tag);
  testSkipNext = true;
  long long now = Terrain::snowMassNowG();
  long long base = Terrain::snowMassBaseG();
  long long bucket = excav.loadG - excav.loadSoilG;
  long long err = now + bucket - base + Terrain::lostG();
  float avgMs = testFrames > 0 ? testFrameMsSum / static_cast<float>(testFrames) : 0.0F;
  float cpuMs = testFrames > 0 ? testCpuMsSum / static_cast<float>(testFrames) : 0.0F;
  printf("MASS %s t=%.2f ground=%lldg bucket=%lldg base=%lldg err=%lldg cut=%lldg dumped=%lldg lost=%dg "
         "fill=%.0f%% chunks=%d refused=%d sync=%d frame avg=%.2fms max=%.2fms (%.1f fps) cpu avg=%.2fms "
         "max=%.2fms over %d frames (+%d report frames not timed)\n",
         tag, scoopClock, now, bucket, base, err, excav.cutTotalG, excav.dumpedTotalG, Terrain::lostG(),
         excav.fill() * 100.0F, Terrain::chunksInUse(), Terrain::refusedEdits(), Terrain::syncFills(), avgMs,
         testFrameMsMax, avgMs > 0.0F ? 1000.0F / avgMs : 0.0F, cpuMs, testCpuMsMax, testFrames,
         testSkippedFrames);
  {
    float k = 1000.0F / 294912000.0F;
    const unsigned int* w = testCostWorst;
    printf("COST %s worst-cpu frame ms: upd=%.2f excav=%.2f service=%.2f misc=%.2f ground=%.2f "
           "world=%.2f edits=%.2f draw=%.2f flush=%.2f (cubes=%.2f car=%.2f machines=%.2f) | excav max ms: hyd %.2f "
           "pose+tracks %.2f cut/dump %.2f slump %.2f\n",
           tag, w[0] * k, w[1] * k, w[2] * k, w[3] * k, w[4] * k, w[5] * k, w[6] * k, w[7] * k, w[8] * k,
           w[9] * k, w[10] * k, w[11] * k, testLoaderMs[0], testLoaderMs[1], testLoaderMs[2],
           testLoaderMs[3]);
    for (int i = 0; i < kCostN; i++) testCostWorst[i] = 0;
    for (int i = 0; i < 4; i++) testLoaderMs[i] = 0.0F;
  }
#ifndef RACER_EXCAV_WIRE
  printf("EXM16s %s sections MEAN us: shadow %.0f tracks %.0f carbody %.0f house %.0f cab %.0f boomstick %.0f cyl %.0f pins %.0f bucket %.0f\n", tag,
         static_cast<float>(gSecSum[0]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[1]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[2]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[3]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[4]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)),
         static_cast<float>(gSecSum[5]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[6]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[7]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)), static_cast<float>(gSecSum[8]) / (295.0F * static_cast<float>(gSecFrames > 0 ? gSecFrames : 1)));
  for (int i = 0; i < 10; i++) { gSecWorst[i] = 0; gSecSum[i] = 0; }
  gSecFrames = 0;
  printf("EXM16 %s solid: %d tris last frame, build+send worst %.3f ms this window\n", tag, Solid::lastTris(),
         static_cast<float>(Solid::takeWorstCycles()) * 1000.0F / 294912000.0F);
#endif
  printf("EXM15 %s spilled %lld g, power %.1f kW%s, swing inertia %.0f kg m2 (brake %.2f rad/s2), load tilt %.4f rad, "
         "house rock %.4f rad, spools %.2f %.2f %.2f\n",
         tag, excav.spilledTotalG, excav.powerW * 1e-3F, excav.powerLimited ? " LIMITED" : "", excav.swingInertia,
         excav.swingBrakeAcc(), excav.loadTilt, excav.swingWob, excav.spoolCur[0], excav.spoolCur[1],
         excav.spoolCur[2]);
  printf("EXHYD %s boom %.0f stick %.0f bucket %.0f bar%s%s%s, pump %.0f L/min, relief %.0f L/min, dig %.1f kN, "
         "oil %.1f C (%.0f cSt), heat %.1f kW | q %.2f %.2f %.2f swing %.2f tip r %.2f y %.2f m\n",
         tag, excav.cylP[0] * 1e-5F, excav.cylP[1] * 1e-5F, excav.cylP[2] * 1e-5F,
         excav.stalled[0] ? " BOOM STALL" : "", excav.stalled[1] ? " STICK STALL" : "",
         excav.stalled[2] ? " BUCKET STALL" : "", excav.pumpLmin, excav.reliefLmin, excav.digResistN * 1e-3F,
         excav.oilC, excav.viscCst, excav.heatW * 1e-3F, excav.q1, excav.q2, excav.q3, excav.swing,
         excav.tipR(), excav.tipY());
  if (books) {
    long long soil = exSoilBoxG() + excav.loadSoilG;
    printf("DIRT books %s (work box + bucket) %lld -> %lld g (err %lldg)\n", tag, exSoil0, soil, soil - exSoil0);
  }
  testRemeshSum = 0;
  testQuadsMax = 0;
  testFrameMsSum = 0.0F;
  testFrameMsMax = 0.0F;
  testCpuMsSum = 0.0F;
  testCpuMsMax = 0.0F;
  testFrames = 0;
}

// Sets up the site: the trench line ahead of the machine, the old haul
// road across it (top 0.25 m of soil compacted to 1750 kg/m^3), the
// original surfaces along the line, and the work box for the dirt books.
void RacerGame::testExcavSetup() {
  testSkipNext = true;  // test setup (site edits and a full books scan), not a game frame
  exAxisX = sinf(excav.yaw);
  exAxisZ = cosf(excav.yaw);
  exFarX = excav.x + exAxisX * kStationT[kFirstStation] * kExU;
  exFarZ = excav.z + exAxisZ * kStationT[kFirstStation] * kExU;
  Terrain::setSimCenter(exTrenchPoint(5.0F).x, exTrenchPoint(5.0F).z);
  // Work box: the trench, the spoil side (left, ~5 m) and the tracks.
  float xs[4], zs[4];
  Vec4 left(-exAxisZ, 0.0F, exAxisX);  // left of the heading
  Vec4 a = exTrenchPoint(-3.0F), b = exTrenchPoint(kStationT[kStations - 1] + 3.0F);
  xs[0] = a.x + left.x * 9.0F * kExU;
  zs[0] = a.z + left.z * 9.0F * kExU;
  xs[1] = a.x - left.x * 9.0F * kExU;
  zs[1] = a.z - left.z * 9.0F * kExU;
  xs[2] = b.x + left.x * 9.0F * kExU;
  zs[2] = b.z + left.z * 9.0F * kExU;
  xs[3] = b.x - left.x * 9.0F * kExU;
  zs[3] = b.z - left.z * 9.0F * kExU;
  float x0 = xs[0], x1 = xs[0], z0 = zs[0], z1 = zs[0];
  for (int i = 1; i < 4; i++) {
    if (xs[i] < x0) x0 = xs[i];
    if (xs[i] > x1) x1 = xs[i];
    if (zs[i] < z0) z0 = zs[i];
    if (zs[i] > z1) z1 = zs[i];
  }
  exBox[0] = Terrain::cellOf(x0);
  exBox[1] = Terrain::cellOf(z0);
  exBox[2] = Terrain::cellOf(x1);
  exBox[3] = Terrain::cellOf(z1);
  // Haul road: 5 m wide across the trench at bridge 2, compacted soil top.
  int roadCells = 0;
  for (float t = kBridgeT[1][0] - 0.1F; t <= kBridgeT[1][1] + 0.1F; t += 0.05F) {
    Vec4 c = exTrenchPoint(t);
    for (float w = -2.5F; w <= 2.5F; w += 0.05F) {
      int ix = Terrain::cellOf(c.x + left.x * w * kExU);
      int iz = Terrain::cellOf(c.z + left.z * w * kExU);
      Terrain::Column col;
      Terrain::columnAt(ix, iz, &col);
      if (col.n == 3) roadCells += Terrain::compactSoilLayer(ix, iz, 0.25F * kExU, 1750) > 0 ? 1 : 0;
    }
  }
  for (int i = 0; i < kExSamples; i++) {
    Vec4 p = exTrenchPoint(0.1F * static_cast<float>(i));
    exTop0[i] = Terrain::heightAt(p.x, p.z);
    exSolid0[i] = Terrain::solidTopAt(p.x, p.z);
  }
  exSoil0 = exSoilBoxG();
  printf("EXCAV site: trench %.1f m along (%.2f,%.2f) from (%.2f,%.2f), depth %.2f m; road compacted over %d cells; "
         "work box %d..%d x %d..%d cells, dirt %lld g; bucket struck %.3f m3 heaped %.3f m3; stations %d\n",
         kTrenchLenM, exAxisX, exAxisZ, exFarX, exFarZ, kTrenchDepthM, roadCells, exBox[0], exBox[2], exBox[1],
         exBox[3], exSoil0, excav.struckCapacityM3(), excav.heapedCapacityM3(), kStations);
}

// Current state of the trench along a segment: the most snow left on the
// centre line, and the most dirt left above the floor.
void RacerGame::exSegmentLeft(float t0, float t1, float* snowM, float* dirtM) {
  *snowM = 0.0F;
  *dirtM = 0.0F;
  for (float t = t0 + 0.05F; t <= t1 - 0.05F; t += 0.1F) {
    if (t < 0.0F || t > kTrenchLenM) continue;
    Vec4 p = exTrenchPoint(t);
    float top = Terrain::heightAt(p.x, p.z);
    float solid = Terrain::solidTopAt(p.x, p.z);
    float floorY = exTop0[exSample(t)] - kTrenchDepthM * kExU;
    float sn = (top - solid) / kExU;
    float dr = (solid - floorY) / kExU;
    if (sn > *snowM) *snowM = sn;
    if (dr > *dirtM) *dirtM = dr;
  }
}

void RacerGame::exPassReport() {
  float snowKg = static_cast<float>(exPassLoadG - exPassSoilG) * 0.001F;
  float dirtKg = static_cast<float>(exPassSoilG) * 0.001F;
  float dens = exPassM3 > 1e-4F ? static_cast<float>(exPassLoadG) / (exPassM3 * 1000.0F) : 0.0F;
  const char* kind = exKind == 0 ? "SNOW" : (exKind == 1 ? "DIRT" : "TUNNEL");
  printf("PASS %d station %d %s [%.2f..%.2f m] fill %.0f%% (%.3f m3): snow %.1f kg, dirt %.1f kg, %.0f kg/m^3; "
         "stalls %d, peak dig %.1f kN, drag %.2f s, bite %.2f m below the start\n",
         exPassN, exStation + 1, kind, exSegT0, exSegT1, 100.0F * exPassM3 / excav.struckCapacityM3(),
         exPassM3, snowKg, dirtKg, dens, exStalls, exPeakDig * 1e-3F, exDragT, exBiteM);
  if (exKind == 2) {
    printf("TUNNEL lane %d stroke %d: cut %.2f..%.2f m, teeth reached %.2f m\n", exTunnelK, exTunnelRep, exTunStartT,
           exTunEndT, exTunnelReach);
  }
  exPassN++;
  exFillSum[exKind] += exPassM3 / excav.struckCapacityM3();
  exFillN[exKind]++;
  exSegLastKind = exKind;
  exSegLastFill = exPassM3 / excav.struckCapacityM3();
  if (exKind == 1) exSegLowDirt = exSegLastFill < 0.20F ? exSegLowDirt + 1 : 0;
}

// Single-cell spikes left on the ground in the work box: a column's top
// above the highest of its four neighbours (a pour that never spread).
void RacerGame::exSpikeReport() {
  int n03 = 0, n015 = 0, worstX = 0, worstZ = 0;
  float worst = 0.0F, maxStep = 0.0F;
  for (int iz = exBox[1] + 1; iz < exBox[3]; iz++) {
    for (int ix = exBox[0] + 1; ix < exBox[2]; ix++) {
      Terrain::Column c;
      Terrain::columnAt(ix, iz, &c);
      if (c.n == 0) continue;
      float top = c.s[c.n - 1].top;
      float nb = -1e9F, lo = 1e9F;
      const int dx[4] = {1, -1, 0, 0}, dz[4] = {0, 0, 1, -1};
      for (int k = 0; k < 4; k++) {
        Terrain::Column o;
        Terrain::columnAt(ix + dx[k], iz + dz[k], &o);
        float t = o.n ? o.s[o.n - 1].top : 0.0F;
        if (t > nb) nb = t;
        if (t < lo) lo = t;
      }
      float sp = (top - nb) / kExU;
      if (sp > 0.15F) n015++;
      if (sp > 0.30F) n03++;
      if (sp > worst) {
        worst = sp;
        worstX = ix;
        worstZ = iz;
      }
      if ((top - lo) / kExU > maxStep) maxStep = (top - lo) / kExU;
    }
  }
  Terrain::Column w;
  Terrain::columnAt(worstX, worstZ, &w);
  printf("SPIKES in the work box: %d cells over 0.15 m above all four neighbours, %d over 0.30 m; worst %.2f m at "
         "cell %d,%d (%d spans, top %s); steepest cell step %.2f m\n",
         n015, n03, worst, worstX, worstZ, w.n,
         w.n ? (w.s[w.n - 1].mat == 2 ? "snow" : (w.s[w.n - 1].mat == 1 ? "soil" : "rock")) : "-", maxStep);
}

// Roofed cells (a gap under solid) in a bridge's box.
int RacerGame::exRoofCells(int b, int* tunnelCells) {
  Vec4 left(-exAxisZ, 0.0F, exAxisX);
  int roof = 0, tun = 0;
  for (float t = kBridgeT[b][0] + 0.05F; t < kBridgeT[b][1]; t += 0.1F) {
    Vec4 c = exTrenchPoint(t);
    for (float w = -0.85F; w <= 0.85F; w += 0.1F) {
      int ix = Terrain::cellOf(c.x + left.x * w * kExU);
      int iz = Terrain::cellOf(c.z + left.z * w * kExU);
      Terrain::Column col;
      Terrain::columnAt(ix, iz, &col);
      float floorY = exTop0[exSample(t)] - kTrenchDepthM * kExU;
      // Cut down to the tunnel floor at the bottom of the column?
      bool gap = false;
      for (int s = 1; s < col.n; s++) {
        if (col.s[s].bot > col.s[s - 1].top + 0.01F) gap = true;
      }
      if (gap) roof++;
      // Tunnel cut here: no solid in the lower part of the tunnel band.
      bool open = true;
      for (int s = 0; s < col.n; s++) {
        const Terrain::Span& sp = col.s[s];
        if (sp.top > floorY + 0.10F * kExU && sp.bot < floorY + 0.35F * kExU) open = false;
      }
      if (open) tun++;
    }
  }
  if (tunnelCells) *tunnelCells = tun;
  return roof;
}

void RacerGame::exBridgeReport(int b, const char* when) {
  testSkipNext = true;
  int tun = 0;
  int roof = exRoofCells(b, &tun);
  // Roof makeup at the bridge middle.
  Vec4 c = exTrenchPoint(0.5F * (kBridgeT[b][0] + kBridgeT[b][1]));
  Terrain::Column col;
  Terrain::columnAt(Terrain::cellOf(c.x), Terrain::cellOf(c.z), &col);
  char make[160];
  int n = 0;
  make[0] = '\0';
  for (int s = 0; s < col.n && n < 140; s++) {
    const Terrain::Span& sp = col.s[s];
    n += snprintf(make + n, sizeof(make) - n, "%s%s %.2fm %dkg/m3%s", s ? " | " : "",
                  sp.mat == 0 ? "rock" : (sp.mat == 1 ? "soil" : "snow"), (sp.top - sp.bot) / kExU, sp.dens,
                  (sp.flags & 2) ? " compacted" : "");
  }
  // The middle's top against the original: a caved roof drops into the
  // tunnel and fills it (so no open tunnel cells either).
  int mi = exSample(0.5F * (kBridgeT[b][0] + kBridgeT[b][1]));
  float drop = (exTop0[mi] - Terrain::heightAt(c.x, c.z)) / kExU;
  float dugKg = static_cast<float>(exTunnelSoilG[b]) * 0.001F;
  // Along the centre line, face to face: is there a clear opening in the
  // design tunnel band [floor, floor + kTunnelHM]? A cell is through if a
  // free interval overlaps that band and is either open to the sky (a
  // portal: the roof was dug off at a face) or a gap under a remaining
  // roof. The 0.01 m cut is the same span-gap used before; a column that
  // is solid through the band is a plug, not through. This replaced an
  // earlier test that required a structural span-gap in every cell, which
  // scored open portals as "not through".
  int thru = 0, cells = 0;
  float gapSum = 0.0F;
  for (float t = kBridgeT[b][0] + 0.05F; t < kBridgeT[b][1]; t += 0.1F) {
    Vec4 p = exTrenchPoint(t);
    int ix = Terrain::cellOf(p.x), iz = Terrain::cellOf(p.z);
    Terrain::Column cc;
    Terrain::columnAt(ix, iz, &cc);
    cells++;
    float floorY = exTop0[exSample(t)] - kTrenchDepthM * kExU;
    // 0 = plug, 1 = gap under a roof, 2 = portal (open to the sky)
    int kind = 0;
    float openA = 0.0F, openB = 0.0F, openH = 0.0F;
    auto consider = [&](float a, float b, bool sky) {
      if (b <= 0.01F || a >= kTunnelHM - 0.01F) return;
      float h = b - a;
      if (h <= 0.01F) return;
      if (sky) {
        kind = 2;
        openA = a;
        openB = b;
        openH = h;
      } else if (kind == 0) {
        kind = 1;
        openA = a;
        openB = b;
        openH = h;
      }
    };
    float prevTop = -10.0F;
    for (int s = 0; s < cc.n; s++) {
      float bot = (cc.s[s].bot - floorY) / kExU;
      float top = (cc.s[s].top - floorY) / kExU;
      if (bot > prevTop + 0.01F) consider(prevTop, bot, false);
      if (top > prevTop) prevTop = top;
    }
    consider(prevTop, 100.0F, true);
    if (kind != 0) {
      thru++;
      if (kind == 1) gapSum += openH;
    }
    char line[288];
    int n = snprintf(line, sizeof(line),
                     "BRIDGE CELL %s t=%.2f cell %d,%d floor %.2f m, %d spans:",
                     b == 0 ? "loose" : "compacted", t, ix, iz, floorY / kExU, cc.n);
    for (int s = 0; s < cc.n && n < 230; s++) {
      const Terrain::Span& sp = cc.s[s];
      n += snprintf(line + n, sizeof(line) - n, " %s [%.2f..%.2f] %dkg%s",
                    sp.mat == 0 ? "rock" : (sp.mat == 1 ? "soil" : "snow"),
                    (sp.bot - floorY) / kExU, (sp.top - floorY) / kExU, sp.dens,
                    (sp.flags & 2) ? " packed" : "");
    }
    if (kind == 1)
      snprintf(line + n, sizeof(line) - n, " -> gap %.2f m [%.2f..%.2f]", openH, openA, openB);
    else if (kind == 2)
      snprintf(line + n, sizeof(line) - n, " -> portal from %.2f m (sky)", openA);
    else
      snprintf(line + n, sizeof(line) - n, " -> plug, solid through the %.2f m band", kTunnelHM);
    printf("%s\n", line);
  }
  const char* verdict;
  if (dugKg < 100.0F) {
    verdict = "NOT DUG";
  } else if (thru == cells && roof >= 10) {
    verdict = "HOLDS";
  } else if (roof < 10) {
    verdict = "CAVED IN";
  } else {
    verdict = "NOT THROUGH";  // a roof stands, but the centre line is still plugged
  }

  printf("BRIDGE %s %s: %.0f kg dug from under it, roofed cells %d (open at the floor %d); centre line roofed %d of %d "
         "cells face to face, gap %.2f m; top dropped %.2f m -> %s; column at the middle: %s\n",
         b == 0 ? "loose" : "compacted", when, dugKg, roof, tun, thru, cells, thru ? gapSum / thru : 0.0F, drop, verdict,
         make);
}

void RacerGame::testExcavInput(float dt, ExcavatorInput* in) {
  scoopClock += dt;
  exStepClock += dt;
  if (exStep < 0) {
    testExcavSetup();
    exPhase(0, "SETTLE");
  }
  testExcavScript(dt, in);
  if (exStep < 90 && scoopClock - testLastPrint > 1.0F) {
    testExcavReport("tick", false);
    testLastPrint = scoopClock;
  } else if (exStep >= 90 && scoopClock - testLastPrint > 6.0F) {
    testExcavReport("hold", true);
    testLastPrint = scoopClock;
  }
}

// Segments of the current station (trench metres), the bridges left out.
void RacerGame::exPlanStation() {
  float tc = kStationT[exStation];
  float a = tc - kRFar, b = tc - kRNear;
  if (a < 0.0F) a = 0.0F;
  if (b > kTrenchLenM) b = kTrenchLenM;
  exSegN = 0;
  float cur = a;
  exAfterBridge = false;
  for (int br = 0; br < 2; br++) {
    if (kBridgeT[br][1] > cur - 0.01F && kBridgeT[br][1] < cur + 0.3F) {
      cur = kBridgeT[br][1];
      exAfterBridge = true;
    }
  }
  for (int br = 0; br < 2; br++) {
    float b0 = kBridgeT[br][0], b1 = kBridgeT[br][1];
    if (b1 <= cur || b0 >= b) continue;
    if (b0 > cur + 0.15F) {
      exSegs[exSegN][0] = cur;
      exSegs[exSegN][1] = b0;
      exSegAdj[exSegN] = exAfterBridge;
      exSegEndB[exSegN] = true;
      exSegN++;
    }
    cur = b1;
    exAfterBridge = true;
  }
  if (b > cur + 0.15F) {
    exSegs[exSegN][0] = cur;
    exSegs[exSegN][1] = b;
    exSegAdj[exSegN] = exAfterBridge;
    exSegEndB[exSegN] = false;
    exSegN++;
  }
  exSeg = 0;
  exSegLastKind = -1;
  exSegLastFill = 1.0F;
  exSegLowDirt = 0;
  exSegDirtStarted = false;
  exSnowSide = 0;
  exTunnelB = -1;
  for (int br = 0; br < 2; br++) {
    if (kBridgeT[br][0] >= a && kBridgeT[br][1] <= b) exTunnelB = br;
  }
  exTunnelK = 0;
  exTunnelRep = 0;
  exTunnelReach = 0.0F;
  printf("EXCAV station %d at %.2f m: %d segments", exStation + 1, tc, exSegN);
  for (int i = 0; i < exSegN; i++) {
    printf(" [%.2f..%.2f%s%s]", exSegs[i][0], exSegs[i][1], exSegAdj[i] ? " from a bridge face" : "",
           exSegEndB[i] ? " to a bridge face" : "");
  }
  printf("%s\n", exTunnelB >= 0 ? (exTunnelB == 0 ? ", then the loose bridge's tunnel" : ", then the road bridge's tunnel") : "");
}

// Decide the next pass at this station: snow off the segment, then dirt
// down to the floor, segment by segment; then the tunnel under the bridge.
// Returns false when the station is done.
bool RacerGame::exNextPass() {
  if (exStation < kDigFrom) return false;
  while (exSeg < exSegN) {
    float sn, dr;
    float start = exSegs[exSeg][0] + (exSegAdj[exSeg] ? kFaceClear : 0.0F);
    exSegmentLeft(start, exSegs[exSeg][1], &sn, &dr);
    // An operator stops a kind of pass once it stops paying: a snow pass
    // under 15% fill means the rest goes with the dirt; two dirt passes
    // under 20% mean the floor is as clean as this bucket gets it.
    // Snow comes off first (the centre lane, then one lane to each side
    // so the trench walls are dirt, not snow that slides back in); once
    // dirt passes start, the snow left goes out with the dirt.
    bool snowPays = !(exSegLastKind == 0 && exSegLastFill < 0.15F) && !exSegDirtStarted;
    bool dirtPays = exSegLowDirt < 2;
    if (sn > 0.06F && exSegPasses < 6 && snowPays && exSnowSide == 0) {
      exKind = 0;
      exSnowOff = 0.0F;
    } else if (!exSegDirtStarted && exSnowSide < 2 && exSegLastKind == 0) {
      exKind = 0;
      exSnowOff = exSnowSide == 0 ? -kSnowLaneM : kSnowLaneM;
      exSnowSide++;
    } else if (dr > 0.07F && exSegPasses < 16 && dirtPays) {
      exKind = 1;
      exSegDirtStarted = true;
    } else {
      exSeg++;
      exSegPasses = 0;
      exSegLastKind = -1;
      exSegLastFill = 1.0F;
      exSegLowDirt = 0;
      exSegDirtStarted = false;
      exSnowSide = 0;
      continue;
    }
    exSegT0 = exSegs[exSeg][0];
    exSegT1 = exSegs[exSeg][1];
    exSegAdjCur = exSegAdj[exSeg];
    exSegEndCur = exSegEndB[exSeg];
    exStartT = exSegT0 + (exSegAdjCur ? kFaceClear : 0.05F);
    exA3 = exSegAdjCur ? kSteepA3 : kDragA3;
    exSegPasses++;
    return true;
  }
  // The tunnel: three lanes (centre, then half a bucket to each side).
  // A lane is dug in short strokes: each cuts at most kTunStrokeM on from
  // where the teeth got to last time (sliding through the part already dug),
  // so the bucket never fills before the cut and the lane reaches the near
  // face; up to nine strokes a lane.
  while (exTunnelB >= 0 && exTunnelK < 3 && exStation >= kDigFrom) {
    bool more = exTunnelRep == 0 || (exTunnelReach < kBridgeT[exTunnelB][1] - 0.02F && exTunnelRep < 9);
    if (!more) {
      exTunnelK++;
      exTunnelRep = 0;
      exTunnelReach = 0.0F;
      continue;
    }
    exTunnelRep++;
    exKind = 2;
    exSegT0 = kBridgeT[exTunnelB][0];
    exSegT1 = kBridgeT[exTunnelB][1];
    exTunStartT = exTunnelRep == 1 ? exSegT0 : fmaxf(exSegT0, exTunnelReach - 0.05F);
    exTunEndT = fminf(exTunStartT + kTunStrokeM, exSegT1 + 0.05F);
    exSegAdjCur = false;
    exSegEndCur = false;
    return true;
  }
  return false;
}

void RacerGame::testExcavScript(float dt, ExcavatorInput* in) {
  Excavator& E = excav;
  float tc = kStationT[exStation < kStations ? exStation : kStations - 1];
  // Machine's own position along the trench (metres), for r <-> t.
  float mt = ((exFarX - E.x) * exAxisX + (exFarZ - E.z) * exAxisZ) / kExU;
  // The boom plane tilts with the undercarriage (pitch and roll on uneven
  // or rutted ground): a ground distance is a longer plane r, and a world
  // height is a plane y that depends on r.
  float hfH = sqrtf(E.hF.x * E.hF.x + E.hF.z * E.hF.z);
  auto rOf = [&](float t) { return (mt - t) / hfH; };
  auto planeY = [&](float r, float wy) { return ((wy - E.origin.y) / kExU - E.hF.y * r) / E.hU.y; };
  auto floorYAt = [&](float t) {
    return planeY(rOf(t), exTop0[exSample(t)] - kTrenchDepthM * kExU);
  };
  switch (exStep) {
    case 0:
      // Settle: bucket held up in front, house straight.
      exJoints(0.55F, -1.9F, -1.6F, 0.0F, in, E.tipR(), E.tipY());
      if (exStepClock > 2.0F) {
        exStation = kFirstStation;
        exPlanStation();
        exPhase(1, "NEXT PASS");
      }
      break;
    case 1: {
      // Pick the next pass (or move on).
      if (!exNextPass()) {
        if (exTunnelB >= 0 && exStation >= kDigFrom) {
          exPhase(60, "BRIDGE CHECK");
        } else {
          exPhase(70, "MOVE BACK");
        }
        break;
      }
      exStalls = 0;
      exPeakDig = 0.0F;
      exDragT = 0.0F;
      exBiteM = 0.0F;
      exLoad0G = E.loadG;
      exLoad0SoilG = E.loadSoilG;
      exLoad0M3 = E.loadM3;
      exStallT = 0.0F;
      exRaise = 0.0F;
      if (exKind == 2) {
        // Tunnel: centre first, then half a bucket to each side.
        const float offs[3] = {0.0F, -0.33F, 0.33F};
        float rmid = rOf(exSegT0) + 0.5F;
        exSwingT = asinf(offs[exTunnelK] / rmid);
        exPhase(20, "TUNNEL APPROACH");
      } else {
        float rmid = rOf(0.5F * (exSegT0 + exSegT1));
        exSwingT = exKind == 0 ? asinf(exSnowOff / rmid) : 0.0F;
        exPhase(10, exKind == 0 ? "SNOW PASS" : "DIRT PASS");
      }
      break;
    }
    case 10: {
      // Approach above the far end of the segment.
      float r = rOf(exStartT);
      float y = planeY(r, exTop0[exSample(exStartT)]) + 0.5F;
      float err = exOperate(r, y, exA3, exSwingT, in);
      if ((err < 0.12F && fabsf(E.swing - exSwingT) < 0.04F) || exStepClock > 4.0F) exPhase(11, "PENETRATE");
      break;
    }
    case 11:
    case 12: {
      // Down into the cut, then drag toward the machine along the bottom
      // of this pass: the top of the dirt for snow, the floor for dirt.
      // Stalled (a cylinder over the relief) for 0.35 s: ease up 0.1 m.
      if (exStep == 12) exDragT += dt;
      float t = exStep == 11 ? exStartT : exDragTNow;
      float yb;
      // Where the teeth are headed, in the current swing plane.
      Vec4 p = E.planePoint(rOf(t), 0.0F, 0.0F);
      float solidY = planeY(rOf(t), Terrain::solidTopAt(p.x, p.z));
      if (exKind == 0) {
        // Just above the dirt, allowing for the bucket's tilt with the roll.
        yb = solidY + 0.04F + Excavator::kBucketHalfWM * fabsf(sinf(E.roll));
      } else {
        // Dirt in layers: a cut no deeper than kDirtLayerM under the dirt
        // surface ahead, down to the floor (a full-depth plunge would fill
        // the bucket on the way down and never drag).
        yb = solidY - kDirtLayerM;
      }
      if (yb < floorYAt(t)) yb = floorYAt(t);
      float y = yb + exRaise;
      if (exStep == 11) {
        float err = exOperate(rOf(t), y, exA3, exSwingT, in);
        if (err < 0.08F || exStepClock > 3.0F) {
          exBiteM = planeY(rOf(t), exTop0[exSample(t)]) - y;
          exDragTNow = exStartT;
          exPhase(12, "DRAG");
        }
      } else {
        exOperate(rOf(exDragTNow), y, exA3, exSwingT, in);
        // The target moves on at 0.7 m/s but never more than 0.15 m ahead
        // of the teeth (a stalled bucket waits for the operator).
        float lead = rOf(exDragTNow) - E.tipR();
        if (lead > -0.15F) exDragTNow += 0.7F * dt;
        bool st = E.stalled[0] || E.stalled[1] || E.stalled[2];
        if (st) {
          exStallT += dt;
          if (exStallT > 0.35F) {
            exStalls++;
            exRaise += 0.10F;
            exStallT = 0.0F;
          }
        }
        if (E.digResistN > exPeakDig) exPeakDig = E.digResistN;
        bool full = E.loadM3 >= E.heapedCapacityM3() - 0.004F;
        if (exDragTNow >= exSegT1 - 0.05F || full || exStepClock > 9.0F) exPhase(13, "CURL");
      }
      break;
    }
    case 13:
      // At a bridge's far face, first lift straight out (teeth trailing,
      // nothing cut) so curling does not swing the teeth into the bridge.
      if (exSegEndCur && exKind != 2 && exStepClock < 1.2F) {
        exOperate(E.tipR(), planeY(E.tipR(), exTop0[exSample(exSegT1)]) + 0.6F, exA3, exSwingT, in);
        break;
      }
      // Curl in and lift clear.
      in->bucket = 1.0F;
      in->boom = 0.8F;
      in->stick = -0.2F;
      if ((E.q3 <= Excavator::kQ3Min + 0.05F && exStepClock > 0.5F) ||
          exStepClock > (exSegEndCur && exKind != 2 ? 3.2F : 2.0F)) {
        exPassM3 = E.loadM3 - exLoad0M3;
        exPassLoadG = E.loadG - exLoad0G;
        exPassSoilG = E.loadSoilG - exLoad0SoilG;
        if (exKind == 2 && exTunnelB >= 0) exTunnelSoilG[exTunnelB] += exPassSoilG;
        exPassReport();
        exPhase(14, "SWING TO SPOIL");
      }
      break;
    case 14: {
      // Swing left to the spoil, boom up, stick half out, bucket curled.
      exJoints(0.75F, -1.55F, Excavator::kQ3Min, kSpoilSwing, in, E.tipR(), E.tipY());
      if (fabsf(E.swing - kSpoilSwing) < 0.06F && fabsf(E.swingRate) < 0.3F) exPhase(15, "DUMP");
      if (exStepClock > 5.0F) exPhase(15, "DUMP");
      break;
    }
    case 15:
      exJoints(0.65F, -0.95F, Excavator::kQ3Max, kSpoilSwing, in, E.tipR(), E.tipY());
      if ((E.loadG < 2000 && exStepClock > 0.6F) || exStepClock > 5.0F) exPhase(16, "SWING BACK");
      break;
    case 16:
      exJoints(0.55F, -1.6F, -1.4F, 0.0F, in, E.tipR(), E.tipY());
      if (fabsf(E.swing) < 0.25F || exStepClock > 4.0F) exPhase(1, "NEXT PASS");
      break;

    case 20: {
      // Tunnel: teeth at the bridge's far face, chord level (pointing at
      // the machine), the shell hanging down to the floor.
      float rt = rOf(exSegT0) + 0.02F;
      float yt = floorYAt(exSegT0) + kTunnelHM;
      float err;
      if (exStepClock < 1.6F || fabsf(E.swing - exSwingT) > 0.05F) {
        err = exOperate(rt, yt + 1.2F, kTunnelA3, exSwingT, in);  // above first
      } else {
        err = exOperate(rt, yt, kTunnelA3, exSwingT, in);
        if (err < 0.06F || exStepClock > 6.0F) {
          exDragTNow = exSegT0;
          exPhase(21, "TUNNEL DIG");
        }
      }
      (void)err;
      break;
    }
    case 21: {
      exDragT += dt;
      float yt = floorYAt(exSegT0) + kTunnelHM;
      exOperate(rOf(exDragTNow), yt, kTunnelA3, exSwingT, in);
      float lead = rOf(exDragTNow) - E.tipR();
      // Through the part already dug at twice the cutting pace.
      if (lead > -0.12F) exDragTNow += (exDragTNow < exTunStartT ? 0.9F : 0.45F) * dt;
      if (E.digResistN > exPeakDig) exPeakDig = E.digResistN;
      if (E.stalled[0] || E.stalled[1] || E.stalled[2]) {
        if (exStallT == 0.0F) exStalls++;
        exStallT += dt;
      } else {
        exStallT = 0.0F;
      }
      bool full = E.loadM3 >= E.heapedCapacityM3() - 0.004F;
      // Stalled half a second (a full bucket pushing a solid face): back
      // out and empty it; the next stroke carries on from here.
      bool stuck = exStallT > 0.5F;
      // How far the teeth really got (not the target ahead of them).
      float tipT = fminf(exDragTNow, mt - E.tipR() * hfH);
      if (tipT >= exTunEndT - 0.01F || full || stuck || exStepClock > 8.0F) {
        if (tipT > exTunnelReach) exTunnelReach = tipT;
        exPhase(22, "TUNNEL BACK OUT");
      }
      break;
    }
    case 22: {
      // Back out the way it came (teeth trailing: no cutting), then up.
      float yt = floorYAt(exSegT0) + kTunnelHM;
      float r = rOf(exSegT0) + 0.10F;
      float err = exOperate(r, exStepClock > 1.2F ? yt + 1.4F : yt, kTunnelA3, exSwingT, in);
      if ((exStepClock > 1.2F && err < 0.15F) || exStepClock > 4.0F) exPhase(13, "CURL");
      break;
    }

    case 60:
      // Let any unsupported roof come down, then report the bridge.
      exJoints(0.75F, -1.7F, -1.6F, 0.0F, in, E.tipR(), E.tipY());
      if (exStepClock > 0.1F && !exBridgeDone[exTunnelB]) {
        exBridgeReport(exTunnelB, "just dug");
        exBridgeDone[exTunnelB] = true;
        int x = Terrain::cellOf(exTrenchPoint(kBridgeT[exTunnelB][0]).x);
        int z = Terrain::cellOf(exTrenchPoint(kBridgeT[exTunnelB][0]).z);
        Terrain::CollapseStats st;
        int n = Terrain::collapse(x - 24, z - 24, x + 24, z + 24, &st);
        printf("BRIDGE %s collapse check: %d roofed cells in the box, %d fell (%lld g, %lld g of it snow)\n",
               exTunnelB == 0 ? "loose" : "compacted", st.roofCells, n, st.fellG, st.fellSnowG);
        if (n > 0) {
          E.relaxFrames = 900;
          E.relaxX = (st.x0 + st.x1) / 2;
          E.relaxZ = (st.z0 + st.z1) / 2;
        }
      }
      if (exStepClock > 4.0F) {
        exBridgeReport(exTunnelB, "after 4 s");
        testExcavReport("bridge", true);
        exPhase(70, "MOVE BACK");
      }
      break;

    case 70: {
      // Next station: track straight back along the trench line.
      exJoints(0.75F, -1.7F, -1.6F, 0.0F, in, E.tipR(), E.tipY());
      if (exStation + 1 >= kStations) {
        exPhase(80, "TRENCH DONE");
        break;
      }
      float want = kStationT[exStation + 1];
      float go = want - mt;  // metres still to back up
      float cmd = clampE(go * 1.5F, 0.0F, 0.7F);
      // Hold the heading on the trench line.
      float yawErr = atan2f(exAxisX, exAxisZ) - E.yaw;
      in->trackL = -cmd + yawErr * 2.0F;
      in->trackR = -cmd - yawErr * 2.0F;
      if (go < 0.02F && fabsf(E.trackV[0]) < 0.02F && fabsf(E.trackV[1]) < 0.02F) {
        printf("EXCAV moved to station %d: %.2f m along the trench (wanted %.2f), heading err %.4f rad, "
               "track sink %.3f m\n", exStation + 2, mt, want, yawErr,
               (Terrain::generator(E.x, E.z) - E.origin.y) / kExU);
        exStation++;
        exSegPasses = 0;
        exPlanStation();
        exPhase(1, "NEXT PASS");
      }
      (void)tc;
      break;
    }
    case 80: {
      exJoints(0.75F, -1.7F, -1.6F, 0.0F, in, E.tipR(), E.tipY());
      if (exStepClock < 0.05F) break;
      testSkipNext = true;
      // Trench profile on the centre line, bridges apart.
      int n = 0, deep = 0;
      float sum = 0.0F, minD = 9.0F, maxD = 0.0F;
      float tEnd = kStationT[kStations - 1] - kRNear;
      if (tEnd > kTrenchLenM) tEnd = kTrenchLenM;
      // From where the first station dug (a test variant can start further back).
      float tStart = kStationT[kFirstStation] - 5.0F;
      for (int i = 1; i < kExSamples; i++) {
        float t = 0.1F * static_cast<float>(i);
        if (t < tStart + 0.1F) continue;
        if (t > tEnd - 0.1F) break;
        if (exInBridge(t, 0.12F)) continue;
        Vec4 p = exTrenchPoint(t);
        float d = (exTop0[i] - Terrain::heightAt(p.x, p.z)) / kExU;
        sum += d;
        n++;
        if (d < minD) minD = d;
        if (d > maxD) maxD = d;
        if (d >= kTrenchDepthM - 0.10F) deep++;
      }
      // Width at mid-depth, at three places.
      Vec4 left(-exAxisZ, 0.0F, exAxisX);
      float wsum = 0.0F;
      int wn = 0;
      const float tw[3] = {1.5F, 5.5F, 8.5F};
      for (int k = 0; k < 3; k++) {
        if (tw[k] > tEnd - 0.3F || tw[k] < tStart + 0.3F) continue;
        Vec4 c = exTrenchPoint(tw[k]);
        float mid = exTop0[exSample(tw[k])] - 0.6F * kExU;
        float lo = 0.0F, hi = 0.0F;
        for (float w = 0.0F; w < 1.5F; w += 0.02F) {
          if (Terrain::heightAt(c.x + left.x * w * kExU, c.z + left.z * w * kExU) > mid) break;
          hi = w;
        }
        for (float w = 0.0F; w < 1.5F; w += 0.02F) {
          if (Terrain::heightAt(c.x - left.x * w * kExU, c.z - left.z * w * kExU) > mid) break;
          lo = w;
        }
        wsum += lo + hi;
        wn++;
      }
      printf("TRENCH %.1f m dug (bridges apart): depth mean %.2f m, min %.2f, max %.2f (target %.2f); %d of %d "
             "samples within 0.10 m of the floor; width at mid-depth %.2f m (bucket %.2f m)\n",
             0.1F * static_cast<float>(n), sum / (n > 0 ? n : 1), minD, maxD, kTrenchDepthM, deep, n,
             wn > 0 ? wsum / wn : 0.0F, 2.0F * Excavator::kBucketHalfWM);
      printf("FILL per pass: snow %.0f%% over %d passes, dirt %.0f%% over %d, tunnel %.0f%% over %d "
             "(of struck %.3f m3); dirt cut %lld g\n",
             exFillN[0] ? 100.0F * exFillSum[0] / exFillN[0] : 0.0F, exFillN[0],
             exFillN[1] ? 100.0F * exFillSum[1] / exFillN[1] : 0.0F, exFillN[1],
             exFillN[2] ? 100.0F * exFillSum[2] / exFillN[2] : 0.0F, exFillN[2], E.struckCapacityM3(),
             E.cutSoilTotalG);
      for (int b = 0; b < 2; b++) {
        if (exBridgeDone[b]) exBridgeReport(b, "at the end");
      }
      exSpikeReport();
      testExcavReport("trench", true);
      exPhase(90, "DONE");
      break;
    }
    case 90:
    default: {
      // Hold, with a look along the trench from behind its near end.
      exJoints(0.75F, -1.7F, -1.6F, 0.0F, in, E.tipR(), E.tipY());
      if (!testCamOverride && exStepClock > 1.0F) {
        Vec4 left(-exAxisZ, 0.0F, exAxisX);
        Vec4 mid = exTrenchPoint(5.0F);
        mid.y = Terrain::heightAt(mid.x, mid.z);
        testCamLook = mid;
        testCamPos = mid + left * (-9.0F) + Vec4(exAxisX, 0.0F, exAxisZ) * (-8.0F);
        testCamPos.y = mid.y + 9.0F;
        testCamOverride = true;
      }
      break;
    }
  }
}
#endif  // RACER_TEST_EXCAV

#ifdef RACER_TEST_SPILL
// Fills the bucket in the snow, keeps digging so the overflow has to leave
// over the lip, opens the mouth so a heaped bucket sheds down to what it can
// hold, then curls and lifts. The lip spill used to land on the shell cells
// and the next frame the arms were dead-headed in their own pile.
void RacerGame::testSpillInput(float dt, ExcavatorInput* in) {
  struct St {
    int phase;
    float t, phaseT, rep;
    float maxSunk;
    float spillLoad, spillHold;
    float liftY0, liftQ1, liftQ3;
    float dragR;
    bool reported;
  };
  static St s = {-1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, false};
  if (s.phase < 0) {
    s.phase = 0;
    printf("SPILL setup heaped %.3f m3 struck %.3f m3\n", excav.heapedCapacityM3(), excav.struckCapacityM3());
  }
  s.t += dt;
  s.phaseT += dt;
  auto lv = [](float e) {
    float v = e * 3.0F;
    return v > 1.0F ? 1.0F : (v < -1.0F ? -1.0F : v);
  };
  auto go = [&](float r, float y, float a3) {
    float q1t, q2t, q3t;
    excav.solveIK(r, y, a3, &q1t, &q2t, &q3t);
    in->boom = lv(q1t - excav.q1);
    in->stick = lv(q2t - excav.q2);
    in->bucket = -lv(q3t - excav.q3);
    float dr = excav.tipR() - r, dy = excav.tipY() - y;
    return sqrtf(dr * dr + dy * dy);
  };
  auto sunkNow = [&]() {
    float sunk = 0.0F;
    for (int i = 0; i < Excavator::kProfileN; i++) {
      for (int k = -2; k <= 2; k++) {
        Vec4 p = excav.bucketPoint(Excavator::kProfile[i][0], Excavator::kProfile[i][1],
                                   Excavator::kBucketHalfWM * 0.5F * static_cast<float>(k));
        float d = Dig::depthIn(p.x, p.y, p.z, Dig::kMaskAll, false) / kExU;
        if (d > sunk) sunk = d;
      }
    }
    return sunk;
  };
  // Burial only counts once the lift has begun and the bucket has risen
  // 0.60 m out of its trench (past the first moments of the lift): while digging (phases 4-5) the shell is in the
  // cut it made, which is not overflow burying it.
  if (s.phase >= 6 && excav.tipY() > s.liftY0 + 0.60F) {
    float d = sunkNow();
    if (d > s.maxSunk) s.maxSunk = d;
  }
  const float heaped = excav.heapedCapacityM3();
  const bool full = excav.loadM3 >= heaped - 0.008F;
  switch (s.phase) {
    case 0:
      go(4.2F, 1.4F, -2.2F);
      if (s.phaseT > 1.5F) {
        s.phase = 1;
        s.phaseT = 0;
        printf("SPILL phase 1 reach\n");
      }
      break;
    case 1: {
      float err = go(5.0F, 0.35F, -2.15F);
      if (err < 0.12F || s.phaseT > 4.0F) {
        s.phase = 2;
        s.phaseT = 0;
        printf("SPILL phase 2 lower err %.3f\n", err);
      }
      break;
    }
    case 2: {
      float err = go(5.0F, -0.32F, -2.15F);
      if (err < 0.10F || s.phaseT > 3.5F) {
        s.phase = 3;
        s.phaseT = 0;
        s.dragR = 5.0F;
        printf("SPILL phase 3 drag err %.3f load %.3f m3\n", err, excav.loadM3);
      }
      break;
    }
    case 3:
      s.dragR -= 0.28F * dt;
      if (s.dragR < 2.7F) s.dragR = 2.7F;
      go(s.dragR, -0.34F, -2.15F);
      if (full || s.phaseT > 10.0F) {
        s.phase = 4;
        s.phaseT = 0;
        s.dragR = excav.tipR();
        printf("SPILL phase 4 full-dig load %.3f m3 (heaped %.3f) t %.2f\n", excav.loadM3, heaped, s.t);
      }
      break;
    case 4:
      // Still leading, bucket full: overflow has to leave over the lip.
      s.dragR -= 0.22F * dt;
      go(s.dragR, -0.34F, -2.05F);
      if (s.phaseT > 2.5F) {
        s.phase = 5;
        s.phaseT = 0;
        s.dragR = excav.tipR();
        printf("SPILL phase 5 open-lip load %.3f spilled %lld g\n", excav.loadM3, excav.spilledTotalG);
      }
      break;
    case 5:
      // Mouth toward vertical so a heap above what it can hold spills.
      // Freeze the teeth height on the way in; chasing tipY fights the curl.
      if (s.phaseT <= dt * 1.5F) s.liftY0 = excav.tipY();
      go(s.dragR, s.liftY0, -1.55F);
      if (s.phaseT > 2.8F) {
        s.spillLoad = excav.loadM3;
        s.spillHold = excav.holdCapacityM3();
        s.liftY0 = excav.tipY();
        s.liftQ1 = excav.q1;
        s.liftQ3 = excav.q3;
        s.phase = 6;
        s.phaseT = 0;
        printf("SPILL phase 6 curl-lift load %.3f hold %.3f tipY %.2f\n", s.spillLoad, s.spillHold, s.liftY0);
      }
      break;
    case 6:
      in->bucket = 1.0F;
      in->boom = 1.0F;
      if (s.phaseT > 4.0F) {
        s.phase = 7;
        s.phaseT = 0;
      }
      break;
    default:
      in->boom = 0.15F;
      in->bucket = 0.35F;
      if (!s.reported) {
        s.reported = true;
        float worstWall = 0.0F;
        int wx = 0, wz = 0;
        const int cx = Terrain::cellOf(excav.tipW.x), cz = Terrain::cellOf(excav.tipW.z);
        const int rad = static_cast<int>(3.0F / Terrain::kCellM);
        static const int ox[4] = {1, -1, 0, 0};
        static const int oz[4] = {0, 0, 1, -1};
        for (int iz = cz - rad; iz <= cz + rad; iz++) {
          for (int ix = cx - rad; ix <= cx + rad; ix++) {
            Terrain::Column col;
            Terrain::columnAt(ix, iz, &col);
            if (col.n == 0) continue;
            float top = Terrain::columnTop(col);
            float gen = Terrain::generator(Terrain::cellCentre(ix), Terrain::cellCentre(iz));
            if (top < gen + 0.05F * kExU) continue;
            // Holes the bucket cut are not the spill's neighbours: a mound
            // beside a trench is not a wall the spill built.
            float mn = 1.0e30F;
            int nOk = 0;
            for (int k = 0; k < 4; k++) {
              int nx = ix + ox[k], nz = iz + oz[k];
              Terrain::Column nb;
              Terrain::columnAt(nx, nz, &nb);
              float nt = nb.n > 0 ? Terrain::columnTop(nb)
                                  : Terrain::generator(Terrain::cellCentre(nx), Terrain::cellCentre(nz));
              float ngen = Terrain::generator(Terrain::cellCentre(nx), Terrain::cellCentre(nz));
              if (nt < ngen - 0.05F * kExU) continue;
              if (nt < mn) mn = nt;
              nOk++;
            }
            if (nOk == 0) continue;
            float wall = (top - mn) / kExU;
            if (wall > worstWall) {
              worstWall = wall;
              wx = ix;
              wz = iz;
            }
          }
        }
        long long now = Terrain::snowMassNowG();
        long long base = Terrain::snowMassBaseG();
        long long bucket = excav.loadG - excav.loadSoilG;
        long long err = now + bucket - base + Terrain::lostG();
        long long aerr = err < 0 ? -err : err;
        float liftDy = excav.tipY() - s.liftY0;
        float curlDq = s.liftQ3 - excav.q3;
        float boomDq = excav.q1 - s.liftQ1;
        int held = (s.spillLoad >= s.spillHold * 0.70F && s.spillLoad <= heaped * 1.08F &&
                    s.spillLoad >= 0.12F * heaped) ? 1 : 0;
        int clear = s.maxSunk < 0.15F ? 1 : 0;
        int lifted = liftDy >= 0.40F ? 1 : 0;
        int curled = curlDq >= 0.20F ? 1 : 0;
        int mass = (aerr <= 20 && Terrain::lostG() == 0) ? 1 : 0;
        int wallOk = worstWall <= 0.34F ? 1 : 0;
        int shed = excav.spilledTotalG >= 500 ? 1 : 0;
        int pass = (held && clear && lifted && curled && mass && wallOk && shed) ? 1 : 0;
        printf("SPILL NUM load=%.4f hold=%.4f heaped=%.4f sunk=%.4f liftDy=%.3f curlDq=%.3f boomDq=%.3f "
               "err=%lld lost=%d wall=%.3f spill=%lld blocked=%lld\n",
               s.spillLoad, s.spillHold, heaped, s.maxSunk, liftDy, curlDq, boomDq, err, Terrain::lostG(), worstWall,
               excav.spilledTotalG, excav.blockedFrames);
        printf("SPILL RESULT held=%d clear=%d lifted=%d curled=%d mass=%d wall=%d shed=%d %s "
               "(wall cell %d,%d)\n",
               held, clear, lifted, curled, mass, wallOk, shed, pass ? "PASS" : "FAIL", wx, wz);
      }
      break;
  }
  s.rep += dt;
  if (s.rep > 1.0F && s.phase < 7) {
    s.rep = 0.0F;
    printf("SPILL t=%.1f ph %d load %.3f fill %.0f%% hold %.3f tip %.2f %.2f sunk %.3f spill %lld g q %.2f %.2f %.2f\n",
           s.t, s.phase, excav.loadM3, excav.fill() * 100.0F, excav.holdCapacityM3(), excav.tipR(), excav.tipY(),
           sunkNow(), excav.spilledTotalG, excav.q1, excav.q2, excav.q3);
  }
}
#endif

}  // namespace Racer
