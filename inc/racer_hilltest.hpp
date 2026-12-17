#pragma once
// RACER_TEST_HILL=<n> (test-only). n picks the machine: 1 skid steer,
// 2 loader, 3 dozer, 4 grader, 5 dump truck, 6 the ute, 7 the crane truck,
// 8 the excavator. Each one is
// driven full forward through the same set of slopes. The log is one
// line per slope and a pass/fail table at the end.
//
// The skid steer plants and slides the same way as the dozer (slopeTracks,
// slopeNy, slopeSlideTick). Its rows are that code, not the old low-pass.
#include <math.h>
#include <stdio.h>

#include "racer_terrain.hpp"

namespace Racer {

enum HillKind { HillClimb = 0, HillHold = 1, HillSlide = 2, HillCross = 3 };

struct HillCase {
  const char* name;
  float x, z, yawDeg;
  float secs;
  float stopM;  // end early once progress along the heading passes this; 0 = time only
  int kind;
  int snow;  // 1: build a loose-snow ramp along the heading before the run
};

// Spots measured off the terrain generator. The heading is uphill, or
// along the contour for a side-slope. stopM keeps a run inside the band
// the name claims: the yard face and the steep patch both keep rising
// past 30 degrees if you stay on them.
inline const HillCase* hillCases(int* n) {
  static const HillCase kCases[] = {
      {"gentle", -100.0F, 31.0F, -146.52F, 6.0F, 6.0F, HillClimb, 0},
      {"moderate", -100.0F, -67.0F, 29.80F, 6.0F, 6.0F, HillClimb, 0},
      {"steep", 22.0F, 72.0F, 77.69F, 6.0F, 3.0F, HillClimb, 0},
      {"yard", 45.0F, 4.0F, 60.0F, 8.0F, 10.0F, HillClimb, 0},
      {"too_steep", 38.0F, 53.0F, 75.33F, 4.0F, 0.0F, HillSlide, 0},
      {"side_hold", -100.0F, -100.0F, -49.55F, 6.0F, 6.0F, HillHold, 0},
      // 43-46 degrees across the contour (along < 0.4). The old 37 degree spot
      // is under packed-snow track grip (mu 0.78 = 38 degrees), so a dozer that
      // packs its own path held it, as a real one could.
      {"side_slide", 94.0F, 31.0F, 80.43F, 4.0F, 0.0F, HillSlide, 0},
      {"crest", 89.79F, 76.19F, 96.08F, 7.0F, 10.0F, HillCross, 0},
      {"dip", -100.0F, -89.0F, 0.0F, 6.0F, 8.0F, HillCross, 0},
      {"fresh_snow", -55.0F, -41.0F, 0.0F, 8.0F, 6.0F, HillClimb, 1},
      // machine-feel: flat 0.35 m loose snow, and the same with 12 cm bumps.
      {"flat_snow", 52.0F, -34.0F, 0.0F, 7.0F, 9.0F, HillCross, 2},
      {"rough_snow", 60.0F, -34.0F, 0.0F, 7.0F, 9.0F, HillCross, 3},
  };
  *n = static_cast<int>(sizeof(kCases) / sizeof(kCases[0]));
  return kCases;
}

// Loose snow, 16 degrees, in front of the machine. Under the snow's
// angle of repose (~28 degrees) so it stays a ramp instead of slumping
// into a wall, and inside the sim disc of a machine parked at the foot.
inline void hillSnowRamp(float x, float z, float yawDeg) {
  const float kU = Terrain::kUnitsPerMetre;
  const float yaw = yawDeg * 0.017453292F;
  const float sy = sinf(yaw), cy = cosf(yaw);
  const float rx = cosf(yaw), rz = -sinf(yaw);
  const float rise = tanf(16.0F * 0.017453292F);
  Terrain::setSimCenter(x, z);
  for (int fi = 1; fi <= 100; fi++) {
    float f = static_cast<float>(fi) * 0.10F;
    int grams = Terrain::massOf(rise * f * kU, 150);
    if (grams < 1) grams = 1;
    for (int ri = -24; ri <= 24; ri++) {
      float r = static_cast<float>(ri) * 0.10F;
      float px = x + (sy * f + rx * r) * kU;
      float pz = z + (cy * f + rz * r) * kU;
      Terrain::deposit(Terrain::cellOf(px), Terrain::cellOf(pz), Terrain::MatSnow, grams, 150);
    }
  }
}

// machine-feel: flat (kind 2) or bumpy (kind 3) loose snow, 10 m ahead, 6 m wide.
inline void hillSnowBed(float x, float z, float yawDeg, int kind) {
  const float kU = Terrain::kUnitsPerMetre;
  const float yaw = yawDeg * 0.017453292F;
  const float sy = sinf(yaw), cy = cosf(yaw);
  const float rx = cosf(yaw), rz = -sinf(yaw);
  Terrain::setSimCenter(x, z);
  for (int fi = -20; fi <= 100; fi++) {
    float f = static_cast<float>(fi) * 0.10F;
    for (int ri = -30; ri <= 30; ri++) {
      float r = static_cast<float>(ri) * 0.10F;
      float th = 0.35F;
      if (kind == 3) th = 0.25F + 0.12F * sinf(f * 2.6F) * cosf(r * 1.7F + f * 0.9F);
      int grams = Terrain::massOf(th * kU, 150);
      if (grams < 1) grams = 1;
      float px = x + (sy * f + rx * r) * kU;
      float pz = z + (cy * f + rz * r) * kU;
      Terrain::deposit(Terrain::cellOf(px), Terrain::cellOf(pz), Terrain::MatSnow, grams, 150);
    }
  }
}

struct HillState {
  int idx;
  int n;
  int passes;
  int started;
  int samples;
  int spikes;
  int armed;
  int done;
  int header;
  float t;
  float x0, z0, yaw0;
  float dhx, dhz;
  float prevY, prevDy;
  float penWorst;
  float gapPeak;
  float airT;
  // machine-feel: alpha-beta tracked body height (follows ramps with no lag),
  // RMS / peak of the residual = bounce; vertical accel RMS; tire/track sink.
  float tY, tV, bobSq, bobMax, accSq, sinkSum, sinkMax;
  int bobN, sinkN;
  float pY, pV, pSq, pMax;
  int pN;
  const HillCase* cases;
};

inline HillState& hillState() {
  static HillState s = {};
  if (!s.started) {
    s.cases = hillCases(&s.n);
    s.armed = 1;
    s.started = 1;
    s.penWorst = 1.0e9F;
  }
  return s;
}

// True when the machine should be placed at *x,*z heading *yawDeg before
// this frame's update.
inline bool hillBegin(float dt, float* x, float* z, float* yawDeg) {
  HillState& s = hillState();
  if (s.done) return false;
  if (s.armed) {
    const HillCase& c = s.cases[s.idx];
    if (c.snow == 1) hillSnowRamp(c.x, c.z, c.yawDeg);
    if (c.snow >= 2) hillSnowBed(c.x, c.z, c.yawDeg, c.snow);
    s.tY = s.tV = s.bobSq = s.bobMax = s.accSq = s.sinkSum = s.sinkMax = 0.0F;
    s.bobN = s.sinkN = 0;
    s.pY = s.pV = s.pSq = s.pMax = 0.0F;
    s.pN = 0;
    *x = c.x;
    *z = c.z;
    *yawDeg = c.yawDeg;
    s.t = 0.0F;
    s.samples = 0;
    s.spikes = 0;
    s.airT = 0.0F;
    s.penWorst = 1.0e9F;
    s.gapPeak = -1.0e9F;
    s.prevY = 0.0F;
    s.prevDy = 0.0F;
    s.x0 = c.x;
    s.z0 = c.z;
    s.yaw0 = c.yawDeg * 0.017453292F;
    float gx = Terrain::heightAt(c.x + 0.4F, c.z) - Terrain::heightAt(c.x - 0.4F, c.z);
    float gz = Terrain::heightAt(c.x, c.z + 0.4F) - Terrain::heightAt(c.x, c.z - 0.4F);
    float gl = sqrtf(gx * gx + gz * gz);
    s.dhx = gl > 1.0e-4F ? gx / gl : 0.0F;
    s.dhz = gl > 1.0e-4F ? gz / gl : 0.0F;
    s.armed = 0;
    printf("HILL BEGIN %s\n", c.name);
    return true;
  }
  s.t += dt;
  return false;
}

// Clearance of the support plane at the corners and the centre, metres.
// Negative is buried. halfL / halfW are world units.
inline float hillPlaneClear(float x, float y, float z, float yaw, float pitch, float roll, float halfL,
                            float halfW) {
  const float kU = Terrain::kUnitsPerMetre;
  float sy = sinf(yaw), cy = cosf(yaw);
  float rx = cosf(yaw), rz = -sinf(yaw);
  const float fs[5] = {1, 1, -1, -1, 0};
  const float rs[5] = {1, -1, 1, -1, 0};
  float worst = 1.0e9F;
  for (int i = 0; i < 5; i++) {
    float f = fs[i] * halfL;
    float r = rs[i] * halfW;
    float px = x + sy * f + rx * r;
    float pz = z + cy * f + rz * r;
    // Pitch and roll are atan2(rise, run), so the plane's rise is tan, not
    // sin. sin put every corner a few centimetres under a 25 degree face.
    float plane = y + tanf(pitch) * f - tanf(roll) * r;
    float c = (plane - Terrain::heightAt(px, pz)) / kU;
    if (c < worst) worst = c;
  }
  return worst;
}

// Tire clearance, metres, from the hub to the local snow plane minus the
// radius (negative = the tire is in the snow). A vertical probe under the
// hub misreads a tire resting on a slope by R (1/cos - 1).
inline float hillTireClear(float wx, float wy, float wz, float radius) {
  const float kU = Terrain::kUnitsPerMetre;
  // Baseline of about a tire's width: a 0.25 m baseline reads the walls of
  // the rut the tire packs (0.1 m cells) as a 35 degree slope and called a
  // tire resting in its rut 10 cm buried.
  const float e = 0.6F * kU;
  float g = Terrain::heightAt(wx, wz);
  float gx = (Terrain::heightAt(wx + e, wz) - Terrain::heightAt(wx - e, wz)) / (2.0F * e);
  float gz = (Terrain::heightAt(wx, wz + e) - Terrain::heightAt(wx, wz - e)) / (2.0F * e);
  float ny = 1.0F / sqrtf(1.0F + gx * gx + gz * gz);
  return ((wy - g) * ny - radius) / kU;
}

// machine-feel: how far the running gear sits below the untouched snow
// beside it (m, + = sunk). Called by the machine's HILL block.
inline void hillSink(float m) {
  HillState& s = hillState();
  if (s.done || s.armed || s.t < 0.8F) return;
  s.sinkSum += m;
  s.sinkN++;
  if (m > s.sinkMax) s.sinkMax = m;
}

// machine-feel: body pitch (rad) chatter, residual of a ramp-following
// tracker, in degrees.
inline void hillPitch(float pitch, float dt) {
  HillState& s = hillState();
  if (s.done || s.armed || s.t < 0.8F) return;
  float d = pitch * 57.29578F;
  if (dt < 1.0e-5F) dt = 1.0e-5F;
  if (s.pN == 0) {
    s.pY = d;
    s.pV = 0.0F;
  }
  float pred = s.pY + s.pV * dt;
  float res = d - pred;
  s.pY = pred + 0.08F * res;
  s.pV += 0.003F * res / dt;
  s.pSq += res * res;
  if (fabsf(res) > s.pMax) s.pMax = fabsf(res);
  s.pN++;
}

inline const char* hillKindName(int kind) {
  if (kind == HillHold) return "HOLD";
  if (kind == HillSlide) return "SLIDE";
  if (kind == HillCross) return "CROSS";
  return "CLIMB";
}

// speedMs is ground speed along the heading. minClearM is the worst
// contact clearance this frame, metres (negative = buried). y is the
// posed height in world units, for the jitter check.
inline void hillRecord(const char* who, float x, float y, float z, float speedMs, float minClearM, float dt) {
  HillState& s = hillState();
  if (s.done || s.armed) return;
  const HillCase& c = s.cases[s.idx];
  if (!s.header) {
    printf("HILL SWEEP %s %d slopes\n", who, s.n);
    s.header = 1;
  }
  const float kU = Terrain::kUnitsPerMetre;
  if (dt < 1.0e-5F) dt = 1.0e-5F;
  // Two samples establish vertical speed. Spikes before that are the
  // place itself, not the machine bouncing.
  if (s.samples == 0) {
    s.prevY = y;
  } else if (s.samples == 1) {
    s.prevDy = (y - s.prevY) / dt / kU;
    s.prevY = y;
  } else {
    float dy = (y - s.prevY) / dt / kU;
    float ay = (dy - s.prevDy) / dt;
    if (fabsf(ay) > 40.0F) s.spikes++;
    if (s.t > 0.8F) {
      if (s.bobN == 0) {
        s.tY = y;
        s.tV = dy * kU;
      }
      float pred = s.tY + s.tV * dt;
      float res = y - pred;
      s.tY = pred + 0.08F * res;
      s.tV += 0.003F * res / dt;
      float rm = fabsf(res) / kU;
      s.bobSq += rm * rm;
      if (rm > s.bobMax) s.bobMax = rm;
      s.accSq += ay * ay;
      s.bobN++;
    }
    s.prevDy = dy;
    s.prevY = y;
    if (minClearM > 0.12F) s.airT += dt;
  }
  s.samples++;
  if (minClearM < s.penWorst) s.penWorst = minClearM;
  if (minClearM > s.gapPeak) s.gapPeak = minClearM;

  float dx = x - s.x0, dz = z - s.z0;
  float prog = (dx * sinf(s.yaw0) + dz * cosf(s.yaw0)) / kU;
  float lat = (dx * cosf(s.yaw0) - dz * sinf(s.yaw0)) / kU;
  float downM = -(dx * s.dhx + dz * s.dhz) / kU;
  bool ended = s.t >= c.secs || (c.stopM > 0.0F && prog >= c.stopM);
  if (!ended || s.t < 0.20F) return;

  bool contact = s.penWorst > -0.06F && s.airT < 0.35F && s.spikes < 8;
  bool onSnow = true;
  if (c.snow && prog > 2.0F) {
    float thick = (Terrain::heightAt(x, z) - Terrain::generator(x, z)) / kU;
    onSnow = thick > 0.15F;
  }
  bool pass = false;
  if (c.kind == HillClimb) {
    pass = prog > 2.0F && speedMs > 0.05F && downM < 0.50F && contact && onSnow;
  } else if (c.kind == HillHold) {
    pass = prog > 2.0F && fabsf(lat) < 0.45F && contact;
  } else if (c.kind == HillSlide) {
    bool slid = downM > 0.40F || (prog < 1.2F && speedMs < 0.25F);
    // Across a side-slope the machine keeps driving along the contour while
    // it slides; only the climb (fall line along the heading) must not
    // make headway.
    bool across = fabsf(s.dhx * sinf(s.yaw0) + s.dhz * cosf(s.yaw0)) < 0.5F;
    // A machine sliding down a 43-46 degree face at up to 3 m/s changes its
    // vertical speed every frame; the bounce (jitter) count is meaningless
    // there. Still not buried and not airborne.
    bool held = s.penWorst > -0.06F && s.airT < 0.35F;
    pass = slid && (across ? held : (prog < 2.5F && contact));
  } else {
    pass = prog > 3.0F && contact;
  }
  if (pass) s.passes++;
  if (s.bobN > 0) {
    printf("FEEL CASE %-11s bob_rms=%.2fcm bob_max=%.2fcm acc_rms=%.2f sink_avg=%.1fcm sink_max=%.1fcm pitch_rms=%.2fdeg pitch_max=%.2fdeg\n", c.name,
           sqrtf(s.bobSq / s.bobN) * 100.0F, s.bobMax * 100.0F, sqrtf(s.accSq / s.bobN),
           s.sinkN ? s.sinkSum / s.sinkN * 100.0F : 0.0F, s.sinkMax * 100.0F, s.pN ? sqrtf(s.pSq / s.pN) : 0.0F, s.pMax);
  }
  printf("HILL CASE %-11s %-5s %s  prog=%5.1fm down=%5.1fm lat=%5.1fm v=%5.2f pen=%5.1fcm gap=%5.1fcm air=%.2fs jit=%d%s\n",
         c.name, hillKindName(c.kind), pass ? "PASS" : "FAIL", prog, downM, lat, speedMs, s.penWorst * 100.0F,
         s.gapPeak * 100.0F, s.airT, s.spikes, onSnow ? "" : " OFFSNOW");
  s.idx++;
  if (s.idx >= s.n) {
    printf("HILL TABLE %s %d/%d PASS\n", who, s.passes, s.n);
    s.done = 1;
  } else {
    s.armed = 1;
  }
}

}  // namespace Racer
