#pragma once
// Ground a machine stands on: the support plane under its contact patch,
// and the grip that plane can give. Shared so a dozer, a grader and the
// ute agree on what "too steep" means.
//
// The pose is the plane through the contact patch, lifted so a crest under
// the middle cannot put the belly through the snow. Callers plant on it
// directly. A low-pass here was the sink on the way up a slope and the
// float over a crest: the filtered height lagged the ground, and the
// filtered pitch kept pushing back after the slope had already flattened.
//
// Grip is mu * weight * n.y (n.y is the cosine of the true slope, pitch and
// roll together). What gravity does not spend on the heading is left for
// the side-slope; the rest accelerates down the fall line.

#include <math.h>

#include "racer_terrain.hpp"

namespace Racer {

struct SlopeFrame {
  float y, pitch, roll, ny;
};

inline float slopeNy(float pitch, float roll) {
  float sp = sinf(pitch), cp = cosf(pitch), sr = sinf(roll), cr = cosf(roll);
  float s = 1.0F - sp * sp * sr * sr;
  if (s < 1.0e-4F) s = 1.0e-4F;
  float ny = cp * cr / sqrtf(s);
  if (ny < 0.05F) ny = 0.05F;
  if (ny > 1.0F) ny = 1.0F;
  return ny;
}

// Raise the support so a straight contact patch is not below the ground
// at its centre or at the mid-points of each side. Ends stay where the
// corner fit put them unless the ground between them is higher (a crest
// or a pile). halfLen / halfWid are world units from the origin.
inline void slopeCrestLift(float x, float z, float yaw, float halfLen, float halfWid, float& y,
                           float pitch, float roll) {
  float sy = sinf(yaw), cy = cosf(yaw);
  float rx = cosf(yaw), rz = -sinf(yaw);
  const float fs[3] = {0.0F, 0.5F, -0.5F};
  for (int k = 0; k < 3; k++) {
    for (int side = -1; side <= 1; side += 2) {
      float f = fs[k] * halfLen;
      float r = static_cast<float>(side) * halfWid * (k == 0 ? 0.0F : 1.0F);
      float px = x + sy * f + rx * r;
      float pz = z + cy * f + rz * r;
      float g = Terrain::heightAt(px, pz);
      float plane = y + tanf(pitch) * f - tanf(roll) * r;
      if (g > plane) y += g - plane;
    }
  }
}

// Four corners: 0 front-left, 1 front-right, 2 rear-left, 3 rear-right.
// halfLen / halfWid are the front and right offsets in world units.
inline SlopeFrame slopeTracks(float x, float z, float yaw, float halfLen, float halfWid) {
  float sy = sinf(yaw), cy = cosf(yaw);
  float rx = cosf(yaw), rz = -sinf(yaw);
  float h[4];
  for (int i = 0; i < 4; i++) {
    float a = i < 2 ? halfLen : -halfLen;
    float b = (i & 1) ? halfWid : -halfWid;
    h[i] = Terrain::heightAt(x + sy * a + rx * b, z + cy * a + rz * b);
  }
  SlopeFrame s;
  s.y = 0.25F * (h[0] + h[1] + h[2] + h[3]);
  float len = halfLen * 2.0F;
  float wid = halfWid * 2.0F;
  if (len < 1.0e-3F) len = 1.0e-3F;
  if (wid < 1.0e-3F) wid = 1.0e-3F;
  s.pitch = atan2f(((h[0] + h[1]) - (h[2] + h[3])) * 0.5F, len);
  s.roll = atan2f(((h[0] + h[2]) - (h[1] + h[3])) * 0.5F, wid);
  s.ny = slopeNy(s.pitch, s.roll);
  slopeCrestLift(x, z, yaw, halfLen, halfWid, s.y, s.pitch, s.roll);
  return s;
}

// alongN > 0 resists forward motion (nose up). latN > 0 pulls to the right.
// muN is the most friction the patch can give (Newtons). The part of that
// budget the slope along the heading does not use is what holds the side.
inline void slopeSlideTick(float dt, float massKg, float muN, float alongN, float latN, float decel,
                           float& slideFwd, float& slideLat) {
  if (massKg < 1.0F) massKg = 1.0F;
  if (muN < 0.0F) muN = 0.0F;
  float used = fabsf(alongN) < muN ? fabsf(alongN) : muN;
  float latCap = muN * muN - used * used;
  latCap = latCap > 0.0F ? sqrtf(latCap) : 0.0F;
  float overL = fabsf(alongN) - muN;
  if (overL > 0.0F) {
    float down = alongN > 0.0F ? -1.0F : 1.0F;
    float v = slideFwd + down * (overL / massKg) * dt;
    slideFwd = v < -3.0F ? -3.0F : (v > 3.0F ? 3.0F : v);
  } else {
    float d = decel * dt;
    if (slideFwd > d) slideFwd -= d;
    else if (slideFwd < -d) slideFwd += d;
    else slideFwd = 0.0F;
  }
  float overS = fabsf(latN) - latCap;
  if (overS > 0.0F) {
    float dir = latN > 0.0F ? 1.0F : -1.0F;
    float v = slideLat + dir * (overS / massKg) * dt;
    slideLat = v < -3.0F ? -3.0F : (v > 3.0F ? 3.0F : v);
  } else {
    float d = decel * dt;
    if (slideLat > d) slideLat -= d;
    else if (slideLat < -d) slideLat += d;
    else slideLat = 0.0F;
  }
}

// fwdMs along the heading, latMs to the right, both metres per second.
inline void slopeMove(float yaw, float fwdMs, float latMs, float dt, float& x, float& z) {
  float kU = Terrain::kUnitsPerMetre;
  float sy = sinf(yaw), cy = cosf(yaw);
  x += (sy * fwdMs + cy * latMs) * kU * dt;
  z += (cy * fwdMs - sy * latMs) * kU * dt;
}


// hill-sweep: seat a planted machine's height on its ground plane through a
// critically damped follow (w rad/s) with the plane's own vertical speed
// fed forward, so it tracks a steady grade with no lag but does not pass on
// the kinks (a different tire or pad taking the lift, snow packing under
// it) as vertical shocks. Never more than floorDrop under the plane or
// 2 x floorDrop over it; a jump of 0.25 m or more (chunk regenerated) snaps.
struct SeatFollow {
  float y = 0.0F, vy = 0.0F, want = 0.0F, tv = 0.0F;
};

inline float seatFollow(SeatFollow& f, float want, float dt, float floorDrop, float snapJump, float w) {
  if (dt <= 0.0F || fabsf(want - f.want) > snapJump) {
    f.y = f.want = want;
    f.vy = f.tv = 0.0F;
    return want;
  }
  float tvNow = (want - f.want) / dt;
  f.want = want;
  f.tv += 0.10F * (tvNow - f.tv);
  float a = w * w * (want - f.y) + 2.0F * w * (f.tv - f.vy);
  f.vy += a * dt;
  f.y += f.vy * dt;
  if (f.y < want - floorDrop) {
    f.y = want - floorDrop;
    if (f.vy < f.tv) f.vy = f.tv;
  } else if (f.y > want + 2.0F * floorDrop) {
    f.y = want + 2.0F * floorDrop;
    if (f.vy > f.tv) f.vy = f.tv;
  }
  return f.y;
}

// machine-feel: a track frame's ground plane from five samples along each
// track's centre line (least squares), not the four corner points. A corner
// sample sat on the packing frontier (fresh snow one frame, the packed rut
// the next) or on a 10 cm rut wall, and every step went straight into the
// pose: the tracked machines bucked on flat snow. A sample more than
// kTol above the fitted plane (a lump, a crest, a pile) still lifts it, so
// the tracks never sink into something solid. The belly / side-midpoint
// crest lift stays as before.
inline SlopeFrame slopeTracksFit(float x, float z, float yaw, float halfLen, float halfWid) {
  constexpr int kN = 5;
  constexpr float kTolM = 0.015F;
  const float kTol = kTolM * Terrain::kUnitsPerMetre;
  float sy = sinf(yaw), cy = cosf(yaw);
  float rx = cosf(yaw), rz = -sinf(yaw);
  float hs[2][kN];
  float sumH = 0.0F, sumFH = 0.0F, sumF2 = 0.0F, sumRH = 0.0F, sumR2 = 0.0F;
  for (int side = 0; side < 2; side++) {
    float r = side ? halfWid : -halfWid;
    for (int i = 0; i < kN; i++) {
      float f = (-1.0F + 2.0F * static_cast<float>(i) / (kN - 1)) * halfLen;
      float h = Terrain::heightAt(x + sy * f + rx * r, z + cy * f + rz * r);
      hs[side][i] = h;
      sumH += h;
      sumFH += f * h;
      sumF2 += f * f;
      sumRH += r * h;
      sumR2 += r * r;
    }
  }
  float y = sumH / (2.0F * kN);
  float gf = sumF2 > 1.0e-6F ? sumFH / sumF2 : 0.0F;  // rise per unit forward
  float gr = sumR2 > 1.0e-6F ? sumRH / sumR2 : 0.0F;  // rise per unit right
  float lift = 0.0F;
  for (int side = 0; side < 2; side++) {
    float r = side ? halfWid : -halfWid;
    for (int i = 0; i < kN; i++) {
      float f = (-1.0F + 2.0F * static_cast<float>(i) / (kN - 1)) * halfLen;
      float ex = hs[side][i] - (y + gf * f + gr * r) - kTol;
      if (ex > lift) lift = ex;
    }
  }
  SlopeFrame s;
  s.y = y + lift;
  s.pitch = atanf(gf);
  s.roll = atanf(-gr);
  s.ny = slopeNy(s.pitch, s.roll);
  slopeCrestLift(x, z, yaw, halfLen, halfWid, s.y, s.pitch, s.roll);
  return s;
}

// machine-feel: a planted track frame's seat. Height through seatFollow
// (critically damped, the plane's own vertical speed fed forward, so a
// steady grade has no lag); pitch and roll through a short follow with
// their rate fed forward the same way. dt < 0 (placing) snaps.
struct TrackSeat {
  SeatFollow h, p, r;
  bool init = false;
};

inline void trackSeat(TrackSeat& t, const SlopeFrame& s, float dt, float& baseY, float& pitch, float& roll) {
  const float kU = Terrain::kUnitsPerMetre;
  if (dt <= 0.0F || !t.init) {
    t.h = SeatFollow();
    t.p = SeatFollow();
    t.r = SeatFollow();
    t.h.y = t.h.want = s.y;
    t.p.y = t.p.want = s.pitch;
    t.r.y = t.r.want = s.roll;
    t.init = true;
    baseY = s.y;
    pitch = s.pitch;
    roll = s.roll;
    return;
  }
  baseY = seatFollow(t.h, s.y, dt, 0.02F * kU, 0.25F * kU, 11.0F);
  pitch = seatFollow(t.p, s.pitch, dt, 0.05F, 0.25F, 13.0F);
  roll = seatFollow(t.r, s.roll, dt, 0.05F, 0.25F, 13.0F);
}
}  // namespace Racer
