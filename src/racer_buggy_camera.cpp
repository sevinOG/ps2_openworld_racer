#include "racer_buggy_camera.hpp"

#include "racer_terrain.hpp"

#include <math.h>

namespace Racer {
namespace BuggyCam {

namespace {

constexpr float kDist = 13.5F;
constexpr float kHeight = 2.2F;
constexpr float kLookY = 0.62F;
constexpr float kLookAhead = 0.20F;
constexpr float kMinLookAhead = 1.2F;
constexpr float kMaxLookAhead = 6.5F;
constexpr float kClear = 1.25F;
constexpr float kPosK = 42.0F;
constexpr float kPosD = 12.5F;
constexpr float kPosKYAir = 16.0F;
constexpr float kPosDYAir = 8.0F;
constexpr float kLookK = 56.0F;
constexpr float kLookD = 14.0F;
constexpr float kFollowAir = 3.2F;
constexpr float kFollowGnd = 14.0F;
constexpr float kLandLag = 0.42F;
constexpr float kShakeCap = 0.26F;
constexpr float kShakeGain = 0.028F;
constexpr float kShakeDecay = 7.5F;
constexpr float kShakeHz = 36.0F;
constexpr float kLandMin = 1.1F;

void spring3(float* x, float* y, float* z, float* vx, float* vy, float* vz,
             float tx, float ty, float tz, float k, float d, float ky, float dy,
             float dt) {
  float ax = k * (tx - *x) - d * (*vx);
  float ay = ky * (ty - *y) - dy * (*vy);
  float az = k * (tz - *z) - d * (*vz);
  *vx += ax * dt;
  *vy += ay * dt;
  *vz += az * dt;
  *x += *vx * dt;
  *y += *vy * dt;
  *z += *vz * dt;
}

void liftOverTerrain(State* s) {
  float g = Terrain::heightAt(s->x, s->z) + kClear;
  if (s->y < g) {
    s->y = g;
    if (s->vy < 0.0F) s->vy = 0.0F;
  }
  // Keep the far half of the sight line above the ground so a chase cam
  // backed into a rise still sees the buggy.
  for (int k = 1; k <= 4; k++) {
    float t = 0.18F * static_cast<float>(k);
    float px = s->x + (s->lx - s->x) * t;
    float pz = s->z + (s->lz - s->z) * t;
    float py = s->y + (s->ly - s->y) * t;
    float gh = Terrain::heightAt(px, pz) + 0.45F;
    if (gh > py) {
      float need = (gh - py) / (1.0F - t);
      s->y += need;
      if (s->vy < 0.0F) s->vy *= 0.35F;
    }
  }
}

void desiredPose(const Target* t, float followY, float* ex, float* ey, float* ez,
                 float* lx, float* ly, float* lz) {
  float yaw = t->lookYaw;
  float pitch = t->lookPitch;
  if (pitch > 1.15F) pitch = 1.15F;
  if (pitch < -0.35F) pitch = -0.35F;
  float cp = cosf(pitch);
  float sp = sinf(pitch);
  float cy = cosf(yaw);
  float sy = sinf(yaw);

  float height = followY + kHeight + sp * kDist * 0.35F;
  if (height < followY + 1.6F) height = followY + 1.6F;
  *ex = t->x - sy * cp * kDist;
  *ey = height;
  *ez = t->z - cy * cp * kDist;

  float spd = sqrtf(t->vx * t->vx + t->vz * t->vz);
  float ahead = spd * kLookAhead;
  if (ahead < kMinLookAhead && spd > 1.5F) ahead = kMinLookAhead;
  if (ahead > kMaxLookAhead) ahead = kMaxLookAhead;
  float inv = (spd > 0.35F) ? (1.0F / spd) : 0.0F;
  float ax = (spd > 0.35F) ? t->vx * inv : sinf(t->yaw);
  float az = (spd > 0.35F) ? t->vz * inv : cosf(t->yaw);
  *lx = t->x + ax * ahead;
  *ly = followY + kLookY + t->vy * 0.08F;
  *lz = t->z + az * ahead;
}

}  // namespace

void reset(State* s, const Target* t) {
  if (!s || !t) return;
  s->followY = t->y;
  float ex, ey, ez, lx, ly, lz;
  desiredPose(t, s->followY, &ex, &ey, &ez, &lx, &ly, &lz);
  s->x = ex;
  s->y = ey;
  s->z = ez;
  s->lx = lx;
  s->ly = ly;
  s->lz = lz;
  s->vx = s->vy = s->vz = 0.0F;
  s->lvx = s->lvy = s->lvz = 0.0F;
  s->shake = 0.0F;
  s->shakeT = 0.0F;
  s->shakePh = 0.0F;
  s->fallPeak = 0.0F;
  s->shakeX = s->shakeY = s->shakeZ = 0.0F;
  s->wasAir = t->airborne;
  s->primed = 1;
  liftOverTerrain(s);
}

void update(State* s, const Target* t, float dt) {
  if (!s || !t) return;
  if (dt < 0.001F) dt = 0.001F;
  if (dt > 0.05F) dt = 0.05F;
  if (!s->primed) reset(s, t);

  if (t->airborne) {
    float fall = t->vy < 0.0F ? -t->vy : 0.0F;
    if (fall > s->fallPeak) s->fallPeak = fall;
  } else if (s->wasAir) {
    float impact = t->landImpact;
    if (s->fallPeak > impact) impact = s->fallPeak;
    if (impact < 0.0F) impact = 0.0F;
    if (impact > kLandMin) {
      float amp = impact * kShakeGain;
      if (amp > kShakeCap) amp = kShakeCap;
      if (amp > s->shake) s->shake = amp;
      s->shakeT = 0.28F;
    }
    s->fallPeak = 0.0F;
  }
  s->wasAir = t->airborne;

  float followRate = t->airborne ? kFollowAir : kFollowGnd;
  float posK = kPosK;
  float posD = kPosD;
  float ky = t->airborne ? kPosKYAir : kPosK;
  float dy = t->airborne ? kPosDYAir : kPosD;
  if (s->shakeT > 0.0F) {
    followRate *= kLandLag;
    posK *= kLandLag;
    ky *= kLandLag;
  }
  float blend = 1.0F - expf(-followRate * dt);
  s->followY += (t->y - s->followY) * blend;

  float ex, ey, ez, lx, ly, lz;
  desiredPose(t, s->followY, &ex, &ey, &ez, &lx, &ly, &lz);

  spring3(&s->x, &s->y, &s->z, &s->vx, &s->vy, &s->vz, ex, ey, ez, posK, posD,
          ky, dy, dt);
  spring3(&s->lx, &s->ly, &s->lz, &s->lvx, &s->lvy, &s->lvz, lx, ly, lz, kLookK,
          kLookD, kLookK, kLookD, dt);

  liftOverTerrain(s);

  s->shakeX = s->shakeY = s->shakeZ = 0.0F;
  if (s->shakeT > 0.0F || s->shake > 0.002F) {
    s->shakeT -= dt;
    if (s->shakeT < 0.0F) s->shakeT = 0.0F;
    s->shake *= expf(-kShakeDecay * dt);
    if (s->shake < 0.002F) s->shake = 0.0F;
    s->shakePh += dt * kShakeHz;
    float env = s->shake;
    s->shakeX = sinf(s->shakePh) * env;
    s->shakeY = sinf(s->shakePh * 1.37F + 0.6F) * env * 0.72F;
    s->shakeZ = cosf(s->shakePh * 0.91F) * env * 0.55F;
  }

  // Stay behind the buggy: if the spring overshoots through the chassis,
  // push the eye back out along the look heading.
  float dx = s->x - t->x;
  float dz = s->z - t->z;
  float dist = sqrtf(dx * dx + dz * dz);
  if (dist < 6.0F) {
    float yaw = t->lookYaw;
    float sy = sinf(yaw);
    float cy = cosf(yaw);
    s->x = t->x - sy * 6.0F;
    s->z = t->z - cy * 6.0F;
    s->vx *= 0.4F;
    s->vz *= 0.4F;
    liftOverTerrain(s);
  }
}

}  // namespace BuggyCam
}  // namespace Racer
