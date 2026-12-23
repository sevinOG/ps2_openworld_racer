#include "racer_buggy.hpp"

#include <math.h>
#include <stdio.h>

using namespace Racer::Buggy;

namespace {

struct TestTerrain {
  int mode;  // 0=flat, 1=ramp, 2=whoops
  SurfaceKind surf;
};

float evalTerrain(float x, float z, SurfaceKind* surfOut, void* ctx) {
  auto* t = static_cast<TestTerrain*>(ctx);
  if (surfOut) *surfOut = t->surf;
  if (t->mode == 0) {
    return 0.0F;
  } else if (t->mode == 1) {
    // Smooth ramp from z=15..30 rising to height 3.8 u, then drop off to 0
    if (z >= 15.0F && z <= 30.0F) {
      float u = (z - 15.0F) / 15.0F;
      return 3.8F * u * u * (3.0F - 2.0F * u) * 0.5F + 1.9F * u;
    }
    return 0.0F;
  } else {
    // Rolling snow whoops
    return 0.45F * sinf(z * 0.45F) + 0.18F * cosf(x * 0.35F);
  }
}

void makeStockCorners(CornerConfig c[4]) {
  // Exact match to RacerGame::equipStockParts()
  // Front: spring=54, bump=34, rebound=62, travel=0.31, r=0.40, grip=1.18*(1-(-1/9)^2*0.45)=1.173
  // Rear:  spring=72, bump=40, rebound=72, travel=0.275, r=0.40, grip=1.02
  auto effK = [](float s, float sw, float p, float rp) {
    float tk = sw * (p / rp);
    return (s * tk) / (s + tk);
  };
  CornerConfig rear{72.0F, 40.0F, 72.0F, 0.275F, 0.40F, 1.02F,
                    effK(72.0F, 460.0F, 18.0F, 18.0F), 0.0F};
  CornerConfig front{54.0F, 34.0F, 62.0F, 0.31F, 0.40F, 1.1734F,
                     effK(54.0F, 420.0F, 16.0F, 18.0F), 0.0133F};
  c[0] = rear;
  c[1] = rear;
  c[2] = front;
  c[3] = front;
}

}  // namespace

int main() {
  CornerConfig corners[4];
  makeStockCorners(corners);
  WorldParams world{1220.0F, nullptr, 0};
  int fails = 0;

  // 1. Flat settle
  {
    TestTerrain terr{0, SurfaceSnow};
    State s{};
    reset(&s, 0.0F, 0.70F, 0.0F, 0.0F);
    Input in{};
    in.swayFront = in.swayRear = true;
    for (int f = 0; f < 180; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
    }
    bool ok = finiteState(s) && s.groundedCount == 4 &&
              fabsf(s.vy) < 0.05F && s.y > 0.35F && s.y < 0.52F;
    printf("[1] SETTLE: y=%.3f vy=%.4f pitch=%.4f roll=%.4f comp=[%.3f,%.3f,%.3f,%.3f] gnd=%d %s\n",
           s.y, s.vy, s.pitch, s.roll,
           s.wheels[0].compression, s.wheels[1].compression,
           s.wheels[2].compression, s.wheels[3].compression,
           s.groundedCount, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 2. Acceleration & Gears across Snow / Packed Snow / Soil
  float distSurf[3] = {0, 0, 0};
  const char* sNames[3] = {"SNOW", "PACKED", "SOIL"};
  SurfaceKind sKinds[3] = {SurfaceSnow, SurfacePackedSnow, SurfaceSoil};
  for (int k = 0; k < 3; k++) {
    TestTerrain terr{0, sKinds[k]};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    Input in{};
    in.throttle = 1.0F;
    in.swayFront = in.swayRear = true;
    int maxGear = 1;
    float maxSpd = 0.0F;
    float maxPitch = 0.0F;
    for (int f = 0; f < 480; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      if (s.gear > maxGear) maxGear = s.gear;
      if (s.forwardSpeed > maxSpd) maxSpd = s.forwardSpeed;
      if (s.pitch > maxPitch) maxPitch = s.pitch;
    }
    distSurf[k] = s.z;
    bool ok = finiteState(s) && maxGear >= 3 && maxSpd > 16.0F && maxSpd < 34.0F;
    printf("[2] ACCEL %-6s: z=%.1f vMax=%.2f u/s (%.1f m/s) gear=%d/%d rpm=%.0f squatPitch=%.3f %s\n",
           sNames[k], s.z, maxSpd, maxSpd / 1.22F, s.gear, maxGear, s.engineRpm, maxPitch,
           ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }
  {
    bool ok = (distSurf[2] > distSurf[1] && distSurf[1] > distSurf[0]);
    printf("[2b] SURFACE ORDER: snow=%.1f < packed=%.1f < soil=%.1f %s\n",
           distSurf[0], distSurf[1], distSurf[2], ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 3. Braking (nose dive) & Reverse
  {
    TestTerrain terr{0, SurfaceSnow};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    s.vz = 18.0F;
    for (int i = 0; i < 4; i++) s.wheels[i].omega = 18.0F / 0.40F;
    Input in{};
    in.brake = 1.0F;
    in.swayFront = in.swayRear = true;
    float minPitch = 0.0F;
    bool reversed = false;
    for (int f = 0; f < 300; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      if (s.pitch < minPitch) minPitch = s.pitch;
      if (s.gear == -1 && s.forwardSpeed < -2.0F) reversed = true;
    }
    bool ok = finiteState(s) && minPitch < -0.015F && reversed && s.forwardSpeed < -3.0F;
    printf("[3] BRAKE+REV: minPitch=%.4f finalV=%.2f gear=%d %s\n",
           minPitch, s.forwardSpeed, s.gear, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 4. Cornering weight transfer + Sway bar comparison
  {
    float peakRoll[2] = {0.0F, 0.0F};
    float fzRatio = 1.0F;
    for (int sway = 0; sway < 2; sway++) {
      TestTerrain terr{0, SurfaceSoil};
      State s{};
      reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
      s.vz = 16.0F;
      for (int i = 0; i < 4; i++) s.wheels[i].omega = 16.0F / 0.40F;
      Input in{};
      in.throttle = 0.45F;
      in.steer = -0.75F;  // steerAngle > 0 -> turn right -> outside is LEFT (0, 2)
      in.swayFront = in.swayRear = (sway == 1);
      for (int f = 0; f < 150; f++) {
        step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
        if (fabsf(s.roll) > peakRoll[sway]) peakRoll[sway] = fabsf(s.roll);
        if (sway == 1 && f == 50) {
          float fzL = s.wheels[0].normalLoad + s.wheels[2].normalLoad;
          float fzR = s.wheels[1].normalLoad + s.wheels[3].normalLoad;
          if (fzR > 0.01F) fzRatio = fzL / fzR;
        }
      }
    }
    bool ok = (fzRatio > 1.10F) && (peakRoll[1] < peakRoll[0]);
    printf("[4] CORNER+SWAY: rollFree=%.4f rollLocked=%.4f FzOut/In=%.2f %s\n",
           peakRoll[0], peakRoll[1], fzRatio, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 5. Handbrake slide
  {
    TestTerrain terr{0, SurfaceSnow};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    s.vz = 18.0F;
    for (int i = 0; i < 4; i++) s.wheels[i].omega = 18.0F / 0.40F;
    Input in{};
    in.steer = -0.85F;
    in.handbrake = true;
    in.swayFront = in.swayRear = true;
    float maxLat = 0.0F;
    float maxYawRate = 0.0F;
    for (int f = 0; f < 120; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      if (fabsf(s.lateralSpeed) > maxLat) maxLat = fabsf(s.lateralSpeed);
      if (fabsf(s.yawRate) > maxYawRate) maxYawRate = fabsf(s.yawRate);
    }
    bool ok = finiteState(s) && maxLat > 2.5F && maxYawRate > 0.8F;
    printf("[5] HANDBRAKE: maxLat=%.2f u/s maxYawRate=%.2f rad/s yaw=%.2f %s\n",
           maxLat, maxYawRate, s.yaw, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 6. Ramp jump, airtime, wheel droop & landing
  {
    TestTerrain terr{1, SurfacePackedSnow};
    State s{};
    reset(&s, 0.0F, 0.42F, -18.0F, 0.0F);
    Input in{};
    in.throttle = 1.0F;
    in.swayFront = in.swayRear = true;
    float maxAir = 0.0F, maxY = 0.0F, minAirComp = 1.0F, maxLandComp = 0.0F;
    bool landed = false;
    bool wasAir = false;
    for (int f = 0; f < 420; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      if (s.airTime > maxAir) maxAir = s.airTime;
      if (s.y > maxY) maxY = s.y;
      if (s.groundedCount == 0) {
        wasAir = true;
        for (int i = 0; i < 4; i++)
          if (s.wheels[i].compression < minAirComp) minAirComp = s.wheels[i].compression;
      } else if (wasAir) {
        landed = true;
        for (int i = 0; i < 4; i++)
          if (s.wheels[i].compression > maxLandComp) maxLandComp = s.wheels[i].compression;
      }
    }
    bool ok = finiteState(s) && maxAir > 0.30F && landed && minAirComp < 0.02F && s.y > 0.25F;
    printf("[6] JUMP: maxAir=%.2fs maxY=%.2f minAirComp=%.3f maxLandComp=%.3f endY=%.2f %s\n",
           maxAir, maxY, minAirComp, maxLandComp, s.y, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 7. Rollover & auto-recovery
  {
    TestTerrain terr{0, SurfaceSnow};
    State s{};
    reset(&s, 0.0F, 1.60F, 0.0F, 0.0F);
    s.roll = 3.10F;  // upside down
    Input in{};
    in.swayFront = in.swayRear = true;
    bool righted = false;
    float rightTime = 0.0F;
    for (int f = 0; f < 300; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      if (s.justRighted && !righted) {
        righted = true;
        rightTime = f / 60.0F;
      }
    }
    float fwd[3], right[3], up[3];
    basis(s.yaw, s.pitch, s.roll, fwd, right, up);
    bool ok = finiteState(s) && righted && up[1] > 0.90F;
    printf("[7] ROLLOVER: righted=%d at t=%.2fs endUpY=%.3f endY=%.2f invT=%.2f spd=%.2f %s\n",
           righted ? 1 : 0, rightTime, up[1], s.y, s.invertedTime,
           sqrtf(s.vx * s.vx + s.vz * s.vz), ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 8. World obstacle collision
  {
    TestTerrain terr{0, SurfaceSnow};
    Obstacle obs[1] = {{0.0F, 14.0F, 2.2F}};
    WorldParams wObs{1220.0F, obs, 1};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    s.vz = 15.0F;
    for (int i = 0; i < 4; i++) s.wheels[i].omega = 15.0F / 0.40F;
    Input in{};
    in.throttle = 0.5F;
    in.swayFront = in.swayRear = true;
    float minDist = 999.0F;
    for (int f = 0; f < 180; f++) {
      step(&s, 1.0F / 60.0F, in, corners, wObs, evalTerrain, &terr);
      float d = sqrtf((s.x - obs[0].x) * (s.x - obs[0].x) +
                      (s.z - obs[0].z) * (s.z - obs[0].z));
      if (d < minDist) minDist = d;
    }
    bool ok = finiteState(s) && minDist >= (1.95F + 2.2F - 0.05F);
    printf("[8] OBSTACLE: minDist=%.2f (minAllowed=%.2f) endZ=%.2f endV=%.2f %s\n",
           minDist, 1.95F + 2.2F, s.z, s.forwardSpeed, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 9. Frame-rate independence (30 Hz vs 60 Hz vs 120 Hz)
  {
    TestTerrain terr{2, SurfaceSnow};
    float hz[3] = {30.0F, 60.0F, 120.0F};
    State out[3]{};
    for (int k = 0; k < 3; k++) {
      reset(&out[k], 0.0F, 0.45F, 0.0F, 0.0F);
      Input in{};
      in.throttle = 0.85F;
      in.steer = -0.30F;
      in.swayFront = in.swayRear = true;
      int frames = static_cast<int>(hz[k] * 3.0F);
      for (int f = 0; f < frames; f++) {
        step(&out[k], 1.0F / hz[k], in, corners, world, evalTerrain, &terr);
      }
    }
    float dz = fabsf(out[0].z - out[1].z) + fabsf(out[1].z - out[2].z);
    float dyaw = fabsf(out[0].yaw - out[1].yaw) + fabsf(out[1].yaw - out[2].yaw);
    bool ok = (dz < 0.05F && dyaw < 0.01F);
    printf("[9] TIMESTEP (30/60/120Hz): z=[%.3f,%.3f,%.3f] yaw=[%.4f,%.4f,%.4f] %s\n",
           out[0].z, out[1].z, out[2].z, out[0].yaw, out[1].yaw, out[2].yaw,
           ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 10. Anti-rollover: a flat, full-lock turn at speed stays on its wheels.
  {
    TestTerrain terr{0, SurfaceRock};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    s.vz = 20.0F;
    for (int i = 0; i < 4; i++) s.wheels[i].omega = 20.0F / 0.40F;
    Input in{};
    in.throttle = 0.70F;
    in.steer = -1.0F;
    in.swayFront = in.swayRear = true;
    float peakRoll = 0.0F;
    float minUp = 1.0F;
    bool flipped = false;
    for (int f = 0; f < 180; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      if (fabsf(s.roll) > peakRoll) peakRoll = fabsf(s.roll);
      float fwd[3], right[3], up[3];
      basis(s.yaw, s.pitch, s.roll, fwd, right, up);
      if (up[1] < minUp) minUp = up[1];
      if (up[1] < 0.35F || fabsf(s.roll) > 1.05F) flipped = true;
    }
    bool ok = finiteState(s) && !flipped && minUp > 0.70F && peakRoll < 0.55F;
    printf("[10] ANTI-ROLL: peakRoll=%.3f minUp=%.3f flipped=%d endUp check %s\n",
           peakRoll, minUp, flipped ? 1 : 0, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 11. Ice grip is clearly lower than packed trail.
  {
    float dist[2] = {0, 0};
    float lat[2] = {0, 0};
    SurfaceKind kinds[2] = {SurfacePackedSnow, SurfaceIce};
    for (int k = 0; k < 2; k++) {
      TestTerrain terr{0, kinds[k]};
      State s{};
      reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
      Input in{};
      in.throttle = 1.0F;
      in.swayFront = in.swayRear = true;
      for (int f = 0; f < 240; f++) {
        step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
      }
      dist[k] = s.z;
      s.vz = 14.0F;
      s.vx = 0.0F;
      for (int i = 0; i < 4; i++) s.wheels[i].omega = 14.0F / 0.40F;
      in.throttle = 0.25F;
      in.steer = -0.80F;
      float maxLat = 0.0F;
      for (int f = 0; f < 90; f++) {
        step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
        if (fabsf(s.lateralSpeed) > maxLat) maxLat = fabsf(s.lateralSpeed);
      }
      lat[k] = maxLat;
    }
    bool ok = dist[0] > dist[1] + 4.0F && lat[1] > lat[0] + 0.35F;
    printf("[11] ICE GRIP: packedZ=%.1f iceZ=%.1f packedLat=%.2f iceLat=%.2f %s\n",
           dist[0], dist[1], lat[0], lat[1], ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 12. A 0.1 s frame hitch must not explode the chassis.
  {
    TestTerrain terr{0, SurfaceSnow};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    Input in{};
    in.throttle = 1.0F;
    in.swayFront = in.swayRear = true;
    for (int f = 0; f < 90; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
    }
    float y0 = s.y;
    float spd0 = fabsf(s.forwardSpeed);
    step(&s, 0.10F, in, corners, world, evalTerrain, &terr);
    bool ok = finiteState(s) && s.y > 0.20F && s.y < 1.20F &&
              fabsf(s.forwardSpeed) < 42.5F && fabsf(s.y - y0) < 0.80F &&
              fabsf(s.forwardSpeed) < spd0 + 8.0F;
    printf("[12] DT SPIKE 0.1s: y=%.3f v=%.2f finite=%d %s\n",
           s.y, s.forwardSpeed, finiteState(s) ? 1 : 0, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 13. Teleport / reseat: rates die and the chassis sits on the new ground.
  {
    TestTerrain terr{2, SurfaceSnow};
    State s{};
    reset(&s, 0.0F, 0.42F, 0.0F, 0.0F);
    Input in{};
    in.throttle = 1.0F;
    in.swayFront = in.swayRear = true;
    for (int f = 0; f < 120; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
    }
    reseat(&s, 40.0F, -25.0F, 0.7F, corners, evalTerrain, &terr);
    float g = evalTerrain(40.0F, -25.0F, nullptr, &terr);
    bool halted = fabsf(s.vx) < 1.0e-4F && fabsf(s.vy) < 1.0e-4F &&
                  fabsf(s.vz) < 1.0e-4F && fabsf(s.yawRate) < 1.0e-4F;
    bool placed = fabsf(s.x - 40.0F) < 0.01F && fabsf(s.z + 25.0F) < 0.01F &&
                  fabsf(s.y - (g + 0.40F)) < 0.08F;
    for (int f = 0; f < 30; f++) {
      Input park{};
      park.swayFront = park.swayRear = true;
      step(&s, 1.0F / 60.0F, park, corners, world, evalTerrain, &terr);
    }
    bool ok = finiteState(s) && halted && placed && s.groundedCount >= 3 &&
              fabsf(s.forwardSpeed) < 1.5F;
    printf("[13] TELEPORT: x=%.2f z=%.2f y=%.3f gnd=%d v=%.2f %s\n",
           s.x, s.z, s.y, s.groundedCount, s.forwardSpeed, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  // 14. NaN injection recovers to a finite pose on terrain.
  {
    TestTerrain terr{0, SurfaceSnow};
    State s{};
    reset(&s, 2.0F, 0.42F, 3.0F, 0.2F);
    Input in{};
    in.swayFront = in.swayRear = true;
    for (int f = 0; f < 60; f++) {
      step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
    }
    float safeX = s.x;
    float safeZ = s.z;
    s.x = nanf("");
    s.vx = nanf("");
    s.yaw = nanf("");
    s.wheels[0].omega = nanf("");
    step(&s, 1.0F / 60.0F, in, corners, world, evalTerrain, &terr);
    bool ok = finiteState(s) && s.y > 0.20F && s.y < 0.80F &&
              fabsf(s.x - safeX) < 2.0F && fabsf(s.z - safeZ) < 2.0F;
    printf("[14] NAN RECOVER: x=%.2f z=%.2f y=%.3f finite=%d %s\n",
           s.x, s.z, s.y, finiteState(s) ? 1 : 0, ok ? "PASS" : "FAIL");
    if (!ok) fails++;
  }

  printf("\nSUMMARY: %d failures\n", fails);
  return fails;
}
