#pragma once
// RACER_TEST_HILL=<n> (test-only): seated in machine n (1 skid steer,
// 2 loader, 3 dozer, 4 grader, 5 dump truck) at the foot of the slope
// north-east of the yard, (45, 4) heading 60 degrees, full forward. It
// rises to a 26 degree pitch for ~30 m. One line a second to the log.
#include <stdio.h>
#include <math.h>

namespace Racer {

constexpr float kHillX = 45.0F, kHillZ = 4.0F, kHillYaw = 1.0472F;

inline void hillLog(const char* who, float x, float y, float z, float pitch, float vMs, const char* st, float dt) {
  static float t = 0.0F, next = 0.0F;
  t += dt;
  if (t < next) return;
  next += 1.0F;
  float d = ((x - kHillX) * sinf(kHillYaw) + (z - kHillZ) * cosf(kHillYaw)) / 1.22F;
  printf("HILL %s t=%.0f dist=%.1fm y=%.2f pitch=%.1f v=%.2f %s\n", who, t, d, y, pitch * 57.2958F, vMs, st);
}

}  // namespace Racer
