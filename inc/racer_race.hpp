#pragma once
// Grand Alpine Loop time trial for the buggy. Gates are line arches only:
// they are not registered as colliders. Best lap and splits stay in RAM.

namespace Racer {
namespace Race {

constexpr int kCheckpointN = 10;

struct Gate {
  float x, z, yaw, halfW;
};

// Gate 0 is start/finish. Gates 1..kCheckpointN are the ordered checkpoints.
const Gate& gate(int i);
int gateCount();

void resetSession();
// Call once per sim step while the buggy is the active vehicle.
void update(float dt, float x, float z, bool inBuggy);

bool racing();
int nextIndex();  // 1..kCheckpointN, or 0 for the finish gate
float lapTime();
float bestLap();  // < 0 if none
float lastSplitDelta();  // seconds, valid after a counted checkpoint
bool haveSplit();

void drawGates();

}  // namespace Race
}  // namespace Racer
