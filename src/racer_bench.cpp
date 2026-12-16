// Compiled only in RACER_BENCH test builds (see inc/racer_bench.hpp).
#ifdef RACER_BENCH
#include "racer_bench.hpp"
#include <stdio.h>

namespace Racer {
namespace Bench {
namespace {
constexpr float kMsPerCyc = 1000.0F / 294912000.0F;
constexpr float kWindowMs = 5000.0F;
// Sections reported (indexes into RacerGame::testCostPrev).
constexpr int kSec[5] = {4, 1, 2, 7, 8};
struct Acc {
  int frames = 0, slow = 0, cpuHigh = 0;
  float ms = 0.0F, cpu = 0.0F, cpuMax = 0.0F;
  float sec[5] = {0, 0, 0, 0, 0}, secMax[5] = {0, 0, 0, 0, 0};
  void add(float f, float c, const unsigned int* cost) {
    frames++;
    ms += f;
    cpu += c;
    if (c > cpuMax) cpuMax = c;
    if (f > 17.5F) slow++;
    if (c > 16.0F) cpuHigh++;
    for (int i = 0; i < 5; i++) {
      float s = static_cast<float>(cost[kSec[i]]) * kMsPerCyc;
      sec[i] += s;
      if (s > secMax[i]) secMax[i] = s;
    }
  }
};
Acc win, tot;
unsigned int gPrev[8];
float gMax[8], gSlow[8];
int gSlowN = 0;
int windows = 0;
int skipped = 0;
// Integer printf (hundredths) keeps the print itself cheap on the EE.
int h(float v) { return static_cast<int>(v * 100.0F + 0.5F); }
void line(const char* tag, const Acc& a) {
  int n = a.frames > 0 ? a.frames : 1;
  float fn = static_cast<float>(n);
  printf("%s frames=%d slow=%d cpu>16=%d cpu avg=%d max=%d | ground %d/%d machine %d/%d service %d/%d draw %d/%d flush %d/%d (avg/max, 1/100 ms)\n",
         tag, a.frames, a.slow, a.cpuHigh, h(a.cpu / fn), h(a.cpuMax), h(a.sec[0] / fn), h(a.secMax[0]),
         h(a.sec[1] / fn), h(a.secMax[1]), h(a.sec[2] / fn), h(a.secMax[2]), h(a.sec[3] / fn), h(a.secMax[3]),
         h(a.sec[4] / fn), h(a.secMax[4]));
}
}  // namespace

unsigned int gGround[8];
void note(float frameMs, float cpuMs, const unsigned int* cost, bool skip) {
  unsigned int g[8];
  for (int i = 0; i < 8; i++) { g[i] = gPrev[i]; gPrev[i] = gGround[i]; }
  if (!skip && frameMs > 0.0F && frameMs < 500.0F) {
    for (int i = 0; i < 8; i++) {
      float v = static_cast<float>(g[i]) * kMsPerCyc;
      if (v > gMax[i]) gMax[i] = v;
      if (cpuMs > 16.0F) gSlow[i] += v;
    }
    if (cpuMs > 16.0F) gSlowN++;
  }
  if (skip || frameMs <= 0.0F || frameMs > 500.0F) {
    skipped++;
    return;
  }
  win.add(frameMs, cpuMs, cost);
  tot.add(frameMs, cpuMs, cost);
  if (win.ms >= kWindowMs) {
    windows++;
    char tag[32];
    snprintf(tag, sizeof(tag), "BENCH w%02d", windows);
    line(tag, win);
    line("BENCH total", tot);
    bool any = false;
    for (int i = 0; i < 8; i++) any = any || gMax[i] > 0.0F;
    float sn = gSlowN > 0 ? static_cast<float>(gSlowN) : 1.0F;
    if (any) printf("BENCHG refresh/ringfix/outer/pack/editmesh/send/all/fine max %d %d %d %d %d %d %d %d | in cpu>16 frames (%d) avg %d %d %d %d %d %d %d %d\n",
           h(gMax[0]), h(gMax[1]), h(gMax[2]), h(gMax[3]), h(gMax[4]), h(gMax[5]), h(gMax[6]), h(gMax[7]), gSlowN,
           h(gSlow[0] / sn), h(gSlow[1] / sn), h(gSlow[2] / sn), h(gSlow[3] / sn), h(gSlow[4] / sn), h(gSlow[5] / sn), h(gSlow[6] / sn), h(gSlow[7] / sn));
    for (int i = 0; i < 8; i++) { gMax[i] = 0.0F; gSlow[i] = 0.0F; }
    gSlowN = 0;
    win = Acc();
  }
}
}  // namespace Bench
}  // namespace Racer
#endif  // RACER_BENCH
