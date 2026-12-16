#pragma once
// Repeatable frame-time benchmark (test builds only): -DRACER_BENCH with a
// scripted test such as -DRACER_TEST_DOZER -DRACER_TERRAIN_AWAY. Every ~5 s
// of game time one BENCH line is printed with that window's numbers and the
// run totals so far, so the last line is the summary. Away test build:
//   EXTRA_CFLAGS="-DRACER_TEST_DOZER -DRACER_TERRAIN_AWAY -DRACER_BENCH" ./scripts/build.sh
//
//   slow   = frames over 17.5 ms (missed a vsync at 60 Hz)
//   cpu>16 = frames whose EE work (loop start to endFrame) passed 16 ms
//   sections: ground, machine (update incl. slump), service, draw, flush (ms)
namespace Racer {
namespace Bench {
// frameMs/cpuMs of the loop just timed; cost = its 12 section cycle counts
// (RacerGame::testCostPrev). skip: the loop was test instrumentation.
void note(float frameMs, float cpuMs, const unsigned int* cost, bool skip);
// Optional ground sub-section cycles of the current frame. Nothing fills it
// by default; a ground diagnostic build can add cyc() laps into it
// (refresh, ringfix, outer, pack, editmesh, send, all, fine).
// BENCHG lines print only when something was filled.
extern unsigned int gGround[8];
}  // namespace Bench
}  // namespace Racer
