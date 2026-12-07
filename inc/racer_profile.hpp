#pragma once
// Lightweight frame profiler, compiled in only with -DRACER_PROFILE.
//
// The frame is a timeline of laps: PROF_LAP(section) charges the EE cycles
// since the previous lap to `section`. Line batches flushed inside a lap
// (pushLine flushes every kLineBatchMax lines) are moved out of that section
// into ProfFlush, so draw sections show their own CPU cost only. Every
// kProfWindow frames one summary is printf'd to the EE console (PCSX2:
// Logging > EE Console, ends up in emulog.txt).
//
// Times are EE cycles (COP0 Count, 294.912 MHz) printed as milliseconds.
// With the same flag, Tyra's plumbing counters (patches/tyra-instrument.patch)
// are sampled into a second line, PROF2, once per window. sleep is
// Threading::switchThread on the main thread only. pad / pad_max are
// Pad::update.

#ifdef RACER_PROFILE

#include <stdio.h>
#include <tyra>
#include "debug/tyra_prof.hpp"

namespace Racer {

enum ProfSection {
  ProfEngine = 0,  // outside loop(): pad.update, info.update
  ProfUpdate,      // look, enter/exit, on-foot, craft, camera
  ProfPhysics,     // car + cubes
  ProfBegin,       // beginFrame + usePipeline
  ProfWorld,
  ProfBench,
  ProfCubes,
  ProfCar,         // body, hubs, arms, shocks, wheels
  ProfDrive,       // drivetrain mockup
  ProfPlayer,
  ProfHelp,
  ProfFlush,       // all line batches (transform, clip, packet, DMA)
  ProfVsync,       // endFrame: wait for vsync + flip
  ProfCount
};

class Profiler {
 public:
  static constexpr float kCyclesPerMs = 294912.0F;
  static constexpr int kProfWindow = 180;

  void attach(Tyra::Renderer3DUtility* u) { util = u; }

  static unsigned int cycles() {
    unsigned int c;
    asm volatile("mfc0 %0, $9" : "=r"(c));
    return c;
  }

  // Charge the time since the previous lap to `s` (flushes to ProfFlush).
  void lap(ProfSection s) {
    unsigned int now = cycles();
    unsigned int fc = util ? util->statFlushCycles : 0;
    unsigned int flush = fc - lastFlush;
    unsigned int span = now - last;
    if (flush > span) flush = span;
    cur[s] += span - flush;
    cur[ProfFlush] += flush;
    last = now;
    lastFlush = fc;
  }

  void countLine() { linesThisFrame++; }

  // What Tyra's info.getFps() reports (the old source of dt), for checking.
  void noteTyraFps(unsigned int f) {
    if (f < tyraFpsMin) tyraFpsMin = f;
    if (f > tyraFpsMax) tyraFpsMax = f;
  }

  // EE cycles inside renderer.beginFrame / endFrame this frame.
  void noteBeginFrame(unsigned int cycles) { beginCur += cycles; }
  void noteEndFrame(unsigned int cycles) { endCur += cycles; }

  // Geometry chains rebuilt this frame. 0 on a still camera once the ring
  // and outer caches are full and nothing was edited. Not a Tyra counter,
  // so it is not a now[] slot.
  void noteChains(unsigned int n) { chainsCur = n; }

  // 1 when this binary was built with RACER_GROUND_LINES. The flush number
  // to record is `flush` on the PROF line: once with lattice=0 (the
  // default) and once with lattice=1.
  void noteLattice(unsigned int on) { latticeOn = on; }

  // Ground frustum: patches and groups not submitted, and VU kicks that
  // were. Averages land on the PROF line as culled= and gkicks=.
  void noteGround(unsigned int culled, unsigned int kicks) {
    sumCulled += culled;
    sumKicks += kicks;
  }

  // Call once per frame right after the vsync/flip lap.
  void endFrame() {
    samplePlumb();
    unsigned int frame = 0;
    for (int i = 0; i < ProfCount; i++) frame += cur[i];
    unsigned int work = frame - cur[ProfVsync];
    if (started) {
      for (int i = 0; i < ProfCount; i++) {
        sum[i] += cur[i];
        if (cur[i] > mx[i]) mx[i] = cur[i];
      }
      sumFrame += frame;
      sumWork += work;
      if (frame > mxFrame) mxFrame = frame;
      if (work > mxWork) mxWork = work;
      // Frame period in vsyncs (NTSC 59.94 Hz = 4.92M cycles).
      unsigned int vs = (frame + 2460000U) / 4920000U;
      if (vs < 1) vs = 1;
      if (vs > 4) vs = 4;
      hist[vs - 1]++;
      unsigned int f = util ? util->statFlushes : 0;
      unsigned int lv = util ? util->statLinesVisible : 0;
      sumFlushes += f - lastFlushes;
      sumVisible += lv - lastVisible;
      sumLines += linesThisFrame;
      if (linesThisFrame > mxLines) mxLines = linesThisFrame;
      sumChains += chainsCur;
      frames++;
      if (frames >= kProfWindow) report();
    }
    started = true;
    lastFlushes = util ? util->statFlushes : 0;
    lastVisible = util ? util->statLinesVisible : 0;
    linesThisFrame = 0;
    chainsCur = 0;
    for (int i = 0; i < ProfCount; i++) cur[i] = 0;
  }

 private:
  Tyra::Renderer3DUtility* util = nullptr;
  unsigned int last = 0, lastFlush = 0;
  unsigned int cur[ProfCount] = {};
  unsigned int sum[ProfCount] = {};
  unsigned int mx[ProfCount] = {};
  unsigned long long sumFrame = 0, sumWork = 0;
  unsigned int mxFrame = 0, mxWork = 0;
  unsigned int hist[4] = {};
  unsigned int frames = 0, reports = 0;
  unsigned int linesThisFrame = 0, mxLines = 0;
  unsigned int chainsCur = 0;
  unsigned int latticeOn = 0;
  unsigned long long sumCulled = 0, sumKicks = 0;
  unsigned long long sumLines = 0, sumFlushes = 0, sumVisible = 0;
  unsigned long long sumChains = 0;
  unsigned int lastFlushes = 0, lastVisible = 0;
  bool started = false;
  unsigned int tyraFpsMin = 1000, tyraFpsMax = 0;

  // Deltas of the engine's monotonic counters, plus the begin/end laps.
  struct Plumb {
    unsigned long long vif1 = 0, gif = 0, flushN = 0, flushC = 0;
    unsigned long long draw = 0, clearW = 0, sleepC = 0, pad = 0;
    unsigned long long kicks = 0, pkgs = 0, renders = 0, bytes = 0;
    unsigned long long flushes = 0;
    unsigned long long begin = 0, end = 0;
  };
  Plumb plumb;
  // now[] in samplePlumb() has one initializer per slot. kPlumbN is that
  // count; the static_assert there fails if a counter is added to only one
  // of them (the RACER_PROFILE bug where now[11] had 12 initializers).
  static constexpr int kPlumbN = 13;
  unsigned int baseP[kPlumbN] = {};
  unsigned int beginCur = 0, endCur = 0;
  unsigned int padMax = 0;

  void samplePlumb() {
    unsigned int now[] = {tyra_prof_vif1_wait,
                          tyra_prof_gif_wait,
                          tyra_prof_flushcache_n,
                          tyra_prof_flushcache_cycles,
                          tyra_prof_draw_finish_wait,
                          tyra_prof_clear_wait,
                          tyra_prof_sleep_cycles,
                          tyra_prof_kicks,
                          tyra_prof_packages,
                          tyra_prof_render_calls,
                          tyra_prof_bytes_dma,
                          tyra_prof_pad_cycles,
                          tyra_prof_render_flushes};
    static_assert(sizeof(now) / sizeof(now[0]) == kPlumbN,
                  "PROF2 now[] initializer count must match baseP[]");
    if (started) {
      plumb.vif1 += now[0] - baseP[0];
      plumb.gif += now[1] - baseP[1];
      plumb.flushN += now[2] - baseP[2];
      plumb.flushC += now[3] - baseP[3];
      plumb.draw += now[4] - baseP[4];
      plumb.clearW += now[5] - baseP[5];
      plumb.sleepC += now[6] - baseP[6];
      plumb.kicks += now[7] - baseP[7];
      plumb.pkgs += now[8] - baseP[8];
      plumb.renders += now[9] - baseP[9];
      plumb.bytes += now[10] - baseP[10];
      unsigned int padDelta = now[11] - baseP[11];
      plumb.pad += padDelta;
      if (padDelta > padMax) padMax = padDelta;
      plumb.flushes += now[12] - baseP[12];
      plumb.begin += beginCur;
      plumb.end += endCur;
    }
    for (int i = 0; i < kPlumbN; i++) baseP[i] = now[i];
    beginCur = 0;
    endCur = 0;
  }

  static int ms100(unsigned long long cyc, unsigned int n) {
    // hundredths of a millisecond, integer printf only
    return static_cast<int>((cyc * 100ULL) / (294912ULL * n));
  }

  void report() {
    static const char* names[ProfCount] = {
        "engine", "update", "physics", "begin", "world",  "bench", "cubes",
        "car",    "drive",  "player",  "help",  "flush",  "vsync"};
    unsigned int n = frames;
    printf("PROF #%u frames=%u avg=%d.%02dms max=%d.%02dms work avg=%d.%02d max=%d.%02d"
           " vsyncs[1]=%u [2]=%u [3]=%u [4+]=%u lines=%u max=%u visible=%u flushes=%u"
           " tyraFps=%u..%u lattice=%u culled=%u gkicks=%u\n",
           reports, n, ms100(sumFrame, n) / 100, ms100(sumFrame, n) % 100,
           ms100(mxFrame, 1) / 100, ms100(mxFrame, 1) % 100,
           ms100(sumWork, n) / 100, ms100(sumWork, n) % 100,
           ms100(mxWork, 1) / 100, ms100(mxWork, 1) % 100, hist[0], hist[1],
           hist[2], hist[3], static_cast<unsigned int>(sumLines / n), mxLines,
           static_cast<unsigned int>(sumVisible / n),
           static_cast<unsigned int>(sumFlushes / n), tyraFpsMin, tyraFpsMax,
           latticeOn, static_cast<unsigned int>(sumCulled / n),
           static_cast<unsigned int>(sumKicks / n));
    printf("PROF #%u ms avg/max:", reports);
    for (int i = 0; i < ProfCount; i++) {
      int a = ms100(sum[i], n), m = ms100(mx[i], 1);
      printf(" %s %d.%02d/%d.%02d", names[i], a / 100, a % 100, m / 100,
             m % 100);
    }
    printf("\n");
    unsigned long long dma = plumb.vif1 + plumb.gif;
    int bf = ms100(plumb.begin, n);
    int sl = ms100(plumb.sleepC, n);
    int pd = ms100(plumb.pad, n);
    int px = ms100(padMax, 1);
    int cw = ms100(plumb.clearW, n);
    int dw = ms100(dma, n);
    int v1 = ms100(plumb.vif1, n);
    int gf = ms100(plumb.gif, n);
    int fc = ms100(plumb.flushC, n);
    int df = ms100(plumb.draw, n);
    int ef = ms100(plumb.end, n);
    printf(
        "PROF2 #%u beginframe=%d.%02d sleep=%d.%02d pad=%d.%02d pad_max=%d.%02d "
        "clear_wait=%d.%02d "
        "dma_wait=%d.%02d (vif1=%d.%02d gif=%d.%02d) flushcache_n=%u "
        "flushcache=%d.%02d draw_finish_wait=%d.%02d kicks=%u packages=%u "
        "render_calls=%u render_flushes=%u chains_rebuilt=%u bytes_dma=%u "
        "endframe=%d.%02d\n",
        reports, bf / 100, bf % 100, sl / 100, sl % 100, pd / 100, pd % 100,
        px / 100, px % 100, cw / 100, cw % 100,
        dw / 100, dw % 100, v1 / 100, v1 % 100, gf / 100, gf % 100,
        static_cast<unsigned int>(plumb.flushN / n), fc / 100, fc % 100,
        df / 100, df % 100, static_cast<unsigned int>(plumb.kicks / n),
        static_cast<unsigned int>(plumb.pkgs / n),
        static_cast<unsigned int>(plumb.renders / n),
        static_cast<unsigned int>(plumb.flushes / n),
        static_cast<unsigned int>(sumChains / n),
        static_cast<unsigned int>(plumb.bytes / n), ef / 100, ef % 100);
    fflush(stdout);
    reports++;
    frames = 0;
    sumFrame = sumWork = 0;
    mxFrame = mxWork = 0;
    sumLines = sumFlushes = sumVisible = sumChains = 0;
    sumCulled = sumKicks = 0;
    mxLines = 0;
    tyraFpsMin = 1000;
    tyraFpsMax = 0;
    for (int i = 0; i < ProfCount; i++) sum[i] = mx[i] = 0;
    for (int i = 0; i < 4; i++) hist[i] = 0;
    plumb = Plumb();
    padMax = 0;
  }
};

extern Profiler gProf;

}  // namespace Racer

#define PROF_LAP(s) ::Racer::gProf.lap(::Racer::s)
#define PROF_LINE() ::Racer::gProf.countLine()
#define PROF_NOTE_TYRA_FPS(f) ::Racer::gProf.noteTyraFps(f)
#define PROF_END_FRAME() ::Racer::gProf.endFrame()
#else
#define PROF_LAP(s) ((void)0)
#define PROF_LINE() ((void)0)
#define PROF_NOTE_TYRA_FPS(f) ((void)0)
#define PROF_END_FRAME() ((void)0)
#endif
