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

#ifdef RACER_PROFILE

#include <stdio.h>
#include <tyra>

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

  // Call once per frame right after the vsync/flip lap.
  void endFrame() {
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
      frames++;
      if (frames >= kProfWindow) report();
    }
    started = true;
    lastFlushes = util ? util->statFlushes : 0;
    lastVisible = util ? util->statLinesVisible : 0;
    linesThisFrame = 0;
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
  unsigned long long sumLines = 0, sumFlushes = 0, sumVisible = 0;
  unsigned int lastFlushes = 0, lastVisible = 0;
  bool started = false;
  unsigned int tyraFpsMin = 1000, tyraFpsMax = 0;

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
           " tyraFps=%u..%u\n",
           reports, n, ms100(sumFrame, n) / 100, ms100(sumFrame, n) % 100,
           ms100(mxFrame, 1) / 100, ms100(mxFrame, 1) % 100,
           ms100(sumWork, n) / 100, ms100(sumWork, n) % 100,
           ms100(mxWork, 1) / 100, ms100(mxWork, 1) % 100, hist[0], hist[1],
           hist[2], hist[3], static_cast<unsigned int>(sumLines / n), mxLines,
           static_cast<unsigned int>(sumVisible / n),
           static_cast<unsigned int>(sumFlushes / n), tyraFpsMin, tyraFpsMax);
    printf("PROF #%u ms avg/max:", reports);
    for (int i = 0; i < ProfCount; i++) {
      int a = ms100(sum[i], n), m = ms100(mx[i], 1);
      printf(" %s %d.%02d/%d.%02d", names[i], a / 100, a % 100, m / 100,
             m % 100);
    }
    printf("\n");
    fflush(stdout);
    reports++;
    frames = 0;
    sumFrame = sumWork = 0;
    mxFrame = mxWork = 0;
    sumLines = sumFlushes = sumVisible = 0;
    mxLines = 0;
    tyraFpsMin = 1000;
    tyraFpsMax = 0;
    for (int i = 0; i < ProfCount; i++) sum[i] = mx[i] = 0;
    for (int i = 0; i < 4; i++) hist[i] = 0;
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
