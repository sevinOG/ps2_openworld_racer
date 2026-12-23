#pragma once
// Lightweight EE frame profiler. On by default; build with -DRACER_PROF=0
// to compile it out. Overlay starts hidden (L3+R3 toggles it).
// -DRACER_PROF_LOG prints one RACERPROF summary line per second.

#ifndef RACER_PROF
#define RACER_PROF 1
#endif

#if RACER_PROF

#include <tyra>

namespace Racer {
namespace Prof {

void beginFrame();
void endFrame();
void add(const char* name, unsigned cycles);
// L3+R3 toggles the overlay. Call once per frame after the pad is updated.
void pollPad(Tyra::Engine* engine);
// True while both sticks are clicked in, so L3 / R3 actions can wait.
bool blockSticks();
bool overlayVisible();
// Record screen text into the current Lines batch. Call after Lines::begin
// and before Lines::flush. No-op while the overlay is hidden.
void drawOverlay();

class Scope {
 public:
  explicit Scope(const char* n) : name(n), t0(cycles()) {}
  ~Scope() { add(name, cycles() - t0); }

 private:
  const char* name;
  unsigned t0;
  static unsigned cycles() {
    unsigned c;
    asm volatile("mfc0 %0, $9" : "=r"(c));
    return c;
  }
};

}  // namespace Prof
}  // namespace Racer

#define PROF_SCOPE(name) ::Racer::Prof::Scope _profScope##__LINE__(name)
#define RACER_PROF_BEGIN() ::Racer::Prof::beginFrame()
#define RACER_PROF_END() ::Racer::Prof::endFrame()
#define RACER_PROF_POLL(engine) ::Racer::Prof::pollPad(engine)
#define RACER_PROF_BLOCK_STICKS() ::Racer::Prof::blockSticks()
#define RACER_PROF_OVERLAY() ::Racer::Prof::drawOverlay()

#else

#define PROF_SCOPE(name) ((void)0)
#define RACER_PROF_BEGIN() ((void)0)
#define RACER_PROF_END() ((void)0)
#define RACER_PROF_POLL(engine) ((void)0)
#define RACER_PROF_BLOCK_STICKS() (false)
#define RACER_PROF_OVERLAY() ((void)0)

#endif
