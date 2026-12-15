#include <tyra>
#include "racer_game.hpp"

int main() {
  Tyra::EngineOptions options;
  options.showSplash = false;
#if defined(RACER_TEST_TRACE) || defined(RACER_TEST_FP) ||      \
    defined(RACER_TEST_SCOOP) || defined(RACER_TEST_DUMP) ||    \
    defined(RACER_TEST_LOADER) || defined(RACER_TEST_DRIVE) ||  \
    defined(RACER_TEST_BENCH) || defined(RACER_TEST_CAR) ||     \
    defined(RACER_TEST_FPCAR) || defined(RACER_TEST_EXCAV) || \
    defined(RACER_TEST_DAMAGE) || defined(RACER_TEST_DEPOT) || \
    defined(RACER_TEST_ADT) || defined(RACER_TEST_STREAM) || \
    defined(RACER_TEST_DOZER) || defined(RACER_TEST_BACKDRAG) || \
    defined(RACER_TEST_HILL) || defined(RACER_TEST_SPILL)
  // Scripted runs must not trap if the pad is missing or not a DualShock.
  options.padContinueOnAssert = true;
#endif
  Tyra::Engine engine(options);
  Racer::RacerGame game(&engine);
  engine.run(&game);
  return 0;
}
