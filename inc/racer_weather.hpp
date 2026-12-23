#pragma once
// Light falling snow around the camera. On by default; build with
// -DRACER_WEATHER_SNOW=0 to leave it out. Fixed pool, no per-frame heap.

#ifndef RACER_WEATHER_SNOW
#define RACER_WEATHER_SNOW 1
#endif

#include <tyra>

namespace Racer {
namespace Weather {

void init();
// Advance the pool and draw blended streaks. Call while StaPip is active,
// before endRender().
void updateAndDraw(Tyra::StaticPipeline* stapip);

}  // namespace Weather
}  // namespace Racer
