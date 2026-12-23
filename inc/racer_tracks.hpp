#pragma once
// Buggy / ute tire tracks pressed into the snow, plus a light wheel kick-up.
//
// On by default. Build with -DRACER_BUGGY_TRACKS=0 to compile the system out.
// Independent of RACER_V4_SPRAY (that flag stays off).
//
// Marks live in a fixed ring: each driven wheel stamps a short quad when it
// has rolled far enough. Alpha fades with age and with distance from the
// car. Snow puffs spawn only while sliding or accelerating, from a small
// pool. No per-frame heap traffic.

#ifndef RACER_BUGGY_TRACKS
#define RACER_BUGGY_TRACKS 1
#endif

namespace Tyra {
class StaticPipeline;
class Vec4;
}  // namespace Tyra

namespace Racer {
namespace Tracks {

#if RACER_BUGGY_TRACKS
void init();
// Once per presented frame. driving is true while the player is in the ute.
void tick(float dt, float carX, float carZ, float yaw, float speed, float slideFwd,
          float slideLat, float yawRate, bool driving);
// After the ground, before machines: blended quads on the snow.
void draw(Tyra::StaticPipeline* stapip, const Tyra::Vec4& eye);
bool pending();
#else
inline void init() {}
inline void tick(float, float, float, float, float, float, float, float, bool) {}
inline void draw(Tyra::StaticPipeline*, const Tyra::Vec4&) {}
inline bool pending() { return false; }
#endif

}  // namespace Tracks
}  // namespace Racer
