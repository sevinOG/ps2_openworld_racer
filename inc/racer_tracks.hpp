#pragma once
// Snow marks: ute tire tracks, digging-machine tracks, penguin footprints,
// plus a light ute wheel kick-up.
//
// RACER_BUGGY_TRACKS is on by default (ute marks). Build with
// -DRACER_BUGGY_TRACKS=0 to compile the whole system out.
// RACER_WORLD_TRACKS is the sibling flag, also on by default: crawler bands
// for the excavator and dozer, tire marks for the loader and skid steer,
// and alternating penguin prints on snow. -DRACER_WORLD_TRACKS=0 keeps only
// the ute marks.
// Independent of RACER_V4_SPRAY (that flag stays off).
//
// All marks share one ring of about 256 quads. The oldest stamp is recycled
// first. Alpha fades with age and with distance from the camera. No
// per-frame heap traffic. Terrain is only read, never edited.

#ifndef RACER_BUGGY_TRACKS
#define RACER_BUGGY_TRACKS 1
#endif
#ifndef RACER_WORLD_TRACKS
#define RACER_WORLD_TRACKS 1
#endif

namespace Tyra {
class StaticPipeline;
class Vec4;
}  // namespace Tyra

namespace Racer {
namespace Tracks {

#if RACER_BUGGY_TRACKS
// One rigid-body tire contact. Marks stamp only while grounded; puffs scale
// with slipRatio and slipAngle from the same wheel.
struct WheelContact {
  float x, y, z;
  float slipRatio;
  float slipAngle;
  bool grounded;
};

void init();
// Drop ute stamp history so a teleport or seat swap cannot draw a streak.
void clearContacts();
// Once per presented frame. driving is true while the player is in the buggy.
// wheels[4] are the physics contacts (RL, RR, FL, FR).
void tick(float dt, float yaw, bool driving, const WheelContact wheels[4]);
#if RACER_WORLD_TRACKS
// Same frame, after the machines and the walker have moved. wheelXZ is the
// loader's four contact centres (x,z pairs, RL RR FL FR).
void tickWorld(float dt, bool onFoot, bool grounded, float footX, float footZ, float footYaw,
               float exX, float exZ, float exYaw, float dzX, float dzZ, float dzYaw,
               const float* loaderWheelXZ, float skX, float skZ, float skYaw);
#endif
// After the ground, before machines: blended quads on the snow.
void draw(Tyra::StaticPipeline* stapip, const Tyra::Vec4& eye);
bool pending();
#else
inline void init() {}
inline void clearContacts() {}
inline void tick(float, float, bool, const void*) {}
inline void draw(Tyra::StaticPipeline*, const Tyra::Vec4&) {}
inline bool pending() { return false; }
#endif

}  // namespace Tracks
}  // namespace Racer
