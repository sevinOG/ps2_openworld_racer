#include "racer_solid.hpp"
#include "racer_terrain_tex.hpp"  // V2 terrain texture
#ifdef RACER_V2_TEXDEMO
#include "racer_terrain_tex.hpp"
#endif
#include "racer_solidkit.hpp"
#include "racer_game.hpp"
#include "racer_buggy_tuning.hpp"
#ifdef RACER_TEST_HILL
#include "racer_hilltest.hpp"
#endif
#include "bench_trace.hpp"
#include "gfx/racer_linemodel.hpp"
#include "gfx/racer_sky.hpp"
#include "racer_profile.hpp"
#include "racer_prof.hpp"
#include "debug/tyra_prof.hpp"
#include "racer_cooling.hpp"
#include "racer_slope.hpp"
#include "racer_systems.hpp"
#include "racer_terrain.hpp"
#include "racer_landmarks.hpp"
#include "racer_world.hpp"
#include "racer_hud.hpp"
#include "racer_tracks.hpp"
#include "racer_race.hpp"
#include "racer_audio.hpp"
#include "racer_buggy_hud.hpp"
#ifdef RACER_BENCH
#include "racer_bench.hpp"
#endif
#ifdef RACER_TEST_STREAM
#include "racer_memcard.hpp"
#endif

#include <math.h>
#include <new>
#include <stdio.h>
#include <string.h>
#if defined(RACER_TEST_TRACE) || defined(RACER_TEST_FP) || \
    defined(RACER_TEST_SCOOP) || defined(RACER_TEST_DUMP) || defined(RACER_TEST_LOADER)
#include <stdio.h>
#endif
#ifdef RACER_CAP_FIELDS
#include <graph.h>
#endif


namespace Racer {

#ifdef RACER_PROFILE
Profiler gProf;
#endif

using Tyra::CameraInfo3D;
using Tyra::Color;
using Tyra::Engine;
using Tyra::Math;
using Tyra::Vec4;
namespace {
float buggyTerrainFn(float x, float z, Buggy::SurfaceKind* surfOut, void*);
}

// World half-extent lives in racer_world.hpp (2000 m -> 4 x 4 km, 4x playable area).
constexpr float kWorld = World::kHalfUnits;
constexpr float kWalk = 9.0F;
constexpr float kLookYaw = 2.6F;
constexpr float kLookPitch = 2.0F;
constexpr float kCarAccel = 20.0F;
constexpr float kCarBrake = 28.0F;
constexpr float kCarReverse = 10.0F;
constexpr float kCarDrag = 1.2F;
// Left-stick turning in third person was too twitchy. Both turn rates are
// now 0.65x what they were (car: kSteer 2.1 -> 1.37 rad/s at full lock; on
// foot: the camera follow that swings the view around 16 -> 10.4), and
// turnShape() eases small stick deflections on top of that.
constexpr float kSteer = 1.37F;
constexpr float kFootFollow = 10.4F;
// On-foot third person used to snap playerYaw to the left-stick move
// direction every frame (atan2 of the camera-relative walk vector). The
// chase camera is glued behind that facing (kFootFollow), so even a small
// deflection spun the penguin and the view instantly. Turn toward the
// move heading instead, shortest arc, at this capped rate (210 deg/s).
// A 0.3*x + 0.7*x^3 curve on the heading error (full rate at 90 deg)
// keeps small adjustments from sitting on the cap: cap*dt is only a few
// degrees per frame, so a raw clamp would be full speed for almost any
// off-forward stick once the camera has followed. Vehicles use kSteer,
// not this; tweak kFootYawRate if the walker still feels off.
constexpr float kFootYawRate = 3.665F;  // 210 deg/s
// First person: eye height above the feet (the penguin's eyes sit at ~1.6),
// right-stick look speed at full deflection (rad/s), pitch limit (85 deg),
// and the stick deadzone used for first-person move and look.
constexpr float kFpEye = 1.6F;
constexpr float kFpYawRate = 2.6F;
constexpr float kFpPitchRate = 1.9F;
constexpr float kFpPitchMax = 1.4835F;
constexpr float kFpDeadzone = 0.12F;
// Tyra's line clipper puts the near plane ~10 units out (clipMargin -10).
// Machine lines use the first-person margin in every camera, so a chase
// view still draws the hood. RACER_EE_LINES keeps the old split.
constexpr float kFpClipMargin = -0.4F;
constexpr float kTpClipMargin = -10.0F;
constexpr float kEnterDist = 3.0F;  // from the car centre (cab)
constexpr float kGravity = 15.0F;
constexpr float kGroundFric = 5.5F;
constexpr float kAirDrag = 0.4F;
constexpr float kWheelRadius = 0.40F;
// Car-local datum: v = 0 is the wheel-centre height at the design (static)
// ride height, so carPos sits level with the hubs and the ground is
// kWheelRadius below it. kStrut is the design wheel offset from carPos plus
// the static sag the springs settle into (kDesignSag).
constexpr float kStrut = 0.06F;
constexpr float kDesignSag = 0.06F;
// Scale: 1 m = ~1.22 units (set by the old 0.84 u, ~0.686 m G78-14 tyres).
// The ute is an El Camino-style body on Mazda RX-8 (SE3P) dimensions:
// wheelbase 2.70 m -> 3.294 u, length 4.43 m -> 5.404 u over the bumpers
// (front overhang 0.86 m -> 1.049 u, rear 0.87 m -> 1.061 u; bumper tips at
// z +2.519 / -2.885), width 1.77 m -> 2.16 u, roof 1.34 m -> 1.64 u, track
// 1.50 m -> 1.83 u (the RX-8's rear track is 5 mm wider; both use the front
// value), tyres 225/45R18 (0.66 m -> 0.80 u across). The axles are placed
// around the unchanged cab, so carPos is 0.177 ahead of mid-wheelbase.
constexpr float kHalfTrack = 0.915F;
constexpr float kAxleFrontZ = 1.47F;
constexpr float kAxleRearZ = -1.824F;
constexpr float kWheelbase = kAxleFrontZ - kAxleRearZ;
// Corners 0/1 rear, 2/3 front; even = -x side, odd = +x side.
constexpr float kWheelX[4] = {-kHalfTrack, kHalfTrack, -kHalfTrack, kHalfTrack};
constexpr float kWheelZ[4] = {kAxleRearZ, kAxleRearZ, kAxleFrontZ,
                              kAxleFrontZ};
// Driver seat (left-hand drive; the car's +right vector is the driver's
// side), the seated driver's feet, the cockpit eye and the door point where
// the penguin gets in and out.
constexpr float kSeatX = 0.40F;
constexpr float kSeatFeetZ = -0.41F;
constexpr float kCockpitEyeY = 0.98F;
constexpr float kCockpitEyeZ = -0.31F;
constexpr float kDoorX = 1.84F;
constexpr float kDoorZ = 0.00F;
constexpr float kDoorReach = 2.2F;
constexpr float kWaxDraw = 1.0F;
constexpr float kWaxCopy = 2.0F;
constexpr float kWaxWeld = 1.0F;
constexpr float kBenchHalf = 2.0F;  // 4x4 table, larger than four wheel diameters
// Per-frame smoothing constants and the glitch flicker used to be tuned in
// frames; they are now time-based and match how they behaved at this rate.
constexpr float kFeelHz = 30.0F;
// EE clock (COP0 Count) and the NTSC field rate, for frame timing.
constexpr float kEeHz = 294912000.0F;
constexpr float kFieldHz = 59.94F;
// GS z units (32-bit z buffer) every crayon line is pulled toward the camera.
constexpr unsigned int kLineDepthBias = 4096;

namespace {
inline unsigned int eeCycles();
}
#ifdef RACER_LOADER_TEST
#define TCOST(i) testCost(i)
#else
#define TCOST(i) ((void)0)
#endif
// Ground tile/contour crayon lines (drawWorld). Off by default: they cost
// about 1.2 ms of EE in the dump test. Vehicle and object lines stay on.
// Define RACER_GROUND_LINES=1 to bring the lattice back.
#ifndef RACER_GROUND_LINES
#define RACER_GROUND_LINES 0
#endif
namespace {
inline unsigned int eeCycles() {
  unsigned int c;
  asm volatile("mfc0 %0, $9" : "=r"(c));
  return c;
}
#ifdef RACER_TEST_CAR
// Test camera loop (testCarCamera): kTestCarViews views, kTestCarViewSecs
// each: 0 orbit front 3/4, 1 front axle straight on, 2 side profile, 3 rear
// 3/4 looking into the bed, 4 top-down, 5 high 3/4 body hidden, 6 side body
// hidden, 7 rear 3/4 body hidden, 8 front corner straight on, 9 front
// cooling stack body hidden, 10 side pods and their plumbing body hidden,
// then body hidden: 11 accessory belt and hydraulic pump (rear 3/4), 12
// front axle motor, 13 rear axle motor, 14 battery and wiring, 15 top-down,
// then the anti-roll bars with the sides moving opposite (body hidden): 16
// front bar connected, 17 front disconnected, 18 rear connected, 19 rear
// disconnected.
constexpr int kTestCarViews = 20;
constexpr float kTestCarViewSecs = 8.0F;
int testCarView(float clock) {
  int k = static_cast<int>(
      fmodf(clock, kTestCarViewSecs * kTestCarViews) / kTestCarViewSecs);
  return k < kTestCarViews ? k : kTestCarViews - 1;
}
#endif
}  // namespace

void RacerGame::carBasis(Vec4* fwd, Vec4* right, Vec4* up) const {
  float cy = Math::cos(carYaw);
  float sy = Math::sin(carYaw);
  float cp = Math::cos(carPitch);
  float sp = Math::sin(carPitch);
  float cr = Math::cos(carRoll);
  float sr = Math::sin(carRoll);
  Vec4 f(sy, 0.0F, cy);
  Vec4 r(cy, 0.0F, -sy);
  Vec4 u(0.0F, 1.0F, 0.0F);
  Vec4 f2(f.x * cp + u.x * sp, f.y * cp + u.y * sp, f.z * cp + u.z * sp);
  Vec4 u2(u.x * cp - f.x * sp, u.y * cp - f.y * sp, u.z * cp - f.z * sp);
  Vec4 r2(r.x * cr - u2.x * sr, r.y * cr - u2.y * sr, r.z * cr - u2.z * sr);
  // forward x right = up. The other cross flipped the whole buggy.
  Vec4 u3 = f2.cross(r2);
  u3.normalize();
  f2.normalize();
  r2 = u3.cross(f2);
  r2.normalize();
  *fwd = f2;
  *right = r2;
  *up = u3;
}

// Heights of the snow grid's vertices, filled once in init(). The grid only
// ever draws points on a 4-unit lattice (12-unit tiles split in 3), and the
// focus used to be clamped to +-180, so x and z stayed within +-240: lattice
// indices -60..60. The world is bigger now: past the lattice gridHeight()
// reads Terrain::heightAt (the generator plus any edits), same picture. Filled from Terrain::generator(), the old
// analytic formula, so untouched ground draws bit-identical to before;
// lattice points inside edited terrain chunks read the live columns.
namespace {
constexpr int kGridHalf = 60;
constexpr int kGridSide = kGridHalf * 2 + 1;
constexpr float kGridStep = 4.0F;
float gGridHeight[kGridSide * kGridSide];

inline float gridHeight(int ix, int iz) {
  float x = static_cast<float>(ix) * kGridStep;
  float z = static_cast<float>(iz) * kGridStep;
  if (ix < -kGridHalf || ix > kGridHalf || iz < -kGridHalf || iz > kGridHalf) {
    return Terrain::heightAt(x, z);
  }
  if (Terrain::anyEdits() && Terrain::editedAt(x, z)) {
    return Terrain::heightAt(x, z);
  }
  return gGridHeight[(iz + kGridHalf) * kGridSide + (ix + kGridHalf)];
}
}  // namespace

// GroundRenderer's mesh buffers are ~2.4MB. RacerGame is an automatic in
// main(), so a value member put them in main's stack frame. The bytes are
// .bss. init() placement-news the object (not a global constructor) before
// Terrain::init(); ground.init() stays after Terrain::init(). The reference
// is bound to that storage; no method runs until after the placement new.
namespace {
alignas(GroundRenderer) unsigned char gGroundMem[sizeof(GroundRenderer)];
int gGroundBuilt = 0;

GroundRenderer& groundAlias() {
  return *reinterpret_cast<GroundRenderer*>(gGroundMem);
}
}  // namespace

RacerGame::RacerGame(Engine* t_engine)
    : engine(t_engine),
      inCar(false),
      playerYaw(0.0F),
      carYaw(0.0F),
      carSpeed(0.0F),
      camYaw(0.0F),
      camPitch(0.42F),
      steerAngle(0.0F),
      wheelSpin(0.0F),
      carPitch(0.0F),
      carRoll(0.0F),
      carVelY(0.0F),
      pitchVel(0.0F),
      rollVel(0.0F),
      playerPos(0.0F, 0.0F, -20.0F),
      carPos(5.0F, 0.0F, 3.0F),
      camPos(0.0F, 12.0F, -40.0F),
      camLook(0.0F, 2.0F, 0.0F),
      ground(groundAlias()) {}

void RacerGame::initCubes() {
  const float s = 1.5F;
  const float gap = 0.1F;
  const float ox = 18.0F;
  const float oz = 14.0F;
  const float step = s * 2.0F + gap;
  const float base = Terrain::heightAt(ox, oz);
  int n = 0;
  for (int iz = 0; iz < 2; iz++) {
    for (int ix = 0; ix < 2; ix++) {
      cubes[n].pos = Vec4(ox + (ix - 0.5F) * step, base,
                          oz + (iz - 0.5F) * step);
      cubes[n].vel = Vec4(0.0F, 0.0F, 0.0F);
      cubes[n].size = s;
      n++;
    }
  }
  for (int i = 0; i < 2; i++) {
    cubes[n].pos = Vec4(ox + (i - 0.5F) * step, base + s * 2.0F, oz);
    cubes[n].vel = Vec4(0.0F, 0.0F, 0.0F);
    cubes[n].size = s;
    n++;
  }
  cubes[n].pos = Vec4(ox, base + s * 4.0F, oz);
  cubes[n].vel = Vec4(0.0F, 0.0F, 0.0F);
  cubes[n].size = s;
}

void RacerGame::init() {
  if (!gGroundBuilt) {
    new (gGroundMem) GroundRenderer();
    gGroundBuilt = 1;
  }
  engine->renderer.setClearScreenColor(Color(176.0F, 174.0F, 202.0F));  // V1: snow tone, so sub-pixel terrain cracks read as snow, not lavender
  engine->renderer.core.renderer3D.setFov(62.0F);
  // usePipeline() uploads VU1 programs on the first frame. Without this
  // the static pipeline's DMA path is uninitialized and the GS never
  // presents a frame after the Tyra splash.
  stapip.setRenderer(&engine->renderer.core);
  equipStockParts();
#ifdef RACER_TEST_STREAM
  // Before the first frame: loading the IOP modules takes a while.
  MemCard::init();
  if (!MemCard::available() && MemCard::unformatted()) MemCard::formatCard();
#endif
  Terrain::init();
  Tracks::init();
  Audio::init();  // burn/A1: silent if audio init fails
  ground.init();
  ground.bindCore(&engine->renderer.core);
  for (int iz = -kGridHalf; iz <= kGridHalf; iz++) {
    for (int ix = -kGridHalf; ix <= kGridHalf; ix++) {
      gGridHeight[(iz + kGridHalf) * kGridSide + (ix + kGridHalf)] =
          Terrain::generator(static_cast<float>(ix) * kGridStep,
                             static_cast<float>(iz) * kGridStep);
    }
  }
  benchPos = Vec4(-8.0F, 0.0F, -18.0F);
  benchPos.y = Terrain::heightAt(benchPos.x, benchPos.z);
  // M10 depot bay, beside the bench, open at its -z end (driven in going +z).
  bayPos = Vec4(benchPos.x + 8.0F, 0.0F, benchPos.z + 3.0F);
  bayPos.y = Terrain::heightAt(bayPos.x, bayPos.z);
  carPos.y = Terrain::heightAt(carPos.x, carPos.z) + kWheelRadius + kStrut -
             kDesignSag;
  Buggy::reset(&buggy, carPos.x, carPos.y, carPos.z, carYaw);
  {
    Buggy::CornerConfig settleCfg[4];
    buildBuggyCorners(settleCfg);
    Buggy::settleWheels(&buggy, settleCfg, buggyTerrainFn, nullptr);
  }
  playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
  initCubes();
  // The wheel loader parks on the flattest open ground near spawn, facing
  // +z into undisturbed snow.
  loader.place(26.0F, 2.0F, 0.0F, corners[2].tire.radius);
  // The excavator (M7) parks left of it, facing the same way.
  excav.place(20.0F, -8.0F, 0.0F);
  // The dozer (M8) parks right of the loader, facing the same way.
  dozer.place(34.0F, -8.0F, 0.0F);
  // The skid steer (M13a) parks left of the excavator, facing the same way.
  skid.place(13.0F, -8.0F, 0.0F);
  // The motor grader (M13b) parks behind the skid steer, facing the same way.
  grader.place(13.0F, -28.0F, 0.0F);
  // The crane service truck (M13c) parks beside the grader.
  crane.place(22.0F, -28.0F, 0.0F);
  // The dump truck (M11) parks right of the dozer, facing the same way.
  adt.place(42.0F, -8.0F, 0.0F, corners[2].tire.radius);
  loader.bed = &adt;
#ifdef RACER_PROFILE
  gProf.attach(&engine->renderer.renderer3D.utility);
#endif
#ifdef RACER_TEST_DRIVE
  // Test-only build: already seated in the ute; updateInCar() drives a
  // lap around the map on its own (see autoDrive()).
  playerPos = Vec4(-12.0F, 0.0F, 30.0F);
  playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
  inCar = true;
  camYaw = carYaw;
#endif
#ifdef RACER_TEST_AUTODRIVE
  // Verification build: seat the buggy just north of the start gate,
  // facing south through it. autoDrive() steers through the pad path.
  carPos.x = 8.0F;
  carPos.z = -40.0F;
  carPos.y = Landmarks::rideY(carPos.x, carPos.z) + kWheelRadius + kStrut -
             kDesignSag;
  carYaw = 3.14159265F;
  carSpeed = 0.0F;
  carVelY = 0.0F;
  yawRate = 0.0F;
  Buggy::reset(&buggy, carPos.x, carPos.y, carPos.z, carYaw);
  quietBuggyTravel();
  playerPos = carPos;
  inCar = true;
  camYaw = carYaw;
  camPitch = 0.42F;
  printf("AUTODRIVE boot race start x=8 z=-40 yaw=pi\n");
  fflush(stdout);
#endif
#if defined(RACER_TEST_BENCH) || defined(RACER_TEST_TRACE)
  // Test-only build: start seated at the wax bench, exactly as if the player
  // had walked up to it and pressed Triangle.
  enterBench();
#endif
#if defined(RACER_TEST_CAR) || defined(RACER_TEST_FPCAR)
  testCarSetup();
#endif
#ifdef RACER_TEST_FPCAR
  toggleView();
#endif
#ifdef RACER_TEST_EXCAV
  // Test-only build: seated in the excavator 6.1 units behind where the
  // trench starts; testExcavInput() runs the dig. Oil warmed up.
#ifndef RACER_EXCAV_FIRST
#define RACER_EXCAV_FIRST 0
#endif
  {
    const float kFirstT[4] = {5.0F, 7.5F, 10.0F, 12.5F};
    excav.place(20.0F, 8.0F - kFirstT[RACER_EXCAV_FIRST] * Terrain::kUnitsPerMetre, 0.0F);
  }
  enterExcav();
  helpHold = 0.0F;
  excav.oilC = 40.0F;
#elif defined(RACER_TEST_ADT)
  // Loader beside the truck, facing its bed; the script fills, hauls and tips.
  adt.place(32.0F, 16.0F, 0.0F, corners[2].tire.radius);
  loader.place(24.0F, 9.6F, 1.5708F, corners[2].tire.radius);
  loader.bed = &adt;
  enterLoader();
  helpHold = 0.0F;
  loader.hyd.setOilC(40.0F);
  adt.hyd.setOilC(40.0F);
#elif defined(RACER_TEST_DEPOT)
  // Test-only build: the loader parked 9 units short of the depot bay,
  // facing it; testDepotScript() breaks it, drives it in and services it.
  loader.place(bayPos.x, bayPos.z - 10.5F, 0.0F, corners[2].tire.radius);
  enterLoader();
  helpHold = 0.0F;
  loader.hyd.setOilC(40.0F);
  testWax0 = wax;
#elif defined(RACER_TEST_HILL)
  // Test-only build: the first frame of each case moves the machine onto
  // that slope (racer_hilltest.hpp). This only picks who is driving.
#if RACER_TEST_HILL == 1
  enterSkid();
#elif RACER_TEST_HILL == 2
  enterLoader();
#elif RACER_TEST_HILL == 3
  enterDozer();
#elif RACER_TEST_HILL == 4
  enterGrader();
#elif RACER_TEST_HILL == 6
  inCar = true;
#elif RACER_TEST_HILL == 7
  enterCrane();
#elif RACER_TEST_HILL == 8
  enterExcav();
#else
  enterAdt();
#endif
  helpHold = 0.0F;
#elif defined(RACER_TEST_SKID)
  // Test-only build: seated in the skid steer; testSkidInput() runs the script.
  // The pass runs on the dozer's flat ground; the dozer and truck move off it.
  skid.place(34.0F, -8.0F, 0.0F);
  dozer.place(52.0F, -34.0F, 0.0F);
  adt.place(60.0F, -34.0F, 0.0F, corners[2].tire.radius);
  enterSkid();
  helpHold = 0.0F;
#elif defined(RACER_TEST_GRADER)
  // Test-only build: seated in the grader; testGraderInput() runs the script.
  // The lane runs north from (34, -18); the dozer and truck move off it.
  grader.place(34.0F, -18.0F, 0.0F);
  skid.place(13.0F, -8.0F, 0.0F);
  dozer.place(52.0F, -34.0F, 0.0F);
  adt.place(60.0F, -34.0F, 0.0F, corners[2].tire.radius);
  enterGrader();
  helpHold = 0.0F;
#elif defined(RACER_TEST_CRANE)
  // Test-only build: seated in the crane truck; testCraneInput() runs the script.
  // The loader (burst hose) waits at (75, 12); the truck drives up from the south.
  loader.place(75.0F, 12.0F, 0.0F, corners[2].tire.radius);
  crane.place(62.0F, -26.0F, 0.0F);
  enterCrane();
  helpHold = 0.0F;
#elif defined(RACER_TEST_DOZER)
  // Test-only build: seated in the dozer; testDozerInput() runs the passes.
  enterDozer();
  helpHold = 0.0F;
#elif defined(RACER_TEST_DIGDEPTH)
  digTestSetup();
#elif defined(RACER_LOADER_TEST)
  // Test-only build: seated in the loader; testScoopInput() runs the scoop.
  enterLoader();
  helpHold = 0.0F;
  // Warmed up, so the scripted runs are not timed on cold oil (the M5
  // phases test cold oil on their own).
  loader.hyd.setOilC(40.0F);
#endif
#ifdef RACER_TEST_FP
  // Test-only build: on foot a little behind the ute, looking at it, in
  // first person. testFpScript() then drives the pad (see there).
  playerPos = Vec4(2.0F, 0.0F, -9.0F);
  playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
  camYaw = 0.0F;
  toggleView();
#endif
}

#ifdef RACER_TEST_FP
// Test-only build: scripted pad. Walks, strafes and looks around in first
// person, flips to third person and back with "Select", gets in the ute
// (cockpit view), drives, looks around, flips to the chase camera and back,
// and gets out. Each phase start is printf'd to the EE console.
void RacerGame::testFpScript(float dt) {
  struct Phase {
    float start;
    float lx, ly, rx, ry;
    bool gas;
    int event;  // 1 Select, 2 Triangle, 3 at the driver door + Triangle
    const char* name;
  };
  static const Phase phases[] = {
      {0.0F, 0, 0, 0, 0, false, 0, "fp idle"},
      {3.0F, 0, -1, 0, 0, false, 0, "fp forward"},
      {5.5F, 1, 0, 0, 0, false, 0, "fp strafe right"},
      {8.0F, 0, 0, 0.6F, -0.6F, false, 0, "fp look right+up"},
      {10.5F, 0, 0, -0.8F, 1, false, 0, "fp look left+down (clamp)"},
      {13.0F, 0, 0, 0, -1, false, 0, "fp look back up"},
      {13.8F, -0.7F, -0.7F, 0, 0, false, 0, "fp forward+strafe left"},
      {15.0F, 0, 0, 0, 0, false, 1, "select -> tp"},
      {17.5F, 1, 0, 0, 0, false, 0, "tp stick right (turn)"},
      {18.5F, 0.4F, -1, 0, 0, false, 0, "tp stick fwd+0.4 right"},
      {19.5F, 0, 0, 0, 0, false, 0, "tp idle"},
      {20.5F, 0, 0, 0, 0, false, 1, "select -> fp"},
      {22.0F, 0, 0, 0, 0, false, 3, "enter car (cockpit)"},
      {23.5F, 0.4F, 0, 0, 0, true, 0, "cockpit gas+steer 0.4"},
      {26.0F, 1, 0, 0, 0, true, 0, "cockpit gas+full steer"},
      {27.0F, 0, 0, -1, 0, true, 0, "cockpit look left"},
      {28.0F, 0, 0, 0, 0, true, 0, "cockpit look released"},
      {29.5F, 0, 0, 0, 0, true, 1, "select -> chase cam"},
      {32.0F, 0, 0, 0, 0, false, 1, "select -> cockpit"},
      {33.5F, 0, 0, 0, 0, false, 2, "exit car (fp on foot)"},
      {35.0F, 0, 0, 0, 0, false, 0, "done"},
  };
  const int count = static_cast<int>(sizeof(phases) / sizeof(phases[0]));
  testClock += dt;
  int phase = 0;
  while (phase + 1 < count && testClock >= phases[phase + 1].start) phase++;
  const Phase& p = phases[phase];
  tin.lx = p.lx;
  tin.ly = p.ly;
  tin.rx = p.rx;
  tin.ry = p.ry;
  tin.gas = p.gas;
  tin.select = false;
  tin.triangle = false;
  if (phase == testPhase) return;
  // Log where the previous phase left things, then fire this one's event.
  printf("FPTEST t=%dms phase %d '%s' | fp=%d car=%d pos=%d,%d,%d "
         "fpYaw=%d fpPitch=%d camYaw=%d carYaw=%d (milli)\n",
         static_cast<int>(testClock * 1000.0F), phase, p.name,
         firstPerson ? 1 : 0, inCar ? 1 : 0,
         static_cast<int>(playerPos.x * 100.0F),
         static_cast<int>(playerPos.y * 100.0F),
         static_cast<int>(playerPos.z * 100.0F),
         static_cast<int>(fpYaw * 1000.0F),
         static_cast<int>(fpPitch * 1000.0F),
         static_cast<int>(camYaw * 1000.0F),
         static_cast<int>(carYaw * 1000.0F));
  testPhase = phase;
  if (p.event == 1) tin.select = true;
  if (p.event == 2) tin.triangle = true;
  if (p.event == 3) {
    playerPos = carDoorPoint();
    tin.triangle = true;
  }
}
#endif

#if defined(RACER_TEST_CAR) || defined(RACER_TEST_FPCAR)
// Test-only build: the ute starts fully assembled (both welded wax arms on
// every corner; hubs, shocks and wheels are stock) and the suspension and
// steering animate on their own so the linkage can be checked on screen.
void RacerGame::testCarSetup() {
  mountCount = 0;
  for (int socket = 0; socket < kSocketCount; socket++) {
    mounts[mountCount].part.kind = socket >= 4 ? PartUpperArm : PartLowerArm;
    mounts[mountCount].part.tweak = 1.0F;
    mounts[mountCount].socket = socket;
    mounts[mountCount].welded = true;
    mountCount++;
  }
  // Park the penguin behind the camera so it stays out of the shots.
  playerPos = Vec4(-12.0F, 0.0F, 30.0F);
  playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
}
#endif

#ifdef RACER_TEST_FPCAR
// Test-only build: the parked ute, fully assembled, seen in first person on
// foot from five spots in turn (4 s each): off the front-left corner, beside
// the driver's door looking forward along the cab and hood, straight in
// front, off the rear corner looking into the bed at the engine, and
// broadside.
void RacerGame::testFpCarView(float dt) {
  struct Spot {
    float px, pz, tx, tz, ty;
  };
  static const Spot spots[] = {
      {-3.2F, 5.0F, 0.0F, 1.0F, 0.4F},
      {2.6F, -0.85F, 0.0F, 1.25F, 0.5F},
      {0.0F, 8.0F, 0.0F, 1.8F, 0.3F},
      {-2.4F, -5.8F, 0.0F, -1.9F, 0.45F},
      {-6.5F, -0.3F, 0.0F, -0.3F, 0.3F},
  };
  testClock += dt;
  int k = static_cast<int>(fmodf(testClock, 20.0F) / 4.0F);
  if (k > 4) k = 4;
  const Spot& sp = spots[k];
  float px = carPos.x + sp.px;
  float pz = carPos.z + sp.pz;
  playerPos = Vec4(px, 0.0F, pz);
  playerPos.y = Terrain::heightAt(px, pz);
  playerVelY = 0.0F;
  float dx = carPos.x + sp.tx - px;
  float dz = carPos.z + sp.tz - pz;
  float dy = (carPos.y + sp.ty) - (playerPos.y + kFpEye);
  fpYaw = atan2f(dx, dz);
  fpPitch = atan2f(dy, sqrtf(dx * dx + dz * dz));
}
#endif

#ifdef RACER_TEST_CAR
void RacerGame::testCarCamera(float dt) {
  // dt is the real frame time (see loop()), so no FPS fallback is needed.
  testClock += dt;
  steerAngle = 0.5F * sinf(testClock * 0.9F);
  wheelSpin += 2.5F * dt;
  // Tyra drops debug lines nearer than ~10 units, so the straight-on views
  // stand far back and zoom with a narrow FOV, which also flattens
  // perspective. ang is measured from the car's nose toward -right.
  struct View {
    float tx, ty, tz;  // target, car-local (right, up, fwd)
    float dist, fov, ang0, ang1, elev;
    bool hide;
  };
  static const View views[kTestCarViews] = {
      {0.0F, 0.35F, -0.3F, 17.0F, 19.0F, 0.30F, 1.10F, 0.22F, false},  // orbit
      {0.0F, 0.20F, 1.5F, 40.0F, 5.4F, 0.0F, 0.0F, 0.03F, false},  // front axle
      {0.0F, 0.42F, -0.18F, 40.0F, 8.0F, 1.5708F, 1.5708F, 0.02F, false},  // side
      {0.0F, 0.50F, -1.6F, 16.0F, 21.0F, 2.55F, 2.25F, 0.50F, false},  // bed
      {0.0F, 0.30F, -0.18F, 40.0F, 8.2F, 1.5708F, 1.5708F, 1.45F, false},  // top
      {0.0F, 0.20F, -0.4F, 18.0F, 17.0F, 0.60F, 1.00F, 0.70F, true},  // chassis
      {0.0F, 0.20F, -0.18F, 40.0F, 8.0F, 1.5708F, 1.5708F, 0.03F, true},  // side
      {0.0F, 0.35F, -1.9F, 15.0F, 12.0F, 2.60F, 2.30F, 0.50F, true},  // rear
      {-0.72F, 0.15F, 1.5F, 40.0F, 3.3F, 0.0F, 0.0F, 0.03F, false},  // corner
      {0.0F, 0.30F, 1.92F, 22.0F, 5.4F, 0.95F, 1.25F, 0.42F, true},  // stack
      {0.0F, 0.15F, -1.0F, 24.0F, 9.0F, 2.70F, 3.00F, 0.70F, true},  // pods
      {0.0F, 0.45F, -1.75F, 28.0F, 5.0F, 3.10F, 2.50F, 0.32F, true},  // belt/pump
      {0.0F, 0.10F, 1.30F, 22.0F, 5.0F, 0.55F, 0.85F, 0.50F, true},  // front motor
      {0.0F, 0.08F, -1.55F, 26.0F, 5.0F, 2.00F, 1.80F, 0.12F, true},  // rear motor
      {0.40F, 0.20F, -1.40F, 22.0F, 7.5F, -2.05F, -2.35F, 0.60F, true},  // 12 V
      {0.0F, 0.30F, -0.18F, 40.0F, 8.2F, 1.5708F, 1.5708F, 1.45F, true},  // top
      {0.0F, 0.0F, 1.70F, 26.0F, 3.8F, 0.40F, 0.55F, -0.40F, true},  // front bar
      {0.0F, 0.0F, 1.70F, 26.0F, 3.8F, 0.40F, 0.55F, -0.40F, true},  // free
      {0.0F, 0.0F, -2.06F, 26.0F, 3.8F, 2.74F, 2.59F, -0.40F, true},  // rear bar
      {0.0F, 0.0F, -2.06F, 26.0F, 3.8F, 2.74F, 2.59F, -0.40F, true},  // free
  };
  int k = testCarView(testClock);
  const View& v = views[k];
  float u = fmodf(testClock, kTestCarViewSecs) / kTestCarViewSecs;
  Vec4 fwd, right, up;
  carBasis(&fwd, &right, &up);
  hideBody = v.hide;
  // Sway bar views: 17 and 19 show the disconnects open, all others locked.
  swayConnected[0] = k != 17;
  swayConnected[1] = k != 19;
  Vec4 target = carPos + right * v.tx + up * v.ty + fwd * v.tz;
  float ang = v.ang0 + (v.ang1 - v.ang0) * u;
  Vec4 dir = fwd * Math::cos(ang) - right * Math::sin(ang);
  dir.y = 0.0F;
  dir.normalize();
  camLook = Vec4(target.x, target.y, target.z);
  camPos = Vec4(target.x + dir.x * v.dist * Math::cos(v.elev),
                target.y + v.dist * Math::sin(v.elev),
                target.z + dir.z * v.dist * Math::cos(v.elev));
  engine->renderer.core.renderer3D.setFov(v.fov);
}
#endif



float RacerGame::analog(unsigned char raw) const {
  float a = (static_cast<float>(raw) - 127.0F) / 127.0F;
  if (a > -0.18F && a < 0.18F) return 0.0F;
  return a;
}

// First-person stick axis: small deadzone, rescaled so the output starts at
// 0 at the deadzone edge and reaches 1 at full deflection.
float RacerGame::fpAxis(unsigned char raw) const {
  float a = (static_cast<float>(raw) - 127.0F) / 127.0F;
  float m = fabsf(a);
  if (m <= kFpDeadzone) return 0.0F;
  m = (m - kFpDeadzone) / (1.0F - kFpDeadzone);
  if (m > 1.0F) m = 1.0F;
  return a < 0.0F ? -m : m;
}

// Response curve for third-person left-stick turning: full deflection is
// unchanged, half stick gives ~0.4, a light touch (0.2) gives ~0.14.
float RacerGame::turnShape(float a) const {
  if (a > 1.0F) a = 1.0F;
  if (a < -1.0F) a = -1.0F;
  return a * (0.6F + 0.4F * fabsf(a));
}

void RacerGame::toggleView() {
  firstPerson = !firstPerson;
  if (firstPerson) {
    // Look the way the third-person camera was looking; in the car, start
    // straight down the nose.
    fpYaw = inCar ? 0.0F : camYaw;
    fpPitch = 0.0F;
    if (!inCar) playerYaw = fpYaw;
  } else {
    // Back to the chase camera, swung in behind the body. camPos glides out
    // from the eye on its own (updateCamera's smoothing).
    camYaw = inCar ? carYaw : playerYaw;
    camPitch = 0.42F;
    lookHeld = false;
    lookWasHeld = false;
    lookReturning = false;
  }
}

void RacerGame::updateFirstPersonLook(float dt) {
  const auto& r = engine->pad.getRightJoyPad();
  float rx = fpAxis(r.h);
  float ry = fpAxis(r.v);
#ifdef RACER_TEST_FP
  rx = tin.rx;
  ry = tin.ry;
#endif
  // Gentle near the center for aiming, full speed at the rim.
  rx *= 0.5F + 0.5F * fabsf(rx);
  ry *= 0.5F + 0.5F * fabsf(ry);
  // Same signs as updateLook(): stick right turns right (yaw decreases),
  // stick up looks up.
  fpYaw -= rx * kFpYawRate * dt;
  fpPitch -= ry * kFpPitchRate * dt;
  if (fpPitch > kFpPitchMax) fpPitch = kFpPitchMax;
  if (fpPitch < -kFpPitchMax) fpPitch = -kFpPitchMax;
  if (inCar) {
    // Driver's seat: look around while the stick is held, settle back to
    // the road when it is let go.
    if (fpYaw > 2.0F) fpYaw = 2.0F;
    if (fpYaw < -2.0F) fpYaw = -2.0F;
    if (rx == 0.0F && ry == 0.0F) {
      float keep = expf(-4.0F * dt);
      fpYaw *= keep;
      fpPitch *= keep;
    }
  } else {
    while (fpYaw > Math::PI) fpYaw -= Math::PI * 2.0F;
    while (fpYaw < -Math::PI) fpYaw += Math::PI * 2.0F;
  }
}

void RacerGame::equipStockParts() {
  // Front: softer spring, soft knobby. Rear: stiffer spring, medium compound.
  ShockSpec frontShock{54.0F, 34.0F, 62.0F, 0.31F};
  ShockSpec rearShock{72.0F, 40.0F, 72.0F, 0.275F};
  TireSpec frontTire{0.40F, 16.0F, 18.0F, 1.18F, 420.0F, TireSoft};
  TireSpec rearTire{0.40F, 18.0F, 18.0F, 1.02F, 460.0F, TireMedium};
  corners[0] = {rearShock, rearTire};
  corners[1] = {rearShock, rearTire};
  corners[2] = {frontShock, frontTire};
  corners[3] = {frontShock, frontTire};
}

float RacerGame::tireGrip(const TireSpec& tire) const {
  float p = tire.pressure / tire.ratedPressure;
  float off = p - 1.0F;
  float curve = 1.0F - off * off * 0.45F;
  if (curve < 0.45F) curve = 0.45F;
  return tire.grip * curve;
}

float RacerGame::cornerSpring(const CornerPart& corner) const {
  float p = corner.tire.pressure / corner.tire.ratedPressure;
  if (p < 0.35F) p = 0.35F;
  float tireK = corner.tire.sidewall * p;
  float shockK = corner.shock.spring;
  return (shockK * tireK) / (shockK + tireK);
}

void RacerGame::clampToWorld(Vec4* p) const {
  if (p->x < -kWorld) p->x = -kWorld;
  if (p->x > kWorld) p->x = kWorld;
  if (p->z < -kWorld) p->z = -kWorld;
  if (p->z > kWorld) p->z = kWorld;
}

Tyra::Vec4 RacerGame::rotateYaw(const Vec4& local, float yaw,
                               const Vec4& origin) const {
  float c = Math::cos(yaw);
  float s = Math::sin(yaw);
  return Vec4(origin.x + local.x * c + local.z * s, origin.y + local.y,
              origin.z + -local.x * s + local.z * c);
}

namespace {
struct CachedSeg {
  Vec4 a, b;
  Color c;
};
constexpr int kDrvtCacheMax = 3072;
CachedSeg gDrvtCache[kDrvtCacheMax];
int gDrvtCacheN = 0;
bool gDrvtCacheReady = false;
bool gDrvtRecording = false;
}  // namespace

void RacerGame::line(const Vec4& a, const Vec4& b, const Color& c) {
  if (gDrvtRecording) {
    if (gDrvtCacheN < kDrvtCacheMax) {
      gDrvtCache[gDrvtCacheN++] = {a, b, c};
    }
    return;
  }
  PROF_LINE();
#ifdef RACER_EE_LINES
  engine->renderer.renderer3D.utility.pushLine(a, b, c);
#else
  Lines::push(a, b, c);
#endif
}

void RacerGame::ink(const Vec4& a, const Vec4& b, const Color& c) {
  line(a, b, c);
  float o = ((glitchPhase & 16) != 0) ? 0.05F : -0.035F;
  Color ghost((glitchPhase & 32) != 0 ? 255.0F : 130.0F,
              (glitchPhase & 32) != 0 ? 150.0F : 230.0F,
              (glitchPhase & 32) != 0 ? 214.0F : 255.0F);
  line(Vec4(a.x + o, a.y, a.z - o), Vec4(b.x + o, b.y, b.z - o), ghost);
}

void RacerGame::drawBoxYaw(const Vec4& center, float yaw, float hx, float hy,
                           float hz, const Color& color) {
  Vec4 cnr[8];
  int n = 0;
  for (int y = 0; y < 2; y++) {
    float yy = (y == 0) ? 0.0F : hy * 2.0F;
    for (int z = -1; z <= 1; z += 2) {
      for (int x = -1; x <= 1; x += 2) {
        cnr[n++] = rotateYaw(Vec4(hx * static_cast<float>(x), yy,
                                  hz * static_cast<float>(z)),
                             yaw, Vec4(center.x, center.y, center.z));
      }
    }
  }
  auto L = [&](int a, int b) { line(cnr[a], cnr[b], color); };
  L(0, 1);
  L(1, 3);
  L(3, 2);
  L(2, 0);
  L(4, 5);
  L(5, 7);
  L(7, 6);
  L(6, 4);
  L(0, 4);
  L(1, 5);
  L(2, 6);
  L(3, 7);
}

void RacerGame::enterBench() {
  atBench = true;
  // M10: a machine in the depot bay turns the bench into its service table.
  serviceMode = loaderInBay();
  serviceSel = 0;
  helpVisible = true;
  helpHold = 0.0F;
  cursorX = 0.0F;
  cursorZ = 0.0F;
  benchYaw = 0.0F;
  benchPitch = 1.05F;
  traceBits = 0;
  traceLatched = false;
  playerPos = Vec4(benchPos.x, 0.0F, benchPos.z - 2.65F);
  playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
  playerVelY = 0.0F;
  playerYaw = 0.0F;
  lookHeld = false;
  lookWasHeld = false;
  lookReturning = false;
  engine->renderer.core.renderer3D.setFov(36.0F);
}

// Ground point just outside the driver's door (yaw only, like the exit).
Vec4 RacerGame::carDoorPoint() const {
  float c = Math::cos(carYaw);
  float s = Math::sin(carYaw);
  Vec4 p(carPos.x + c * kDoorX + s * kDoorZ, 0.0F,
         carPos.z - s * kDoorX + c * kDoorZ);
  p.y = Terrain::heightAt(p.x, p.z);
  return p;
}

// Close enough to get in: near the driver's door, or anywhere close to the
// cab (the truck is long, so the old centre radius alone missed the door).
bool RacerGame::nearCarDoor() const {
  Vec4 d = carDoorPoint();
  float dx = playerPos.x - d.x;
  float dz = playerPos.z - d.z;
  if (dx * dx + dz * dz < kDoorReach * kDoorReach) return true;
  dx = playerPos.x - carPos.x;
  dz = playerPos.z - carPos.z;
  return dx * dx + dz * dz < kEnterDist * kEnterDist;
}

void RacerGame::tryEnterExit() {
#ifdef RACER_TEST_FP
  if (!tin.triangle) return;
#else
  if (!engine->pad.getClicked().Triangle) return;
#endif

  if (inLoader) {
    exitLoader();
    return;
  }
  if (inExcav) {
    exitExcav();
    return;
  }
  if (inDozer) {
    exitDozer();
    return;
  }
  if (inSkid) {
    exitSkid();
    return;
  }
  if (inGrader) {
    exitGrader();
    return;
  }
  if (inCrane) {
    exitCrane();
    return;
  }
  if (inAdt) {
    exitAdt();
    return;
  }

  if (inCar) {
    // Out of the driver's door, onto the ground beside it.
    playerPos = carDoorPoint();
    playerPos.y = Terrain::heightAt(playerPos.x, playerPos.z);
    playerVelY = 0.0F;
    playerYaw = carYaw;
    camYaw = playerYaw;
    camPitch = 0.42F;
    fpYaw = playerYaw;
    fpPitch = 0.0F;
    lookHeld = false;
    lookWasHeld = false;
    lookReturning = false;
    inCar = false;
    quietBuggyTravel();
    // The parked car kept its last speed, and pushCubesFromCircle() kept
    // kicking cubes with it.
    carSpeed = 0.0F;
    yawRate = 0.0F;
    return;
  }

  if (atBench) {
    atBench = false;
    serviceMode = false;
    helpHold = 0.0F;
    camYaw = playerYaw;
    camPitch = 0.42F;
    fpYaw = playerYaw;
    fpPitch = 0.0F;
    lookHeld = false;
    lookWasHeld = false;
    lookReturning = false;
    engine->renderer.core.renderer3D.setFov(62.0F);
    return;
  }

  if (nearBench()) {
    enterBench();
    return;
  }

  if (nearExcav()) {
    enterExcav();
    return;
  }

  if (nearDozer()) {
    enterDozer();
    return;
  }

  if (nearSkid()) {
    enterSkid();
    return;
  }

  if (nearGrader()) {
    enterGrader();
    return;
  }

  if (nearCrane()) {
    enterCrane();
    return;
  }

  if (nearAdt()) {
    enterAdt();
    return;
  }

  if (nearLoader()) {
    enterLoader();
    return;
  }

  if (nearCarDoor()) {
    inCar = true;
    quietBuggyTravel();
    carSpeed = 0.0F;
    yawRate = 0.0F;
    camYaw = carYaw;
    camPitch = 0.42F;
    carCam.primed = 0;
    fpYaw = 0.0F;
    fpPitch = 0.0F;
    lookHeld = false;
    lookWasHeld = false;
    lookReturning = false;
  }
}

void RacerGame::updateLook(float dt) {
  const auto& r = engine->pad.getRightJoyPad();
  float rx = analog(r.h);
  float ry = analog(r.v);
  lookHeld = (rx != 0.0F || ry != 0.0F);
  if (lookHeld) {
    lookReturning = false;
    // Stick right is +rx. Decreasing yaw looks right.
    camYaw -= rx * kLookYaw * dt;
    camPitch += ry * kLookPitch * dt;
  } else if (lookWasHeld) {
    lookReturning = true;
  }
  lookWasHeld = lookHeld;
  if (camPitch > 0.85F) camPitch = 0.85F;
  if (camPitch < -0.12F) camPitch = -0.12F;
}

void RacerGame::updateOnFoot(float dt) {
  const auto& l = engine->pad.getLeftJoyPad();
  // First person: FPS controls, forward/back and strafe relative to the view.
  float lx = firstPerson ? fpAxis(l.h) : analog(l.h);
  float ly = firstPerson ? fpAxis(l.v) : analog(l.v);
#ifdef RACER_TEST_FP
  lx = tin.lx;
  ly = tin.ly;
#endif
  // Third person: the sideways stick is what turns the walker (the camera
  // swings in behind the new facing), so it gets the softer curve.
  if (!firstPerson) lx = turnShape(lx);

  float yaw = firstPerson ? fpYaw : camYaw;
  float c = Math::cos(yaw);
  float s = Math::sin(yaw);
  Vec4 fwd(s, 0.0F, c);
  Vec4 right(c, 0.0F, -s);
  Vec4 move = fwd * (-ly) + right * (-lx);
  if (firstPerson) {
    // No faster diagonal strafing.
    float m2 = move.x * move.x + move.z * move.z;
    if (m2 > 1.0F) move = move * (1.0F / sqrtf(m2));
  }
  playerPos += move * kWalk * dt;
  clampToWorld(&playerPos);
  Landmarks::block(&playerPos.x, &playerPos.z, 0.55F);

  float ground = Landmarks::rideY(playerPos.x, playerPos.z);
  bool grounded = playerVelY <= 0.0F && playerPos.y <= ground + 0.12F;
  if (grounded && engine->pad.getClicked().Cross) {
    playerVelY = 8.6F;
    grounded = false;
  }
  if (grounded) {
    playerPos.y = ground;
    playerVelY = 0.0F;
  } else {
    playerVelY -= kGravity * dt;
    playerPos.y += playerVelY * dt;
    if (playerPos.y <= ground) {
      playerPos.y = ground;
      if (playerVelY < 0.0F) playerVelY = 0.0F;
    }
  }

  if (firstPerson) {
    playerYaw = fpYaw;
  } else if (lx != 0.0F || ly != 0.0F) {
    float target = Math::atan2(move.x, move.z);
    float d = target - playerYaw;
    while (d > Math::PI) d -= Math::PI * 2.0F;
    while (d < -Math::PI) d += Math::PI * 2.0F;
    // Full kFootYawRate at 90 deg of error, eased near center, and never
    // step past the target (a long frame must not overshoot).
    float x = d / (Math::PI * 0.5F);
    if (x > 1.0F) x = 1.0F;
    if (x < -1.0F) x = -1.0F;
    float ax = fabsf(x);
    float step = x * (0.3F + 0.7F * ax * ax) * kFootYawRate * dt;
    if (fabsf(step) >= fabsf(d)) {
      playerYaw = target;
    } else {
      playerYaw += step;
    }
    while (playerYaw > Math::PI) playerYaw -= Math::PI * 2.0F;
    while (playerYaw < -Math::PI) playerYaw += Math::PI * 2.0F;
  }
#ifdef RACER_TEST_FP
  {
    static float yawLog = 0.0F;
    yawLog += dt;
    if (yawLog >= 0.25F) {
      yawLog = 0.0F;
      printf("FOOTYAW t=%dms fp=%d yaw=%d cam=%d lx=%d ly=%d (milli, x100)\n",
             static_cast<int>(testClock * 1000.0F), firstPerson ? 1 : 0,
             static_cast<int>(playerYaw * 1000.0F),
             static_cast<int>(camYaw * 1000.0F),
             static_cast<int>(lx * 100.0F), static_cast<int>(ly * 100.0F));
    }
  }
#endif
}

namespace {
struct SurfCellEntry {
  int ix, iz;
  unsigned char used;
  unsigned char kind;
};
constexpr int kSurfCellN = 64;
SurfCellEntry gSurfCell[kSurfCellN];

float buggyTerrainFn(float x, float z, Buggy::SurfaceKind* surfOut, void*) {
  float th = Terrain::heightAt(x, z);
  float h = Landmarks::rideYOver(x, z, th);
  if (!(h == h) || h > 1.0e6F || h < -1.0e6F) h = 0.0F;
  if (surfOut) {
    if (h > th + 0.05F) {
      *surfOut = Buggy::SurfacePackedSnow;
      return h;
    }
    Buggy::SurfaceKind sk = Buggy::SurfaceSnow;
    if (!Terrain::editedAt(x, z)) {
      int ix = static_cast<int>(floorf(x));
      int iz = static_cast<int>(floorf(z));
      unsigned slot = (static_cast<unsigned>(ix) * 73856093u ^
                       static_cast<unsigned>(iz) * 19349663u) &
                      (kSurfCellN - 1);
      SurfCellEntry& e = gSurfCell[slot];
      if (e.used && e.ix == ix && e.iz == iz) {
        sk = static_cast<Buggy::SurfaceKind>(e.kind);
      } else {
        if (Terrain::isIceAt(x, z)) {
          sk = Buggy::SurfaceIce;
        } else {
          float hx = Terrain::heightAt(x + 0.45F, z) - h;
          float hz = Terrain::heightAt(x, z + 0.45F) - h;
          float slope = sqrtf(hx * hx + hz * hz) / 0.45F;
          if (slope > Buggy::Tune::kRockSlope) sk = Buggy::SurfaceRock;
        }
        e.ix = ix;
        e.iz = iz;
        e.kind = static_cast<unsigned char>(sk);
        e.used = 1;
      }
    } else {
      Terrain::Column col;
      Terrain::columnAt(Terrain::cellOf(x), Terrain::cellOf(z), &col);
      if (col.n > 0) {
        const Terrain::Span& top = col.s[col.n - 1];
        if (top.mat == Terrain::MatSnow) {
          sk = (top.flags & 2) ? Buggy::SurfacePackedSnow : Buggy::SurfaceSnow;
        } else if (top.mat == Terrain::MatSoil) {
          sk = Buggy::SurfaceSoil;
        } else if (top.mat == Terrain::MatRubble) {
          sk = Buggy::SurfaceRubble;
        } else {
          sk = Buggy::SurfaceRock;
        }
      }
    }
    *surfOut = sk;
  }
  return h;
}
}  // namespace

void RacerGame::buildBuggyCorners(Buggy::CornerConfig out[4]) const {
  for (int i = 0; i < 4; i++) {
    const CornerPart& c = corners[i];
    float rated = c.tire.ratedPressure > 1.0F ? c.tire.ratedPressure : 18.0F;
    out[i].spring = c.shock.spring;
    out[i].bump = c.shock.bump;
    out[i].rebound = c.shock.rebound;
    out[i].travel = c.shock.travel;
    out[i].tireRadius = c.tire.radius;
    out[i].tireGrip = tireGrip(c.tire);
    out[i].effectiveK = cornerSpring(c);
    out[i].pressureDrag = 0.12F * fabsf(c.tire.pressure - rated) / rated;
  }
}

void RacerGame::quietBuggyTravel() {
  Buggy::CornerConfig cfg[4];
  buildBuggyCorners(cfg);
  Buggy::halt(&buggy);
  Buggy::settleWheels(&buggy, cfg, buggyTerrainFn, nullptr);
  syncCarFromBuggy();
  Tracks::clearContacts();
  Audio::silence();
}

void RacerGame::syncCarFromBuggy() {
  carPos.x = buggy.x;
  carPos.y = buggy.y;
  carPos.z = buggy.z;
  carYaw = buggy.yaw;
  carPitch = buggy.pitch;
  carRoll = buggy.roll;
  carVelY = buggy.vy;
  pitchVel = buggy.pitchVel;
  rollVel = buggy.rollVel;
  yawRate = buggy.yawRate;
  steerAngle = buggy.steerAngle;
  wheelSpin = buggy.wheelSpin;
  carSpeed = buggy.forwardSpeed;
  carSlideFwd = 0.0F;
  carSlideLat = buggy.lateralSpeed;
}

void RacerGame::updateInCar(float dt) {
  const auto& l = engine->pad.getLeftJoyPad();
  const auto& held = engine->pad.getPressed();
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  // Circle: electric anti-roll bar disconnects, both axles together.
  if (engine->pad.getClicked().Circle) {
    bool c = !swayConnected[0];
    swayConnected[0] = c;
    swayConnected[1] = c;
    say(c ? "SWAY BARS LOCKED" : "SWAY BARS FREE");
  }
  // Raw stick axes: physics applies the buggy deadzone and curve.
  // Left stick still steers; stick Y is only used for airborne pitch.
  float lx = (static_cast<float>(l.h) - 127.0F) / 127.0F;
  float ly = (static_cast<float>(l.v) - 127.0F) / 127.0F;
  bool gas = held.R2;
  bool brake = held.L2;
  bool handbrake = held.Cross != 0;
  bool rightNow = engine->pad.getClicked().Square != 0;
#ifdef RACER_TEST_FP
  lx = tin.lx;
  ly = 0.0F;
  gas = tin.gas;
  brake = false;
  handbrake = false;
  rightNow = false;
#endif
#ifdef RACER_TEST_AUTODRIVE
  autoDrive(dt, &lx, &gas, &brake);
#endif
#ifdef RACER_TEST_DRIVE
  // Auto-driver: chase a point a little ahead on a 70-unit circle around the
  // middle of the map, flat out. Crosses plenty of tiles and hills.
  {
    float ang = atan2f(carPos.z, carPos.x) + 0.30F;
    float tx = 70.0F * cosf(ang) - carPos.x;
    float tz = 70.0F * sinf(ang) - carPos.z;
    float err = atan2f(tx, tz) - carYaw;
    while (err > Math::PI) err -= Math::PI * 2.0F;
    while (err < -Math::PI) err += Math::PI * 2.0F;
    lx = -2.0F * err;
    if (lx > 1.0F) lx = 1.0F;
    if (lx < -1.0F) lx = -1.0F;
    ly = 0.0F;
    gas = true;
    brake = false;
    handbrake = false;
    rightNow = false;
  }
#endif
#ifdef RACER_TEST_HILL
  {
    float hx, hz, hyaw;
    if (hillBegin(dt, &hx, &hz, &hyaw)) {
      float gy = Terrain::heightAt(hx, hz) + kWheelRadius + kStrut - kDesignSag;
      Buggy::reset(&buggy, hx, gy, hz, hyaw * 0.017453292F);
      quietBuggyTravel();
      syncCarFromBuggy();
    }
    gas = true;
    brake = false;
    handbrake = false;
    rightNow = false;
    lx = 0.0F;
    ly = 0.0F;
  }
#endif

  Buggy::Input bin{};
  bin.steer = lx;
  bin.stickY = ly;
  bin.throttle = gas ? 1.0F : 0.0F;
  bin.brake = brake ? 1.0F : 0.0F;
  bin.handbrake = handbrake;
  bin.rightNow = rightNow;
  bin.swayFront = swayConnected[0];
  bin.swayRear = swayConnected[1];

  Buggy::CornerConfig cfg[4];
  buildBuggyCorners(cfg);
  Buggy::WorldParams wp{kWorld, nullptr, 0};

  Buggy::step(&buggy, dt, bin, cfg, wp, buggyTerrainFn, nullptr);
  if (!Buggy::finiteState(buggy)) {
    Buggy::sanitize(&buggy, cfg, buggyTerrainFn, nullptr);
    quietBuggyTravel();
  }
  if (buggy.justRighted) {
    say("BUGGY RIGHTED");
  }
  syncCarFromBuggy();
  resolveBuggySolids(dt);

  Landmarks::block(&carPos.x, &carPos.z, 2.15F);
  buggy.x = carPos.x;
  buggy.z = carPos.z;
  {
    float belly = carPos.y - 0.18F;
    float mid = Landmarks::rideY(carPos.x, carPos.z);
    if (belly < mid) {
      carPos.y += mid - belly;
      buggy.y = carPos.y;
    }
  }
#ifdef RACER_TEST_HILL
  {
    const float kSag = 0.06F;
    float worst = 1.0e9F;
    for (int i = 0; i < 4; i++) {
      float clear = corners[i].shock.travel - buggy.wheels[i].compression;
      if (clear < worst) worst = clear;
    }
    float along = buggy.forwardSpeed / Terrain::kUnitsPerMetre;
    hillRecord("UTE", carPos.x, carPos.y, carPos.z, along, worst, dt);
  }
#endif
}

void RacerGame::syncBuggySolids() {
  BuggyHit::reset();
#ifdef RACER_WAX_BENCH
  // Wax bench: 4x4 table, solid at standing height.
  BuggyHit::addBox(benchPos.x, benchPos.y + 0.48F, benchPos.z, 0.0F, kBenchHalf,
                   0.48F, kBenchHalf, BuggyHit::TagBench, 0.12F);
#endif
  // Depot shed: side walls, closed back, four posts. Front stays open.
  const float hx = kBayHalfX + 0.4F, hz = kBayHalfZ + 0.4F;
  BuggyHit::addBox(bayPos.x - hx, bayPos.y + 1.6F, bayPos.z, 0.0F, 0.18F, 1.6F,
                   hz, BuggyHit::TagDepot, 0.18F);
  BuggyHit::addBox(bayPos.x + hx, bayPos.y + 1.6F, bayPos.z, 0.0F, 0.18F, 1.6F,
                   hz, BuggyHit::TagDepot, 0.18F);
  BuggyHit::addBox(bayPos.x, bayPos.y + 1.6F, bayPos.z + hz, 0.0F, hx, 1.6F,
                   0.18F, BuggyHit::TagDepot, 0.18F);
  BuggyHit::addCapsule(bayPos.x - hx, bayPos.y + 1.6F, bayPos.z - hz, 0.16F,
                       1.6F, BuggyHit::TagDepot, 0.16F);
  BuggyHit::addCapsule(bayPos.x + hx, bayPos.y + 1.6F, bayPos.z - hz, 0.16F,
                       1.6F, BuggyHit::TagDepot, 0.16F);
  BuggyHit::addCapsule(bayPos.x - hx, bayPos.y + 1.6F, bayPos.z + hz, 0.16F,
                       1.6F, BuggyHit::TagDepot, 0.16F);
  BuggyHit::addCapsule(bayPos.x + hx, bayPos.y + 1.6F, bayPos.z + hz, 0.16F,
                       1.6F, BuggyHit::TagDepot, 0.16F);
  for (int i = 0; i < kCubeCount; i++) {
    const Cube& c = cubes[i];
    BuggyHit::addBox(c.pos.x, c.pos.y + c.size, c.pos.z, 0.0F, c.size, c.size,
                     c.size, BuggyHit::TagCrate, 0.22F);
  }
  if (!inLoader) {
    BuggyHit::addBox(loader.joint.x, loader.joint.y + 1.1F, loader.joint.z,
                     loader.yawR, 1.25F, 1.25F, 2.55F, BuggyHit::TagMachine,
                     0.16F);
  }
  if (!inExcav) {
    BuggyHit::addBox(excav.origin.x, excav.origin.y + 1.3F, excav.origin.z,
                     excav.yaw, 1.55F, 1.40F, 2.35F, BuggyHit::TagMachine,
                     0.16F);
  }
  if (!inDozer) {
    BuggyHit::addBox(dozer.origin.x, dozer.origin.y + 1.2F, dozer.origin.z,
                     dozer.yaw, 1.85F, 1.30F, 2.85F, BuggyHit::TagMachine,
                     0.16F);
  }
  if (!inSkid) {
    BuggyHit::addBox(skid.origin.x, skid.origin.y + 1.0F, skid.origin.z,
                     skid.yaw, 1.10F, 1.15F, 1.65F, BuggyHit::TagMachine, 0.16F);
  }
  if (!inGrader) {
    BuggyHit::addBox(grader.origin.x, grader.origin.y + 1.4F, grader.origin.z,
                     grader.yaw, 1.50F, 1.50F, 4.05F, BuggyHit::TagMachine,
                     0.16F);
  }
  if (!inCrane) {
    BuggyHit::addBox(crane.origin.x, crane.origin.y + 1.5F, crane.origin.z,
                     crane.yaw, 1.40F, 1.60F, 3.20F, BuggyHit::TagMachine,
                     0.16F);
  }
  if (!inAdt) {
    BuggyHit::addBox(adt.joint.x, adt.joint.y + 1.2F, adt.joint.z, adt.yawC,
                     1.30F, 1.30F, 3.05F, BuggyHit::TagMachine, 0.16F);
  }
  // Cabins, poles, rails, beacon, and nearby pines and boulders.
  float fx = playerPos.x;
  float fz = playerPos.z;
  if (inCar) {
    fx = carPos.x;
    fz = carPos.z;
  } else if (inLoader) {
    fx = loader.joint.x;
    fz = loader.joint.z;
  } else if (inExcav) {
    fx = excav.x;
    fz = excav.z;
  } else if (inDozer) {
    fx = dozer.x;
    fz = dozer.z;
  } else if (inSkid) {
    fx = skid.x;
    fz = skid.z;
  } else if (inGrader) {
    fx = grader.x;
    fz = grader.z;
  } else if (inCrane) {
    fx = crane.x;
    fz = crane.z;
  } else if (inAdt) {
    fx = adt.cx;
    fz = adt.cz;
  }
  Landmarks::addSolids(fx, fz);
  BuggyHit::rebuild();
}

void RacerGame::resolveBuggySolids(float dt) {
  syncBuggySolids();
  BuggyHit::Body body;
  body.x = buggy.x;
  body.y = buggy.y + 0.35F;
  body.z = buggy.z;
  body.vx = buggy.vx;
  body.vy = buggy.vy;
  body.vz = buggy.vz;
  body.yaw = buggy.yaw;
  body.yawRate = buggy.yawRate;
  body.halfLen = 2.15F;
  body.radius = 1.18F;
  body.halfH = 0.55F;
  int hits = BuggyHit::resolve(&body, dt);
  if (hits <= 0) return;
  buggy.x = body.x;
  buggy.z = body.z;
  if (buggy.x < -kWorld) buggy.x = -kWorld;
  if (buggy.x > kWorld) buggy.x = kWorld;
  if (buggy.z < -kWorld) buggy.z = -kWorld;
  if (buggy.z > kWorld) buggy.z = kWorld;
  buggy.vx = body.vx;
  buggy.vy = body.vy;
  buggy.vz = body.vz;
  buggy.yaw = body.yaw;
  buggy.yawRate = body.yawRate;
  float fwd[3], right[3], up[3];
  Buggy::basis(buggy.yaw, buggy.pitch, buggy.roll, fwd, right, up);
  buggy.forwardSpeed = buggy.vx * fwd[0] + buggy.vy * fwd[1] + buggy.vz * fwd[2];
  buggy.lateralSpeed = buggy.vx * right[0] + buggy.vy * right[1] + buggy.vz * right[2];
  syncCarFromBuggy();
}

// M14: seated chase cameras sit 14-15 units behind the machine. Backed into a
// hill or looking out of a pit, the camera went under the ground and the
// ground hid the machine. Keep the eye above the ground and the sight line
// to the machine over it.
void RacerGame::keepCamOverGround() {
  const float kClear = 1.2F;
  float g = Landmarks::rideY(camPos.x, camPos.z);
  if (camPos.y < g + kClear) camPos.y = g + kClear;
  // The far half of the sight line only: near the machine the look point
  // sits at blade height, often below the ground around a cut.
  for (int k = 1; k <= 2; k++) {
    float t = 0.25F * static_cast<float>(k);
    float px = camPos.x + (camLook.x - camPos.x) * t;
    float pz = camPos.z + (camLook.z - camPos.z) * t;
    float py = camPos.y + (camLook.y - camPos.y) * t;
    float gh = Landmarks::rideY(px, pz) + 0.4F;
    if (gh > py) camPos.y += (gh - py) / (1.0F - t);
  }
}

// M14: is a machine (bounding sphere centre c, radius r, world units) inside
// the view cone? Conservative: a 46 degree half-angle cone covers the 62
// degree (vertical) frustum's corners. *dist gets the camera distance.
bool RacerGame::machineInView(const Vec4& c, float r, float* dist) const {
  float dx = c.x - camPos.x, dy = c.y - camPos.y, dz = c.z - camPos.z;
  float d2 = dx * dx + dy * dy + dz * dz;
  float d = sqrtf(d2);
  if (dist) *dist = d;
  if (d <= r + 0.5F) return true;
  float fx = camLook.x - camPos.x, fy = camLook.y - camPos.y, fz = camLook.z - camPos.z;
  float fl = sqrtf(fx * fx + fy * fy + fz * fz);
  if (fl < 1e-4F) return true;
  float cosT = (dx * fx + dy * fy + dz * fz) / (d * fl);
  // cos(46 deg + asin(r / d))
  float sr = r / d;
  float cr = sqrtf(1.0F - sr * sr);
  const float c46 = 0.69466F, s46 = 0.71934F;
  float lim = c46 * cr - s46 * sr;
  return cosT >= lim;
}

void RacerGame::updateCamera(float dt) {
  if (inLoader || inExcav || inDozer || inSkid || inGrader || inCrane || inAdt) {
    if (inLoader) updateLoaderCamera(dt);
    else if (inExcav) updateExcavCamera(dt);
    else if (inDozer) updateDozerCamera(dt);
    else if (inSkid) updateSkidCamera(dt);
    else if (inGrader) updateGraderCamera(dt);
    else if (inCrane) updateCraneCamera(dt);
    else updateAdtCamera(dt);
#ifndef RACER_LOADER_TEST
    if (!firstPerson) keepCamOverGround();
#endif
    return;
  }
  if (atBench) {
    const float dist = 14.0F;
    float cp = Math::cos(benchPitch);
    float sp = Math::sin(benchPitch);
    float cy = Math::cos(benchYaw);
    float sy = Math::sin(benchYaw);
    camLook = Vec4(benchPos.x, benchPos.y + 0.95F, benchPos.z);
    camPos = Vec4(camLook.x - sy * cp * dist, camLook.y + sp * dist,
                  camLook.z - cy * cp * dist);
    return;
  }

  if (firstPerson) {
    Vec4 eye;
    float yaw;
    float pitch;
    if (inCar) {
      // Driver's eye: in the left seat of the cab, a hand under the roof,
      // rides with the chassis.
      Vec4 fwd, right, up;
      carBasis(&fwd, &right, &up);
      eye = Vec4(carPos.x, carPos.y, carPos.z) + right * kSeatX +
            up * kCockpitEyeY + fwd * kCockpitEyeZ;
      yaw = carYaw + fpYaw;
      // Looking a touch down the road, so the top of the steering wheel and
      // the dash sit at the bottom of the view.
      pitch = carPitch + fpPitch - 0.10F;
      if (pitch > kFpPitchMax) pitch = kFpPitchMax;
      if (pitch < -kFpPitchMax) pitch = -kFpPitchMax;
      BuggyCam::Target t;
      t.x = carPos.x;
      t.y = carPos.y;
      t.z = carPos.z;
      t.vx = buggy.vx;
      t.vy = buggy.vy;
      t.vz = buggy.vz;
      t.yaw = carYaw;
      t.pitch = carPitch;
      t.lookYaw = camYaw;
      t.lookPitch = camPitch;
      t.airborne = (buggy.groundedCount == 0 || fabsf(buggy.vy) > 1.6F) ? 1 : 0;
      t.landImpact = 0.0F;
      if (!carCam.primed) BuggyCam::reset(&carCam, &t);
      BuggyCam::update(&carCam, &t, dt);
      eye.x += carCam.shakeX * 0.45F;
      eye.y += carCam.shakeY * 0.45F;
      eye.z += carCam.shakeZ * 0.45F;
    } else {
      eye = Vec4(playerPos.x, playerPos.y + kFpEye, playerPos.z);
      yaw = fpYaw;
      pitch = fpPitch;
    }
    float cp = Math::cos(pitch);
    camPos = Vec4(eye.x, eye.y, eye.z);
    camLook = Vec4(eye.x + Math::sin(yaw) * cp * 4.0F,
                   eye.y + Math::sin(pitch) * 4.0F,
                   eye.z + Math::cos(yaw) * cp * 4.0F);
    camYaw = yaw;
    return;
  }

  if (!lookHeld) {
    float facing = inCar ? carYaw : playerYaw;
    float d = facing - camYaw;
    while (d > Math::PI) d -= Math::PI * 2.0F;
    while (d < -Math::PI) d += Math::PI * 2.0F;
    // Glued behind the body while driving. After a right-stick look, swing
    // back slowly until the view is centered again.
    float rate = lookReturning ? 1.35F : (inCar ? 16.0F : kFootFollow);
    float blend = 1.0F - expf(-rate * dt);
    camYaw += d * blend;
    if (lookReturning) {
      camPitch += (0.42F - camPitch) * blend;
      if (fabsf(d) < 0.02F && fabsf(camPitch - 0.42F) < 0.02F) {
        camYaw = facing;
        camPitch = 0.42F;
        lookReturning = false;
      }
    }
  }

  if (inCar) {
    BuggyCam::Target t;
    t.x = carPos.x;
    t.y = carPos.y;
    t.z = carPos.z;
    t.vx = buggy.vx;
    t.vy = buggy.vy;
    t.vz = buggy.vz;
    t.yaw = carYaw;
    t.pitch = carPitch;
    t.lookYaw = camYaw;
    t.lookPitch = camPitch;
    t.airborne = (buggy.groundedCount == 0 || fabsf(buggy.vy) > 1.6F) ? 1 : 0;
    t.landImpact = 0.0F;
    if (!carCam.primed) BuggyCam::reset(&carCam, &t);
    BuggyCam::update(&carCam, &t, dt);
    camPos = Vec4(carCam.x + carCam.shakeX, carCam.y + carCam.shakeY,
                  carCam.z + carCam.shakeZ);
    camLook = Vec4(carCam.lx + carCam.shakeX * 0.35F,
                   carCam.ly + carCam.shakeY * 0.35F,
                   carCam.lz + carCam.shakeZ * 0.35F);
    return;
  }

  Vec4 target = playerPos;
  // On foot the chase camera stays higher and farther than the ute's.
  float dist = 16.0F;
  float lookY = 1.2F;
  float cp = Math::cos(camPitch);
  float sp = Math::sin(camPitch);
  float cy = Math::cos(camYaw);
  float sy = Math::sin(camYaw);

  float height = target.y + 4.5F + sp * dist * 0.35F;
  if (height < target.y + 1.6F) height = target.y + 1.6F;

  Vec4 desired(target.x - sy * cp * dist, height,
               target.z - cy * cp * dist);

  // Was 0.22 per frame, so the lag depended on the frame rate. Same feel as
  // that at 30 FPS, now in time units.
  camPos += (desired - camPos) * (1.0F - powf(0.78F, dt * kFeelHz));
  camLook = Vec4(target.x, target.y + lookY, target.z);
}

void RacerGame::pushCubesFromCircle(float cx, float cz, float radius, float vx,
                                    float vz, float strength) {
  for (int i = 0; i < kCubeCount; i++) {
    Cube& c = cubes[i];
    float minx = c.pos.x - c.size;
    float maxx = c.pos.x + c.size;
    float minz = c.pos.z - c.size;
    float maxz = c.pos.z + c.size;
    float qx = cx;
    if (qx < minx) qx = minx;
    if (qx > maxx) qx = maxx;
    float qz = cz;
    if (qz < minz) qz = minz;
    if (qz > maxz) qz = maxz;
    float dx = cx - qx;
    float dz = cz - qz;
    float d2 = dx * dx + dz * dz;
    if (d2 > radius * radius) continue;

    float ground = Terrain::heightAt(cx, cz);
    if (c.pos.y > ground + 2.4F) continue;

    float dist = sqrtf(d2);
    float nx;
    float nz;
    if (dist < 0.0001F) {
      nx = c.pos.x - cx;
      nz = c.pos.z - cz;
      float n2 = nx * nx + nz * nz;
      if (n2 < 0.0001F) {
        nx = 1.0F;
        nz = 0.0F;
      } else {
        float inv = 1.0F / sqrtf(n2);
        nx *= inv;
        nz *= inv;
      }
      dist = 0.0F;
    } else {
      nx = dx / dist;
      nz = dz / dist;
    }

    float pen = radius - dist;
    c.pos.x -= nx * pen;
    c.pos.z -= nz * pen;

    float rel = vx * (-nx) + vz * (-nz);
    if (rel < 0.0F) rel = 0.0F;
    float kick = rel * strength + 3.0F * strength;
    c.vel.x -= nx * kick;
    c.vel.z -= nz * kick;
    if (rel > 4.0F) c.vel.y += rel * 0.22F;
  }
}

void RacerGame::updateCubes(float dt) {
  if (dt < 0.001F) dt = 0.001F;
  if (dt > 0.05F) dt = 0.05F;

  for (int i = 0; i < kCubeCount; i++) {
    Cube& c = cubes[i];
    c.vel.y -= kGravity * dt;
    c.vel.x *= (1.0F - kAirDrag * dt);
    c.vel.z *= (1.0F - kAirDrag * dt);
    c.pos.x += c.vel.x * dt;
    c.pos.y += c.vel.y * dt;
    c.pos.z += c.vel.z * dt;

    float ground = Terrain::heightAt(c.pos.x, c.pos.z);
    if (c.pos.y <= ground) {
      c.pos.y = ground;
      if (c.vel.y < 0.0F) c.vel.y = 0.0F;
      float damp = 1.0F - kGroundFric * dt;
      if (damp < 0.0F) damp = 0.0F;
      c.vel.x *= damp;
      c.vel.z *= damp;
      float hx = Terrain::heightAt(c.pos.x + 1.2F, c.pos.z);
      float hz = Terrain::heightAt(c.pos.x, c.pos.z + 1.2F);
      c.vel.x += (ground - hx) * 14.0F * dt;
      c.vel.z += (ground - hz) * 14.0F * dt;
    }

    float limit = kWorld - c.size;
    if (c.pos.x < -limit) {
      c.pos.x = -limit;
      if (c.vel.x < 0.0F) c.vel.x *= -0.3F;
    }
    if (c.pos.x > limit) {
      c.pos.x = limit;
      if (c.vel.x > 0.0F) c.vel.x *= -0.3F;
    }
    if (c.pos.z < -limit) {
      c.pos.z = -limit;
      if (c.vel.z < 0.0F) c.vel.z *= -0.3F;
    }
    if (c.pos.z > limit) {
      c.pos.z = limit;
      if (c.vel.z > 0.0F) c.vel.z *= -0.3F;
    }
  }

  for (int pass = 0; pass < 4; pass++) {
    for (int i = 0; i < kCubeCount; i++) {
      for (int j = i + 1; j < kCubeCount; j++) {
        Cube& a = cubes[i];
        Cube& b = cubes[j];
        float ox = (a.size + b.size) - fabsf(a.pos.x - b.pos.x);
        float oz = (a.size + b.size) - fabsf(a.pos.z - b.pos.z);
        float ay0 = a.pos.y;
        float ay1 = a.pos.y + a.size * 2.0F;
        float by0 = b.pos.y;
        float by1 = b.pos.y + b.size * 2.0F;
        float oy = (ay1 < by1 ? ay1 : by1) - (ay0 > by0 ? ay0 : by0);
        if (ox <= 0.0F || oz <= 0.0F || oy <= 0.0F) continue;

        if (oy <= ox && oy <= oz) {
          if (a.pos.y < b.pos.y) {
            b.pos.y += oy;
            if (b.vel.y < 0.0F) b.vel.y = 0.0F;
          } else {
            a.pos.y += oy;
            if (a.vel.y < 0.0F) a.vel.y = 0.0F;
          }
        } else if (ox < oz) {
          float dir = (a.pos.x < b.pos.x) ? -1.0F : 1.0F;
          a.pos.x += dir * ox * 0.5F;
          b.pos.x -= dir * ox * 0.5F;
          float rv = a.vel.x - b.vel.x;
          a.vel.x -= rv * 0.5F;
          b.vel.x += rv * 0.5F;
        } else {
          float dir = (a.pos.z < b.pos.z) ? -1.0F : 1.0F;
          a.pos.z += dir * oz * 0.5F;
          b.pos.z -= dir * oz * 0.5F;
          float rv = a.vel.z - b.vel.z;
          a.vel.z -= rv * 0.5F;
          b.vel.z += rv * 0.5F;
        }
      }
    }
  }

  float c = Math::cos(carYaw);
  float s = Math::sin(carYaw);
  pushCubesFromCircle(carPos.x, carPos.z, 2.6F, s * carSpeed, c * carSpeed,
                      1.15F);
  if (!inCar) {
    float pc = Math::cos(playerYaw);
    float ps = Math::sin(playerYaw);
    pushCubesFromCircle(playerPos.x, playerPos.z, 0.7F, ps * 6.0F, pc * 6.0F,
                        0.55F);
  }
}

void RacerGame::drawWorld() {
  Vec4 focus = inCar ? carPos : playerPos;
  // Tiles stay 12 units so the checker border and the snap-flicker remain.
  // Each tile edge is split so the line follows the hills instead of one chord.
  const float tile = 12.0F;
  const int n = 5;
  const int sub = 3;
  const float seg = tile / static_cast<float>(sub);
  Color snow(248.0F, 236.0F, 228.0F);
  Color shade(186.0F, 170.0F, 214.0F);
  float x0 = floorf(focus.x / tile) * tile;
  float z0 = floorf(focus.z / tile) * tile;
  // Lattice index of (x0, z0); heights come from the init-time table.
  int gx0 = static_cast<int>(x0 / kGridStep);
  int gz0 = static_cast<int>(z0 / kGridStep);
  for (int i = -n; i <= n; i++) {
    for (int j = -n; j < n; j++) {
      float x = x0 + static_cast<float>(i) * tile;
      float z = z0 + static_cast<float>(j) * tile;
      int gx = gx0 + i * sub;
      int gz = gz0 + j * sub;
      const Color& col = ((i + j) & 1) ? snow : shade;
      float hA = gridHeight(gx, gz);
      for (int s = 0; s < sub; s++) {
        float zA = z + seg * static_cast<float>(s);
        float zB = zA + seg;
        float hB = gridHeight(gx, gz + s + 1);
        line(Vec4(x, hA + 0.04F, zA), Vec4(x, hB + 0.04F, zB), col);
        hA = hB;
      }
    }
  }
  for (int j = -n; j <= n; j++) {
    for (int i = -n; i < n; i++) {
      float z = z0 + static_cast<float>(j) * tile;
      float x = x0 + static_cast<float>(i) * tile;
      int gx = gx0 + i * sub;
      int gz = gz0 + j * sub;
      const Color& col = ((i + j) & 1) ? snow : shade;
      float hA = gridHeight(gx, gz);
      for (int s = 0; s < sub; s++) {
        float xA = x + seg * static_cast<float>(s);
        float xB = xA + seg;
        float hB = gridHeight(gx + s + 1, gz);
        line(Vec4(xA, hA + 0.04F, z), Vec4(xB, hB + 0.04F, z), col);
        hA = hB;
      }
    }
  }
}

void RacerGame::drawCubes() {
  Color ice(214.0F, 196.0F, 232.0F);
  Color ghost(255.0F, 176.0F, 214.0F);
  float g = ((glitchPhase & 16) != 0) ? 0.07F : -0.04F;
  for (int i = 0; i < kCubeCount; i++) {
    drawBoxYaw(cubes[i].pos, 0.0F, cubes[i].size, cubes[i].size, cubes[i].size,
               ice);
    Vec4 echo = cubes[i].pos;
    echo.x += g;
    echo.z -= g;
    drawBoxYaw(echo, 0.0F, cubes[i].size, cubes[i].size, cubes[i].size, ghost);
  }
}

void RacerGame::doorHint(const Vec4& d) {
  Color hint(255.0F, 210.0F, 140.0F);
  const float r = 0.9F;
  for (int i = 0; i < 16; i++) {
    float a0 = (static_cast<float>(i) / 16.0F) * 6.2831853F;
    float a1 = (static_cast<float>(i + 1) / 16.0F) * 6.2831853F;
    line(Vec4(d.x + cosf(a0) * r, d.y + 0.08F, d.z + sinf(a0) * r), Vec4(d.x + cosf(a1) * r, d.y + 0.08F, d.z + sinf(a1) * r),
         hint);
  }
}

void RacerGame::drawWheel(const Vec4& center, const Vec4& axleIn, float spin,
                          float radius, const Color& rubber, const Color& hub, float omega) {
#ifndef RACER_CAR_WIRE
  if (solidWheels) {
    Solid::V3 c = Solid::v3(center), ax = Solid::v3(axleIn);
    if (Solid::dot(ax, c - Solid::v3(wheelHubRef)) < 0.0F) ax = ax * -1.0F;
    Solid::wheel(c, ax, radius, 0.137F, spin, Color(40.0F, 38.0F, 48.0F), hub);
    // Cheap motion cue: two trailing spokes once the tire is spinning fast.
    float wabs = omega < 0.0F ? -omega : omega;
    if (wabs > 18.0F) {
      Vec4 axle = axleIn;
      axle.normalize();
      Vec4 tmp(0.0F, 1.0F, 0.0F);
      if (fabsf(axle.y) > 0.85F) tmp = Vec4(0.0F, 0.0F, 1.0F);
      Vec4 u = tmp.cross(axle);
      u.normalize();
      Vec4 v = axle.cross(u);
      v.normalize();
      Color blur(210.0F, 196.0F, 170.0F);
      float trail = 0.28F + 0.012F * (wabs > 40.0F ? 40.0F : wabs);
      for (int k = 1; k <= 2; k++) {
        float a = spin - trail * static_cast<float>(k);
        Vec4 tip = center + u * (Math::cos(a) * radius * 0.72F) +
                   v * (Math::sin(a) * radius * 0.72F);
        line(center, tip, blur);
      }
    }
    return;
  }
#endif
  Vec4 axle = axleIn;
  axle.normalize();
  Vec4 tmp(0.0F, 1.0F, 0.0F);
  if (fabsf(axle.y) > 0.85F) tmp = Vec4(0.0F, 0.0F, 1.0F);
  Vec4 u = tmp.cross(axle);
  u.normalize();
  Vec4 v = axle.cross(u);
  v.normalize();
  const int N = 14;
  const float halfW = 0.137F;  // 225 mm tread
  for (int side = -1; side <= 1; side += 2) {
    Vec4 c = center + axle * (halfW * static_cast<float>(side));
    Vec4 prev;
    for (int i = 0; i <= N; i++) {
      float a = spin + (static_cast<float>(i % N) / static_cast<float>(N)) *
                           Math::PI * 2.0F;
      Vec4 p = c + u * (Math::cos(a) * radius) + v * (Math::sin(a) * radius);
      if (i > 0) line(prev, p, rubber);
      prev = p;
    }
  }
  for (int i = 0; i < N; i += 2) {
    float a = spin + (static_cast<float>(i) / static_cast<float>(N)) * Math::PI * 2.0F;
    Vec4 inner = center + u * (Math::cos(a) * radius) + v * (Math::sin(a) * radius);
    Vec4 outer = inner + axle * halfW - axle * halfW;
    (void)outer;
    line(center + axle * (-halfW) + u * (Math::cos(a) * radius) +
             v * (Math::sin(a) * radius),
         center + axle * halfW + u * (Math::cos(a) * radius) +
             v * (Math::sin(a) * radius),
         rubber);
  }
  Color spoke(255.0F, 206.0F, 156.0F);
  for (int i = 0; i < 4; i++) {
    float a = spin + static_cast<float>(i) * Math::PI * 0.5F;
    line(center, center + u * (Math::cos(a) * radius * 0.82F) +
                     v * (Math::sin(a) * radius * 0.82F),
         spoke);
  }
  line(center - axle * halfW, center + axle * halfW, hub);
}


#ifndef RACER_PLAYER_WIRE
// M17: the player as a low-poly robot (Solid kit), replacing the line
// penguin. A walk cycle from the distance the feet moved: legs and arms
// swing opposite, the body bobs. Seated (scaled axes) it sits still.
void RacerGame::drawRobot(const Vec4& feet, const Vec4& fwdIn, const Vec4& rightIn, const Vec4& upIn) {
  using namespace Solid;
  const Color shell(236.0F, 214.0F, 228.0F), joint(92.0F, 52.0F, 118.0F), accent(255.0F, 156.0F, 104.0F);
  const Color visor(130.0F, 230.0F, 255.0F), darkC(56.0F, 40.0F, 72.0F);
  float upLen = sqrtf(upIn.x * upIn.x + upIn.y * upIn.y + upIn.z * upIn.z);
  bool seated = upLen < 0.9F;
  float swing = 0.0F, bob = 0.0F;
  if (!seated) {
    float dx = feet.x - robotPrevPos.x, dz = feet.z - robotPrevPos.z;
    float d = sqrtf(dx * dx + dz * dz);
    if (d < 1.5F) robotWalkPhase += d * 3.4F;
    robotSpeed = robotSpeed * 0.8F + (d < 1.5F ? d : 0.0F) * 60.0F * 0.2F;
    robotPrevPos = feet;
    float amt = robotSpeed / 4.0F;
    if (amt > 1.0F) amt = 1.0F;
    swing = sinf(robotWalkPhase) * 0.55F * amt;
    bob = fabsf(cosf(robotWalkPhase)) * 0.05F * amt;
  }
  const bool wasLow = lowDetail();
  if (seated) setLowDetail(true);  // seated: small behind glass, rebuilt every frame
  Frame F;
  if (seated) {
    // Seated: smaller and sunk into the seat so the head clears the cab roof.
    const float sc = 0.65F;
    V3 uS = v3(upIn) * sc;
    F.setRaw(v3(feet) - uS * 0.7F, v3(fwdIn) * sc, uS, v3(rightIn) * sc);
  } else {
    F.setRaw(v3(feet), v3(fwdIn), v3(upIn), v3(rightIn));
  }
  // Legs: hip -> foot swung about the hip (fore/aft), feet as small boxes.
  for (int s = -1; s <= 1; s += 2) {
    float sx = static_cast<float>(s);
    float a = seated ? 1.2F : swing * sx;
    float hipU = 0.78F + bob;
    float kf = sinf(a) * 0.36F, ku = hipU - cosf(a) * 0.36F;
    float a2 = seated ? 0.0F : (a < 0.0F ? a * 0.3F : a * 1.4F);
    float ff = kf - sinf(a2 - 0.0F) * 0.0F + (seated ? 0.0F : sinf(a2) * 0.05F);
    float fu = seated ? 0.08F : 0.10F + (ku - 0.40F > 0.0F ? ku - 0.40F : 0.0F) * 0.3F;
    V3 hip = F.p(0.0F, hipU, 0.14F * sx), knee = F.p(kf, ku, 0.15F * sx), ankle = F.p(ff, fu, 0.15F * sx);
    prism(hip, knee, 0.075F, F.k, 6, F.f, shell);
    prism(knee, ankle, 0.065F, F.k, 6, F.f, shell);
    prism(F.p(kf, ku, 0.15F * sx - 0.09F), F.p(kf, ku, 0.15F * sx + 0.09F), 0.08F, F.k, 6, F.f, joint);
    cbox(F, ff - 0.09F, ff + 0.20F, fu - 0.10F, fu + 0.02F, 0.15F * sx - 0.08F, 0.15F * sx + 0.08F, 0.03F, accent);
  }
  // Pelvis, torso with a chest light, neck, head with a visor and antenna.
  float bu = bob;
  cbox(F, -0.15F, 0.15F, 0.72F + bu, 0.86F + bu, -0.22F, 0.22F, 0.04F, joint);
  cbox(F, -0.18F, 0.18F, 0.86F + bu, 1.36F + bu, -0.28F, 0.28F, 0.08F, shell);
  quad(Body, F.p(0.185F, 1.08F + bu, -0.10F), F.p(0.185F, 1.08F + bu, 0.10F), F.p(0.185F, 1.22F + bu, 0.10F),
       F.p(0.185F, 1.22F + bu, -0.10F), (glitchPhase & 16) ? visor : accent);
  prism(F.p(0.0F, 1.36F + bu, 0.0F), F.p(0.0F, 1.44F + bu, 0.0F), 0.07F, F.k, 6, F.f, joint);
  float hy = 1.44F + bu;
  cbox(F, -0.17F, 0.19F, hy, hy + 0.34F, -0.20F, 0.20F, 0.08F, shell);
  cbox(F, 0.17F, 0.20F, hy + 0.12F, hy + 0.24F, -0.15F, 0.15F, 0.02F, visor);
  prism(F.p(-0.04F, hy + 0.34F, 0.08F), F.p(-0.04F, hy + 0.50F, 0.08F), 0.015F, F.k, 4, F.f, darkC, false, false);
  cbox(F, -0.07F, -0.01F, hy + 0.50F, hy + 0.56F, 0.05F, 0.11F, 0.01F, accent);
  // Arms: shoulder ball, upper and lower arm swinging opposite the legs.
  for (int s = -1; s <= 1; s += 2) {
    float sx = static_cast<float>(s);
    float a = seated ? 0.9F : -swing * sx * 0.8F;
    float shU = 1.30F + bu;
    V3 sh = F.p(0.0F, shU, 0.34F * sx);
    float ef = sinf(a) * 0.30F, eu = shU - cosf(a) * 0.30F;
    V3 el = F.p(ef, eu, 0.36F * sx);
    float a2 = a + (seated ? 0.6F : 0.35F);
    V3 hd = F.p(ef + sinf(a2) * 0.28F, eu - cosf(a2) * 0.28F, 0.36F * sx);
    prism(F.p(0.0F, shU, 0.27F * sx), F.p(0.0F, shU, 0.40F * sx), 0.09F, F.k, 6, F.f, joint);
    prism(sh, el, 0.055F, F.k, 6, F.f, shell);
    prism(el, hd, 0.05F, F.k, 6, F.f, shell);
    Frame H;
    H.setRaw(hd, F.fk, F.uk, F.rk);
    cbox(H, -0.05F, 0.05F, -0.08F, 0.02F, -0.05F, 0.05F, 0.02F, joint);
  }
  if (!seated) shadow(F, 0.42F, 0.36F);  // V4: contact shadow under the robot
  setLowDetail(wasLow);
}
#endif

void RacerGame::drawPenguin(const Vec4& feet, const Vec4& fwd, const Vec4& right,
                            const Vec4& up) {
#ifndef RACER_PLAYER_WIRE
  drawRobot(feet, fwd, right, up);
  return;
#endif
  Color black(92.0F, 52.0F, 118.0F);
  Color white(255.0F, 214.0F, 226.0F);
  Color orange(255.0F, 156.0F, 104.0F);
  Color eye(64.0F, 36.0F, 82.0F);
  auto ring = [&](const Vec4& c, float rx, float ry, const Vec4& axisA,
                  const Vec4& axisB, const Color& col) {
    const int N = 10;
    Vec4 prev;
    for (int i = 0; i <= N; i++) {
      float a = (static_cast<float>(i % N) / static_cast<float>(N)) * Math::PI * 2.0F;
      Vec4 p = c + axisA * (Math::cos(a) * rx) + axisB * (Math::sin(a) * ry);
      if (i > 0) line(prev, p, col);
      prev = p;
    }
  };
  Vec4 hip = feet + up * 0.15F;
  Vec4 belly = feet + up * 0.55F + fwd * 0.06F;
  Vec4 chest = feet + up * 0.95F;
  Vec4 neck = feet + up * 1.25F;
  ring(hip, 0.28F, 0.22F, right, fwd, black);
  ring(belly, 0.40F, 0.30F, right, fwd, black);
  ring(chest, 0.34F, 0.26F, right, fwd, black);
  ring(belly + fwd * 0.08F, 0.22F, 0.16F, right, up, white);
  ring(neck, 0.16F, 0.14F, right, fwd, black);
  Vec4 head = feet + up * 1.55F;
  ring(head, 0.24F, 0.22F, right, fwd, black);
  ring(head, 0.24F, 0.22F, right, up, black);
  float go = ((glitchPhase & 16) != 0) ? 0.05F : -0.04F;
  ring(head + right * go, 0.24F, 0.22F, right, fwd, Color(130.0F, 230.0F, 255.0F));
  Vec4 beak = head + fwd * 0.22F + up * 0.02F;
  line(head + fwd * 0.08F + up * 0.06F, beak + fwd * 0.28F, orange);
  line(head + fwd * 0.08F - up * 0.04F, beak + fwd * 0.28F, orange);
  line(head + right * 0.08F + fwd * 0.1F, beak + fwd * 0.28F, orange);
  line(head - right * 0.08F + fwd * 0.1F, beak + fwd * 0.28F, orange);
  line(head + right * 0.1F + fwd * 0.16F + up * 0.06F,
       head + right * 0.1F + fwd * 0.22F + up * 0.06F, eye);
  line(head - right * 0.1F + fwd * 0.16F + up * 0.06F,
       head - right * 0.1F + fwd * 0.22F + up * 0.06F, eye);
  Vec4 shL = chest - right * 0.28F;
  Vec4 shR = chest + right * 0.28F;
  line(shL, shL - right * 0.28F - up * 0.45F + fwd * 0.05F, black);
  line(shR, shR + right * 0.28F - up * 0.45F + fwd * 0.05F, black);
  line(shL - right * 0.28F - up * 0.45F, shL - right * 0.05F - up * 0.55F, black);
  line(shR + right * 0.28F - up * 0.45F, shR + right * 0.05F - up * 0.55F, black);
  Vec4 footL = feet - right * 0.12F;
  Vec4 footR = feet + right * 0.12F;
  line(footL, footL + fwd * 0.28F - right * 0.08F, orange);
  line(footL, footL + fwd * 0.28F + right * 0.02F, orange);
  line(footL + fwd * 0.28F - right * 0.08F, footL + fwd * 0.28F + right * 0.02F, orange);
  line(footR, footR + fwd * 0.28F - right * 0.02F, orange);
  line(footR, footR + fwd * 0.28F + right * 0.08F, orange);
  line(footR + fwd * 0.28F - right * 0.02F, footR + fwd * 0.28F + right * 0.08F, orange);
}

void RacerGame::drawWaxPips(const Vec4& head, const Vec4& right, const Vec4& up) {
  Color pip(255.0F, 186.0F, 96.0F);
  for (int i = 0; i < invCount; i++) {
    float x = (static_cast<float>(i) - 0.5F * static_cast<float>(invCount - 1)) *
              0.14F;
    Vec4 a = head + right * x + up * 0.38F;
    line(a, a + up * 0.16F, pip);
  }
}

void RacerGame::drawPlayer() {
  // First person: the camera is inside the penguin's head (or the driver's).
  if (firstPerson && !atBench) return;
  if (inAdt) {
    const DumpTruck& T = adt;
    Vec4 seat = T.cabPoint(0.85F, 0.70F, -0.45F);
    drawPenguin(seat, T.cF * 0.8F, T.cR * 0.8F, T.cU * 0.62F);
    return;
  }
  if (inCrane) {
    const CraneTruck& D = crane;
    Vec4 seat = D.trackPoint(1.6F, 2.15F, -0.45F);
    drawPenguin(seat, D.tF * 0.8F, D.tR * 0.8F, D.tU * 0.62F);
    return;
  }
  if (inGrader) {
    const Grader& D = grader;
    Vec4 seat = D.trackPoint(-2.0F, 2.30F, -0.45F);
    drawPenguin(seat, D.tF * 0.8F, D.tR * 0.8F, D.tU * 0.62F);
    return;
  }
  if (inSkid) {
    const SkidSteer& D = skid;
#ifndef RACER_PLAYER_WIRE
    Vec4 seat = D.trackPoint(0.25F, 1.40F, 0.0F);  // robot: in the middle of the solid cab
#else
    Vec4 seat = D.trackPoint(-0.2F, 1.40F, 0.0F);
#endif
    drawPenguin(seat, D.tF * 0.8F, D.tR * 0.8F, D.tU * 0.62F);
    return;
  }
  if (inDozer) {
    const Dozer& D = dozer;
    Vec4 seat = D.trackPoint(-0.35F, 2.05F, 0.0F);
    drawPenguin(seat, D.tF * 0.8F, D.tR * 0.8F, D.tU * 0.62F);
    return;
  }
  if (inExcav) {
    // In the excavator cab (left front of the house).
    const Excavator& E = excav;
    Vec4 seat = E.housePoint(0.35F, 1.80F, -0.65F);
    drawPenguin(seat, E.hF * 0.8F, E.hR * 0.8F, E.hU * 0.62F);
    return;
  }
  if (inLoader) {
    // In the loader cab.
    const WheelLoader& L = loader;
    Vec4 seat = L.rearAxle + L.rF * 0.55F + L.rU * 0.95F;
    drawPenguin(seat, L.rF * 0.8F, L.rR * 0.8F, L.rU * 0.62F);
    return;
  }
  if (inCar) {
    Vec4 fwd, right, up;
    carBasis(&fwd, &right, &up);
    // Seated in the left of the cab: feet on the floor pan, and the figure
    // squashed into a sitting pose so the head stays under the roof.
    Vec4 seat = Vec4(carPos.x, carPos.y, carPos.z) + right * kSeatX +
                up * 0.02F + fwd * kSeatFeetZ;
    drawPenguin(seat, fwd * 0.8F, right * 0.8F, up * 0.62F);
    drawWaxPips(seat + up * 1.0F, right, up);
    return;
  }
  float cy = Math::cos(playerYaw);
  float sy = Math::sin(playerYaw);
  Vec4 fwd(sy, 0.0F, cy);
  Vec4 right(cy, 0.0F, -sy);
  Vec4 up(0.0F, 1.0F, 0.0F);
  drawPenguin(playerPos, fwd, right, up);
  drawWaxPips(playerPos + up * 1.85F, right, up);
}

// ---------------------------------------------------------------------------
// Double-wishbone corners.
//
// Each corner is solved in its own lateral plane: s = distance outward from
// the car's centerline, v = height above carPos (the design wheel-centre
// height), both along the body's right/up axes. The chassis owns two inner
// pivots per corner, on a compact subframe at each axle, and a small shock
// hoop on the subframe inboard of the arms. The upright (hub/knuckle) is a
// rigid piece carrying the lower ball joint, the upper ball joint and the
// spindle. Arm lengths and the upright length are constant: given the wheel
// height the suspension travel asks for, the lower arm angle is found by
// bisection, the upper ball joint by intersecting the upper arm circle with
// the upright circle, and the spindle/wheel follow the upright. Front
// uprights then turn by steerAngle about the kingpin axis (the line through
// both ball joints), so the ball joints, and the arms attached to them, never
// move with steering.
// ---------------------------------------------------------------------------
namespace {

struct P2 {
  float s;
  float v;
};

// Ute rework: the whole linkage is the previous (liked) buggy geometry scaled
// by 0.5 about its design wheel centre and placed under the ute (wheel centre
// at s 0.95, v 0), so every angle, the camber curve and the shock lean are
// kept while the sizes become real-car sizes (lower arm 0.34 u = 0.28 m,
// upper 0.26 u = 0.21 m, upright 0.43 u = 0.35 m). All chassis and upright
// points then moved 0.07 inboard (a longer spindle) so the upright and the
// upper ball joint sit inboard of the tyre's inner sidewall (s 0.79).
//
// Chassis inner pivots (fixed to the body), carried by a compact subframe at
// each axle: a side plate per side holding the lower pivot rail and the upper
// pivot bushings, tied across underneath. The front one carries the front
// axle motor and diff, the rear one the rear motor / diff and the engine
// mounts.
// All 0.035 inboard of the El Camino set-up for the RX-8's narrower track,
// so the arm lengths and the camber curve are unchanged.
constexpr P2 kPivotLower{0.445F, 0.09F};
constexpr P2 kPivotUpper{0.485F, 0.49F};
// Design pose (wheel centre at -kStrut + kDesignSag = 0, the static sag)
// that defines the arm lengths and the upright's shape.
constexpr P2 kJointLower0{0.735F, -0.09F};
constexpr P2 kJointUpper0{0.695F, 0.34F};
constexpr P2 kWheel0{kHalfTrack, 0.0F};
constexpr float kRailHalf = 0.25F;    // lower rail half length (legs reach 0.24)
// The upper pivot bushings sit on two short rail stubs, kUpperGap..kUpperRail
// fore/aft of the axle line (upper arm legs pivot at 0.077..0.154 across the
// bench width range). The coilover passes up through the gap between them.
constexpr float kUpperRailHalf = 0.17F;
constexpr float kUpperGap = 0.075F;
// Shock top: a small hoop on the subframe's upper bushing stubs, inboard of
// the arms, so the coilover leans in at the top 12..19 deg from vertical
// through its travel. The front hoop tops out under the hood. Checked through
// full travel: it clears the engine (rear), both diffs, the CV shafts, the
// upper bushing stubs and the upper arm legs at every bench width.
constexpr float kShockTopS = 0.455F;
constexpr float kShockTopV = 0.60F;
// The coilover sits just inboard (toward the car's middle) of the axle line,
// so the CV half-shaft, which runs along the axle line, passes in front of
// (or behind) it instead of through it, and inside the upper arm's legs.
constexpr float kShockFwd = 0.04F;
constexpr float kShockArmT = 0.5F;    // lower mount: this far along the lower arm
constexpr float kShockTab = 0.035F;   // bracket height above the arm axis
constexpr float kShockBody = 0.31F;   // drawn length of the shock body

struct Linkage {
  float lowerLen, upperLen, uprightLen;
  float wheelK, wheelN;      // wheel center in upright coords (along k, n)
  float axleK, axleN;        // axle direction in upright coords
  float spindleLen;          // wheel center back to the upright line
};

const Linkage& linkage() {
  static Linkage L;
  static bool ready = false;
  if (ready) return L;
  auto dist = [](P2 a, P2 b) {
    float ds = a.s - b.s;
    float dv = a.v - b.v;
    return sqrtf(ds * ds + dv * dv);
  };
  L.lowerLen = dist(kPivotLower, kJointLower0);
  L.upperLen = dist(kPivotUpper, kJointUpper0);
  L.uprightLen = dist(kJointLower0, kJointUpper0);
  // k runs up the kingpin, n is k turned 90 degrees outward.
  float ks = (kJointUpper0.s - kJointLower0.s) / L.uprightLen;
  float kv = (kJointUpper0.v - kJointLower0.v) / L.uprightLen;
  float ns = kv;
  float nv = -ks;
  float ws = kWheel0.s - kJointLower0.s;
  float wv = kWheel0.v - kJointLower0.v;
  L.wheelK = ws * ks + wv * kv;
  L.wheelN = ws * ns + wv * nv;
  // Zero camber in the design pose: the axle is the pure lateral direction.
  L.axleK = ks;
  L.axleN = ns;
  L.spindleLen = L.wheelN / L.axleN;
  ready = true;
  return L;
}

struct Pose2 {
  P2 lower, upper, wheel;
  float ks, kv;  // kingpin direction
};

// Pose for a given height of the lower ball joint above the lower pivot.
Pose2 poseFromLowerRise(float dv) {
  const Linkage& L = linkage();
  Pose2 p;
  float run = L.lowerLen * L.lowerLen - dv * dv;
  if (run < 0.0F) run = 0.0F;
  p.lower.s = kPivotLower.s + sqrtf(run);
  p.lower.v = kPivotLower.v + dv;
  // Upper joint: on the upper-arm circle and the upright circle.
  float dx = p.lower.s - kPivotUpper.s;
  float dy = p.lower.v - kPivotUpper.v;
  float d = sqrtf(dx * dx + dy * dy);
  if (d < 1.0e-4F) d = 1.0e-4F;
  float a = (L.upperLen * L.upperLen - L.uprightLen * L.uprightLen + d * d) /
            (2.0F * d);
  float h2 = L.upperLen * L.upperLen - a * a;
  float h = h2 > 0.0F ? sqrtf(h2) : 0.0F;
  float mx = kPivotUpper.s + dx * (a / d);
  float my = kPivotUpper.v + dy * (a / d);
  P2 c1{mx - dy * (h / d), my + dx * (h / d)};
  P2 c2{mx + dy * (h / d), my - dx * (h / d)};
  p.upper = c1.v > c2.v ? c1 : c2;
  p.ks = (p.upper.s - p.lower.s) / L.uprightLen;
  p.kv = (p.upper.v - p.lower.v) / L.uprightLen;
  float ns = p.kv;
  float nv = -p.ks;
  p.wheel.s = p.lower.s + p.ks * L.wheelK + ns * L.wheelN;
  p.wheel.v = p.lower.v + p.kv * L.wheelK + nv * L.wheelN;
  return p;
}

// Wheel height is monotonic in the lower arm rise over this range
// (covers wheel heights of about -0.064 .. 0.62; travel needs -0.06 .. 0.25).
Pose2 solveCornerPose(float wheelV) {
  float lo = -0.25F;
  float hi = 0.31F;
  for (int it = 0; it < 14; it++) {
    float mid = 0.5F * (lo + hi);
    if (poseFromLowerRise(mid).wheel.v < wheelV) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return poseFromLowerRise(0.5F * (lo + hi));
}

Vec4 asPoint(const Vec4& p) {
  Vec4 r(p.x, p.y, p.z, 1.0F);
  return r;
}

// Rodrigues rotation of a direction about a unit axis.
Vec4 rotateAbout(const Vec4& v, const Vec4& axis, float c, float s) {
  Vec4 kxv = axis.cross(v);
  float kd = axis.dot3(v);
  return Vec4(v.x * c + kxv.x * s + axis.x * kd * (1.0F - c),
              v.y * c + kxv.y * s + axis.y * kd * (1.0F - c),
              v.z * c + kxv.z * s + axis.z * kd * (1.0F - c), 0.0F);
}

}  // namespace

float RacerGame::cornerCompression(int i, const Vec4& origin, const Vec4& right,
                                   const Vec4& up, const Vec4& fwd) const {
  const float* wx = kWheelX;
  const float* wz = kWheelZ;
  float travel = corners[i].shock.travel;
#ifdef RACER_TEST_CAR
  // Test build: every corner sweeps its full travel, each a quarter cycle
  // apart, so a screenshot catches droop, mid and bump at once.
  (void)origin;
  (void)right;
  (void)up;
  (void)fwd;
  (void)wx;
  (void)wz;
  // Straight-on front views and the sway bar views (see testCarCamera): each
  // rear corner moves with the front corner on its side (so it hides behind
  // it), and the two sides run opposite each other, which twists the bars. Side view: left and right move together so the far
  // side hides behind the near one, and the axles run opposite each other.
  float phase = static_cast<float>(i) * 1.5707963F;
  int view = testCarView(testClock);
  if (view == 1 || view == 8 || view >= 16) {
    phase = (i & 1) != 0 ? 3.1415927F : 0.0F;
  } else if (view == 2 || view == 6) {
    phase = i >= 2 ? 0.0F : 3.1415927F;
  }
  return travel * (0.5F + 0.5F * sinf(testClock * 1.3F + phase));
#else
  // Live suspension compression from the 4-wheel rigid-body physics solver.
  (void)origin;
  (void)right;
  (void)up;
  (void)fwd;
  (void)wx;
  (void)wz;
  float c = buggy.wheels[i].compression;
  if (c < 0.0F) c = 0.0F;
  if (c > travel) c = travel;
  return c;
#endif
}

void RacerGame::poseCorners(const Vec4& origin, const Vec4& right,
                            const Vec4& up, const Vec4& fwd) {
  const Linkage& L = linkage();
  const float* wx = kWheelX;
  const float* wz = kWheelZ;
  float cs = Math::cos(steerAngle);
  float ss = Math::sin(steerAngle);
  for (int i = 0; i < 4; i++) {
    HubPose& h = hubs[i];
    float sx = wx[i] > 0.0F ? 1.0F : -1.0F;
    float inboard = wz[i] > 0.0F ? -1.0F : 1.0F;  // toward the car's middle
    Vec4 out = right * sx;
    Vec4 station = origin + fwd * wz[i];
    auto at = [&](P2 p, float f) {
      return asPoint(station + out * p.s + up * p.v + fwd * f);
    };
    h.compression = cornerCompression(i, origin, right, up, fwd);
    Pose2 p = solveCornerPose(-kStrut + h.compression);

    h.lowerPivot = at(kPivotLower, 0.0F);
    h.upperPivot = at(kPivotUpper, 0.0F);
    h.lowerJoint = at(p.lower, 0.0F);
    h.upperJoint = at(p.upper, 0.0F);
    h.shockTop = at(P2{kShockTopS, kShockTopV}, inboard * kShockFwd);

    // Upright frame in 3D before steering.
    Vec4 k = out * p.ks + up * p.kv;
    Vec4 n = out * p.kv - up * p.ks;
    Vec4 axleOut = k * L.axleK + n * L.axleN;
    Vec4 wheelOff = k * L.wheelK + n * L.wheelN;
    Vec4 hubF = fwd;
    if (wz[i] > 0.0F) {
      // Steering turns the whole upright about the kingpin. Same sign as the
      // old drawWheel axle (positive swings the nose toward +right).
      Vec4 kp = h.upperJoint - h.lowerJoint;
      kp.normalize();
      axleOut = rotateAbout(axleOut, kp, cs, ss);
      wheelOff = rotateAbout(wheelOff, kp, cs, ss);
      hubF = rotateAbout(hubF, kp, cs, ss);
    }
    axleOut.normalize();
    hubF.normalize();
    h.hubFwd = hubF;
    h.wheel = asPoint(h.lowerJoint + wheelOff);
    h.spindleRoot = asPoint(h.wheel - axleOut * L.spindleLen);
    h.axle = axleOut * sx;
    // Coilover lower mount: a bracket at the middle of the lower arm. It is
    // solved with the arm, so it exists (and follows travel) whether or not a
    // lower arm part is fitted, and steering never moves it.
    {
      float ds = p.lower.s - kPivotLower.s;
      float dv = p.lower.v - kPivotLower.v;
      float len = sqrtf(ds * ds + dv * dv);
      Vec4 nrm = out * (-dv / len) + up * (ds / len);  // arm's up, in-plane
      h.armNormal = nrm;
      h.shockMount =
          asPoint(h.lowerPivot + (h.lowerJoint - h.lowerPivot) * kShockArmT +
                  fwd * (inboard * kShockFwd));
      h.shockEye = asPoint(h.shockMount + nrm * kShockTab);
    }
  }
}

void RacerGame::drawShock(const Vec4& top, const Vec4& eye, const Vec4& side) {
  Color can(120.0F, 84.0F, 150.0F);
  Color shaft(236.0F, 226.0F, 240.0F);
  Color coil(110.0F, 210.0F, 200.0F);
  Vec4 axis = eye - top;
  float len = axis.length();
  if (len < 0.05F) return;
  axis = axis / len;
  Vec4 a = side.cross(axis);
  a.normalize();
  Vec4 b = axis.cross(a);
  b.normalize();
  float bodyLen = kShockBody < len - 0.04F ? kShockBody : len - 0.04F;
  Vec4 bodyEnd = asPoint(top + axis * bodyLen);
  const float r = 0.022F;
  line(asPoint(top + a * r), asPoint(bodyEnd + a * r), can);
  line(asPoint(top - a * r), asPoint(bodyEnd - a * r), can);
  line(asPoint(top + b * r), asPoint(bodyEnd + b * r), can);
  line(asPoint(top - b * r), asPoint(bodyEnd - b * r), can);
  line(asPoint(bodyEnd - a * r), asPoint(bodyEnd + a * r), can);
  line(top, asPoint(bodyEnd), shaft);
  line(asPoint(bodyEnd), eye, shaft);
  // Spring between the upper seat and the eye; it squeezes with travel.
  Vec4 s0 = asPoint(top + axis * 0.05F);
  Vec4 s1 = asPoint(eye - axis * 0.05F);
  const int turns = 6;
  const int steps = turns * 4;
  const float cr = 0.026F;
  Vec4 prev = asPoint(s0 + a * cr);
  for (int i = 1; i <= steps; i++) {
    float t = static_cast<float>(i) / static_cast<float>(steps);
    float ang = t * static_cast<float>(turns) * Math::PI * 2.0F;
    Vec4 c = s0 + (s1 - s0) * t;
    Vec4 p = asPoint(c + a * (Math::cos(ang) * cr) + b * (Math::sin(ang) * cr));
    line(prev, p, coil);
    prev = p;
  }
  // Eyes.
  line(asPoint(top - side * 0.03F), asPoint(top + side * 0.03F), shaft);
  line(asPoint(eye - side * 0.03F), asPoint(eye + side * 0.03F), shaft);
}

void RacerGame::drawCorner(int i, const Vec4& origin, const Vec4& right,
                           const Vec4& up, const Vec4& fwd) {
  const float* wx = kWheelX;
  const float* wz = kWheelZ;
  Color frame(78.0F, 48.0F, 104.0F);
  Color upright(255.0F, 228.0F, 196.0F);
  Color joint(255.0F, 255.0F, 255.0F);
  Color rubber(48.0F, 32.0F, 64.0F);
  const HubPose& h = hubs[i];
  float sx = wx[i] > 0.0F ? 1.0F : -1.0F;
  Vec4 out = right * sx;
  Vec4 station = origin + fwd * wz[i];
  auto at = [&](float s, float v, float f) {
    return asPoint(station + out * s + up * v + fwd * f);
  };

  // Subframe, this side: the lower pivot rail, the two upper bushing stubs
  // (the coilover goes up between them) and the plate edges joining them.
  // The +x side also draws the cross-ties. Underneath, the tie at the end
  // the axle motor and its hoses pass (front subframe: back end; rear
  // subframe: front end) dips into a U under them. Across the top only the front subframe is
  // tied; the rear one has the engine's crankcase between its stubs and is
  // tied by the engine mounts instead (drawDrivetrain).
  bool front = wz[i] > 0.0F;
  for (int e = -1; e <= 1; e += 2) {
    float fe = static_cast<float>(e);
    float fu = kUpperRailHalf * fe;
    float fl = kRailHalf * fe;
    Vec4 upperEnd = at(kPivotUpper.s, kPivotUpper.v, fu);
    line(at(kPivotUpper.s, kPivotUpper.v, kUpperGap * fe), upperEnd, frame);
    line(upperEnd, at(kPivotLower.s, kPivotLower.v, fl), frame);
    if (sx > 0.0F) {
      bool shaftEnd = front ? e < 0 : e > 0;
      if (shaftEnd) {
        const float us = 0.30F;
        const float uv = -0.08F;
        line(at(kPivotLower.s, kPivotLower.v, fl), at(us, uv, fl), frame);
        line(at(us, uv, fl), at(-us, uv, fl), frame);
        line(at(-us, uv, fl), at(-kPivotLower.s, kPivotLower.v, fl), frame);
      } else {
        line(at(kPivotLower.s, kPivotLower.v, fl),
             at(-kPivotLower.s, kPivotLower.v, fl), frame);
      }
      if (front) line(upperEnd, at(-kPivotUpper.s, kPivotUpper.v, fu), frame);
    }
  }
  line(at(kPivotLower.s, kPivotLower.v, -kRailHalf),
       at(kPivotLower.s, kPivotLower.v, kRailHalf), frame);
  // Shock hoop: a small cap over the coilover top on four legs down to the
  // outer ends of the upper bushing stubs.
  {
    float towerF = (front ? -1.0F : 1.0F) * kShockFwd;
    const float cap = 0.04F;
    Vec4 c[4];
    for (int k = 0; k < 4; k++) {
      float ds = (k == 0 || k == 3) ? -1.0F : 1.0F;
      float df = (k < 2) ? -1.0F : 1.0F;
      c[k] = at(kShockTopS + ds * cap, kShockTopV, towerF + df * cap);
    }
    for (int k = 0; k < 4; k++) {
      float df = (k < 2) ? -1.0F : 1.0F;
      line(c[k], c[(k + 1) & 3], frame);
      line(c[k], at(kPivotUpper.s, kPivotUpper.v, df * kUpperRailHalf), frame);
    }
  }

  // Upright: a narrow plate between the ball joints, turned with steering.
  Vec4 hf = h.hubFwd * 0.035F;
  line(asPoint(h.lowerJoint + hf), asPoint(h.upperJoint + hf), upright);
  line(asPoint(h.lowerJoint - hf), asPoint(h.upperJoint - hf), upright);
  line(asPoint(h.lowerJoint - hf), asPoint(h.lowerJoint + hf), upright);
  line(asPoint(h.upperJoint - hf), asPoint(h.upperJoint + hf), upright);
  line(h.lowerJoint, h.upperJoint, upright);
  // Ball joints: small stars that the arms end on.
  const float j = 0.045F;
  const Vec4* joints[2] = {&h.lowerJoint, &h.upperJoint};
  for (int b = 0; b < 2; b++) {
    const Vec4& p = *joints[b];
    line(asPoint(p - up * j), asPoint(p + up * j), joint);
    line(asPoint(p - out * j), asPoint(p + out * j), joint);
    line(asPoint(p - fwd * j), asPoint(p + fwd * j), joint);
  }
  // Spindle from the upright out to the wheel center, with a hub flange.
  Vec4 ax = h.axle * sx;  // outward
  line(h.spindleRoot, h.wheel, upright);
  {
    Vec4 u = h.hubFwd;
    Vec4 w = ax.cross(u);
    w.normalize();
    Vec4 fc = h.spindleRoot + ax * 0.03F;
    Vec4 prev;
    for (int s = 0; s <= 6; s++) {
      float a = static_cast<float>(s % 6) * (Math::PI / 3.0F);
      Vec4 p = asPoint(fc + u * (Math::cos(a) * 0.08F) + w * (Math::sin(a) * 0.08F));
      if (s > 0) line(prev, p, upright);
      prev = p;
    }
  }
  // Coilover bracket on the middle of the lower arm: a cross-tube between the
  // A-arm legs with two ears up to the shock eye. Without a fitted lower arm
  // the shock still hangs on the bracket, and a dashed guide shows where the
  // arm goes, so the bare chassis reads as "arm missing" rather than broken.
  {
    Color tab(255.0F, 236.0F, 214.0F);
    int fitted = -1;
    for (int m = 0; m < mountCount; m++) {
      if (mounts[m].socket == i) fitted = m;
    }
    float tweak = fitted >= 0 ? mounts[fitted].part.tweak : 1.0F;
    if (tweak < 0.5F) tweak = 1.0F;
    // Half-way along, the legs are half as far apart as at the pivots.
    float legHalf = 0.17F * tweak * (1.0F - kShockArmT);
    const float ear = 0.03F;
    // The cross-tube spans the legs at the arm's middle; the shock eye sits
    // on it, a little inboard of the axle line.
    Vec4 armMid = h.shockMount - fwd * ((wz[i] > 0.0F ? -1.0F : 1.0F) * kShockFwd);
    line(asPoint(armMid - fwd * legHalf), asPoint(armMid + fwd * legHalf), tab);
    line(asPoint(h.shockMount - fwd * ear), asPoint(h.shockEye - fwd * ear), tab);
    line(asPoint(h.shockMount + fwd * ear), asPoint(h.shockEye + fwd * ear), tab);
    line(asPoint(h.shockEye - fwd * ear), asPoint(h.shockEye + fwd * ear), tab);
    if (fitted < 0) {
      for (int d = 0; d < 8; d += 2) {
        Vec4 a = h.lowerPivot + (h.lowerJoint - h.lowerPivot) * (d / 8.0F);
        Vec4 b = h.lowerPivot + (h.lowerJoint - h.lowerPivot) * ((d + 1) / 8.0F);
        line(asPoint(a), asPoint(b), frame);
      }
    }
  }
  // Steering arm on the front uprights.
  Vec4 kp = h.upperJoint - h.lowerJoint;
  if (wz[i] > 0.0F) {
    Vec4 armRoot = asPoint(h.lowerJoint + kp * 0.4F);
    line(armRoot, asPoint(armRoot + h.hubFwd * 0.15F - ax * 0.05F), upright);
  }
  drawShock(h.shockTop, h.shockEye, fwd);

  drawWheel(h.wheel, h.axle, buggy.wheels[i].spin, corners[i].tire.radius, rubber,
            upright, buggy.wheels[i].omega);
}

// Far LOD: just the tire and hub on the solved corner pose.
void RacerGame::drawCornerWheelOnly(int i, const Vec4& right) {
  (void)right;
  Color upright(255.0F, 228.0F, 196.0F);
  Color rubber(48.0F, 32.0F, 64.0F);
  const HubPose& h = hubs[i];
  drawWheel(h.wheel, h.axle, buggy.wheels[i].spin, corners[i].tire.radius, rubber, upright,
            buggy.wheels[i].omega);
}

// ---------------------------------------------------------------------------
// Drivetrain mock-up, all fixed to the chassis. Car-local coordinates:
// x = right, y = up from carPos (the design wheel-centre height), z = forward
// (front axle at kAxleFrontZ = +1.47, rear axle at kAxleRearZ = -1.824).
//
// Reverse-mounted V8 in the bed: the engine is turned 180 deg, so its pulley
// end faces the tailgate and its flywheel end faces forward, with a firewall
// gap behind the cab's back wall. Most of the block sits ahead of the rear
// axle, its rear quarter over it (mid / rear layout, like a reversed
// Countach-style installation). It is dry-sumped: a shallow pan lets the
// crank sit 0.08 lower than the old wet-sump installation while still
// clearing the rear diff, a belt-driven multi-stage pump hangs on the right
// side of the block and a tall remote oil tank stands behind the cab wall.
// The radiator, engine oil cooler and hydraulic loop cooler sit in a
// laid-back stack under the hood; the hydraulic case drain coolers in side
// pods ahead of the rear wheels (racer_cooling.hpp).
//
// Hydrostatic drive (racer_systems.hpp): no clutch, gearbox, transfer case
// or driveshafts. An SAE adapter on the block face carries a variable-
// displacement axial-piston pump on the crank axis; its A/B ports feed both
// axle motors in parallel through high-pressure hoses run down the old
// driveshaft tunnel. Each axle motor is bolted to the pinion of a compact
// open diff in the old diff housing (the front one on the front subframe,
// the rear one on the rear subframe), whose outputs drive the CV half-shafts
// to each hub's axle stub, which sits on the kingpin axis, so they follow
// travel and steering without stretching more than a plunging CV would. A
// reservoir sits above the pump behind the cab wall, the electric charge
// pump and filter under it. The pulley end carries a serpentine belt to the
// generator and the dry-sump pump; the coolant pump is electric. The battery
// and distribution box live under the rear of the bench seat.
// ---------------------------------------------------------------------------
namespace {
// Engine placement. The V8 is drawn in its own frame (the old front-engine
// drawing's coordinates: crank at y -0.45, block face at z 0.50, pulleys at
// z ~1.38) and mapped into the car turned 180 deg about the vertical.
constexpr float kEngOldCrankY = -0.45F;
// Dry sump: the shallow pan (0.06 deep instead of the 0.18 wet sump) lets
// the crank drop from 0.60 to 0.52 (6.6 cm lower CG for the engine) with the
// pan still 0.10 above the rear diff (the wet sump cleared it by 0.06).
constexpr float kCrankY = 0.52F;       // crank centreline height
// The cab sits 0.35 further forward than the El Camino layout and the
// powertrain 0.29, leaving room between the cab back wall and the block face
// for the pump adapter, the hydraulic pump and its reservoir, and putting
// most of the block ahead of the rear axle.
constexpr float kEngFace = -1.19F;     // block / adapter face (car z)
constexpr float kFrontAxleZ = kAxleFrontZ;
constexpr float kRearAxleZ = kAxleRearZ;
constexpr float kFrontMountZ = -1.27F;  // front engine mounts (frame rail)

// Remote oil tank: a tall cylinder behind the cab's back wall, right of the
// hydraulic pump and ahead of the right cylinder head, cradled on the frame
// rail.
constexpr float kOilTankX = 0.40F;
constexpr float kOilTankZ = -0.95F;
constexpr float kOilTankR = 0.10F;
constexpr float kOilTankY0 = 0.30F;
constexpr float kOilTankY1 = 0.92F;

// Every fluid circuit (engine oil, coolant, hydraulic loop, charge, case
// drains), its cooler and its pipes live in racer_cooling.hpp, the pumps,
// motors, belt, battery and wiring in racer_systems.hpp; the engine-side
// ends there assume this crank height.
static_assert(kCrankY == Cooling::kLayoutCrankY,
              "re-route the racer_cooling.hpp engine pipe ends");
}  // namespace

void RacerGame::drawDrivetrain(const Vec4& originIn, const Vec4& rightIn,
                               const Vec4& upIn, const Vec4& fwdIn) {
#ifndef RACER_EE_LINES
  if (!gDrvtCacheReady && !gDrvtRecording) {
    gDrvtCacheN = 0;
    gDrvtRecording = true;
    Vec4 o0(0.0F, 0.0F, 0.0F), r0(1.0F, 0.0F, 0.0F), u0(0.0F, 1.0F, 0.0F), f0(0.0F, 0.0F, 1.0F);
    drawDrivetrain(o0, r0, u0, f0);
    gDrvtRecording = false;
    gDrvtCacheReady = true;
  }
#endif
  const Vec4& origin = originIn;
  const Vec4& right = rightIn;
  const Vec4& up = upIn;
  const Vec4& fwd = fwdIn;
  Color iron(150.0F, 120.0F, 190.0F);
  Color alloy(236.0F, 214.0F, 236.0F);
  Color cover(255.0F, 120.0F, 150.0F);
  Color pipe(214.0F, 150.0F, 120.0F);
  Color drive(120.0F, 96.0F, 160.0F);
  Color joint(255.0F, 255.0F, 255.0F);
  Color frame(78.0F, 48.0F, 104.0F);
  Color water(130.0F, 200.0F, 230.0F);
  auto P = [&](float x, float y, float z) {
    return asPoint(origin + right * x + up * y + fwd * z);
  };
  // Engine frame -> car: turned 180 deg (x and z flip), lifted to kCrankY,
  // block face moved to kEngFace.
  auto E = [&](float x, float y, float z) {
    return P(-x, y - kEngOldCrankY + kCrankY, kEngFace - (z - 0.50F));
  };
  Vec4 eR = right * -1.0F;  // engine-frame right / forward in car space
  Vec4 eF = fwd * -1.0F;
  // Box spanned by a center and three local half-axes, in car or engine
  // coordinates.
  auto obox = [&](bool eng, float cx, float cy, float cz, float ax, float ay,
                  float bx, float by, float hz, const Color& c) {
    Vec4 q[8];
    int n = 0;
    for (int zz = -1; zz <= 1; zz += 2) {
      for (int bb = -1; bb <= 1; bb += 2) {
        for (int aa = -1; aa <= 1; aa += 2) {
          float x = cx + ax * aa + bx * bb;
          float y = cy + ay * aa + by * bb;
          float z = cz + hz * zz;
          q[n++] = eng ? E(x, y, z) : P(x, y, z);
        }
      }
    }
    const int e[12][2] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}, {4, 5}, {5, 7},
                          {7, 6}, {6, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(q[e[k][0]], q[e[k][1]], c);
  };
  auto boxAny = [&](bool eng, float x0, float x1, float y0, float y1,
                    float z0, float z1, const Color& c) {
    obox(eng, 0.5F * (x0 + x1), 0.5F * (y0 + y1), 0.5F * (z0 + z1),
         0.5F * (x1 - x0), 0.0F, 0.0F, 0.5F * (y1 - y0), 0.5F * (z1 - z0), c);
  };
  auto box = [&](float x0, float x1, float y0, float y1, float z0, float z1,
                 const Color& c) { boxAny(false, x0, x1, y0, y1, z0, z1, c); };
  // Box from a centre and three half-axis vectors (any orientation).
  auto gbox = [&](const Vec4& c, const Vec4& a, const Vec4& b, const Vec4& d,
                  const Color& col) {
    Vec4 q[8];
    for (int k = 0; k < 8; k++) {
      q[k] = asPoint(c + a * ((k & 1) ? 1.0F : -1.0F) +
                     b * ((k & 2) ? 1.0F : -1.0F) +
                     d * ((k & 4) ? 1.0F : -1.0F));
    }
    const int e[12][2] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}, {4, 5}, {5, 7},
                          {7, 6}, {6, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(q[e[k][0]], q[e[k][1]], col);
  };
  // Ring around a center in the plane of two car-local unit directions.
  auto ring = [&](const Vec4& c, const Vec4& u, const Vec4& v, float r, int n,
                  const Color& col) {
    Vec4 prev;
    for (int k = 0; k <= n; k++) {
      float a = static_cast<float>(k % n) * (Math::PI * 2.0F / n);
      Vec4 p = asPoint(c + u * (Math::cos(a) * r) + v * (Math::sin(a) * r));
      if (k > 0) line(prev, p, col);
      prev = p;
    }
  };
  // Shaft with a joint cross at each end (drawn across the shaft) and a tick
  // that turns with the shaft.
  auto shaft = [&](const Vec4& a, const Vec4& b, float spin, float jr) {
    line(a, b, drive);
    Vec4 d = b - a;
    d.normalize();
    Vec4 t = d.cross(fwd);
    if (t.length() < 0.2F) t = d.cross(up);
    t.normalize();
    Vec4 w = d.cross(t);
    w.normalize();
    for (int e = 0; e < 2; e++) {
      const Vec4& p = e == 0 ? a : b;
      line(asPoint(p - t * jr), asPoint(p + t * jr), joint);
      line(asPoint(p - w * jr), asPoint(p + w * jr), joint);
    }
    Vec4 m = a + (b - a) * 0.5F;
    Vec4 tick = t * (Math::cos(spin) * 0.07F) + w * (Math::sin(spin) * 0.07F);
    line(asPoint(m - tick), asPoint(m + tick), alloy);
  };
  // Cylinder between two car-local table points: rings along it and four
  // lines down its length.
  auto cyl = [&](const float* a, const float* b, float r, int n, int rings,
                 const Color& col) {
    Vec4 ax = right * (b[0] - a[0]) + up * (b[1] - a[1]) + fwd * (b[2] - a[2]);
    Vec4 d = ax;
    d.normalize();
    Vec4 u = d.cross(up);
    if (u.length() < 0.2F) u = d.cross(right);
    u.normalize();
    Vec4 v = d.cross(u);
    v.normalize();
    Vec4 c0 = P(a[0], a[1], a[2]);
    for (int k = 0; k < rings; k++) {
      float t = static_cast<float>(k) / static_cast<float>(rings - 1);
      ring(asPoint(c0 + ax * t), u, v, r, n, col);
    }
    for (int k = 0; k < 4; k++) {
      float ang = static_cast<float>(k) * (Math::PI * 0.5F) + 0.39F;
      Vec4 o = u * (Math::cos(ang) * r) + v * (Math::sin(ang) * r);
      line(asPoint(c0 + o), asPoint(c0 + ax + o), col);
    }
  };
  // Box from table lo / hi corners.
  auto boxT = [&](const float* lo, const float* hi, const Color& c) {
    box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], c);
  };
  // Systems colours: hydraulic pump / motor cases, electrics.
  Color hydCase(190.0F, 160.0F, 255.0F);
  Color elec(120.0F, 255.0F, 170.0F);
  Color ground(170.0F, 170.0F, 170.0F);
  Color battC(240.0F, 240.0F, 130.0F);

#ifndef RACER_EE_LINES
  if (!gDrvtRecording) {
    const float rx = right.x, ry = right.y, rz = right.z;
    const float ux = up.x,    uy = up.y,    uz = up.z;
    const float fx = fwd.x,   fy = fwd.y,   fz = fwd.z;
    const float ox = origin.x, oy = origin.y, oz = origin.z;
    for (int i = 0; i < gDrvtCacheN; i++) {
      const Vec4& a = gDrvtCache[i].a;
      const Vec4& b = gDrvtCache[i].b;
      Vec4 wa(ox + rx * a.x + ux * a.y + fx * a.z,
              oy + ry * a.x + uy * a.y + fy * a.z,
              oz + rz * a.x + uz * a.y + fz * a.z);
      Vec4 wb(ox + rx * b.x + ux * b.y + fx * b.z,
              oy + ry * b.x + uy * b.y + fy * b.z,
              oz + rz * b.x + uz * b.y + fz * b.z);
      Lines::push(wa, wb, gDrvtCache[i].c);
    }
  } else
#endif
  {
  // --- V8 engine (engine frame): block z 0.50..1.32, crank on its
  // centreline. In the car: block z -1.19..-2.01, crank at y 0.52.
  boxAny(true, -0.24F, 0.24F, -0.62F, -0.30F, 0.50F, 1.32F, iron);  // crankcase
  // Shallow dry-sump pan (0.06 deep, three scavenge pickups on its right).
  boxAny(true, -0.20F, 0.20F, -0.68F, -0.62F, 0.60F, 1.25F, iron);
  const float c45 = 0.7071F;
  for (int side = -1; side <= 1; side += 2) {
    float sx = static_cast<float>(side);
    float dx = sx * c45, dy = c45;        // bank axis (up and out at 45 deg)
    float ex = c45, ey = -sx * c45;       // across the bank
    if (side < 0) {
      ex = c45;
      ey = c45;
    }
    float rx = sx * 0.08F, ry = -0.30F;   // bank root on the block deck
    // Cylinder bank + head: 0.32 along the bank axis, 0.20 across.
    obox(true, rx + dx * 0.16F, ry + dy * 0.16F, 0.91F, dx * 0.16F,
         dy * 0.16F, ex * 0.10F, ey * 0.10F, 0.39F, iron);
    // Valve cover on top of the head.
    obox(true, rx + dx * 0.35F, ry + dy * 0.35F, 0.91F, dx * 0.03F,
         dy * 0.03F, ex * 0.085F, ey * 0.085F, 0.36F, cover);
    // Four bores per bank (one bank staggered like a real V8), with a plug
    // lead out of the head's outer face.
    float stagger = side > 0 ? 0.05F : 0.0F;
    Vec4 axisU = eR * ex + up * ey;
    float ox = side > 0 ? ex : -ex;       // outward-across direction
    float oy = side > 0 ? ey : -ey;
    // Collector just behind the pulley (rear) end of each bank, low and
    // inboard of the rear subframe's bushing stubs and coilover hoop.
    Vec4 coll = P(-sx * 0.27F, 0.48F, -2.10F);
    for (int c = 0; c < 4; c++) {
      float z = 0.60F + stagger + 0.18F * static_cast<float>(c);
      ring(E(rx + dx * 0.16F, ry + dy * 0.16F, z), axisU, eF, 0.07F, 4, alloy);
      Vec4 plug =
          E(rx + dx * 0.28F + ox * 0.10F, ry + dy * 0.28F + oy * 0.10F, z);
      line(plug, asPoint(plug + eR * (sx * 0.06F) + up * 0.02F), cover);
      // Header primary from the exhaust port back to the collector.
      line(E(rx + dx * 0.24F + ox * 0.10F, ry + dy * 0.24F + oy * 0.10F, z),
           coll, pipe);
    }
    // Downpipe behind the rear subframe, then under the bed floor (outboard
    // of the frame rail) to a tailpipe under the rear bumper.
    Vec4 bend = P(-sx * 0.52F, 0.22F, -2.20F);  // over the frame rail
    Vec4 dn = P(-sx * 0.60F, -0.10F, -2.40F);
    line(coll, bend, pipe);
    line(bend, dn, pipe);
    line(dn, P(-sx * 0.60F, -0.10F, -2.92F), pipe);
    // Engine mounts, both well ahead of the coilover: crankcase side out to
    // a post standing on the frame rail, one at the rear subframe's front
    // corner and one near the bellhousing face. Each has a rubber pad.
    for (int m = 0; m < 2; m++) {
      float mz = m == 0 ? kRearAxleZ + kRailHalf : kFrontMountZ;
      Vec4 mBlock = P(sx * 0.24F, kCrankY - 0.10F, mz);
      Vec4 mRail = P(sx * kPivotLower.s, kCrankY - 0.10F, mz);
      line(mBlock, mRail, frame);
      line(mRail, P(sx * kPivotLower.s, kPivotLower.v, mz), frame);  // post
      Vec4 pad = mBlock + (mRail - mBlock) * 0.5F;
      line(asPoint(pad - up * 0.04F), asPoint(pad + up * 0.04F), alloy);
    }
  }
  // Intake manifold in the valley, carb and air cleaner on top (its lid sits
  // just under the cab roof line).
  boxAny(true, -0.11F, 0.11F, -0.22F, 0.02F, 0.56F, 1.26F, alloy);
  ring(E(0.0F, 0.10F, 0.91F), right, fwd, 0.15F, 8, cover);
  line(E(0.0F, 0.02F, 0.91F), E(0.0F, 0.10F, 0.91F), cover);  // stud
  // --- Accessory drive on the pulley end (facing the tailgate), from the
  // Systems tables: one serpentine belt, crank -> tensioner (on the belt's
  // back) -> generator -> idler -> dry-sump pump. The coolant pump is
  // electric, so there is no water pump pulley.
  {
    const float bz = Systems::kBeltPlaneZ;
    const Systems::Pulley* pu = Systems::kPulleys;
    for (int k = 0; k < Systems::kPulleyCount; k++) {
      ring(P(pu[k].x, pu[k].y, bz), right, up, pu[k].radius,
           pu[k].radius > 0.05F ? 8 : 6, alloy);
    }
    Color belt(30.0F, 30.0F, 40.0F);  // black rubber
    Vec4 prev = P(Systems::kBeltPath[0][0], Systems::kBeltPath[0][1], bz);
    for (int k = 1; k < Systems::kBeltPathCount; k++) {
      Vec4 q = P(Systems::kBeltPath[k][0], Systems::kBeltPath[k][1], bz);
      line(prev, q, belt);
      prev = q;
    }
    // Crank snout, tensioner arm and idler bracket back to the block's end
    // face (z -2.01, crankcase bottom y 0.35).
    const Systems::Pulley& cr = pu[Systems::kPulleyCrank];
    line(P(cr.x, cr.y, -2.01F), P(cr.x, cr.y, bz), drive);
    const Systems::Pulley& tn = pu[Systems::kPulleyTensioner];
    line(P(tn.x, tn.y, bz), P(-0.13F, 0.33F, bz), frame);
    line(P(-0.13F, 0.33F, bz), P(-0.13F, 0.36F, -2.01F), frame);
    const Systems::Pulley& id = pu[Systems::kPulleyIdler];
    line(P(id.x, id.y, bz), P(id.x, 0.36F, -2.01F), frame);
    // Generator behind the belt plane, hung off the block's end face.
    const Systems::Generator& g = Systems::kGenerator;
    cyl(g.p0, g.p1, g.radius, 8, 3, alloy);
    line(P(g.p0[0], g.p0[1], g.p0[2]), P(g.p0[0], g.p0[1], bz), drive);
    line(P(g.p0[0], g.p0[1] + g.radius, g.p0[2]), P(-0.20F, 0.36F, -2.01F),
         frame);
    line(P(g.p1[0], g.p1[1] + g.radius, g.p1[2]), P(-0.20F, 0.36F, -2.01F),
         frame);
  }
  // --- Dry sump. Pump body on the right of the block under the crankcase
  // rail: pressure stage at the front, three scavenge stages behind it,
  // driven by the serpentine belt.
  {
    const Systems::Pump& dsp = Systems::kPumps[Systems::kPumpDrySump];
    const float px = dsp.p0[0], py = dsp.p0[1], pr = dsp.radius;
    const float pz0 = dsp.p0[2], pz1 = dsp.p1[2];
    Color stage(255.0F, 200.0F, 80.0F);
    const float zs[5] = {pz0, -1.50F, -1.67F, -1.84F, pz1};
    for (int k = 0; k < 5; k++) {
      ring(P(px, py, zs[k]), right, up, pr, 6, k <= 1 ? stage : alloy);
    }
    for (int k = 0; k < 4; k++) {
      float a = static_cast<float>(k) * (Math::PI * 0.5F) + 0.4F;
      float ox = Math::cos(a) * pr, oy = Math::sin(a) * pr;
      line(P(px + ox, py + oy, pz0), P(px + ox, py + oy, pz1), alloy);
    }
    // Brackets up to the crankcase rail.
    for (int k = 0; k < 2; k++) {
      float z = k == 0 ? -1.45F : -1.90F;
      line(P(0.30F, py + 0.05F, z), P(0.24F, kCrankY - 0.15F, z), frame);
    }
    // Drive shaft back to its pulley on the serpentine belt.
    line(P(px, py, pz1), P(px, py, Systems::kBeltPlaneZ), drive);
  }
  // Fluid colours: return (toward the cooler / tank) darker, supply (back
  // to the component) brighter, vents grey.
  Color oilRet(220.0F, 130.0F, 40.0F);
  Color oilSup(255.0F, 210.0F, 70.0F);
  Color coolRet(240.0F, 150.0F, 150.0F);
  Color hydSup(255.0F, 100.0F, 70.0F);   // HP side / charge feed
  Color hydRet(200.0F, 120.0F, 255.0F);  // LP side / drains / cooler loop
  Color vent(190.0F, 190.0F, 190.0F);

  // --- Remote tanks behind the cab wall, each strapped to it: the engine oil
  // tank (right) and the coolant expansion tank (left, the cooling system's
  // high point). Filler caps on top.
  auto tank = [&](float x, float z, float r, float y0, float y1, int rings,
                  const Color& col) {
    for (int k = 0; k < rings; k++) {
      float y = y0 + (y1 - y0) * static_cast<float>(k) /
                         static_cast<float>(rings - 1);
      ring(P(x, y, z), right, fwd, r, 8, col);
    }
    for (int k = 0; k < 4; k++) {
      float a = static_cast<float>(k) * (Math::PI * 0.5F) + 0.39F;
      float ox = Math::cos(a) * r, oz = Math::sin(a) * r;
      line(P(x + ox, y0, z + oz), P(x + ox, y1, z + oz), col);
    }
    ring(P(x, y1 + 0.03F, z), right, fwd, 0.035F, 4, cover);
    // Straps forward to the cab back wall (z -0.75).
    float face = z + sqrtf(r * r - 0.05F * 0.05F);
    for (int k = 0; k < 2; k++) {
      float y = k == 0 ? 0.50F : 0.72F;
      line(P(x - 0.05F, y, face), P(x - 0.05F, y, -0.75F), frame);
      line(P(x + 0.05F, y, face), P(x + 0.05F, y, -0.75F), frame);
    }
  };
  tank(kOilTankX, kOilTankZ, kOilTankR, kOilTankY0, kOilTankY1, 3, alloy);
  tank(Cooling::kExpTankX, Cooling::kExpTankZ, Cooling::kExpTankR,
       Cooling::kExpTankY0, Cooling::kExpTankY1, 2, water);

  // --- Front cooling stack under the hood, laid back to follow it: the
  // radiator (with end tanks), the engine oil cooler and hydraulic cooler
  // on its upstream face, two puller fans in a shroud underneath. The grille
  // is ducted to the stack and sealed to the hood behind it, so air goes down
  // through the cores and out under them to the hood extractor vent.
  {
    using Cooling::kStackDirY;
    using Cooling::kStackDirZ;
    using Cooling::kStackNrmY;
    using Cooling::kStackNrmZ;
    using Cooling::kStackLen;
    Vec4 sDir = up * kStackDirY + fwd * kStackDirZ;
    Vec4 sNrm = up * kStackNrmY + fwd * kStackNrmZ;
    auto S = [&](float x, float s, float n) {
      return P(x, Cooling::kStackY0 + kStackDirY * s + kStackNrmY * n,
               Cooling::kStackZ0 + kStackDirZ * s + kStackNrmZ * n);
    };
    const float hl = kStackLen * 0.5F;
    const float rw = Cooling::kRadHalfW;
    const float tx = Cooling::kRadTankX;
    gbox(S(0.0F, hl, 0.0F), right * rw, sDir * hl,
         sNrm * (Cooling::kRadDepth * 0.5F), water);
    for (int side = -1; side <= 1; side += 2) {
      float sx = static_cast<float>(side);
      gbox(S(sx * 0.5F * (rw + tx), hl, 0.0F), right * (0.5F * (tx - rw)),
           sDir * hl, sNrm * (Cooling::kRadDepth * 0.6F), water);
    }
    for (int k = -2; k <= 2; k++) {
      if (k == 0) continue;
      float x = 0.14F * static_cast<float>(k);
      line(S(x, 0.0F, 0.0F), S(x, kStackLen, 0.0F), water);  // fins
    }
    auto core = [&](const float* c, const Color& col) {
      float cx = 0.5F * (c[0] + c[1]);
      gbox(S(cx, 0.5F * (c[2] + c[3]), c[4]), right * (0.5F * (c[1] - c[0])),
           sDir * (0.5F * (c[3] - c[2])), sNrm * (0.5F * c[5]), col);
      line(S(cx, c[2], c[4]), S(cx, c[3], c[4]), col);
    };
    core(Cooling::kOilCoolerCore, oilSup);
    core(Cooling::kHydCoolerCore, hydRet);
    // Puller fans and their shroud under the radiator.
    const float fr = Cooling::kStackFanR;
    for (int side = -1; side <= 1; side += 2) {
      float sx = static_cast<float>(side);
      Vec4 fc = S(sx * Cooling::kStackFanX, Cooling::kStackFanS,
                  Cooling::kStackFanN);
      ring(fc, right, sDir, fr, 8, alloy);
      float a = wheelSpin * 1.7F;
      Vec4 b0 = right * (Math::cos(a) * fr) + sDir * (Math::sin(a) * fr);
      Vec4 b1 = right * (-Math::sin(a) * fr) + sDir * (Math::cos(a) * fr);
      line(asPoint(fc - b0), asPoint(fc + b0), alloy);
      line(asPoint(fc - b1), asPoint(fc + b1), alloy);
    }
    {
      const float sn = -0.05F;
      Vec4 c0 = S(-rw, 0.02F, sn), c1 = S(rw, 0.02F, sn);
      Vec4 c2 = S(rw, kStackLen - 0.02F, sn);
      Vec4 c3 = S(-rw, kStackLen - 0.02F, sn);
      line(c0, c1, frame);
      line(c1, c2, frame);
      line(c2, c3, frame);
      line(c3, c0, frame);
    }
    // Grille duct: floor to the stack's front edge, side walls up to the
    // seal between the stack's rear edge and the hood.
    const float sealY = 0.67F;
    Vec4 seal[2];
    for (int side = -1; side <= 1; side += 2) {
      float sx = static_cast<float>(side);
      Vec4 rear = S(sx * tx, kStackLen, Cooling::kRadDepth * 0.5F);
      Vec4 sealTop = P(sx * tx, sealY,
                       Cooling::kStackZ0 + kStackDirZ * kStackLen +
                           kStackNrmZ * Cooling::kRadDepth * 0.5F);
      seal[side > 0 ? 1 : 0] = sealTop;
      line(rear, sealTop, frame);
      line(P(sx * 0.46F, 0.20F, 2.41F),
           S(sx * tx, 0.0F, Cooling::kRadDepth * 0.5F), frame);
      line(P(sx * 0.46F, 0.54F, 2.41F), sealTop, frame);
    }
    line(seal[0], seal[1], frame);
  }

  // --- Side pods ahead of the rear wheels: upright cores angled to face
  // their scoop, each with a fan behind it. Right pod: front motor case
  // drain cooler over the pump case drain cooler; left pod: rear motor case
  // drain cooler.
  for (const Cooling::PodCore& pc : Cooling::kPodCores) {
    float sx = pc.side;
    Vec4 dir = right * (sx * Cooling::kPodDirX) + fwd * Cooling::kPodDirZ;
    Vec4 nrm = right * (sx * Cooling::kPodNrmX) + fwd * Cooling::kPodNrmZ;
    float hl = Cooling::kPodLen * 0.5F;
    float hy = 0.5F * (pc.y1 - pc.y0);
    Vec4 c = P(sx * (Cooling::kPodInX + Cooling::kPodDirX * hl),
               0.5F * (pc.y0 + pc.y1),
               Cooling::kPodInZ + Cooling::kPodDirZ * hl);
    gbox(c, dir * hl, up * hy, nrm * (Cooling::kPodDepth * 0.5F), hydRet);
    line(asPoint(c - dir * (hl * 0.5F) - up * hy),
         asPoint(c - dir * (hl * 0.5F) + up * hy), hydRet);
    line(asPoint(c + dir * (hl * 0.5F) - up * hy),
         asPoint(c + dir * (hl * 0.5F) + up * hy), hydRet);
    if (Cooling::kCoolers[pc.cooler].fans > 0) {
      Vec4 fc = asPoint(c - nrm * Cooling::kPodFanBack);
      ring(fc, dir, up, pc.fanR, 8, alloy);
      float a = wheelSpin * 2.3F;
      Vec4 b0 = dir * (Math::cos(a) * pc.fanR) + up * (Math::sin(a) * pc.fanR);
      line(asPoint(fc - b0), asPoint(fc + b0), alloy);
    }
  }

  // --- Every pipe from the fluid-circuit table, with an arrow on its middle
  // segment showing the flow direction.
  for (int i = 0; i < Cooling::kFluidLineCount; i++) {
    const Cooling::FluidLine& fl = Cooling::kFluidLines[i];
    bool sup = fl.role == Cooling::Role::Supply;
    const Color* c = &vent;
    if (fl.role != Cooling::Role::Vent) {
      switch (Cooling::kCircuits[fl.circuit].fluid) {
        case Cooling::Fluid::EngineOil:
          c = sup ? &oilSup : &oilRet;
          break;
        case Cooling::Fluid::Coolant:
          c = sup ? &water : &coolRet;
          break;
        case Cooling::Fluid::Hydraulic:
          c = sup ? &hydSup : &hydRet;
          break;
      }
    }
    Vec4 prev = P(fl.p[0][0], fl.p[0][1], fl.p[0][2]);
    for (int k = 1; k < fl.n; k++) {
      Vec4 q = P(fl.p[k][0], fl.p[k][1], fl.p[k][2]);
      line(prev, q, *c);
      if (k == (fl.n + 1) / 2 && fl.role != Cooling::Role::Vent) {
        Vec4 dir = q - prev;
        dir.normalize();
        Vec4 sd = dir.cross(up);
        if (sd.length() < 0.2F) sd = dir.cross(right);
        sd.normalize();
        Vec4 m = prev + (q - prev) * 0.5F;
        Vec4 tip = asPoint(m + dir * 0.04F);
        line(tip, asPoint(m - dir * 0.03F + sd * 0.03F), *c);
        line(tip, asPoint(m - dir * 0.03F - sd * 0.03F), *c);
      }
      prev = q;
    }
  }

  // --- Hydrostatic drive, from the Systems tables. SAE adapter cone off
  // the block face (a flexplate coupling inside, no clutch), then the
  // variable-displacement pump on the crank axis with its A/B port manifold
  // underneath and the swashplate servo on its left.
  {
    Vec4 b0 = P(0.0F, kCrankY, Systems::kAdapterZ0);
    Vec4 b1 = P(0.0F, kCrankY, Systems::kAdapterZ1);
    ring(b0, right, up, Systems::kAdapterR0, 6, iron);
    ring(b1, right, up, Systems::kAdapterR1, 6, iron);
    for (int k = 0; k < 6; k += 2) {
      float a = static_cast<float>(k) * (Math::PI * 2.0F / 6.0F);
      Vec4 r = right * Math::cos(a) + up * Math::sin(a);
      line(asPoint(b0 + r * Systems::kAdapterR0),
           asPoint(b1 + r * Systems::kAdapterR1), iron);
    }
    const Systems::Pump* pm = Systems::kPumps;
    const Systems::Pump& hp = pm[Systems::kPumpHydraulicMain];
    cyl(hp.p0, hp.p1, hp.radius, 8, 3, hydCase);
    boxT(Systems::kPumpManifold[0], Systems::kPumpManifold[1], hydCase);
    boxT(Systems::kPumpControl[0], Systems::kPumpControl[1], alloy);
    // Electric pumps: body in the fluid's colour, motor end ring in the
    // electrics colour.
    const Systems::Pump& ecp = pm[Systems::kPumpCoolant];
    cyl(ecp.p0, ecp.p1, ecp.radius, 6, 2, water);
    ring(P(ecp.p1[0], ecp.p1[1], ecp.p1[2]), right, up, ecp.radius * 0.7F, 6,
         elec);
    const Systems::Pump& chg = pm[Systems::kPumpCharge];
    cyl(chg.p0, chg.p1, chg.radius, 6, 2, hydSup);
    ring(P(chg.p1[0], chg.p1[1], chg.p1[2]), right, up, chg.radius * 0.7F, 6,
         elec);
    // Charge filter, and the reservoir above the pump, strapped to the cab
    // back wall, filler cap on top.
    const Systems::Filter& fi = Systems::kChargeFilter;
    cyl(fi.p0, fi.p1, fi.radius, 6, 3, hydSup);
    const Systems::Reservoir& rs = Systems::kReservoir;
    boxT(rs.lo, rs.hi, hydCase);
    ring(P(0.5F * (rs.lo[0] + rs.hi[0]), rs.hi[1] + 0.02F,
           0.5F * (rs.lo[2] + rs.hi[2])),
         right, fwd, 0.035F, 4, cover);
    for (int k = 0; k < 2; k++) {
      float x = k == 0 ? rs.lo[0] + 0.04F : rs.hi[0] - 0.04F;
      line(P(x, rs.hi[1] - 0.04F, rs.hi[2]), P(x, rs.hi[1] - 0.04F, -0.75F),
           frame);
    }
  }
  // --- Axle motors: each bolted to the pinion of a compact open diff in
  // the old diff housing, which is bolted down to its subframe's lower
  // rails. A tick on the end cap turns with the motor.
  for (int m = 0; m < 2; m++) {
    const Systems::HydraulicMotor& mo = Systems::kMotors[m];
    cyl(mo.p0, mo.p1, mo.radius, 8, 3, hydCase);
    boxT(mo.diffLo, mo.diffHi, iron);
    bool front = mo.axle == Systems::Axle::Front;
    float az = front ? kFrontAxleZ : kRearAxleZ;
    float yc = 0.5F * (mo.diffLo[1] + mo.diffHi[1]);
    ring(P(0.0F, yc, front ? mo.diffHi[2] : mo.diffLo[2]), right, up,
         front ? 0.10F : 0.11F, 6, alloy);  // cover
    float a = wheelSpin * mo.diffRatio * (front ? 1.0F : -1.0F);
    Vec4 ec = P(mo.p0[0], mo.p0[1], mo.p0[2]);
    Vec4 tk = right * (Math::cos(a) * mo.radius) +
              up * (Math::sin(a) * mo.radius);
    line(asPoint(ec - tk), asPoint(ec + tk), alloy);
    for (int side = -1; side <= 1; side += 2) {
      float sx = static_cast<float>(side);
      line(P(sx * mo.diffHi[0], mo.diffLo[1], az),
           P(sx * kPivotLower.s, kPivotLower.v, az), frame);
    }
  }
  }
  if (gDrvtRecording) return;
  // --- Anti-roll bars (Systems::kSwayBars): a U-bar on each subframe in
  // two rubber bushings, its arms reaching out to vertical end links that
  // drop to tabs on the lower control arms. The centre section is split by
  // an electric dog-clutch coupler. Each arm angle is solved from its own
  // corner (the link keeps its length). Connected, the centre section twists
  // as one piece from one arm angle to the other (the stripe spirals);
  // disconnected, each half just turns with its own arm (straight stripes)
  // and the coupler's ring turns red. Drawing only: handling ignores it.
  {
    Color barC(20.0F, 70.0F, 255.0F);
    Color couplerC(30.0F, 40.0F, 150.0F);
    Color linkC(60.0F, 60.0F, 70.0F);
    Color lockC(40.0F, 190.0F, 80.0F);
    Color freeC(255.0F, 60.0F, 60.0F);
    for (int k = 0; k < Systems::kSwayBarCount; k++) {
      const Systems::SwayBar& sb = Systems::kSwayBars[k];
      bool front = sb.axle == Systems::Axle::Front;
      bool locked = swayConnected[front ? 0 : 1];
      float ang[2] = {sb.armAngle0, sb.armAngle0};  // right, left
      for (int s = 0; s < 2; s++) {
        float sx = s == 0 ? 1.0F : -1.0F;
        int hi = 0;
        for (int i = 0; i < 4; i++) {
          if ((i >= 2) == front && (kWheelX[i] > 0.0F) == (s == 0)) hi = i;
        }
        const HubPose& h = hubs[hi];
        Vec4 armDir = h.lowerJoint - h.lowerPivot;
        Vec4 A = asPoint(h.lowerPivot + armDir * sb.linkT +
                         h.armNormal * sb.linkTab + fwd * sb.linkFwd);
        Vec4 d = A - origin;
        float ax = d.dot3(right) * sx;  // mirrored to the right side
        float ay = d.dot3(up);
        float az = d.dot3(fwd);
        // Eye on the circle of radius R about the bar axis, a link length
        // from A: the higher of the two solutions.
        float dx = ax - sb.armEndX;
        float dv = ay - sb.axisY;
        float dz = az - sb.axisZ;
        float R = sb.armRadius;
        float rho = sqrtf(dv * dv + dz * dz);
        float alpha = atan2f(dv, dz);
        float q = (dx * dx + dv * dv + dz * dz + R * R -
                   sb.linkLength * sb.linkLength) /
                  (2.0F * R * (rho > 1e-4F ? rho : 1e-4F));
        if (q > 1.0F) q = 1.0F;
        if (q < -1.0F) q = -1.0F;
        float w = acosf(q);
        float p1 = alpha + w, p2 = alpha - w;
        float phi = sinf(p1) > sinf(p2) ? p1 : p2;
        // Keep it next to the design angle (alpha +- w can wrap past pi),
        // so the twist between the two sides never goes the long way round.
        while (phi - sb.armAngle0 > Math::PI) phi -= Math::PI * 2.0F;
        while (phi - sb.armAngle0 < -Math::PI) phi += Math::PI * 2.0F;
        ang[s] = phi;
        Vec4 eye = P(sx * sb.armEndX, sb.axisY + R * sinf(phi),
                     sb.axisZ + R * cosf(phi));
        line(P(sx * sb.bendX, sb.axisY, sb.axisZ), eye, barC);  // arm
        line(eye, A, linkC);                                    // end link
        line(asPoint(eye - right * 0.025F), asPoint(eye + right * 0.025F),
             joint);
        line(asPoint(A - right * 0.025F), asPoint(A + right * 0.025F), joint);
        // Tab: from the lower arm's leg on the bar side out to the link.
        float legF = (sb.linkFwd > 0.0F ? 0.17F : -0.17F) * (1.0F - sb.linkT);
        line(asPoint(h.lowerPivot + armDir * sb.linkT + fwd * legF), A, linkC);
        // Bushing and its bracket up to the subframe cross member.
        Vec4 bc = P(sx * sb.bushingPos[0][0], sb.axisY, sb.axisZ);
        ring(asPoint(bc - right * 0.025F), up, fwd, 0.027F, 6, frame);
        ring(asPoint(bc + right * 0.025F), up, fwd, 0.027F, 6, frame);
        float tieZ = front ? kFrontAxleZ + kRailHalf : kRearAxleZ - kRailHalf;
        line(P(sx * sb.bushingPos[0][0], sb.axisY + 0.027F, sb.axisZ),
             P(sx * sb.bushingPos[0][0], 0.09F, tieZ), frame);
      }
      swayTwist[front ? 0 : 1] = ang[0] - ang[1];
      // Centre section: axis line plus a stripe along the bar's surface that
      // shows the twist (exaggerated radius so it reads on screen).
      const float rv = 0.035F;
      auto stripe = [&](float x, float a) {
        return P(x, sb.axisY + rv * sinf(a), sb.axisZ + rv * cosf(a));
      };
      for (int s = 0; s < 2; s++) {
        float sx = s == 0 ? 1.0F : -1.0F;
        float x0 = sx * sb.couplerHalfX, x1 = sx * sb.bendX;
        line(P(x0, sb.axisY, sb.axisZ), P(x1, sb.axisY, sb.axisZ), barC);
        const int seg = 4;
        Vec4 prev;
        for (int j = 0; j <= seg; j++) {
          float x = x0 + (x1 - x0) * (static_cast<float>(j) / seg);
          float a = ang[s];
          if (locked) {  // linear twist from the left arm to the right arm
            float t = (x + sb.bendX) / (2.0F * sb.bendX);
            a = ang[1] + (ang[0] - ang[1]) * t;
          }
          Vec4 p = stripe(x, a);
          if (j > 0) line(prev, p, barC);
          prev = p;
        }
      }
      // Coupler (iron sleeve), its state ring and the actuator on top.
      float c0[3] = {-sb.couplerHalfX, sb.axisY, sb.axisZ};
      float c1[3] = {sb.couplerHalfX, sb.axisY, sb.axisZ};
      cyl(c0, c1, sb.couplerRadius, 8, 3, couplerC);
      ring(P(0.0F, sb.axisY, sb.axisZ), up, fwd, sb.couplerRadius + 0.01F, 8,
           locked ? lockC : freeC);
      boxT(sb.actuatorLo, sb.actuatorHi, elec);
    }
  }
  // --- 12 V system: battery and distribution box under the rear of the
  // bench seat, and every cable from the wiring table.
  {
    const Systems::Battery& bt = Systems::kBattery;
    boxT(bt.lo, bt.hi, battC);
    Color plus(255.0F, 80.0F, 80.0F);
    line(P(bt.terminalPos[0], bt.hi[1], bt.terminalPos[2]),
         P(bt.terminalPos[0], bt.terminalPos[1] + 0.02F, bt.terminalPos[2]),
         plus);
    line(P(bt.terminalNeg[0], bt.hi[1], bt.terminalNeg[2]),
         P(bt.terminalNeg[0], bt.terminalNeg[1] + 0.02F, bt.terminalNeg[2]),
         ground);
    const Systems::DistributionBox& fb = Systems::kFuseBox;
    boxT(fb.lo, fb.hi, elec);
    for (int i = 0; i < Systems::kWireCount; i++) {
      const Systems::Wire& wi = Systems::kWires[i];
      const Color& c = wi.to == Systems::ElecNode::Chassis ? ground : elec;
      Vec4 prev = P(wi.p[0][0], wi.p[0][1], wi.p[0][2]);
      for (int k = 1; k < wi.n; k++) {
        Vec4 q = P(wi.p[k][0], wi.p[k][1], wi.p[k][2]);
        line(prev, q, c);
        prev = q;
      }
    }
  }

  // --- CV half-shafts: diff output to the hub's axle stub (inner joints
  // unchanged from the old diffs).
  const float* wx = kWheelX;
  for (int i = 0; i < 4; i++) {
    float sx = wx[i] > 0.0F ? 1.0F : -1.0F;
    bool front = i >= 2;
    const Systems::HydraulicMotor& mo = Systems::kMotors[front ? 0 : 1];
    Vec4 inner =
        P(sx * mo.cvInnerX, mo.p0[1], front ? kFrontAxleZ : kRearAxleZ);
    shaft(inner, hubs[i].spindleRoot, buggy.wheels[i].spin * sx, 0.045F);
  }

  // --- Frame rails: tie the two subframes together along the lower pivot
  // line and carry on out to the bumpers. The cab and bed sit on them.
  for (int side = -1; side <= 1; side += 2) {
    float x = static_cast<float>(side) * kPivotLower.s;
    float y = kPivotLower.v;
    line(P(x, y, kFrontAxleZ - kRailHalf), P(x, y, kRearAxleZ + kRailHalf),
         frame);
    line(P(x, y, kFrontAxleZ + kRailHalf), P(x, 0.02F, 2.44F), frame);
    line(P(x, y, kRearAxleZ - kRailHalf), P(x, 0.02F, -2.80F), frame);
  }
  // Fuel tank under the bed floor, behind the rear subframe and the engine,
  // between the tailpipes.
  box(-0.36F, 0.36F, 0.02F, 0.28F, -2.74F, -2.40F, frame);
}

void RacerGame::drawCar() {
  // Parked and off screen: skip its ~2000 lines (about 4 ms of EE when the
  // loader is the one working). Conservative cone test, 50 degree half
  // angle (the view is 60 degrees tall, 4:3) plus the ute's radius.
  if (!inCar) {
    Vec4 f = camLook - camPos;
    float fl = sqrtf(f.x * f.x + f.y * f.y + f.z * f.z);
    if (fl > 1e-4F) {
      f = f * (1.0F / fl);
      Vec4 d = carPos - camPos;
      float depth = d.x * f.x + d.y * f.y + d.z * f.z;
      const float r = 4.5F;
      Vec4 lat = d - f * depth;
      float latD = sqrtf(lat.x * lat.x + lat.y * lat.y + lat.z * lat.z);
      if (depth < -r || latD > depth * 1.19F + r * 1.56F) return;
    }
  }
  Color hint = deny > 0.0F ? Color(255.0F, 120.0F, 168.0F)
                            : Color(255.0F, 210.0F, 140.0F);

  Vec4 fwd, right, up;
  carBasis(&fwd, &right, &up);
  Vec4 origin(carPos.x, carPos.y, carPos.z);

  if (!hideBody) drawUteBody(origin, right, up, fwd);

  // Parked and away from the camera: past kCarMidDist only the body and
  // wheels are drawn; between kCarDetailDist and kCarMidDist the corner
  // suspension stays (it reads at that range) but the drivetrain and the
  // mounted arms under the body are dropped.
  int lod = 0;
  if (!inCar) {
    Vec4 d = carPos - camPos;
    float d2 = d.x * d.x + d.y * d.y + d.z * d.z;
    if (d2 > kCarMidDist * kCarMidDist) lod = 2;
    else if (d2 > kCarDetailDist * kCarDetailDist) lod = 1;
  }
  // Hubs, arms, shocks and wheels all come from one solved pose per corner.
  poseCorners(origin, right, up, fwd);
#ifndef RACER_CAR_WIRE
  solidWheels = true;
  wheelHubRef = origin;
#endif
  if (lod == 2) {
    for (int i = 0; i < 4; i++) drawCornerWheelOnly(i, right);
    PROF_LAP(ProfCar);
  } else if (lod == 1) {
    for (int i = 0; i < 4; i++) drawCorner(i, origin, right, up, fwd);
    PROF_LAP(ProfCar);
  } else {
    for (int i = 0; i < 4; i++) drawCorner(i, origin, right, up, fwd);
    drawMountedArms(fwd);
    PROF_LAP(ProfCar);
    drawDrivetrain(origin, right, up, fwd);
    PROF_LAP(ProfDrive);
  }

  solidWheels = false;
  if (!inCar && nearCarDoor()) {
    // Get-in marker: a ring on the ground at the driver's door.
    Vec4 d = carDoorPoint();
    const float r = 0.9F;
    for (int i = 0; i < 16; i++) {
      float a0 = (static_cast<float>(i) / 16.0F) * Math::PI * 2.0F;
      float a1 = (static_cast<float>(i + 1) / 16.0F) * Math::PI * 2.0F;
      line(Vec4(d.x + Math::cos(a0) * r, d.y + 0.08F, d.z + Math::sin(a0) * r),
           Vec4(d.x + Math::cos(a1) * r, d.y + 0.08F, d.z + Math::sin(a1) * r),
           hint);
    }
  }
}

// ---------------------------------------------------------------------------
// Ute body (El Camino styling on Mazda RX-8 dimensions, ~1.22 units per
// metre). Car-local s = sideways (mirrored for both sides), v = up from carPos
// (wheel-centre height; the ground is 0.40 below), z = forward. Overall 5.404
// long (bumpers z +2.519 .. -2.885 incl.), 2.16 wide, roof at v 1.24 (1.64
// above the ground). Hood to the cowl at z 0.97, two-seat cab to z -0.75 with
// a raked windshield, A/B pillars, a near-vertical rear glass, then an open
// bed to the tailgate at z -2.795. The front of the bed is an open well
// round the engine and the rear coilovers; the rear half has a floor.
// ---------------------------------------------------------------------------

#ifndef RACER_CAR_WIRE
// M17: the ute's body as a rounded solid shell (Solid kit): side skins with
// the wheel arches cut, a rounded shoulder, hood deck, greenhouse with glass,
// bed, tailgate, bumpers and lamps. Same dimensions as the line body.
void RacerGame::drawUteBodySolid(const Vec4& origin, const Vec4& right, const Vec4& up, const Vec4& fwd) {
  using namespace Solid;
  const Color body(232.0F, 108.0F, 142.0F), hoodC(246.0F, 200.0F, 176.0F), glass(120.0F, 132.0F, 200.0F);
  const Color trim(78.0F, 48.0F, 104.0F), chrome(226.0F, 220.0F, 236.0F), lamp(255.0F, 250.0F, 200.0F);
  const Color tail(255.0F, 70.0F, 110.0F);
  Key key;
  key.add(origin); key.add(right); key.add(up); key.add(fwd);
  if (cacheBegin(kCacheCar, key.v, key.n)) return;
  Frame F;
  F.set(origin, fwd, up, right, 1.0F);
  auto B = [&](float s, float v, float z) { return F.p(z, v, s); };
  const float kSide = 1.08F, kWaist = 0.98F, kPod = 1.14F, kSill = -0.14F, kValance = -0.10F, kBelt = 0.76F;
  const float kNoseTop = 0.64F, kNose = 2.429F, kCowl = 0.97F, kRoof = 1.24F, kRoofHalf = 0.75F, kGlassHalf = 0.91F;
  const float kRoofFront = 0.13F, kRoofRear = -0.63F, kCabBack = -0.75F, kDoorRear = -0.45F, kTailgate = -2.795F;
  const float kBedHalf = 0.82F, kBedFloor = 0.39F, kWellRear = -2.16F, kArchR = 0.62F, kArchV = 0.04F;
  const float kWaistFront = 0.55F, kPodFull = -0.72F;
  const float a0 = asinf((kSill - kArchV) / kArchR);
  auto halfW = [&](float z) {
    if (z >= 0.85F) return kSide;
    if (z >= kWaistFront) return kWaist + (kSide - kWaist) * (z - kWaistFront) / (0.85F - kWaistFront);
    if (z >= kDoorRear) return kWaist;
    if (z >= kPodFull) return kWaist + (kPod - kWaist) * (kDoorRear - z) / (kDoorRear - kPodFull);
    return kPod;
  };
  auto top = [&](float z) {
    return z >= kCowl ? kNoseTop + (kBelt - kNoseTop) * (kNose - z) / (kNose - kCowl) : kBelt;
  };
  // Lower edge samples (z, v, half width), nose to tail.
  float sz[32], sv[32], sw[32];
  int n = 0;
  sz[n] = kNose; sv[n] = kValance; sw[n++] = kSide;
  const int na = lowDetail() ? 4 : 6;
  for (int ax = 0; ax < 2; ax++) {
    float az = ax == 0 ? kAxleFrontZ : kAxleRearZ;
    float aw = ax == 0 ? kSide : kPod;
    for (int k = 0; k <= na; k++) {
      float a = a0 + (3.1415927F - 2.0F * a0) * static_cast<float>(k) / static_cast<float>(na);
      sz[n] = az + kArchR * cosf(a);
      sv[n] = kArchV + kArchR * sinf(a);
      sw[n++] = aw;
    }
    if (ax == 0) {
      const float kn[4] = {0.85F, kWaistFront, kDoorRear, kPodFull};
      for (int k = 0; k < 4; k++) {
        if (kn[k] < sz[n - 1] && kn[k] > kAxleRearZ + kArchR) {
          sz[n] = kn[k];
          sv[n] = kSill;
          sw[n++] = halfW(kn[k]);
        }
      }
    }
  }
  sz[n] = kTailgate; sv[n] = kValance; sw[n++] = kPod;
  const float sh = 0.07F;  // shoulder
  for (int side = -1; side <= 1; side += 2) {
    float sx = static_cast<float>(side);
    V3 nS = F.r * sx;
    for (int i = 0; i + 1 < n; i++) {
      int j = i + 1;
      float ti = top(sz[i]), tj = top(sz[j]);
      V3 p[4] = {B(sx * sw[i], sv[i], sz[i]), B(sx * sw[j], sv[j], sz[j]), B(sx * sw[j], tj - sh, sz[j]),
                 B(sx * sw[i], ti - sh, sz[i])};
      V3 nn[4] = {nS, nS, nS, nS};
      quadN(Body, p, nn, body);
      V3 nU = F.u;
      V3 q[4] = {p[3], p[2], B(sx * (sw[j] - sh), tj, sz[j]), B(sx * (sw[i] - sh), ti, sz[i])};
      V3 qn[4] = {nS, nS, nU, nU};
      quadN(Body, q, qn, body);
    }
  }
  // Hood deck (crowned) from the nose to the cowl.
  {
    const float zs[4] = {kNose, 2.0F, 1.5F, kCowl};
    for (int i = 0; i < 3; i++) {
      float za = zs[i], zb = zs[i + 1];
      float wa = halfW(za) - sh, wb = halfW(zb) - sh;
      float ya = top(za), yb = top(zb);
      const float xs[4] = {-1.0F, -0.35F, 0.35F, 1.0F};
      const float cr[4] = {0.0F, 0.03F, 0.03F, 0.0F};
      for (int k = 0; k < 3; k++) {
        quad(Body, B(xs[k] * wa, ya + cr[k], za), B(xs[k + 1] * wa, ya + cr[k + 1], za), B(xs[k + 1] * wb, yb + cr[k + 1], zb),
             B(xs[k] * wb, yb + cr[k], zb), hoodC);
      }
    }
    quad(Body, B(-kSide, kValance, kNose), B(kSide, kValance, kNose), B(kSide - sh, kNoseTop, kNose),
         B(-kSide + sh, kNoseTop, kNose), body);
    quad(Body, B(-0.46F, 0.20F, kNose + 0.01F), B(0.46F, 0.20F, kNose + 0.01F), B(0.46F, 0.54F, kNose + 0.01F),
         B(-0.46F, 0.54F, kNose + 0.01F), trim);
    for (int side = -1; side <= 1; side += 2) {
      for (int k = 0; k < 2; k++) {
        float ls = static_cast<float>(side) * (k == 0 ? 0.60F : 0.84F);
        V3 c = B(ls, 0.36F, kNose + 0.015F);
        for (int q = 0; q < 6; q++) {
          float c0, s0, c1, s1;
          circ(6, q, &c0, &s0);
          circ(6, q + 1, &c1, &s1);
          tri(Body, c, B(ls + 0.085F * c0, 0.36F + 0.085F * s0, kNose + 0.015F),
              B(ls + 0.085F * c1, 0.36F + 0.085F * s1, kNose + 0.015F), lamp);
        }
      }
    }
  }
  // Greenhouse: windshield, side glass, rear glass, roof, pillars.
  {
    V3 bf[2], rf[2], rr[2], br[2];
    for (int s = 0; s < 2; s++) {
      float sx = s ? 1.0F : -1.0F;
      bf[s] = B(sx * kGlassHalf, kBelt, kCowl);
      rf[s] = B(sx * kRoofHalf, kRoof, kRoofFront);
      rr[s] = B(sx * kRoofHalf, kRoof, kRoofRear);
      br[s] = B(sx * kGlassHalf, kBelt, kCabBack);
      quad(Body, bf[s], rf[s], rr[s], br[s], glass);
      beam(bf[s], rf[s], 0.035F, 1.0F, body);
      beam(rr[s], br[s], 0.05F, 1.0F, body);
      beam(B(sx * 0.93F, kBelt, kDoorRear), B(sx * kRoofHalf, kRoof, kDoorRear + 0.06F), 0.03F, 1.0F, body);
    }
    quad(Body, bf[0], bf[1], rf[1], rf[0], glass);
    quad(Body, br[0], br[1], rr[1], rr[0], glass);
    V3 rn = F.u;
    V3 rp[4] = {rf[0] + F.u * 0.02F, rf[1] + F.u * 0.02F, rr[1] + F.u * 0.02F, rr[0] + F.u * 0.02F};
    V3 rnn[4] = {rn, rn, rn, rn};
    quadN(Body, rp, rnn, body);
  }
  // Bed: rails, inner walls, floor, cab back, tailgate; bumpers; tail lamps.
  for (int side = -1; side <= 1; side += 2) {
    float sx = static_cast<float>(side);
    const float zs[3] = {kCabBack, kPodFull - 0.3F, kTailgate};
    for (int i = 0; i < 2; i++) {
      quad(Body, B(sx * (halfW(zs[i]) - sh), kBelt, zs[i]), B(sx * (halfW(zs[i + 1]) - sh), kBelt, zs[i + 1]),
           B(sx * kBedHalf, kBelt, zs[i + 1]), B(sx * kBedHalf, kBelt, zs[i]), body);
    }
    quad(Body, B(sx * kBedHalf, kBelt, kCabBack), B(sx * kBedHalf, kBelt, kTailgate), B(sx * kBedHalf, kBedFloor, kTailgate),
         B(sx * kBedHalf, kBedFloor, kCabBack), body);
    quad(Body, B(sx * 0.80F, 0.36F, kTailgate - 0.01F), B(sx * 1.06F, 0.36F, kTailgate - 0.01F),
         B(sx * 1.06F, 0.56F, kTailgate - 0.01F), B(sx * 0.80F, 0.56F, kTailgate - 0.01F), tail);
  }
  quad(Body, B(-kBedHalf, kBedFloor, kWellRear), B(kBedHalf, kBedFloor, kWellRear), B(kBedHalf, kBedFloor, kTailgate),
       B(-kBedHalf, kBedFloor, kTailgate), trim);
  quad(Body, B(-kBedHalf, kBedFloor, kCabBack), B(kBedHalf, kBedFloor, kCabBack), B(kBedHalf, kBelt, kCabBack),
       B(-kBedHalf, kBelt, kCabBack), body);
  quad(Body, B(-kPod, kValance, kTailgate), B(kPod, kValance, kTailgate), B(kPod - sh, kBelt, kTailgate),
       B(-kPod + sh, kBelt, kTailgate), body);
  quad(Body, B(-kBedHalf, kBelt, kTailgate), B(kBedHalf, kBelt, kTailgate), B(kBedHalf, kBelt, kTailgate + 0.06F),
       B(-kBedHalf, kBelt, kTailgate + 0.06F), body);
  cbox(F, kNose, kNose + 0.09F, -0.04F, 0.16F, -1.10F, 1.10F, 0.03F, chrome);
  cbox(F, kTailgate - 0.09F, kTailgate, -0.06F, 0.12F, -1.16F, 1.16F, 0.03F, chrome);
  shadow(F, 2.6F, 1.15F);  // V4: the ute had no ground shadow
  cacheEnd(kCacheCar);
}
#endif

void RacerGame::drawUteBody(const Vec4& origin, const Vec4& right,
                            const Vec4& up, const Vec4& fwd) {
#ifndef RACER_CAR_WIRE
  if (!(inCar && firstPerson)) {
    drawUteBodySolid(origin, right, up, fwd);
    return;
  }
#endif
  Color body(240.0F, 112.0F, 146.0F);
  Color hood(255.0F, 214.0F, 186.0F);
  Color glass(168.0F, 176.0F, 232.0F);
  Color trim(78.0F, 48.0F, 104.0F);
  Color chrome(236.0F, 226.0F, 240.0F);
  Color lamp(255.0F, 250.0F, 200.0F);
  Color tail(255.0F, 70.0F, 110.0F);
  auto B = [&](float s, float v, float z) {
    return asPoint(origin + right * s + up * v + fwd * z);
  };
  auto ring = [&](const Vec4& c, const Vec4& u, const Vec4& w, float r, int n,
                  const Color& col) {
    Vec4 prev;
    for (int k = 0; k <= n; k++) {
      float a = static_cast<float>(k % n) * (Math::PI * 2.0F / n);
      Vec4 p = asPoint(c + u * (Math::cos(a) * r) + w * (Math::sin(a) * r));
      if (k > 0) line(prev, p, col);
      prev = p;
    }
  };
  auto boxL = [&](float s0, float s1, float v0, float v1, float z0, float z1,
                  const Color& c) {
    Vec4 q[8];
    for (int k = 0; k < 8; k++) {
      q[k] = B((k & 1) ? s1 : s0, (k & 2) ? v1 : v0, (k & 4) ? z1 : z0);
    }
    const int e[12][2] = {{0, 1}, {1, 3}, {3, 2}, {2, 0}, {4, 5}, {5, 7},
                          {7, 6}, {6, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (int k = 0; k < 12; k++) line(q[e[k][0]], q[e[k][1]], c);
  };

  const float kSide = 1.08F;      // front fender half width (2.16 u = 1.77 m)
  const float kWaist = 0.98F;     // door / cab sides (1.96 u = 1.61 m)
  const float kPod = 1.14F;       // side pods + rear fenders (2.28 u = 1.87 m)
  const float kSill = -0.14F;     // rocker bottom (0.26 u above the ground)
  const float kValance = -0.10F;  // front/rear panel bottom
  const float kBelt = 0.76F;      // beltline / bed rail
  const float kNoseTop = 0.64F;   // hood/fender height at the nose (raised
                                  // 0.04 for the cooling stack's duct)
  const float kNose = 2.429F;     // front panel (bumper tip +2.519)
  const float kCowl = 0.97F;      // windshield base
  const float kRoof = 1.24F;      // roof (1.64 u = 1.34 m above the ground)
  const float kRoofHalf = 0.75F;  // roof half width (tumblehome)
  const float kGlassHalf = 0.91F; // greenhouse half width at the beltline
  const float kRoofFront = 0.13F;
  const float kRoofRear = -0.63F;
  const float kCabBack = -0.75F;
  const float kDoorFront = 0.78F;  // door front cut, behind the front arch
  const float kDoorRear = -0.45F;  // door rear cut / B pillar foot
  const float kTailgate = -2.795F;  // tailgate (bumper tip -2.885)
  const float kBedHalf = 0.82F;   // inner bed half width (1.34 m)
  const float kBedFloor = 0.39F;  // load floor (0.79 u = 0.65 m above ground)
  const float kWellRear = -2.16F; // engine well: cab back .. here
  const float kTubIn = 0.70F;     // wheel tub inner face
  const float kArchR = 0.62F;
  const float kArchV = 0.04F;  // (tyre top at full bump + lock stays inside)
  // Arch ends where the arc meets the sill.
  const float a0 = asinf((kSill - kArchV) / kArchR);  // ~ -17 deg
  // Plan-view half width along the body (Coke bottle): front fenders to
  // z 0.85, in to the narrow waist at the doors, then out again from the
  // door's rear cut through the side-pod flare (scoop mouths) to the wider
  // pods and rear fenders.
  const float kWaistFront = 0.55F;
  const float kPodFull = -0.72F;  // flare ends just ahead of the rear arch
  auto halfW = [&](float z) {
    if (z >= 0.85F) return kSide;
    if (z >= kWaistFront) {
      return kWaist + (kSide - kWaist) * (z - kWaistFront) / (0.85F - kWaistFront);
    }
    if (z >= kDoorRear) return kWaist;
    if (z >= kPodFull) {
      return kWaist + (kPod - kWaist) * (kDoorRear - z) / (kDoorRear - kPodFull);
    }
    return kPod;
  };
  // A line along the side at height v from z0 back to z1 (z0 > z1), bent at
  // the width profile's knots.
  const float knots[4] = {0.85F, kWaistFront, kDoorRear, kPodFull};
  auto alongSide = [&](float sx, float v, float z0, float z1, const Color& c,
                       bool inked) {
    float za = z0;
    for (int k = 0; k <= 4; k++) {
      float zb = k < 4 ? knots[k] : z1;
      if (k < 4 && (zb >= za || zb <= z1)) continue;
      Vec4 pa = B(sx * halfW(za), v, za);
      Vec4 pb = B(sx * halfW(zb), v, zb);
      if (inked) {
        ink(pa, pb, c);
      } else {
        line(pa, pb, c);
      }
      za = zb;
    }
  };
  auto hoodY = [&](float z) {
    return kNoseTop + (kBelt - kNoseTop) * (kNose - z) / (kNose - kCowl);
  };

  for (int side = -1; side <= 1; side += 2) {
    float sx = static_cast<float>(side);
    float s = sx * kSide;
    float sp = sx * kPod;
    // Lower edge: front valance, front arch, rocker (following the waist and
    // the pod flare), rear arch, rear valance.
    for (int axle = 0; axle < 2; axle++) {
      float az = axle == 0 ? kAxleFrontZ : kAxleRearZ;
      float ax = axle == 0 ? s : sp;
      Vec4 prev = axle == 0 ? B(s, kValance, kNose) : Vec4();
      const int n = 8;
      for (int k = 0; k <= n; k++) {
        float a = a0 + (Math::PI - 2.0F * a0) * (static_cast<float>(k) / n);
        Vec4 p = B(ax, kArchV + kArchR * Math::sin(a), az + kArchR * Math::cos(a));
        if (axle == 0 || k > 0) line(prev, p, body);
        prev = p;
      }
      if (axle == 1) line(prev, B(sp, kValance, kTailgate), body);
    }
    const float archEnd = kArchR * Math::cos(a0);
    alongSide(sx, kSill, kAxleFrontZ - archEnd, kAxleRearZ + archEnd, body,
              false);
    // Beltline: fender top rising from the nose to the cowl, then level along
    // the door, the pod and the bed rail. Inked for the glitch shimmer.
    ink(B(s, kNoseTop, kNose), B(s, kBelt, kCowl), body);
    alongSide(sx, kBelt, kCowl, kTailgate, body, true);
    // Body corners and the door shut lines.
    line(B(s, kValance, kNose), B(s, kNoseTop, kNose), body);
    line(B(sp, kValance, kTailgate), B(sp, kBelt, kTailgate), body);
    line(B(sx * halfW(kDoorFront), kSill, kDoorFront),
         B(sx * halfW(kDoorFront), kBelt, kDoorFront), body);
    line(B(sx * kWaist, kSill, kDoorRear), B(sx * kWaist, kBelt, kDoorRear),
         body);
    // Side crease along the body, broken by the scoop mouth.
    alongSide(sx, 0.38F, kNose, kDoorRear, trim, false);
    alongSide(sx, 0.38F, kPodFull, kTailgate, trim, false);
    // Side intake scoop: its mouth fills the pod flare's forward-facing face;
    // the duct runs back beside the cab, then turns in under the bed floor
    // behind the cab wall to the pod coolers (drawDrivetrain).
    {
      const float m0 = kDoorRear - 0.02F;
      const float m1 = kPodFull + 0.01F;
      const float y0 = 0.02F;
      const float y1 = 0.58F;
      float x0 = sx * (halfW(m0) - 0.005F);
      float x1 = sx * (halfW(m1) - 0.005F);
      line(B(x0, y0, m0), B(x1, y0, m1), chrome);
      line(B(x0, y1, m0), B(x1, y1, m1), chrome);
      line(B(x0, y0, m0), B(x0, y1, m0), chrome);
      line(B(x1, y0, m1), B(x1, y1, m1), chrome);
      float di = sx * (kWaist - 0.01F);
      line(B(di, y0, m0), B(di, y0, -0.80F), trim);
      line(B(di, y1, m0), B(di, y1, -0.80F), trim);
      line(B(di, y0, -0.80F), B(sx * 0.62F, -0.03F, -0.90F), trim);
      line(B(di, y1, -0.80F), B(sx * 0.90F, 0.38F, -0.86F), trim);
      line(B(sx * 0.90F, 0.38F, -0.86F), B(sx * 0.62F, 0.35F, -0.90F), trim);
    }

    // Greenhouse: A pillar, roof rail, B pillar, C pillar (rear glass edge).
    float g = sx * kGlassHalf;
    float r = sx * kRoofHalf;
    line(B(g, kBelt, kCowl), B(r, kRoof, kRoofFront), glass);
    line(B(r, kRoof, kRoofFront), B(r, kRoof, kRoofRear), body);
    line(B(sx * 0.95F, kBelt, kDoorRear), B(r, kRoof, kDoorRear + 0.06F), glass);
    line(B(r, kRoof, kRoofRear), B(g, kBelt, kCabBack), glass);

    // Hood edge (cut line just in from the fender tops).
    float h = sx * 0.91F;
    line(B(h, kNoseTop, kNose - 0.02F), B(h, kBelt, kCowl + 0.02F), hood);

    // Bed: inner wall top edge, its end corners down to the floor level, the
    // narrow ledge beside the engine well, and the wheel tub over the tyre.
    float bi = sx * kBedHalf;
    line(B(bi, kBelt, kCabBack - 0.02F), B(bi, kBelt, kTailgate + 0.02F), body);
    line(B(bi, kBelt, kCabBack - 0.02F), B(bi, kBedFloor, kCabBack - 0.02F),
         body);
    line(B(bi, kBelt, kTailgate + 0.02F), B(bi, kBedFloor, kTailgate + 0.02F),
         body);
    line(B(sx * kTubIn, kBedFloor, kCabBack - 0.02F),
         B(sx * kTubIn, kBedFloor, kWellRear), body);
    {
      const int n = 6;
      Vec4 tp = B(sx * kTubIn, kBedFloor, kAxleRearZ + 0.56F);
      for (int k = 1; k <= n; k++) {
        float a = Math::PI * (static_cast<float>(k) / n);
        Vec4 p = B(sx * kTubIn, kBedFloor + 0.31F * Math::sin(a),
                   kAxleRearZ + 0.56F * Math::cos(a));
        line(tp, p, body);
        tp = p;
      }
      line(B(sx * kTubIn, 0.70F, kAxleRearZ), B(bi, 0.70F, kAxleRearZ), body);
    }

    // Lights. Quad round headlamps either side of the grille, tail lamps in
    // the rear panel.
    for (int k = 0; k < 2; k++) {
      float ls = sx * (k == 0 ? 0.60F : 0.84F);
      ring(B(ls, 0.36F, kNose + 0.01F), right, up, 0.085F, 6, lamp);
    }
    float t0 = sx * 0.80F;
    float t1 = sx * 1.06F;
    line(B(t0, 0.36F, kTailgate - 0.01F), B(t1, 0.36F, kTailgate - 0.01F), tail);
    line(B(t0, 0.56F, kTailgate - 0.01F), B(t1, 0.56F, kTailgate - 0.01F), tail);
    line(B(t0, 0.36F, kTailgate - 0.01F), B(t0, 0.56F, kTailgate - 0.01F), tail);
    line(B(t1, 0.36F, kTailgate - 0.01F), B(t1, 0.56F, kTailgate - 0.01F), tail);
  }

  // Front panel and hood: nose top edge, valance, hood front/rear edges and
  // its centre bulge.
  line(B(-kSide, kNoseTop, kNose), B(kSide, kNoseTop, kNose), body);
  line(B(-kSide, kValance, kNose), B(kSide, kValance, kNose), body);
  line(B(-0.91F, kBelt, kCowl + 0.02F), B(0.91F, kBelt, kCowl + 0.02F), hood);
  line(B(0.0F, kNoseTop + 0.03F, kNose - 0.02F),
       B(0.0F, kBelt + 0.04F, kCowl + 0.02F), hood);
  // Grille between the headlamps (the cooling stack's ducted inlet), two
  // bars.
  line(B(-0.46F, 0.20F, kNose + 0.01F), B(0.46F, 0.20F, kNose + 0.01F), chrome);
  line(B(-0.46F, 0.54F, kNose + 0.01F), B(0.46F, 0.54F, kNose + 0.01F), chrome);
  line(B(-0.46F, 0.20F, kNose + 0.01F), B(-0.46F, 0.54F, kNose + 0.01F), chrome);
  line(B(0.46F, 0.20F, kNose + 0.01F), B(0.46F, 0.54F, kNose + 0.01F), chrome);
  line(B(-0.46F, 0.37F, kNose + 0.01F), B(0.46F, 0.37F, kNose + 0.01F), trim);
  // Hood extractor vent behind the cooling stack: outline and louvres.
  {
    const float vz0 = 1.50F;
    const float vz1 = 1.80F;
    const float vx = 0.30F;
    line(B(-vx, hoodY(vz0) + 0.01F, vz0), B(vx, hoodY(vz0) + 0.01F, vz0), trim);
    line(B(-vx, hoodY(vz1) + 0.01F, vz1), B(vx, hoodY(vz1) + 0.01F, vz1), trim);
    line(B(-vx, hoodY(vz0) + 0.01F, vz0), B(-vx, hoodY(vz1) + 0.01F, vz1), trim);
    line(B(vx, hoodY(vz0) + 0.01F, vz0), B(vx, hoodY(vz1) + 0.01F, vz1), trim);
    for (int k = 1; k <= 3; k++) {
      float z = vz0 + (vz1 - vz0) * 0.25F * static_cast<float>(k);
      line(B(-vx, hoodY(z) + 0.02F, z), B(vx, hoodY(z) + 0.02F, z), hood);
    }
  }
  // Bumpers (the rear one as wide as the rear fenders).
  boxL(-1.10F, 1.10F, -0.04F, 0.16F, kNose, kNose + 0.09F, chrome);
  boxL(-1.16F, 1.16F, -0.06F, 0.12F, kTailgate - 0.09F, kTailgate, chrome);

  // Greenhouse cross members: windshield base, header, roof rear, rear glass
  // sill (which is also the cab back / bed front rail).
  line(B(-kGlassHalf, kBelt, kCowl), B(kGlassHalf, kBelt, kCowl), glass);
  line(B(-kRoofHalf, kRoof, kRoofFront), B(kRoofHalf, kRoof, kRoofFront), body);
  line(B(-kRoofHalf, kRoof, kRoofRear), B(kRoofHalf, kRoof, kRoofRear), body);
  line(B(-halfW(kCabBack), kBelt, kCabBack), B(halfW(kCabBack), kBelt, kCabBack),
       body);

  // Tailgate: top edge and hinge line; rear valance edge.
  line(B(-kPod, kBelt, kTailgate), B(kPod, kBelt, kTailgate), body);
  line(B(-kPod, 0.12F, kTailgate), B(kPod, 0.12F, kTailgate), trim);
  line(B(-kPod, kValance, kTailgate), B(kPod, kValance, kTailgate), body);

  // Bed floor behind the engine well, with three ribs, and its front edge
  // (the back of the well).
  line(B(-kBedHalf, kBedFloor, kWellRear), B(kBedHalf, kBedFloor, kWellRear),
       body);
  line(B(-kBedHalf, kBedFloor, kTailgate + 0.02F),
       B(kBedHalf, kBedFloor, kTailgate + 0.02F), body);
  for (int k = -1; k <= 1; k++) {
    float x = 0.40F * static_cast<float>(k);
    line(B(x, kBedFloor, kWellRear), B(x, kBedFloor, kTailgate + 0.02F), trim);
  }
  for (int side = -1; side <= 1; side += 2) {
    float sx = static_cast<float>(side);
    line(B(sx * kBedHalf, kBedFloor, kWellRear),
         B(sx * kBedHalf, kBedFloor, kTailgate + 0.02F), body);
  }

  // Interior: dash, hydraulic hose tunnel, bench seat, and the
  // steering wheel in front of the driver (left seat, +right side).
  line(B(-0.87F, 0.72F, 0.77F), B(0.87F, 0.72F, 0.77F), trim);
  line(B(-0.34F, 0.30F, 0.85F), B(-0.34F, 0.30F, kCabBack), trim);
  line(B(0.34F, 0.30F, 0.85F), B(0.34F, 0.30F, kCabBack), trim);
  line(B(-0.34F, 0.30F, 0.85F), B(0.34F, 0.30F, 0.85F), trim);
  line(B(-0.84F, 0.36F, -0.20F), B(0.84F, 0.36F, -0.20F), trim);
  line(B(-0.84F, 0.36F, -0.65F), B(0.84F, 0.36F, -0.65F), trim);
  line(B(-0.84F, 0.98F, -0.71F), B(0.84F, 0.98F, -0.71F), trim);
  for (int side = -1; side <= 1; side += 2) {
    float sx = static_cast<float>(side) * 0.84F;
    line(B(sx, 0.36F, -0.20F), B(sx, 0.36F, -0.65F), trim);
    line(B(sx, 0.36F, -0.65F), B(sx, 0.98F, -0.71F), trim);
  }
  {
    // Wheel square to the column, which rises ~25 deg toward the driver
    // (top of the rim leaning forward), ~0.7 in front of the cockpit eye.
    Vec4 wc = B(kSeatX, 0.68F, 0.27F);
    Vec4 tiltUp = up * 0.91F + fwd * 0.42F;
    ring(wc, right, tiltUp, 0.21F, 8, trim);
    line(wc, B(kSeatX, 0.46F, 0.75F), trim);  // column
    // The spoke turns with steering (2.5x the road-wheel angle).
    float sw = steerAngle * 2.5F;
    Vec4 spoke = right * Math::cos(sw) + tiltUp * Math::sin(sw);
    line(asPoint(wc - spoke * 0.21F), asPoint(wc + spoke * 0.21F), trim);
  }
}

bool RacerGame::nearBench() const {
#ifdef RACER_WAX_BENCH
  float dx = playerPos.x - benchPos.x;
  float dz = playerPos.z - benchPos.z;
  return dx * dx + dz * dz < 3.6F * 3.6F;
#else
  return false;
#endif
}

bool RacerGame::nearCarCraft() const {
  float dx = playerPos.x - carPos.x;
  float dz = playerPos.z - carPos.z;
  return dx * dx + dz * dz < 4.0F * 4.0F;  // the ute is 5.4 long
}

bool RacerGame::socketTaken(int socket) const {
  for (int i = 0; i < mountCount; i++) {
    if (mounts[i].socket == socket) return true;
  }
  return false;
}

void RacerGame::drawArmShape(const Vec4& origin, const Vec4& right,
                             const Vec4& up, const Vec4& fwd, float x0,
                             float x1, float y0, float y1, float spread,
                             const Color& color, bool glow) {
  Vec4 a = origin + right * x0 + up * y0 + fwd * (-spread);
  Vec4 b = origin + right * x0 + up * y0 + fwd * spread;
  Vec4 o = origin + right * x1 + up * y1;
  if (glow) {
    ink(a, o, color);
    ink(b, o, color);
    ink(a, b, color);
  } else {
    line(a, o, color);
    line(b, o, color);
    line(a, b, color);
  }
}

void RacerGame::drawMountedArms(const Vec4& fwd) {
  // A mounted arm is an A-arm: its two inner legs pivot on the chassis rail
  // (spread fore/aft by the bench width tweak) and its tip is the upright's
  // ball joint, so it follows the hub through travel and steering.
  Color waxc(255.0F, 196.0F, 96.0F);
  Color test(186.0F, 160.0F, 255.0F);
  Color blob(255.0F, 232.0F, 170.0F);
  for (int i = 0; i < mountCount; i++) {
    int corner = mounts[i].socket % 4;
    bool upper = mounts[i].socket >= 4;
    float tweak = mounts[i].part.tweak;
    if (tweak < 0.5F) tweak = 1.0F;
    float spread = (upper ? 0.11F : 0.17F) * tweak;
    const HubPose& h = hubs[corner];
    const Vec4& pivot = upper ? h.upperPivot : h.lowerPivot;
    Vec4 a = asPoint(pivot - fwd * spread);
    Vec4 b = asPoint(pivot + fwd * spread);
    Vec4 o = upper ? h.upperJoint : h.lowerJoint;
    const Color& col = mounts[i].welded ? waxc : test;
    ink(a, o, col);
    ink(b, o, col);
    ink(a, b, col);
    if (!mounts[i].welded) continue;
    Vec4 up = h.upperJoint - h.lowerJoint;
    up.normalize();
    line(a, asPoint(a + up * 0.05F), blob);
    line(b, asPoint(b + up * 0.05F), blob);
    line(o, asPoint(o + up * 0.05F), blob);
  }
}

void RacerGame::drawBench() {
#ifndef RACER_WAX_BENCH
  return;
#endif
  Vec4 up(0.0F, 1.0F, 0.0F);
  Vec4 right(1.0F, 0.0F, 0.0F);
  Vec4 fwd(0.0F, 0.0F, 1.0F);
  float top = benchPos.y + 0.92F;
  float h = kBenchHalf;
  // Solid shaded timber workbench with steel legs and contact shadow.
  {
    Solid::Frame F;
    F.set(Solid::V3(benchPos.x, benchPos.y, benchPos.z),
          Solid::V3(0.0F, 0.0F, 1.0F), Solid::V3(0.0F, 1.0F, 0.0F),
          Solid::V3(1.0F, 0.0F, 0.0F), 1.0F);
    const Color wood(164.0F, 118.0F, 74.0F);
    const Color trim(120.0F, 84.0F, 52.0F);
    const Color steel(72.0F, 78.0F, 90.0F);
    // Cached 4-corner shadow quad under the static bench (avoids 49 heightAt/frame).
    static bool sBenchShad = false;
    static Solid::V3 sBS[4];
    if (!sBenchShad) {
      const float sh = h * 1.06F;
      const float xs[4] = {benchPos.x - sh, benchPos.x + sh, benchPos.x + sh, benchPos.x - sh};
      const float zs[4] = {benchPos.z - sh, benchPos.z - sh, benchPos.z + sh, benchPos.z + sh};
      for (int k = 0; k < 4; k++) sBS[k] = Solid::V3(xs[k], Terrain::heightAt(xs[k], zs[k]) + 0.06F, zs[k]);
      sBenchShad = true;
    }
    const Color sc(12.0F, 18.0F, 38.0F, 52.0F);
    Solid::triRaw(Solid::Shadow, sBS[0], sBS[1], sBS[2], sc, sc, sc);
    Solid::triRaw(Solid::Shadow, sBS[0], sBS[2], sBS[3], sc, sc, sc);
    Solid::cbox(F, -h, h, 0.80F, 0.92F, -h, h, 0.0F, wood);
    Solid::cbox(F, -h + 0.08F, h - 0.08F, 0.68F, 0.80F, -h + 0.08F, h - 0.08F, 0.0F, trim);
    const float lo = h - 0.14F, lr = 0.07F;
    Solid::cbox(F, -lo - lr, -lo + lr, -0.05F, 0.80F, -lo - lr, -lo + lr, 0.0F, steel);
    Solid::cbox(F,  lo - lr,  lo + lr, -0.05F, 0.80F, -lo - lr, -lo + lr, 0.0F, steel);
    Solid::cbox(F,  lo - lr,  lo + lr, -0.05F, 0.80F,  lo - lr,  lo + lr, 0.0F, steel);
    Solid::cbox(F, -lo - lr, -lo + lr, -0.05F, 0.80F,  lo - lr,  lo + lr, 0.0F, steel);
  }
  Color grid(210.0F, 186.0F, 152.0F);
  if (atBench || nearBench()) {
    for (int i = 1; i < 4; i++) {
      float t = -h + (h * 2.0F) * (static_cast<float>(i) / 4.0F);
      line(Vec4(benchPos.x - h, top + 0.02F, benchPos.z + t),
           Vec4(benchPos.x + h, top + 0.02F, benchPos.z + t), grid);
      line(Vec4(benchPos.x + t, top + 0.02F, benchPos.z - h),
           Vec4(benchPos.x + t, top + 0.02F, benchPos.z + h), grid);
    }
  }

  if (tableHas && !serviceMode) {
    bool upper = tablePart.kind == PartUpperArm;
    float tweak = tablePart.tweak > 0.5F ? tablePart.tweak : 1.0F;
    float x0 = upper ? -0.55F : -0.85F;
    float x1 = upper ? 0.85F : 1.15F;
    float spread = (upper ? 0.55F : 0.72F) * tweak;
    drawArmShape(Vec4(benchPos.x, top + 0.02F, benchPos.z), right, up, fwd, x0,
                 x1, 0.42F, 0.08F, spread, Color(255.0F, 196.0F, 96.0F), true);
  }
  if (atBench && !serviceMode) {
    Vec4 ga, gb, gt;
    armGuide(&ga, &gb, &gt);
    const Vec4* ends[3][2] = {{&ga, &gt}, {&gb, &gt}, {&ga, &gb}};
    Color guide(186.0F, 166.0F, 214.0F);
    Color inked(255.0F, 196.0F, 96.0F);
    const int samples = BenchTrace::kSamples;
    for (int e = 0; e < 3; e++) {
      line(*ends[e][0], *ends[e][1], guide);
      for (int s = 0; s < samples; s++) {
        if ((traceBits & (1u << (e * samples + s))) == 0) continue;
        float t0 = static_cast<float>(s) / static_cast<float>(samples);
        float t1 = static_cast<float>(s + 1) / static_cast<float>(samples);
        Vec4 p0 = *ends[e][0] + (*ends[e][1] - *ends[e][0]) * t0;
        Vec4 p1 = *ends[e][0] + (*ends[e][1] - *ends[e][0]) * t1;
        p0.y += 0.03F;
        p1.y += 0.03F;
        line(p0, p1, inked);
      }
    }
    float cy = top + 0.12F;
    Vec4 cur(benchPos.x + cursorX, cy, benchPos.z + cursorZ);
    // Pink while it inks. After a part pops out it stays cream until Square
    // is let go, since a held stroke no longer carries on.
    bool inking = engine->pad.getPressed().Square && !traceLatched;
    Color mark = inking ? Color(255.0F, 120.0F, 168.0F)
                        : Color(255.0F, 236.0F, 214.0F);
    float m = 0.28F;
    line(cur + Vec4(-m, 0.0F, 0.0F), cur + Vec4(m, 0.0F, 0.0F), mark);
    line(cur + Vec4(0.0F, 0.0F, -m), cur + Vec4(0.0F, 0.0F, m), mark);
    line(cur, cur + up * 0.35F, mark);
  }

  if (!serviceMode)
  for (int cup = 0; cup < 2; cup++) {
    float x = benchPos.x + (cup == 0 ? -1.35F : 1.35F);
    float z = benchPos.z + 1.45F;
    Color cupCol = (recipe == cup) ? Color(255.0F, 196.0F, 96.0F) : grid;
    line(Vec4(x - 0.16F, top + 0.03F, z - 0.16F),
         Vec4(x + 0.16F, top + 0.03F, z - 0.16F), cupCol);
    line(Vec4(x + 0.16F, top + 0.03F, z - 0.16F),
         Vec4(x + 0.16F, top + 0.03F, z + 0.16F), cupCol);
    line(Vec4(x + 0.16F, top + 0.03F, z + 0.16F),
         Vec4(x - 0.16F, top + 0.03F, z + 0.16F), cupCol);
    line(Vec4(x - 0.16F, top + 0.03F, z + 0.16F),
         Vec4(x - 0.16F, top + 0.03F, z - 0.16F), cupCol);
  }

  if (!serviceMode) {
  int marks = static_cast<int>(wax);
  if (marks > 12) marks = 12;
  for (int i = 0; i < marks; i++) {
    float x = benchPos.x - h + 0.28F + static_cast<float>(i) * 0.30F;
    Vec4 base(x, top + 0.03F, benchPos.z - h + 0.22F);
    Color waxc = (i % 3 == 0) ? Color(240.0F, 112.0F, 146.0F)
                              : ((i % 3 == 1) ? Color(168.0F, 176.0F, 232.0F)
                                              : Color(255.0F, 196.0F, 96.0F));
    line(base, base + up * 0.26F, waxc);
    line(base + up * 0.26F, base + up * 0.34F, Color(255.0F, 236.0F, 214.0F));
  }
  }

  if (nearBench() || deny > 0.0F) {
    Color zone = deny > 0.0F ? Color(240.0F, 100.0F, 100.0F)
                             : Color(245.0F, 200.0F, 120.0F);
    for (int i = 0; i < 16; i++) {
      float a0 = (static_cast<float>(i) / 16.0F) * Math::PI * 2.0F;
      float a1 = (static_cast<float>(i + 1) / 16.0F) * Math::PI * 2.0F;
      line(Vec4(benchPos.x + Math::cos(a0) * 3.4F, benchPos.y + 0.08F,
                benchPos.z + Math::sin(a0) * 3.4F),
           Vec4(benchPos.x + Math::cos(a1) * 3.4F, benchPos.y + 0.08F,
                benchPos.z + Math::sin(a1) * 3.4F),
           zone);
    }
  }
}

void RacerGame::armGuide(Vec4* a, Vec4* b, Vec4* tip) const {
  float top = benchPos.y + 0.98F;
  float tweak = draftTweak > 0.5F ? draftTweak : 1.0F;
  bool upper = recipe != 0;
  float x0 = upper ? -0.55F : -0.85F;
  float x1 = upper ? 0.85F : 1.15F;
  float spread = (upper ? 0.55F : 0.72F) * tweak;
  *a = Vec4(benchPos.x + x0, top, benchPos.z - spread);
  *b = Vec4(benchPos.x + x0, top, benchPos.z + spread);
  *tip = Vec4(benchPos.x + x1, top, benchPos.z);
}

void RacerGame::say(const char* text) {
  int i = 0;
  while (text[i] != '\0' && i < static_cast<int>(sizeof(helpMsg)) - 1) {
    helpMsg[i] = text[i];
    i++;
  }
  helpMsg[i] = '\0';
  // Longer messages stay up longer (the old bar cut them at 31 letters).
  helpHold = 2.2F + 0.04F * static_cast<float>(i);
  if (helpHold > 5.0F) helpHold = 5.0F;
}

#ifdef RACER_TEST_TRACE
// Test-only build: seated at the bench, a scripted "player" holds Square and
// traces the guide triangle once (the part pops out), KEEPS holding Square
// and traces it a second time, releases, taps Square without moving, then
// releases and traces it a third time. Each step and every completed part
// (seen as a wax drop) is printf'd to the EE console.
void RacerGame::testTraceInput(float dt, float* lx, float* ly, float* rx,
                               float* ry, bool* square) {
  *rx = 0.0F;
  *ry = 0.0F;
  testClock += dt;
  testStateClock += dt;
  if (testState == 0 && testStateClock < 0.05F) testWax = wax;
  if (wax < testWax - 0.5F) {
    testDone++;
    printf("TRACE t=%dms state=%d PART POPPED #%d (wax %d)\n",
           static_cast<int>(testClock * 1000.0F), testState, testDone,
           static_cast<int>(wax + 0.01F));
  }
  testWax = wax;
  Vec4 ga, gb, gt;
  armGuide(&ga, &gb, &gt);
  // Path: a -> tip -> b -> a, relative to the bench like cursorX/Z.
  const float wx[4] = {ga.x - benchPos.x, gt.x - benchPos.x, gb.x - benchPos.x,
                       ga.x - benchPos.x};
  const float wz[4] = {ga.z - benchPos.z, gt.z - benchPos.z, gb.z - benchPos.z,
                       ga.z - benchPos.z};
  // Steer the cursor toward waypoint w at half stick. benchYaw stays 0, so
  // cursorX += -lx * speed * dt and cursorZ += -ly * speed * dt.
  auto steer = [&](int w) {
    float dx = wx[w] - cursorX;
    float dz = wz[w] - cursorZ;
    float d = sqrtf(dx * dx + dz * dz);
    float step = BenchTrace::kCursorSpeed * dt;
    if (d < 0.002F) return true;
    float mag = 0.5F;
    if (d < step * mag) mag = d / step;
    *lx = -dx / d * mag;
    *ly = -dz / d * mag;
    return false;
  };
  auto next = [&](int state) {
    printf("TRACE t=%dms state %d -> %d bits=%06x latched=%d table=%d "
           "parts=%d\n",
           static_cast<int>(testClock * 1000.0F), testState, state, traceBits,
           traceLatched ? 1 : 0, tableHas ? 1 : 0, testDone);
    testState = state;
    testStateClock = 0.0F;
    testWaypoint = 1;
  };
  *lx = 0.0F;
  *ly = 0.0F;
  *square = false;
  switch (testState) {
    case 0:  // settle, then move to corner a with Square up
      if (testStateClock > 2.0F && steer(0)) next(1);
      break;
    case 1:  // hold Square, trace the triangle once
    case 2:  // keep holding, trace it again
    case 6:  // after release + tap: trace it again
      *square = true;
      if (steer(testWaypoint)) {
        testWaypoint++;
        if (testWaypoint > 3) next(testState == 6 ? 7 : testState + 1);
      }
      break;
    case 3:  // release
    case 5:
      if (testStateClock > 1.0F) next(testState + 1);
      break;
    case 4:  // tap Square without moving
      *square = true;
      if (testStateClock > 0.4F) next(5);
      break;
    default:
      if (testState == 7 && testStateClock > 1.0F) {
        printf("TRACE DONE parts=%d bits=%06x\n", testDone, traceBits);
        testState = 8;
      }
      break;
  }
}
#endif

void RacerGame::updateCraft(float dt) {
  if (deny > 0.0F) deny -= dt;
  if (helpHold > 0.0F) {
    helpHold -= dt;
    if (helpHold < 0.0F) helpHold = 0.0F;
  }
  const auto& click = engine->pad.getClicked();

  if (atBench && serviceMode) {
#ifdef RACER_TEST_DEPOT
    updateService(dt, svcIn.up, svcIn.down, svcIn.act, svcIn.hold);
    svcIn = SvcInput{};
#else
    if (click.Start) helpVisible = !helpVisible;
    updateService(dt, click.DpadUp != 0, click.DpadDown != 0, click.Square != 0,
                  engine->pad.getPressed().Square != 0);
#endif
    return;
  }

  if (atBench) {
    const auto& move = engine->pad.getLeftJoyPad();
    const auto& look = engine->pad.getRightJoyPad();
    float lx = analog(move.h);
    float ly = analog(move.v);
    float rx = analog(look.h);
    float ry = analog(look.v);
#ifdef RACER_TEST_TRACE
    bool testSquare = false;
    testTraceInput(dt, &lx, &ly, &rx, &ry, &testSquare);
#endif
    // dt is the real frame time (see loop()).
    float cdt = dt;
    float sy = Math::sin(benchYaw);
    float cy = Math::cos(benchYaw);
    float prevX = cursorX;
    float prevZ = cursorZ;
    cursorX += (sy * (-ly) + cy * (-lx)) * BenchTrace::kCursorSpeed * cdt;
    cursorZ += (cy * (-ly) - sy * (-lx)) * BenchTrace::kCursorSpeed * cdt;
    if (cursorX < -1.9F) cursorX = -1.9F;
    if (cursorX > 1.9F) cursorX = 1.9F;
    if (cursorZ < -1.9F) cursorZ = -1.9F;
    if (cursorZ > 1.9F) cursorZ = 1.9F;
    benchYaw -= rx * 1.7F * dt;
    while (benchYaw > Math::PI) benchYaw -= Math::PI * 2.0F;
    while (benchYaw < -Math::PI) benchYaw += Math::PI * 2.0F;
    benchPitch += ry * 1.15F * dt;
    if (benchPitch < 0.42F) benchPitch = 0.42F;
    if (benchPitch > 1.22F) benchPitch = 1.22F;

    // Start closes the help sheet and opens it again. (Select is the
    // first/third-person view toggle, which does nothing at the bench.)
    if (click.Start) helpVisible = !helpVisible;
    bool drawing = engine->pad.getPressed().Square != 0;
#ifdef RACER_TEST_TRACE
    drawing = testSquare;
#endif
    // The D-pad changes the guide shape, which has to wipe the trace. Ignore
    // it mid-stroke so a stray tap (arrow keys are the D-pad in PCSX2's
    // default keyboard map) cannot erase a half-drawn triangle.
    if (!drawing && (click.DpadUp || click.DpadDown)) {
      recipe = 1 - recipe;
      traceBits = 0;
      traceLatched = false;
      say(recipe == 0 ? "LOWER ARM" : "UPPER ARM");
    }
    if (!drawing && (click.DpadLeft || click.DpadRight)) {
      float before = draftTweak;
      draftTweak += click.DpadRight ? 0.08F : -0.08F;
      if (draftTweak < 0.7F) draftTweak = 0.7F;
      if (draftTweak > 1.4F) draftTweak = 1.4F;
      if (tableHas) tablePart.tweak = draftTweak;
      if (draftTweak != before) {
        traceBits = 0;
        traceLatched = false;
        say(click.DpadRight ? "WIDER" : "NARROWER");
      } else {
        say(click.DpadRight ? "WIDEST" : "NARROWEST");
      }
    }
    // traceLatched is set when a stroke ends (a part popped out, or there was
    // no wax) and only clears once Square is released. While it is set the
    // cursor does not ink, so holding Square past a finished part cannot start
    // tracing the next one; that takes a fresh press.
    if (drawing && !traceLatched) {
      if (wax < kWaxDraw) {
        if (!traceLatched) {
          deny = 0.7F;
          say("NEED 1 WAX");
          traceLatched = true;
        }
      } else {
        // Ink every edge bin the cursor crossed this frame, measured as the
        // distance to the edge line (not to a few sample dots), swept over
        // the whole frame's motion.
        Vec4 ga, gb, gt;
        armGuide(&ga, &gb, &gt);
        const BenchTrace::Pt pa{ga.x - benchPos.x, ga.z - benchPos.z};
        const BenchTrace::Pt pb{gb.x - benchPos.x, gb.z - benchPos.z};
        const BenchTrace::Pt pt{gt.x - benchPos.x, gt.z - benchPos.z};
        const BenchTrace::Pt ends[BenchTrace::kEdges][2] = {
            {pa, pt}, {pb, pt}, {pa, pb}};
        traceBits = BenchTrace::sweep(traceBits, ends, prevX, prevZ, cursorX,
                                      cursorZ);
        if (traceBits == BenchTrace::kFull) {
          PartKind want = recipe == 0 ? PartLowerArm : PartUpperArm;
          tablePart.kind = want;
          tablePart.tweak = draftTweak;
          tableHas = true;
          wax -= kWaxDraw;
          traceBits = 0;
          traceLatched = true;
          say(want == PartLowerArm ? "DREW LOWER ARM" : "DREW UPPER ARM");
        }
      }
    } else if (!drawing) {
      traceLatched = false;
    }
    if (click.Circle) {
      if (!tableHas) {
        deny = 0.7F;
        say("DRAW A PART FIRST");
      } else if (wax < kWaxCopy) {
        deny = 0.7F;
        say("NEED 2 WAX");
      } else if (invCount >= kInvCap) {
        deny = 0.7F;
        say("PACK IS FULL");
      } else {
        inv[invCount++] = tablePart;
        wax -= kWaxCopy;
        say("COPIED");
      }
    }
    if (click.L1) {
      if (invCount <= 0) {
        deny = 0.7F;
        say("NOTHING TO PUT BACK");
      } else {
        CraftPart incoming = inv[0];
        for (int i = 1; i < invCount; i++) inv[i - 1] = inv[i];
        invCount--;
        if (tableHas && invCount < kInvCap) inv[invCount++] = tablePart;
        tablePart = incoming;
        tableHas = incoming.kind != PartNone;
        if (tablePart.tweak < 0.5F) tablePart.tweak = 1.0F;
        if (tableHas) {
          int newRecipe = tablePart.kind == PartUpperArm ? 1 : 0;
          if (newRecipe != recipe || tablePart.tweak != draftTweak) {
            traceBits = 0;
          }
          recipe = newRecipe;
          draftTweak = tablePart.tweak;
        }
        say("ON THE TABLE");
      }
    }
    return;
  }

  if (!nearCarCraft()) return;

  if (click.Square) {
    int socket = -1;
    if (invCount > 0) {
      int begin = inv[0].kind == PartUpperArm ? 4 : 0;
      for (int i = 0; i < 4; i++) {
        if (!socketTaken(begin + i)) {
          socket = begin + i;
          break;
        }
      }
    }
    if (invCount <= 0 || socket < 0 || mountCount >= kSocketCount) {
      deny = 0.45F;
    } else {
      mounts[mountCount].part = inv[0];
      mounts[mountCount].socket = socket;
      mounts[mountCount].welded = false;
      mountCount++;
      for (int i = 1; i < invCount; i++) inv[i - 1] = inv[i];
      invCount--;
    }
  }

  if (click.R1) {
    int idx = -1;
    for (int i = mountCount - 1; i >= 0; i--) {
      if (!mounts[i].welded) {
        idx = i;
        break;
      }
    }
    if (idx >= 0) {
      int cur = mounts[idx].socket;
      int begin = cur >= 4 ? 4 : 0;
      int local = cur - begin;
      for (int step = 1; step <= 4; step++) {
        int next = begin + (local + step) % 4;
        if (next == cur || !socketTaken(next)) {
          mounts[idx].socket = next;
          break;
        }
      }
    }
  }

  if (click.Circle) {
    int idx = -1;
    for (int i = mountCount - 1; i >= 0; i--) {
      if (!mounts[i].welded) {
        idx = i;
        break;
      }
    }
    if (idx < 0 || wax < kWaxWeld) {
      deny = 0.45F;
    } else {
      mounts[idx].welded = true;
      wax -= kWaxWeld;
    }
  }

  if (click.L1 && mountCount > 0) {
    int best = 0;
    float bestD = 1.0e9F;
    const float* wx = kWheelX;
    const float* wz = kWheelZ;
    float cy = Math::cos(carYaw);
    float sy = Math::sin(carYaw);
    for (int i = 0; i < mountCount; i++) {
      int corner = mounts[i].socket % 4;
      float x = carPos.x + cy * wx[corner] + sy * wz[corner];
      float z = carPos.z - sy * wx[corner] + cy * wz[corner];
      float dx = playerPos.x - x;
      float dz = playerPos.z - z;
      float d = dx * dx + dz * dz;
      if (d < bestD) {
        bestD = d;
        best = i;
      }
    }
    if (invCount >= kInvCap) {
      deny = 0.45F;
    } else {
      if (mounts[best].welded) {
        wax += kWaxWeld;
        if (wax > 48.0F) wax = 48.0F;
      }
      inv[invCount++] = mounts[best].part;
      for (int i = best + 1; i < mountCount; i++) mounts[i - 1] = mounts[i];
      mountCount--;
    }
  }
}

// 5x7, bit 4 is the left pixel. Unknown characters stay blank.
static void glyphRows(char ch, unsigned char out[7]) {
  const unsigned char* g = nullptr;
  switch (ch) {
    case 'A': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'B': {
      static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E};
      g = r;
      break;
    }
    case 'C': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E};
      g = r;
      break;
    }
    case 'D': {
      static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E};
      g = r;
      break;
    }
    case 'E': {
      static const unsigned char r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};
      g = r;
      break;
    }
    case 'F': {
      static const unsigned char r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10};
      g = r;
      break;
    }
    case 'G': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case 'H': {
      static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'I': {
      static const unsigned char r[7] = {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E};
      g = r;
      break;
    }
    case 'K': {
      static const unsigned char r[7] = {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
      g = r;
      break;
    }
    case 'L': {
      static const unsigned char r[7] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F};
      g = r;
      break;
    }
    case 'M': {
      static const unsigned char r[7] = {0x11, 0x1B, 0x15, 0x11, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'N': {
      static const unsigned char r[7] = {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
      g = r;
      break;
    }
    case 'O': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case 'P': {
      static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};
      g = r;
      break;
    }
    case 'Q': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D};
      g = r;
      break;
    }
    case 'R': {
      static const unsigned char r[7] = {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
      g = r;
      break;
    }
    case 'S': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x10, 0x0E, 0x01, 0x11, 0x0E};
      g = r;
      break;
    }
    case 'T': {
      static const unsigned char r[7] = {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
      g = r;
      break;
    }
    case 'U': {
      static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case 'W': {
      static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11};
      g = r;
      break;
    }
    case 'Y': {
      static const unsigned char r[7] = {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04};
      g = r;
      break;
    }
    case '1': {
      static const unsigned char r[7] = {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E};
      g = r;
      break;
    }
    case '2': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F};
      g = r;
      break;
    }
    case '0': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
      g = r;
      break;
    }
    case '3': {
      static const unsigned char r[7] = {0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E};
      g = r;
      break;
    }
    case '4': {
      static const unsigned char r[7] = {0x04, 0x0C, 0x14, 0x1F, 0x04, 0x04, 0x04};
      g = r;
      break;
    }
    case '5': {
      static const unsigned char r[7] = {0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E};
      g = r;
      break;
    }
    case '6': {
      static const unsigned char r[7] = {0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case '7': {
      static const unsigned char r[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
      g = r;
      break;
    }
    case '8': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
      g = r;
      break;
    }
    case '9': {
      static const unsigned char r[7] = {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E};
      g = r;
      break;
    }
    case 'X': {
      static const unsigned char r[7] = {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11};
      g = r;
      break;
    }
    case 'V': {
      static const unsigned char r[7] = {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04};
      g = r;
      break;
    }
    case 'J': {
      static const unsigned char r[7] = {0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C};
      g = r;
      break;
    }
    case 'Z': {
      static const unsigned char r[7] = {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};
      g = r;
      break;
    }
    case '>': {
      static const unsigned char r[7] = {0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08};
      g = r;
      break;
    }
    case '-': {
      static const unsigned char r[7] = {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
      g = r;
      break;
    }
    case '/': {
      static const unsigned char r[7] = {0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10};
      g = r;
      break;
    }
    case '+': {
      static const unsigned char r[7] = {0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00};
      g = r;
      break;
    }
    case ':': {
      static const unsigned char r[7] = {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00};
      g = r;
      break;
    }
    case '.': {
      static const unsigned char r[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
      g = r;
      break;
    }
    case ',': {
      static const unsigned char r[7] = {0x00, 0x00, 0x00, 0x00, 0x0C, 0x04, 0x08};
      g = r;
      break;
    }
    case '<': {
      static const unsigned char r[7] = {0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02};
      g = r;
      break;
    }
    case '=': {
      static const unsigned char r[7] = {0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00};
      g = r;
      break;
    }
    default:
      break;
  }
  for (int i = 0; i < 7; i++) out[i] = (g != nullptr) ? g[i] : 0;
}

static int textLen(const char* s) {
  int n = 0;
  while (s[n] != '\0') n++;
  return n;
}

int RacerGame::seatId() const {
  if (inCar) return 1;
  if (inLoader) return 2;
  if (inExcav) return 3;
  if (inDozer) return 4;
  if (inAdt) return 5;
  if (inSkid) return 6;
  if (inGrader) return 7;
  if (inCrane) return 8;
  return 0;
}

#ifndef RACER_EE_LINES
// M14 bubbles: small type drawn straight in screen pixels (512 x 448), one
// pixel per glyph cell and a 6 px advance, on a rounded dark panel. The old
// message bar used ~2.5 px cells and cut anything past 31 letters.
namespace {
constexpr float kInkAdv = 6.0F;    // px per letter
constexpr float kInkPitch = 10.0F; // px per text row
constexpr float kInkPad = 6.0F;    // panel padding

void inkText(const char* s, float x, float y, const Color& c) {
  // Each glyph as horizontal or vertical runs, whichever takes fewer
  // strokes (the screen batch holds 2048 before it has to send early).
  for (int i = 0; s[i] != '\0'; i++) {
    if (s[i] == ' ') continue;
    unsigned char rows[7];
    glyphRows(s[i], rows);
    float gx = x + kInkAdv * static_cast<float>(i);
    int nh = 0, nv = 0;
    for (int row = 0; row < 7; row++) {
      unsigned char b = rows[row];
      nh += __builtin_popcount(static_cast<unsigned>(b & ~(b >> 1)) & 0x1Fu);
    }
    for (int col = 0; col < 5; col++) {
      bool prev = false;
      for (int row = 0; row < 7; row++) {
        bool on = (rows[row] & static_cast<unsigned char>(0x10 >> col)) != 0;
        if (on && !prev) nv++;
        prev = on;
      }
    }
    if (nv < nh) {
      for (int col = 0; col < 5; col++) {
        const unsigned char m = static_cast<unsigned char>(0x10 >> col);
        int row = 0;
        while (row < 7) {
          if ((rows[row] & m) == 0) {
            row++;
            continue;
          }
          int end = row;
          while (end < 7 && (rows[end] & m) != 0) end++;
          float xx = gx + static_cast<float>(col);
          Lines::pushScreen(xx, y + static_cast<float>(row), xx, y + static_cast<float>(end), c);
          row = end;
        }
      }
      continue;
    }
    for (int row = 0; row < 7; row++) {
      unsigned char bits = rows[row];
      int col = 0;
      while (col < 5) {
        if ((bits & static_cast<unsigned char>(0x10 >> col)) == 0) {
          col++;
          continue;
        }
        int run = col;
        while (run < 5 && (bits & static_cast<unsigned char>(0x10 >> run)) != 0) run++;
        float yy = y + static_cast<float>(row);
        Lines::pushScreen(gx + static_cast<float>(col), yy, gx + static_cast<float>(run), yy, c);
        col = run;
      }
    }
  }
}

// Rounded panel, filled a scanline at a time, with a thin cream edge.
void inkPanel(float x, float y, float w, float h, const Color& fill, const Color& edge) {
  const float r = 5.0F;
  // Rounded ends a scanline at a time, the middle as one sprite.
  for (int i = 0; i < 5; i++) {
    float fi = static_cast<float>(i);
    float dy = r - fi;
    float inset = r - sqrtf(r * r - dy * dy);
    Lines::pushScreen(x + inset, y + fi, x + w - inset, y + fi, fill);
    Lines::pushScreen(x + inset, y + h - fi, x + w - inset, y + h - fi, fill);
  }
  Lines::pushScreenRect(x, y + r, x + w, y + h - r + 1.0F, fill);
  Lines::pushScreen(x + r, y, x + w - r, y, edge);
  Lines::pushScreen(x + r, y + h, x + w - r, y + h, edge);
  Lines::pushScreen(x, y + r, x, y + h - r, edge);
  Lines::pushScreen(x + w, y + r, x + w, y + h - r, edge);
  // Corner arcs, three segments each.
  const float cs[4] = {1.0F, 0.866F, 0.5F, 0.0F};
  const float sn[4] = {0.0F, 0.5F, 0.866F, 1.0F};
  const float cx[4] = {x + r, x + w - r, x + r, x + w - r};
  const float cy[4] = {y + r, y + r, y + h - r, y + h - r};
  const float sx[4] = {-1.0F, 1.0F, -1.0F, 1.0F};
  const float sy[4] = {-1.0F, -1.0F, 1.0F, 1.0F};
  for (int k = 0; k < 4; k++) {
    for (int a = 0; a < 3; a++) {
      Lines::pushScreen(cx[k] + sx[k] * r * cs[a], cy[k] + sy[k] * r * sn[a],
                        cx[k] + sx[k] * r * cs[a + 1], cy[k] + sy[k] * r * sn[a + 1], edge);
    }
  }
}

// One panel of text rows. Row 0 can be a title in the accent colour.
void inkBubble(const char* const* rows, int n, float x, float y, bool title, const Color& ink,
               const Color& accent) {
  int maxLen = 0;
  for (int i = 0; i < n; i++) {
    int l = textLen(rows[i]);
    if (l > maxLen) maxLen = l;
  }
  float w = kInkAdv * static_cast<float>(maxLen) - 1.0F + 2.0F * kInkPad;
  float h = kInkPitch * static_cast<float>(n) - 3.0F + 2.0F * kInkPad;
  if (x < 0.0F) x = 256.0F - 0.5F * w;  // centred
  if (y < 0.0F) y = 448.0F + y - h;     // from the bottom
  inkPanel(x, y, w, h, Color(34.0F, 18.0F, 50.0F), Color(255.0F, 236.0F, 214.0F));
  for (int i = 0; i < n; i++) {
    inkText(rows[i], x + kInkPad, y + kInkPad + kInkPitch * static_cast<float>(i),
            (title && i == 0) ? accent : ink);
  }
}
}  // namespace
#endif

// Controls for each seat, as short as they can be and still say what every
// button does. Row 0 is the machine's name.
static int seatControls(int seat, const char* const** out) {
  static const char* const car[] = {"UTE",
                                    "L STICK    STEER, AIR PITCH/ROLL",
                                    "R2 / L2    GAS / BRAKE+REVERSE",
                                    "CROSS      HANDBRAKE",
                                    "SQUARE     RIGHT THE BUGGY",
                                    "CIRCLE     SWAY BARS LOCK/FREE",
                                    "SELECT     COCKPIT / CHASE VIEW",
                                    "TRIANGLE   GET OUT"};
  static const char* const loader[] = {"WHEEL LOADER",
                                       "L STICK    STEER",
                                       "R2 / L2    DRIVE / REVERSE",
                                       "R STICK    FWD LOWER, BACK RAISE",
                                       "           LEFT CURL, RIGHT DUMP",
                                       "SELECT     CAB / CHASE VIEW",
                                       "TRIANGLE   GET OUT"};
  static const char* const excav[] = {"EXCAVATOR",
                                      "L STICK    L/R SWING",
                                      "           FWD STICK OUT, BACK IN",
                                      "R STICK    FWD BOOM DOWN, BACK UP",
                                      "           LEFT CURL, RIGHT DUMP",
                                      "           CURL IN TO HOLD A LOAD",
                                      "L1 / L2    LEFT TRACK FWD / BACK",
                                      "R1 / R2    RIGHT TRACK FWD / BACK",
                                      "SELECT     CAB / CHASE VIEW",
                                      "TRIANGLE   GET OUT"};
  static const char* const dozer[] = {"DOZER",
                                      "L STICK    DRIVE + STEER",
                                      "R STICK    FWD LOWER, BACK RAISE",
                                      "           RIGHT RAISES RIGHT END",
                                      "L1 / L2    RIPPER UP / DOWN",
                                      "SELECT     CAB / CHASE VIEW",
                                      "TRIANGLE   GET OUT"};
  static const char* const adt[] = {"DUMP TRUCK",
                                    "L STICK    STEER",
                                    "R2 / L2    DRIVE / REVERSE",
                                    "R STICK    FWD LOWER, BACK RAISE BODY",
                                    "SELECT     CAB / CHASE VIEW",
                                    "TRIANGLE   GET OUT"};
  static const char* const skid[] = {"SKID STEER",
                                     "L STICK    DRIVE + STEER",
                                     "R STICK    FWD LOWER, BACK RAISE",
                                     "           LEFT CURL, RIGHT DUMP",
                                     "L1 / L2    SWING ANGLE BLADE",
                                     "R3         SWAP BUCKET / BLADE",
                                     "           PARKED, ARMS DOWN, EMPTY",
                                     "L3         START A CHALLENGE",
                                     "SELECT     CAB / CHASE VIEW",
                                     "TRIANGLE   GET OUT"};
  static const char* const grader[] = {"MOTOR GRADER",
                                       "L STICK    DRIVE + STEER",
                                       "R STICK    FWD LOWER, BACK RAISE",
                                       "           LEFT / RIGHT SWING CIRCLE",
                                       "L1 / L2    TILT BLADE",
                                       "R1 / R2    WING DOWN / UP",
                                       "L3         START A CHALLENGE",
                                       "SELECT     CAB / CHASE VIEW",
                                       "TRIANGLE   GET OUT"};
  static const char* const crane[] = {"CRANE TRUCK",
                                      "L STICK    DRIVE + STEER",
                                      "R STICK    FWD LOWER, BACK RAISE BOOM",
                                      "           LEFT / RIGHT SLEW",
                                      "L1 / L2    BOOM OUT / IN",
                                      "R1 / R2    ROPE OUT / IN",
                                      "DPAD UP/DN JIB UP / DOWN",
                                      "SQUARE     HOLD: OUTRIGGERS OUT",
                                      "CIRCLE     HOLD: OUTRIGGERS IN",
                                      "CROSS      HOOK / LET GO CRATE",
                                      "SELECT     CAB / CHASE VIEW",
                                      "TRIANGLE   GET OUT"};
  switch (seat) {
    case 1: *out = car; return static_cast<int>(sizeof(car) / sizeof(car[0]));
    case 2: *out = loader; return static_cast<int>(sizeof(loader) / sizeof(loader[0]));
    case 3: *out = excav; return static_cast<int>(sizeof(excav) / sizeof(excav[0]));
    case 4: *out = dozer; return static_cast<int>(sizeof(dozer) / sizeof(dozer[0]));
    case 5: *out = adt; return static_cast<int>(sizeof(adt) / sizeof(adt[0]));
    case 6: *out = skid; return static_cast<int>(sizeof(skid) / sizeof(skid[0]));
    case 7: *out = grader; return static_cast<int>(sizeof(grader) / sizeof(grader[0]));
    case 8: *out = crane; return static_cast<int>(sizeof(crane) / sizeof(crane[0]));
    default: break;
  }
  *out = nullptr;
  return 0;
}

// Seated: the controls bubble (top left) for a while after getting in, then
// a small "START CONTROLS" tab; START pins it open or hides it. Any short
// message goes in its own bubble at the bottom, word-wrapped. On foot next
// to something you can get into, a one-line hint.
void RacerGame::drawBubbles(float dt) {
#ifndef RACER_EE_LINES
  const Color ink(255.0F, 236.0F, 214.0F);
  const Color accent(255.0F, 200.0F, 60.0F);
  const int seat = seatId();
  if (seat != ctlSeat) {
    ctlSeat = seat;
#ifdef RACER_LOADER_TEST
    ctlHold = 0.0F;  // scripted runs keep the screen as before
#else
    ctlHold = seat != 0 ? 12.0F : 0.0F;
#endif
  }
  if (ctlHold > 0.0F) {
    ctlHold -= dt;
    if (ctlHold < 0.0F) ctlHold = 0.0F;
  }
  const float mx = 14.0F, my = 12.0F;
  if (seat != 0) {
    const char* const* rows = nullptr;
    int n = seatControls(seat, &rows);
    if (n > 0 && (ctlPinned || ctlHold > 0.0F)) {
      static const char* const tail = "START      HIDE CONTROLS";
      const char* all[16];
      int k = 0;
      for (int i = 0; i < n && k < 15; i++) all[k++] = rows[i];
      all[k++] = tail;
      inkBubble(all, k, mx, my, true, ink, accent);
    } else {
#ifndef RACER_LOADER_TEST
      static const char* const tab[] = {"START  CONTROLS"};
      inkBubble(tab, 1, mx, my, false, ink, accent);
#endif
    }
  } else if (!atBench) {
    const char* hint = nullptr;
    if (nearBench()) hint = "TRIANGLE  SIT AT THE BENCH";
    else if (nearExcav()) hint = "TRIANGLE  GET IN THE EXCAVATOR";
    else if (nearDozer()) hint = "TRIANGLE  GET IN THE DOZER";
    else if (nearSkid()) hint = "TRIANGLE  GET IN THE SKID STEER";
    else if (nearGrader()) hint = "TRIANGLE  GET IN THE GRADER";
    else if (nearCrane()) hint = "TRIANGLE  GET IN THE CRANE TRUCK";
    else if (nearAdt()) hint = "TRIANGLE  GET IN THE DUMP TRUCK";
    else if (nearLoader()) hint = "TRIANGLE  GET IN THE LOADER";
    else if (nearCarDoor()) hint = "TRIANGLE  GET IN THE UTE";
    if (hint != nullptr) {
      const char* one[1] = {hint};
      inkBubble(one, 1, -1.0F, my, false, ink, accent);
    }
  }
  if (helpHold > 0.0F && helpMsg[0] != '\0') {
    // Word-wrap at 40 letters, at most 3 rows.
    static char wrap[3][44];
    const char* rowp[3];
    int nr = 0;
    int i = 0;
    while (helpMsg[i] != '\0' && nr < 3) {
      while (helpMsg[i] == ' ') i++;
      int len = 0;
      int lastSpace = -1;
      while (helpMsg[i + len] != '\0' && len < 40) {
        if (helpMsg[i + len] == ' ') lastSpace = len;
        len++;
      }
      if (helpMsg[i + len] != '\0' && helpMsg[i + len] != ' ' && lastSpace > 0) len = lastSpace;
      for (int c = 0; c < len; c++) wrap[nr][c] = helpMsg[i + c];
      wrap[nr][len] = '\0';
      if (len > 0) {
        rowp[nr] = wrap[nr];
        nr++;
      }
      i += len;
      if (len == 0) break;
    }
    if (nr > 0) inkBubble(rowp, nr, -1.0F, -my - 4.0F, false, accent, accent);
  }
#else
  (void)dt;
#endif
}

void RacerGame::drawMinimap() {
#ifndef RACER_EE_LINES
  if (!mapVisible || atBench) return;
  Hud::Blip blips[128];
  int n = 0;
  for (int i = 0; i < Hud::kPlaceCount && n < 128; i++) blips[n++] = Hud::kPlaces[i];
#ifdef RACER_WAX_BENCH
  if (n < 128) {
    blips[n].x = benchPos.x;
    blips[n].z = benchPos.z;
    blips[n].kind = Hud::BlipBench;
    n++;
  }
#endif
  Landmarks::Mark marks[96];
  int mn = Landmarks::fillMarks(marks, 96);
  for (int i = 0; i < mn && n < 128; i++) {
    blips[n].x = marks[i].x;
    blips[n].z = marks[i].z;
    if (marks[i].kind == Landmarks::MarkCabin) blips[n].kind = Hud::BlipCabin;
    else if (marks[i].kind == Landmarks::MarkBridge) blips[n].kind = Hud::BlipBridge;
    else if (marks[i].kind == Landmarks::MarkLake) blips[n].kind = Hud::BlipLake;
    else if (marks[i].kind == Landmarks::MarkRamp) blips[n].kind = Hud::BlipRamp;
    else blips[n].kind = Hud::BlipPole;
    n++;
  }
  auto addMachine = [&](float x, float z) {
    if (n >= 128) return;
    blips[n].x = x;
    blips[n].z = z;
    blips[n].kind = Hud::BlipMachine;
    n++;
  };
  if (!inCar) addMachine(carPos.x, carPos.z);
  if (!inLoader) addMachine(loader.joint.x, loader.joint.z);
  if (!inExcav) addMachine(excav.x, excav.z);
  if (!inDozer) addMachine(dozer.x, dozer.z);
  if (!inSkid) addMachine(skid.x, skid.z);
  if (!inGrader) addMachine(grader.x, grader.z);
  if (!inCrane) addMachine(crane.x, crane.z);
  if (!inAdt) addMachine(adt.cx, adt.cz);

  float px = playerPos.x;
  float pz = playerPos.z;
  float heading = playerYaw;
  if (inCar) {
    px = carPos.x;
    pz = carPos.z;
    heading = carYaw;
  } else if (inLoader) {
    px = loader.joint.x;
    pz = loader.joint.z;
    heading = loader.yawR;
  } else if (inExcav) {
    px = excav.x;
    pz = excav.z;
    heading = excav.yaw;
  } else if (inDozer) {
    px = dozer.x;
    pz = dozer.z;
    heading = dozer.yaw;
  } else if (inSkid) {
    px = skid.x;
    pz = skid.z;
    heading = skid.yaw;
  } else if (inGrader) {
    px = grader.x;
    pz = grader.z;
    heading = grader.yaw;
  } else if (inCrane) {
    px = crane.x;
    pz = crane.z;
    heading = crane.yaw;
  } else if (inAdt) {
    px = adt.cx;
    pz = adt.cz;
    heading = adt.yawC;
  }
  addRaceBlips(blips, &n, 128);
  const auto& rs = engine->renderer.core.getSettings();
  Hud::drawMinimap(px, pz, heading, blips, n, rs.getWidth(), rs.getHeight());
#else
  (void)0;
#endif
}

void RacerGame::mapActor(float* x, float* z, float* heading) const {
  *x = playerPos.x;
  *z = playerPos.z;
  *heading = playerYaw;
  if (inCar) {
    *x = carPos.x;
    *z = carPos.z;
    *heading = carYaw;
  } else if (inLoader) {
    *x = loader.joint.x;
    *z = loader.joint.z;
    *heading = loader.yawR;
  } else if (inExcav) {
    *x = excav.x;
    *z = excav.z;
    *heading = excav.yaw;
  } else if (inDozer) {
    *x = dozer.x;
    *z = dozer.z;
    *heading = dozer.yaw;
  } else if (inSkid) {
    *x = skid.x;
    *z = skid.z;
    *heading = skid.yaw;
  } else if (inGrader) {
    *x = grader.x;
    *z = grader.z;
    *heading = grader.yaw;
  } else if (inCrane) {
    *x = crane.x;
    *z = crane.z;
    *heading = crane.yaw;
  } else if (inAdt) {
    *x = adt.cx;
    *z = adt.cz;
    *heading = adt.yawC;
  }
}

void RacerGame::fastTravel(int dest) {
  // Foot and the ute can stand on the bridge deck and the lake ice.
  // Machines seat on the terrain, so they land on the approach or the shore.
  const bool seated = inCar || inLoader || inExcav || inDozer || inAdt || inSkid ||
                      inGrader || inCrane;
  float x = 0.0F;
  float z = -20.0F;
  if (dest == 1) {
    x = -151.0F;
    z = 156.0F;
  } else if (dest == 2) {
    x = -100.0F;
    z = seated && !inCar ? -110.0F : -86.0F;
  } else if (dest == 3) {
    // Mirror Lake ice. Machines land on the south shore, off the ice sheet.
    x = -360.0F;
    z = seated && !inCar ? 125.0F : 260.0F;
  } else if (dest == 4) {
    // Just north of the start gate, facing south through it.
    x = 8.0F;
    z = -40.0F;
  } else if (seated) {
    x = 4.0F;
    z = -6.0F;
  }

  if (inCar) {
    carPos.x = x;
    carPos.z = z;
    clampToWorld(&carPos);
    Landmarks::block(&carPos.x, &carPos.z, 2.15F);
    carPos.y = Landmarks::rideY(carPos.x, carPos.z) + kWheelRadius + kStrut -
               kDesignSag;
    carSpeed = 0.0F;
    carVelY = 0.0F;
    carSlideFwd = 0.0F;
    carSlideLat = 0.0F;
    carPitch = 0.0F;
    carRoll = 0.0F;
    pitchVel = 0.0F;
    rollVel = 0.0F;
    if (dest == 4) carYaw = 3.14159265F;
    Buggy::reset(&buggy, carPos.x, carPos.y, carPos.z, carYaw);
    quietBuggyTravel();
    playerPos = carPos;
  } else if (inLoader) {
    loader.warp(x, z, loader.yawR);
    playerPos.x = loader.joint.x;
    playerPos.z = loader.joint.z;
    playerPos.y = loader.joint.y;
  } else if (inExcav) {
    excav.warp(x, z, excav.yaw);
    playerPos.x = excav.x;
    playerPos.z = excav.z;
    playerPos.y = excav.baseY;
  } else if (inDozer) {
    dozer.warp(x, z, dozer.yaw);
    playerPos.x = dozer.x;
    playerPos.z = dozer.z;
    playerPos.y = dozer.baseY;
  } else if (inSkid) {
    skid.warp(x, z, skid.yaw);
    playerPos.x = skid.x;
    playerPos.z = skid.z;
    playerPos.y = skid.baseY;
  } else if (inGrader) {
    grader.warp(x, z, grader.yaw);
    playerPos.x = grader.x;
    playerPos.z = grader.z;
    playerPos.y = grader.baseY;
  } else if (inCrane) {
    crane.warp(x, z, crane.yaw);
    playerPos.x = crane.x;
    playerPos.z = crane.z;
    playerPos.y = crane.baseY;
  } else if (inAdt) {
    adt.warp(x, z, adt.yawC);
    playerPos.x = adt.cx;
    playerPos.z = adt.cz;
    playerPos.y = adt.bodyY;
  } else {
    playerPos.x = x;
    playerPos.z = z;
    clampToWorld(&playerPos);
    Landmarks::block(&playerPos.x, &playerPos.z, 0.55F);
    playerPos.y = Landmarks::rideY(playerPos.x, playerPos.z);
    playerVelY = 0.0F;
  }
  serviceTerrain();
}

void RacerGame::drawFullMap() {
#ifndef RACER_EE_LINES
  if (!fullMapOpen || atBench) return;
  Hud::Blip blips[128];
  int n = 0;
  for (int i = 0; i < Hud::kPlaceCount && n < 128; i++) blips[n++] = Hud::kPlaces[i];
#ifdef RACER_WAX_BENCH
  if (n < 128) {
    blips[n].x = benchPos.x;
    blips[n].z = benchPos.z;
    blips[n].kind = Hud::BlipBench;
    n++;
  }
#endif
  Landmarks::Mark marks[96];
  int mn = Landmarks::fillMarks(marks, 96);
  float trailX[32];
  float trailZ[32];
  int trailN = Landmarks::fillTrail(trailX, trailZ, 32);
  for (int i = 0; i < mn && n < 128; i++) {
    blips[n].x = marks[i].x;
    blips[n].z = marks[i].z;
    if (marks[i].kind == Landmarks::MarkCabin) blips[n].kind = Hud::BlipCabin;
    else if (marks[i].kind == Landmarks::MarkBridge) blips[n].kind = Hud::BlipBridge;
    else if (marks[i].kind == Landmarks::MarkLake) blips[n].kind = Hud::BlipLake;
    else if (marks[i].kind == Landmarks::MarkRamp) blips[n].kind = Hud::BlipRamp;
    else blips[n].kind = Hud::BlipPole;
    n++;
  }
  auto addMachine = [&](float x, float z) {
    if (n >= 128) return;
    blips[n].x = x;
    blips[n].z = z;
    blips[n].kind = Hud::BlipMachine;
    n++;
  };
  if (!inCar) addMachine(carPos.x, carPos.z);
  if (!inLoader) addMachine(loader.joint.x, loader.joint.z);
  if (!inExcav) addMachine(excav.x, excav.z);
  if (!inDozer) addMachine(dozer.x, dozer.z);
  if (!inSkid) addMachine(skid.x, skid.z);
  if (!inGrader) addMachine(grader.x, grader.z);
  if (!inCrane) addMachine(crane.x, crane.z);
  if (!inAdt) addMachine(adt.cx, adt.cz);
  addRaceBlips(blips, &n, 128);

  float px, pz, heading;
  mapActor(&px, &pz, &heading);
  const auto& rs = engine->renderer.core.getSettings();
  Hud::drawFullMap(px, pz, heading, blips, n, trailX, trailZ, trailN, fullMapPick,
                   rs.getWidth(), rs.getHeight());

  const Color ink(236.0F, 230.0F, 210.0F);
  const Color hot(255.0F, 220.0F, 110.0F);
  float sx, sy;
  Hud::fullMapToScreen(-151.0F, 174.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("CABINS", sx + 6.0F, sy - 4.0F, ink);
  Hud::fullMapToScreen(-100.0F, -86.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("BRIDGE", sx + 6.0F, sy - 10.0F, ink);
  Hud::fullMapToScreen(-360.0F, 260.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("LAKE", sx + 6.0F, sy - 4.0F, ink);
  Hud::fullMapToScreen(560.0F, -560.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("TARN", sx + 6.0F, sy - 4.0F, ink);
  Hud::fullMapToScreen(0.0F, -12.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("YARD", sx + 6.0F, sy - 4.0F, ink);
  Hud::fullMapToScreen(360.0F, 440.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("SUMMIT", sx + 6.0F, sy - 4.0F, ink);
  Hud::fullMapToScreen(68.0F, -78.0F, rs.getWidth(), rs.getHeight(), &sx, &sy);
  inkText("RAMPS", sx + 6.0F, sy - 4.0F, ink);

  float side = rs.getHeight() - 36.0F;
  if (side > rs.getWidth() - 168.0F) side = rs.getWidth() - 168.0F;
  const float y0 = (rs.getHeight() - side) * 0.5F;
  const float listX = 14.0F + side + 10.0F;
  inkText("FULL MAP", listX + 8.0F, y0 + 8.0F, hot);
  inkText("YARD", listX + 10.0F, y0 + 28.0F, fullMapPick == 0 ? hot : ink);
  inkText("VILLAGE", listX + 10.0F, y0 + 44.0F, fullMapPick == 1 ? hot : ink);
  inkText("BRIDGE", listX + 10.0F, y0 + 60.0F, fullMapPick == 2 ? hot : ink);
  inkText("LAKE", listX + 10.0F, y0 + 76.0F, fullMapPick == 3 ? hot : ink);
  inkText("RACE", listX + 10.0F, y0 + 92.0F, fullMapPick == 4 ? hot : ink);
  inkText("UP DOWN PICK", listX + 8.0F, y0 + 116.0F, ink);
  inkText("CROSS TRAVEL", listX + 8.0F, y0 + 128.0F, ink);
  inkText("TRIANGLE CLOSE", listX + 8.0F, y0 + 140.0F, ink);
  inkText("RIGHT HIDES", listX + 8.0F, y0 + 152.0F, ink);
#else
  (void)0;
#endif
}

void RacerGame::addRaceBlips(Hud::Blip* blips, int* n, int cap) {
  if (blips == nullptr || n == nullptr) return;
  for (int i = 0; i < Race::gateCount() && *n < cap; i++) {
    const Race::Gate& g = Race::gate(i);
    blips[*n].x = g.x;
    blips[*n].z = g.z;
    blips[*n].kind = Hud::BlipGate;
    (*n)++;
  }
}

#ifdef RACER_TEST_AUTODRIVE
void RacerGame::autoDrive(float dt, float* lx, bool* gas, bool* brake) {
  if (adDone) {
    *lx = 0.0F;
    *gas = false;
    *brake = true;
    return;
  }
  // Follow graded trail waypoints between checkpoints so autodrive stays on
  // the road (clear of off-road pines and bridge side rails).
  struct AdWp { float x, z; int gate; };
  static const AdWp kRoute[] = {
      {   8.0F,  -56.0F, 0 },   // start gate
      {  44.0F, -210.0F, 1 },   // spur mid
      {  70.0F, -255.0F, 1 },   // cp 1
      { 138.0F, -328.0F, 2 },   // spur south (high ground, clear of ravine)
      { 158.0F, -368.0F, 2 },   // Timber Valley bridge west entry
      { 208.0F, -368.0F, 2 },   // Timber Valley bridge east exit
      { 220.0F, -370.0F, 2 },   // cp 2
      { 350.0F, -325.0F, 3 },   // forest still spot (clear of pole at -330)
      { 480.0F, -280.0F, 3 },   // cp 3
      { 558.0F, -155.0F, 4 },   // east climb mid (clear of pole at 545,-155)
      { 600.0F,  -20.0F, 4 },   // cp 4
      { 572.0F,  115.0F, 5 },   // east ridge (clear of shoulder pine at 595,75)
      { 544.0F,  250.0F, 5 },   // east switchback
      { 448.0F,  354.0F, 5 },   // summit approach (clear of rock/tree at 459,345)
      { 368.0F,  422.0F, 5 },   // summit still spot (clear of beacon at 360,440)
      { 348.0F,  448.0F, 5 },   // cp 5
      { 325.0F,  438.0F, 6 },   // summit exit (clear of rock/pine at 335,456)
      { 265.0F,  471.0F, 6 },   // ridge mid
      { 160.0F,  490.0F, 6 },   // cp 6
      {  20.0F,  507.0F, 7 },   // north pass east
      {-120.0F,  515.0F, 7 },   // north pass
      {-240.0F,  475.0F, 7 },   // north pass west
      {-360.0F,  420.0F, 7 },   // cp 7
      {-439.0F,  345.0F, 8 },   // west rim approach
      {-500.0F,  250.0F, 8 },   // cp 8
      {-360.0F,  255.0F, 9 },   // Mirror Lake ice crossing (triggers lake still)
      {-262.0F,  202.0F, 9 },   // Mirror Lake south-of-pier shore exit (clear of pier posts at -262,228)
      {-235.0F,  215.0F, 9 },   // cp 9
      {-186.0F,  193.0F, 10 },  // cabin approach
      {-145.0F,  165.0F, 10 },  // cp 10
      { -95.0F,   95.0F, 0 },   // return south
      { -35.0F,   48.0F, 0 },   // yard west
      {  -4.0F,  -16.0F, 0 },   // finish line-up (north of gate 0)
      {   8.0F,  -56.0F, 0 },   // finish gate
  };
  constexpr int kRouteN = static_cast<int>(sizeof(kRoute) / sizeof(kRoute[0]));
  static int sWp = 0;
  if (!Race::racing()) {
    sWp = 0;
  } else {
    int wantGate = Race::nextIndex();
    // Advance past waypoints belonging to already-cleared gates or reached spots.
    while (sWp + 1 < kRouteN) {
      if (kRoute[sWp].gate != wantGate) {
        // Keep advancing only if sWp is behind wantGate (finish is gate 0 at end).
        int g0 = kRoute[sWp].gate;
        if (wantGate == 0 && g0 != 0) { sWp++; continue; }
        if (wantGate > 0 && g0 > 0 && g0 < wantGate) { sWp++; continue; }
        if (wantGate > 0 && sWp == 0) { sWp++; continue; }
      }
      float wx = kRoute[sWp].x - carPos.x;
      float wz = kRoute[sWp].z - carPos.z;
      bool isGateCenter = (sWp + 1 < kRouteN && kRoute[sWp + 1].gate != kRoute[sWp].gate);
      if (!isGateCenter && wx * wx + wz * wz < 22.0F * 22.0F) {
        sWp++;
        continue;
      }
      break;
    }
  }
  const float gx = kRoute[sWp].x;
  const float gz = kRoute[sWp].z;
  struct { float x, z; } g = {gx, gz};
  float dx = g.x - carPos.x;
  float dz = g.z - carPos.z;
  float dist = sqrtf(dx * dx + dz * dz);
  // Pure pursuit: a lookahead point on the line to that checkpoint.
  float ld = 14.0F + fabsf(carSpeed) * 0.45F;
  if (ld < 12.0F) ld = 12.0F;
  if (ld > 26.0F) ld = 26.0F;
  float tx = g.x;
  float tz = g.z;
  if (dist > ld && dist > 0.05F) {
    tx = carPos.x + dx * (ld / dist);
    tz = carPos.z + dz * (ld / dist);
  }
  float want = atan2f(tx - carPos.x, tz - carPos.z);
  float err = want - carYaw;
  while (err > 3.14159265F) err -= 6.2831853F;
  while (err < -3.14159265F) err += 6.2831853F;
  // Positive heading error is to the right; stick right decreases yaw.
  float steer = -2.4F * err;
  if (steer > 1.0F) steer = 1.0F;
  if (steer < -1.0F) steer = -1.0F;
  *lx = steer;

  float turn = fabsf(err);
  float target = 24.0F;
  if (turn > 0.28F) target = 16.0F;
  if (turn > 0.65F) target = 9.5F;
  if (turn > 1.05F) target = 5.0F;
  if (dist < 28.0F && turn > 0.15F) target = 9.0F;
  *gas = carSpeed < target;
  *brake = carSpeed > target + 1.8F;

  // Wedged on a solid: back out with full lock, then pull away at an angle.
  if (adRecoverT > 0.0F) {
    adRecoverT -= dt;
    if (adRecoverT > 0.65F) {
      *gas = false;
      *brake = true;
      *lx = adRecoverDir;
    } else {
      *gas = true;
      *brake = false;
      *lx = -adRecoverDir;
    }
    return;
  }
  if (fabsf(carSpeed) < 0.75F) adStuck += dt;
  else adStuck = 0.0F;
  if (adStuck > 1.2F) {
    adStuck = 0.0F;
    adRecoverT = 2.25F;
    adRecoverDir = -adRecoverDir;
    *gas = false;
    *brake = true;
    *lx = adRecoverDir;
  }
}

void RacerGame::autoDriveLog(float frameDt) {
  if (frameDt < 0.0005F) frameDt = 0.0005F;
  adClock += frameDt;
  if (frameDt < adMinDt) adMinDt = frameDt;
  if (frameDt > adMaxDt) adMaxDt = frameDt;
  adSumDt += frameDt;
  adFrames++;
  if (frameDt < adAllMin) adAllMin = frameDt;
  if (frameDt > adAllMax) adAllMax = frameDt;
  adAllSum += frameDt;
  adAllFrames++;

  bool racing = Race::racing();
  bool lapDone = adWasRacing && !racing;
  adWasRacing = racing;
  bool timeout = adClock >= 220.0F;
  adLogT += frameDt;
  if (!adDone && adLogT >= 2.0F && adFrames > 0) {
    adLogT -= 2.0F;
    float avg = adSumDt / static_cast<float>(adFrames);
    int quads = ground.lastRingQuads() + ground.lastOuterQuads();
    printf("AUTODRIVE t=%.1f ft_ms min=%.2f avg=%.2f max=%.2f fps min=%.1f avg=%.1f max=%.1f "
           "pos=%.1f,%.1f,%.1f spd=%.2f cp=%d colliders=%d props=%d quads=%d\n",
           adClock, adMinDt * 1000.0F, avg * 1000.0F, adMaxDt * 1000.0F,
           1.0F / adMaxDt, 1.0F / avg, 1.0F / adMinDt, carPos.x, carPos.y,
           carPos.z, carSpeed / Terrain::kUnitsPerMetre, Race::nextIndex(),
           BuggyHit::count(), Landmarks::lastDrawnProps(), quads);
    fflush(stdout);
    adMinDt = 1.0F;
    adMaxDt = 0.0F;
    adSumDt = 0.0F;
    adFrames = 0;
  }
  if (!adDone && (lapDone || timeout) && adAllFrames > 0) {
    adDone = true;
    float avg = adAllSum / static_cast<float>(adAllFrames);
    printf("AUTODRIVE SUMMARY %s t=%.1f lap=%.2f best=%.2f ft_ms min=%.2f avg=%.2f max=%.2f "
           "fps min=%.1f avg=%.1f max=%.1f pos=%.1f,%.1f cp=%d colliders=%d props=%d quads=%d\n",
           lapDone ? "lap" : "timeout", adClock, Race::lapTime(), Race::bestLap(),
           adAllMin * 1000.0F, avg * 1000.0F, adAllMax * 1000.0F, 1.0F / adAllMax,
           1.0F / avg, 1.0F / adAllMin, carPos.x, carPos.z, Race::nextIndex(),
           BuggyHit::count(), Landmarks::lastDrawnProps(),
           ground.lastRingQuads() + ground.lastOuterQuads());
    fflush(stdout);
  }
}
#endif

#ifdef RACER_TEST_STILLS
void RacerGame::noteStills() {
  stillHideHud = false;
  if (!inCar) return;
  struct Spot {
    const char* name;
    float x, z, r;
    unsigned bit;
  };
  const Spot spots[4] = {
      {"start", 8.0F, -56.0F, 14.0F, 1u},
      {"forest", 350.0F, -325.0F, 42.0F, 2u},
      {"lake", -360.0F, 260.0F, 55.0F, 4u},
      {"summit", 360.0F, 440.0F, 28.0F, 8u},
  };
  for (int i = 0; i < 4; i++) {
    if (stillDone & spots[i].bit) continue;
    float dx = carPos.x - spots[i].x;
    float dz = carPos.z - spots[i].z;
    if (dx * dx + dz * dz > spots[i].r * spots[i].r) continue;
    stillDone |= spots[i].bit;
    stillHideHud = true;
    printf("STILL %s frame hud hidden pos=%.1f,%.1f\n", spots[i].name, carPos.x,
           carPos.z);
    fflush(stdout);
    break;
  }
}
#endif

void RacerGame::drawRaceHud() {
#ifndef RACER_EE_LINES
  if (atBench || fullMapOpen) return;
  auto putTime = [](char* out, float t) {
    if (t < 0.0F) t = 0.0F;
    int tenths = static_cast<int>(t * 10.0F + 0.5F);
    int tenth = tenths % 10;
    int sec = (tenths / 10) % 60;
    int mn = tenths / 600;
    if (mn > 9) mn = 9;
    out[0] = static_cast<char>('0' + mn);
    out[1] = ':';
    out[2] = static_cast<char>('0' + sec / 10);
    out[3] = static_cast<char>('0' + sec % 10);
    out[4] = '.';
    out[5] = static_cast<char>('0' + tenth);
    out[6] = '\0';
  };
  char line[20];
  const Color ink(236.0F, 230.0F, 210.0F);
  const Color hot(255.0F, 220.0F, 110.0F);
  if (Race::racing()) {
    line[0] = 'L';
    line[1] = 'A';
    line[2] = 'P';
    line[3] = ' ';
    putTime(line + 4, Race::lapTime());
    inkText(line, 12.0F, 12.0F, hot);
  } else {
    inkText("RACE GATE", 12.0F, 12.0F, ink);
  }
  if (Race::bestLap() >= 0.0F) {
    line[0] = 'B';
    line[1] = 'E';
    line[2] = 'S';
    line[3] = 'T';
    line[4] = ' ';
    putTime(line + 5, Race::bestLap());
    inkText(line, 12.0F, 24.0F, ink);
  }
  if (Race::haveSplit()) {
    float d = Race::lastSplitDelta();
    line[0] = d < 0.0F ? '-' : '+';
    putTime(line + 1, fabsf(d));
    inkText(line, 12.0F, 36.0F, d < 0.0F ? Color(120.0F, 230.0F, 140.0F) : hot);
  }
  if (inCar) {
    const int ni = Race::racing() ? Race::nextIndex() : 0;
    const Race::Gate& g = Race::gate(ni);
    float dx = g.x - carPos.x;
    float dz = g.z - carPos.z;
    float distM = sqrtf(dx * dx + dz * dz) / Terrain::kUnitsPerMetre;
    int metres = static_cast<int>(distM + 0.5F);
    if (metres > 9999) metres = 9999;
    char dist[16];
    dist[0] = 'C';
    dist[1] = 'P';
    dist[2] = ' ';
    int cp = Race::racing() ? ni : 0;
    dist[3] = static_cast<char>('0' + (cp / 10));
    dist[4] = static_cast<char>('0' + (cp % 10));
    dist[5] = ' ';
    int n = 6;
    if (metres >= 1000) dist[n++] = static_cast<char>('0' + (metres / 1000) % 10);
    if (metres >= 100) dist[n++] = static_cast<char>('0' + (metres / 100) % 10);
    if (metres >= 10) dist[n++] = static_cast<char>('0' + (metres / 10) % 10);
    dist[n++] = static_cast<char>('0' + metres % 10);
    dist[n++] = 'M';
    dist[n] = '\0';
    inkText(dist, 12.0F, 48.0F, ink);

    // Next-gate arrow, heading-up: forward is screen up.
    float sy = sinf(carYaw);
    float cy = cosf(carYaw);
    float right = dx * cy - dz * sy;
    float fwd = dx * sy + dz * cy;
    float len = sqrtf(right * right + fwd * fwd);
    if (len > 0.01F) {
      right /= len;
      fwd /= len;
    }
    const float ax = 78.0F;
    const float ay = 78.0F;
    const float tx = ax + right * 12.0F;
    const float ty = ay - fwd * 12.0F;
    const Color arrow(255.0F, 210.0F, 80.0F);
    Lines::pushScreen(ax, ay, tx, ty, arrow);
    Lines::pushScreen(tx, ty, tx - right * 4.0F - fwd * 3.0F, ty + fwd * 4.0F - right * 3.0F,
                      arrow);
    Lines::pushScreen(tx, ty, tx - right * 4.0F + fwd * 3.0F, ty + fwd * 4.0F + right * 3.0F,
                      arrow);
  }
#else
  (void)0;
#endif
}

void RacerGame::drawHelp(float dt) {
  // In the car only the short message bar shows (e.g. the sway bar toggle).
  bool msgUp = helpHold > 0.0F && helpMsg[0] != '\0';
#ifndef RACER_EE_LINES
  // M14: away from the bench everything is a small bubble.
  if (!atBench) {
    drawBubbles(dt);
    return;
  }
#endif
  bool seated = inCar || inLoader || inExcav || inDozer || inAdt || inSkid || inGrader || inCrane;
  if ((seated && !msgUp) || (!seated && !atBench && !nearBench() && !msgUp)) {
    return;
  }

  // The card is laid out on a plane 13 units out so the old clipper would
  // keep it. The default path turns those strokes into screen pixels and
  // draws them after the z-tested world, so a hill cannot cover the text.
  // RACER_EE_LINES still submits the plane.
  const float dist = 13.0F;
  float fov = engine->renderer.core.renderer3D.getFov();
  const auto& rs = engine->renderer.core.getSettings();
  float screenW = rs.getWidth();   // 512 in Tyra's default settings
  float screenH = rs.getHeight();  // 448
  float halfH = dist * tanf(fov * 0.008726646F);
  float halfW = halfH * (screenW / screenH);
  // World units per screen pixel on the plane `dist` in front of the camera.
  float px = halfH / (screenH * 0.5F);

  // Same basis as Tyra's lookAt. Screen right is worldUp x back.
  Vec4 back = camPos - camLook;
  if (back.length() < 0.001F) return;
  back.normalize();
  Vec4 right = Vec4(0.0F, 1.0F, 0.0F).cross(back);
  if (right.length() < 0.001F) return;
  right.normalize();
  Vec4 up = back.cross(right);
  up.normalize();
  Vec4 plane = camPos - back * dist;
  auto stroke = [&](const Vec4& a, const Vec4& b, const Color& col) {
#ifdef RACER_EE_LINES
    line(a, b, col);
#else
    auto pxOf = [&](const Vec4& p, float* sx, float* sy) {
      float dx = p.x - plane.x;
      float dy = p.y - plane.y;
      float dz = p.z - plane.z;
      float wx = dx * right.x + dy * right.y + dz * right.z;
      float wy = dx * up.x + dy * up.y + dz * up.z;
      *sx = screenW * 0.5F + wx / px;
      *sy = screenH * 0.5F - wy / px;
    };
    float x0, y0, x1, y1;
    pxOf(a, &x0, &y0);
    pxOf(b, &x1, &y1);
    Lines::pushScreen(x0, y0, x1, y1, col);
#endif
  };

  Color inkc(255.0F, 236.0F, 214.0F);
  auto paint = [&](const char* s, Vec4 pen, float advance, float cell) {
    int len = textLen(s);
    for (int i = 0; i < len; i++) {
      unsigned char rows[7];
      glyphRows(s[i], rows);
      Vec4 glyph = pen + right * (advance * static_cast<float>(i));
      glyph.w = 1.0F;
      for (int row = 0; row < 7; row++) {
        unsigned char bits = rows[row];
        int col = 0;
        while (col < 5) {
          if ((bits & static_cast<unsigned char>(0x10 >> col)) == 0) {
            col++;
            continue;
          }
          int run = col;
          while (run < 5 &&
                 (bits & static_cast<unsigned char>(0x10 >> run)) != 0) {
            run++;
          }
          float x0 = cell * static_cast<float>(col);
          float x1 = cell * static_cast<float>(run);
          if (x1 - x0 < cell * 0.85F) x1 = x0 + cell * 0.85F;
          float y = -cell * static_cast<float>(row);
          Vec4 a = glyph + right * x0 + up * y;
          Vec4 b = glyph + right * x1 + up * y;
          a.w = 1.0F;
          b.w = 1.0F;
          stroke(a, b, inkc);
          col = run;
        }
      }
    }
  };

  // A bar is a solid dark backing with cream rules above and below, anchored
  // to the top or bottom edge of the screen with a small margin.
  struct Bar {
    Vec4 mid;
    float halfW;
    float halfH;
    float advance;
    float cell;
    float pitch;
    float firstRowY;  // pen height of row 0, relative to mid
  };
  const float marginPx = 8.0F;
  auto makeBar = [&](int rows, float barHalfW, float advance, float cell,
                     bool atTop) {
    Bar b;
    b.halfW = barHalfW;
    b.advance = advance;
    b.cell = cell;
    b.pitch = cell * 10.0F;
    // Text spans from the top of the first glyph to the bottom of the last one
    // (glyph rows sit at 0..6 cells; lines are drawn ~1px thicker downward),
    // with equal padding above and below.
    float textH = b.pitch * static_cast<float>(rows - 1) + cell * 6.0F + px;
    b.halfH = textH * 0.5F + cell * 2.5F;
    b.firstRowY = textH * 0.5F;
    float yCenter = atTop ? halfH - marginPx * px - b.halfH
                          : -halfH + marginPx * px + b.halfH;
    b.mid = camPos - back * dist + up * yCenter;
    b.mid.w = 1.0F;
    return b;
  };
  auto rowY = [&](const Bar& b, int row) {
    return b.firstRowY - b.pitch * static_cast<float>(row);
  };
  auto textW = [&](const char* s, float advance, float cell) {
    int n = textLen(s);
    if (n <= 0) return 0.0F;
    return advance * static_cast<float>(n - 1) + cell * 5.0F;
  };
  auto center = [&](const Bar& b, const char* s, int row) {
    Vec4 pen = b.mid - right * (textW(s, b.advance, b.cell) * 0.5F) +
               up * rowY(b, row);
    pen.w = 1.0F;
    paint(s, pen, b.advance, b.cell);
  };
  Color band(42.0F, 20.0F, 58.0F);
  auto backing = [&](const Bar& b) {
    // Solid: one line per screen scanline across the bar height.
    int bandRows = static_cast<int>(b.halfH * 2.0F / px) + 1;
    if (bandRows < 1) bandRows = 1;
    if (bandRows > 256) bandRows = 256;
    float bandStep = (b.halfH * 2.0F) / static_cast<float>(bandRows);
    for (int i = 0; i <= bandRows; i++) {
      float y = -b.halfH + bandStep * static_cast<float>(i);
      Vec4 l = b.mid - right * b.halfW + up * y;
      Vec4 r = b.mid + right * b.halfW + up * y;
      l.w = 1.0F;
      r.w = 1.0F;
      stroke(l, r, band);
    }
  };
  auto rules = [&](const Bar& b) {
    Vec4 topA = b.mid - right * b.halfW + up * b.halfH;
    Vec4 topB = b.mid + right * b.halfW + up * b.halfH;
    Vec4 botA = b.mid - right * b.halfW - up * b.halfH;
    Vec4 botB = b.mid + right * b.halfW - up * b.halfH;
    topA.w = 1.0F;
    topB.w = 1.0F;
    botA.w = 1.0F;
    botB.w = 1.0F;
    stroke(topA, topB, inkc);
    stroke(botA, botB, inkc);
  };

  bool sheet = atBench && helpVisible;
  bool flash = msgUp;
  // The big sheet's type size; the wax bar uses it too so they match.
  float sheetHalfW = halfW * 0.92F;
  float sheetAdvance = (sheetHalfW - 0.2F) / 18.0F;
  float sheetCell = sheetAdvance * 0.16F;

  // Top: the help sheet, or a one-line message bar.
  if (atBench && serviceMode) {
    // M10 service table: the machine's parts, the selected one marked.
    char rowsTxt[6][28];
    int nRows = serviceRows(rowsTxt);
    Bar b = makeBar(nRows + (flash ? 1 : 0), sheetHalfW, sheetAdvance, sheetCell, true);
    backing(b);
    int row = 0;
    if (flash) center(b, helpMsg, row++);
    for (int i = 0; i < nRows; i++) {
      Vec4 pen = b.mid - right * (b.halfW - 0.15F) + up * rowY(b, row++);
      pen.w = 1.0F;
      paint(rowsTxt[i], pen, b.advance, b.cell);
    }
    rules(b);
  } else if (sheet) {
    const char* lefts[4] = {"LEFT STICK CURSOR", "HOLD SQUARE TRACE",
                            "CIRCLE COPIES 2", "L1 PUTS BACK"};
    const char* rights[4] = {"RIGHT STICK ORBITS", "DPAD UP DOWN ARM",
                             "LEFT RIGHT WIDTH", "TRIANGLE EXITS"};
    Bar b = makeBar(5 + (flash ? 1 : 0), sheetHalfW, sheetAdvance, sheetCell,
                    true);
    backing(b);
    int row = 0;
    if (flash) center(b, helpMsg, row++);
    for (int i = 0; i < 4; i++) {
      float y = rowY(b, row);
      Vec4 leftPen = b.mid - right * (b.halfW - 0.15F) + up * y;
      Vec4 rightPen = b.mid + right * 0.18F + up * y;
      leftPen.w = 1.0F;
      rightPen.w = 1.0F;
      paint(lefts[i], leftPen, b.advance, b.cell);
      paint(rights[i], rightPen, b.advance, b.cell);
      row++;
    }
    center(b, "START CLOSES HELP", row);
    rules(b);
  } else if (!atBench || flash) {
    float msgHalfW = halfW * 0.72F;
    float msgAdvance = (msgHalfW * 2.0F * 0.9F) / 20.0F;
    Bar b = makeBar(1, msgHalfW, msgAdvance, msgAdvance * 0.15F, true);
    backing(b);
    center(b, flash ? helpMsg : "TRIANGLE ENTERS", 0);
    rules(b);
  }

  // Bottom: the wax count, always shown while seated at the bench.
  if (atBench) {
    char waxPage[8];
    int w = static_cast<int>(wax + 0.01F);
    if (w < 0) w = 0;
    if (w > 99) w = 99;
    waxPage[0] = 'W';
    waxPage[1] = 'A';
    waxPage[2] = 'X';
    waxPage[3] = ' ';
    int waxN = 4;
    if (w >= 10) waxPage[waxN++] = static_cast<char>('0' + (w / 10));
    waxPage[waxN++] = static_cast<char>('0' + (w % 10));
    waxPage[waxN] = '\0';
    // Fixed width (sized for "WAX 00") so the bar does not jump as wax changes.
    float waxHalfW = textW("WAX 00", sheetAdvance, sheetCell) * 0.5F +
                     sheetAdvance * 1.5F;
    Bar b = makeBar(1, waxHalfW, sheetAdvance, sheetCell, false);
    backing(b);
    center(b, waxPage, 0);
    rules(b);
  }
  (void)dt;
}

// Terrain streaming: finish the chunk being filled, bring back evicted
// edits near whoever is active. Once per presented frame.
void RacerGame::serviceTerrain() {
  const Vec4& f = inCrane ? crane.origin : inGrader ? grader.origin : inSkid ? skid.origin : inAdt ? adt.joint : (inDozer ? dozer.origin : (inExcav ? excav.origin : (inLoader ? loader.joint : (inCar ? carPos : playerPos))));
  TCOST(0);
  Terrain::service(f.x, f.z, 10.0F);
  TCOST(2);
}

#ifdef RACER_LOADER_TEST
// F1: terrain + active machine state, printed beside every MASS line. The
// report frame is already excluded from the frame timing.
void RacerGame::testHashReport(const char* tag) {
  const Vec4& f = inSkid ? skid.origin : inAdt ? adt.joint : (inDozer ? dozer.origin : (inExcav ? excav.origin : (inLoader ? loader.joint : playerPos)));
  unsigned int m = 2166136261u;
  float v[4] = {f.x, f.y, f.z, loader.lift};
  for (int i = 0; i < 4; i++) {
    unsigned int b;
    memcpy(&b, &v[i], 4);
    m = (m ^ b) * 16777619u;
  }
  printf("HASH %s t=%.2f terrain=%08x machine=%08x x=%.4f z=%.4f oil=%.3f\n", tag, scoopClock,
         Terrain::stateHash(), m, f.x, f.z, loader.hyd.state().oilC);
#ifdef RACER_SIM_CHECK
  {
    int bad = 0;
    int n = Terrain::simCheckCount(&bad);
    printf("SIMCHECK %s t=%.2f checks=%d mismatches=%d\n", tag, scoopClock, n, bad);
  }
#endif
}
#endif

void RacerGame::loop() {
  // First local. The EE stack grows down, so this word is above the rest of
  // the frame. Checked when endFrame returns; logged once if it changed.
  volatile unsigned int stackCanary = 0xC0FFEE11u;
  static volatile unsigned int* stackCanarySlot = nullptr;
  stackCanarySlot = &stackCanary;

  PROF_LAP(ProfEngine);
  PROF_NOTE_TYRA_FPS(engine->info.getFps());
  RACER_PROF_BEGIN();
  // Frame time from the EE clock, snapped to whole fields. The old dt came
  // from info.getFps(), which samples a single frame every fifth frame, so
  // when frames alternated between 2 and 3 fields the motion speed jumped.
  // First frame: start on a vsync, so it has a whole field. Without this
  // the first loop gets whatever is left of the field init() returned in
  // (~9 ms on PCSX2), and a first frame of ~9 ms slips a whole extra field
  // (a 25 ms hitch). The wait and flip are endFrame()'s own pair, so the
  // first interval is the same length as every later one.
  {
    static bool aligned = false;
    if (!aligned) {
      aligned = true;
      graph_wait_vsync();
      engine->renderer.core.gs.flipBuffers();
    }
  }
  unsigned int nowCycles = eeCycles();
#ifdef RACER_LOADER_TEST
  testCostStamp = nowCycles;
#endif
  float dt = 1.0F / kFieldHz;
  bool dtSnapped = true;  // F1: dt is a whole number of fields
  if (frameCyclesValid) {
    float raw = static_cast<float>(nowCycles - lastFrameCycles) / kEeHz;
    float fields = floorf(raw * kFieldHz + 0.5F);
    if (fields >= 1.0F && fabsf(raw * kFieldHz - fields) < 0.25F) {
      dt = fields / kFieldHz;
    } else {
      dt = raw;
      dtSnapped = false;
    }
    if (dt < 1.0F / 120.0F) dt = 1.0F / 120.0F;
    if (dt > 1.0F / 15.0F) dt = 1.0F / 15.0F;
  }
  lastFrameCycles = nowCycles;
  frameCyclesValid = true;
#ifdef RACER_TEST_AUTODRIVE
  autoDriveLog(dt);
#endif
  glitchClock += dt * kFeelHz;
  while (glitchClock >= 1.0F) {
    glitchPhase++;
    glitchClock -= 1.0F;
  }

#ifdef RACER_TEST_FP
  testFpScript(dt);
  bool selectClick = tin.select;
#else
  bool selectClick = engine->pad.getClicked().Select != 0;
#endif
  // Select flips first/third person on foot and in the car (driver's seat
  // vs chase camera). The bench keeps its own camera and ignores it.
  if (!atBench && selectClick) toggleView();
  // D-pad left is free on foot and in every vehicle. The bench and depot
  // keep it for the wax guide and the service sheet.
  if (!atBench && engine->pad.getClicked().DpadLeft) mapVisible = !mapVisible;
  // D-pad right is free on foot and in every vehicle. The bench keeps it
  // for guide width. Select stays the camera toggle.
  if (atBench) {
    fullMapOpen = false;
  } else if (engine->pad.getClicked().DpadRight) {
    fullMapOpen = !fullMapOpen;
  }
  if (fullMapOpen) {
    if (engine->pad.getClicked().DpadUp) fullMapPick = (fullMapPick + 4) % 5;
    if (engine->pad.getClicked().DpadDown) fullMapPick = (fullMapPick + 1) % 5;
    if (engine->pad.getClicked().Cross) fastTravel(fullMapPick);
    if (engine->pad.getClicked().Triangle) fullMapOpen = false;
  }
#ifndef RACER_LOADER_TEST
  // M14: START shows or hides the controls bubble while seated.
  if (!atBench && seatId() != 0 && engine->pad.getClicked().Start) {
    if (ctlPinned || ctlHold > 0.0F) {
      ctlPinned = false;
      ctlHold = 0.0F;
    } else {
      ctlPinned = true;
    }
  }
#endif
#ifdef RACER_TEST_FPCAR
  testFpCarView(dt);
#endif
  // In the loader the right stick runs the arms, so it does not look.
  if (!atBench && !inLoader && !inExcav && !inDozer && !inAdt && !inSkid && !inGrader && !inCrane) {
    if (firstPerson) {
      updateFirstPersonLook(dt);
    } else {
      updateLook(dt);
    }
  }
  if (!fullMapOpen) tryEnterExit();
  RACER_PROF_POLL(engine);
#ifndef RACER_LOADER_TEST
  // R3 on foot: bring the wheel loader over.
  if (!fullMapOpen && !inCar && !inLoader && !inExcav && !inDozer && !inAdt && !inSkid && !inGrader && !inCrane && !atBench && engine->pad.getClicked().R3 && !RACER_PROF_BLOCK_STICKS()) {
    summonLoader();
  }
#endif
#ifdef RACER_VARIABLE_DT
  // Fallback: one sim step of the frame's dt (pre-F1 behaviour).
  int simSteps = 1;
  const float h = dt;
#else
  // F1: the sim steps at a fixed field rate from an accumulator. dt is
  // snapped to whole fields, so a 2-field frame is exactly two steps and a
  // 1-field frame is one step of the same h as before (bit-identical).
#ifdef RACER_CAP_FIELDS
  const int simExpect = RACER_CAP_FIELDS;
#else
  const int simExpect = 1;
#endif
  simAcc += dt;
  int simSteps = static_cast<int>(simAcc * kFieldHz + 0.25F);
  float h = 1.0F / kFieldHz;
  const bool simBehind = simSteps > simExpect;
  if (!dtSnapped) {
    // An off-field frame (boot, a load hitch) is one step of its own dt,
    // as before F1, so it leaves no fraction of a field owed: the sim
    // never runs a sub-field behind what is drawn.
    h = dt;
    simSteps = 1;
    simAcc = 0.0F;
  } else if (simBehind && simWasBehind) {
    // Spiral guard: the frame that caught up overran too. Catching up
    // again would double the machine work every frame from here, so take
    // the usual number of steps, stretched over the time owed (the pre-F1
    // variable step), until a frame fits again.
    h = simAcc / static_cast<float>(simExpect);
    if (h > 4.0F / kFieldHz) h = 4.0F / kFieldHz;
    simSteps = simExpect;
    simAcc = 0.0F;
  } else if (simSteps > 4) {
    simSteps = 4;
    simAcc = 0.0F;  // a long stall drops time instead of spiralling
  } else {
    simAcc -= static_cast<float>(simSteps) / kFieldHz;
    if (simAcc < 0.0F) simAcc = 0.0F;
  }
  simWasBehind = simBehind;
#endif
  // Full map pauses the sim. Drop owed time so closing the map does not
  // catch up a burst of steps.
  if (fullMapOpen) {
    simSteps = 0;
    simAcc = 0.0F;
  }
  {
  PROF_SCOPE("update");
  for (int simK = 0; simK < simSteps; simK++) {
    // Slump (relax) only on the first step of a presented frame.
    Terrain::gSimRelax = simK == 0;
    if (inCar) {
      PROF_LAP(ProfUpdate);
      PROF_SCOPE("vehicles");
      updateInCar(h);
      Race::update(h, carPos.x, carPos.z, true);
      PROF_LAP(ProfPhysics);
    } else if (inLoader) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInLoader(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (inExcav) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInExcav(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (inDozer) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInDozer(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (inSkid) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInSkid(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (inGrader) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInGrader(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (inCrane) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInCrane(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (inAdt) {
      PROF_LAP(ProfUpdate);
      TCOST(0);
      PROF_SCOPE("vehicles");
      updateInAdt(h);
      TCOST(1);
      PROF_LAP(ProfPhysics);
    } else if (!atBench) {
      updateOnFoot(h);
    }
#ifdef RACER_TEST_DEPOT
    if (atBench) {
      LoaderInput idle{};
      testLoaderInput(h, &idle);
    }
#endif
    if (!inCar && !inLoader && !inExcav && !inDozer && !inAdt && !inSkid && !inGrader && !inCrane) updateCraft(h);
    // Streaming runs once per presented frame, after the last machine step
    // (the same order as before F1 for a one-step frame).
    if (simK == simSteps - 1) {
      PROF_SCOPE("dig");
      serviceTerrain();
    }
    {
      PROF_SCOPE("dig");
      Terrain::updateFalling(1.0F / 60.0F);
    }
#ifdef RACER_VARIABLE_DT
    {
      int steps = static_cast<int>(dt * kFieldHz + 0.5F);
      if (steps < 1) steps = 1;
      if (steps > 4) steps = 4;
      float hc = dt / static_cast<float>(steps);
      for (int k = 0; k < steps; k++) updateCubes(hc);
    }
#else
    // Cubes step at the fixed sim rate so stacks settle the same at any
    // frame rate.
    updateCubes(h);
#endif
  }
  Terrain::gSimRelax = true;
  if (!inCar) Race::update(0.0F, playerPos.x, playerPos.z, false);
  if (simSteps == 0) {
    PROF_SCOPE("dig");
    serviceTerrain();
  }
  if (!fullMapOpen) {
    if (!inCar) {
      // Always settle: a dig under a parked buggy must reseat the wheels.
      Buggy::CornerConfig cfg[4];
      buildBuggyCorners(cfg);
      Buggy::WorldParams wp{kWorld, nullptr, 0};
      if (!Buggy::finiteState(buggy)) {
        Buggy::sanitize(&buggy, cfg, buggyTerrainFn, nullptr);
        quietBuggyTravel();
      }
      Buggy::stepParked(&buggy, dt, cfg, wp, buggyTerrainFn, nullptr);
      syncCarFromBuggy();
      resolveBuggySolids(dt);
    }
#if RACER_BUGGY_TRACKS
    {
      static float lastTrackX = 0.0F;
      static float lastTrackZ = 0.0F;
      static bool haveTrackPose = false;
      if (haveTrackPose) {
        float dx = buggy.x - lastTrackX;
        float dz = buggy.z - lastTrackZ;
        if (dx * dx + dz * dz > 16.0F) {
          Tracks::clearContacts();
          Audio::silence();
        }
      }
      lastTrackX = buggy.x;
      lastTrackZ = buggy.z;
      haveTrackPose = true;
      Tracks::WheelContact wc[4];
      for (int i = 0; i < 4; i++) {
        wc[i].x = buggy.wheels[i].contactX;
        wc[i].y = buggy.wheels[i].contactY;
        wc[i].z = buggy.wheels[i].contactZ;
        wc[i].slipRatio = buggy.wheels[i].slipRatio;
        wc[i].slipAngle = buggy.wheels[i].slipAngle;
        wc[i].grounded = buggy.wheels[i].grounded;
      }
      Tracks::tick(dt, carYaw, inCar, wc);
    }
#if RACER_WORLD_TRACKS
    {
      const bool onFoot = !inCar && !inLoader && !inExcav && !inDozer && !inSkid && !inGrader &&
                          !inCrane && !inAdt && !atBench;
      const bool grounded = onFoot && playerVelY <= 0.0F;
      float lw[8];
      for (int i = 0; i < 4; i++) {
        lw[i * 2] = loader.wheel[i].x;
        lw[i * 2 + 1] = loader.wheel[i].z;
      }
      Tracks::tickWorld(dt, onFoot, grounded, playerPos.x, playerPos.z, playerYaw, excav.x, excav.z,
                        excav.yaw, dozer.x, dozer.z, dozer.yaw, lw, skid.x, skid.z, skid.yaw);
    }
#endif
#endif
    challengeUpdate(dt);
  }
  {
    BuggyHud::Reading r;
    float spd = buggy.forwardSpeed;
    if (!(spd == spd) || spd > 1.0e6F || spd < -1.0e6F) spd = 0.0F;
    r.speedKmh = (spd / Terrain::kUnitsPerMetre) * 3.6F;
    float rpm = buggy.engineRpm;
    if (!(rpm == rpm) || rpm > 1.0e6F || rpm < -1.0e6F) rpm = 1000.0F;
    float rpm01 = (rpm - 1000.0F) / 6200.0F;
    if (rpm01 < 0.0F) rpm01 = 0.0F;
    if (rpm01 > 1.0F) rpm01 = 1.0F;
    r.rpm = rpm01;
    r.gear = (fabsf(buggy.forwardSpeed) < 0.25F && buggy.gear > 0 &&
              buggy.engineRpm < 1300.0F)
                 ? 0
                 : buggy.gear;
    BuggyHud::set(r);
    BuggyHud::setVisible(inCar && !fullMapOpen);
  }
  Audio::update(*this, dt);  // burn/A1
  PROF_LAP(ProfUpdate);
  PROF_LAP(ProfPhysics);
  updateCamera(dt);
  }

#ifdef RACER_EE_LINES
  Tyra::PlanesClipAlgorithm::clipMargin =
      (firstPerson && !atBench) ? kFpClipMargin : kTpClipMargin;
#else
  Tyra::PlanesClipAlgorithm::clipMargin = kFpClipMargin;
#endif
#ifdef RACER_PROFILE
  unsigned int beginMark = eeCycles();
#endif
  if (!atBench) {
    float fov = 62.0F;
    if (inCar) {
      float spd = fabsf(buggy.forwardSpeed);
      float nudge = spd * (3.4F / 34.0F);
      if (nudge > 3.4F) nudge = 3.4F;
      fov += nudge;
    }
    engine->renderer.core.renderer3D.setFov(fov);
  }
#ifdef RACER_TEST_CAR
  testCarCamera(dt);
#endif
#ifdef RACER_TEST_VIEWS
  testViews(dt);
#endif
#ifdef RACER_TEST_SELFCLIP
  testSelfclip(dt);
#endif
  PROF_LAP(ProfUpdate);
  engine->renderer.beginFrame(CameraInfo3D(&camPos, &camLook));
#ifndef RACER_NO_SKY
  {
    PROF_SCOPE("sky");
    Sky::drawSky(&engine->renderer.core, camPos, camLook);  // V3 sky (PATH3, before the ground)
  }
#endif
#ifdef RACER_PROFILE
  gProf.noteBeginFrame(eeCycles() - beginMark);
#endif
#ifndef RACER_LINES_NO_DEPTH
  // Crayon lines z-test against the filled ground (and write z), pulled a
  // little toward the camera so lines lying on the ground stay solid.
  engine->renderer.renderer3D.utility.lineDepthTest = true;
#ifdef RACER_LOADER_TEST
  if (testLinesNoDepth) engine->renderer.renderer3D.utility.lineDepthTest = false;
#endif
  engine->renderer.renderer3D.utility.lineDepthBias = kLineDepthBias;
#endif
  engine->renderer.renderer3D.usePipeline(stapip);
#ifndef RACER_EXCAV_WIRE
  Solid::init();
  TerrainTex::bindCore(&engine->renderer.core);  // V2 terrain texture
#ifdef RACER_V4_SPRAY
  Solid::setZBufferAddress(engine->renderer.core.gs.zBuffer.address);
#endif
  Solid::begin(camPos);
  Solid::setActiveSlot(inExcav ? Solid::kCacheExcav : inDozer ? Solid::kCacheDozer : inSkid ? Solid::kCacheSkid :
                       inLoader ? Solid::kCacheLoader : inGrader ? Solid::kCacheGrader : inCrane ? Solid::kCacheCrane :
                       inAdt ? Solid::kCacheAdt : inCar ? Solid::kCacheCar : -1);
  {
    // Selfclip: in the seated view, cut the driven machine's panels at a
    // near plane and inside the VU1 guard band instead of losing them whole.
    const auto& rs = engine->renderer.core.getSettings();
    float th = tanf(engine->renderer.core.renderer3D.getFov() * 0.008726646F);
    float tx = 0.85F * th * rs.getAspectRatio() * rs.getProjectionScale() / rs.getWidth();
    float ty = 0.85F * th * rs.getProjectionScale() / rs.getHeight();
    bool seated = firstPerson && !atBench && (inExcav || inDozer || inSkid || inLoader || inGrader || inCrane || inAdt || inCar);
#ifdef RACER_NO_NEARCLIP
    seated = false;  // before/after check only
#endif
    Solid::setNearClip(seated, camPos, camLook, tx, ty);
  }
#endif
  PROF_LAP(ProfBegin);
#ifndef RACER_NO_GROUND
  {
    // Filled ground first (z-buffered, VU1), crayon lines on top. The
    // terrain program clips on its own planes, so the line clip margin
    // is not swapped around this draw.
    const Vec4& f = inCrane ? crane.origin : inGrader ? grader.origin : inSkid ? skid.origin : inAdt ? adt.joint : (inDozer ? dozer.origin : (inExcav ? excav.origin : (inLoader ? loader.joint : (inCar ? carPos : playerPos))));
    TCOST(3);
    PROF_SCOPE("terrain");
    ground.setEye(camPos, camLook);
#ifdef RACER_LOADER_TEST
    // Test views away from the machine: fine ground around what they look at.
    if (testCamOverride) {
      ground.draw(&stapip, testCamLook.x, testCamLook.z);
    } else {
      ground.draw(&stapip, f.x, f.z);
    }
#else
    ground.draw(&stapip, f.x, f.z);
#endif
#if RACER_BUGGY_TRACKS
    // Ground VU1 programs just ran; reload StaPip and lay the snow marks
    // before the machines so shadows and bodies sit on top of the tracks.
    if (Tracks::pending()) {
      tyra_prof_wait_vif1();
      stapip.core.reinitVU1Programs();
      Tracks::draw(&stapip, camPos);
    }
#endif
    TCOST(4);
#ifdef RACER_LOADER_TEST
    testRemeshSum += ground.lastRemeshes();
    if (ground.lastQuadUpdates() > testQuadsMax) testQuadsMax = ground.lastQuadUpdates();
    testCurQuads = ground.lastQuadUpdates();
    for (int i = 0; i < 5; i++) testCurPhase[i] = ground.lastPhase(i);
#endif
  }
#endif
#ifndef RACER_EE_LINES
  {
    bool depth = false;
#ifndef RACER_LINES_NO_DEPTH
    depth = true;
#ifdef RACER_LOADER_TEST
    if (testLinesNoDepth) depth = false;
#endif
#endif
    const auto& rs = engine->renderer.core.getSettings();
    Lines::begin(engine->renderer.core.renderer3D.getViewProj(),
                 rs.getNear() + Tyra::PlanesClipAlgorithm::clipMargin, -rs.getFar(), depth,
                 kLineDepthBias, rs.getWidth(), rs.getHeight(),
                 &engine->renderer.renderer3D.utility);
  }
  Race::drawGates();
#endif
  TCOST(3);
#ifdef RACER_LINECOST
  unsigned int lineT0 = eeCycles();
#endif
#if RACER_GROUND_LINES
  drawWorld();
#endif
#ifdef RACER_LINECOST
  {
    static unsigned int acc, frames, lastPrint;
    acc += eeCycles() - lineT0;
    frames++;
    if (frames == 60) {
      printf("LINES ground-tile EE %.2f ms/frame (n=60, RACER_GROUND_LINES=%d)\n",
             (static_cast<float>(acc) * 1000.0F / 294912000.0F) / 60.0F, RACER_GROUND_LINES);
      acc = 0;
      frames = 0;
    }
    (void)lastPrint;
  }
#endif
  TCOST(5);
#ifdef RACER_TERRAIN_WIRE
  drawTerrainEdits();  // M18: the solid lit ground shows the dig; the line grid is the fallback
#endif
  TCOST(6);
  PROF_LAP(ProfWorld);
#ifdef RACER_WAX_BENCH
  drawBench();
#endif
  drawDepot();
  PROF_LAP(ProfBench);
  TCOST(7);
#ifdef RACER_DEBUG_CUBES
  drawCubes();
#endif
  TCOST(9);
  PROF_LAP(ProfCubes);
  {
    PROF_SCOPE("vehicles");
    drawCar();
    TCOST(10);
    drawLoader();
    drawExcavator();
    drawDozer();
    drawSkid();
    drawChallenge();
    drawGrader();
    drawCrane();
    drawAdt();
  }
  TCOST(11);
  PROF_LAP(ProfCar);
  drawPlayer();
  PROF_LAP(ProfPlayer);
  {
    PROF_SCOPE("hud");
#ifdef RACER_TEST_STILLS
    noteStills();
    if (!stillHideHud) {
#endif
    drawHelp(dt);
    if (fullMapOpen) drawFullMap();
    else {
      drawMinimap();
      BuggyHud::draw();
    }
    drawRaceHud();
#ifdef RACER_TEST_STILLS
    }
#endif
  }
  PROF_LAP(ProfHelp);
  TCOST(7);
#ifndef RACER_EXCAV_WIRE
  // M16: solid machines (built during the draws above) go to VU1 after the
  // ground chain and before the line batch, over StaPip's own programs.
  {
    PROF_SCOPE("solids");
    Landmarks::draw(camPos, camLook);
    Solid::drawAll(&stapip);
  }
#endif
#ifdef RACER_V2_TEXDEMO
  TerrainTex::drawDemo(&stapip, camPos, camLook);
#endif
#ifndef RACER_TYRA_DRAW
  // Ground kicks one VIF1 chain and returns while the VU is still
  // xgkicking. The chain ends in a VIF FLUSH, so this wait means PATH1
  // has the whole ground in the GIF before the line batch (PATH3) starts.
  // Line recording above overlaps that VU work, so the stall is whatever
  // is left, not the ground rebuild. kLineDepthBias is unchanged.
  tyra_prof_wait_vif1();
#endif
  RACER_PROF_OVERLAY();
#ifdef RACER_EE_LINES
  engine->renderer.renderer3D.utility.flushLines();
#else
  {
    PROF_SCOPE("flush");
    Lines::flush();
  }
#endif
  TCOST(8);
  PROF_LAP(ProfFlush);
#ifdef RACER_CAP_FIELDS
  // Optional fixed frame rate (-DRACER_CAP_FIELDS=2 -> steady 30 FPS) for
  // when frames stop fitting in one field: wait out the fields this frame
  // has not used yet, endFrame() then flips on field N. dt follows.
  {
    float used = static_cast<float>(eeCycles() - lastFrameCycles) *
                 (kFieldHz / kEeHz);
    for (int passed = static_cast<int>(used + 0.05F);
         passed < RACER_CAP_FIELDS - 1; passed++) {
      graph_wait_vsync();
    }
  }
#endif
#ifdef RACER_LOADER_TEST
  unsigned int cpuCycles = eeCycles() - nowCycles;
#endif
#ifdef RACER_PROFILE
  unsigned int endMark = eeCycles();
#endif
  RACER_PROF_END();
  engine->renderer.endFrame();
#ifdef RACER_PROFILE
  gProf.noteEndFrame(eeCycles() - endMark);
#endif
  if (*stackCanarySlot != 0xC0FFEE11u) {
    static int stackCanaryLogged = 0;
    if (!stackCanaryLogged) {
      stackCanaryLogged = 1;
      printf("STACK CANARY HIT above RacerGame::loop\n");
      fflush(stdout);
    }
  }
#ifdef RACER_LOADER_TEST
  // Frame = this loop start to the next (includes the vsync wait);
  // cpu = this loop start to just before endFrame (EE work only).
  if (testPrevFrameCycles != 0) {
#ifdef RACER_BENCH
    Bench::note(static_cast<float>(nowCycles - testPrevFrameCycles) / 294912.0F,
                static_cast<float>(testPrevCpuCycles) / 294912.0F, testCostPrev, testSkipPending);
#endif
    testScoopNoteFrame(nowCycles - testPrevFrameCycles, testPrevCpuCycles);
  } else {
    // The first loop has no note of its own; a skip flagged in it (test
    // setup on the first frame) still applies to its timing, noted next.
    testSkipPending = testSkipNext;
    testSkipNext = false;
  }
  testPrevFrameCycles = nowCycles;
  testPrevCpuCycles = cpuCycles;
  for (int i = 0; i < 4; i++) testLoaderPrev[i] = inCrane ? crane.costCyc[i] : inGrader ? grader.costCyc[i] : inSkid ? skid.costCyc[i] : inAdt ? adt.costCyc[i] : (inDozer ? dozer.costCyc[i] : (inExcav ? excav.costCyc[i] : loader.costCyc[i]));
  testLoaderPrev[4] = (inExcav || inDozer || inSkid || inGrader || inCrane) ? 0u : (inAdt ? adt.hyd.state().stepCycles : loader.hyd.state().stepCycles);
  testPrevQuads = testCurQuads;
  for (int i = 0; i < 5; i++) testPrevPhase[i] = testCurPhase[i];
  for (int i = 0; i < kCostN; i++) {
    testCostPrev[i] = testCostCur[i];
    testCostCur[i] = 0;
  }
  testCostStamp = eeCycles();
#endif
  PROF_LAP(ProfVsync);
#ifdef RACER_PROFILE
  gProf.noteLattice(RACER_GROUND_LINES);
#endif
  PROF_END_FRAME();
}

}  // namespace Racer

