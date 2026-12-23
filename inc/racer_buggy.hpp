#pragma once
// Proper 4-wheel rigid-body-ish vehicle physics for the off-road buggy / ute.
// Pure float math, zero heap allocations, fixed 240 Hz internal substeps.
// Independent of Tyra headers so it compiles identically on PS2 EE and in
// native host headless benchmarks.

namespace Racer {
namespace Buggy {

enum SurfaceKind : unsigned char {
  SurfaceSnow = 0,       // loose / untouched snow
  SurfacePackedSnow = 1, // compacted snow
  SurfaceSoil = 2,       // dirt / soil
  SurfaceRubble = 3,     // ripped rock / loose rubble
  SurfaceRock = 4,       // bedrock and steep untouched faces
  SurfaceIce = 5         // frozen lake
};

struct CornerConfig {
  float spring;        // ShockSpec::spring (stock ~54 front, ~72 rear)
  float bump;          // ShockSpec::bump   (stock ~34 front, ~40 rear)
  float rebound;       // ShockSpec::rebound (stock ~62 front, ~72 rear)
  float travel;        // ShockSpec::travel (stock ~0.31 front, ~0.275 rear)
  float tireRadius;    // TireSpec::radius  (stock 0.40)
  float tireGrip;      // precomputed tireGrip(corner.tire) (~1.02..1.18)
  float effectiveK;    // precomputed cornerSpring(corner) (~48..62)
  float pressureDrag;  // off-pressure rolling drag contribution
};

struct Input {
  float steer;      // -1..+1 left stick X; + = stick right. Mapping unchanged.
  float stickY;     // -1..+1 left stick Y; used only for airborne pitch
  float throttle;   // 0..1 (R2)
  float brake;      // 0..1 (L2; reverses when nearly stopped)
  bool handbrake;   // Cross: locks rear wheels for slides
  bool rightNow;    // Square: manual rollover recovery
  bool swayFront;   // swayConnected[0]
  bool swayRear;    // swayConnected[1]
};

struct Obstacle {
  float x, z;
  float radius;
};

// Terrain query callback: returns surface height at (x, z) in world units,
// and optionally writes SurfaceKind if surfOut != nullptr.
using TerrainFn = float (*)(float x, float z, SurfaceKind* surfOut, void* ctx);

struct WheelState {
  float compression;   // 0..travel (visible wheel travel)
  float prevComp;      // previous substep compression for velocity
  float normalLoad;    // vertical load on this tire (normalized N/m)
  float omega;         // wheel angular velocity (rad/s)
  float spin;          // accumulated wheel rotation angle (rad)
  float slipRatio;     // longitudinal slip
  float slipAngle;     // lateral slip (rad)
  float contactX;
  float contactY;
  float contactZ;
  SurfaceKind surface;
  bool grounded;
};

struct State {
  // Position (world units, carPos datum = hub height at design sag)
  float x, y, z;
  // Linear velocity (world units / s)
  float vx, vy, vz;
  // Orientation (rad, matching RacerGame::carBasis: yaw, pitch, roll)
  float yaw, pitch, roll;
  // Angular velocity (rad/s: +yawRate turns nose toward +right,
  // +pitchVel pitches nose up, +rollVel drops +right side)
  float yawRate, pitchVel, rollVel;

  // Steering & drivetrain
  float steerAngle;    // front wheel angle (rad; + = nose toward +right)
  float engineRpm;     // 1000..7200
  int gear;            // -1 = R, 1..5 = forward gears
  float shiftCooldown; // seconds before next auto-shift

  // Derived telemetry (for camera, audio, tracks, HUD)
  float forwardSpeed;  // velocity along car forward (world units / s)
  float lateralSpeed;  // velocity along car right (world units / s)
  float wheelSpin;     // average wheel spin angle (rad)
  int groundedCount;   // 0..4 wheels on ground
  float airTime;       // continuous seconds with 0 wheels grounded
  float invertedTime;  // continuous seconds upside down & slow
  bool justRighted;    // true on the step auto/manual righting fired

  // Substep accumulator
  float subAcc;

  WheelState wheels[4];
};

struct WorldParams {
  float worldLimit;         // clamp X, Z to +-worldLimit
  const Obstacle* obstacles;
  int obstacleCount;
};

// Initialize / reset state at a world pose (settled on terrain).
void reset(State* s, float x, float y, float z, float yaw);

// True when chassis pose, velocity, and orientation are all finite.
bool finiteState(const State& s);

// Zero linear / angular / wheel rates. Pose is unchanged.
void halt(State* s);

// Place the chassis on terrain at (x, z), zero rates, and reseat the wheels.
void reseat(State* s, float x, float z, float yaw, const CornerConfig corners[4],
            TerrainFn terrain, void* terrainCtx);

// Sample current terrain under each wheel and rewrite contact / compression.
void settleWheels(State* s, const CornerConfig corners[4], TerrainFn terrain,
                  void* terrainCtx);

// If chassis state is NaN/inf, restore the last finite pose on terrain.
void sanitize(State* s, const CornerConfig corners[4], TerrainFn terrain,
              void* terrainCtx);

// Compute orthonormal basis matching RacerGame::carBasis (left-handed: fwd x right = up).
void basis(float yaw, float pitch, float roll,
           float fwd[3], float right[3], float up[3]);

// Advance buggy physics by dt seconds using fixed 240 Hz internal substeps.
void step(State* s, float dt, const Input& in, const CornerConfig corners[4],
          const WorldParams& world, TerrainFn terrain, void* terrainCtx);

// Parked settle tick (brakes held, no throttle) so a parked buggy settles naturally.
void stepParked(State* s, float dt, const CornerConfig corners[4],
                const WorldParams& world, TerrainFn terrain, void* terrainCtx);

}  // namespace Buggy
}  // namespace Racer
