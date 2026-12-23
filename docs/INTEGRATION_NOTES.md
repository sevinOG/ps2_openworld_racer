# INTEGRATION_NOTES

For the physics lead wiring the new buggy model on `swarm-buggy-combined`.

Units are world units (1.22 per metre). Heading uses the game convention:
forward is `(sin yaw, 0, cos yaw)`. Call these once per presented frame
unless noted. Collision resolve belongs inside each sim step, after the
chassis has moved.

## 1. Collision — `BuggyHit::resolve`

Rebuild the solid world, then resolve the buggy capsule.

```cpp
BuggyHit::reset();
// trees: capsules; rocks: spheres; buildings / machines / bench / crates: boxes
BuggyHit::addCapsule(x, y, z, radius, halfH, BuggyHit::TagTree, 0.15F);
BuggyHit::addSphere(x, y, z, radius, BuggyHit::TagRock, 0.30F);
BuggyHit::addBox(x, y, z, yaw, hx, hy, hz, BuggyHit::TagBuilding, 0.18F);
BuggyHit::rebuild();

BuggyHit::Body body;
body.x = carX;  body.y = carY + 0.35F;  body.z = carZ;
body.vx = vx;   body.vy = vy;           body.vz = vz;
body.yaw = yaw; body.yawRate = yawRate;
body.halfLen = 2.15F;   // capsule spine half-length
body.radius  = 1.18F;   // half-width
body.halfH   = 0.55F;
int hits = BuggyHit::resolve(&body, dt);
// write body.x/z, body.vx/vy/vz, body.yaw, body.yawRate back into the car
```

`resolve` pushes the capsule out of overlapping solids and applies bounce,
speed loss, and spin. `dt` is the sim step in seconds. Skip the driven
machine's own collider. Current game wiring is `RacerGame::syncBuggySolids`
+ `RacerGame::resolveBuggySolids`.

## 2. Camera — `BuggyCam::update`

Third-person chase only. First-person stays on the existing eye path.

```cpp
BuggyCam::Target t;
t.x = carX; t.y = carY; t.z = carZ;
t.vx = vx;  t.vy = vy;  t.vz = vz;
t.yaw = yaw;
t.pitch = pitch;
t.lookYaw = camYaw;      // chase heading, or free-look yaw
t.lookPitch = camPitch;
t.airborne = airborne ? 1 : 0;  // off the ground, or |vy| large
if (!cam.primed) BuggyCam::reset(&cam, &t);
BuggyCam::update(&cam, &t, dt);
// cam.x/y/z is the eye, cam.lx/ly/lz is the look point
```

Keep one `BuggyCam::State` for the drive. Clear `primed` when entering the
buggy so the spring starts from the current pose. The camera lifts itself
over terrain.

## 3. HUD — `BuggyHud::set`

Fill real gauges from the new model. Do not call `fillFromSpeed` once
those numbers exist.

```cpp
BuggyHud::Reading r;
r.speedKmh = signedSpeedKmh;  // reverse negative
r.rpm = rpm01;                // 0 idle .. 1 redline
r.gear = gear;                // -1 reverse, 0 neutral, 1..n forward
BuggyHud::set(r);
BuggyHud::setVisible(driving);
// later, after the 3D pass:
BuggyHud::draw();
```

The ute engine loop reads `BuggyHud::get().rpm` for pitch, so set the
reading before `Audio::update`.

## 4. Tracks — `Tracks::tick` (emit)

On unless built with `-DRACER_BUGGY_TRACKS=0`. `Tracks::init()` once at
boot. Each presented frame, after the chassis pose is final:

```cpp
Tracks::tick(dt, carX, carZ, yaw, speed, slideFwd, slideLat, yawRate, driving);
```

`speed` is signed forward speed in world units/s. `slideFwd` / `slideLat`
are the same slip terms the current car uses. `driving` is true while the
player is in the buggy. After the ground draw:

```cpp
Tracks::draw(&stapip, camPos);
```

## Frame order used on this branch

1. Sim step: move the buggy, then collision `reset` / add / `rebuild` / `resolve`
2. `Tracks::tick(...)` with the post-collision pose
3. `BuggyHud::set` (today: `fillFromSpeed(carSpeed)`) and `setVisible(inCar)`
4. `Audio::update` (engine pitch follows HUD rpm)
5. `BuggyCam::update` for the chase view
6. Draw ground, then `Tracks::draw`, then machines
7. `BuggyHud::draw` in the bottom-left; leave the right-hand corners free
