# PS2 Racer Buggy Physics Lead Progress (swarm-buggy-physics)

Base: `a97636154396f44a832c66780348d14a35b36483` (master)
Branch: `swarm-buggy-physics`

## Merged Helper Branches
- `swarm-buggy-tracks` (`8a998cd`): default-on buggy snow tracks & light wheel kick-up (`inc/racer_tracks.hpp`, `src/racer_tracks.cpp`). Clean, zero per-frame allocs.
- `swarm-buggy-combined` (`2e70112`, containing `swarm-buggy-hud` `ea6aa9f`, `swarm-buggy-collision` `1ac2ed6`, and `swarm-buggy-tracks` `8a998cd`): solid capsule/box/sphere collision (`BuggyHit`), springy chase camera (`BuggyCam`), and bottom-left driving HUD + engine RPM audio hook (`BuggyHud`).

## Buggy Rigid-Body Physics (`inc/racer_buggy.hpp`, `src/racer_buggy.cpp`)
- 4-wheel terrain raycasts with surface normal + material detection (loose snow, packed snow, soil, rubble, rock).
- Per-wheel spring/damper suspension (`CornerPart` springs, bump/rebound damping, progressive bumpstop, live `cornerCompression()` droop/bump travel) + active front/rear anti-roll bars (Circle toggles `swayConnected`).
- Combined longitudinal/lateral tire slip with smooth Pacejka-style grip curve & friction circle, load sensitivity, and emergent 3D weight transfer (squat, brake dive, cornering roll).
- 5-speed automatic transmission + reverse, parabolic engine torque curve (1000–7200 RPM), AWD 35/65 split, progressive L2 brake/reverse, Cross rear handbrake slides.
- Ballistic airtime with pitch/roll angular momentum, landing shock absorption, 6-point chassis roof/belly ground collision, auto rollover recovery (2.5s inverted + slow) & manual Square righting.
- Fixed 240 Hz internal physics substeps (frame-rate independent 30/60/120 Hz), pure float math, zero per-frame heap allocations.
- Integrated with `BuggyHit` solid collision, `BuggyCam` real 3D velocity/airborne, `BuggyHud` real RPM/gear/speed, and grounded-only `Tracks::tick`.

## Headless Benchmark (`bench/buggy_bench.cpp`)
All 10 tests PASS (0 failures):
- Flat settle: `y=0.403, vy=0.0000, comp=[0.075,0.075,0.106,0.106], gnd=4`
- Surface accel order: snow `119.8 u` (vMax `23.72 u/s`) < packed `138.5 u` (`26.35 u/s`) < soil `146.0 u` (`27.21 u/s`)
- Brake + reverse: nose dive `minPitch=-0.0221`, reverse `-11.92 u/s` in gear `-1`
- Corner + sway bars: `rollFree=0.0456` vs `rollLocked=0.0173` (-62% roll), `FzOut/In=2.67`
- Handbrake slide: `maxLat=9.36 u/s`, `maxYawRate=2.33 rad/s`
- Ramp jump: `maxAir=0.91s`, `minAirComp=0.000` (full droop), `maxLandComp=0.310`, clean settle at `y=0.40`
- Rollover recovery: auto-righted at `t=2.48s`, `endUpY=1.000`
- Obstacle collision: `minDist=4.15` (no penetration)
- Timestep independence (30/60/120 Hz): `z=[10.336, 10.336, 10.336]`, `yaw=[0.4233, 0.4233, 0.4233]`

## Next
- Build `RACER_TEST_DRIVE` variant ELF and run PCSX2 lane 1 (`flock /workspace/pcsx2.lock /workspace/m14_work/run1.sh`) to capture stills of the buggy driving/airborne and verify ~59.95 FPS.
- Continue polling `swarm-buggy-*` helper branches every ~10 min.
