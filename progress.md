# PS2 Racer Buggy Physics Lead Progress (swarm-buggy-physics)

Base: `a97636154396f44a832c66780348d14a35b36483` (master)
Branch: `swarm-buggy-physics`

## Merged Helper Branches (all verified & merged; none rejected)
- `swarm-buggy-tracks` (`8a998cd`, `1e287fd`): default-on snow tracks, light wheel kick-up, and skip-VU1-reload when no marks are live.
- `swarm-buggy-hud` (`ea6aa9f`): bottom-left speedometer, tach bar, and gear readout.
- `swarm-buggy-collision` (`1ac2ed6`): fixed spatial-hash solid collision (`BuggyHit`) for bench/depot/crates/machines/trees/rocks + springy chase camera (`BuggyCam`).
- `swarm-buggy-combined` (`2e70112`): combined integration of tracks, HUD, collision, and camera.
- `swarm-buggy-final` (`7f3b0e1`): drives buggy tracks & snow puffs from rigid-body wheel contacts + shares snow-mark ring with machines and penguin footprints.
- `swarm-buggy-visual` (`59b5a61`): shows live suspension travel, steering, and per-wheel spin on the solid buggy model + camera polish.
- `swarm-buggy-handling` (`8fe1ce3`): tuned pad steering, counter-steer/anti-roll assists, air pitch/roll control, and `SurfaceIce` handling (`inc/racer_buggy_tuning.hpp`, updated `docs/CONTROLS.txt`).
- `swarm-buggy-audio` (`f1ee387`): pitched buggy engine, tire slip, landing, and bump audio (`inc/racer_buggy_audio_samples.hpp`, `src/racer_audio.cpp`, `scripts/gen_buggy_audio.py`).

## Core Buggy Rigid-Body Physics (`inc/racer_buggy.hpp`, `src/racer_buggy.cpp`)
- 4-wheel terrain raycasts with surface normals and surface material detection (loose snow, packed snow, soil, rubble, rock, ice).
- Per-wheel spring/damper suspension (`CornerPart` springs, bump/rebound damping, progressive bumpstop, live `cornerCompression()` droop/bump travel) + active front/rear anti-roll bars (Circle toggles `swayConnected`).
- Combined longitudinal/lateral tire slip with smooth Pacejka-style grip curve, friction circle, load sensitivity, and emergent 3D weight transfer.
- 5-speed automatic transmission + reverse, parabolic engine torque curve (1000–7200 RPM), AWD 35/65 split, L2 brake/reverse, Cross handbrake slides.
- Ballistic airtime with pitch/roll angular velocity (plus left-stick air control), landing shock absorption, 6-point hull ground collision, auto rollover recovery (~2s inverted) + manual Square righting.
- Fixed 240 Hz internal physics substeps (bit-identical across 30/60/120 Hz), pure float math, zero per-frame heap allocations.

## Verification
- **Headless Benchmark** (`bench/buggy_bench.cpp`): 12/12 PASS (0 failures):
  - Settle: `y=0.403, vy=0.0000, comp=[0.075,0.075,0.106,0.106], gnd=4`
  - Accel surface order: snow `119.8 u` (`23.72 u/s`) < packed `140.5 u` (`26.67 u/s`) < soil `146.0 u` (`27.21 u/s`)
  - Brake + reverse: `minPitch=-0.0221`, `finalV=-11.92 u/s`, `gear=-1`
  - Corner + sway: `rollFree=0.0404` vs `rollLocked=0.0163` (-60% roll), `FzOut/In=2.47`
  - Handbrake slide: `maxLat=8.99 u/s`, `maxYawRate=2.34 rad/s`
  - Ramp jump: `maxAir=0.92s`, `minAirComp=0.000`, `maxLandComp=0.310`, `endY=0.40`
  - Rollover recovery: auto-righted at `t=1.98s`, `endUpY=1.000`
  - Obstacle collision: `minDist=4.15` (no penetration)
  - Timestep independence (30/60/120 Hz): `z=[10.798,10.798,10.798]`, `yaw=[0.1871,0.1871,0.1871]`
  - Anti-roll stability: `peakRoll=0.018`, `flipped=0`
  - Ice grip: `packedZ=44.7` vs `iceZ=21.7`, `iceLat=2.85`
- **PS2 Build**: `bin/racer.elf` (3.1 MB) compiled cleanly in `h4570/tyra` Docker image; forbidden flags untouched.
- **PCSX2 Lane 1** (`RACER_TEST_DRIVE -DRACER_BENCH`): **59.94 FPS** steady-state (`480 frames / 8.0079 s`), `underruns=0`.
  - Stills: `/workspace/swarm_buggy/shots/buggy_merged_t5.png`, `buggy_merged_t9.png`, `buggy_merged_t13.png`, `buggy_merged_t15.png`.
- **Not verified**: real DualShock 2 / RG556 controller feel on real hardware, and live interactive audio listening.
