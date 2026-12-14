# PS2 Open-World Racer

Homebrew PlayStation 2 game built with [Tyra](https://github.com/h4570/tyra). A penguin walks a snowy mountain worksite, drives a 4x4 ute, and runs an earthmoving fleet (wheel loader, excavator, crawler dozer, skid steer, and articulated dump truck) on a shared hydraulics and heat model, with diggable terrain, a wax bench, and a depot service bay.

The ute is an El Camino-style pickup built on Mazda RX-8 dimensions, with a cab-forward body and a reverse-mounted, dry-sumped V8 in the bed mostly ahead of the rear axle, with a remote oil tank behind the cab; hydrostatic drive: an engine-driven variable-displacement pump feeding one hydraulic motor + open diff per axle, a serpentine belt to the generator and dry-sump pump, electric coolant and charge pumps, and a 12 V battery under the bench; front and rear anti-roll bars (25 / 20 mm, end links to the lower arms) with electrically actuated centre disconnects, toggled with Circle while seated; a laid-back radiator / engine oil / hydraulic cooler stack under the hood and hydraulic case-drain coolers in Coke-bottle side pods ahead of the rear wheels, all piped and wired per `inc/racer_cooling.hpp` and `inc/racer_systems.hpp`.

## Downloads / Playtest

Every push to `master` rebuilds a rolling prerelease:

**[Playtest build (latest master)](https://github.com/sevinOG/ps2_openworld_racer/releases/tag/playtest-latest)**

- [`racer.elf`](https://github.com/sevinOG/ps2_openworld_racer/releases/download/playtest-latest/racer.elf) — for PCSX2, via **Run ELF** (or Boot ELF).
- [`PS2_Openworld_Racer.iso`](https://github.com/sevinOG/ps2_openworld_racer/releases/download/playtest-latest/PS2_Openworld_Racer.iso) — boot like a disc. Android emulators such as AetherSX2 / NetherSX2 only list disc images, not bare ELFs.
- [`CONTROLS.txt`](https://github.com/sevinOG/ps2_openworld_racer/releases/download/playtest-latest/CONTROLS.txt) — DualShock bindings for every vehicle, the bench, and the depot sheet. The same list lives in [`docs/CONTROLS.txt`](docs/CONTROLS.txt).

This is an early playtest; some visual glitches remain.

## Build

From WSL:

```bash
cd /home/sevin/projects/ps2-openworld-racer
./scripts/build.sh
```

That runs `make` in the `h4570/tyra` Docker image as your user, writes `bin/racer.elf`, and copies it to the PCSX2 games folder. Quit PCSX2 fully before booting the new ELF.

`./scripts/build.sh` applies the Tyra patches in `patches/` if they are not already on the checkout, and rebuilds `vendor/tyra/engine/bin/libtyra.a` when needed.

From Windows, `C:\Users\ananb\ps2-racer\build.cmd` calls the same script. Do not run `docker` or `make` from Windows. See `tutorial.txt` for the full build rules.

## Controls

Full DualShock bindings: [`docs/CONTROLS.txt`](docs/CONTROLS.txt).

- **Triangle** — enter / exit a vehicle, sit at the wax bench, or open the depot service sheet
- **Left stick, R2, L2** — walk or drive (in the ute, R2 is throttle and L2 is brake/reverse)
- **Right stick** — look around on foot and in the ute; implements on the machines
- **Select** — first / third person (or cab / chase camera)
- **R3** on foot — summon the loader
- **Cross** — jump (on foot, when standing on the ground)

On every machine, pushing the right stick forward/up lowers the implement (arms, blade, excavator boom, crane boom, dump body) and pulling it back raises it; stick left curls a bucket back, right dumps. The excavator uses the ISO layout. The motor grader and crane truck are driveable. There is no save button in the current build.

## Layout

```
src/  inc/       Game code
docs/            Controls list and other docs
res/             Runtime assets (the game is self-contained; this may be empty)
scripts/         Docker build, clean, permissions, ISO pack, PCSX2 launch
patches/         Tyra fixes applied by build.sh
vendor/tyra/     Tyra engine (git submodule)
tutorial.txt     Build rules for people and agents
```
