# PS2 Open-World Racer

Homebrew PlayStation 2 game built with [Tyra](https://github.com/h4570/tyra).
A penguin walks a snowy mountain map, drives a 4x4 ute (an El Camino-style pickup built on Mazda RX-8 dimensions, with a cab-forward body and a reverse-mounted, dry-sumped V8 in the bed mostly ahead of the rear axle, with a remote oil tank behind the cab; hydrostatic drive: an engine-driven variable-displacement pump feeding one hydraulic motor + open diff per axle, a serpentine belt to the generator and dry-sump pump, electric coolant and charge pumps, and a 12 V battery under the bench; front and rear anti-roll bars (25 / 20 mm, end links to the lower arms) with electrically actuated centre disconnects, toggled with Circle while seated; a laid-back radiator / engine oil / hydraulic cooler stack under the hood and hydraulic case-drain coolers in Coke-bottle side pods ahead of the rear wheels, all piped and wired per `inc/racer_cooling.hpp` and `inc/racer_systems.hpp`), and draws control arms at a wax bench.

## Build

From WSL:

```bash
cd /home/sevin/projects/ps2-openworld-racer
./scripts/build.sh
```

That runs `make` in the `h4570/tyra` Docker image as your user, writes `bin/racer.elf`, and copies it to the PCSX2 games folder. Quit PCSX2 fully before booting the new ELF.

The Tyra checkout is stock. `./scripts/build.sh` applies `patches/tyra-line-batch.patch` when the line batcher is not already there, and it rebuilds `vendor/tyra/engine/bin/libtyra.a` only if that archive is missing.

From Windows, `C:\Users\ananb\ps2-racer\build.cmd` calls the same script. Do not run `docker` or `make` from Windows.

## Controls

| Input | On foot | In the car | At the bench |
|-------|---------|------------|--------------|
| Left stick | Walk (first person: forward/back + strafe) | Steer | Move the draw cursor |
| Right stick | Look | Look | Orbit the table |
| R2 / L2 | | Gas / brake | |
| Cross | Jump | | |
| Triangle | Enter the car (driver's door, left side; a ring marks it) or the bench | Exit (out of the driver's door) | Exit |
| Square | | Snap a part on | Hold and trace the arm |
| Circle | | Weld (1 wax) standing at the car; seated: lock / free the anti-roll bars | Copy the part (2 wax) |
| L1 | | Torch a weld | Put a pack part on the table |
| R1 | | Cycle the corner | |
| Select | First / third person | Driver's seat / chase camera | |
| Start | | | Hide or show the instructions |
| D-pad | | | Up/down picks the arm, left/right sets the width |

## Layout

```
src/  inc/       Game code
res/             Runtime assets
scripts/         Docker build, clean, permissions, PCSX2 launch
patches/         Tyra fixes applied by build.sh
vendor/tyra/     Tyra engine (git submodule)
tutorial.txt     Build rules for people and agents
```
