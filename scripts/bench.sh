#!/usr/bin/env bash
# Frame-time benchmark: scripted dozer dig, then the dozer reverses away while
# the camera looks back at the worked lane (dug terrain in the coarse ring),
# the case that showed frame spikes after the edited-terrain LOD fix.
#
#   ./scripts/bench.sh build NAME [extra cflags]  build bin/racer_bench_NAME.elf
#   ./scripts/bench.sh run   NAME [seconds]       run it in PCSX2, print results
#   ./scripts/bench.sh show  LOG                  print results of a saved log
#
# extra cflags: -DRACER_TERRAIN_FP puts the camera near the dozer (seat-like)
# instead of the chase view. Runs need the box PCSX2 harness (BENCH_HARNESS,
# default /workspace/m14_work/run1.sh) and are serialised with
# flock /workspace/pcsx2.lock. Output goes to BENCH_OUT (default bench_out/).
# The game prints one BENCH line per ~5 s window plus a running total; see
# inc/racer_bench.hpp. Compare "slow" (frames over 17.5 ms) and the ground /
# machine section averages between two builds.
set -euo pipefail
cd "$(dirname "$0")/.."
cmd="${1:-}"; name="${2:-}"
out="${BENCH_OUT:-bench_out}"
show() {
  grep -a "BENCH w" "$1" | sed -E 's/^\[ *[0-9.]+\] //'
  echo "--- total"
  grep -a "BENCH total" "$1" | tail -1 | sed -E 's/^\[ *[0-9.]+\] //'
}
case "$cmd" in
  build)
    [ -n "$name" ] || { echo "usage: $0 build NAME [cflags]"; exit 1; }
    shift 2
    ./scripts/build-variant.sh "bench_$name" -DRACER_TEST_DOZER -DRACER_TERRAIN_AWAY -DRACER_BENCH "$@"
    ;;
  run)
    [ -n "$name" ] || { echo "usage: $0 run NAME [seconds]"; exit 1; }
    secs="${3:-85}"
    mkdir -p "$out"
    elf="$PWD/bin/racer_bench_$name.elf"
    [ -f "$elf" ] || { echo "no $elf; build it first"; exit 1; }
    flock /workspace/pcsx2.lock "${BENCH_HARNESS:-/workspace/m14_work/run1.sh}" "$elf" "$secs" "$out/$name" 33 61 80 >/dev/null
    show "$out/$name.emulog.txt"
    ;;
  show)
    show "$name"
    ;;
  *)
    sed -n '2,17p' "$0"; exit 1;;
esac
