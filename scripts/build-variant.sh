#!/usr/bin/env bash
# Build a test/profile variant into bin/racer_<name>.elf, e.g.
#   ./scripts/build-variant.sh scoop -DRACER_TEST_SCOOP
#   ./scripts/build-variant.sh dump -DRACER_TEST_DUMP
# Game objects are rebuilt with the extra flags, then cleared again (and
# bin/racer.elf removed) so the next plain ./scripts/build.sh relinks the
# normal game.
set -euo pipefail
cd "$(dirname "$0")/.."
if [ $# -lt 2 ]; then
  echo "usage: $0 <name> <cflags...>"
  exit 1
fi
NAME="$1"
shift
rm -rf obj/* bin/racer.elf
EXTRA_CFLAGS="$*" ./scripts/build.sh
cp -f bin/racer.elf "bin/racer_${NAME}.elf"
rm -rf obj/* bin/racer.elf
ls -lh "bin/racer_${NAME}.elf"
