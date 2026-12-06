#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE="${TYRA_IMAGE:-h4570/tyra}"
mkdir -p bin obj
# Upstream Tyra has no line batcher, and its dep rule calls fmt, which the
# h4570/tyra image does not ship. Apply our patch onto a clean submodule.
# The marker is the newest patch's line depth test; a tree with no patch or an
# older one gets those files reset and the current patch applied, and the
# engine library is rebuilt below.
UTIL=vendor/tyra/engine/inc/renderer/3d/renderer_3d_utility.hpp
if ! grep -q 'lineDepthTest' "$UTIL"; then
  git -C vendor/tyra checkout -- Makefile.base \
    engine/inc/renderer/3d/renderer_3d_utility.hpp \
    engine/src/renderer/3d/renderer_3d_utility.cpp
  git -C vendor/tyra apply --whitespace=nowarn "$PWD/patches/tyra-line-batch.patch"
  rm -f vendor/tyra/engine/bin/libtyra.a
fi
# Second patch: a VU1 cull program that takes quads (4 vertices in, two
# triangles out) for the ground, selected by StaPipInfoBag::quadInput.
BAG=vendor/tyra/engine/inc/renderer/3d/pipeline/static/core/bag/stapip_info_bag.hpp
if ! grep -q 'quadInput' "$BAG"; then
  ST=engine/inc/renderer/3d/pipeline/static/core
  SS=engine/src/renderer/3d/pipeline/static/core
  git -C vendor/tyra checkout -- $ST/bag/stapip_info_bag.hpp \
    $ST/stapip_program_name.hpp $ST/stapip_programs_repository.hpp \
    $ST/stapip_vu1_program.hpp $SS/stapip_programs_repository.cpp \
    $SS/stapip_qbuffer_renderer.cpp $SS/stapip_vu1_program.cpp
  rm -f vendor/tyra/$ST/programs/cull/stapip_cull_cq_vu1_program.hpp \
    vendor/tyra/$SS/programs/cull/stapip_cull_cq_vu1.vclpp \
    vendor/tyra/$SS/programs/cull/stapip_cull_cq_vu1_program.cpp
  git -C vendor/tyra apply --whitespace=nowarn "$PWD/patches/tyra-quad-cull.patch"
  rm -f vendor/tyra/engine/bin/libtyra.a \
    vendor/tyra/engine/bin/extra_cflags.stamp
fi
# Third patch: RACER_PROFILE plumbing counters. The header is the marker.
# A normal build leaves the counters compiled out.
PROF=vendor/tyra/engine/inc/debug/tyra_prof.hpp
if ! grep -q 'tyra_prof_vif1_wait' "$PROF" 2>/dev/null; then
  git -C vendor/tyra apply --whitespace=nowarn "$PWD/patches/tyra-instrument.patch"
  rm -f vendor/tyra/engine/bin/libtyra.a \
    vendor/tyra/engine/bin/extra_cflags.stamp
fi
# Fourth patch: no frame sleeps, no boot audio, splash and pad asserts are
# options. Applied after the instrument patch (it edits that patch's
# switchThread counter).
FRAME=vendor/tyra/engine/inc/engine.hpp
if ! grep -q 'showSplash' "$FRAME"; then
  git -C vendor/tyra apply --whitespace=nowarn "$PWD/patches/tyra-frame.patch"
  rm -f vendor/tyra/engine/bin/libtyra.a \
    vendor/tyra/engine/bin/extra_cflags.stamp
fi
# Fifth patch: one ground submission. Untextured packets skip the GIF
# wait (issue #182 stays when a texture is bound). render() can defer
# flushBuffers until endRender(), and a packet still sends every 8
# qbuffers so the 128-qword packet cannot overflow. Applied last: the
# quad and instrument patches also edit the qbuffer renderer.
CORE=vendor/tyra/engine/inc/renderer/3d/pipeline/static/core/stapip_core.hpp
if ! grep -q 'setDeferFlush' "$CORE"; then
  git -C vendor/tyra apply --whitespace=nowarn "$PWD/patches/tyra-ground.patch"
  rm -f vendor/tyra/engine/bin/libtyra.a \
    vendor/tyra/engine/bin/extra_cflags.stamp
fi
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
  -e EXTRA_CFLAGS="${EXTRA_CFLAGS:-}" \
  -v "$(pwd)":/src -w /src "$IMAGE" \
  bash -lc 'set -e
    WANT="${EXTRA_CFLAGS:-}"
    STAMP=vendor/tyra/engine/bin/extra_cflags.stamp
    HAVE=""
    if [ -f "$STAMP" ]; then HAVE="$(cat "$STAMP")"; fi
    if [ ! -f vendor/tyra/engine/bin/libtyra.a ] || [ "$HAVE" != "$WANT" ]; then
      echo "==> engine (EXTRA_CFLAGS changed: [$HAVE] -> [$WANT])"
      # Recipes do not notice CFLAGS-only changes, so a stamp mismatch
      # must wipe objects or the archive is just re-linked from old .o files.
      make clean-engine
      make build-engine
      mkdir -p vendor/tyra/engine/bin
      printf "%s\n" "$WANT" > "$STAMP"
      rm -rf obj/*
    fi
    echo "==> game"
    make
  '
ls -lh bin/racer.elf
GAMES="/mnt/c/Users/ananb/Documents/PCSX2/games"
if [ -z "${EXTRA_CFLAGS:-}" ] && [ -d /mnt/c/Users/ananb/Documents/PCSX2 ]; then
  mkdir -p "$GAMES"
  cp -f bin/racer.elf "$GAMES/racer.elf"
  echo "copied to $GAMES/racer.elf"
fi
