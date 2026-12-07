#!/usr/bin/env bash
# Build a bootable PS2 ISO9660 disc image (Level 1, 8.3 names) from an ELF.
# Usage: scripts/make-iso.sh <elf> <out.iso>
# The disc boots SLUS_999.99 via SYSTEM.CNF (NTSC, BOOT2 = cdrom0:\SLUS_999.99;1).
# The game embeds its IRX modules and assets, so the ISO is just the ELF + CNF.
set -euo pipefail
if [ $# -ne 2 ]; then
  echo "usage: $0 <elf> <out.iso>" >&2
  exit 2
fi
ELF=$(readlink -f "$1")
OUT=$(readlink -f "$2")
if [ ! -f "$ELF" ]; then
  echo "error: ELF not found: $1" >&2
  exit 1
fi

MKISOFS=$(command -v mkisofs || command -v genisoimage || true)
if [ -z "$MKISOFS" ]; then
  echo "error: mkisofs or genisoimage is required" >&2
  exit 1
fi

ROOT=$(mktemp -d)
cleanup() { rm -rf "$ROOT"; }
trap cleanup EXIT

cp "$ELF" "$ROOT/SLUS_999.99"
python3 - "$ROOT/SYSTEM.CNF" << 'PY'
from pathlib import Path
import sys
Path(sys.argv[1]).write_bytes(
    b"BOOT2 = cdrom0:\\SLUS_999.99;1\r\nVER = 1.00\r\nVMODE = NTSC\r\n"
)
PY

"$MKISOFS" -o "$OUT" \
  -iso-level 1 \
  -sysid "PLAYSTATION" \
  -volid "RACER" \
  -appid "PLAYSTATION" \
  -pad \
  "$ROOT"

echo "wrote $OUT ($(wc -c < "$OUT") bytes)"
