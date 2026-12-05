#!/usr/bin/env bash
# Build dist/fearless_driver_<version>.zip: the mod as BeamNG loads it from mods/
# (lua/ and scripts/ at the zip's root). The version is read from the GE main
# extension. Run from anywhere; the zip is rebuilt from scratch every time.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/mod/fearless_driver"
VERSION="$(sed -n 's/^local MOD_VERSION = "\(.*\)"$/\1/p' "$SRC/lua/ge/extensions/fearless/main.lua")"
if [ -z "$VERSION" ]; then
  echo "build_release: MOD_VERSION not found in main.lua" >&2
  exit 1
fi

mkdir -p "$ROOT/dist"
OUT="$ROOT/dist/fearless_driver_${VERSION}.zip"
rm -f "$OUT"
(cd "$SRC" && zip -qrX "$OUT" lua scripts -x '*.DS_Store')
echo "$OUT"
unzip -l "$OUT" | tail -1
