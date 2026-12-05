#!/usr/bin/env bash
# Copy the game's Lua sources and UI apps to reference/beamng/ (gitignored) for reading.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"
: "${PC_HOST:?}" "${PC_USER:?}" "${BEAMNG_INSTALL_DIR:?}"

OUT="$REPO_ROOT/reference/beamng"
mkdir -p "$OUT/lua" "$OUT/ui-apps"
rsync -av "$@" "$PC_USER@$PC_HOST:$BEAMNG_INSTALL_DIR/lua/" "$OUT/lua/"
rsync -av "$@" "$PC_USER@$PC_HOST:$BEAMNG_INSTALL_DIR/ui/modules/apps/" "$OUT/ui-apps/"
du -sh "$OUT"
