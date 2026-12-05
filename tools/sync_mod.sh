#!/usr/bin/env bash
# Push mod/fearless_driver/ to the PC's unpacked mods folder. Extra args (e.g. --dry-run) go to rsync.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"
: "${PC_HOST:?}" "${PC_USER:?}" "${BEAMNG_USER_DIR:?}"

SRC="$REPO_ROOT/mod/fearless_driver"
if [[ ! -d "$SRC" ]]; then
  echo "error: $SRC does not exist" >&2
  exit 1
fi
DEST="$BEAMNG_USER_DIR/mods/unpacked/fearless_driver"
OLD_DEST="$BEAMNG_USER_DIR/mods/unpacked/rajalla"
# The pre-0.3.0 mod folder would load a second copy with the old bindings. Never deleted here.
if "${SSH_CMD[@]}" "$PC_USER@$PC_HOST" "test -d $(printf '%q' "$OLD_DEST")"; then
  echo "WARNING: the old mod folder $OLD_DEST exists on the PC." >&2
  echo "         Remove it by hand, or the game loads a second copy with the old bindings." >&2
fi
"${SSH_CMD[@]}" "$PC_USER@$PC_HOST" mkdir -p "$DEST"
rsync -av --delete "$@" "$SRC/" "$PC_USER@$PC_HOST:$DEST/"
