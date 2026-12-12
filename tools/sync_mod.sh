#!/usr/bin/env bash
# Push mod/fearless_driver/ to the PC's unpacked mods folder. Extra args (e.g. --dry-run) go to rsync.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_pc.sh"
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
# The learned weights file belongs to the PC (tools/deploy_learned.sh), never to a code sync:
# the root-anchored exclude keeps rsync from overwriting it and --delete from removing it.
WEIGHTS="lua/common/fearless/passnet_weights.lua"
rsync -av --delete --exclude "/$WEIGHTS" "$@" "$SRC/" "$PC_USER@$PC_HOST:$DEST/"
# Seed the repo copy only when the PC has none yet (not on a dry run).
if [[ " $* " != *" --dry-run "* && " $* " != *" -n "* ]]; then
  # One lock for every writer of the learned file: the check and the put happen under the deploy lock.
  fd_lock deploy "${FD_DATA_DIR:-$REPO_ROOT/data/learn}"
  if [[ "$(sha_remote "$DEST/$WEIGHTS")" == "none" ]]; then
    pc_put "$SRC/$WEIGHTS" "$DEST/$WEIGHTS"
    echo "seeded $WEIGHTS from the repo (the PC had none)"
  fi
  fd_unlock
fi
