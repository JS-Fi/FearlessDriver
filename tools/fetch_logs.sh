#!/usr/bin/env bash
# Pull the mod's logs from the PC into data/pc/.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_common.sh"
: "${PC_HOST:?}" "${PC_USER:?}" "${BEAMNG_USER_DIR:?}"

mkdir -p "$REPO_ROOT/data/pc"
# fearless/ (0.3.0+) and rajalla/ (pre-0.3.0 builds). A missing folder is skipped;
# any other transfer failure stops the script.
fetched=0
for dir in fearless rajalla; do
  remote="$BEAMNG_USER_DIR/$dir"
  # test -d exits 1 when the folder is missing; ssh exits 255 on connection errors.
  status=0
  "${SSH_CMD[@]}" "$PC_USER@$PC_HOST" "test -d $(printf '%q' "$remote")" || status=$?
  if [[ $status -eq 0 ]]; then
    rsync -av "$@" "$PC_USER@$PC_HOST:$remote/" "$REPO_ROOT/data/pc/"
    fetched=$((fetched + 1))
  elif [[ $status -eq 1 ]]; then
    echo "skip: $remote does not exist on the PC"
  else
    echo "error: cannot check $remote on the PC (ssh exit $status)" >&2
    exit "$status"
  fi
done
if [[ $fetched -eq 0 ]]; then
  echo "no log folders found on the PC" >&2
fi
