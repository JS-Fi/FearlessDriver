#!/usr/bin/env bash
# Learn from the drives that are over.   learn_after_drive.sh [--dry-run]
# Exit: 0 the learned file changed (deployed), 10 nothing new or unchanged, other = error.
# A real run fetches the logs and the PC's learned file and may deploy; --dry-run never contacts the PC.
# Paths/overrides: FD_DATA_DIR (data/learn), FD_LOGS_DIR (data/pc/logs), FD_FAKE_PC_DIR (a local folder is the PC),
# FD_LEARN_AUTO (python3 -m brain.learn.auto), FD_LEARN_DATASET (python3 -m brain.dataset),
# FD_FETCH_LOGS (tools/fetch_logs.sh; skipped when FD_FAKE_PC_DIR is set and this is not).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_pc.sh"

DRY=0
case "${1:-}" in
  "") ;;
  --dry-run) DRY=1 ;;
  *) echo "usage: learn_after_drive.sh [--dry-run]" >&2; exit 2 ;;
esac

DATA_DIR="${FD_DATA_DIR:-$REPO_ROOT/data/learn}"
LOGS_DIR="${FD_LOGS_DIR:-$REPO_ROOT/data/pc/logs}"
read -r -a AUTO <<<"${FD_LEARN_AUTO:-python3 -m brain.learn.auto}"
read -r -a DATASET <<<"${FD_LEARN_DATASET:-python3 -m brain.dataset}"
CLOSE_AFTER=600 # seconds a log that is not the newest must be untouched to count as closed
STATS_CLOSE_AFTER=180 # the newest log: last line is the closing log_stats event and untouched this long (log_stats is also written every 60 s while open)
STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_LOG="$DATA_DIR/learn_after_drive.log"
PROCESSED="$DATA_DIR/processed.txt"

fd_lock learn "$DATA_DIR"
mkdir -p "$DATA_DIR/reports"
touch "$PROCESSED"

note() { printf '%s dry=%s %s\n' "$(date '+%Y-%m-%d %H:%M:%S')" "$DRY" "$*" >>"$RUN_LOG"; }
fail() { echo "error: $*" >&2; note "error: $*"; exit "${2:-1}"; }
mtime() { stat -f %m "$1" 2>/dev/null || stat -c %Y "$1"; }
fsize() { stat -f %z "$1" 2>/dev/null || stat -c %s "$1"; }

# 0a. Crash recovery: an earlier run left a pending decision (decide wrote it, the commit never ran).
NEXT="$DATA_DIR/next_weights.lua"
if [[ $DRY -eq 0 && -f "$NEXT.state.json" ]]; then
  PENDING_REMOTE="$(pc_dir)/lua/common/fearless/passnet_weights.lua"
  if [[ -f "$NEXT" && "$(sha_remote "$PENDING_REMOTE")" == "$(sha_local "$NEXT")" ]]; then
    note "recovery: the PC already has $NEXT; committing its pending state first"
    "${AUTO[@]}" commit "$NEXT.state.json" || fail "recovery: the registry commit of an earlier deploy failed"
  else
    note "recovery: dropping a stale pending decision (the PC does not hold $NEXT)"
  fi
  rm -f "$NEXT" "$NEXT.state.json"
fi

# 0. A real run fetches first: new logs only exist on the PC until then.
if [[ $DRY -eq 0 ]]; then
  if [[ -n "${FD_FETCH_LOGS:-}" ]]; then
    "$FD_FETCH_LOGS" || fail "fetching the logs failed"
  elif [[ -z "${FD_FAKE_PC_DIR:-}" ]]; then
    "$REPO_ROOT/tools/fetch_logs.sh" || fail "fetching the logs failed"
  fi
fi

# 1. Closed logs: an end event on the last line; the newest log with a closing log_stats event on its last line,
#    untouched for 3 min; or any log untouched for 10 min that is not the newest of the folder.
shopt -s nullglob
logs=("$LOGS_DIR"/*.jsonl)
if [[ ${#logs[@]} -eq 0 ]]; then
  echo "no new closed log (no logs in $LOGS_DIR)"
  exit 10
fi
newest="" newest_m=-1
for f in "${logs[@]}"; do
  m="$(mtime "$f")"
  if [[ $m -gt $newest_m || ( $m -eq $newest_m && "$f" > "$newest" ) ]]; then newest="$f"; newest_m=$m; fi
done
now="$(date +%s)"
closed=() new=() new_lines=()
for f in "${logs[@]}"; do
  m="$(mtime "$f")"
  last="$(tail -n 1 "$f")"
  if grep -Eq '"type" *: *"end"' <<<"$last" \
    || { [[ "$f" != "$newest" ]] && [[ $((now - m)) -ge $CLOSE_AFTER ]]; } \
    || { grep -Eq '"event" *: *"log_stats"' <<<"$last" && [[ $((now - m)) -ge $STATS_CLOSE_AFTER ]]; }; then
    closed+=("$f")
    line="$(basename "$f") $(fsize "$f")"
    if ! grep -Fxq -- "$line" "$PROCESSED"; then new+=("$f"); new_lines+=("$line"); fi
  fi
done
if [[ ${#new[@]} -eq 0 ]]; then
  echo "no new closed log"
  exit 10
fi
echo "${#new[@]} new closed log(s) of ${#closed[@]} closed"

# 2. The PC's learned file (a missing one is fine).
CURRENT="$DATA_DIR/pc_current.lua"
if [[ $DRY -eq 0 ]]; then
  REMOTE="$(pc_dir)/lua/common/fearless/passnet_weights.lua"
  if [[ "$(sha_remote "$REMOTE")" == "none" ]]; then
    rm -f "$CURRENT"
  else
    pc_get "$REMOTE" "$CURRENT" || fail "cannot fetch the PC's learned file"
  fi
fi
if [[ $DRY -eq 1 && ! -f "$CURRENT" ]]; then
  # No fetched copy yet: the PC runs what the last code sync put there, the repo's shipped file.
  CURRENT="$REPO_ROOT/mod/fearless_driver/lua/common/fearless/passnet_weights.lua"
  echo "dry-run: no fetched PC file, using the repo's shipped one as a stand-in"
fi
# The deploy replaces the PC file only if it is still the one decided on (a hand swap is a found champion in decide).
CURRENT_SHA=none
[[ -f "$CURRENT" ]] && CURRENT_SHA="$(sha_local "$CURRENT")"

# 3. Dataset from all closed logs (it is rebuilt as a whole), then the decision.
cd "$REPO_ROOT"
"${DATASET[@]}" "${closed[@]}" --out "$DATA_DIR" >"$DATA_DIR/dataset.out" 2>&1 \
  || { tail -n 20 "$DATA_DIR/dataset.out" >&2; fail "dataset build failed (see $DATA_DIR/dataset.out)"; }
REPORT="$DATA_DIR/reports/$STAMP.md"
rm -f "$NEXT" "$NEXT.state.json"
decide=("${AUTO[@]}" decide --data "$DATA_DIR" --models "$DATA_DIR/models" --current "$CURRENT" --out "$NEXT" --report "$REPORT")
[[ $DRY -eq 1 ]] && decide+=(--dry-run)
status=0
"${decide[@]}" || status=$?

mark_processed() { printf '%s\n' "${new_lines[@]}" >>"$PROCESSED"; }
case $status in
  10)
    [[ $DRY -eq 1 ]] || mark_processed
    echo "decision: unchanged (report $REPORT)"
    note "unchanged, ${#new[@]} new log(s), report $REPORT"
    exit 10 ;;
  0) ;;
  *) fail "decide failed with exit $status" ;;
esac

# 4. Changed: deploy, then commit the registry state; logs count as processed only after both.
if [[ $DRY -eq 1 ]]; then
  echo "decision: changed, would deploy $NEXT (dry-run; report $REPORT)"
  note "would deploy, ${#new[@]} new log(s), report $REPORT"
  exit 0
fi
dstatus=0
"$REPO_ROOT/tools/deploy_learned.sh" "$NEXT" --expect "$CURRENT_SHA" || dstatus=$?
if [[ $dstatus -eq 6 ]]; then
  # The PC's code does not load this file (e.g. a format 2 challenger on an older PC): not an error loop.
  msg="waiting for a code sync: the PC's code does not load this file"
  printf '\n%s\n' "$msg" >>"$REPORT"
  mark_processed
  rm -f "$NEXT" "$NEXT.state.json"
  echo "$msg (report $REPORT)"
  note "$msg, ${#new[@]} new log(s) marked processed, no commit, report $REPORT"
  exit 10
fi
[[ $dstatus -eq 0 ]] || fail "deploy_learned.sh failed with exit $dstatus (logs stay unprocessed)" "$dstatus"
"${AUTO[@]}" commit "$NEXT.state.json" \
  || fail "deployed, but the registry commit failed: the PC file and state.json now differ; fix before the next run"
mark_processed
echo "decision: changed and deployed (report $REPORT)"
note "deployed, ${#new[@]} new log(s), report $REPORT"
exit 0
