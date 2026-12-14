#!/usr/bin/env bash
# Put a learned weights file on the PC, safely.   deploy_learned.sh FILE | --rollback [--dry-run] [--expect SHA|none]
# --expect: the sha256 the PC's file must have now (the copy the caller just fetched and decided on); without it,
#           state.json pc_sha256 (the file last deployed) is the expectation. An empty table (return {}) = the rules drive.
# Exit: 0 ok (or dry-run ok), 2 usage/error, 3 the PC's file is not the one last deployed or fetched (also checked
#       again right before the rename), 4 the upload or read-back does not match (a bad upload is never renamed
#       into place; a bad read-back puts the previous file back), 5 lock held, 6 the PC's code refuses the file
#       or the file is not a plain data table.
# Paths: FD_DATA_DIR (default data/learn); FD_FAKE_PC_DIR makes the PC a local folder (tests).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/_pc.sh"

die() { echo "error: $*" >&2; exit "${2:-2}"; }

FILE="" ROLLBACK=0 DRY=0 EXPECT=""
while [[ $# -gt 0 ]]; do
  a="$1"; shift
  case "$a" in
    --rollback) ROLLBACK=1 ;;
    --dry-run) DRY=1 ;;
    --expect) [[ $# -gt 0 ]] || die "--expect needs a sha256 or none"; EXPECT="$1"; shift ;;
    -*) die "unknown option $a" ;;
    *) [[ -z "$FILE" ]] || die "one FILE only"; FILE="$a" ;;
  esac
done
if [[ $ROLLBACK -eq 1 && -n "$FILE" ]] || [[ $ROLLBACK -eq 0 && -z "$FILE" ]]; then
  die "usage: deploy_learned.sh FILE | --rollback [--dry-run]"
fi

DATA_DIR="${FD_DATA_DIR:-$REPO_ROOT/data/learn}"
fd_lock deploy "$DATA_DIR"
DEPLOYED="$DATA_DIR/deployed"
mkdir -p "$DEPLOYED"

if [[ $ROLLBACK -eq 1 ]]; then
  FILE=""
  for f in "$DEPLOYED"/*_prev.lua; do if [[ -f "$f" ]]; then FILE="$f"; fi; done # names sort by time
  [[ -n "$FILE" ]] || die "nothing to roll back to (no $DEPLOYED/*_prev.lua)"
  echo "rollback to $FILE"
fi
[[ -f "$FILE" ]] || die "$FILE does not exist"

PCDIR="$(pc_dir)"
REMOTE="$PCDIR/lua/common/fearless/passnet_weights.lua"
REMOTE_DIR="$PCDIR/lua/common/fearless"
WORK="$(mktemp -d "${TMPDIR:-/tmp}/fd_deploy.XXXXXX")"
trap 'rm -rf "$WORK"; fd_unlock' EXIT

# 0. Only a plain declarative table goes to the PC: code with side effects must never be put there.
status=0
out="$(cd "$REPO_ROOT" && python3 -c 'import sys
from brain.learn.luatable import parse
parse(open(sys.argv[1]).read())' "$FILE" 2>&1)" || status=$?
if [[ $status -ne 0 ]]; then
  die "not a plain data table (${out:-parse exit $status})" 6
fi

# 1. The real loader of the code the PC runs must accept the file.
command -v luajit >/dev/null 2>&1 || die "luajit is not installed (needed to check the file)"
pc_get "$REMOTE_DIR/passnet.lua" "$WORK/passnet.lua" || die "cannot read the PC's passnet.lua"
cat >"$WORK/check.lua" <<'LUA'
local PN = dofile(arg[1])
local ok, tbl = pcall(dofile, arg[2])
if not ok then print("cannot read file: " .. tostring(tbl)) os.exit(1) end
if type(tbl) == "table" and next(tbl) == nil then os.exit(0) end -- the rules drive (vown: why ~= nil, model off)
-- (a format 2 file carries a champion and a challenger: the same loader vown uses, PN.loadFile)
local model, why = (PN.loadFile or PN.load)(tbl)
if not model then print(tostring(why)) os.exit(1) end
LUA
status=0
out="$(perl -e 'alarm 30; exec @ARGV' luajit "$WORK/check.lua" "$WORK/passnet.lua" "$FILE" 2>&1)" || status=$?
if [[ $status -ne 0 ]]; then
  die "the PC's code does not load this file (${out:-luajit exit $status})" 6
fi

# 2. The PC's file must be the one we last deployed or fetched.
NEW_SHA="$(sha_local "$FILE")"
PC_SHA="$(sha_remote "$REMOTE")"
STATE="$DATA_DIR/state.json"
if [[ -n "$EXPECT" ]]; then
  if [[ "$EXPECT" != "$PC_SHA" ]]; then
    echo "error: the PC's learned file changed after it was fetched" >&2
    echo "  PC file sha256: $PC_SHA" >&2
    echo "  expected:       $EXPECT" >&2
    exit 3
  fi
elif [[ -f "$STATE" ]]; then
  KNOWN="$(python3 -c 'import json,sys
d=json.load(open(sys.argv[1]))
v=d.get("pc_sha256","@absent") if isinstance(d,dict) else "@absent"
print("none" if v is None else v)' "$STATE")"
  if [[ "$KNOWN" != "@absent" && "$KNOWN" != "$PC_SHA" ]]; then
    echo "error: the PC's learned file was changed outside the tools" >&2
    echo "  PC file sha256:       $PC_SHA" >&2
    echo "  state.json pc_sha256: $KNOWN" >&2
    exit 3
  fi
fi
if [[ $DRY -eq 1 ]]; then
  echo "dry-run ok: would put $FILE (sha256 $NEW_SHA) over the PC file (sha256 $PC_SHA)"
  exit 0
fi

# 3. Keep the previous file, put the new one under a temp name, rename atomically, read back.
STAMP="$(date +%Y%m%d_%H%M%S)"
n=0
while :; do
  SEQ="$STAMP"_"$(printf '%03d' "$n")"
  [[ -e "$DEPLOYED/$SEQ.lua" || -e "$DEPLOYED/${SEQ}_prev.lua" ]] || break
  n=$((n + 1))
done
PREV=""
if [[ "$PC_SHA" != "none" ]]; then
  PREV="$DEPLOYED/${SEQ}_prev.lua"
  pc_get "$REMOTE" "$PREV" || die "cannot copy the PC's current file"
  [[ "$(sha_local "$PREV")" == "$PC_SHA" ]] || { rm -f "$PREV"; die "the copy of the PC's current file differs from it"; }
fi

# put_atomic LOCAL SHA [LIVE_SHA]: put LOCAL under a temp name, check the temp's sha256, check the live file still
# has LIVE_SHA (when given), rename, read back. Returns 0 the PC holds the file; 1 the read-back differs (the live
# file was replaced); 2 the upload did not verify or the rename failed (the live file untouched, temp removed);
# 3 the live file is not LIVE_SHA any more (untouched, temp removed).
put_atomic() {
  local tmp="$REMOTE_DIR/.passnet_weights.lua.tmp.$$" back live
  local qtmp qremote
  qtmp="$(printf '%q' "$tmp")"
  qremote="$(printf '%q' "$REMOTE")"
  pc_put "$1" "$tmp" || { pc_run "rm -f $qtmp" || true; return 2; }
  if [[ "${FD_TEST_CORRUPT:-}" == "1" && -n "${FD_FAKE_PC_DIR:-}" && "$1" == "$FILE" ]]; then
    pc_run "echo corrupt >> $qtmp" # test hook: the put copy is damaged
  fi
  back="$(sha_remote "$tmp")"
  if [[ "$back" != "$2" ]]; then pc_run "rm -f $qtmp" || true; return 2; fi
  if [[ "${FD_TEST_SWAP_LIVE:-}" == "1" && -n "${FD_FAKE_PC_DIR:-}" && "$1" == "$FILE" ]]; then
    pc_run "echo swapped >> $qremote" # test hook: someone replaces the live file before the rename
  fi
  if [[ -n "${3:-}" ]]; then
    live="$(sha_remote "$REMOTE")"
    if [[ "$live" != "$3" ]]; then pc_run "rm -f $qtmp" || true; return 3; fi
  fi
  pc_run "mv -f $qtmp $qremote" || { pc_run "rm -f $qtmp" || true; return 2; }
  if [[ "${FD_TEST_CORRUPT:-}" == "after" && -n "${FD_FAKE_PC_DIR:-}" && "$1" == "$FILE" ]]; then
    pc_run "echo corrupt >> $qremote" # test hook: the renamed file reads back wrong
  fi
  back="$(sha_remote "$REMOTE")"
  [[ "$back" == "$2" ]]
}

rc=0
put_atomic "$FILE" "$NEW_SHA" "$PC_SHA" || rc=$?
if [[ $rc -eq 0 ]]; then
  cp "$FILE" "$DEPLOYED/$SEQ.lua"
  echo "deployed $FILE"
  echo "sha256 $NEW_SHA"
  if [[ $ROLLBACK -eq 1 ]]; then
    echo "note: state.json pc_sha256 (if any) no longer matches the PC: a manual deploy without --expect stops with exit 3; learn_after_drive.sh deploys against the file it fetched" >&2
  fi
  exit 0
fi
if [[ $rc -eq 2 || $rc -eq 3 ]]; then [[ -z "$PREV" ]] || rm -f "$PREV"; fi # nothing was replaced: no stale rollback copy
if [[ $rc -eq 2 ]]; then
  echo "error: the uploaded copy did not verify (or could not be renamed); the PC's file was not touched" >&2
  exit 4
fi
if [[ $rc -eq 3 ]]; then
  echo "error: the PC's learned file changed just before the rename; nothing was replaced" >&2
  exit 3
fi

echo "error: the PC file does not match after the put; putting the previous file back" >&2
if [[ -n "$PREV" ]]; then
  if put_atomic "$PREV" "$PC_SHA" ""; then
    echo "previous file restored (sha256 $PC_SHA)" >&2
  else
    echo "ERROR: restoring the previous file failed too; check $REMOTE by hand (previous copy: $PREV)" >&2
  fi
else
  pc_run "rm -f $(printf '%q' "$REMOTE")" || true
  echo "the PC had no file before; the new one was removed" >&2
fi
exit 4
