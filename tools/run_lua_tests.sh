#!/usr/bin/env bash
# Parallel runner for the offline Lua test suite.
# Usage: tools/run_lua_tests.sh [-j N] [-t SECONDS] [module ...]
# Without modules, runs every tests/lua/test_*.lua. Modules are spread over N
# worker processes (largest files first, greedy to the least-loaded worker).
set -u

JOBS=6
TIMEOUT=3000
while getopts "j:t:h" opt; do
  case "$opt" in
    j) JOBS="$OPTARG" ;;
    t) TIMEOUT="$OPTARG" ;;
    *) echo "usage: $0 [-j N] [-t SECONDS] [module ...]" >&2; exit 2 ;;
  esac
done
shift $((OPTIND - 1))
case "$JOBS" in ''|*[!0-9]*|0) echo "error: -j needs a positive integer" >&2; exit 2 ;; esac
case "$TIMEOUT" in ''|*[!0-9]*|0) echo "error: -t needs a positive integer" >&2; exit 2 ;; esac

cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || exit 2

# Resolve module list.
mods=()
if [[ $# -eq 0 ]]; then
  for f in tests/lua/test_*.lua; do mods+=("$(basename "$f" .lua)"); done
else
  for m in "$@"; do
    m="${m%.lua}"
    if [[ ! -f "tests/lua/$m.lua" ]]; then
      echo "error: test module not found: tests/lua/$m.lua" >&2
      exit 2
    fi
    mods+=("$m")
  done
fi
[[ ${#mods[@]} -gt 0 ]] || { echo "error: no test modules" >&2; exit 2; }
[[ $JOBS -le ${#mods[@]} ]] || JOBS=${#mods[@]}

# Sort by size descending, then assign greedily to the least-loaded worker.
sorted=()
while IFS= read -r line; do sorted+=("${line#* }"); done < <(
  for m in "${mods[@]}"; do echo "$(stat -f %z "tests/lua/$m.lua") $m"; done | sort -rn
)
loads=(); assign=(); counts=()
for ((w = 0; w < JOBS; w++)); do loads[w]=0; assign[w]=""; counts[w]=0; done
for m in "${sorted[@]}"; do
  size=$(stat -f %z "tests/lua/$m.lua")
  best=0
  for ((w = 1; w < JOBS; w++)); do
    if [[ ${loads[w]} -lt ${loads[best]} ]]; then best=$w; fi
  done
  loads[best]=$((loads[best] + size))
  assign[best]="${assign[best]} $m"
  counts[best]=$((counts[best] + 1))
done

LOGDIR="$(mktemp -d "${TMPDIR:-/tmp}/lua_tests.XXXXXX")"
pids=()
cleanup() {
  for p in "${pids[@]:-}"; do [[ -n "$p" ]] && kill "$p" 2>/dev/null; done
  echo; echo "interrupted; killed own workers. Logs: $LOGDIR" >&2
  exit 130
}
trap cleanup INT TERM

start=$SECONDS
for ((w = 0; w < JOBS; w++)); do
  # shellcheck disable=SC2086
  perl -e 'alarm shift; exec @ARGV' "$TIMEOUT" luajit tests/lua/run_modules.lua ${assign[w]} \
    >"$LOGDIR/worker$w.log" 2>&1 &
  pids[w]=$!
done

codes=()
for ((w = 0; w < JOBS; w++)); do
  wait "${pids[w]}"; codes[w]=$?
done
trap - INT TERM

total_pass=0; total_fail=0; bad=0
echo "== Workers =="
for ((w = 0; w < JOBS; w++)); do
  log="$LOGDIR/worker$w.log"
  summary=$(grep -E '^[0-9]+ passed, [0-9]+ failed' "$log" | tail -1)
  if [[ -n "$summary" ]]; then
    p=${summary%% passed*}
    f=${summary#*passed, }; f=${f%% failed*}
    total_pass=$((total_pass + p)); total_fail=$((total_fail + f))
  else
    summary="(no result line)"; bad=1
  fi
  [[ ${codes[w]} -eq 0 ]] || bad=1
  echo "worker$w: ${counts[w]} modules | $summary | exit ${codes[w]}"
  [[ ${codes[w]} -eq 142 ]] && echo "  (killed by timeout ${TIMEOUT}s)"
done

echo
echo "== FAIL lines =="
for ((w = 0; w < JOBS; w++)); do
  grep -A2 '^FAIL' "$LOGDIR/worker$w.log" | sed "s/^/[worker$w] /"
  grep -h '^ERROR:' "$LOGDIR/worker$w.log" | sed "s/^/[worker$w] /"
done

echo
echo "TOTAL: $total_pass passed, $total_fail failed"
echo "Wall time: $((SECONDS - start)) s"
echo "Logs: $LOGDIR"
[[ $bad -eq 0 && $total_fail -eq 0 ]] && exit 0
exit 1
