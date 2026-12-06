# Brief: queue 68 — the own AI hesitates to overtake slow cars (owner: "too cautious")

Read HANDOFF.md first (item 68). Customer game test 2026-12-05 23:00–23:13, mod 0.4.17, map Earth, car sbr.
Log: `data/pc/logs/beamng_earth_20261205_230019.jsonl` (gitignored; python; events `event`, `ge_t`).
The owner took control five times at 20–35 m/s (ge_t 364.1, 441.9, 597.3, 622.1, 757.0) because the AI stayed
behind slow cars on two-way roads (hw 3.0–3.3). Owner's standing preference: bold overtakes everywhere, crashes
acceptable, margins from his own clean passes (memory "boldness over worst-case").

## What the log shows (ge_t 118–779, own AI ~9 min)
- 20 pass starts (`dec kind pass act start`), only 8 `pass phase done`; 9 `pass phase back` (returned behind the
  lead with gap 9–13 m, 1–5 s after the start: ge_t 204, 304, 338, 343, 506, 594, 611(gap 52.8), 756; 564 gap 75.9);
  2 aborts (sight, validate).
- Waiting time attributed to the last non-`prep` wait reason of `dec kind pass act wait`: sight 43 s, **rebuild 40 s**,
  oncoming 25 s, window 17 s, horizon 17 s, gain 10 s, junction 6 s, validate 5 s, no_exit 5 s, divider 2 s.
- Typical loop (e.g. ge_t 354–364): prep → (1.5–2 s) `pass skip why rebuild` + `evade reject pass:<id> reason
  rebuild` → prep → `oncoming` → prep → `rebuild` … The window rebuild throws the pass plan away every ~2 s, and the
  planning starts over (needs another prep → plan cycle).

## Wanted
a. A window rebuild does not discard a pass that is being prepared or planned: the plan is re-solved/re-anchored on
   the new window in the same step (or kept when the rebuild does not change the pass corridor). Find where
   `rebuild` rejects the pass (`fearless/pass.lua`, the pass evader record in vown, `evade reject reason rebuild`).
b. Find what triggers `pass phase back` shortly after the start in these cases (log the trigger: why, ttc, gap to
   oncoming, room ahead of the lead, curvature — whatever the decision reads) and stop needless returns: once the car
   is committed alongside or the pass was started with a valid exit, return only for a real threat (oncoming ttc
   below the existing urgent bound, or the exit closing). Keep 51C's pass_back curvature rule's intent (free oncoming
   lane or ttc ≥ 3 s).
c. Report how `sight`/`oncoming`/`window`/`horizon` waits compare with the owner's own hand passes
   (`python3 -m brain.dataset data/pc/logs --all --no-write`, hand_pass rows: 306 of 558 were "too_cautious", i.e.
   the AI would have refused them): which thresholds the hand passes violate most. Change thresholds only where
   the hand passes clearly show the margin (say which and by how much); otherwise just report.

## Tests
Unit tests (tests/lua: grep `pass` tests, e.g. test_vown_pass*, test_pass*): a window rebuild during prep keeps the
pass (it starts within the usual prep time); a started pass with a clear exit and no oncoming threat does not go back;
an oncoming car with ttc below the urgent bound still sends it back.

## Rules
English code/comments in the file's style; no new dependencies; do not touch tools/, README, CHANGELOG, versions,
HANDOFF.md or PROGRESS.md. Never bare `luajit`: `tools/run_lua_tests.sh` (targeted, then the whole suite
`tools/run_lua_tests.sh -j 6`, ~10 min; report counts). Never `pkill -f`. Do not commit. Budget ~60 commands;
a. first, then b., c. last (c. may be report-only).

## Report
Causes found (≤ 15 lines), changed functions (file:line), tests added, targeted + whole-suite results, open doubts.
