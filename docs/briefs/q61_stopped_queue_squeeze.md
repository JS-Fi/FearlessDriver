# Brief: queue 61 — stuck behind a stopped car that pokes into the own lane

Read HANDOFF.md first (queue item 61). Customer game test 2026-12-05 ~21:20, mod 0.4.16, map Earth.
Log: `data/pc/logs/beamng_earth_20261205_212053.jsonl` (gitignored, read it with python; events have `event`/`name`,
`ge_t`). The own AI stood ~50 s (ge_t ~218–270) until the owner took over.

## What the log shows
- Two-way road, `hw` 4 (one 4 m lane per direction; right-hand traffic, own lane d > 0). Own car (scintilla, ~2 m wide)
  stands at d ≈ 1.5–1.66.
- The oncoming lane holds a standing queue: track 25354 (oncoming, d −2.4, later class "parked"), 25985 (oncoming,
  d −2.0), and track 25826 (dir "same", class "lead"/"stopped", v 0, width 2.12, len 4.74) at d −1.17 (ge_t 216–240,
  right edge ≈ −0.1, i.e. not in our lane at all) and later d −0.45 (ge_t 246+, right edge ≈ +0.61, ~0.6 m into
  our lane), 9–12 m ahead. Track 25848 (a turning/crossing car) also stood at d −0.8 for a while, then left.
- Our lane right of the car is free: with hw 4 the own body could move to d ≈ 2.3–2.5 and clear 25826 by ≥ 0.6 m
  without leaving the asphalt.
- What kept us standing (filter the events `lead`, `dec`, `pass`, `evade`, `veh_guard`, `tr_car` for ge_t 214–270):
  1. `pass` skip `why = "busy"` (oncoming lane full): correct, no overtake through the oncoming lane.
  2. `evade` for `veh:25826` src "traffic": plan `side "R"`, `off 0.632` → reject `reasons "R:blocked"`, retried ~20
     times (attempt 19 at ge_t 237.9). "blocked" is `fearless/probe` groundStep's scan (`O.scan`, halfWidth + SCAN_MARGIN
     0.6) finding hits along the candidate line. The hit itself is not logged, so we cannot tell whether it was 25826 /
     25848 (a too small offset), the road edge / verge, or something else. Also `pass:25826` → reject `no_gap`.
  3. `lead` hold/free flicker for 25826: `hold gap 0.58` → after LEAD_FREE_T `free` → re-held 0.1 s later
     (vown `VEH.leadHoldIds` / `VEH.leadHoldStep` ~1758–1836, guard `M.leadStop` ~825). So guard.leadStop keeps choosing
     a standing car whose side clearance to our line is ~0.58 m as the lead, and we wait behind it (`dec act wait
     why busy`, `veh_guard reason crossing wait` for 25848/25826).

## Wanted behaviour (owner's decision: bold, crashes acceptable, no needless waiting)
A standing car (v < HOLD_V for a while) that is mostly outside our lane and pokes at most ~1 m into it, with an
oncoming lane that is busy, is driven past **inside our own lane** at a crawl/moderate speed with ≥ sideGap (0.5 m)
clearance to it, using the free width on the right up to the asphalt edge (keep the evader's own edge margins).
Never into the oncoming lane for this. Moving cars, and a crossing car that is still moving, keep today's behaviour.

## Part A — find out (short, in the report ≤ 15 lines)
1. Why is side R `blocked` here: reproduce the geometry in a unit test or reason from the code (candidate offset
   choice in `fearless/evader.lua` ~808–1000: `squeezeOf`, `addCand`, `constraintFor`, `roadHalf`, `passMarginOf`),
   and say what the scan hits with off 0.632 (the obstacle itself? the neighbour? the edge?) and why no larger
   offset / squeeze twin is tried (`M.TWIN_FAIL` lists only empty/anchor).
2. Why guard.leadStop re-picks 25826 right after the hold's release (its corridor vs the hold's sideGap test).

## Part B — implement (smallest change that gives the wanted behaviour)
1. Logging: an evade reject with reason "blocked" carries the nearest scan hit: `hit = {s = metres ahead of the car,
   lat = metres from the candidate line (+ right), h = height}`, rounded to 2 decimals (probe keeps the hit list; the
   evader's reject event adds it). Keep the event size small (one hit).
2. Evasion: when the obstacle is a standing traffic car and the minimal offset is blocked, the evader also tries a
   larger offset on that side up to the lane/asphalt room (or the existing squeeze twin, whichever is the natural fit),
   so the scenario above passes on the right. Do not loosen the probe's margins.
3. Lead: a standing car whose clearance to the planned/evade line is ≥ sideGap and whose body does not cover our line
   is not re-chosen as the lead right after a hold release (no hold/free flicker); a committed evade record for it
   already skips it (VEH.parkSkip) — make sure the scenario reaches that.

## Tests
Add a focused test (new file `tests/lua/test_vown_squeeze_queue.lua` or extend the nearest existing evade/traffic
test; register it in `tests/lua/run_tests.lua` if that file lists tests): the geometry above (hw 4, own at d 1.5,
standing car dir same at d −0.45 width 2.12 len 4.74 ~10 m ahead, oncoming lane occupied by two standing cars, right
side free) → the car does not stand longer than DECIDE_HOLD + 1 s, passes 25826 with ≥ 0.5 m side clearance and stays
d > 0 (own lane). Also: the same car moving at 3 m/s → it is followed as a lead as before. A blocked reject logs `hit`.

## Rules
- Code and comments in English, match the file's style. No new dependencies. Do not touch tools/, docs/ (except this
  brief if needed), README, CHANGELOG, version numbers — the senior does the bump and docs.
- Never run bare `luajit`; use `tools/run_lua_tests.sh` (it puts each run under a time limit), e.g.
  `tools/run_lua_tests.sh -j 6 test_vown_squeeze_queue test_vown_traffic test_vown_evade` (use names that exist), and
  at the end the whole suite `tools/run_lua_tests.sh -j 6` (~10 min; report pass/fail counts). Never `pkill -f`.
- Do not commit; leave the changes in the working tree.
- Budget ~50 commands. If the fix clearly needs much more, stop and report what you found and what is left.

## Report
Part A findings, the changed functions (file:line), the tests added, suite result, anything you were unsure about.
