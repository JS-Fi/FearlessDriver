# q166: lane pick returns into a creeping car's lane while passing it

## Goal
Find why, in the `tests/lua/test_vown_drift_lead.lua` setup, the own car (braked to ~11 m/s) that is going round the
slow car 801 switches back into 801's lane when 801 is only ~4 m ahead and almost alongside, and touches it
(seen by the q158 agent around t ~10.9 s; it existed before q158). Fix the root cause minimally and add a
regression test.

## Context
- Scenario (test file above): straight one-way road, two 3.5 m lanes, own car 35 m/s. Car 801 at 1 m/s starts in the
  left lane 230 m ahead and drifts into the own (right) lane from t 1 s to t 5 s; car 802 at 1 m/s stays in the left
  lane 30 m beyond 801. The current test stops when 801 is < 25 m ahead (NEAR), so the contact at t ~10.9 s is not
  checked. Run past that point (e.g. a third test case with NEAR = 0 / run until 14 s or parked) to reproduce.
  `XDBG=1` prints lane pick index, lead, brake action every 0.5 s.
- Lane pick: `mod/fearless_driver/lua/common/fearless/lanepick.lua` (ALAT, lane scoring) and its use in
  `vown.lua` (search `lanePick`, `LP.`). Guard: `guard.lua`. vown.lua is at Lua's 200-local / 60-upvalue limit:
  new helpers go on `VEH.*` / `M.*` tables, not new top-level locals.
- `st.rhd == true` means LEFT-hand traffic in vown. Lateral offset is right-positive.
- Customer line: bold driving, crashes acceptable in general, but a lane change back INTO a car that is just
  ahead/alongside is a plain error. Do not make the car more timid elsewhere (no new speed caps, no longer
  sight requirements).

## Constraints
- Do not touch tools/, data/, PC sync, versions, CHANGELOG, README. No new dependencies.
- Work in your worktree: first `git checkout -B q166 ad7fe38f42ec4ff9d259fcb224721dc1ca23deb8`.
- English code/comments. Commit locally on branch q166 with a `fix: q166 ...` message. No AI attribution. No push.

## Steps
1. Reproduce: extend the test with the past-NEAR case, run it, record t, own speed, 801/802 gaps and offsets,
   lane pick choice per frame around the switch back. Find which rule lets the pick choose 801's lane while 801
   overlaps/is within a car length + margin ahead (e.g. 801 judged by a stale offset, treated as "behind", its
   lane scored free because of its low speed / drift, or a pass return deciding on 801's nose position without
   its length).
2. Write the root cause (file:line, why) in this file under "Findings".
3. Minimal fix; the new case must show no contact with 801 and 802, and the two existing cases must still pass.
4. Run the lane-related suites, then the whole Lua suite on a clean copy (see Verification).

## Verification
- Tests ONLY via `tools/run_lua_tests.sh` (never bare luajit), with your own `TMPDIR` under your worktree scratch and
  `-t 3000` (machine is loaded), e.g. `TMPDIR=<dir> tools/run_lua_tests.sh -t 3000 -j 4 test_vown_drift_lead`.
- Before the full suite run: `tools/run_lua_tests.sh -t 3000 -j 4 test_vown_lane test_vown_pass test_lanepick` (or
  whatever lanepick/pass suites exist: `ls tests/lua | grep -i -E "lane|pass"`).
- Full suite: `tools/run_lua_tests.sh -t 3000 -j 4` in the worktree (run in background, takes ~15 min). Must be
  0 failures; report pass/fail counts. Do not use `pkill -f`. At the end check `ps aux | grep luajit` for leftovers
  of your own runs.

## Definition of Done
- Findings written here; fix + new test committed on branch q166; drift_lead 3 cases green; full Lua suite 0 failures.

## Context limit
~60 tool calls. Filter logs (tail / grep FAIL). If you run out, stop and return: done, exact next step, changed
files, test status, open questions.

## Findings
**Reproduction** (new third case in test_vown_drift_lead, run past NEAR): the pick changes 1 -> 2 ("through",
cost 1) at t 10.62 with own v 13.9 and 801 only 7.0 m ahead (centres; 2.45 m between the bodies), 802 37 m ahead in
the own lane 1. The whole pick is kinematically consistent: the plan's body is beside 801's lane only from ~1.2 s on
and by then 801 is ~9.6 m behind. But the lane change is then braked by the vehicle guard: 801 is inside
LANE_GUARD_T (1.2 s) so laneGuardSkip does not hide it, the guard sweeps the real line (moving into 801's lane) and
brakes at ~8.7 m/s^2 (13.9 -> 6 m/s within 0.8 s, `vehBrake` "brake"). The plan assumed the car keeps speed
(it even assumes it speeds up, way()), so 801 is no longer passed in time: own d crept from -1.99 to -1.2 (801 at
+1.75) with 801 beside and the pick then flip-flopped 2 -> 1 -> 2 (t 11.2 / 11.3, "through" both ways). In this
fake-car run the closest sideways approach was 3.37 m (no touch: the bodies need 2.1 m), so the contact the q158
agent saw is only a near miss here; the start of the change is wrong all the same.

**Root cause:** lanepick.lua M.plan, first-move loop (the `for j = lo, hi` block, ~line 262-285): it lets a change
START into lane j while a car of lane j is still ahead of the nose by less than a car length plus margins. The plan
clears the bodies by well under a metre on the assumption that the own car keeps (even raises) its speed; the guard
(vown laneGuardSkip does not hide a car this near) sweeps the real line, brakes for the car and the timing is void.

**Fix:** `M.just_ahead(ego, q)` (q ahead, body gap <= one car length + GAP + GAP_T * closing speed) and in M.plan's
first-move loop a change to a lane j ~= cur is refused while such a car of lane j (beside j's centre, not beside the
own body now) is ahead. Not timid elsewhere: it only defers a change into a lane whose car is within ~8 m body gap
(at 12 m/s closing); the change starts once the car is passed (ds <= 0) or the gap is larger. (A first try used
the guard's 1.2 s sight; at 55 m/s closing that reached 68 m and broke 4 test_lanepick cases: too coarse, dropped.)

**Result:** past-NEAR case: closest sideways approach to 801 while it is ahead 3.37 -> 3.73 m (own d stays -2.0),
speed 14-16 m/s through the pass (no 8.7 m/s^2 brake), no contact with 801 or 802; then follows 802.
