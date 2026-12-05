# Brief: queue 55 — "AI left the road" too eagerly when a pass/evade touches the shoulder

Read HANDOFF.md first (queue item 55). Customer 2026-12-05: the run stops with off_road when the car only briefly runs
onto the shoulder during an overtake. Logs show stops 1–12 cm beyond the limit.

## Facts (mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua)
- `lostControl(k, pr)` (~13130): while an evade/pass record is active (`rec = active()`), it returns "off_road" at once
  when `EVR.offRoad(pw.lat + dw, pw.hw, dev, OFFROAD_MARGIN)` (evader.lua:1494) is true — no hold time at all, and it
  sets `st.offHold = nil` every frame.
- `VEH.offRoadPlain(pr)` (~13069): ordinary driving. `over` = metres beyond hw + OFFROAD_MARGIN; hold accounting in
  `st.offHold` (acc, OFFROAD_HOLD 0.5 s, OFFROAD_HOLD_MAX 1.5 s, OFFROAD_FAR 4 m → at once). But a "loose" surface
  (`VEH.offRoadSurf()` class) stops at once (`by = "now"`) however small `over` is.

## Change
1. Active pass/evade branch: compute how far beyond (`over`, the same quantity EVR.offRoad compares: latW against
   hw + pR + margin / -hw - pL - margin). Stop at once only when over > OFFROAD_FAR; otherwise use the same hold
   accounting as offRoadPlain (share a helper rather than copying: e.g. `VEH.offRoadHold(over, cls)` returning `by` or
   nil, used by both paths). Keep `st.stopInfo` filled the same way (add `off_by`, `held`, and a flag that it was the
   manoeuvre branch, e.g. `man = true`).
2. Loose surface: `by = "now"` only when over > `VEH.OFFROAD_LOOSE_NOW` (0.75 m) or the held time ≥
   `VEH.OFFROAD_LOOSE_HOLD` (0.25 s); otherwise the ordinary hold applies.
3. A real departure must still stop: +1.8 m beyond on loose surface → stops at once; 5 m beyond on any surface → at once;
   0.3 m beyond for 0.6 s across a newer window → stops ("held").
Do not change OFFROAD_MARGIN or the evade/pass planning itself.

## Tests
Extend the existing off-road tests (grep tests/lua for `offRoadPlain` / `off_road`, likely tests/lua/test_vown*.lua):
pass/evade active + 0.1 m beyond for 0.3 s → no stop; same 0.6 s across a new window → stop; 4.5 m beyond → at once;
loose 0.12 m beyond → no immediate stop; loose 1.0 m → at once; loose 0.3 m for 0.3 s → stop.
Verify: `tools/run_lua_tests.sh -j 6 test_vown test_vown_pass test_vown_evade test_vown_lane` plus the file you
extended (the script has its own alarm; never run bare luajit).

## Rules
vown.lua is near the Lua 5.1 200-locals limit per function scope: keep new state/functions on VEH. English
code/comments, no AI attribution, do not touch HANDOFF.md/PROGRESS.md/README.md, no version bump, no commits (sandbox).
~30 commands max; if clearly more, stop and report what is left. Report: changed files, tests, doubts.
