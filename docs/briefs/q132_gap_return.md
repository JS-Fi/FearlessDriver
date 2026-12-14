# q132: a pass that cannot finish brakes to a stop in the oncoming lane instead of taking the gap ahead of the passed car

Status: brief, 11.12.2026 (the owner's 0.4.23 drive, bad mark at GE 223.03).

## The owner's report
"It did not go back into the gap it could have taken, but braked so that the car going the same way passed it."

## The log (data/pc/logs/beamng_earth_20261211_222755.jsonl, excerpt GE 205-224 in
<scratch>/q132_excerpt.jsonl; the car is a "nine" without ABS)
- 213.00 the previous pass (lead 24674) ends `back` / `gap` at 51 m/s.
- 213.74 a new pass on 24667 starts right away (vL 25.6, data-mode draw: side flip, void, so far side; `sight_by` bold;
  gap cars 1, platoon 3, dFront 14.59 to 24770, dRear 15.82; oncoming 24567 known since 202).
- 214.67 and 215.32 `veh_guard` `brake` for **24667, the car being passed** (d 0.07 / 0.05, tc 2.65 / 3.29, v 51.7 -> 48.7),
  while the own car is still moving out (pass_out maneuver 213.84-215.78). The surplus speed is lost.
- 215.90 `lock` choice b (carA 24567 oncoming, ttc 5.52, trigger exit, softB).
- 216.45 `unlock` choice b, whyB "brake", carB 24667 -> `lock` choice none, gapWhy "behind" -> `none` way stop, then a,
  then guard. 217.54 / 218.41 guard brakes (24667, then 24567). Speed 44 -> 4.5 m/s **in the oncoming lane**.
- 221.59 `back` at v 4.49 (frontGap -21.7: 24667 went by), oncoming ttc 2.11; `opp` leave onc_t 0.89 (a near miss).

## What to find and fix (vown.lua; VEH.passGapNow ~15075, the exit / lock / none logic ~15990-16130, the guard ~2466)
1. Why the guard brakes for the car being passed while the own car moves out behind it at a 26 m/s surplus. q129 gave the
   guard a narrow envelope for a passed car only once the own body is beside it; here the own car is still behind and
   moving out on a committed pass line. Expected: the passed car on its own lane, holding its line, does not brake the own
   car whose pass line clears it laterally (keep the full guard when the passed car drifts toward the pass line).
2. Choice none with gapWhy "behind": the gap ahead of the passed car is refused only because the own car is not yet ahead
   of it. With a large surplus (here ~19 m/s, slot ~15 m), reaching the slot ahead of the passed car can be the best way;
   braking to a stop in the oncoming lane is the worst (0.4.8 fix A F2 says so). Decide: should passGapNow (or a new
   option before the guard stop) accept a slot the own car reaches (front of own car clears the passed car's nose + margin,
   rear clear of the slot's front car) before the oncoming conflict, using the profile's reachable speed; and should
   backTrack's "brake" refusal while still behind fall to the hard return earlier (choice b hard) instead of none?
3. Check the encounter bookkeeping: the 24667 encounter started as a draw (explore side flip) but the `enc` at 231.97
   says arm "champ" / dropped. Is that a second encounter (new gen at 221.59), and is the draw encounter's `enc` lost?

## Limits
- Do not touch: the hard bold minimum, passnet / learned file code, GE files, mod version, tools/, brain/.
- vown.lua is at Lua's 200-local limit: helpers as VEH.* fields.
- Rule, champion and draw paths of other situations stay byte-identical (existing trace tests must stay green).

## Definition of Done
- Root cause of 1 and 2 stated with code lines; minimal fix; a regression test that rebuilds this case in the simulation
  (tests/lua, like the q129 / q124 tests in test_pass.lua): passing a 25 m/s car at ~50 m/s with a 15 m slot ahead of it
  and an oncoming car arriving so that the planned end is lost -> the own car takes the slot ahead of the passed car (or
  returns behind it early), never slows below the passed car's speed in the oncoming lane; plus a test that the guard
  does not brake for the passed car holding its lane while the own car moves out behind it.
- `tools/run_lua_tests.sh test_pass test_guard test_guards` green; the full suite is run by the senior.

## Outcome (11.12., 0.4.24)
- Taken: item 1, the guard fix (VEH.guardPassing: a committed outward pass line clears a passed car still ahead that
  holds its lane and does not brake hard; the side gap is measured across the pass line less the own line error).
  Regression test "q132: the committed pass moves out behind a lane-holding car without guard braking" (test_pass.lua).
- Not taken, follow-up q132b: Codex's first fix for item 2 (backTrack opts.preferNow: the immediate return behind the
  passed car before the speed match) broke "vown pass 0.4.7 X-C1" (500 / 510 m: the early return gave up the gap return
  ahead, and a later pass hit the oncoming car). A ttc < 8 s gate fixed those two, but the Codex review found X-C1 at
  480 m still collides, that preferNow could swap an accepted return for a soft one under the following bound, and that
  the gate should compare the meeting time with the time the whole body needs to clear the oncoming lane through the gap
  ahead. q132b: model that comparison (time to the slot ahead at the surplus speed vs ttc vs the immediate return's
  bound) and only then prefer the return now; keep the swap only for a return that meets the bound. Also item 3 (an
  encounter's arm overwritten by a later plan of the same lead and gen).
- The parked regression test for q132b (needs the fix; fails today):

```lua
T.test("q132: a lost return at motorway speed clears the oncoming lane above the lead's speed", function()
  local H = require("ge_drive")
  local FT = require("fake_traffic")
  local FC = require("fake_car")
  local game = H.newGame({segments = {{len = 3000}}, car = {speed = 50, x = 1.75}, setup = function(g)
    for i = 1, #g.names - 1 do
      local a, b = g.names[i], g.names[i + 1]
      local edge = {drivability = 1, oneWay = false, lanes = "-+", inNode = a, outNode = b}
      g.mapNodes[a].links[b], g.mapNodes[b].links[a] = edge, edge
    end
  end})
  local line, back = {}, {}
  for i, name in ipairs(game.names) do
    local p = game.mapNodes[name].pos
    line[i] = {p.x, p.y, p.z}
    back[#game.names + 1 - i] = line[i]
  end
  local F = FT.install(game, {
    {id = 801, path = line, s0 = 150, speed = 25, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 802, path = line, s0 = 169.5, speed = 39, offset = 1.75, len = 4.5, wid = 1.9},
    {id = 901, path = back, s0 = 3000 - 795, speed = 23, offset = 1.75, len = 4.5, wid = 1.9},
  })
  H.startOwn(game)
  local from = #game.events + 1
  local change, minOut, metInLane, hit = nil, huge, nil, nil
  for _ = 1, 900 do
    H.step(game)
    local car = game.car
    local own = {x = car.x - 0.14 * cos(car.th), y = car.y - 0.14 * math.sin(car.th),
      yaw = car.th, hl = 2.3, hw = DIMS.halfWidth}
    local boxes = FT.boxes(F)
    local ps = H.vown(game).debugState().pass
    local leadDist = boxes[801].y - own.y
    if not change and ps and ps.crossed and leadDist < 78 then
      change = {v = FC.speed(car), lead = leadDist, front = ps.plan.gap and ps.plan.gap.front}
      -- Close the planned exit with an earlier meeting and a 15 m bumper gap in the queue.
      FT.respawn(F, 901, 3000 - (own.y + 450))
      FT.respawn(F, 802, boxes[801].y + 19.5)
    end
    hit = hit or FT.touching(F, own)[1]
    if change then
      local inLane = own.x > abs(cos(own.yaw)) * own.hl + abs(math.sin(own.yaw)) * own.hw
      if not inLane then minOut = math.min(minOut, FC.speed(car)) end
      if boxes[901].y <= own.y then
        metInLane = inLane
        break
      end
    end
  end
  local returned
  for _, e in ipairs(H.events(game, "pass", from)) do
    local p = e.rec
    if p.id == 801 and p.phase == "back" then returned = returned or p end
  end
  T.ok(change and change.front == 802 and change.v >= 48 and change.lead > 4.6,
    "the planned gap was cut off at motorway speed while still behind the lead")
  T.ok(returned and returned.v >= 25, "the pass returned before falling below the lead's speed")
  T.ok(minOut >= 25 and minOut < huge, "speed while in the oncoming lane: " .. minOut)
  T.eq(metInLane, true, "in the own lane when the oncoming car passed")
  T.eq(hit, nil, "no contact")
end)
```

## q132b done (branch q132b)
Committed:
- Return-now preference (VEH.passReturnNowPrefer, vown.lua; VEH.PREF_NOW_MARGIN_T = 0.5 s): for a lost pass whose accepted
  way back is the speed match, tMatch = tRet + rampReach(vRet)/vRet, tMeet = the meeting time along the way back's
  braking-then-constant profile from dOnc and the oncoming speed, tAhead = the way on. The return now is preferred only
  when tMatch + PREF_NOW_MARGIN_T > tMeet, tAhead >= ttc and tNow < tMatch. A soft swap is allowed when both ways are
  late: the owner wants bold driving.
- Item 3: enc.armPlan keeps the first plan row's arm, model and option (wait rows still fill an arm only while none
  exists). Test in test_declog.lua.
- X-C1 also runs at 480 m.

Open finding (fixed in q132c, below): in the parked scene the speed-match way back was on time by the model, but the real
car kept braking below vRet 25 m/s (to ~17 m/s) while still in the oncoming lane.

## q132c done (branch q132c)
Root cause (Codex diagnosis): after the "back" the late slow cap (VEH.laneCapsStep, lane_slow) read the MOVING passed lead as
a standing car (vO 0). VEH.retFloor lifted the cap to the lead's speed less 1.5 m/s only while no oncoming car was within
its reach; with the oncoming car within 5 s the floor went and the cap fell to ~13 m/s (the post-pass floor is empty too:
passLastT is not refreshed while the pass is live). The "back" itself also came at 24.96 m/s: the match tolerance alone
(v <= vL + 0.5) was judged at the observation before the one braking step that took the speed under 25.
Fix:
- VEH.retLead(m) / VEH.retOncNear(v) (split out of VEH.retFloor, same conditions): while the return behind the lead is
  accepted (st.passBack for that lead, no live pass, lead moving at RET_LEAD_V or more and not braking) and the body is over
  the divider with an oncoming car near, laneCapsStep drops the stopped-obstacle cap for that one car (like the done gap's
  `back`). Following, leadStop and the guard handle it; every other car keeps its lane_slow, and the floor for the no-oncoming
  case is as before.
- The "back" trigger also fires when the predicted speed at the next observation, v - aAch * tLook, is at or below the lead's
  speed (aAch: the deceleration achieved over the last observation interval, ps.matchObs; tLook: that interval plus
  style.obsDelay). Derived, no fitted constant: the old tolerance PASS_MATCH_DV stays as it was.
- The parked test is back: "q132: a lost return at motorway speed clears the oncoming lane above the lead's speed".
  Both parts are needed (without the cap change the test fails; without the trigger the return came at 24.96 m/s).
  A first version of the trigger that kept the tolerance in the prediction (v - aAch * tLook <= vL + 0.5) returned too early
  and flipped the order in "ample time to meet reduces the return peak at 45 fps" (return peak 4.22 vs 4.13), so it was dropped.

## Codex review of q132b + q132c (s37)
- Accepted (design): q132b's preferNow may swap an accepted speed match for a soft return (info.soft, not info.bound)
  whose gap is under the following bound. It is taken only when passReturnNowPrefer says the way back and the way on
  both end after the oncoming car meets the own car; back behind the lead at once beats staying on its lane (the
  0.4.0 last-resort line). The following limit, leadStop and the guard brake in the lane.
- Fixed: ps.matchObs is cleared when the choice leaves "b", and the achieved deceleration is read only over an
  interval of at most VEH.MATCH_OBS_DT (0.5 s); a longer gap or a time jump reads none.
- Fixed: the q132c lane_slow exception needs a lane solve that did not fail (`not (b and b.fail)`), as the done gap's.
- Accepted (theoretical): the exception keys the returning car by id only; an id reused at once by a new moving lead
  with an oncoming car near could inherit it.
