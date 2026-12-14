# q151 — pass length draw: lazy, void when there is nothing to draw, and a looser "free" condition

## Problem (diagnosed 13.12.)
`VEH.passFlexDraw(id)` (vown.lua ~9518) draws the pass length blind, at the lead's first plan round, before it is known
which lengths fit: with PASS_FLEX_P = 1/2 one of PASS_FLEX {10, 35, 60} is wanted (p = 1/6 each), else none (p = 1/2).
`VEH.passFlexPlan` (~16135) then builds `fit` ({10}, +35 if `p.long`, +60 if `free and passLong(...)`) and silently
falls back to the usual/long line when the wanted length does not fit. In the logs the first round had fit = {10} in
25 of 27 cases → the draw realised only 14 % (35 / 60 wanted → 10 got). The main cause is the `free` condition
(~15029): `p.mode == "oncoming" and not plan.oncAny and not p.gap and not plan.alts and not p.standing`; in the
data it failed on gap (37 %), an oncoming car tracked (oncAny) and the group pass (plan.alts).

## Changes
1. **Lazy draw.** Draw the length only in the first plan round of the lead's generation where the plan's `#fit > 1`
   (compute fit first, then draw). Among the lengths that fit: explore with PASS_FLEX_P; want uniform over `fit`,
   `p = PASS_FLEX_P / #fit`; else want nil, `p = 1 - PASS_FLEX_P`. Hold the draw for the generation as today
   (`e.passFlex[id]`). Rounds before it (fit = {10}) carry `flex = {fit = fit, got = 10, void = "no_fit"}` (no want, no
   p) — a row that says no draw was possible. A held draw whose want no longer fits a later round: got falls back as
   today and the row's flex gets `void = "lost"`.
2. **Why free failed.** When `free` is false on an oncoming-mode plan, record the first failing reason in the plan's
   flex as `freeWhy` ∈ {"gap", "onc", "alts", "standing"} (order as the condition), so the logs show it.
3. **Looser free (onc).** `plan.oncAny` no longer blocks `free` when every tracked oncoming car is far enough that the
   longer line still ends before the meeting: the meeting point with the nearest oncoming car (use what the plan
   already computes for its oncoming check — find it; closing speed own v + vO) lies beyond `sRet + pad + length`
   (+ the plan's usual meet margin). The acceptance (passAccept) still validates the line; do not weaken it. Senior
   decision under the customer's boldness line (29.11.: bold passing, margins from clean passes).
   gap / alts / standing stay as they are.

## Must not change
- passExplore / side flip / k (q153 just landed in this area: leave its code and `voidWhy` as is).
- The acceptance, the guard, meet.lua. No new top-level locals in vown.lua (it is at the Lua local limit; use VEH.*).
- The Python side reads only `flex.got` (brain/dataset/build.py:385-391); keep `got` always present.

## Tests
- tests/lua/test_vown_options.lua / test_vown_explore.lua have the flex draw tests: update them to the lazy draw.
- New: (a) first round fit = {10} → no draw, row void "no_fit"; next round with fit {10, 35} → draw among them,
  p = 1/4 for each wanted length (PASS_FLEX_P 1/2 / 2), held after; (b) oncAny with a far oncoming car → free, fit
  includes 60 when the window allows; a near one → not free, freeWhy "onc"; (c) freeWhy "gap" on a gap pass.
- Full Lua suite 0 failed; Python `python3 -m unittest discover -s tests -t .` OK.
