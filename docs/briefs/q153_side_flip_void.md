# q153: the side-flip exploration draw is void 96 % of the time

Measured (scratchpad analysis 13.12., the last 10 drives): of 1272 `ai_pass` decision rows whose draw was the side
flip (`opt.knob == "side"`), 1268 carry `opt.void == true`. Opening 1's "side flip" value reached 4 of the 40 lead
encounters it needs (train.MIN_OPT), although 29 leads drew it. So most side-flip draws are spent and yield nothing.

## Why

- `VEH.exploreDraw(true)` (vown.lua ~9471) picks the knob when the lead's policy is first asked for
  (`VEH.passExplore`, once per lead generation), before anything is known about which sides can be planned.
- The flip is resolved later, in the pass decision (vown.lua ~14858-14876): the side the default would *not* take
  must hold this round. Near needs `VEH.passNearAsk` to return a plan; far needs the oncoming plan `far0` and, for the
  default near -> far, `VEH.nearClear(plan)` (no oncoming car and sight >= need) to have been true. On most roads with
  a lead there is oncoming traffic or short sight, so the wanted side does not hold and the round is void.
- A void row drives the default side and its draw is lost for the lead's whole generation.

## Fix (vown.lua; Python only if a test needs it)

Make the side flip a draw among *feasible* knobs, so its rows stay valid as propensity-logged data:

1. On the **first round** a side-flip policy is evaluated for this lead (no `pol.side` stored yet, no earlier
   redraw), if the wanted side does not hold: **redraw the knob as the k knob** for this lead generation:
   `pol.knob = "k"`, `pol.flip = nil`, `pol.k` drawn from `e.optK or VEH.OPT_K` with a fresh `e.rng()`, and
   `pol.p = e.p / (#open - 1) / nk` (the probability of the k value given that the side knob was not feasible in this
   situation = drawing uniformly among the feasible open knobs). Mark `pol.redraw = "side"`.
   - Only when `k` is in `VEH.optOpen()`; when it is not, keep today's void.
   - This round's plan was already made with the default k: log this round's row as void (`optVoid = true`,
     `voidWhy = "redraw"`). The k policy applies from the next round (`VEH.PS.plan` reads `VEH.passExplore`).
2. A **later** round where a stored side no longer holds stays void as today.
3. Every void row gets a reason in a new field `voidWhy` next to the existing boolean `void` (keep `void == true`:
   `brain/learn/train.py` tests `opt.get("void") is True`). Reasons: `"no_far"` (wanted far, no `far0` or the far plan
   was not clear), `"no_near"` (passNearAsk gave nothing), `"lanes"` (plan.mode is neither near nor oncoming),
   `"lost"` (a stored side that does not hold), `"redraw"` (step 1). Add `voidWhy` to the decision row where `void`
   is written (vown.lua ~14497) and to `rowKey` (~14466) only if needed for de-duplication.
4. Keep the q131 D2 branch (`VEH.passSide` for a champion/challenger with an mfv 3 model, `type(pol) ~= "table"`)
   unchanged: a redrawn policy is still a table, so it does not enter that branch.

Do not change the draw rates (`e.p`), the open set, the k values, `VEH.passFlexDraw`, or anything outside the side
flip resolution and its row fields.

## Tests (luajit, the existing vown pass tests are the model)

- A lead whose first round has an oncoming car (near default, far infeasible) and a side-flip draw: the row is void
  with `voidWhy == "redraw"`; the next round's policy is knob `k`, a value from the k set, `p == e.p / (#open-1) / nk`,
  row not void.
- Same, but `k` not in the open set: void, `voidWhy == "no_far"`, policy unchanged on later rounds.
- A first round where the flip holds: `pol.side` stored, not void (unchanged behaviour).
- A stored side that later does not hold: void, `voidWhy == "lost"`, no redraw.
- Python: a void row with `voidWhy` is still skipped by `opening_counts`; a redrawn k row counts as k high / k low.

## Definition of Done

- New tests green; full Lua suite (`tools/run_lua_tests.sh`, own TMPDIR) 0 failures; `python3 -m pytest
  brain` green.
- Commit on the branch, message `fix: a side-flip draw that is infeasible on its first round redraws as the k knob (q153)`.
