# q137: crash knobs in the drive log (groundwork for learning crash avoidance)

Owner's wish: crash avoidance should be learned gradually from crash / near outcomes instead of fixed safety rules
("crashes are accepted at first, but the model could learn smartly, little by little, to avoid them"). This task is
only the groundwork: the knobs that decide whether the own AI hits traffic or an obstacle are inventoried and their
effective values are logged. Nothing is learned and no default or behaviour changed.

## What exists already

- `VEH.tuned(name, default)` (vown.lua, next to `VEH.crashKnobs`) reads `st.tune`: the values GE's `tunestore.lua`
  sends with the run's start (`opts.tune`, sanitised by `fearless/tune` `sanitize`). Fixed for the whole run; a value
  changes only at the next start. Registered params are only `stand_wait_s`, `standoff_s`, `meet_free_gap`
  (`fearless/tune` `PARAMS`: stair / track updates with min/max safety bounds, a veto on contact, a `shadow` flag).
- brain/learn builds `crash` (damage jump after a decision, `train.py:118`) and `near` (gap < 1 m, `train.py:123`)
  labels per decision row; the candidate gate already checks the `crash` head (`gate.py`, `CRASH_BOUND`).
- Per-decision logs that already carry a knob: `evade_escalate` (`wait` = stuckWait), `stand_sample` (`k_wait`),
  `meet_sample` (`k_stoff`, `k_fgap`, `k_fastv`, `k_nmeet`), `lead new` (`follow_t`).

## Inventory

Direction: "braver" = the value change that makes the car crash more likely (less margin / more speed / less
waiting). Range = a proposed hard safe range for a later learner (a proposal, not code); all are far inside what
the code still survives, and anything below the hard physical bound (car width, braking capability) stays a rule.
"Tuned" = goes through `VEH.tuned` today.

| Knob (log field) | Where (file:line) | Value | What it does for crashes | Braver | Proposed range | Tuned |
|---|---|---|---|---|---|---|
| `min_gap` style.minGap | common/fearless/style.lua:10 | 4 m | least bumper gap behind a car ahead, also behind its stop point; the guard's `boundGap` and `keep` | smaller | 2.5 .. 8 | no |
| `obs_delay` style.obsDelay | style.lua:16 | 0.1 s | observation delay added to REACT in every guard / cross stop distance (`v (REACT + obsDelay)`) | smaller | 0.05 .. 0.4 | no |
| `react` GD.REACT | common/fearless/guard.lua:130 | 0.25 s | reaction time before braking (shared in cons, evader) | smaller | keep (shared constant; physical) | no |
| `lead_confirm_s` GD.LEAD_CONFIRM_S | guard.lua:154 | 0.3 s | q133a: a respawned far track is no lead for this long; too long = brakes late for a real lead, too short = phantom full brakes | longer | 0.1 .. 0.6 | no |
| `follow_t` style.followT | style.lua:12 | 0.5 s | wanted time gap behind a moving lead (guard `followGap` clamps 0.3 .. 1.2) | smaller | 0.3 .. 1.2 | no |
| `lead_decel_max` style.leadDecelMax | style.lua:15 | 10 m/s^2 | assumed hardest braking of a leader: the lead's stop point and so the safety gap | larger | 6 .. 10 | no |
| `guard_lat0` style.guardLat0 | style.lua:21 | 0.2 m | sideways uncertainty of the guard's swept box at t = 0 (a pass 0.5 m beside a car brakes if too large) | smaller | 0.1 .. 0.5 | no |
| `side_gap` style.sideGap | style.lua:35 | 0.5 m | least side gap to a passed car (also the guard's "within" band) | smaller | 0.3 .. 1.0 | no |
| `pass_side_gap` style.passSideGap | style.lua:36 | 0.35 m | body gap the evader keeps to a same-way car while overtaking it | smaller | 0.2 .. 0.8 | no |
| `oncoming_gap` style.oncomingGap | style.lua:47 | 0.6 m | least side gap a pass line keeps to an oncoming car (pass validate, reserve check) | smaller | 0.4 .. 1.2 | no |
| `reserve_tail` style.reserveTail | style.lua:53 | 0.5 s | the oncoming lane stays free this long after the own car leaves it; comment: do not go below 0.5 | smaller | 0.5 .. 2 | no |
| `pass_gap` style.passGap | style.lua:31 | 5 m | rear bumper ahead of the passed car when the pass ends (return into the lane) | smaller | 3 .. 8 | no |
| `pass_divider_t` style.passDividerT | style.lua:39 | 0.15 s | a pass accepted while closing reaches the divider at least this far ahead | smaller | 0.05 .. 1.0 | no |
| `stuck_wait` style.stuckWait | style.lua:96 | 2 s | a standing car facing the own way is gone round after this; also the base of the escalation | smaller | 1 .. 6 | no |
| `squeeze_gap` style.squeezeGap | style.lua:98 | 0.25 m | side margin to a standing car on a squeeze (in place of evade MARGIN 0.6) | smaller | 0.15 .. 0.5 | no |
| `squeeze_v` style.squeezeV | style.lua:100 | 3 m/s | speed cap through a squeeze | larger | 1.5 .. 6 | no |
| `evade_margin` EV.MARGIN | common/fearless/evade.lua:17 | 0.6 m | default side margin to an obstacle's occupied interval (cons clearance, validate) | smaller | 0.35 .. 0.9 | no |
| `edge_extra` CN.EDGE_EXTRA | common/fearless/cons.lua:139 | 0.4 m | q134b escalation level 2: shoulder allowance grows this much (edge risk) | larger | 0.2 .. 0.8 | no |
| `escalate_s` VEH.ESCALATE_S | vehicle/extensions/fearless/vown.lua:12615 | {8, 15, 30} s | standstill time after stuckWait for escalation levels 1..3 | smaller | each 0.5 x .. 2 x, monotone | no |
| `stand_wait_s` VEH.STAND_WAIT_S | vown.lua:12360 | 3.0 s | wait for a standing queue to move before going round it | smaller | 1 .. 6 (`tune.PARAMS`) | yes |
| `standoff_s` VEH.STANDOFF_S | vown.lua:1477 | 2.0 s | both cars standing at a narrow stop: standoff resolved after this | smaller | 0.8 .. 5 (`tune.PARAMS`) | yes |
| `cross_stop_gap` CR.STOP_GAP | common/fearless/cross.lua:57 | 1 m | the own front stops this short of a crossing conflict zone | smaller | 0.5 .. 3 | no |
| `cross_gap` style.crossGap | style.lua:112 | 0.8 s | time gap before / after a crossing car (yield vs go) | smaller | 0.4 .. 2 | no |
| `cross_pad` style.crossPad | style.lua:111 | 1 m | added to both widths of a conflict zone | smaller | 0.5 .. 2 | no |
| `meet_gap` style.meetGap | style.lua:132 | 0.3 m | side gap to an oncoming car met on a narrow road | smaller | 0.2 .. 0.8 | no |
| `narrow_meet` style.narrowMeet | style.lua:138 | 12 m/s | speed cap at a narrow two-way meeting | larger | 6 .. 20 | no |
| (not logged) `meet_free_gap` | tune.lua PARAMS | 0.6 m | meeting speed ceiling's "free" side gap, already tuned in shadow; its value is in the `meet_sample` row (`k_fgap`) | smaller | 0.2 .. 1.2 | yes (shadow) |

Not inventoried on purpose: the hard physical bounds (car width, braking capability `stopA`, grip), `GUARD_STAND_S`
(commented "safety constant, never tuned"), probe / sight tables, and the pass-value model (passnet) which has its own
learned weights.

Only `stand_wait_s`, `standoff_s` (and shadow `meet_free_gap`) go through `VEH.tuned` today; every other knob is a
style field or a module constant. Style fields are read through `VEH.style()` (`st.traffic.style`), so a later
learner can feed them through the same `opts.tune` path (a `tuned` overlay on the style) without changing the
decision code: `VEH.tuned(name, default)` calls at the point of use would replace the direct reads, one knob at a time.

## What is logged now

- Event `crash_knobs` (vehicle log, `c.send("crash_knobs", st.runId, ...)`), once per run, right after `geometry` /
  `opp` at the run's start (`M.start`; `VEH.crashKnobsLog`). One flat record: all `Knob (log field)` values above
  (rounded to 2 decimals via `VEH.n2`; `escalate_s` as `"8/15/30"`), `why` ("start") and `tuned` (1 when GE sent tuned
  values, 0 otherwise). Effective values: `stand_wait_s` and `standoff_s` are the tuned ones when present.
- `VEH.crashKnobsLog` keeps a signature of the last logged values in `st.knobSig` and logs again only when it differs,
  so a later learner that applies a changed value mid-run only has to call it with `why = "tune"`. Today values are
  fixed per run (style constants, `st.tune` fixed at start), so it logs exactly once.
- No decision event was changed. Every knob is constant for the whole run, hence derivable by joining the decision
  event's `run_id` with the run's `crash_knobs` record; `veh_guard`, `evade`, `pass`, `dec`, `cross` need no new
  field. Per-decision values that vary within a run are already logged where they exist (`follow_t` on `lead new`,
  `wait` on `evade_escalate`, `k_wait` / `k_stoff` / `k_fgap` on the samples). If a learner later varies a knob per
  decision (an exploration draw), that decision's event then needs the value as a field; that is the point to add it.
- Not logged: none of the inventory was out of reach of `VEH`, so nothing was skipped. `react` is the guard constant;
  cons / evader keep their own copies of the same 0.25 (same value, not read here).
- Python: `brain/dataset/reader.py` `read_log` keeps the latest `crash_knobs` record per run id in
  `RawLog.knobs` (context only: no row column, no model input, `build` output unchanged; test
  `test_crash_knobs_kept_per_run_without_changing_the_rows`). Where it would join: `brain/dataset/build.py` row
  building, by the decision's run id, as extra context columns (a `FEATURES`/schema version bump, so a separate step).

## Proposal for the later learning step

All options keep the existing principles: the safe range is coded (table above), updates are small and
asymmetric (a crash weighs more than a clean pass), and a new value is applied only at the next run start through
`opts.tune`, gated like the existing learn gate (`brain/learn/gate.py`: candidate check on held-out sessions plus
the trial verdict with `CRASH_BOUND`).

1. **Per-knob bounded nudges from crash / near rates (the `tune.lua` stair).** Register the knobs above as stair
   params (`PARAMS`, `shadow = true` first). Per run, count decisions that used the knob's area and the crash /
   near labels (`crash` damage jump, `near` gap < 1 m, per decision row); `n` consecutive clean runs move one `up`
   step braver, one crash moves one `down` step safer (2 x on a contact veto). Simple, explainable, uses existing
   code. Risk: credit assignment is coarse (one crash has many candidate knobs), and the rate of rare crashes is
   too low to move a knob in a few runs; correlated knobs (`min_gap` / `follow_t` / `obs_delay`) drift together.
2. **One knob per run family (round-robin / A-B).** Each run changes exactly one knob inside its range (an explore
   draw like `st.explore`, level > 100 %); the label of that run's decisions attributes the outcome to that knob;
   a per-knob bandit (bounded) keeps the best value. Clean attribution, little data per knob. Risk: slow, and a
   draw at the braver end of a range is a real crash risk; needs the draw value on the decision events (the point
   named above).
3. **Model-based: a risk head conditioned on the knob vector.** Add the `crash_knobs` columns as context to the
   `crash` / `near` heads in brain/learn, learn how the label depends on them from the logs (including the owner's
   hand drives for the safe reference), and pick values by the lowest predicted crash cost within the range at
   each start. Uses the gate that exists. Risk: confounded data (the knobs hardly vary between runs, so the effect
   is not identifiable until option 2 supplies variation); a model can extrapolate wrongly inside the range.
4. **Per-surface / per-situation tables (key instead of "*").** Any of the above, but learn per key (surface, road
   width class, traffic density; `tune.lua` already supports finer keys, `MAX_KEYS` 16). Matches the owner's
   "racing style per surface". Risk: data splits thinly; start with "*" and split only keys with enough runs.

Recommended order: 1 for the two or three knobs with the clearest crash story (`lead_confirm_s`, `squeeze_gap`,
`evade_margin`), in shadow first, with option 2's draw added later to give option 3 identifiable data. In every
option a crash that is the other car's fault (q119's "unforeseeable" hits) stays unlabelled so it does not teach
the knob.

## Learning step 1 (q137b)

Option 1 is under way for `evade_margin`, `squeeze_gap` and `lead_confirm_s`; see `q137b_shadow_learn.md`. The
three knobs run as **shadow stairs** in `fearless/tune` (tuned and logged, `tune.applied` gives the default, no
driving change): the car sends one `knob_sample` per evade / squeeze / young-lead confirmation / crash, GE
classifies it like `meet_sample`, and `tools/tune_replay.lua` replays it. The car does not read the knobs through
`VEH.tuned` yet; un-shadowing is a later, separate step that needs the `tune` change records first.

## q137c: continuous near cost in the gate

The encounter cost in `brain/learn/gate.py` no longer takes a boolean near miss. `near_severity(row)` maps the q155
surrogates linearly to 0..1 and takes the worst: `onc_min` 0.3 s -> 1, 1.5 s -> 0; `ttc_min` 0.5 s -> 1, 2.0 s -> 0;
`a_min` -8 m/s^2 -> 1, -4 -> 0 (constants `ONC_*`, `TTC_*`, `BRAKE_*` at the top of the module). The near cost is
`COST_NEAR * severity` (max 5 s). Missing fields count 0; with all three missing (a log from before q155) the old
boolean `near` decides, so old data keeps its meaning.

Crash and near combine by max, not sum: a crash row costs `COST_CRASH` (30 s) and the near cost is not added on top
(a collision is the nearest miss there is; before, a crash row with `near` set cost 35 s, now 30 s). Time behind and
the abort cost are unchanged. The dataset builder (`BUILDER_VERSION` 17) now keeps `gap_min`, `ttc_min`, `a_min`,
`onc_min` on the `enc` rows (`ENC_KEYS`); `gap_min` is carried but not costed. Cost/label only: no model input or
feature schema changed. Bridges and map holes stay out through `recover.LEFT_OUT` and the stall windows as before.
