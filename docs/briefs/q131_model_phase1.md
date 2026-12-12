# q131: model phase 1, the whole pass is learned (when, side, boldness, gaps), trained automatically after a drive

Status: plan, 11.12.2026, revised after the Codex critique (14 findings, table at the end). Builds on q96 (value model),
q97 (the model drives), q109 (principle), q122 (run, boldness, oncoming margin), q124 (shoulder pass), q127 (the owner's drive).

## The owner's decisions (11.12.)
- Phase 1 learns the WHOLE pass: when to go, which side (far = the oncoming lane, near = the shoulder), how boldly, the
  lateral gap to the passed car and the time margin to an oncoming car.
- Training runs automatically after a drive. A new model drives only if it beats the old one on drives it was not trained
  on; then ONLY the learned-values file is copied to the PC, without asking. Code changes still need his permission.
- Earlier: bold driving, crashes are acceptable, margins from his own clean passes; learn from everything; a self-tuning
  hybrid inside safe ranges; two modes (q97): LEARNED (data mode off) drives what it has learned, LEARNING (data mode on)
  tries its limits on purpose. Later phases: meetings, tight turns, evasions, driving lines.

## Where we are (0.4.22)
- The model (passnet, mfv 1/2, heads crash / near / done / wait, cost in seconds) only times the start of an "oncoming"
  pass: go = the soft sight need x 0.6 (VEH.PM_K), wait = hold up to 6 s. It never picks the side, the gap or the margin.
- The side: the oncoming plan first, the shoulder (VEH.nearPlan) only as its fallback. Mode "lanes" untouched.
- Fixed values: passSideGap 0.35 m (shoulder planner: its own opts.side 0.5 m), passMargin 30 m, reserveTail 0.5 s,
  runT 1.0 s (style.lua). Data mode draws only the sight scale k (0.5-0.85, 20 % of leads, applied also to the hard bold
  minimum: a fault, see C) and the flex length. The draw's probability is not logged.
- The dec row has no side, mode, lateral gap or margin values. needSpawn exists only for oncoming plans, yet both the Python
  and the Lua model require it, so near and lanes plans never get a verdict.
- brain/learn compares v1 against v2 of the new model; nothing compares against the model that drives now.
- The learned file is mod/.../common/fearless/passnet_weights.lua; a code sync (rsync --delete) overwrites it.

## Design
Principle as in q109: code builds the drivable options and keeps every absolute limit; the model orders them by expected
seconds lost; data mode tries the others in a small logged share; training offline; a new model replaces the old one only
after it has won a randomised comparison against it.

### The option of a pass (chosen once per encounter = lead + generation; kept through the probe and the committed pass)
| Knob | Values (default first) | Hard limit in code (never learned, same in planning, acceptance and runtime) |
|---|---|---|
| side | far, near | near only when VEH.nearPlan holds (ground, room, posts); never the median side of a one-way road |
| k (soft sight boldness) | today's path (no scale), 0.8, 0.6 | VEH.RS.boldNeed / boldFits / boldWhy hard minimum UNscaled; crest and divider checks whole |
| reserveTail (s) | 0.5, 0.8, 1.2 | 0.5 s floor in phase 1 (today's value; a lower floor needs its own justification later) |
| gapS (lateral gap offset, m) | 0, -0.1, +0.15 on the mode's default (far 0.35, near 0.5) | 0.2 m body to body AFTER KEEP_SLACK; applied in fitting, shoulder planning, probe and runtime validation |
| runT (s) | 1.0, 0.6, 1.5 | 0.4 s; chosen before the encounter's first runHold (vown leadStep), not in passRound |
The default option is exactly today's code path (no explicit k = 1.0 that would add a check), pinned by trace tests for the
rule drive, the current model (pmK 0.6) and an experiment, each also at a blind crest.
Flex (q109 C) stays its own draw, logged; the gate compares arms with the same flex policy.
Re-choice: before commitment, a new choice only if the chosen option's validity changes on a fresh traffic picture.
Mode "lanes" gets only the timing in phase 1; the middle of a two-way road (q127 way 2) is a later option.

### Openings (curriculum: few knobs at a time, Codex 7)
- Opening 1: side + k. Opening 2: reserveTail. Opening 3: gapS. Opening 4: runT. The next opening starts when the
  current one's values each have >= MIN_OPT (40) experiment encounters. The open set is a constant in vown (code change,
  synced with permission) or a field of the weights file (`open`), so the learning file can open the next knob: the file
  wins, the code only knows the allowed values and limits.
- Per lead in LEARNING mode: 10 % rule only (pm "rule"); P_OPT = 25 % one knob of the open set off its default, uniformly
  (side only where both plans hold); the rest the model (champion or challenger, see the gate). LEARNED mode: champion only,
  no draws.

### Logging (vown, appended; dv stays 1)
- Before the choice, on the dec row: the situation x (mode-aware, below), `cand` = the options whose hard checks held,
  then `opt = {side, k, tail, gapS, runT, src = "rule" | "draw" | "champ" | "chall", p}` with p = the probability of
  this option under the drawing policy, and `arm` (champ / chall / rule / draw). On wait rows too.
- dec_out: `side`, `gapS_min` (least measured body gap to the passed car while beside it), `tail_pred` (planned
  reservation margin, s) and `onc_t` (measured at the return) as separate fields, `dv0` (surplus speed when the own car left
  its lane); `run` stays as today (runT in s), plus `dvDec` (own minus lead's speed at the decision).
- Encounter summary `enc` at its end (passed / dropped / gone / run end): arm, option, first-seen to end time, seconds behind
  the lead (as the wait label), starts, aborts, crash (telemetry hit), near. This is what the gate compares.

### Inputs (one mode-aware contract in Python and Lua, parity tested in all three modes)
- Today's 13 (mfv 2); needSpawn, sight and need optional by mode (near: the shoulder's length and ground instead);
  `mode` as a feature. Option features: side, k, tail, gapS, runT with per-side effects (interaction terms side x knob), L2
  regularised. Sign constraints (lin): crash and near weights of k (as sight asked) and tail <= 0.
- The wait head takes only pre-choice features; one wait policy and a fixed window (the q96 chain); the gate counts
  realised delay and unfinished encounters (Codex 6).
- Hand rows (the owner's passes) teach only the baseline of the crash head with side and the situation; their unknown
  knobs never feed knob effects.

### Rows that must not teach (Codex 12)
`brain/dataset/faults.py`: only confirmed log windows (recover.py LEFT_OUT as today) and direct fault diagnostics (a logged
reason that names the fault, e.g. q129's probe budget running out: why "horizon" / the probe-late marker at v > 30 m/s
before 0.4.22). A whole decision episode is dropped together, before the wait labels are formed. q130's steep return stays
IN the data (the knob may cause it). The report gives results with and without the suspected rows.

### Deploy: champion and challenger (replaces the offline IPS gate, Codex 1-3)
1. After a drive, a candidate is trained on all sessions before the evaluation cutoff. Offline check on the newest held-out
   sessions (diagnostic only: per-head log loss vs the champion, coverage of each open value). A candidate that is clearly
   worse (crash or done log loss > 5 % worse) or lacks coverage is not used.
2. A passing candidate becomes the CHALLENGER: the learned file carries both (`champ`, `chall`), each with its SHA-256,
   training session ids and evaluation cutoff in data/learn/models/<id>.json. In LEARNING mode the non-rule, non-draw leads
   go 50/50 to champion or challenger (logged arm). LEARNED mode uses only the champion. One challenger at a time; new
   drives during a trial are evaluation data, not training data.
3. Promotion, from the `enc` summaries of the trial's sessions (bootstrap by session): the challenger's mean seconds lost per
   encounter (time behind + 30 x crash + 5 x near + 3 per abort) is lower with probability >= 0.8, AND its crash share is not
   higher by more than 0.03 at the 90 % upper bound, with >= 150 encounters per arm and >= 3 sessions. Clearly worse
   (probability >= 0.9 worse) or 8 sessions without a decision: the challenger is dropped. Then the trial's sessions are
   released to training and the next candidate is trained.
4. Promotion = the challenger becomes the champion in the file (LEARNED mode then drives it). A file whose hash matches no
   known model (hand-swapped) is a champion with no history: it gets a fresh trial before anything replaces it.

### The learned file on the PC
- Path as today (mods/unpacked/fearless_driver/lua/common/fearless/passnet_weights.lua), read once per vehicle VM: a new
  file is used after a vehicle reload (Ctrl+R or a new vehicle); the `passnet` event's ids confirm it.
- Code sync: tools/sync_mod.sh and the scratchpad sync script get a root-anchored `--exclude
  /lua/common/fearless/passnet_weights.lua`, plus a seed install of the repo copy only when the PC has none.
- `tools/deploy_learned.sh FILE`: one lock for deploy and rollback; checks the file with the REAL Lua loader of the code the
  PC runs (the PC's mod version is read back; a format the PC code does not know is never sent); before replacing, checks
  that the PC's file hash is the one last deployed or fetched (else stop and report); copies to a temp name in the same
  directory, atomic rename, reads back and compares the hash; on failure puts the previous file back. Keeps the previous
  files in data/learn/deployed/; `--rollback`.

### tools/learn_after_drive.sh (task 2) and the trigger
- Processes only CLOSED logs (the log's end marker, else not modified for 10 min and not the newest), one job per log,
  a lock against parallel runs: fetch_logs.sh -> fetch the PC's learned file -> dataset -> brain.learn (candidate and/or
  trial evaluation) -> deploy_learned.sh when the file changes (new challenger, promotion, drop) -> report
  data/learn/reports/<stamp>.md + one line in data/learn/learn_after_drive.log. Exit 0 changed, 10 unchanged (reason in the
  report), other = error. `--dry-run`: no PC contact, no deploy, prints the decision.
- The trigger "after a drive": a launchd agent on the Mac that runs it every 15 min (it does nothing without a new closed
  log). Installing it changes the owner's system, so it is offered at the end with the code sync question; until then
  Claude runs the command after a drive.
- Package A works with today's mfv 1/2 models: the first trial (a retrained timing model as challenger) needs the Lua side
  of the champion / challenger file, so it begins with package B's code on the PC.

## Packages and order
- A (Python, task 2): faults.py; builder 15 (new fields when present, `enc`); luatable.py (round-trip with Model.lua); model
  JSON + hashes; candidate check; trial evaluation and promotion; deploy_learned.sh; learn_after_drive.sh; sync exclusions.
  Tests: unittest with synthetic rows and a fake PC directory (env override), incl. a hand-swapped file and a hash mismatch.
- B (Lua): mode-aware inputs; the file format 2 (champ / chall / open) with format 1 still loaded as a lone champion;
  logging (cand, opt, arm, side, gapS_min, tail_pred, dv0, dvDec, enc); the hard bold minimum unscaled in every path (fix);
  version 0.4.23. Trace tests: default = today.
- C (Lua, after B): the option draws (opening 1: side + k), each knob passed per plan into fitting, shoulder planning,
  probe and runtime checks (no style globals); runT chosen at the first runHold.
- D (Python + Lua, after C): mfv 3 option features with per-side effects and signs; candidate choice in passnet.lua
  (default + single moves in the open set whose hard checks hold; ties to the default); VEH.passModel applies it.
A first (Python only), then B -> C -> D (one writer in vown.lua). Codex reviews per package (A, B + C, D).

## Risks
- Little data: openings, MIN_OPT, the trial's minimum counts; slow learning is expected, not a failure.
- A worse model: it never replaces the champion without a randomised win; LEARNED mode never runs an untested model.
- Experiments and the challenger make LEARNING drives worse at times: accepted by the owner (bold, crashes acceptable).
- Frame time: choice once per encounter; both side plans only when side is open; measure p95 / p99 frame time and probe
  counts before and after C and D.
- vown.lua is at the 200-local limit: helpers into VEH.*.

## Definition of Done (phase 1)
- `tools/learn_after_drive.sh --dry-run` runs on the current logs and writes a report; a real run changes only
  passnet_weights.lua on the PC (fake-target test), refuses on a hash mismatch, rolls back on a failed read-back.
- 0.4.23 logs carry cand / opt / arm / enc; LEARNING mode draws opening 1 with p logged; champion / challenger arms logged.
- Default option, LEARNED mode with a lone champion, a missing or refused file: exactly today's driving (trace tests);
  the hard bold minimum is never scaled (blind-crest test for rule, model and experiment).
- Python and the whole Lua suite green on a clean copy; Codex review per package.

## Acceptance test (the owner, in game)
1. LEARNING mode (data mode on), any car, Earth two-way roads, 20-30 min. Expect: now and then a pass on the shoulder where
   the oncoming lane would also do, some bolder starts; `dec` rows with `opt` (src "draw" in about one lead in four).
2. After the drive: `tools/learn_after_drive.sh`. Expect a report: rows, dropped fault windows, counts per open value; at
   first "not enough data", later "challenger <id> in trial", then "promoted" or "dropped". Only passnet_weights.lua
   changes on the PC.
3. After a promotion, LEARNED mode (data mode off): the `passnet` event shows the new champion id.

## Codex critique (11.12., 14 findings) and the senior's decisions
| # | Severity | Finding | Decision |
|---|---|---|---|
| 1 | Critical | IPS over starts misses waits, retries, fallbacks | Taken: champion / challenger randomised per encounter, encounter-level outcomes; no IPS gate |
| 2 | Critical | Gate too weak with small data; log-loss fallback | Taken: log loss diagnostic only; promotion by bootstrap with minimum counts and a crash bound |
| 3 | Serious | trained_until alone; hand-swapped file; id lacks drive | Taken: SHA-256, training ids, eval cutoff; unknown file gets a fresh trial |
| 4 | Critical | k also scales the hard bold minimum (reserve boldWhy / boldFits) | Taken: hard minimum unscaled in every path (fix in B); default = today's path |
| 5 | Serious | needSpawn required, near / lanes get no verdict; side validity | Taken: mode-aware inputs, both sides checked separately, parity tests |
| 6 | Serious | Wait head learns the controller; gate ignores delay | Taken: pre-choice wait features; delay and unfinished encounters in the gate |
| 7 | Serious | Data per value too thin; additive across sides | Taken: openings of one or two knobs, MIN_OPT 40, per-side effects, hand rows baseline only |
| 8 | Critical | gapS 0.25 - KEEP_SLACK 0.1 < floor; shoulder uses opts.side | Taken: offsets on per-mode defaults, 0.2 m floor after slack, passed to every check |
| 9 | Serious | reserveTail / passMargin / onc_t differ | Taken: knob = reserveTail, floor 0.5 s; predicted and measured margins logged apart |
| 10 | Serious | runT locked by runHold before passRound | Taken: chosen at the first runHold; last opening |
| 11 | Serious | Draw and plan lifetimes | Taken: option per encounter through probe and commit; re-choice only on changed validity; p95 / p99 |
| 12 | Serious | Faults table drops real failures | Taken: confirmed windows and direct diagnostics only; q130 stays in; sensitivity in report |
| 13 | Serious | Seed, format compatibility, races, VM cache | Taken: anchored exclude + seed, real loader of the PC's version, hash lock, reload note |
| 14 | Serious | Automatic trigger missing; open logs | Taken: closed logs only, job per log; launchd offered with the code sync question |

## Package A contracts (11.12., the senior's decisions; A1 dataset, A2 tools, A3 learn work to these)
### enc rows (A1 writes, A3 reads)
- Log event `enc` (written by package B, same envelope as `dec` / `dec_out`): `arm` ("champ" | "chall" | "rule" | "draw"),
  `mid` (id of the model that drove the arm; null = rules), `opt` (table or null), `t0`, `t1` (GE s), `end`
  ("passed" | "dropped" | "gone" | "run_end"), `behind` (s behind the lead), `starts`, `aborts` (int), `crash`, `near` (bool).
- `python3 -m brain.dataset` writes `enc.jsonl` beside rows.jsonl, one row per valid event, keys in this order:
  `enc_id, session, file, mod, run_id, car, t0, t1, arm, mid, opt, end, behind, starts, aborts, crash, near`.
  A malformed event is skipped and counted (manifest `enc_rejected`); an encounter in a fault window is dropped and counted.
- New optional `dec` / `dec_out` columns (None when absent): `opt, arm, cand, side, gapS_min, tail_pred, dv0, dvDec`.
### The learned file (A3 writes, package B's Lua reads)
- Format 1 = today's single model table. While there is no challenger the file stays format 1 (the champion alone), so
  0.4.22 keeps loading it; no champion and no challenger = no file content change (rules).
- Format 2 (only with a challenger): `return {format = 2, champ = <format 1 table or absent = rules>, chall = <format 1
  table>, open = {...} (optional)}`. The challenger is exported with drive = true.
### Registry (A3)
- `data/learn/models/<id>.lua` (format 1 text) + `<id>.json`: id, sha256 (of the .lua bytes), mfv, train_sessions,
  eval_cutoff, parent (champion id at training or null), status (candidate | challenger | champion | dropped | retired),
  origin ("trained" | "found": a hash seen on the PC that matches no known model).
- `data/learn/state.json`: champion, challenger, trial {start_session, sessions}, pc_sha256 (the PC file's hash last
  deployed or fetched). Written only by `python3 -m brain.learn.auto commit`, after a successful deploy.
### brain.learn.auto (A3) and the shell (A2)
- `python3 -m brain.learn.auto decide --data DIR --current FILE --out FILE --report FILE [--dry-run]`: reads rows.jsonl,
  enc.jsonl and manifest.json of DIR, the PC's current file (may not exist); exit 0 = changed (writes --out and
  `<out>.state.json`), 10 = unchanged (reason in the report), 2 = error. One transition per run: trial verdict (promote /
  drop / continue) if a challenger is in trial, else a candidate check. --dry-run writes only the report.
- `python3 -m brain.learn.auto commit FILE.state.json`: atomically installs the pending state and model statuses.
- Shell: `tools/learn_after_drive.sh [--dry-run]` and `tools/deploy_learned.sh FILE | --rollback`; the "remote" is
  replaceable by a local folder with `FD_FAKE_PC_DIR` (tests), the auto command by `FD_LEARN_AUTO`.

## Package B contracts (11.12., the senior's decisions; B1 limits + format, B2 vown wiring, B3 logging work to these)
- Mode-aware inputs, narrowed: B logs `x.mode` ("oncoming" | "near" | "lanes") on every dec row; an mfv 1 / 2 model gives
  NO verdict when `x.mode` is "near" or "lanes" (they were trained on oncoming passes only; Lua `features` and Python
  `derive` agree). The real mode-aware features (needSpawn / sight optional by mode, `mode` as a feature) come with mfv 3
  in package D, where the option features are designed; adding them to mfv 1 / 2 now would change today's training.
- Hard bold minimum: reserve `boldFits` / `boldWhy` and every vown path compare the sight with the hard minimum and the
  divider crossing UNscaled; k scales only the soft floor and the plain need. k nil (rules) = today, byte-identical.
- `passnet.loadFile(tbl)` -> {format 0 | 1 | 2, champ, chall, open} or nil, why. `{}` = format 0 = rules. A refused
  champ or chall refuses the whole file (rules, why logged), as a refused format 1 file does today.
- `VEH.passnetState()` = {on, id (champ id), model (champ), chall, challId, open, format, why}. The `passnet` event
  adds `chall` (id) and `format`.
- Arm per encounter (lead id + track gen), drawn once and kept: "draw" (data mode's experiment, plan.explore table),
  "rule" (VEH.pmRule), else in LEARNING mode with a challenger: one extra e.rng() draw, < 0.5 -> "chall", else "champ";
  otherwise "champ". No challenger = no extra draw (today's draw sequence). The arm's model decides (VEH.passModel) only
  if it says drive = true; "champ" without a driving champion = the rules, mid = nil. LEARNED mode: always "champ".
- dec rows add `arm`, `mid` (the arm's model id or nil), `opt` = {side = "far" | "near" | "lanes", k (the plan's sight
  scale or nil), tail (style.reserveTail), gapS = 0, runT (style.runT), src = arm, p} with p = 1 for champ / chall / rule
  (B has no option draws) and p = nil for the legacy continuous k draw; `cand` = the sides whose plans hold this round
  (in B the chosen plan's side only; C fills both). `m` (the verdict) is the arm's model's.
- dec_out adds `side`, `gapS_min` (m, least body gap to the passed car while beside it), `tail_pred` (s, the planned
  reservation margin at the start), `dv0` (m/s, own minus lead speed when the own car left its lane), `dvDec` (m/s, the
  same at the start decision); `onc_t` stays the measured one.
- `enc` (contract above) per encounter = lead id + gen: t0 = its first dec open, t1 = its end; end "passed" (a
  decision res "done"), "run_end", "gone" (the track lost or its gen changed), "dropped" (another lead took over while
  this one is still tracked); behind = (the start of the completed pass, else t1) - t0; starts / aborts counted over its
  decisions (abort and back both count as aborts); crash = a telemetry hit (st.hitDmg rose) between t0 and t1; near =
  any of its returns with onc_t < 1.0 s. Sent after the encounter's last dec_out (a delayed onc_t flush included).
- Version 0.4.23 (main.lua, log.lua, link.lua MOD_VERSION and the tests that pin it).

## Package C contracts (11.12., the senior's decisions; C1 works to these)
- Scope narrowed: C = opening 1 only (side + k). The plumbing of tail, gapS and runT per plan (fitting, shoulder
  planning, probe, runtime checks; runT at the first runHold) is package C2, done before opening 2 can be due (>= 40
  experiment encounters per opening-1 value is many drives away). Until C2 the Lua draws only knobs it can apply.
- Supported knobs in code: `VEH.OPT_SUPPORTED = {"side", "k"}` (this order); values: k 0.8, 0.6 (default nil = today's
  path); side: the flip (the side today's path would not take). Open set = the learned file's `open`
  (VEH.passnetState().open) intersected with the supported knobs, in the supported order; a file without `open` (format
  0 / 1, or format 2 without it) = `VEH.OPT_OPEN_DEFAULT = {"side", "k"}`. An open set with no supported knob = no draws.
- Draw (VEH.exploreDraw(true), still exactly two e.rng() calls when u < e.p, one otherwise: the draw sequence of the
  other draws stays): u = e.rng(); u >= e.p -> false (as today). Else draw = e.rng(): the knob = open[1 + floor(draw *
  #open)] (uniform over knobs); within the knob the non-default value uniformly from the same draw's remainder
  (r = draw * #open - (i - 1); k: r < 0.5 -> 0.8 else 0.6). Policy = {u, knob, k = 0.8 | 0.6 | nil, flip = true | nil,
  p = e.p / #open / (#values of that knob: k 2, side 1)}. With an empty open set u < e.p -> false, and those leads go
  to the model, not "rule": VEH.pmRule = e.p <= u < e.p + PM_RULE_P.
- GE data mode share: `EXPLORE_P` 0.2 -> 0.25 (= P_OPT). Rule 10 %, model 65 %.
- The arm "draw" = the lead's draw policy is a table (VEH.passExplore(plan.id)), not plan.explore: a near plan
  (VEH.nearPlan builds it without explore) of a drawn lead is still "draw" (B's pmArm read plan.explore: a near plan of a
  drawn lead got "champ").
- Side flip in VEH.passRound, only for a lead whose policy has flip: today's choice first (far = the PS.plan oncoming
  plan; near when the far one is missing or not VEH.nearClear). Default far (an oncoming plan that is clear): ask
  VEH.nearPlan as today's near branch does (same NEAR_RETRY_T rate limit, same near_ skip rows); if it holds, take it.
  Default near: take the far plan back if PS.plan gave an oncoming one. Otherwise the flip is void (plan.optVoid = true):
  the default side drives. Mode "lanes" (no oncoming plan, lanes mode): void. Sticky side (review F3): the first round the
  flip applies (not void) stores `pol.side` ("far" | "near"), the side taken; later rounds of the same policy aim at it
  (near: VEH.passNearAsk, rate-limited as now; far: the oncoming plan, if it exists). A stored side whose plan does not
  hold this round is void for that round (the default side drives, `pol.side` is kept). Before a side is stored the rule
  above applies as before.
- cand = the sides evaluated this round whose plans held ("far" for an oncoming plan, "near" for a near plan, "lanes"
  for a lanes plan), in that order; outside a flip the near side is evaluated only where today's code asks for it (so
  the rule, champion and challenger rounds stay byte-identical to B).
- opt on dec rows: {side (the plan's), k (VEH.passSightScale), tail, gapS = 0, runT, src = arm, p, knob, void}: for
  "draw" p = the policy's p, knob = policy.knob, void = true when a flip could not apply; others as in B (p = 1, no
  knob). The legacy continuous k is gone (p is never nil now).

## Review B + C (Codex review of ffe760a..e1b112f, 11.12.)
- [x] F1 passAccept: a fresh plan of another mode is never the same pass (refused "rebuild"), rolled window or not.
- [x] F2 the draw policy lives for the lead's track generation: passDecisionClose no longer clears `e.pass`.
- [x] F3 the flipped side is sticky (`pol.side`, see Package C contracts); a stored side that does not hold is void.
- [x] F4 `enc` adds `ts` (the vehicle clock at sending); the dataset places t0 / t1 on the GE clock with the record's
  `ge_t` less (ts - t) before the fault windows (without `ge_t`: the raw t0 / t1 as before; `ts` stays out of the row).
- [x] F5 a run-stopping crash (`c.crash` action in VEH.tick) marks the open encounter `crash = true`.
- [x] F7 a plan-less (waiting-only) encounter gets its arm in format 2 (VEH.pmArm({id = id}), kept in pmLead).
- [x] F8 the wait-row dedupe also compares the option's side (plan mode), void and the cand list (`dec.rowKey`).
- Not taken (recorded): 6 (an abort's return confirmed a frame later loses onc_t on dec_out / enc.near: rare), 9
  (dvDec / dv0 use the frame of st.oppV: a small timing error).

## Package D contracts (11.12., the senior's decisions; D1a Python, D1b passnet.lua, D2 vown work to these)
- Split: D1a (Python: mfv 3 features, fitting, export, the trainer's switch), D1b (passnet.lua: mfv 3 eval, loadFile,
  M.choose, parity with D1a's exported file), D2 (vown: VEH.passModel uses M.choose for an mfv 3 arm model). Today's
  files are mfv 1 / 2: D's Lua paths stay dormant until an mfv 3 challenger is trained from option data.
- mfv 3 features = mfv 2's 13, then `near`, `lanes`, `kOff` (16). Raw x keys: today's, plus `mode` and `k`.
  - mode "oncoming" or absent: requires v, vL, tPass, sight, needSpawn as today; near = lanes = 0.
  - mode "near" / "lanes": requires v, vL, tPass only; sightT, rSpawn, rNeed = None (z 0); near = 1 / lanes = 1.
  - kOff = 1 - k when the mode is oncoming and k is a number in (0, 1], else 0; with k unknown (a hand row) None.
  - Per-side effects in opening 1: k exists only on the far side, so kOff is the far x k term already; side x tail /
    gapS / runT terms come with those knobs (mfv 4, after C2).
- Training rows' k: the row's `opt.k` (B onwards; nil = 1, today's path); else `explore.k` when explore is a table
  (the old continuous draw); else 0.6 when pm == "go" (the champion's PM_K), else nil (= today's path, kOff 0). Hand
  rows: k unknown (kOff None: z 0 gives their rows no gradient on kOff's weight, "hand rows never feed knob effects").
- Sign constraints on lin heads: the crash and near heads' weight on kOff >= 0 (more boldness never predicted safer),
  projected after each step as NONPOSITIVE is today. L2 on the weights (keep today's if there is one; else a small
  fixed lambda, documented). mlp heads unconstrained.
- Export: format 1 table with mfv 3; check vectors cover oncoming with k nil / 0.8 / 0.6, near and lanes.
- The trainer's switch (brain.learn.auto / train): a candidate is mfv 3 once the training rows hold >= MIN_OPT (40)
  draw encounters for each opening-1 value (k 0.8, k 0.6, the side flip not void); else mfv 2 as today. Reported.
- passnet.lua: INPUTS[3] = 16, M.features(x, 3) mirrors derive (parity test on the exported checks).
  `M.choose(model, cands)`: cands = array of {x = raw dec x of that candidate's plan, side = "far" | "near" | "lanes",
  k = nil | number}, cands[1] = the default. Each is evaluated with x' = a copy of x with mode (far -> "oncoming") and k.
  Returns (i, verdicts): i = the index of the going candidate with the lowest goCost, the default unless another is
  lower by more than 1e-9 (ties to the default); nil when none goes. mfv 1 / 2: not used.
- D2 (vown): for an arm model with mfv 3 in VEH.passModel: the default plan, the open set's single moves whose hard
  checks hold (side: the other side's plan this round, passRound hands far0 / near to passModel, the near side asked as
  the flip does; k 0.8 / 0.6 only when the default is sight-held, valid iff its sight check passes at that scale); the
  choice: a far k -> plan.pmK = k and the hold released; near / far -> that plan; none goes -> today's model wait (hold
  "model", PM_HOLD_S). The dec row logs opt (src = arm, p = 1) and cand as now. mfv 1 / 2 arms: today's code.

## Review D (Codex review of 36ee9a1..4d0c504, 11.12.; brief docs/briefs/q131_D_review_fixes.md)
Done (G1-G5 and the minor ones):
- G1: a plan the model's side choice decided carries `plan.pmSide` (VEH.passSide, kept by VEH.pmKeep); VEH.passRound
  sets `obs.exploreGen` and VEH.passAccept checks the generation also for it (data mode off, unscaled plan).
- G2: VEH.passSide's lock "far" holds only while `VEH.nearClear(far0)`; otherwise the model chooses afresh and L.side
  follows. The lock "near" holds while the near plan holds.
- G4: the wait cost is the situation's: M.choose / Model.choose judge every candidate (goCost, go) with the default's W
  (a default without a verdict: no choice); fit_head for mfv 3 holds the wait head's weights on near / lanes / kOff at 0
  (lin and mlp). Fixtures regenerated, a "waitOwn" case added.
- G5: opening_counts counts k 0.8 / 0.6 only on opt.knob "k" rows with opt.side "far" (src draw, not void).
- Minor: features.row_input (mfv 3) drops any k of x; the dec row's x carries opt.k (so `m` scores the scaled pass) and
  the wait-row dedupe key adds pmK and pm; passnet.lua header: k = "unknown" is training-only.
Not taken: (3) a champion mfv 2 with an mfv 3 challenger draws the arm before the flex draw in data mode: the order of
two independent uniform draws, no bias; pmKeep copying pm "go" across a shape change (pre-existing, the pass's own
checks still decide).
