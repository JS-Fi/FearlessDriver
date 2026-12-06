# Brief q82: data-mode exploration (bolder decisions in a share of situations)

Repo root (main). Customer decision 6.12.: in data-collection mode the AI
sometimes tries bolder passes and meetings so the dataset gets outcomes of bolder choices (a cautious rule never
tries them, and a refused pass's outcome is unknown). Crashes are acceptable in data mode. Code, comments,
test names English.

## Design (decided)
- **Switch:** only while data mode is on (GE `M.dm.on`, mod/fearless_driver/lua/ge/extensions/fearless/main.lua
  `M.dm`). The GE puts `explore = {p = 0.2}` into the own AI's start command (the same way tuned values go into
  the start command: grep `tuned`/`applied` and the `tune start` event in main.lua and how vown reads them), and
  nothing otherwise. Vehicle side: `st.explore` (nil = off). A saved setting is not needed (data mode is).
- **Draw once per subject, not per frame:** for a pass, per lead (id + gen) per pass episode; for a meeting, per
  oncoming car (id + gen). u ~ U(0,1) from the vehicle's RNG (deterministic in tests: injectable rng);
  exploring when u < p. Store the draw so the decision does not flap.
- **Pass:** when exploring, the sight requirements the acceptance uses are scaled by k ~ U(0.5, 0.85): `need`,
  `needSpawn`, the bold `boldMin`/floor (reserve.lua RS.sightNeed / sightNeedSpawn / boldNeed / boldFits and
  their use in pass.lua ~753-794 and vown's pass acceptance). NEVER relax the check against a tracked oncoming
  car (RS.check over the planned body sweep) or a real ray block short of the crossing (`div` stays).
- **Meeting:** when exploring, the narrow need (vown ~8112, after q78 also slowNeed) is reduced by
  m ~ U(0, 0.4) m, and the meeting speed cap may rise by up to +4 m/s. Never below 2·hw (the body).
- **Log:** every `dec` row (pass and meet, see brain/dataset and docs/nn-research.md §5) and `pass start`,
  `narrow_stop`, `meet_cap` rows of an exploring subject carry `explore = {k = .., m = .., u = ..}`; non-exploring
  decisions in data mode carry `explore = false` (so the dataset knows the policy). The `data_mode run_start`
  event logs p. Update brain/dataset to keep the `explore` field as a column (schema bump; tests in
  tests/test_dataset.py).

## Tests
Lua (fake car): with p = 1 and a fixed rng, a pass the rule refuses for sight (no oncoming car tracked) is
started and logged with explore.k; with a tracked oncoming car conflicting it is still refused; with p = 0 or
data mode off behaviour is unchanged (existing tests green). A meeting short by 0.3 m with p = 1 drives past
slowly, logged with explore.m. GE: the start command carries explore only in data mode. Python: dataset keeps
the explore column.

## Rules
Tests only via `tools/run_lua_tests.sh [-j 6] [files]`; never luajit directly; never `pkill -f`. Python
`python3 -m unittest discover -s tests`. Whole Lua suite at the end. Do not commit; no docs/version changes.
vown.lua and GE main.lua are at Lua's 200 top-level-local limit: new helpers/constants in VEH.* / M.* tables.
Budget ~60 tool calls; stop and report what is left if more is needed. Report ≤ 40 lines.
