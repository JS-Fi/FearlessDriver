# q131 B2: vown reads the learned file's format 2, champion / challenger arms per encounter, opt / arm / cand on dec rows

**Goal:** the car loads format 0 / 1 / 2 learned files (B1's `passnet.loadFile`), assigns each encounter an arm, lets the
arm's model decide, and logs `x.mode`, `arm`, `mid`, `opt`, `cand` on dec rows; with a format 1 file or no file the
driving and the dec rows' existing fields are exactly today's.

**Context:** read docs/briefs/q131_model_phase1.md "Package B contracts" (binding: field names, arm rules, p, the
no-extra-draw rule) and "Deploy: champion and challenger". Code: mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua
`VEH.passnetState`, `VEH.passnetStart`, `VEH.passnetVerdict`, `VEH.pmRule`, `VEH.pmLead`, `VEH.pmGo`, `VEH.passModel`,
`VEH.pmKeep`, `VEH.passDecision` (the dec row), `VEH.passExplore` / `VEH.exploreDraw` (data mode's rng `st.explore.rng`),
`VEH.passSightScale`; common/fearless/passnet.lua `M.loadFile` (B1, already in the tree); common/fearless/style.lua
(reserveTail, runT). Tests: tests/lua/test_vown_passmodel.lua (its `model()` and `drive()` helpers; `r.calls` counts
data mode's rng draws), tests/lua/test_declog.lua.

**Work:**
1. `VEH.passnetState()` via `VEH.PN.loadFile(w)`: {on, id, model (champ), chall, challId, open, format, why}. on = 1 when
   a champ or a chall loaded. `{}` / missing / refused = rules as today (why kept). `VEH.passnetStart` adds `chall` and
   `format` to the `passnet` event; `mode` ("learning" / "learned") when any loaded model says drive.
2. `VEH.pmArm(plan)` -> arm, model: per lead id + track gen (keep it in `VEH.pmLead`'s record): "draw" when
   `type(plan.explore) == "table"`, "rule" when `VEH.pmRule(plan.id)`, else "chall" / "champ" by ONE extra
   `st.explore.rng()` draw (< 0.5 = chall) only in LEARNING mode (st.explore) with a challenger, else "champ". The draw
   happens once per encounter and is kept across rounds, retries and fresh plans. model = the arm's model when it says
   drive = true, else nil (rules).
3. `VEH.passModel` and `VEH.pmGo` use the arm's model instead of `passnetState().model` (pass the model in; vown.lua is at
   Lua's 200-local limit: no new top-level locals, VEH.* only). A champ arm without a driving champion and a chall arm
   behave like today's "no drive" path for that lead. `VEH.passnetVerdict(x, model)` logs the arm's model's verdict
   (m.id = its id); for draw / rule arms the champion's as today.
4. The dec row (`VEH.passDecision`): `x.mode = plan and plan.mode`; top-level `arm`, `mid`, `opt` = {side ("far" for
   mode oncoming, "near", "lanes"), k = VEH.passSightScale(plan), tail = style reserveTail, gapS = 0, runT = style runT,
   src = arm, p (1 for champ / chall / rule; nil for draw)}, `cand` = {opt.side} (C fills both sides). Without a plan
   (skip rows with no plan) arm / opt / cand stay nil. Do not change existing fields or their values.
5. Tests (tests/lua/test_vown_passmodel.lua, new cases): format 1 file = today (existing tests untouched and green; also
   r.calls unchanged); format 2 champ + chall in learning mode: the arm draw is one extra rng call per encounter, kept
   over retries; arm chall decides with the challenger's verdict (a go challenger vs a wait champion); learned mode
   never uses the challenger; format 2 without champ: champ arm = rules (mid nil); `{}` = rules; dec rows carry
   x.mode, arm, mid, opt (p, src), cand; test_declog green.

**Limits:** only vown.lua and the tests named (plus tests/lua fixtures if needed). Do not touch passnet.lua, reserve.lua,
style.lua, brain/, tools/, the weights file, the version. No git add / commit.

**Requirements:** LuaJIT 2.1 / Lua 5.1; English comments in the house style; no globals; no new top-level locals in
vown.lua. Tests ONLY via `tools/run_lua_tests.sh <names>` (`LUA_TEST_ONLY="a|b" tools/run_lua_tests.sh test_x` for
single cases); never luajit directly, never `pkill -f`.

**Definition of Done:** `tools/run_lua_tests.sh test_vown_passmodel test_declog test_vown_pass test_vown_pass_near
test_passnet` green; final message: changed functions, test counts, any contract point you had to interpret.

**Size:** about 40 commands; if it clearly needs more, stop and report what is left.
