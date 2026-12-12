# q131 B1: the hard bold minimum unscaled everywhere; the learned file's format 2 in passnet.lua; mode guard

**Goal:** three pure-module changes with tests, no vown wiring yet (B2 does that): (1) the hard bold minimum is never
scaled by a sight scale k (Codex critique 4, Critical); (2) `fearless/passnet` loads the learned file's format 1 and
format 2; (3) a dec x with `mode` "near" or "lanes" gets no verdict from an mfv 1 / 2 model, in Lua and in Python.

**Context:** read docs/briefs/q131_model_phase1.md: "The option of a pass" (hard limits table), "Package A contracts"
-> "The learned file", and "Package B contracts" (binding). Code: mod/fearless_driver/lua/common/fearless/reserve.lua
(`boldFits`, `boldWhy`, `sightOk`, `boldNeed`: `sightScale` / `k`), mod/fearless_driver/lua/common/fearless/passnet.lua
(`M.load`, `M.features`, `M.eval`), brain/learn/features.py (`derive`, `raw_input`). The sight scale k comes from
`VEH.passSightScale(plan)` in vehicle/extensions/fearless/vown.lua (plan.pmK = the model's 0.6, plan.explore.k = data
mode's 0.5-0.85); grep vown.lua for `sightScale` and `boldFits` / `boldWhy` call sites to find EVERY path where k reaches
the hard minimum (b.min / hardMin / boldMin), including vown's own `passSightOk` with `plainFirst`.

**Work:**
1. Hard minimum unscaled: in reserve.lua `boldFits` -> `nb = max(floor0 * k, hardMin, div)`; `boldWhy` -> compare
   `sight` with `b.min + m - tol` (no k). The soft floor (boldFloor) and the plain need stay scaled. Check vown.lua's call
   sites: if any path still scales the hard minimum (or the divider crossing), fix it there with the smallest change
   (vown.lua is at Lua's 200-local limit: no new top-level locals; use VEH.* functions). Do not change any path where
   k is nil (the rules' default: today's behaviour must stay byte-identical).
   Tests (tests/lua/test_reserve.lua and tests/lua/test_vown_passmodel.lua): boldFits / boldWhy with k 0.6 keep the hard
   minimum whole; a blind crest (sight just above k x hardMin but under hardMin) refuses the start for the model's k (pmK
   0.6) AND for an experiment's k (explore.k 0.5), while the rule drive (k nil) is unchanged (existing tests stay green).
2. passnet.lua `M.loadFile(tbl)` -> `file, why`: `file = {format = 1|2, champ = model|nil, chall = model|nil, open =
   table|nil}` or nil + reason. Rules:
   - `tbl.format == 1` (or a table with mfv/heads, i.e. today's single model): champ = M.load(tbl); a refused model ->
     nil, why (as today: the whole file is off).
   - `tbl.format == 2`: champ = M.load(tbl.champ) when tbl.champ ~= nil (absent = rules: champ nil); chall =
     M.load(tbl.chall) when present; a refused champ or chall -> nil, why ("champ: ..." / "chall: ..."); `open` must be
     nil or an array of strings from {"side", "k", "tail", "gapS", "runT"} (else nil, why); champ and chall with the same
     id -> nil, "same id".
   - An empty table `{}` (no format, no model keys) -> `{format = 0}` = rules, no error.
   - Anything else -> nil, why.
   Keep `M.load` and `M.FORMAT = 1` unchanged (models are format 1 tables). Tests in tests/lua/test_passnet.lua: format 1,
   format 2 with and without champ, chall missing, a broken chall, bad `open`, same ids, `{}`.
3. Mode guard: `M.features(x, mfv)` returns nil when `x.mode` is "near" or "lanes" (mfv 1 / 2 were trained on oncoming
   passes only); `x.mode` nil or "oncoming" = today. Same in Python `brain/learn/features.py` `derive` (raw_input must carry
   `mode` through: it is a string, not in FEATURES; read it from the dict without changing the numeric vector). Tests in
   both languages; check the Python training row selection is unchanged for rows without mode (tests/test_learn.py green).

**Limits:** only reserve.lua, passnet.lua, brain/learn/features.py, the minimal vown.lua lines for item 1, and the
tests named. Do not touch tools/, brain/dataset/, brain/learn/{auto,gate,registry,luatable}.py, style.lua, the weights
file. No version bump. No git add / commit (the senior commits).

**Requirements:** LuaJIT 2.1 / Lua 5.1 syntax; English comments in the house style (short, why not what); no globals.
Tests ONLY via `tools/run_lua_tests.sh <test_file_names>` (single tests: `LUA_TEST_ONLY="part of name|other"
tools/run_lua_tests.sh test_vown_passmodel`); never call luajit directly, never `pkill -f`. Python: `python3 -m
unittest discover -s tests`.

**Definition of Done:** `tools/run_lua_tests.sh test_reserve test_passnet test_vown_passmodel test_vown_pass` green;
`python3 -m unittest discover -s tests` green; a short final message: changed files, each scaled-minimum path you found
and how it is fixed, test counts.

**Size:** about 40 commands. If it clearly needs more, stop and report what is left (done, exact next step, files, test
state, open questions).
