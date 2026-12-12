# q131 D1b: passnet.lua reads and evaluates feature version 3, and M.choose

**Goal:** the car's model code (mod/fearless_driver/lua/common/fearless/passnet.lua) loads, checks and evaluates an
mfv 3 model exactly as Python's brain/learn does (D1a, commit 177a075), and offers `M.choose`. mfv 1 / 2 unchanged.

**Read:** docs/briefs/q131_model_phase1.md -> "Package D contracts"; Python's side: brain/learn/features.py (derive,
row_input), brain/learn/model.py (Model.lua export with CHECK_INPUTS_V3, Model.choose). passnet.lua whole (~214 lines).
Existing Lua tests of passnet (tests/lua/test_passnet*.lua) and how they compare with Python-exported fixtures (find
the fixture files they load, e.g. under tests/lua/fixtures or tests/fixtures).

**D1a's decisions to mirror:**
- mfv 3 features: the 13 of mfv 2, then near, lanes, kOff (16). mode nil or "oncoming": as mfv 2 (v, vL, tPass, sight,
  needSpawn required). mode "near" / "lanes": v, vL, tPass required; sightT, rSpawn, rNeed nil (z 0); flags 0/1.
  Any other mode string: nil (no verdict). kOff = 1 - k for oncoming with k a number in (0, 1], else 0; near / lanes 0.
  (Python's "unknown" k exists only in training rows; Lua never sees it.)
- mfv 1 / 2 keep returning nil for near / lanes.
- choose: Python's index is 0-based; Lua returns 1-based. `M.choose(model, cands)`: cands = array of {x, side = "far" |
  "near" | "lanes", k}; cands[1] the default; each evaluated on a COPY of x with mode (far -> "oncoming") and k; returns
  (i, verdicts) with i = the going candidate with the lowest goCost, the default unless another is lower by more than
  1e-9; a default that does not go yields to the lowest going one; nil when none goes. nil verdicts (missing inputs)
  never chosen. A model whose mfv is not 3 -> nil, "mfv".

**Do:**
1. passnet.lua: INPUTS[3] = 16; M.features(x, 3); M.eval for mfv 3; loadFile / validation accepts mfv 3 (its check
   vectors must reproduce within CHECK_TOL, as for 1 / 2); M.choose. Update the header comment's format description.
2. A fixture: export an mfv 3 model from Python with fixed synthetic rows (a small script or a Python test that writes
   the file; follow how the existing v2 fixture was made and note the command in the test) and a Lua test that loads it,
   passes its checks, and compares M.choose with Python's choose on the same candidate sets (ties, the 1e-9 margin, a
   non-going default, none going, near and lanes candidates).
3. Lua tests for mfv 1 / 2 unchanged (they must still pass as they are).

**Limits:** passnet.lua stays pure (no globals, no game API). Don't touch vown.lua (D2). Lua tests ONLY via
`tools/run_lua_tests.sh <names>`; never bare luajit, never `pkill -f`; afterwards no luajit left. Python suite
`python3 -m unittest discover -s tests` stays green (295). No commits. English, file style, no AI attribution.
**Context limit:** ~50 tool calls; at a context-limit notice return a hand-off.
**Report:** changed functions, fixture and how it is made, tests and counts, anything that did not fit.
