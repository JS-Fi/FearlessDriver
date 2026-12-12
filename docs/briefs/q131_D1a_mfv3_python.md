# q131 D1a: model feature version 3 in Python (features, fitting, export, the trainer's switch)

**Goal:** brain/learn can train, evaluate and export an mfv 3 model (the pass's option as features) per the contract
docs/briefs/q131_model_phase1.md -> "Package D contracts" (read it, and "Design" -> "Inputs"). mfv 1 / 2 stay
byte-identical (their exports, ids and check vectors unchanged).

**Code:** brain/learn/features.py (NAMES, MODEL_FEATURES, raw_input, derive), model.py (Head, NONPOSITIVE, fit_head,
Model.lua, CHECK_INPUTS / CHECK_ABILITIES), train.py (rows, hand rows ~line 37-130), auto.py / gate.py (candidate
training), brain/dataset (schema FEATURES, build.py: which row fields exist: opt, explore, pm). Tests: tests/test_*.py
(find the learn / model / features ones).

**Do:**
1. features.py: MODEL_FEATURES[3] = mfv 2's names + ("near", "lanes", "kOff"); raw_input keeps `k` (number) and
   `mode`; derive(x, 3) per the contract (mfv 1 / 2 behaviour unchanged, including None for near / lanes).
2. The training rows' k per the contract (opt.k, explore.k, pm "go" -> 0.6, hand rows unknown) put into the raw x.
3. model.py: the sign constraint (crash and near lin weights on kOff >= 0) in fit_head for mfv 3; L2 per the contract;
   Model.lua for mfv 3 with check vectors (oncoming k nil / 0.8 / 0.6, near, lanes) and `Model.choose(cands)` mirroring
   the Lua contract (for parity tests).
4. The trainer's switch: mfv 3 when every opening-1 value has >= MIN_OPT (40) draw encounters in the training rows
   (opt.src == "draw", not void: k 0.8, k 0.6, side near-or-far flip), else mfv 2; the report says which and the counts.
5. Tests (unittest): derive parity table for all modes and k values; sign constraint holds after fitting synthetic data
   that would push the weight negative; mfv 2 export unchanged (id pinned before/after); choose ties to the default;
   the switch with 39 vs 40 encounters.

**Limits:** Python only (no Lua: D1b does passnet.lua). No new dependencies. English code and comments. No commits.
**Verify:** `python3 -m unittest discover -s tests` all green (277 before). Report the count.
**Context limit:** ~60 tool calls; at a context-limit notice return a hand-off (done, next step, files, test state).
**Report:** changed functions, tests and counts, anything in the contract that did not fit (stop and report it).
