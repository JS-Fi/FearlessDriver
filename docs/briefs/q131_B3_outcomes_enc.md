# q131 B3: dec_out measurements (side, gapS_min, tail_pred, dv0, dvDec), the `enc` encounter summary, version 0.4.23

**Goal:** the outcome fields and the per-encounter `enc` event the champion / challenger gate needs, exactly to the
contract, with a log round trip through the Python dataset builder; version 0.4.23.

**Context:** read docs/briefs/q131_model_phase1.md "Package A contracts" -> "enc rows" and "Package B contracts"
(binding). Code: mod/fearless_driver/lua/vehicle/extensions/fearless/vown.lua `VEH.passDecisionOpen / Close / Lead /
RunEnd / Flush / Outcome`, `VEH.passDecision` (dec rows; B2 added arm / opt there: the encounter's arm and opt come from
it), the `st.hitDmg` telemetry hit, the return's `dec.oncT`; find where the pass knows the passed car's lateral body
gap while beside it, the planned reservation margin at the start (reserve tail / margin), and the moment the own car
leaves its lane (grep `sideGap`, `tail`, `left`, `phase` in vown.lua and common/fearless/pass.lua / reserve.lua).
brain/dataset/build.py already parses `enc` and the new dec / dec_out columns (package A); tests/test_dataset.py.

**Work:**
1. dec_out (`dec.out`) adds: `side` (the started plan's: "far" | "near" | "lanes"), `gapS_min` (m, least measured body
   gap to the passed car while beside it; nil if never beside), `tail_pred` (s, the planned reservation margin at the
   start), `dv0` (m/s, own minus the lead's speed when the own car left its lane; nil if it never left), `dvDec` (m/s,
   the same at the start decision). Cheap: per frame only a min / one capture, no new probes.
2. `enc` event (same envelope as `dec` / `dec_out`, `c.send("enc", st.runId, {...})`) per encounter = lead id + track
   gen, with exactly: arm, mid, opt, t0, t1, end, behind, starts, aborts, crash, near (rules in the contract). Keep the
   encounter state in st (VEH.* helpers; vown.lua is at the 200-local limit). Send it after the encounter's last dec_out
   (the delayed onc_t flush included); a run end flushes and sends "run_end".
3. Version 0.4.23: MOD_VERSION in lua/ge/extensions/fearless/main.lua and link.lua, DEFAULT_MOD_VERSION in log.lua, and
   the tests pinning "0.4.22" (tests/lua/test_ge_smoke.lua, tests/lua/test_link.lua; leave Python fixtures that test old
   logs alone unless they assert the current version).
4. Tests: tests/lua/test_declog.lua (or test_vown_passmodel.lua): a passed encounter (enc end "passed", starts 1, behind
   = start - t0), an abort then a pass (aborts 1, starts 2), a lead that changes (dropped / gone), run end (run_end), a hit
   (crash true), a late onc_t < 1.0 (near true, enc after the delayed dec_out); dec_out new fields present on a pass.
   Python: one test in tests/test_dataset.py that feeds a small synthetic 0.4.23 log with dec / dec_out / enc records
   (the shape the Lua writes) through the builder and gets one enc row and the new columns.

**Limits:** vown.lua, the three version files, the tests named. Do not touch passnet.lua, reserve.lua, style.lua,
brain/ (except a test in tests/test_dataset.py), tools/, the weights file. No git add / commit.

**Requirements:** LuaJIT 2.1 / Lua 5.1; English comments in the house style; no globals; no new top-level locals in
vown.lua. Tests ONLY via `tools/run_lua_tests.sh <names>`; never luajit directly, never `pkill -f`; Python `python3 -m
unittest discover -s tests`.

**Definition of Done:** `tools/run_lua_tests.sh test_declog test_vown_passmodel test_vown_pass test_ge_smoke test_link
test_log` and the Python suite green; final message: changed functions, where each measurement is taken, test counts.

**Size:** about 40 commands; if it clearly needs more, stop and report what is left.
