# q131 A1: dataset builder 15 (faults, enc rows, new optional columns)

**Goal:** `python3 -m brain.dataset` (builder version 15) drops confirmed fault episodes, writes `enc.jsonl` and carries the
new optional dec / dec_out columns; Python unit tests cover it.

**Context:** read docs/briefs/q131_model_phase1.md, sections "Rows that must not teach" and "Package A contracts" (the
contract is binding: column names, key order, file name). Code: brain/dataset/{build.py, schema.py, reader.py, recover.py,
__main__.py}; tests in tests/test_dataset.py (unittest). Logs for inspection: data/pc/logs/*.jsonl (read-only, large: grep,
do not cat whole files).

**Work:**
1. `brain/dataset/faults.py`: one place that says whether a decision episode is a confirmed fault: (a) recover.LEFT_OUT
   windows (move the check here or call it; keep recover's behaviour), (b) direct fault diagnostics. For (b) the known case
   is q129 (fixed in mod 0.4.22): at own speed v > 30 m/s, a pass decision whose logged reason names the pass line / ground
   probe not being ready in time (the probe budget ran out). Find in the logs which `why` / `out_why` values (or marker
   fields) on mod < 0.4.22 dec / dec_out rows actually name that; use ONLY a reason that names the fault, never a plain
   "gave up" or a crash. If no such reason exists in the logs, implement the mechanism with an empty table and say so.
   q130 (steep return into a gap) is NOT a fault: it stays in.
2. A whole decision episode (the AI pass rows of the same did / chain up to its outcome) is dropped together, before any
   label that spans rows is formed. The manifest counts dropped rows per reason (`faults` {reason: rows}).
   `--keep-faults` keeps them with a new column `fault` = the reason (None otherwise), for the sensitivity report.
3. enc rows per the contract into `enc.jsonl` (written by `write`, deterministic order: session, run_id, t0). Manifest:
   `enc_rows`, `enc_rejected`. No enc events exist in the logs yet (package B adds them): tests use synthetic logs.
4. Optional columns `opt, arm, cand, side, gapS_min, tail_pred, dv0, dvDec` appended to ROW_KEYS (dec fields for opt, arm,
   cand, dvDec; dec_out fields for side, gapS_min, tail_pred, dv0); None when absent. The existing `side` column of hand
   rows: keep its meaning for hand rows and fill it from dec_out for AI pass rows (document in schema.py).
5. BUILDER_VERSION 15 with its comment line. Nothing else changes in existing rows (a run on today's logs gives the same
   rows except the new None columns and dropped fault episodes).

**Limits:** only brain/dataset/ and tests/test_dataset.py (+ a new test file if cleaner). Do not touch brain/learn/, tools/,
mod/, docs/ (except nothing). No new dependencies (stdlib only). No commits, no git add.

**Requirements:** Python 3 stdlib, type hints as in the existing code, deterministic output, English comments.

**Definition of Done:** `python3 -m unittest discover -s tests -p 'test_dataset*.py'` and `python3 -m unittest discover -s
tests` pass; `python3 -m brain.dataset data/pc/logs --all --no-write` runs and its report shows the fault counts; a short
list of which fault reasons you found (with counts) in your final message.

**Size:** about 40 commands. If it clearly needs more, stop and report what is left.
