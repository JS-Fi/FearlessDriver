"""Versions and feature lists of the training table (docs/nn-research.md section 5, items 3-4).

``x`` of a ``dec`` line is read in exactly this order; a feature the game did not log
(absent from ``x``) is ``None`` in the row, never 0.
"""

from __future__ import annotations

BUILDER_VERSION = 17  # 2: wx_* columns; 3: mark column; 4: hand_meet rows, the split stratified per source;
# 5: exclude decision times near recoveries; 6: exclude decision-to-outcome spans overlapping recoveries
# 7: explore column; 8: mod column, GE decision time t, outcome time t_out and telemetry damage hit for AI rows, a pass whose crash caused the recovery kept
# 9: pm column (what the pass model did with the decision: go, wait, spent, try, rule; None = it does not drive)
# 10: pass fv 2 adds the surface-scaled acceleration, braking and lateral limits
# 11: meeting outcome columns act1, lost, hit (meet rows; the bool from meet_sample) and rule (q109 meeting draws)
# 12: flex column (q109 pass length draws)
# 13: turner column (q119: a hit by a traffic car that turned round on the road) and the recover.LEFT_OUT windows
# 14: q123 hand_pass / hand_skip rows carry the three abilities (fv 2) when the log lets them be rebuilt (hand.abilities)
# 15: confirmed episode faults, encounter summaries and optional decision/outcome columns
# 16: level column (q103: the driving level, 30-150, of an AI decision; None = a log from before the level)
# 17: q137c: the q155 encounter surrogates gap_min, ttc_min, a_min, onc_min on enc rows (cost/label only; None = older log)
DV_SUPPORTED = frozenset({1})  # decision-schema versions the builder reads
PASS_ABILITIES = ("aAcc", "aBrk", "aLat")
PASS_V1 = ["v", "vL", "gapL", "ids", "gapMode", "dPass", "tPass", "sight", "need", "needSpawn", "boldMin",
           "div", "marginA", "marginB", "okB", "tm", "vt", "vlat", "hw"]

FEATURES: dict[tuple[str, int], list[str]] = {
    ("pass", 1): PASS_V1,
    ("pass", 2): [*PASS_V1, *PASS_ABILITIES],
    ("meet", 1): ["v", "onc_v", "d", "hw", "own_w", "onc_w", "strip", "holds", "cap", "capGap", "room", "need",
                  "standing", "oncStill", "k_fgap", "k_nmeet", "k_fastv"],
}

# fixed key order of every row (JSONL, sort_keys=False); labels a source has no value for are None
ROW_KEYS = [
    "row_id", "source", "file", "session", "mod", "run_id", "car", "did", "seq", "watch", "t", "tgt", "gen", "kind",
    "fv", "fsrc", "act", "why", "x", "explore", "pm", "flex",
    # AI pass outcome (dec_out)
    "res", "t_wait", "t_man", "gap", "onc_t", "dmg", "out_why",
    # (t_out: the outcome's GE time; hit, start rows: the largest telemetry damage rise between two samples from the
    # start to HIT_PAD_S after the outcome; dmg is the vehicle's coarser own reading)
    "t_out", "hit",
    # (q119: turner, True when a traffic car near the own car at the hit had turned round on the road: brain.dataset.turner;
    # None = no hit to judge)
    "turner",
    # AI meeting outcome (meet_sample)
    "decision", "v_min", "contact", "gap_min", "holds", "dur", "wait_s", "bind", "needless",
    # (q109: act1 the first act, lost s against v0, hit a damage rise beside THAT car, rule the most cautious act
    # the rules would have chosen; None = the log had none. hit is the bool of a meet row, a number on a pass row)
    "act1", "lost", "rule",
    # hand rows (the customer's own driving against the shadow verdict); AI pass rows get side from dec_out
    "clean", "crash", "side", "standing", "ai_verdict", "too_cautious",
    # BeamNG.Earth weather at the decision (latest ``wx`` event before it; None = the log had none)
    "wx_on", "wx_rain", "wx_snow", "wx_tempC", "wx_code",
    # the owner's mark key: "good" / "bad" when the decision falls in a mark's 20 s window (None = no mark)
    "mark",
    "split",
    "opt", "arm", "cand", "gapS_min", "tail_pred", "dv0", "dvDec", "fault", "level",
]

ENC_KEYS = [
    "enc_id", "session", "file", "mod", "run_id", "car", "t0", "t1", "arm", "mid", "opt", "end",
    "behind", "starts", "aborts", "crash", "near",
    # (q137c: the q155 encounter surrogates, None when the log has none; they feed the near cost, not a model input)
    "gap_min", "ttc_min", "a_min", "onc_min",
]
