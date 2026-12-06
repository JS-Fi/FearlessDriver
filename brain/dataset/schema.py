"""Versions and feature lists of the training table (docs/nn-research.md section 5, items 3-4).

``x`` of a ``dec`` line is read in exactly this order; a feature the game did not log
(absent from ``x``) is ``None`` in the row, never 0.
"""

from __future__ import annotations

BUILDER_VERSION = 7  # 2: wx_* columns; 3: mark column; 4: hand_meet rows, the split stratified per source;
# 5: exclude decision times near recoveries; 6: exclude decision-to-outcome spans overlapping recoveries
# 7: explore column
DV_SUPPORTED = frozenset({1})  # decision-schema versions the builder reads

FEATURES: dict[tuple[str, int], list[str]] = {
    ("pass", 1): ["v", "vL", "gapL", "ids", "gapMode", "dPass", "tPass", "sight", "need", "needSpawn", "boldMin",
                  "div", "marginA", "marginB", "okB", "tm", "vt", "vlat", "hw"],
    ("meet", 1): ["v", "onc_v", "d", "hw", "own_w", "onc_w", "strip", "holds", "cap", "capGap", "room", "need",
                  "standing", "oncStill", "k_fgap", "k_nmeet", "k_fastv"],
}

# fixed key order of every row (JSONL, sort_keys=False); labels a source has no value for are None
ROW_KEYS = [
    "row_id", "source", "file", "session", "run_id", "car", "did", "seq", "watch", "t", "tgt", "gen", "kind",
    "fv", "fsrc", "act", "why", "x", "explore",
    # AI pass outcome (dec_out)
    "res", "t_wait", "t_man", "gap", "onc_t", "dmg", "out_why",
    # AI meeting outcome (meet_sample)
    "decision", "v_min", "contact", "gap_min", "holds", "dur", "wait_s", "bind", "needless",
    # hand rows (the customer's own driving against the shadow verdict)
    "clean", "crash", "side", "standing", "ai_verdict", "too_cautious",
    # BeamNG.Earth weather at the decision (latest ``wx`` event before it; None = the log had none)
    "wx_on", "wx_rain", "wx_snow", "wx_tempC", "wx_code",
    # the owner's mark key: "good" / "bad" when the decision falls in a mark's 20 s window (None = no mark)
    "mark",
    "split",
]
