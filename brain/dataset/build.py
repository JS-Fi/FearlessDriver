"""Build the flat training table of overtake / meeting decisions from game logs.

Rows (see ``schema.ROW_KEYS``): ``ai_pass`` and ``ai_meet`` (the AI's ``dec`` lines with their outcome),
``hand_pass`` (the customer's own overtakes, features from the paired shadow verdict) and ``hand_skip`` (chances
the AI would have taken and the customer did not). Deterministic: no wall-clock values, stable order.
"""

from __future__ import annotations

import hashlib
import json
from collections import Counter
from math import ceil
from pathlib import Path
from typing import Any

from brain.acceptance.log import _opt_num, stamp
from brain.acceptance.meets import FITS_PAD_S, _fits_times, needless_reason
from brain.acceptance.overtakes import analyse

from . import hand
from .reader import RawLog, RunEvents, read_log
from .schema import BUILDER_VERSION, DV_SUPPORTED, FEATURES, ROW_KEYS

PASS_OUT_KEYS = (("res", "res"), ("t_wait", "t_wait"), ("t_man", "t_man"), ("gap", "gap"), ("onc_t", "onc_t"),
                 ("dmg", "dmg"), ("out_why", "why"))


def _sha(text: str) -> str:
    return hashlib.sha1(text.encode("utf-8")).hexdigest()


def _file_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _row(**kw: Any) -> dict[str, Any]:
    """A row with every key of ``ROW_KEYS`` in fixed order (missing ones None)."""
    return {k: kw.get(k) for k in ROW_KEYS}


def _wx_cols(wx: dict[str, Any] | None) -> dict[str, Any]:
    """The ``wx_*`` columns of a ``wx`` record (all None without one; ``wx_on`` 0 = weather off)."""
    if wx is None:
        return {}
    on = wx.get("on")
    out: dict[str, Any] = {"wx_on": int(on) if isinstance(on, (int, float)) and not isinstance(on, bool) else None}
    for col, key in (("wx_rain", "rain"), ("wx_snow", "snow"), ("wx_tempC", "tempC"), ("wx_code", "code")):
        v = _opt_num(wx.get(key))
        out[col] = wx[key] if v is not None else None
    return out


def _wx_at(wxs: list[dict[str, Any]], ge_t: Any) -> dict[str, Any] | None:
    """The latest ``wx`` record (file order) at or before ``ge_t``; None without a time or an earlier record."""
    t = _opt_num(ge_t)
    if t is None:
        return None
    found = None
    for w in wxs:
        wt = _opt_num(w.get("ge_t"))
        if wt is not None and wt <= t:
            found = w
    return found


def _vector(dec: dict[str, Any], names: list[str], rej: Counter) -> list[Any] | None:
    """The ``x`` dict of a dec line as a list in schema order; None when ``x`` is not a dict."""
    x = dec.get("x")
    if not isinstance(x, dict):
        rej["bad_x"] += 1
        return None
    for extra in sorted(set(x) - set(names)):
        rej[f"extra_feature:{extra}"] += 1
    out: list[Any] = []
    for name in names:
        if name not in x:
            out.append(None)
            continue
        v = _opt_num(x[name])
        if v is None:
            rej["bad_feature"] += 1
        out.append(x[name] if v is not None else None)
    return out


def _meet_outcome(s: dict[str, Any], fits: dict[str, list[float]]) -> dict[str, Any]:
    """Label fields of a ``meet_sample``; ``needless`` as the meetings report decides it."""
    n = {k: _opt_num(s.get(k)) for k in ("v_min", "gap_min", "dmg", "dur", "wait_s")}
    contact = s.get("contact") if isinstance(s.get("contact"), bool) else None
    if isinstance(s.get("contact_dmg"), bool):  # a real contact is the damage rise (as the meetings report)
        contact = s["contact_dmg"]
    holds = s.get("holds") if isinstance(s.get("holds"), bool) else None
    decision = s.get("decision") if isinstance(s.get("decision"), str) else None
    ge_t = _opt_num(s.get("ge_t"))
    fit = False
    if ge_t is not None and s.get("id") is not None:
        lo = ge_t - (n["dur"] or 0.0) - FITS_PAD_S
        fit = any(lo <= t <= ge_t + FITS_PAD_S for t in fits.get(str(s["id"]), []))
    return {"decision": decision, "v_min": n["v_min"], "contact": contact, "gap_min": n["gap_min"],
            "holds": holds, "dmg": n["dmg"], "dur": n["dur"], "wait_s": n["wait_s"],
            "bind": s.get("bind") if isinstance(s.get("bind"), str) else None,
            "needless": needless_reason(decision, n["v_min"], contact, n["gap_min"], holds, fit)}


def ai_rows(log: RawLog, session: str, rej: Counter) -> list[dict[str, Any]]:
    """``ai_pass`` / ``ai_meet`` rows of one log (dec lines in file order)."""
    outs: dict[tuple[Any, Any], dict[str, Any]] = {}
    for o in log.outs:
        key = (o.get("run_id"), o["did"])
        if key in outs:
            rej["dup_outcome"] += 1
        else:
            outs[key] = o
    samples: dict[tuple[Any, Any], dict[str, Any]] = {}
    for s in log.samples:
        key = (s.get("run_id"), s["did"])
        if key in samples:
            rej["dup_outcome"] += 1
        else:
            samples[key] = s
    fits = {rid: _fits_times(RunEvents(recs)) for rid, recs in log.fits.items()}
    rows: list[dict[str, Any]] = []
    seen: set[tuple[Any, Any]] = set()
    refused: set[tuple[Any, Any]] = set()
    for (dec, car), wx in zip(log.decs, log.dec_wx):
        rid, did = dec.get("run_id"), dec["did"]
        key = (rid, did)
        kind, fv, dv = dec.get("kind"), dec.get("fv"), dec.get("dv")
        if isinstance(dv, bool) or dv not in DV_SUPPORTED:
            rej["unknown_dv"] += 1
            refused.add(key)
            continue
        if isinstance(fv, bool) or (kind, fv) not in FEATURES:
            rej["unknown_fv"] += 1
            refused.add(key)
            continue
        x = _vector(dec, FEATURES[(kind, fv)], rej)
        if x is None:
            refused.add(key)
            continue
        base = dict(file=log.name, session=session, run_id=rid, car=car or log.fallback_car, did=did,
                    seq=dec.get("seq"), tgt=dec.get("tgt"), gen=dec.get("gen"), kind=kind, fv=fv, fsrc="dec",
                    act=dec.get("act"), why=dec.get("why"), x=x, **_wx_cols(wx))
        first = key not in seen  # the outcome is counted once per did, however many dec lines it has
        seen.add(key)
        if kind == "pass":
            out = outs.get(key)
            if out is None and first:
                rej["no_outcome"] += 1
            lab = {dst: out.get(src) for dst, src in PASS_OUT_KEYS} if out else {}
            rows.append(_row(source="ai_pass", row_id=_sha(f"{log.name}|{rid}|{did}|{dec.get('seq')}")[:16],
                             **base, **lab))
        else:
            smp = samples.get(key)
            if smp is None and first:
                rej["no_outcome"] += 1
            lab = _meet_outcome(smp, fits.get(rid, {})) if smp else {}
            rows.append(_row(source="ai_meet", row_id=_sha(f"{log.name}|{rid}|{did}|{dec.get('seq')}")[:16],
                             **base, **lab))
    started = {(r["run_id"], r["did"]) for r in rows}
    for (rid, did) in sorted(set(outs) - started - refused, key=str):
        rej["orphan_outcome"] += 1
    for (rid, did) in sorted(set(samples) - started - refused, key=str):
        rej["orphan_outcome"] += 1
    return rows


def hand_rows(path: Path, session: str, car: str | None,
              wxs: list[dict[str, Any]] | None = None) -> list[dict[str, Any]]:
    """``hand_pass`` and ``hand_skip`` rows of one log (the shadow analysis the reports use)."""
    res = analyse(path)
    rows: list[dict[str, Any]] = []
    for source, items, fn in (("hand_pass", res.overtakes, hand.overtake_row),
                              ("hand_skip", res.missed, hand.missed_row)):
        for it in items:
            f = fn(it)
            ge_t = (it.pair if source == "hand_pass" else it.rec).get("ge_t")
            rid = _sha(f"{path.name}|{f['watch']}|{f['tgt']}|{f['t']}")[:16]
            rows.append(_row(source=source, row_id=rid, file=path.name, session=session, car=car, kind="pass",
                             fv=1, fsrc="w_pass", **f, **_wx_cols(_wx_at(wxs or [], ge_t))))
    return rows


def assign_split(rows: list[dict[str, Any]], val_frac: float) -> None:
    """Train/val by group ``session|car`` (a group is never in both)."""
    groups = sorted({f"{r['session']}|{r['car']}" for r in rows}, key=_sha)
    n_val = min(ceil(val_frac * len(groups)), len(groups) - 1) if len(groups) >= 2 and val_frac > 0 else 0
    val = set(groups[:n_val])
    for r in rows:
        r["split"] = "val" if f"{r['session']}|{r['car']}" in val else "train"


def build(files: list[Path], val_frac: float = 0.2) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Rows and manifest of the given log files (in the given order)."""
    rows: list[dict[str, Any]] = []
    rej: Counter = Counter()
    inputs: list[dict[str, Any]] = []
    for path in files:
        log = read_log(path)
        rej.update(log.rejects)
        session = stamp(path.name)
        inputs.append({"file": path.name, "bytes": path.stat().st_size, "sha256": _file_sha256(path),
                       "mod_version": log.mod_version})
        rows += ai_rows(log, session, rej)
        rows += hand_rows(path, session, log.fallback_car, log.wxs)
    assign_split(rows, val_frac)
    return rows, manifest(rows, inputs, rej)


def manifest(rows: list[dict[str, Any]], inputs: list[dict[str, Any]], rej: Counter) -> dict[str, Any]:
    hand_pass = [r for r in rows if r["source"] == "hand_pass"]
    counts = {
        "rows": len(rows),
        "by_source": dict(sorted(Counter(r["source"] for r in rows).items())),
        "by_source_split": dict(sorted(Counter(f"{r['source']}|{r['split']}" for r in rows).items())),
        "by_kind_act": dict(sorted(Counter(f"{r['kind']}|{r['act']}" for r in rows).items())),
        "by_res": dict(sorted(Counter(str(r["res"]) for r in rows if r["source"] == "ai_pass").items())),
        "too_cautious": sum(1 for r in hand_pass if r["too_cautious"]),
        "hand_pass": {"total": len(hand_pass), "clean": sum(1 for r in hand_pass if r["clean"])},
        "needless": dict(sorted(Counter(r["needless"] for r in rows if r["source"] == "ai_meet"
                                        and r["needless"]).items())),
    }
    return {"builder_version": BUILDER_VERSION, "dv_supported": sorted(DV_SUPPORTED),
            "features": {f"{k}:{v}": names for (k, v), names in sorted(FEATURES.items())},
            "inputs": inputs, "counts": counts, "rejects": dict(sorted(rej.items()))}


def write(out: Path, rows: list[dict[str, Any]], man: dict[str, Any]) -> None:
    out.mkdir(parents=True, exist_ok=True)
    with (out / "rows.jsonl").open("w", encoding="utf-8", newline="\n") as fh:
        for r in rows:
            fh.write(json.dumps(r, sort_keys=False, allow_nan=False) + "\n")
    (out / "manifest.json").write_text(json.dumps(man, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def report(man: dict[str, Any]) -> str:
    c = man["counts"]
    lines = [f"rows: {c['rows']}", "sources: " + (", ".join(f"{k} {v}" for k, v in c["by_source"].items()) or "none"),
             "splits: " + (", ".join(f"{k} {v}" for k, v in c["by_source_split"].items()) or "none"),
             "kind|act: " + (", ".join(f"{k} {v}" for k, v in c["by_kind_act"].items()) or "none"),
             "ai pass res: " + (", ".join(f"{k} {v}" for k, v in c["by_res"].items()) or "none"),
             f"hand_pass: {c['hand_pass']['clean']} clean of {c['hand_pass']['total']}; "
             f"too_cautious {c['too_cautious']}",
             "needless meets: " + (", ".join(f"{k} {v}" for k, v in c["needless"].items()) or "none"),
             "rejects: " + (", ".join(f"{k} {v}" for k, v in man["rejects"].items()) or "none")]
    return "\n".join(lines)

