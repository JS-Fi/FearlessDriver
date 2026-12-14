"""Build the flat training table of overtake / meeting decisions from game logs.

Rows (see ``schema.ROW_KEYS``): ``ai_pass`` and ``ai_meet`` (the AI's ``dec`` lines with their outcome),
``hand_pass`` (the customer's own overtakes, features from the paired shadow verdict), ``hand_skip`` (chances
the AI would have taken and the customer did not) and ``hand_meet`` (the customer's own meetings with oncoming
cars, from the shadow log's ``w_meet``, features as ``ai_meet``'s where they overlap). Deterministic: no wall-clock values, stable order.
"""

from __future__ import annotations

import hashlib
import json
from bisect import bisect_left
from collections import Counter
from pathlib import Path
from typing import Any

from brain.acceptance.log import _opt_num, stamp
from brain.acceptance.meets import FITS_PAD_S, _fits_times, needless_reason
from brain.acceptance.overtakes import DAMAGE_JUMP, analyse

from . import faults, hand, marks as marks_mod, recover as recover_mod
from .reader import RawLog, RunEvents, read_log
from .schema import BUILDER_VERSION, DV_SUPPORTED, ENC_KEYS, FEATURES, ROW_KEYS
from .turner import is_turner

HIT_PAD_S = 2.0  # s after a pass's end in which a hit is still the pass's
PASS_OUT_KEYS = (("res", "res"), ("t_wait", "t_wait"), ("t_man", "t_man"), ("gap", "gap"), ("onc_t", "onc_t"),
                 ("dmg", "dmg"), ("out_why", "why"), ("t_out", "ge_t"), ("side", "side"),
                 ("gapS_min", "gapS_min"), ("tail_pred", "tail_pred"), ("dv0", "dv0"))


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


def _rise(tele: list[tuple[float, float]], t0: Any, t1: Any) -> tuple[float, float] | None:
    """The largest telemetry damage rise between two samples from ``t0`` to HIT_PAD_S after ``t1`` (GE time) and
    the time of the later sample; None without samples there. A repair (the damage falling) is no hit."""
    a, b = _opt_num(t0), _opt_num(t1)
    if a is None or b is None:
        return None
    lo = max(0, bisect_left(tele, (a,)) - 1)  # from the last sample before the start
    win = tele[lo:bisect_left(tele, (b + HIT_PAD_S,))]
    return max(((max(0.0, y[1] - x[1]), y[0]) for x, y in zip(win, win[1:])), key=lambda r: r[0], default=None)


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
    acts = ("go", "slow", "stop")
    return {"decision": decision, "v_min": n["v_min"], "contact": contact, "gap_min": n["gap_min"],
            "holds": holds, "dmg": n["dmg"], "dur": n["dur"], "wait_s": n["wait_s"],
            "act1": s.get("act1") if s.get("act1") in acts else None, "lost": _opt_num(s.get("lost")),
            "hit": s.get("hit") if isinstance(s.get("hit"), bool) else None,
            "rule": s.get("rule") if s.get("rule") in acts else None,
            "bind": s.get("bind") if isinstance(s.get("bind"), str) else None,
            "needless": needless_reason(decision, n["v_min"], contact, n["gap_min"], holds, fit)}


def ai_rows(log: RawLog, session: str, rej: Counter, marks: list[dict[str, Any]] | None = None,
            skip: list[tuple[float, float]] | None = None, *, keep_faults: bool = False) -> list[dict[str, Any]]:
    """``ai_pass`` / ``ai_meet`` rows of one log (dec lines in file order); ``marks`` label the ones they cover,
    ``skip`` (recover.recover_windows) drops rows whose decision-to-outcome span overlaps a recovery window."""
    outs: dict[tuple[Any, Any], dict[str, Any]] = {}
    for o in log.outs:
        key = (o.get("run_id"), o["did"])
        if key in outs:
            rej["dup_outcome"] += 1
        else:
            outs[key] = o
    pass_faults = faults.pass_faults(log, outs)
    samples: dict[tuple[Any, Any], dict[str, Any]] = {}
    for s in log.samples:
        key = (s.get("run_id"), s["did"])
        if key in samples:
            rej["dup_outcome"] += 1
        else:
            samples[key] = s
    fits = {rid: _fits_times(RunEvents(recs)) for rid, recs in log.fits.items()}
    rows: list[dict[str, Any]] = []
    tele = sorted(log.tele)
    tr, speeds = sorted(log.tr, key=lambda r: r[0]), sorted(log.speeds)
    seen: set[tuple[Any, Any]] = set()
    refused: set[tuple[Any, Any]] = set()
    for (dec, car), wx in zip(log.decs, log.dec_wx):
        rid, did = dec.get("run_id"), dec["did"]
        key = (rid, did)
        kind, fv, dv = dec.get("kind"), dec.get("fv"), dec.get("dv")
        out = (outs if kind == "pass" else samples).get(key)
        span = (dec.get("ge_t"), out.get("ge_t") if out else None)
        fault = pass_faults.get(key) if kind == "pass" else faults.window_fault(log.name, *span)
        if fault is not None and not keep_faults:
            rej[f"left_out:{fault}"] += 1
            refused.add(key)
            continue
        drop = recover_mod.excluded(skip, *span)
        if drop and kind == "pass" and dec.get("act") == "start":  # (its own crash does not exclude a pass)
            drop = recover_mod.excluded(recover_mod.recover_windows(
                recover_mod.crash_recoveries(log.recovers, span[0])), *span)
        if drop:
            rej["data_recover_window"] += 1
            refused.add(key)
            continue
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
        base = dict(file=log.name, session=session, mod=log.mod_version, run_id=rid, car=car or log.fallback_car, did=did,
                    seq=dec.get("seq"), t=dec.get("ge_t"), tgt=dec.get("tgt"), gen=dec.get("gen"), kind=kind, fv=fv, fsrc="dec",
                    act=dec.get("act"), why=dec.get("why"), x=x, explore=dec.get("explore"), pm=dec.get("pm"),
                    flex=dec.get("flex"), opt=dec.get("opt"), arm=dec.get("arm"), cand=dec.get("cand"),
                    dvDec=dec.get("dvDec"), level=dec.get("level"), fault=fault,
                    mark=marks_mod.mark_at(marks, dec.get("ge_t")),
                    **_wx_cols(wx))
        first = key not in seen  # the outcome is counted once per did, however many dec lines it has
        seen.add(key)
        if kind == "pass":
            if out is None and first:
                rej["no_outcome"] += 1
            lab = {dst: out.get(src) for dst, src in PASS_OUT_KEYS} if out else {}
            if out and dec.get("act") == "start":
                rise = _rise(tele, dec.get("ge_t"), out.get("ge_t"))
                lab["hit"] = None if rise is None else rise[0]
                if rise is not None and rise[0] > DAMAGE_JUMP:  # (as brain.learn judges a crash)
                    lab["turner"] = is_turner(tr, log.crosses, speeds, rise[1])
            rows.append(_row(source="ai_pass", row_id=_sha(f"{log.name}|{rid}|{did}|{dec.get('seq')}")[:16],
                             **base, **lab))
        else:
            if out is None and first:
                rej["no_outcome"] += 1
            lab = _meet_outcome(out, fits.get(rid, {})) if out else {}
            if lab.get("hit") is True:
                rise = _rise(tele, dec.get("ge_t"), out.get("ge_t"))
                lab["turner"] = is_turner(tr, log.crosses, speeds, rise[1] if rise and rise[0] > 0 else out.get("ge_t"),
                                          out.get("id", dec.get("tgt")))
            rows.append(_row(source="ai_meet", row_id=_sha(f"{log.name}|{rid}|{did}|{dec.get('seq')}")[:16],
                             **base, **lab))
    started = {(r["run_id"], r["did"]) for r in rows}
    for (rid, did) in sorted(set(outs) - started - refused, key=str):
        rej["orphan_outcome"] += 1
    for (rid, did) in sorted(set(samples) - started - refused, key=str):
        rej["orphan_outcome"] += 1
    return rows


def hand_meet_rows(path: Path, session: str, car: str | None, meets: list[dict[str, Any]],
                   wxs: list[dict[str, Any]], rej: Counter,
                   marks: list[dict[str, Any]] | None = None,
                   skip: list[tuple[float, float]] | None = None, mod: str | None = None, *,
                   keep_faults: bool = False) -> list[dict[str, Any]]:
    """``hand_meet`` rows: the finished (``passed``) ``w_meet`` records; the labels as a ``meet_sample``'s."""
    rows: list[dict[str, Any]] = []
    seen: set[tuple[Any, Any]] = set()
    for m in meets:
        if m.get("outcome") != "passed":
            rej["w_meet_unfinished"] += 1
            continue
        key = (m.get("watch"), m.get("did"))
        if m.get("did") is None or key in seen:
            rej["w_meet_no_did" if m.get("did") is None else "dup_outcome"] += 1
            continue
        seen.add(key)
        fault = faults.window_fault(path.name, m.get("ge_t"))
        if fault is not None and not keep_faults:
            rej[f"left_out:{fault}"] += 1
            continue
        if recover_mod.excluded(skip, m.get("ge_t")):
            rej["data_recover_window"] += 1
            continue
        f = hand.meet_row(m)
        rid = _sha(f"{path.name}|{f['watch']}|{f['did']}|{f['t']}")[:16]
        rows.append(_row(source="hand_meet", row_id=rid, file=path.name, session=session, mod=mod, car=car, kind="meet",
                         fv=1, fsrc="w_meet", fault=fault, mark=marks_mod.mark_at(marks, m.get("ge_t")),
                         **f, **_meet_outcome(m, {}), **_wx_cols(_wx_at(wxs, m.get("ge_t")))))
    return rows


def hand_rows(path: Path, session: str, car: str | None, wxs: list[dict[str, Any]] | None = None,
              marks: list[dict[str, Any]] | None = None,
              skip: list[tuple[float, float]] | None = None, mod: str | None = None,
              rej: Counter | None = None, powers: list[Any] | None = None, *,
              keep_faults: bool = False) -> list[dict[str, Any]]:
    """``hand_pass`` and ``hand_skip`` rows of one log (the shadow analysis the reports use)."""
    res = analyse(path)
    env = hand.envelopes(powers or [])
    rows: list[dict[str, Any]] = []
    for source, items, fn in (("hand_pass", res.overtakes, hand.overtake_row),
                              ("hand_skip", res.missed, hand.missed_row)):
        for it in items:
            f = fn(it, env)
            ge_t = (it.pair if source == "hand_pass" else it.rec).get("ge_t")
            fault = faults.window_fault(path.name, ge_t)
            if fault is not None and not keep_faults:
                if rej is not None:
                    rej[f"left_out:{fault}"] += 1
                continue
            if recover_mod.excluded(skip, ge_t):
                continue
            rid = _sha(f"{path.name}|{f['watch']}|{f['tgt']}|{f['t']}")[:16]
            rows.append(_row(source=source, row_id=rid, file=path.name, session=session, mod=mod, car=car, kind="pass",
                             fv=2 if len(f["x"]) == len(FEATURES[("pass", 2)]) else 1, fsrc="w_pass", mark=marks_mod.mark_at(marks, ge_t), **f,
                             fault=fault, **_wx_cols(_wx_at(wxs or [], ge_t))))
    return rows


def encounter_rows(log: RawLog, session: str) -> list[dict[str, Any]]:
    """Valid encounter summaries outside the confirmed fault windows."""
    rows = []
    for i, (rec, car) in enumerate(log.encs):
        rid, mid, opt = rec.get("run_id"), rec.get("mid"), rec.get("opt")
        t0, t1, behind = (_opt_num(rec.get(k)) for k in ("t0", "t1", "behind"))
        # t0 / t1 are the vehicle clock; the fault windows are GE time. The record's ``ge_t`` (the GE stamp of its
        # arrival) less its ``ts`` (the vehicle clock it was sent at, default t1) places them on the GE clock.
        w0, w1, ge_t = t0, t1, _opt_num(rec.get("ge_t"))
        if ge_t is not None and t0 is not None and t1 is not None:
            ts = _opt_num(rec.get("ts"))
            ts = t1 if ts is None else ts
            w0, w1 = ge_t - (ts - t0), ge_t - (ts - t1)
        if (not isinstance(rid, str) or not rid
                or t0 is None or t1 is None or not 0 <= t0 <= t1 or behind is None or behind < 0
                or rec.get("arm") not in ("champ", "chall", "rule", "draw")
                or rec.get("end") not in ("passed", "dropped", "gone", "run_end", "level")
                or (mid is not None and not isinstance(mid, str))
                or (opt is not None and not isinstance(opt, dict))
                or any(type(rec.get(k)) is not int or rec[k] < 0 for k in ("starts", "aborts"))
                or any(not isinstance(rec.get(k), bool) for k in ("crash", "near"))
                or faults.window_fault(log.name, w0, w1) is not None):
            continue
        try:
            json.dumps(opt, allow_nan=False)
        except (ValueError, RecursionError):
            continue
        row = dict(rec, enc_id=_sha(f"{log.name}|enc|{i}")[:16], session=session, file=log.name,
                   mod=log.mod_version, car=car or log.fallback_car,
                   **{k: _opt_num(rec.get(k)) for k in ("gap_min", "ttc_min", "a_min", "onc_min")})
        rows.append({k: row.get(k) for k in ENC_KEYS})
    return rows


def assign_split(rows: list[dict[str, Any]], val_frac: float) -> None:
    """Train/val per source, by group ``session|car`` (a group is never in both within a source).

    Each source gets about ``val_frac`` of its own rows in val: its groups, in a fixed hash order, go to val while
    that brings the val rows closer to the target (a group far larger than the target stays in train, so one huge
    session cannot become the whole val set). A source with one group is all train; one whose target no group
    fits puts its smallest group in val. Deterministic (no randomness, the hash of the group name orders them).
    """
    sizes: dict[Any, Counter] = {}
    for r in rows:
        sizes.setdefault(r.get("source"), Counter())[f"{r['session']}|{r['car']}"] += 1
    val: set[tuple[Any, str]] = set()
    for source, groups in sizes.items():
        if len(groups) < 2 or val_frac <= 0:
            continue
        target = val_frac * sum(groups.values())
        chosen: list[str] = []
        got = 0
        for g in sorted(groups, key=_sha):
            if got >= target:
                break
            if abs(got + groups[g] - target) < abs(got - target):
                chosen.append(g)
                got += groups[g]
        if not chosen:
            chosen = [min(groups, key=lambda g: (groups[g], _sha(g)))]
        if len(chosen) == len(groups):  # never a source without train rows
            chosen.pop()
        val.update((source, g) for g in chosen)
    for r in rows:
        r["split"] = "val" if (r.get("source"), f"{r['session']}|{r['car']}") in val else "train"


def build(files: list[Path], val_frac: float = 0.2, *, keep_faults: bool = False,
          encounters: list[dict[str, Any]] | None = None) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Rows and manifest of the given files. Collect encounter rows in ``encounters`` when supplied."""
    rows: list[dict[str, Any]] = []
    rej: Counter = Counter()
    inputs: list[dict[str, Any]] = []
    all_marks: list[dict[str, Any]] = []
    enc_count = enc_rejected = 0
    for path in files:
        log = read_log(path)
        rej.update(log.rejects)
        session = stamp(path.name)
        inputs.append({"file": path.name, "bytes": path.stat().st_size, "sha256": _file_sha256(path),
                       "mod_version": log.mod_version})
        marks = marks_mod.mark_records(log.marks, session, rej)
        all_marks += marks
        skip = recover_mod.recover_windows(log.recovers, rej)
        rows += ai_rows(log, session, rej, marks, skip, keep_faults=keep_faults)
        rows += hand_rows(path, session, log.fallback_car, log.wxs, marks, skip, mod=log.mod_version, rej=rej,
                          powers=log.powers, keep_faults=keep_faults)
        rows += hand_meet_rows(path, session, log.fallback_car, log.wmeets, log.wxs, rej, marks, skip,
                               mod=log.mod_version, keep_faults=keep_faults)
        enc = encounter_rows(log, session)
        enc_count += len(enc)
        enc_rejected += len(log.encs) - len(enc)
        if encounters is not None:
            encounters.extend(enc)
    assign_split(rows, val_frac)
    man = manifest(rows, inputs, rej, all_marks)
    man.update(enc_rows=enc_count, enc_rejected=enc_rejected)
    return rows, man


def manifest(rows: list[dict[str, Any]], inputs: list[dict[str, Any]], rej: Counter,
             marks: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    hand_pass = [r for r in rows if r["source"] == "hand_pass"]
    flex_outcomes: Counter[str] = Counter()
    for r in rows:
        flex = r["flex"]
        if r["source"] == "ai_pass" and r["act"] == "start" and r["res"] and isinstance(flex, dict):
            length = flex.get("got")
            if length in (10, 35, 60):
                flex_outcomes[f"{int(length)}|{r['res']}"] += 1
    counts = {
        "rows": len(rows),
        "by_source": dict(sorted(Counter(r["source"] for r in rows).items())),
        "by_source_split": dict(sorted(Counter(f"{r['source']}|{r['split']}" for r in rows).items())),
        "by_kind_act": dict(sorted(Counter(f"{r['kind']}|{r['act']}" for r in rows).items())),
        "by_res": dict(sorted(Counter(str(r["res"]) for r in rows if r["source"] == "ai_pass").items())),
        "by_flex_res": dict(sorted(flex_outcomes.items())),
        "too_cautious": sum(1 for r in hand_pass if r["too_cautious"]),
        "hand_pass": {"total": len(hand_pass), "clean": sum(1 for r in hand_pass if r["clean"])},
        "turner": dict(sorted(Counter(r["source"] for r in rows if r["turner"]).items())),
        "needless": dict(sorted(Counter(r["needless"] for r in rows if r["source"] == "ai_meet"
                                        and r["needless"]).items())),
        "marks": marks_mod.mark_counts(marks or []),
        "rows_marked": dict(sorted(Counter(r["mark"] for r in rows if r["mark"]).items())),
    }
    return {"builder_version": BUILDER_VERSION, "dv_supported": sorted(DV_SUPPORTED),
            "features": {f"{k}:{v}": names for (k, v), names in sorted(FEATURES.items())},
            "inputs": inputs, "counts": counts, "marks": marks or [],
            "faults": {k.removeprefix("left_out:"): v for k, v in sorted(rej.items()) if k.startswith("left_out:")},
            "rejects": dict(sorted(rej.items()))}


def write(out: Path, rows: list[dict[str, Any]], man: dict[str, Any],
          encounters: list[dict[str, Any]] | None = None) -> None:
    out.mkdir(parents=True, exist_ok=True)
    with (out / "rows.jsonl").open("w", encoding="utf-8", newline="\n") as fh:
        for r in rows:
            fh.write(json.dumps(r, sort_keys=False, allow_nan=False) + "\n")
    with (out / "enc.jsonl").open("w", encoding="utf-8", newline="\n") as fh:
        for r in sorted(encounters or (), key=lambda row: (row["session"], row["run_id"], row["t0"])):
            fh.write(json.dumps(r, sort_keys=False, allow_nan=False) + "\n")
    (out / "manifest.json").write_text(json.dumps(man, indent=2, sort_keys=True) + "\n", encoding="utf-8")


def report(man: dict[str, Any]) -> str:
    c = man["counts"]
    lines = [f"rows: {c['rows']}", "sources: " + (", ".join(f"{k} {v}" for k, v in c["by_source"].items()) or "none"),
             "splits: " + (", ".join(f"{k} {v}" for k, v in c["by_source_split"].items()) or "none"),
             "kind|act: " + (", ".join(f"{k} {v}" for k, v in c["by_kind_act"].items()) or "none"),
             "ai pass res: " + (", ".join(f"{k} {v}" for k, v in c["by_res"].items()) or "none"),
             "ai pass flex m|res: " + (", ".join(f"{k} {v}" for k, v in c["by_flex_res"].items()) or "none"),
             f"hand_pass: {c['hand_pass']['clean']} clean of {c['hand_pass']['total']}; "
             f"too_cautious {c['too_cautious']}",
             "turner hits (not punished): " + (", ".join(f"{k} {v}" for k, v in c["turner"].items()) or "none"),
             "needless meets: " + (", ".join(f"{k} {v}" for k, v in c["needless"].items()) or "none"),
             "marks: " + (", ".join(f"{k} {v}" for k, v in c.get("marks", {}).items()) or "none")
             + "; rows marked: " + (", ".join(f"{k} {v}" for k, v in c.get("rows_marked", {}).items()) or "none"),
             "faults: " + (", ".join(f"{k} {v}" for k, v in man["faults"].items()) or "none"),
             f"enc rows: {man['enc_rows']}; rejected: {man['enc_rejected']}",
             "rejects: " + (", ".join(f"{k} {v}" for k, v in man["rejects"].items()) or "none")]
    return "\n".join(lines)

