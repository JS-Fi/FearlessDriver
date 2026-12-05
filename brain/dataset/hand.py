"""Hand-driving rows: the customer's own overtakes and skipped chances from the shadow log.

Features come from a ``w_pass`` verdict record (fearless_vwatch ``M.tick``, built at vwatch.lua:286-309 from
the plan keys of ``fearless/watch`` ``W.verdict``) and are mapped onto pass fv1 ONLY where the field has the
same meaning and unit as the AI's ``dec`` feature (vown.lua ``VEH.passDecision``, ~11217-11253). Every
unmapped feature is ``None``.

========  ===============================================  =====================================================
fv1       w_pass field                                     verified
========  ===============================================  =====================================================
v         ``v``                                            own speed, m/s: vwatch.lua:264 ``max(k.u, 0)`` -> :309
vL        ``vL``                                           lead speed, m/s: COPY (vwatch.lua:193) of the plan's
                                                           ``vL`` (pass.lua:776 ``lead.v``), same as vown's
gapL      ``gap`` when it is a number                      body gap to the lead, m (pass.lua:565, no plan): the
                                                           ``f.gap`` vown logs when there is no plan. With a plan
                                                           ``gap`` is a table (gap mode) -> None
ids       ``ids``                                          count of cars passed: watch.lua:425 ``#plan.ids``
gapMode   1 if ``gap`` is a table else 0, only with        vown: ``plan and (plan.gap and 1 or 0)``; plan present
          ``ids`` present                                  = ``ids`` present (watch.lua:425)
dPass     ``dPass``                                        plan field, m (pass.lua:776), same as vown's
tPass     ``tPass``                                        plan / trackInfo field, s (pass.lua:606, 776)
sight     ``sight``                                        m from the rear axle, ``RS.sightStep`` with the same
                                                           args as vown ``VEH.sightScan`` (vown.lua:10446-10453)
need      ``need``; None when the verdict is ``fit``       plan field (pass.lua:777); vown drops it on
                                                           ``why == "fit"`` (vown.lua:11247)
needSpawn ``needSpawn``                                    plan field (pass.lua:777)
div       ``dDiv``                                         distance ahead of the front to the pass line's
                                                           divider crossing (watch.lua:482, same formula as vown
                                                           ``R.div``, vown.lua:11816). The w_pass field named
                                                           ``div`` is NOT this: it is the divider's lateral
                                                           offset from the raw route (watch.lua:198-209)
vt, vlat  ``vt``, ``vlat``                                 ``rej.t`` / ``rej.lat`` of ``PS.validate``
                                                           (watch.lua:499; vown.lua:11852)
hw        ``hw``                                           road half-width at the car (vwatch.lua:286
                                                           ``P.pointAt(path, pw.s).hw``; vown passes ``pw.hw``)
========  ===============================================  =====================================================

Not available in ``w_pass`` (None): ``boldMin`` (w_pass has ``hardMin``, a different quantity), ``marginA``,
``marginB``, ``okB``, ``tm``.
"""

from __future__ import annotations

from typing import Any

from brain.acceptance.overtakes import Missed, Overtake

from .schema import FEATURES


def _num(x: Any) -> float | int | None:
    return x if isinstance(x, (int, float)) and not isinstance(x, bool) else None


def pass_features(rec: dict[str, Any]) -> list[float | int | None]:
    """The pass fv1 vector of a ``w_pass`` record (None where the mapping above has no field)."""
    gap = rec.get("gap")
    ids = _num(rec.get("ids"))
    lead = rec.get("lead") if isinstance(rec.get("lead"), dict) else {}
    vL = _num(rec.get("vL"))
    if vL is None:
        vL = _num(lead.get("v"))  # the lead's speed also rides in the lead block (before the plan exists)
    mapped: dict[str, float | int | None] = {
        "v": _num(rec.get("v")), "vL": vL,
        "gapL": _num(gap), "ids": ids,
        "gapMode": None if ids is None else (1 if isinstance(gap, dict) else 0),
        "dPass": _num(rec.get("dPass")), "tPass": _num(rec.get("tPass")),
        "sight": _num(rec.get("sight")),
        "need": None if rec.get("verdict") == "fit" else _num(rec.get("need")),
        "needSpawn": _num(rec.get("needSpawn")),
        "div": _num(rec.get("dDiv")), "vt": _num(rec.get("vt")), "vlat": _num(rec.get("vlat")),
        "hw": _num(rec.get("hw")),
    }
    return [mapped.get(name) for name in FEATURES[("pass", 1)]]


def _verdict(rec: dict[str, Any]) -> str | None:
    v = rec.get("verdict")
    if not isinstance(v, str):
        return None
    return f"{v}/{rec['sub']}" if isinstance(rec.get("sub"), str) else v


def overtake_row(o: Overtake) -> dict[str, Any]:
    """Label and feature fields of a ``hand_pass`` row (the human started the pass)."""
    verdict = o.pair.get("verdict")
    return {
        "watch": o.watch, "t": o.t_cross, "tgt": o.lead, "act": "start", "why": _verdict(o.pair),
        "x": pass_features(o.pair), "clean": o.clean, "crash": o.crash, "side": o.side, "standing": o.standing,
        "ai_verdict": verdict if isinstance(verdict, str) else None,
        # (an unpaired overtake has no AI verdict to judge: None, not "too cautious")
        "too_cautious": o.clean and verdict != "pass" if isinstance(verdict, str) else None,
    }


def missed_row(m: Missed) -> dict[str, Any]:
    """Fields of a ``hand_skip`` row (the AI said pass for >= 2 s, the human did not)."""
    return {"watch": m.watch, "t": m.t0, "tgt": m.lead, "act": "wait", "why": _verdict(m.rec),
            "x": pass_features(m.rec), "ai_verdict": "pass"}
