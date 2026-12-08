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

``w_meet`` (the owner's own meetings with oncoming cars, ``fearless_vwatch`` ``meetStep``) maps onto meet fv1 the
same way, only where the field is the ``dec`` feature of the own AI's meeting (vown ``VEH.meetDecision``) at the
meeting's start: ``v`` <- ``v0``, ``onc_v`` <- ``onc_v0``, ``d`` <- ``d0``, ``hw``, ``own_w``, ``onc_w``. The
AI's knobs, caps and stop room/need, ``strip``, ``standing`` and ``oncStill`` have no hand counterpart (None);
``holds`` is a closest-approach outcome here (a label column, as in ``meet_sample``), not a feature.

Abilities (q123, builder 14): a hand row whose log lets all three be rebuilt is fv 2 (``FEATURES[("pass", 2)]``),
else fv 1 exactly as before (``abilities``). The AI's are ``VEH.passAbilities`` (vown.lua): the acceleration,
braking and lateral limits at the speed, m/s^2, on the surface under the wheels.

* ``aLat`` = ``grip`` * ``W.LIMIT_K`` (watch.lua): ``grip`` is the same ``GRIP.minLimit(.., "lat", v, race)`` term
  of the AI's ``dirLimit`` without the 0.6 * 0.95 * g factor and with the same ``mu`` (vwatch.lua gripNow). The AI's
  shoulder cap (``g.shoulder``) is not logged and is left out.
* ``aAcc`` = the car's measured envelope at ``v`` (``fearless/power`` ``M.at``: bin centre values, linear to the
  adjacent bin, constant power above the highest bin) from the newest ``power`` / ``w_power`` record of the same
  ``veh_id`` at or before the verdict, capped by the traction the AI caps with (``aGrip / EST_SHARE`` = ``aLat`` / 0.6
  here, the lateral limit standing in for the accel one). None where the envelope has no bin there. The AI's
  unmeasured-speed floors and the ``min(.., aToday)`` of an unmeasured bin are not rebuilt (no grip accel logged).
* ``aBrk`` = ``min(stopA, aLat)``. The AI's is ``min(brake grip limit, stopCap)``: the watch logs only ``stopA``
  (``own.stopCap`` with no run: the car's full braking, never the no-ABS learned share) and not the brake grip limit.
  The lateral limit stands in for it (the AI's ``aBrk`` / ``aLat`` is ~0.75-0.95 in the logs, so this is an upper
  bound); ``stopA`` caps it as the AI's stop does. The log has no ABS flag, so a no-ABS car's ``aBrk`` is too high.

Not available in ``w_pass`` (None): ``boldMin`` (w_pass has ``hardMin``, a different quantity), ``marginA``,
``marginB``, ``okB``, ``tm``.
"""

from __future__ import annotations

from bisect import bisect_right
from typing import Any

from brain.acceptance.overtakes import Missed, Overtake

from .schema import FEATURES, PASS_ABILITIES

LIMIT_K = 0.6 * 0.95 * 9.81  # fearless/watch W.LIMIT_K: EST_SHARE * MU_GAME * GRAVITY
EST_SHARE = 0.6
BIN = 5.0  # fearless/power M.BIN, m/s
POWER_V, POWER_TRACTION_A = 10.0, 2.5  # fearless/power: a launch's traction below POWER_V is flat within its bin


def _num(x: Any) -> float | int | None:
    return x if isinstance(x, (int, float)) and not isinstance(x, bool) else None


Envelopes = dict[Any, list[tuple[float, list[float], list[float]]]]  # veh_id -> [(ge_t, speeds, accelerations)]


def envelopes(powers: list[tuple[float, Any, list[float], list[float]]]) -> Envelopes:
    """The log's ``power`` / ``w_power`` records per car, in time order (``RawLog.powers``)."""
    out: Envelopes = {}
    for t, veh, vs, acc in sorted(powers, key=lambda p: p[0]):
        out.setdefault(veh, []).append((t, vs, acc))
    return out


def envelope_accel(vs: list[float], acc: list[float], v: float) -> float | None:
    """``fearless/power`` ``M.at``: the measured acceleration at ``v`` (None: no bin there)."""
    bins = sorted(zip(vs, acc))
    if not bins:
        return None
    top_v, top_a = bins[-1]
    if v >= top_v:
        if top_v < POWER_V and top_a >= POWER_TRACTION_A:
            return top_a if v < (top_v // BIN + 1) * BIN else None
        return top_a * top_v / max(v, 1e-6)
    b = v // BIN
    for i, (bv, ba) in enumerate(bins):
        if bv // BIN == b:
            j = i + 1 if v > bv else i - 1
            if 0 <= j < len(bins) and abs(bins[j][0] // BIN - b) == 1:
                return ba + (bins[j][1] - ba) * (v - bv) / (bins[j][0] - bv)
            return ba
    return None


def abilities(rec: dict[str, Any], env: Envelopes | None) -> dict[str, float] | None:
    """The AI's ``aAcc`` / ``aBrk`` / ``aLat`` for a ``w_pass`` record (module docstring); None unless all three."""
    v, grip, stop = _num(rec.get("v")), _num(rec.get("grip")), _num(rec.get("stopA"))
    t = _num(rec.get("ge_t"))
    if v is None or grip is None or stop is None or t is None or not env:
        return None
    series = env.get(rec.get("veh_id")) or []
    i = bisect_right([e[0] for e in series], t)
    if i == 0:
        return None
    a = envelope_accel(series[i - 1][1], series[i - 1][2], v)
    if a is None:
        return None
    lat = grip * LIMIT_K
    return {"aAcc": round(max(min(a, lat / EST_SHARE), 0.0), 2), "aBrk": round(min(stop, lat), 2),
            "aLat": round(lat, 2)}


def pass_features(rec: dict[str, Any], env: Envelopes | None = None) -> list[float | int | None]:
    """The pass vector of a ``w_pass`` record: fv1, or fv2 (the abilities appended) when ``abilities`` has them."""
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
    out = [mapped.get(name) for name in FEATURES[("pass", 1)]]
    ab = abilities(rec, env)
    return out + [ab[name] for name in PASS_ABILITIES] if ab else out


MEET_ACT = {"drive": "go", "slow": "slow", "stop": "stop"}  # the AI's dec acts (go / slow / stop)


def meet_features(rec: dict[str, Any]) -> list[float | int | None]:
    """The meet fv1 vector of a ``w_meet`` record (None where the mapping above has no field)."""
    mapped = {"v": _num(rec.get("v0")), "onc_v": _num(rec.get("onc_v0")), "d": _num(rec.get("d0")),
              "hw": _num(rec.get("hw")), "own_w": _num(rec.get("own_w")), "onc_w": _num(rec.get("onc_w"))}
    return [mapped.get(name) for name in FEATURES[("meet", 1)]]


def meet_row(rec: dict[str, Any]) -> dict[str, Any]:
    """Label-free fields of a ``hand_meet`` row (outcome columns are added as for ``meet_sample``)."""
    dec = rec.get("decision")
    return {"watch": rec.get("watch"), "t": rec.get("t"), "did": rec.get("did"), "tgt": rec.get("id"),
            "act": MEET_ACT.get(dec) if isinstance(dec, str) else None, "why": "hand", "x": meet_features(rec)}


def _verdict(rec: dict[str, Any]) -> str | None:
    v = rec.get("verdict")
    if not isinstance(v, str):
        return None
    return f"{v}/{rec['sub']}" if isinstance(rec.get("sub"), str) else v


def overtake_row(o: Overtake, env: Envelopes | None = None) -> dict[str, Any]:
    """Label and feature fields of a ``hand_pass`` row (the human started the pass)."""
    verdict = o.pair.get("verdict")
    return {
        "watch": o.watch, "t": o.t_cross, "tgt": o.lead, "act": "start", "why": _verdict(o.pair),
        "x": pass_features(o.pair, env), "clean": o.clean, "crash": o.crash, "side": o.side, "standing": o.standing,
        "ai_verdict": verdict if isinstance(verdict, str) else None,
        # (an unpaired overtake has no AI verdict to judge: None, not "too cautious")
        "too_cautious": o.clean and verdict != "pass" if isinstance(verdict, str) else None,
    }


def missed_row(m: Missed, env: Envelopes | None = None) -> dict[str, Any]:
    """Fields of a ``hand_skip`` row (the AI said pass for >= 2 s, the human did not)."""
    return {"watch": m.watch, "t": m.t0, "tgt": m.lead, "act": "wait", "why": _verdict(m.rec),
            "x": pass_features(m.rec, env), "ai_verdict": "pass"}
