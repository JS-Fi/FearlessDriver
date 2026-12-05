"""The Finnish text report of the acceptance checks (one section per test item)."""

from __future__ import annotations

from collections import Counter
from typing import Any

from . import checks as C
from .log import Run, stamp

TARGET_VERSION = "0.4.2"
MAX_LIST = 6  # items per listed line before "…"
MIN_DRIVE_S = 5.0  # a run with less driving is left out (refused or aborted at once)


def num(x: float, d: int = 1) -> str:
    """A number with a Finnish decimal comma."""
    return f"{x:.{d}f}".replace(".", ",")


def mark(ok: bool | None) -> str:
    return {True: "OK  ", False: "HUOM", None: "–   "}[ok]


def count(n: int, one: str, many: str) -> str:
    """``n`` with the Finnish singular or partitive plural."""
    return f"{n} {one if n == 1 else many}"


def clip(items: list[str], n: int = MAX_LIST) -> str:
    if len(items) <= n:
        return ", ".join(items)
    return ", ".join(items[:n]) + f", … (+{len(items) - n})"


def run_line(label: str, run: Run) -> str:
    drv = run.driving
    dur = run.t1 - run.t0
    dist = C.distance(run)
    surfs = Counter(s.plan.get("surf") for s in drv if s.plan.get("surf"))
    total = sum(surfs.values())
    surf = ", ".join(f"{k} {round(100 * v / total)} %" for k, v in surfs.most_common(2)) if total else "alusta ?"
    avg = dist / dur if dur > 0 else 0.0
    return (f" {label}  {run.jbeam or '?'} · {stamp(run.file) or run.file} · {num(run.t0, 0)}–{num(run.t1, 0)} s "
            f"({num(dur, 0)} s) · {num(dist / 1000, 2)} km · ka {num(avg)} m/s · {surf} · loppu: {C.end_reason(run)}")


def section_lines(label: str, r: C.LineResult) -> list[str]:
    hops = [f"{num(t)} s ({num(d)} s, {why})" for t, d, why in r.hops]
    head = f"{count(len(r.hops), 'hyppy', 'hyppyä')} / {count(r.centre_episodes, 'centre-jakso', 'centre-jaksoa')}"
    out = [f" {label}  {mark(r.ok)}  {head}" + (f": {clip(hops)}" if hops else "")]
    steps = clip([f"{num(t)} s {num(d, 2)} m" for t, d in r.dev_steps])
    jumps = "ei lokissa" if r.path_jumps is None else (
        clip([f"{num(t)} s {num(d, 2)} m" for t, d in r.path_jumps]) or "0")
    out.append(f"          plan.dev-askeleet > {num(C.DEV_STEP_M)} m: {len(r.dev_steps)}"
               + (f" ({steps})" if steps else "") + f" · path-hypyt: {jumps}")
    return out


def _wait_inside(run: Run, t0: float, t1: float) -> float:
    total = 0.0
    for wt, ws, *_ in C.meetings(run).waits:
        total += max(0.0, min(t1, wt + ws) - max(t0, wt))
    return total


def section_timer(labelled: list[tuple[str, Run]]) -> tuple[list[str], list[bool | None]]:
    out: list[str] = []
    oks: list[bool | None] = []
    for i, (la, a) in enumerate(labelled):
        for lb, b in labelled[i + 1:]:
            sh = C.shared_stretch(a, b)
            if sh is None:
                continue
            ta, tb = sh.time_a, sh.time_b
            faster = tb < ta
            diff = abs(ta - tb)
            pct = 100 * diff / max(ta, tb) if max(ta, tb) > 0 else 0.0
            waits = (_wait_inside(a, *sh.a), _wait_inside(b, *sh.b))
            note = ""
            if any(w > 0 for w in waits):
                note = f" (odotusta {la} {num(waits[0])} s, {lb} {num(waits[1])} s)"
            oks.append(faster)
            who = f"{lb} nopeampi" if faster else f"{lb} hitaampi"
            out.append(f" {la}→{lb}  {mark(faster)}  yhteinen pätkä {num(sh.length / 1000, 2)} km: "
                       f"{la} {num(ta)} s ({num(sh.a[0])}–{num(sh.a[1])} s), {lb} {num(tb)} s "
                       f"({num(sh.b[0])}–{num(sh.b[1])} s) → {who} {num(diff)} s ({num(pct)} %){note}")
    if not out:
        out.append(f"      –     ei yhteistä tienpätkää (≥ {num(C.SHARED_MIN_M, 0)} m samaan suuntaan) ajojen välillä")
        oks.append(None)
    return out, oks


def section_pedals(label: str, r: C.PedalResult) -> list[str]:
    whole = f"koko ajo: {count(r.drive_switches, 'vaihto', 'vaihtoa')} / {num(r.drive_s, 0)} s"
    if r.windows == 0:
        return [f" {label}  {mark(None)}  ei seurantaa (johtoauto alle {num(C.FOLLOW_MAX_GAP, 0)} m, ≥ {num(C.SWITCH_WINDOW_S, 0)} s) · {whole}"]
    rate = r.follow_switches * C.SWITCH_WINDOW_S / r.follow_s if r.follow_s > 0 else 0.0
    worst = ""
    if r.worst:
        n, t = r.worst
        worst = f", pahin {count(n, 'vaihto', 'vaihtoa')} @ {num(t)}–{num(t + C.SWITCH_WINDOW_S)} s"
    return [f" {label}  {mark(r.ok)}  seuranta {num(r.follow_s, 0)} s: "
            f"{count(r.follow_switches, 'vaihto', 'vaihtoa')} ({num(rate)} / 5 s), "
            f"{r.windows_over}/{r.windows} ikkunaa yli rajan{worst}",
            f"          {whole}"]


def section_grip(label: str, r: C.GripResult) -> list[str]:
    slides = ", ".join(f"{k} {r.slides.get(k, 0)}" for k in ("ok", "cost", "lost"))
    extra = [f"{k} {v}" for k, v in r.slides.items() if k not in ("ok", "cost", "lost")]
    if extra:
        slides += ", " + ", ".join(extra)
    if not r.slides:
        slides = "ei slide-havaintoja"
    lost = f" (lost @ {clip([num(t) + ' s' for t in r.lost_times])})" if r.lost_times else ""
    losses = clip([f"{k} {v}" for k, v in r.losses.most_common()]) or "ei"
    out = [f" {label}  {mark(r.ok)}  slide: {slides}{lost} · laskut syittäin: {losses}"]
    lat = [f"{surf} b{b} {num(a, 3) if a > 0 else 'ei opittu'}→{num(e, 3)} ({n})" for (surf, b), (a, e, n) in sorted(r.lateral.items(),
                                                                                           key=lambda kv: str(kv[0]))]
    out.append(f"          sivupito (learn lat, alku→loppu): {clip(lat) or 'ei muutoksia'}")
    kl = [f"{surf} {num(a, 2)}→{num(e, 2)}" for surf, (a, e) in sorted(r.kl.items())]
    if kl:
        out.append(f"          plan.kl alustoittain: {clip(kl)}")
    return out


def _meet_story(events: list[tuple[float, str, Any]]) -> str:
    groups: list[list[Any]] = []
    for t, phase, reason in sorted(events, key=lambda e: e[0]):
        if groups and groups[-1][1] == phase and groups[-1][3] == reason:
            groups[-1][2] += 1
        else:
            groups.append([t, phase, 1, reason])
    parts = []
    for t, phase, n, reason in groups:
        rs = f" ({reason})" if reason is not None else ""
        parts.append(f"{phase}{rs}{' ×' + str(n) if n > 1 else ''} {num(t)} s")
    if len(parts) > 8:
        parts = parts[:4] + [f"… {len(parts) - 6} vaihetta …"] + parts[-2:]
    return " → ".join(parts)


def section_meet(label: str, r: C.MeetResult) -> list[str]:
    phases = Counter(p for ev in r.meets.values() for _, p, _ in ev)
    meet = ", ".join(f"{k} {v}" for k, v in phases.most_common()) or "ei tapahtumia"
    if r.waits:
        longest = max(r.waits, key=lambda w: w[1])
        wait = (f"{count(len(r.waits), 'jakso', 'jaksoa')}, pisin {num(longest[1])} s @ {num(longest[0])} s (id {longest[2]}"
                + (", kesken ajon lopussa" if longest[4] else "") + ")")
    else:
        wait = "ei"
    head = (f" {label}  {mark(r.ok)}  meet: {meet} · lane_slow {len(r.lane_slow)} · TRAFFIC_WAIT: {wait}"
            f" · veh_guard-jarrutus {len(r.guard)} · vauriot +{num(r.damage)}")
    out = [head]
    for mid, ev in sorted(r.meets.items(), key=lambda kv: min(e[0] for e in kv[1])):
        out.append(f"          meet id {mid}: {_meet_story(ev)}")
    slow = []
    for e in r.lane_slow:
        what = f"skip {e['skip']}" if e.get("skip") else f"{e.get('why')} vcap {num(float(e.get('vcap') or 0))}"
        slow.append(f"{num(e['ge_t'])} s id {e.get('id')} {what} (v {num(float(e.get('v') or 0))})")
    if slow:
        out.append(f"          lane_slow: {clip(slow)}")
    if len(r.waits) > 1:
        out.append("          odotukset: " + clip([f"{num(t)} s {num(s)} s ({reason or id_})"
                                                for t, s, id_, reason, _ in r.waits]))
    if r.guard:
        out.append("          veh_guard: " + clip([
            f"{num(e['ge_t'])} s {e.get('action')} id {e.get('id')} tc {num(float(e.get('tc') or 0), 2)} s "
            f"v {num(float(e.get('v') or 0))}" for e in r.guard]))
    return out


def build(runs: list[Run], files: list[str]) -> str:
    """The whole report for the runs read from ``files``."""
    runs = [r for r in runs if r.t1 - r.t0 >= MIN_DRIVE_S]
    labelled = [(f"#{i + 1}", r) for i, r in enumerate(runs)]
    out = [f"Fearless Driver – hyväksymistesti {TARGET_VERSION}, lokianalyysi", f"Lokit: {', '.join(files)}"]
    versions = sorted({r.mod_version or "?" for r in runs})
    if versions != [TARGET_VERSION]:
        out.append(f"Huom: lokin modiversio {', '.join(versions)} (ei {TARGET_VERSION}); "
                   "0.4.2:n tapahtumat (meet, slide) voivat puuttua.")
    if not runs:
        out.append("Ei ajoja (oma AI ajossa vähintään 5 s).")
        return "\n".join(out)
    marks: list[bool | None] = []

    out += ["", "Ajot"] + [run_line(la, r) for la, r in labelled]
    out += ["", f"Kohta 1 – linjan hypyt (centre ja takaisin alle {num(C.HOP_MAX_S, 0)} s)"]
    for la, r in labelled:
        res = C.line_hops(r)
        marks.append(res.ok)
        out += section_lines(la, res)
    out += ["", "Kohta 1 – aikamittari (sama tienpätkä kahdella ajolla)"]
    lines, oks = section_timer(labelled)
    marks += oks
    out += lines
    out += ["", "Kohta 2 – luisut ja opittu pito (sivupito ei laske, slide lost vain jos auto karkaa)"]
    for la, r in labelled:
        res_g = C.grip(r)
        marks.append(res_g.ok)
        out += section_grip(la, res_g)
    out += ["", f"Kohta 3 – polkimet seurannassa (kaasu↔jarru enintään {C.SWITCH_LIMIT} / "
                f"{num(C.SWITCH_WINDOW_S, 0)} s)"]
    for la, r in labelled:
        res_p = C.pedal_switches(r)
        marks.append(res_p.ok)
        out += section_pedals(la, res_p)
    out += ["", f"Kohdat 4–6 – kohtaaminen, odotus ja vartija (odotus alle {num(C.WAIT_LIMIT_S, 0)} s, "
                f"ei vaurioita > {num(C.DAMAGE_LIMIT, 0)})"]
    for la, r in labelled:
        res_m = C.meetings(r)
        marks.append(res_m.ok)
        out += section_meet(la, res_m)
    out += ["", "Kohta 7 – regressiot: ei automaattista tarkistusta (0.4.1:n kohdat 2–5 lokista erikseen).",
            "", f"Yhteenveto: OK {marks.count(True)}, HUOM {marks.count(False)}, ei dataa {marks.count(None)}"]
    return "\n".join(out)
