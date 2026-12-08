"""The meeting dataset check: counts, labels, and held-out comparison against baselines."""

from __future__ import annotations

from collections import Counter

from brain.learn.train import version

from .meetings import ACTS, HIT_DAMAGE, LOST_CAP_S, Meeting
from .model import (PREDICTORS, act_accuracy, auc, auc_se, brier, cross_validate, mae, rmse)

OLD_MAX, NEW_MIN = (0, 4, 14), (0, 4, 19)
MIN_POSITIVES = 50     # contact meetings (and per act) a held-out AUC needs before it says anything
MIN_DRAWS_PER_ACT = 30  # data-mode draws needed per act before an act effect can be separated from the rules
DRAWN = ("rule", "slow", "go")  # q109's meeting draw (VEH.exploreDraw): the rule's own act is the third of them


def group(m: Meeting) -> str:
    v = version(m.mod)
    if v is None:
        return "unknown"
    return "old (<=0.4.14)" if v <= OLD_MAX else "new (>=0.4.19)" if v >= NEW_MIN else "mid (0.4.15-0.4.18)"


def _rate(values: list[bool]) -> str:
    return f"{sum(values)}/{len(values)}" if values else "-"


def counts(ms: list[Meeting]) -> list[str]:
    lines = ["Meetings per mod version and first act (rows per meeting vary: the first decision row is used)"]
    versions = sorted({m.mod or "?" for m in ms}, key=lambda s: version(s) or ())
    lines.append(f"  {'mod':8}" + "".join(f"{a:>7}" for a in ACTS) + f"{'all':>7}{'draws':>7}")
    for mod in versions:
        sub = [m for m in ms if (m.mod or "?") == mod]
        lines.append(f"  {mod:8}" + "".join(f"{sum(m.act == a for m in sub):>7}" for a in ACTS)
                     + f"{len(sub):>7}{sum(m.explore for m in sub):>7}")
    lines.append(f"  {'total':8}" + "".join(f"{sum(m.act == a for m in ms):>7}" for a in ACTS)
                 + f"{len(ms):>7}{sum(m.explore for m in ms):>7}   ({len({m.session for m in ms})} sessions, "
                 f"{len({m.car for m in ms})} cars)")
    return lines


def per_act(ms: list[Meeting], title: str) -> list[str]:
    lines = [title, f"  {'act':6}{'n':>5}{'contact':>9}{'hard':>7}{'lost s':>8}{'v_min/v':>9}{'draws':>7}   what the car did"]
    for act in (*ACTS, None):
        sub = [m for m in ms if m.act == act]
        if not sub:
            continue
        lost = [m.lost for m in sub if m.lost is not None]
        ratio = [m.v_min / m.x["v"] for m in sub if m.v_min is not None and (m.x.get("v") or 0) > 1]
        did = Counter(m.decision for m in sub)
        lines.append(f"  {act or '?':6}{len(sub):>5}{_rate([bool(m.contact) for m in sub]):>9}"
                     f"{_rate([bool(m.hard) for m in sub]):>7}{sum(lost) / len(lost) if lost else 0:>8.2f}"
                     f"{sum(ratio) / len(ratio) if ratio else 0:>9.2f}{sum(m.explore for m in sub):>7}   "
                     + ", ".join(f"{k} {v}" for k, v in did.most_common()))
    return lines


def label_check(ms: list[Meeting], hand: list[Meeting]) -> list[str]:
    contacts = [m for m in ms if m.contact]
    hard = [m for m in contacts if m.hard]
    still = [m for m in contacts if not m.hard and (m.v_min or 0) < 0.5]
    lines = ["Is `contact` trustworthy?",
             f"  AI contact flag {len(contacts)}: with damage >= {HIT_DAMAGE:g} {len(hard)}, quad overlap only "
             f"{len(contacts) - len(hard)} (of those {len(still)} with the own car standing, v_min < 0.5 m/s)",
             f"  gap_min == 0 for {sum(m.gap_min == 0 for m in contacts)}/{len(contacts)} contacts; damage with no "
             f"contact flag: {sum(bool(m.hard) and not m.contact for m in ms)}"]
    if hand:
        hc = [m for m in hand if m.contact]
        far = [m for m in hc if (m.gap_min or 0) > 1.0]
        lines.append(f"  hand {len(hand)} meetings, contact {len(hc)}; {len(far)} of them with a centre gap > 1 m "
                     "(a damage jump on something else: kerb, wall, other car)")
    return lines


def _score(ms: list[Meeting], preds: dict[str, list[float]], y: list[float], logistic: bool) -> list[str]:
    lines = []
    for name in PREDICTORS:
        p = preds[name]
        if logistic:
            a = 0.5 if name == "const" else auc(p, y)  # (a constant has no ranking; per-fold priors would fake one)
            pos = int(sum(y))
            se = auc_se(a, pos, len(y) - pos) if a is not None else None
            lines.append(f"    {name:6} AUC {'-' if a is None else f'{a:.3f}'}"
                         f"{'' if se is None else f' +-{se:.3f}'}  Brier {brier(p, y):.4f}")
        else:
            lines.append(f"    {name:6} RMSE {rmse(p, y):.2f}  MAE {mae(p, y):.2f}")
    return lines


def model_section(ms: list[Meeting], title: str) -> list[str]:
    lines = [title]
    for name, label, logistic in (("contact (logged flag)", lambda m: float(m.contact), True),
                                  (f"hard contact (damage >= {HIT_DAMAGE:g})", lambda m: float(m.hard), True),
                                  (f"time lost, s (cap {LOST_CAP_S:g})", lambda m: m.lost, False)):
        usable = [m for m in ms if (m.contact if "flag" in name else m.hard if "hard" in name else m.lost) is not None]
        y = [label(m) for m in usable]
        if len(usable) < 20 or (logistic and (sum(y) < 2 or sum(y) > len(y) - 2)):
            lines.append(f"  {name}: {len(usable)} meetings, {int(sum(y))} positive: too few to fit")
            continue
        preds = cross_validate(usable, label, logistic)
        lines.append(f"  {name}: {len(usable)} meetings" + (f", {int(sum(y))} positive" if logistic else ""))
        lines += _score(usable, preds, y, logistic)
        # the same held-out predictions split by mod version group (x_act and the baselines)
        for g in sorted({group(m) for m in usable}):
            idx = [i for i, m in enumerate(usable) if group(m) == g]
            sy = [y[i] for i in idx]
            if len(idx) < 20 or (logistic and sum(sy) < 2):
                lines.append(f"    [{g}] {len(idx)} meetings: too few")
                continue
            cells = []
            for p in ("const", "act", "x_act"):
                sp = [preds[p][i] for i in idx]
                cells.append(f"{p} " + (f"AUC {0.5 if p == 'const' else auc(sp, sy):.2f} Brier {brier(sp, sy):.3f}" if logistic
                                         else f"RMSE {rmse(sp, sy):.2f}"))
            lines.append(f"    [{g}] {len(idx)} ({f'{int(sum(sy))} pos' if logistic else 'n'}): " + " | ".join(cells))
    return lines


def confounding(ms: list[Meeting]) -> list[str]:
    acc, major = act_accuracy(ms)
    changed = sum(len(set(m.acts)) > 1 for m in ms)
    drawn = [m for m in ms if m.explore]
    lines = ["Confounding",
             f"  the first act is predicted from x (session-held-out) with accuracy {acc:.2f}, guessing the commonest "
             f"act gives {major:.2f}",
             f"  the act changed during {changed}/{len(ms)} meetings; the car's final behaviour differs from the "
             f"first act in {sum(not _same(m) for m in ms)}",
             f"  data-mode act draws: " + ", ".join(f"{a} {sum(m.drawn == a for m in ms)}" for a in DRAWN)
             + f"; older margin draws (nudge) {sum(m.drawn == 'nudge' for m in ms)} (they moved only meetings near a "
             "rule boundary); the outcomes per drawn act are below"]
    return lines


def drawn_outcomes(ms: list[Meeting]) -> list[str]:
    """Outcomes per drawn act (q109), each with the act the rules would have chosen beside it: the experiment
    separates an act's effect from the rules' choice only inside a row's own rule act."""
    lines = ["Outcomes per drawn act (rule = what the rules would have done; n meetings, hits = damage beside THAT car, "
             "contacts = the logged flag)",
             f"  {'drawn':7}{'rule':6}{'n':>5}{'hits':>6}{'contacts':>10}{'lost s':>9}"]
    for drawn in (*DRAWN, "nudge", None):
        sub = [m for m in ms if m.drawn == drawn]
        if not sub:
            continue
        for rule in (*ACTS, None):
            part = [m for m in sub if m.rule_act == rule]
            if not part:
                continue
            lost = [m.lost for m in part if m.lost is not None]
            lines.append(f"  {drawn or '-':7}{rule or '-':6}{len(part):>5}{sum(bool(m.hit) for m in part):>6}"
                         f"{sum(bool(m.contact) for m in part):>10}{sum(lost) / len(lost) if lost else 0:>9.2f}")
    return lines


def _same(m: Meeting) -> bool:
    return {"go": "drive", "slow": "slow", "stop": "stop"}.get(m.act or "") == m.decision


def verdict(ms: list[Meeting]) -> list[str]:
    contacts = sum(bool(m.contact) for m in ms)
    drawn = Counter(m.drawn for m in ms)
    enough = contacts >= MIN_POSITIVES and all(drawn[a] >= MIN_DRAWS_PER_ACT for a in DRAWN)
    return ["Verdict: " + ("enough to try a model that picks the act" if enough else
            f"NOT enough: {contacts} contact meetings (need >= {MIN_POSITIVES}) and "
            + ", ".join(f"{drawn[a]} {a}" for a in DRAWN) + f" drawn meetings (need >= {MIN_DRAWS_PER_ACT} each)")]


def report(rows_ai: list[Meeting], rows_hand: list[Meeting]) -> str:
    new = [m for m in rows_ai if group(m).startswith("new")]
    lines = [*counts(rows_ai), "", *per_act(rows_ai, "Per first act, all versions (hard = a hit, else damage rise; lost = s lost, else standing s)"),
             "", *per_act(new, "Per first act, new mods only (>=0.4.19)"), "", *label_check(rows_ai, rows_hand), "",
             *confounding(rows_ai), "", *drawn_outcomes(rows_ai), "", *model_section(rows_ai, "Session-held-out models, all versions"), "",
             *model_section(new, "Session-held-out models, trained and tested on new mods only"), "",
             *verdict(rows_ai)]
    if rows_hand:
        lines += ["", *per_act(rows_hand, "Hand meetings (the owner's own driving; first act = his decision)")]
    return "\n".join(lines)
