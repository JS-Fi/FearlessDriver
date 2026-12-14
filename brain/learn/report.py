"""Training diagnostics and the shadow-export readiness gate."""

from __future__ import annotations

import math
from collections import defaultdict
from dataclasses import dataclass

from brain.dataset.schema import PASS_ABILITIES

from .features import raw_input
from .model import HEADS
from .train import FAILED, MIN_OPT, Row, Training, is_start


def readiness(rows: list[Row]) -> list[str]:
    starts = [row for row in rows if is_start(row)]
    requirements = (
        (len(starts), 150, "AI starts"),
        (len({row["session"] for row in starts if row.get("session")}), 4, "AI start sessions"),
        (sum(row.get("res") in FAILED for row in starts), 20, "failed AI starts"),
    )
    return [f"{actual}/{minimum} {name}" for actual, minimum, name in requirements if actual < minimum]


BINARY_HEADS = tuple(name for name in HEADS if name != "wait")
CALIBRATION_BINS = 5  # equal-width probability bins; the last one includes 1


@dataclass(frozen=True)
class Bin:
    n: int  # rows
    mean_p: float | None  # mean predicted probability (weighted), None for an empty bin
    rate: float | None  # observed rate of the positives (weighted)


@dataclass(frozen=True)
class Calibration:
    brier: float | None
    ece: float | None  # expected calibration error: bins' |rate - mean_p| weighted by their share of the weight
    bins: tuple[Bin, ...]


def calibration(p: list[float], y: list[float], weights: list[float] | None = None) -> Calibration:
    """Brier score, reliability bins and ECE of predicted probabilities ``p`` against outcomes ``y`` (0 or 1).

    Weighted (e.g. by episode weights) so that it measures what the held-out scores do. ``brain.meet.model.brier`` is
    unweighted, so the weighted mean is computed here.
    """
    w = weights if weights is not None else [1.0] * len(p)
    total = math.fsum(w)
    sums = [[0, 0.0, 0.0, 0.0] for _ in range(CALIBRATION_BINS)]  # rows, weight, weight * p, weight * y
    for prob, outcome, weight in zip(p, y, w):
        cell = sums[min(int(prob * CALIBRATION_BINS), CALIBRATION_BINS - 1)]
        cell[0] += 1
        cell[1] += weight
        cell[2] += weight * prob
        cell[3] += weight * outcome
    bins = tuple(Bin(n, wp / wt, wy / wt) if wt else Bin(n, None, None) for n, wt, wp, wy in sums)
    if not total:
        return Calibration(None, None, bins)
    score = math.fsum(weight * (prob - outcome) ** 2 for prob, outcome, weight in zip(p, y, w)) / total
    ece = math.fsum(cell[1] / total * abs(b.rate - b.mean_p) for cell, b in zip(sums, bins) if cell[1])
    return Calibration(score, ece, bins)


def _value(value: float | int | None) -> str:
    return "n/a" if value is None else f"{value:.5g}"


def start_outcomes(starts: list[dict[str, float]]) -> tuple[list[float], list[float]]:
    """The known done labels and realised costs (s) of AI starts' targets."""
    done = [label["done"] for label in starts if "done" in label]
    # (an unmeasured return counts as no near miss; a crash that ended the run as a pass not done)
    costs = [30 * label["crash"] + 5 * label.get("near", 0) + 3 * (1 - label.get("done", 0))
             for label in starts if "crash" in label and ("done" in label or label["crash"])]
    return done, costs


def drive_blockers(rows: list[Row], result: Training) -> list[str]:
    """Why the model may not decide: not ready, or its held-out go starts did not end better than its wait starts."""
    reasons = readiness(rows)
    means = []
    for go in (True, False):
        done, costs = start_outcomes([result.targets[i] for i, row in enumerate(rows)
                                      if is_start(row) and i in result.verdicts and result.verdicts[i].go is go])
        if not done or not costs:
            return reasons + [f"no known outcomes of {'go' if go else 'wait'} starts"]
        means.append((sum(done) / len(done), sum(costs) / len(costs)))
    (go_done, go_cost), (wait_done, wait_cost) = means
    if go_done <= wait_done:
        reasons.append(f"done share of go starts {go_done:.1%} not above wait starts {wait_done:.1%}")
    if go_cost >= wait_cost:
        reasons.append(f"cost of go starts {go_cost:.3g} s not below wait starts {wait_cost:.3g} s")
    return reasons


def compare_versions(rows: list[Row], v1: Training, v2: Training) -> tuple[str, list[str]]:
    held = [i for i in v1.verdicts.keys() & v2.verdicts.keys() if is_start(rows[i])]
    sessions = len({rows[i].get("session") for i in held})
    lines = [f"held-out version comparison: {len(held)} common AI starts across {sessions} sessions"]
    means = []
    for result in (v1, v2):
        labels = [result.targets[i] for i in held if result.verdicts[i].go]
        done, costs = start_outcomes(labels)
        done_share = sum(done) / len(done) if done else None
        cost = sum(costs) / len(costs) if costs else None
        means.append((done_share, cost))
        lines.append(f"mfv {result.model.mfv} go: {len(labels)}, done {_value(done_share)} ({len(done)} known), "
                     f"mean realised cost {_value(cost)} s ({len(costs)} known)")
    (done1, cost1), (done2, cost2) = means
    if None in (done1, cost1, done2, cost2):
        reasons = ["mfv 2 comparison has insufficient held-out go outcomes"]
    elif done2 < done1 or cost2 > cost1:
        reasons = ["mfv 2 has worse held-out go completion or cost than mfv 1"]
    else:
        reasons = []
    return "\n".join(lines), reasons


def switch_line(result: Training) -> str:
    """Which version the opening-1 draw counts give (mfv 3 needs MIN_OPT draw encounters for each value)."""
    counts = ", ".join(f"{name} {n}" for name, n in result.openings.items())
    return (f"mfv 3 switch: draw encounters {counts or 'none'} (each needs {MIN_OPT}); "
            f"trained as mfv {result.model.mfv}")


def report(rows: list[Row], result: Training) -> str:
    lines = [f"model feature version: {result.model.mfv}", switch_line(result)]
    for act in ("start", "wait"):
        ai = [row for row in rows if row.get("source") == "ai_pass" and row.get("act") == act]
        v2 = [row for row in ai if row.get("fv") == 2]
        complete = sum(all(name in raw for name in PASS_ABILITIES) for row in v2
                       if (raw := raw_input(row.get("x"), 2)))
        lines.append(f"fv 2 coverage, AI {act}s: {len(v2)}/{len(ai)} ({complete} with all three abilities)")
    for source, label in (("hand_pass", "hand passes"), ("hand_skip", "hand skips")):
        hand = [row for row in rows if row.get("source") == source]
        v2 = [row for row in hand if row.get("fv") == 2]
        complete = sum(all(name in raw for name in PASS_ABILITIES) for row in v2 if (raw := raw_input(row.get("x"), 2)))
        lines.append(f"fv 2 coverage, {label}: {len(v2)}/{len(hand)} ({complete} with all three abilities)")
    for name, stats in result.stats.items():
        metric = "log-scale squared error" if name == "wait" else "log loss"
        lines.append(f"{name}: rows {stats.rows}, positives {_value(stats.positives)}, sessions {stats.sessions}, "
                     f"kind {stats.kind}, CV {metric} {_value(stats.loss)} vs const {_value(stats.const_loss)}, "
                     f"AUC {_value(stats.auc)}")
    groups = defaultdict(list)
    for i, row in enumerate(rows):
        verdict = result.verdicts.get(i)
        decision = "no verdict" if verdict is None else ("go" if verdict.go else "wait")
        if is_start(row):
            groups["AI starts", decision].append(result.targets[i])
        if row.get("source") == "hand_pass" and row.get("clean") is True:
            groups["clean hand passes", decision].append(i)
        if row.get("source") == "hand_skip":
            groups["hand_skip", decision].append(i)
    for decision in ("go", "wait", "no verdict"):
        starts = groups["AI starts", decision]
        done, costs = start_outcomes(starts)
        share = f"{sum(done) / len(done):.1%}" if done else "n/a"
        cost = _value(sum(costs) / len(costs) if costs else None)
        lines.append(f"AI starts {decision}: {len(starts)}, done {share} ({len(done)} known), "
                     f"mean realised cost {cost} s ({len(costs)} known)")
    for group in ("clean hand passes", "hand_skip"):
        counts = ", ".join(f"{decision} {len(groups[group, decision])}" for decision in ("go", "wait", "no verdict"))
        lines.append(f"{group}: {counts}")
    reasons = readiness(rows)
    lines.append("ready for shadow: " + ("no (" + ", ".join(reasons) + ")" if reasons else "yes"))
    return "\n".join(lines)
