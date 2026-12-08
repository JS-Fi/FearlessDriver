"""Small ridge models for meeting outcomes, compared session-held-out against two baselines.

``brain.learn`` fits its heads on the pass features (its ``fit_head`` and ``Scaling`` are tied to the 10 pass
features), so only its session folds and weighted AUC are reused here; the fitting below is the minimum for ~12
standardised features.
"""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Callable

from brain.learn.train import _auc, session_folds

from .meetings import ACTS, Meeting

FEATURES = ("v", "onc_v", "d", "tclose", "spare", "hw", "own_w", "onc_w", "strip", "standing", "oncStill")
# Left out on purpose: holds, cap, capGap, room, need (set only by the act's own rule: act leakage) and the k_*
# knobs (constant per mod version: they would only identify the version).
L2 = 0.1       # ridge strength on the mean loss, standardised features
STEPS = 400
SHRINK_N = 5   # the act-only mean is pulled to the global mean as if by this many meetings
Predictor = Callable[[Meeting], float]


def features(m: Meeting) -> list[float] | None:
    x = m.x
    v, onc_v, d, hw, own_w, onc_w = (x.get(k) for k in ("v", "onc_v", "d", "hw", "own_w", "onc_w"))
    if None in (v, onc_v, d, hw, own_w, onc_w):
        return None
    return [v, onc_v, max(-5.0, min(250.0, d)), max(0.0, min(30.0, d / max(v + onc_v, 1.0))),
            max(-2.0, min(6.0, 2 * hw - own_w - onc_w)), hw, own_w, onc_w,
            x.get("strip") or 0.0, x.get("standing") or 0.0, x.get("oncStill") or 0.0]


def _sigmoid(z: float) -> float:
    return 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, z))))


def fit_ridge(z: list[list[float]], y: list[float], logistic: bool) -> tuple[float, list[float]]:
    """Intercept and weights by full-batch gradient descent (a convex problem; fixed steps are enough)."""
    n, p = len(z), len(z[0])
    mean_y = math.fsum(y) / n
    b = math.log((mean_y + 0.01) / (1.01 - mean_y)) if logistic else mean_y
    w = [0.0] * p
    rate = 0.5 if logistic else 0.2
    for _ in range(STEPS):
        gb, gw = 0.0, [0.0] * p
        for row, target in zip(z, y):
            raw = b + sum(wi * zi for wi, zi in zip(w, row))
            delta = (_sigmoid(raw) if logistic else raw) - target
            gb += delta
            for i, zi in enumerate(row):
                gw[i] += delta * zi
        b -= rate * gb / n
        w = [wi - rate * (g / n + L2 * wi) for wi, g in zip(w, gw)]
    return b, w


class Standardiser:
    def __init__(self, rows: list[list[float]]):
        n = len(rows)
        self.mean = [math.fsum(r[i] for r in rows) / n for i in range(len(rows[0]))]
        self.sd = [math.sqrt(math.fsum((r[i] - self.mean[i]) ** 2 for r in rows) / n) or 1.0
                   for i in range(len(rows[0]))]

    def __call__(self, row: list[float]) -> list[float]:
        return [max(-4.0, min(4.0, (v - m) / s)) for v, m, s in zip(row, self.mean, self.sd)]


def _with_act(f: list[float], m: Meeting) -> list[float]:
    return f + [float(m.act == act) for act in ACTS]


def make_predictor(name: str, train: list[Meeting], label: Callable[[Meeting], float],
                   logistic: bool) -> Predictor:
    y = [label(m) for m in train]
    base = math.fsum(y) / len(y)
    if name == "const":
        return lambda m: base
    if name == "act":
        total, count = defaultdict(float), defaultdict(int)
        for m, target in zip(train, y):
            total[m.act] += target
            count[m.act] += 1
        return lambda m: (total[m.act] + SHRINK_N * base) / (count[m.act] + SHRINK_N)
    usable = [(f, m, t) for m, t in zip(train, y) if (f := features(m)) is not None]
    add_act = name == "x_act"
    rows = [_with_act(f, m) if add_act else f for f, m, _ in usable]
    scale = Standardiser(rows)
    b, w = fit_ridge([scale(r) for r in rows], [t for _, _, t in usable], logistic)

    def predict(m: Meeting) -> float:
        f = features(m)
        if f is None:
            return base
        raw = b + sum(wi * zi for wi, zi in zip(w, scale(_with_act(f, m) if add_act else f)))
        return _sigmoid(raw) if logistic else raw
    return predict


PREDICTORS = ("const", "act", "x", "x_act")


def cross_validate(ms: list[Meeting], label: Callable[[Meeting], float], logistic: bool,
                   folds: int = 5) -> dict[str, list[float]]:
    """Out-of-fold predictions per predictor, aligned with ``ms`` (folds hold out whole sessions)."""
    ids = session_folds([{"session": m.session} for m in ms])
    out = {name: [0.0] * len(ms) for name in PREDICTORS}
    for fold in sorted(set(ids.values())):
        train = [m for m in ms if ids[m.session] != fold]
        held = [i for i, m in enumerate(ms) if ids[m.session] == fold]
        if not train or not held:
            continue
        for name in PREDICTORS:
            predict = make_predictor(name, train, label, logistic)
            for i in held:
                out[name][i] = predict(ms[i])
    return out


def auc(scores: list[float], y: list[float]) -> float | None:
    return _auc([(s, t, 1.0) for s, t in zip(scores, y)])


def auc_se(a: float, positives: int, negatives: int) -> float:
    """Hanley-McNeil standard error of an AUC."""
    q1, q2 = a / (2 - a), 2 * a * a / (1 + a)
    var = (a * (1 - a) + (positives - 1) * (q1 - a * a) + (negatives - 1) * (q2 - a * a)) / (positives * negatives)
    return math.sqrt(max(var, 0.0))


def brier(p: list[float], y: list[float]) -> float:
    return math.fsum((a - b) ** 2 for a, b in zip(p, y)) / len(y)


def rmse(p: list[float], y: list[float]) -> float:
    return math.sqrt(math.fsum((a - b) ** 2 for a, b in zip(p, y)) / len(y))


def mae(p: list[float], y: list[float]) -> float:
    return math.fsum(abs(a - b) for a, b in zip(p, y)) / len(y)


def act_accuracy(ms: list[Meeting], folds: int = 5) -> tuple[float, float]:
    """Session-held-out accuracy of one-vs-rest ridge logistic models predicting the first act from x, and the
    accuracy of always guessing the commonest act. High accuracy: the act is a function of x (no overlap)."""
    ms = [m for m in ms if m.act in ACTS and features(m) is not None]
    ids = session_folds([{"session": m.session} for m in ms])
    right = 0
    for fold in sorted(set(ids.values())):
        train = [m for m in ms if ids[m.session] != fold]
        held = [m for m in ms if ids[m.session] == fold]
        if not train or not held:
            continue
        rows = [features(m) for m in train]
        scale = Standardiser(rows)
        z = [scale(r) for r in rows]
        heads = {a: fit_ridge(z, [float(m.act == a) for m in train], True) for a in ACTS}
        for m in held:
            zm = scale(features(m))
            best = max(ACTS, key=lambda a: heads[a][0] + sum(w * v for w, v in zip(heads[a][1], zm)))
            right += best == m.act
    counts = defaultdict(int)
    for m in ms:
        counts[m.act] += 1
    return right / len(ms), max(counts.values()) / len(ms)
