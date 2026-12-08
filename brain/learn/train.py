"""Label pass decisions and select heads with session-grouped cross-validation."""

from __future__ import annotations

import hashlib
import math
import re
from collections import Counter
from dataclasses import dataclass, replace
from itertools import groupby
from typing import Any

from brain.acceptance.overtakes import DAMAGE_JUMP
from brain.dataset.schema import PASS_ABILITIES

from .features import MODEL_FEATURES, Scaling, derive, number, raw_input
from .model import HEADS, Example, Head, Model, Verdict, fit_head, log_wait, prediction, sigmoid

Row = dict[str, Any]
Episode = tuple[Any, Any, Any]
FAILED = {"abort", "back"}
FOLDS = 5
MIN_V2 = 150
REJOIN_S = 10.0  # s: a new decision about the same lead this soon after the last one is the same wait


def version(value: object) -> tuple[int, ...] | None:
    if not isinstance(value, str) or re.fullmatch(r"[0-9]+(?:\.[0-9]+)*", value) is None:
        return None
    parts = [int(part) for part in value.split(".")]
    while len(parts) > 1 and parts[-1] == 0:
        parts.pop()
    return tuple(parts)


def filter_rows(rows: list[Row], since: str | None = None, mod: tuple[int, ...] | None = None,
                hand_all: bool = False) -> list[Row]:
    filtered = []
    for row in rows:
        source = row.get("source")
        fv = row.get("fv")
        if (source not in ("ai_pass", "hand_pass", "hand_skip") or row.get("kind") != "pass"
                or isinstance(fv, bool) or fv not in (1, 2)):
            continue
        if since and (row.get("session") or "") < since:
            continue
        if mod is not None and not (hand_all and source == "hand_pass"):
            actual = version(row.get("mod"))
            if actual is None or actual < mod:
                continue
        filtered.append(row)
    return filtered


def episode(row: Row, index: int) -> Episode:
    # Hand pass rows have no decision ID: each recorded crossing is its own episode.
    did = row.get("did")
    return row.get("file"), row.get("run_id"), did if did is not None else (index,)


def is_start(row: Row) -> bool:
    return row.get("source") == "ai_pass" and row.get("act") == "start"


def wait_ends(rows: list[Row]) -> dict[Episode, float]:
    """When the wait behind each AI episode's lead really ended (GE time).

    A pass given up does not end the wait: the episodes about one lead are chained until its pass is done (the
    wait ends when that pass starts) or the lead is gone. Any other chain's end is unknown.
    """
    starts: dict[Episode, float] = {}
    first: dict[Episode, tuple[float, Row]] = {}
    for i, row in enumerate(rows):
        if row.get("source") == "ai_pass" and (t := number(row.get("t"))) is not None:
            key = episode(row, i)
            if row.get("act") == "start":
                starts[key] = t
            if key not in first or t < first[key][0]:
                first[key] = (t, row)
    leads: dict[tuple, list[tuple[float, float | None, Any, Episode]]] = {}
    for key, (t, row) in first.items():
        lead = (row.get("file"), row.get("run_id"), row.get("tgt"), row.get("gen"))
        leads.setdefault(lead, []).append((t, number(row.get("t_out")), row.get("res"), key))
    ends: dict[Episode, float] = {}
    for episodes in leads.values():
        episodes.sort(key=lambda e: e[0])
        until: float | None = None
        following: float | None = None  # the first decision of the next episode about this lead
        for t, end, result, key in reversed(episodes):
            if result == "done":
                until = starts.get(key)
            elif following is None or end is None or following - end > REJOIN_S:
                until = end if result == "gone" else None
            if until is not None:
                ends[key] = until
            following = t
    return ends


def labels(rows: list[Row]) -> list[dict[str, float]]:
    """One dictionary per row with only the outcomes that are known."""
    ends = wait_ends(rows)
    output = []
    for i, row in enumerate(rows):
        result = row.get("res")
        target = {}
        if is_start(row):
            # q119: a hit by a traffic car that turned round on the road is unforeseeable: no crash label, and the
            # pass it ended is no failure of the model (a pass that was done stays done)
            turner = row.get("turner") is True
            hit = number(row.get("hit"))
            if hit is not None and not turner:
                target["crash"] = float(hit > DAMAGE_JUMP)  # as the owner's passes are judged
            if result == "done" or (result in FAILED and not turner):
                target["done"] = float(result == "done")
            gap = number(row.get("onc_t"))
            if gap is not None:
                target["near"] = float(gap < 1.0)
            elif result == "done":  # (a "back" may be logged before its return is measured)
                target["near"] = 0.0
        # (a "prep" row is the rules already on their way to a start: its short wait is not the price of waiting)
        elif row.get("source") == "ai_pass" and row.get("act") == "wait" and row.get("why") != "prep":
            until = ends.get(episode(row, i))
            t = number(row.get("t"))
            if until is not None and t is not None:
                target["wait"] = max(0.0, until - t)
        elif row.get("source") == "hand_pass" and row.get("side") == "far" and row.get("standing") is False:
            target["crash"] = float(row.get("crash") is not None)
        output.append(target)
    return output


def episode_weights(keys: list[Episode]) -> list[float]:
    counts = Counter(keys)
    return [1.0 / counts[key] for key in keys]


def session_folds(rows: list[Row]) -> dict[str, int]:
    sessions = {row.get("session") or "" for row in rows}
    ordered = sorted(sessions, key=lambda s: (hashlib.sha256(s.encode()).digest(), s))
    return {session: i % FOLDS for i, session in enumerate(ordered)}


@dataclass(frozen=True)
class HeadStats:
    rows: int
    positives: int | None
    sessions: int
    kind: str
    loss: float | None
    const_loss: float | None
    auc: float | None


@dataclass(frozen=True)
class Training:
    model: Model
    stats: dict[str, HeadStats]
    verdicts: dict[int, Verdict]
    targets: list[dict[str, float]]


def _loss(name: str, target: float, raw: float) -> float:
    if name == "wait":
        return (target - log_wait(raw)) ** 2
    p = sigmoid(raw)
    return -math.log(p) if target else -math.log1p(-p)


def _auc(scores: list[tuple[float, float, float]]) -> float | None:
    """Weighted AUC with half credit for ties."""
    positive = math.fsum(y * weight for _, y, weight in scores)
    negative = math.fsum((1 - y) * weight for _, y, weight in scores)
    if not positive or not negative:
        return None
    below, credit = 0.0, 0.0
    for _, tied in groupby(sorted(scores), key=lambda item: item[0]):
        pos, neg = 0.0, 0.0
        for _, y, weight in tied:
            pos += y * weight
            neg += (1 - y) * weight
        credit += pos * (below + 0.5 * neg)
        below += neg
    return credit / (positive * negative)


def mean_shift(head: Head, examples: list[Example]) -> float:
    """What to add to a wait head's raw value so that exp(raw) is the mean of 1 + s, not its median.

    The head is fitted on log(1 + s); without this a few long waits would count for nothing (Duan's smearing).
    """
    total = math.fsum(weight for _, _, weight in examples)
    if not total:
        return 0.0
    return math.log(math.fsum(w * math.exp(y - log_wait(head.raw(z))) for z, y, w in examples) / total)


def train(rows: list[Row], mfv: int | None = None) -> Training:
    targets = labels(rows)
    features = {i: f for i, row in enumerate(rows)
                if (f := derive(raw_input(row.get("x"), row.get("fv", 1)), 2)) is not None}
    episodes = {i: episode(rows[i], i) for i in features}
    if mfv is None:
        usable = {episodes[i] for i, f in features.items()
                  if is_start(rows[i]) and rows[i].get("res") is not None and targets[i]
                  and all(value is not None for value in f[-len(PASS_ABILITIES):])}
        mfv = 2 if len(usable) >= MIN_V2 else 1
    inputs = len(MODEL_FEATURES[mfv])
    if mfv == 1:
        features = {i: f[:inputs] for i, f in features.items()}
    sessions = {i: rows[i].get("session") or "" for i in features}
    folds = session_folds([rows[i] for i in features])
    folds_by_row = {i: folds[session] for i, session in sessions.items()}
    fold_ids = sorted(set(folds.values())) if len(folds) > 1 else []
    by_head = {name: [i for i in features if name in targets[i]] for name in HEADS}
    weights = {name: dict(zip(indices, episode_weights([episodes[i] for i in indices])))
               for name, indices in by_head.items()}
    fit_rows = [i for i in features if targets[i]]
    fit_weights = dict(zip(fit_rows, episode_weights([episodes[i] for i in fit_rows])))
    scalings = {fold: Scaling.fit([(features[i], fit_weights[i]) for i in fit_rows if folds_by_row[i] != fold], mfv)
                for fold in [*fold_ids, None]}
    scaled = {fold: {i: scaling.transform(f) for i, f in features.items()}
              for fold, scaling in scalings.items()}

    heads, stats = {}, {}
    oof = {i: {} for i in features} if fold_ids else {}
    for name in HEADS:
        indices = by_head[name]
        y = {i: math.log1p(targets[i][name]) if name == "wait" else targets[i][name] for i in indices}
        positives = None if name == "wait" else sum(value == 1 for value in y.values())
        enough = (len({episodes[i] for i in indices}) >= 100 if positives is None
                  else min(positives, len(indices) - positives) >= 20)
        kinds = ["const"]
        if enough and fold_ids:
            kinds.append("lin")
            if name in ("done", "wait"):
                kinds.append("mlp")

        def examples(fold: int | None) -> list[Example]:
            return [(scaled[fold][i], y[i], weights[name][i]) for i in indices if folds_by_row[i] != fold]

        scores = {kind: {} for kind in kinds}
        shifts = {kind: {} for kind in kinds}
        for fold in fold_ids:
            fit = examples(fold)
            held = [i for i in features if folds_by_row[i] == fold]
            for kind in kinds:
                head = fit_head(name, kind, fit, mfv=mfv)
                shifts[kind][fold] = mean_shift(head, fit) if name == "wait" else 0.0
                scores[kind].update((i, head.raw(scaled[fold][i])) for i in held)
        denom = sum(weights[name].values())
        losses = {kind: math.fsum(weights[name][i] * _loss(name, y[i], guesses[i]) for i in indices) / denom
                  for kind, guesses in scores.items()} if fold_ids and denom else {}
        chosen = "const"
        if "lin" in losses and losses["lin"] < losses["const"] and losses["lin"] <= 0.99 * losses["const"]:
            chosen = "lin"
            if "mlp" in losses and losses["mlp"] < losses["lin"] and losses["mlp"] <= 0.99 * losses["lin"]:
                chosen = "mlp"
        heads[name] = fit_head(name, chosen, examples(None), mfv=mfv)
        if name == "wait":
            heads[name] = replace(heads[name], b=heads[name].b + mean_shift(heads[name], examples(None)))
        scores_chosen = scores[chosen]
        for i, raw in scores_chosen.items():
            oof[i][name] = prediction(name, raw + shifts[chosen][folds_by_row[i]])
        auc = None
        if positives is not None and fold_ids:
            auc = _auc([(prediction(name, scores_chosen[i]), y[i], weights[name][i]) for i in indices])
        stats[name] = HeadStats(len(indices), positives, len({sessions[i] for i in indices}), chosen,
                                losses.get(chosen), losses.get("const"), auc)
    return Training(Model(scalings[None], heads, mfv), stats, {i: Verdict(**values) for i, values in oof.items()}, targets)
