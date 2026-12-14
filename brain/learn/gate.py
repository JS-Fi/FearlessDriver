"""The two gates of the champion / challenger deploy: the candidate check and the trial verdict."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field, replace
from typing import Any

from .features import Scaling, derive, row_input
from .model import HEADS, Head, Model, prediction
from .report import BINARY_HEADS, Calibration, calibration, readiness
from .train import Row, Training, _loss, episode, episode_weights, labels, train

# Candidate check
HOLD_SHARE = 0.2  # the newest share of sessions is held out ...
MIN_HOLD = 2  # ... but at least this many sessions
GATED_HEADS = ("crash", "done")  # a candidate may not be clearly worse on these
WORSE_LIMIT = 1.05  # worse = log loss above champion's x this

# Trial verdict
COST_CRASH = 30.0  # s per crash
COST_NEAR = 5.0  # s per fully severe near miss (a boolean near with no surrogates, see ``near_severity``)
# q137c: the near miss is continuous. Each q155 encounter surrogate maps linearly to a severity in [0, 1]: at or
# beyond the "full" value 1, at or beyond the "zero" value 0. The cost is COST_NEAR times the worst of the three.
ONC_FULL_T, ONC_ZERO_T = 0.3, 1.5  # s, smallest oncoming time at a return (onc_min)
TTC_FULL_T, TTC_ZERO_T = 0.5, 2.0  # s, smallest time to reach the lead while following (ttc_min)
BRAKE_FULL_A, BRAKE_ZERO_A = -8.0, -4.0  # m/s^2, hardest own braking (a_min, negative)
COST_ABORT = 3.0  # s per aborted start
BOOTSTRAP = 2000
SEED = 131
PROMOTE_P = 0.8  # P(challenger's mean cost is lower) needed to promote
CRASH_BOUND = 0.03  # the 90 % upper bound of (crash share chall - champ) may not exceed this
CRASH_QUANTILE = 0.9
DROP_P = 0.9  # P(challenger is worse) that drops it
MIN_ENCOUNTERS = 150  # per arm, for a promote or a drop by probability
MIN_SESSIONS = 3
MAX_TRIAL_SESSIONS = 8  # a trial this long without a verdict ends in a drop


def model_from_table(table: dict[str, Any]) -> Model:
    """The scoring model of a format 1 table (what Model.lua writes)."""
    try:
        scaling = Scaling(*(tuple(float(x) for x in table[key]) for key in ("mean", "sd", "lo", "hi")))
        heads = {}
        for name in HEADS:
            fields = table["heads"][name]
            kind = fields["kind"]
            if kind == "mlp":
                heads[name] = Head(kind, fields["b"], tuple(tuple(w) for w in fields["w"]),
                                   tuple(fields["v"]), tuple(fields["c"]))
            elif kind == "lin":
                heads[name] = Head(kind, fields["b"], tuple(fields["w"]))
            else:
                heads[name] = Head(kind, fields["b"])
    except (KeyError, TypeError) as exc:
        raise ValueError(f"not a format 1 model table: {exc!r}") from exc
    return Model(scaling, heads, int(table.get("mfv", 1)))


def split_sessions(sessions: list[str]) -> tuple[list[str], list[str], str | None]:
    """(training sessions, held-out sessions, cutoff): the newest 20 % (at least 2) are held out; cutoff = the oldest."""
    ordered = sorted(set(sessions))
    held = max(MIN_HOLD, math.ceil(HOLD_SHARE * len(ordered)))
    if len(ordered) <= held:
        return [], ordered, None
    return ordered[:-held], ordered[-held:], ordered[-held]


def _scaled_rows(model: Model, rows: list[Row]) -> dict[int, tuple[float, ...]]:
    return {i: model.scaling.transform(f) for i, row in enumerate(rows)
            if (f := derive(row_input(row, model.mfv), model.mfv)) is not None}


@dataclass
class Candidate:
    accepted: bool
    reason: str
    training: Training | None = None
    train_sessions: list[str] = field(default_factory=list)
    held_sessions: list[str] = field(default_factory=list)
    cutoff: str | None = None
    cand_loss: dict[str, tuple[float | None, int]] = field(default_factory=dict)
    champ_loss: dict[str, tuple[float | None, int]] = field(default_factory=dict)
    positives: dict[str, int] = field(default_factory=dict)
    crash_dropped: int = 0
    wait_means: tuple[float | None, float | None, float | None] = (None, None, None)
    transplanted: tuple[str, ...] = ()  # heads taken from the champion (the hybrid candidate), the rest are new
    # per binary head: (candidate, champion or None) calibration on the held-out rows; reported only, no gate reads it
    calibration: dict[str, tuple[Calibration, Calibration | None]] = field(default_factory=dict)


def _score_candidate(base: Candidate, candidate: Model, champion: Model | None, rows: list[Row]) -> None:
    targets = labels(rows)
    cand_inputs = _scaled_rows(candidate, rows)
    champ_inputs = _scaled_rows(champion, rows) if champion is not None else cand_inputs
    for name in HEADS:
        used = [i for i, target in enumerate(targets) if name in target and i in cand_inputs and i in champ_inputs]
        weights = episode_weights([episode(rows[i], i) for i in used])
        total = math.fsum(weights)
        actual = [targets[i][name] for i in used]
        y = [math.log1p(value) for value in actual] if name == "wait" else actual

        def weighted_mean(values: list[float]) -> float | None:
            return math.fsum(w * value for w, value in zip(weights, values)) / total if total else None

        cand_raw = [candidate.heads[name].raw(cand_inputs[i]) for i in used]
        champ_raw = [champion.heads[name].raw(champ_inputs[i]) for i in used] if champion is not None else []
        base.cand_loss[name] = (weighted_mean([_loss(name, value, raw) for value, raw in zip(y, cand_raw)]), len(used))
        if champion is not None:
            base.champ_loss[name] = (weighted_mean([_loss(name, value, raw) for value, raw in zip(y, champ_raw)]),
                                     len(used))
        if name in BINARY_HEADS:
            base.calibration[name] = (
                calibration([prediction(name, raw) for raw in cand_raw], actual, weights),
                calibration([prediction(name, raw) for raw in champ_raw], actual, weights) if champion else None)
        if name in GATED_HEADS:
            base.positives[name] = actual.count(1.0)
        if name == "crash":
            base.crash_dropped = sum(target.get(name) == 1 for target in targets) - base.positives[name]
        if name == "wait":
            base.wait_means = (weighted_mean([prediction(name, raw) for raw in cand_raw]),
                               weighted_mean([prediction(name, raw) for raw in champ_raw]) if champion else None,
                               weighted_mean(actual))


def head_losses(model: Model, rows: list[Row]) -> dict[str, tuple[float | None, int]]:
    """Per head: (episode-weighted loss or None, labelled rows the model can score)."""
    base = Candidate(True, "")
    _score_candidate(base, model, None, rows)
    return base.cand_loss


def hybrid_obstacle(champion: Model, candidate: Model) -> str | None:
    """Why the champion's crash head cannot be moved into a model of the candidate's version, or None if it can.

    A head reads the standardised inputs, so it carries over only where those inputs mean the same: the same model
    feature version, or an mfv 1 champion under an mfv 2 candidate (the first ten inputs are identical there and the
    transplanted head weighs the three added ability inputs with 0). mfv 3 adds the option inputs and lets the sight
    terms drop out for the near and lanes modes, so a crash head from an older version is not the same function there.
    """
    head = champion.heads["crash"]
    if head.kind != "lin":
        return "the champion's crash head is not fitted"
    if champion.mfv == candidate.mfv or (champion.mfv == 1 and candidate.mfv == 2):
        return None if len(head.w) == len(champion.scaling.mean) else "the champion's crash head does not match its inputs"
    return f"the champion's model feature version {champion.mfv} is not compatible with the candidate's {candidate.mfv}"


def hybrid_model(champion: Model, trained: Model) -> Model:
    """``trained`` (fitted under the champion's scaling) with the champion's crash head."""
    head = champion.heads["crash"]
    extra = len(trained.scaling.mean) - len(head.w)
    return Model(trained.scaling, {**trained.heads, "crash": replace(head, w=tuple(head.w) + (0.0,) * extra)},
                 trained.mfv)


def check_candidate(rows: list[Row], champion: Model | None, champion_cutoff: str | None = None,
                    excluded: frozenset[str] = frozenset()) -> Candidate:
    """Train on the sessions before the cutoff and compare with the champion on the held-out sessions.

    ``excluded`` sessions (a running trial's) are neither trained on nor held out. Not accepted covers "not enough
    data" too: the reason says which.
    """
    rows = [row for row in rows if (row.get("session") or "") not in excluded]
    sessions = sorted({row["session"] for row in rows if row.get("session")})
    new = [s for s in sessions if champion_cutoff is None or s >= champion_cutoff]
    if champion is not None and not new:
        return Candidate(False, "no new closed session since the champion's cutoff")
    train_sessions, held_sessions, cutoff = split_sessions(sessions)
    if not train_sessions:
        return Candidate(False, f"{len(sessions)} sessions: too few to hold {MIN_HOLD} out and train on the rest",
                         held_sessions=held_sessions)
    if champion is not None and champion_cutoff is not None:
        if len(new) < MIN_HOLD:
            return Candidate(False, f"{len(new)} sessions since the champion's cutoff: too few to hold {MIN_HOLD} out")
        # A known cutoff is the first session eligible for evaluation of the champion.
        train_sessions.extend(s for s in held_sessions if s < champion_cutoff)
        held_sessions = [s for s in held_sessions if s >= champion_cutoff]
        cutoff = held_sessions[0]
    train_rows = [row for row in rows if (row.get("session") or "") in set(train_sessions)]
    held_rows = [row for row in rows if (row.get("session") or "") in set(held_sessions)]
    blockers = readiness(train_rows)
    if blockers:
        return Candidate(False, "not enough training data: " + ", ".join(blockers), train_sessions=train_sessions,
                         held_sessions=held_sessions, cutoff=cutoff)
    result = train(train_rows)
    base = Candidate(True, "", result, train_sessions, held_sessions, cutoff)
    _score_candidate(base, result.model, champion, held_rows)
    if champion is None:
        base.reason = "no champion: the readiness thresholds are met"
        return base
    constant = result.model.heads["crash"].kind == "const"
    champion_fitted = champion.heads["crash"].kind != "const"
    # The champion's crash head scores better on the held-out sessions (or the candidate has none): the candidate
    # takes it and keeps its own other heads, refitted under the champion's scaling, and that is what is judged.
    better = (base.positives["crash"] and base.champ_loss["crash"][0] is not None
              and base.cand_loss["crash"][0] is not None and base.champ_loss["crash"][0] < base.cand_loss["crash"][0])
    obstacle = None
    if champion_fitted and (constant or better):
        obstacle = hybrid_obstacle(champion, result.model)
        if obstacle is None:
            fitted = train(train_rows, result.model.mfv, prefix=champion.scaling)
            hybrid = replace(fitted, model=hybrid_model(champion, fitted.model))
            base = Candidate(True, "", hybrid, train_sessions, held_sessions, cutoff, transplanted=("crash",))
            _score_candidate(base, hybrid.model, champion, held_rows)
    if constant and champion_fitted and not base.transplanted:
        # Too few crashes to fit a crash head: a constant risk cannot tell dangerous passes apart, the champion can.
        base.accepted, base.reason = False, "the candidate's crash head is a constant (too few crashes to fit), " \
                                            f"the champion's is fitted (no hybrid: {obstacle})"
        return base
    worse, compared = [], 0
    for name in GATED_HEADS:
        if name == "crash" and not base.positives[name]:
            continue
        (cand, _), (champ, _) = base.cand_loss[name], base.champ_loss[name]
        if cand is None or champ is None:
            continue
        compared += 1
        if cand > WORSE_LIMIT * champ:
            worse.append(f"{name} {cand:.4g} vs {champ:.4g}")
    if not compared:
        base.accepted, base.reason = False, "no conclusive held-out outcomes for crash or done to compare on"
    elif worse:
        base.accepted = False
        base.reason = f"candidate more than {WORSE_LIMIT - 1:.0%} worse than the champion on held-out log loss: " \
                      + ", ".join(worse)
    else:
        base.reason = "candidate is not clearly worse than the champion on the held-out sessions"
    if base.transplanted and base.accepted:
        base.reason = "hybrid: the champion's crash head with newly trained near, done and wait heads; " + base.reason
    return base


# --- trial verdict -----------------------------------------------------------------------------------------------


def _num(value: object) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def _ramp(value: float | None, full: float, zero: float) -> float | None:
    """Linear severity: 1 at ``full``, 0 at ``zero`` (either direction), clamped; None for a missing value."""
    if value is None:
        return None
    return min(1.0, max(0.0, (zero - value) / (zero - full)))


def near_severity(row: dict[str, Any]) -> float:
    """How near a miss an encounter was, 0..1: the worst of the oncoming-time, time-to-collision and braking severities.

    Missing surrogates contribute nothing; when all three are missing (a log from before q155) the old boolean
    ``near`` decides (1 or 0), so old data keeps its meaning.
    """
    parts = (_ramp(_num(row.get("onc_min")), ONC_FULL_T, ONC_ZERO_T),
             _ramp(_num(row.get("ttc_min")), TTC_FULL_T, TTC_ZERO_T),
             _ramp(_num(row.get("a_min")), BRAKE_FULL_A, BRAKE_ZERO_A))
    known = [p for p in parts if p is not None]
    return max(known) if known else float(bool(row.get("near")))


def encounter_cost(row: dict[str, Any]) -> float:
    """Seconds lost in one encounter: time behind + 30 per crash + up to 5 for how near a miss + 3 per abort.

    The crash and the near cost are combined by max, not sum: a collision is the nearest miss there is, so a crash
    row costs COST_CRASH (never less than a miss) and the near cost is not added on top of it.
    """
    behind = row.get("behind")
    aborts = row.get("aborts")
    return ((float(behind) if isinstance(behind, (int, float)) and not isinstance(behind, bool) else 0.0)
            + max(COST_CRASH * bool(row.get("crash")), COST_NEAR * near_severity(row))
            + COST_ABORT * (aborts if isinstance(aborts, int) and not isinstance(aborts, bool) else 0))


# per session: [encounters, cost sum, crashes] of the control arm and of the challenger arm
Tally = dict[str, tuple[list[float], list[float]]]


@dataclass(frozen=True)
class Verdict:
    action: str  # promote | drop | continue
    reason: str
    sessions: int  # trial sessions: those with at least one encounter of the challenger arm
    n_champ: int
    n_chall: int
    mean_champ: float | None
    mean_chall: float | None
    crash_champ: float | None
    crash_chall: float | None
    p_better: float | None
    p_worse: float | None
    crash_upper: float | None
    trial_sessions: tuple[str, ...] = ()
    sessions_champ: int = 0  # sessions with control encounters
    sessions_chall: int = 0  # sessions with challenger encounters (= sessions)


def _is_id(value: object) -> bool:
    return isinstance(value, str)


def tally(enc_rows: list[dict[str, Any]], champion_ids: frozenset[str] | None,
          challenger_ids: frozenset[str]) -> Tally:
    """Group encounters by session: [n, cost, crashes] for the control arm and for the challenger.

    The control arm is arm "champ" whose ``mid`` is one of ``champion_ids``; ``None`` means the champion is the rules,
    which log a null ``mid``. Arms "rule" and "draw" are neither arm of the trial.
    """
    sessions: Tally = {}
    for row in enc_rows:
        arm, session, mid = row.get("arm"), row.get("session"), row.get("mid")
        if not isinstance(session, str):
            continue
        if arm == "champ" and (mid is None if champion_ids is None else _is_id(mid) and mid in champion_ids):
            side = 0
        elif arm == "chall" and _is_id(mid) and mid in challenger_ids:
            side = 1
        else:
            continue
        pair = sessions.setdefault(session, ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))[side]
        pair[0] += 1
        pair[1] += encounter_cost(row)
        pair[2] += bool(row.get("crash"))
    return sessions


def trial_verdict(sessions: Tally) -> Verdict:
    """Bootstrap over sessions (fixed seed): promote, drop or continue the challenger.

    A resample in which one arm is missing counts as neither better nor worse (it stays in the denominator) and as
    an unbounded crash difference, so thin evidence cannot promote.
    """
    names = sorted(sessions)
    trial_names = tuple(s for s in names if sessions[s][1][0] > 0)
    n_champ = int(sum(sessions[s][0][0] for s in names))
    n_chall = int(sum(sessions[s][1][0] for s in names))
    sessions_champ = sum(1 for s in names if sessions[s][0][0] > 0)
    sessions_chall = len(trial_names)

    def mean(totals: list[float]) -> float | None:
        return totals[1] / totals[0] if totals[0] else None

    sums = [[math.fsum(sessions[s][side][k] for s in names) for k in range(3)] for side in (0, 1)]
    mean_champ, mean_chall = mean(sums[0]), mean(sums[1])
    crash_champ = sums[0][2] / sums[0][0] if sums[0][0] else None
    crash_chall = sums[1][2] / sums[1][0] if sums[1][0] else None
    rng = random.Random(SEED)
    better = worse = 0
    diffs: list[float] = []
    for _ in range(BOOTSTRAP if names else 0):
        picked = [sessions[s] for s in rng.choices(names, k=len(names))]
        tot = [[math.fsum(p[side][k] for p in picked) for k in range(3)] for side in (0, 1)]
        if not tot[0][0] or not tot[1][0]:
            diffs.append(math.inf)
            continue
        delta = tot[1][1] / tot[1][0] - tot[0][1] / tot[0][0]
        better += delta < 0
        worse += delta > 0
        diffs.append(tot[1][2] / tot[1][0] - tot[0][2] / tot[0][0])
    p_better = better / BOOTSTRAP if names else None
    p_worse = worse / BOOTSTRAP if names else None
    diffs.sort()
    upper = diffs[min(len(diffs) - 1, math.ceil(CRASH_QUANTILE * len(diffs)) - 1)] if diffs else None

    def make(action: str, reason: str) -> Verdict:
        return Verdict(action, reason, sessions_chall, n_champ, n_chall, mean_champ, mean_chall, crash_champ,
                       crash_chall, p_better, p_worse, upper, trial_names, sessions_champ, sessions_chall)

    enough = (n_champ >= MIN_ENCOUNTERS and n_chall >= MIN_ENCOUNTERS and sessions_champ >= MIN_SESSIONS
              and sessions_chall >= MIN_SESSIONS)
    if enough and p_better is not None and upper is not None:
        if p_better >= PROMOTE_P and upper <= CRASH_BOUND:
            return make("promote", f"P(challenger cheaper) {p_better:.3f} >= {PROMOTE_P} and the crash share "
                                   f"upper bound {upper:.4f} <= {CRASH_BOUND}")
        if p_worse is not None and p_worse >= DROP_P:
            return make("drop", f"P(challenger worse) {p_worse:.3f} >= {DROP_P}")
    if sessions_chall >= MAX_TRIAL_SESSIONS:
        return make("drop", f"{sessions_chall} trial sessions without a verdict (limit {MAX_TRIAL_SESSIONS})")
    if not enough:
        return make("continue", f"not enough data yet: {n_champ}/{n_chall} encounters (champion/challenger arm, "
                                f"{MIN_ENCOUNTERS} each), {sessions_champ}/{sessions_chall} sessions per arm "
                                f"(champion/challenger arm, {MIN_SESSIONS} each)")
    return make("continue", "no verdict yet: neither the promote nor the drop condition holds")
