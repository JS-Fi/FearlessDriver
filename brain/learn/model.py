"""Head inference, gradient fitting and deterministic Lua model export."""

from __future__ import annotations

import hashlib
import json
import math
import random
from dataclasses import dataclass, replace
from operator import mul

from .features import MODEL_FEATURES, NAMES, OPTION_NAMES, Raw, Scaling, Vector, derive

HEADS = ("crash", "near", "done", "wait")
NONPOSITIVE = tuple(NAMES.index(name) for name in ("sightT", "rSpawn", "rNeed"))
# mfv 3: more boldness (kOff = 1 - k) is never predicted safer, so the crash and near weights on kOff stay >= 0
NONNEGATIVE = {3: (MODEL_FEATURES[3].index("kOff"),)}
# mfv 3: the wait head's weights on the option features (near, lanes, kOff) stay 0: the wait is the situation's, not the
# option's (q131 D review G4; Model.choose takes the default's W for every candidate, so the default's own W must not
# depend on its option either)
OPTION_INPUTS = tuple(MODEL_FEATURES[3].index(name) for name in OPTION_NAMES)
# mfv 3 only (mfv 1 / 2 keep their fits byte-identical): L2 on every weight except the bias, per unit of the mean loss.
# Mild on purpose: the option rows are few and the standardised inputs are correlated.
L2_MFV3 = 0.01
SIDES = {"far": "oncoming", "near": "near", "lanes": "lanes"}
GO_TIE = 1e-9  # a candidate must beat the default's cost by more than this
Example = tuple[Vector, float, float]


@dataclass(frozen=True)
class Head:
    kind: str
    b: float
    w: tuple = ()
    v: Vector = ()
    c: Vector = ()

    def raw(self, z: Vector) -> float:
        if self.kind == "lin":
            return self.b + sum(map(mul, self.w, z))
        if self.kind == "mlp":
            return self.b + sum(v * math.tanh(c + sum(map(mul, w, z))) for v, c, w in zip(self.v, self.c, self.w))
        return self.b

    def table(self) -> dict:
        fields = {"kind": self.kind, "b": self.b}
        if self.kind == "lin":
            fields["w"] = self.w
        elif self.kind == "mlp":
            fields.update(v=self.v, c=self.c, w=self.w)
        return fields


def sigmoid(raw: float) -> float:
    return 1.0 / (1.0 + math.exp(-max(-30.0, min(30.0, raw))))


def log_wait(raw: float) -> float:
    return max(0.0, min(5.0, raw))


def prediction(name: str, raw: float) -> float:
    return math.exp(log_wait(raw)) - 1.0 if name == "wait" else sigmoid(raw)


@dataclass(frozen=True)
class Verdict:
    crash: float
    near: float
    done: float
    wait: float
    # set by Model.choose: the default candidate's W, shared by every candidate (the wait is the situation's)
    shared_w: float | None = None

    @property
    def W(self) -> float:
        return 0.5 * self.wait if self.shared_w is None else self.shared_w

    @property
    def go_cost(self) -> float:
        return 30 * self.crash + 5 * self.near + (1 - self.done) * (3 + self.W)

    @property
    def go(self) -> bool:
        return self.go_cost < self.W


@dataclass(frozen=True)
class Model:
    scaling: Scaling
    heads: dict[str, Head]
    mfv: int = 1

    def predict(self, x: Raw) -> Verdict | None:
        f = derive(x, self.mfv)
        return None if f is None else self.predict_standardised(self.scaling.transform(f))

    def predict_standardised(self, z: Vector) -> Verdict:
        return Verdict(*(prediction(name, self.heads[name].raw(z)) for name in HEADS))

    def choose(self, cands: list[dict]) -> tuple[int | None, list[Verdict | None]]:
        """The Lua ``M.choose`` for an mfv 3 model: the index of the going candidate with the lowest go cost.

        ``cands`` = [{"x": raw decision x of that candidate's plan, "side": "far" | "near" | "lanes", "k": None |
        number}], cands[0] = the default. Each is judged on a copy of x with mode (far = oncoming) and k. The wait
        cost W is the situation's, not the option's: every candidate's go cost and go use the default's W (the wait
        head sees the pre-choice situation), and the returned verdicts carry it (``shared_w``). A default without a
        verdict gives no choice. Returns (index, verdicts), 0-based here (the Lua index is this + 1): the default
        unless another is lower by more than 1e-9 (ties to the default; a default that does not go yields to the
        first going candidate), None when none goes.
        """
        if self.mfv != 3:
            raise ValueError("choose needs an mfv 3 model")
        verdicts: list[Verdict | None] = []
        for cand in cands:
            x = {key: value for key, value in cand["x"].items() if key not in ("mode", "k")}
            x["mode"] = SIDES[cand["side"]]
            if cand.get("k") is not None:
                x["k"] = cand["k"]
            verdicts.append(self.predict(x))
        if not verdicts or verdicts[0] is None:
            return None, verdicts
        shared = verdicts[0].W
        verdicts = [None if v is None else replace(v, shared_w=shared) for v in verdicts]
        best = None
        for i, verdict in enumerate(verdicts):
            if verdict is not None and verdict.go and (best is None or verdict.go_cost < verdicts[best].go_cost - GO_TIE):
                best = i
        return best, verdicts

    def lua(self, drive: bool = False) -> str:
        """The weights file; with drive the car acts on the verdicts (the id names the weights, not this)."""
        table = {"format": 1, "mfv": self.mfv, "mean": self.scaling.mean, "sd": self.scaling.sd,
                 "lo": self.scaling.lo, "hi": self.scaling.hi}
        heads = {name: self.heads[name].table() for name in HEADS}
        model_id = hashlib.sha256(_lua({**table, "heads": heads}).encode()).hexdigest()[:12]
        table = {"format": 1, "mfv": self.mfv, "id": model_id,
                 **{key: table[key] for key in ("mean", "sd", "lo", "hi")}}
        lines = ["return {"]
        lines.extend(f"  {key} = {_lua(value)}," for key, value in table.items())
        if drive:
            lines.append("  drive = true,")
        lines.append("  heads = {")
        lines.extend(f"    {name} = {_lua(head)}," for name, head in heads.items())
        lines.extend(("  },", "  check = {"))
        checks = CHECK_INPUTS_V3 if self.mfv == 3 else [
            {**x, **CHECK_ABILITIES[i]} if self.mfv == 2 else x for i, x in enumerate(CHECK_INPUTS)]
        for x in checks:
            verdict = self.predict(x)
            check = {"x": x, **{name: getattr(verdict, name) for name in HEADS}, "go": verdict.go}
            lines.append(f"    {_lua(check)},")
        lines.extend(("  },", "}", ""))
        return "\n".join(lines)


# Fixed probes exercise optional absence, denominator floors and feature caps.
CHECK_INPUTS = (
    {"v": 23, "vL": 15, "tPass": 6, "ids": 2, "hw": 3.4, "sight": 220, "needSpawn": 160, "need": 140, "gapMode": 1},
    {"v": 3, "vL": 2, "tPass": 11, "sight": 2, "needSpawn": 0},
    {"v": 32, "vL": 20, "tPass": 25, "ids": 8, "hw": 12, "sight": 760, "needSpawn": 180, "need": 1, "gapMode": 0},
    {"v": 29, "vL": 18, "tPass": 4, "ids": 1, "hw": 3, "sight": 50, "needSpawn": 175, "need": 145, "gapMode": 0},
    {"v": 32, "vL": 10, "tPass": 9, "ids": 1, "hw": 3.2, "sight": 576, "needSpawn": 90, "need": 130, "gapMode": 0},
)
CHECK_ABILITIES = (
    {"aAcc": 4.2, "aBrk": 7.8, "aLat": 8.3},
    {},
    {"aAcc": 7.5, "aBrk": 12, "aLat": 10},
    {"aAcc": 2.4, "aBrk": 4.1, "aLat": 3.8},
    {"aAcc": 5, "aBrk": 9, "aLat": 10},
)


# mfv 3: the five probes with their abilities (oncoming, k nil), then the option: k 1.0 / 0.8 / 0.6 (also with an explicit
# mode, and in a sight-held case), near with a sight that must be ignored and a stray k, near and lanes with only the
# required inputs
_BASE_V3 = [{**x, **CHECK_ABILITIES[i]} for i, x in enumerate(CHECK_INPUTS)]
CHECK_INPUTS_V3 = (
    *_BASE_V3,
    {**_BASE_V3[0], "mode": "oncoming", "k": 1.0},
    {**_BASE_V3[0], "mode": "oncoming", "k": 0.8},
    {**_BASE_V3[0], "mode": "oncoming", "k": 0.6},
    {**_BASE_V3[3], "k": 0.6},
    {**_BASE_V3[3], "mode": "oncoming", "k": 0.8},
    {**_BASE_V3[0], "mode": "near", "k": 0.8},
    {"v": 14, "vL": 6, "tPass": 7, "mode": "near"},
    {**_BASE_V3[2], "mode": "lanes"},
    {"v": 26, "vL": 12, "tPass": 5, "ids": 2, "gapMode": 1, "mode": "lanes", "aAcc": 3.5, "aBrk": 6, "aLat": 7},
)


def _lua(value: object) -> str:
    if isinstance(value, dict):
        return "{" + ", ".join(f"{key} = {_lua(item)}" for key, item in value.items()) + "}"
    if isinstance(value, tuple):
        return "{" + ", ".join(map(_lua, value)) + "}"
    if isinstance(value, str):
        return json.dumps(value)
    if isinstance(value, bool):
        return "true" if value else "false"
    return "%.17g" % value


def fit_head(name: str, kind: str, examples: list[Example], seed: int = 96, *, mfv: int = 1) -> Head:
    """Targets are probabilities' binary labels, or log1p(seconds) for wait."""
    if kind == "mlp" and name in ("crash", "near"):
        raise ValueError(f"{name} cannot use an MLP")
    total = math.fsum(weight for _, _, weight in examples)
    positive = math.fsum(y * weight for _, y, weight in examples)
    if name == "wait":
        bias = positive / total if total else 0.0
    else:
        bias = math.log((positive + 1.0) / (total - positive + 1.0))
    if kind == "const":
        return Head(kind, bias)

    inputs = len(MODEL_FEATURES[mfv])
    rng = random.Random(seed)
    width = 8 if kind == "mlp" else 0
    units = tuple(range(1, 1 + width * (inputs + 2), inputs + 2))
    if units:
        # Each hidden unit stores its output weight, bias and input weights contiguously.
        parameters = [bias] + [rng.uniform(-0.4, 0.4) for _ in range(width * (inputs + 2))]
    else:
        parameters = [bias] + [0.0] * inputs
    zero = []
    if mfv == 3 and name == "wait":
        zero = [j + 2 + i for j in units for i in OPTION_INPUTS] if units else [1 + i for i in OPTION_INPUTS]
        for i in zero:
            parameters[i] = 0.0
    project = [1 + i for i in NONPOSITIVE] if name in ("crash", "near") else []
    floor = [1 + i for i in NONNEGATIVE.get(mfv, ())] if name in ("crash", "near") else []
    l2 = L2_MFV3 if mfv == 3 else 0.0
    size = len(parameters)
    first, second = [0.0] * size, [0.0] * size
    order = list(range(len(examples)))
    step = 0
    average_weight = total / len(examples) if examples else 1.0
    for _ in range(24):
        rng.shuffle(order)
        for offset in range(0, len(order), 64):
            gradient = [0.0] * size
            batch = order[offset:offset + 64]
            linear = parameters[1:]
            for index in batch:
                z, y, weight = examples[index]
                if units:
                    activations = [math.tanh(parameters[j + 1] + sum(map(mul, parameters[j + 2:j + 2 + inputs], z)))
                                   for j in units]
                    raw = parameters[0] + sum(parameters[j] * act for j, act in zip(units, activations))
                else:
                    raw = parameters[0] + sum(map(mul, linear, z))
                # Optimise on the log scale for wait. The serving clamp is applied to predictions.
                delta = weight * ((raw if name == "wait" else sigmoid(raw)) - y)
                gradient[0] += delta
                if units:
                    for j, act in zip(units, activations):
                        gradient[j] += delta * act
                        hidden_delta = delta * parameters[j] * (1.0 - act * act)
                        gradient[j + 1] += hidden_delta
                        for i, value in enumerate(z, j + 2):
                            gradient[i] += hidden_delta * value
                else:
                    for i, value in enumerate(z, 1):
                        gradient[i] += delta * value
            step += 1
            rate = 0.02 * math.sqrt(1 - 0.999 ** step) / (1 - 0.9 ** step)
            weight_sum = len(batch) * average_weight
            for i, grad in enumerate(gradient):
                grad /= weight_sum
                if l2 and i:
                    grad += l2 * parameters[i]
                first[i] = 0.9 * first[i] + 0.1 * grad
                second[i] = 0.999 * second[i] + 0.001 * grad * grad
                parameters[i] -= rate * first[i] / (math.sqrt(second[i]) + 1e-8)
            for i in project:
                parameters[i] = min(0.0, parameters[i])
            for i in floor:
                parameters[i] = max(0.0, parameters[i])
            for i in zero:
                parameters[i] = 0.0
    if units:
        return Head(kind, parameters[0], tuple(tuple(parameters[j + 2:j + 2 + inputs]) for j in units),
                    tuple(parameters[j] for j in units), tuple(parameters[j + 1] for j in units))
    return Head(kind, parameters[0], tuple(parameters[1:]))
