"""Decode pass rows and derive the serving features for each model version."""

from __future__ import annotations

import math
from dataclasses import dataclass

from brain.acceptance.log import _opt_num as number
from brain.dataset.schema import FEATURES, PASS_ABILITIES

NAMES = ("v", "vL", "dv", "tPass", "ids", "hw", "sightT", "rSpawn", "rNeed", "gapMode")
MODEL_FEATURES = {1: NAMES, 2: NAMES + PASS_ABILITIES}
RAW_NAMES = FEATURES[("pass", 1)]
Raw = dict[str, float]
Features = tuple[float | None, ...]
Vector = tuple[float, ...]


def raw_input(x: object, fv: int = 1) -> Raw:
    """Read the builder's ordered vector or a raw feature dictionary."""
    names = FEATURES.get(("pass", fv), ())
    if isinstance(x, (list, tuple)):
        x = dict(zip(names, x))
    if not isinstance(x, dict):
        return {}
    return {name: value for name in names if (value := number(x.get(name))) is not None}


def derive(x: Raw, mfv: int = 1) -> Features | None:
    v, lead, duration, sight, spawn = (number(x.get(k)) for k in ("v", "vL", "tPass", "sight", "needSpawn"))
    if v is None or lead is None or duration is None or sight is None or spawn is None:
        return None
    ids, hw, need, gap = (number(x.get(k)) for k in ("ids", "hw", "need", "gapMode"))
    base = (v, lead, v - lead, min(duration, 20), None if ids is None else min(ids, 6),
            None if hw is None else min(hw, 10), min(sight / max(v, 5), 20),
            min(sight / max(spawn, 1), 3), None if need is None else min(sight / max(need, 1), 3), gap)
    return base + tuple(number(x.get(name)) for name in MODEL_FEATURES[mfv][len(NAMES):])


@dataclass(frozen=True)
class Scaling:
    mean: Vector
    sd: Vector
    lo: Vector
    hi: Vector

    def transform(self, features: Features) -> Vector:
        return tuple(0.0 if f is None else max(-4.0, min(4.0, max(lo, min(hi, (f - mean) / sd))))
                     for f, mean, sd, lo, hi in zip(features, self.mean, self.sd, self.lo, self.hi))

    @classmethod
    def fit(cls, examples: list[tuple[Features, float]], mfv: int = 1) -> Scaling:
        mean, sd, lo, hi = [], [], [], []
        for i in range(len(MODEL_FEATURES[mfv])):
            present = [(value, weight) for f, weight in examples if (value := f[i]) is not None]
            low = min((value for value, _ in present), default=0.0)
            high = max((value for value, _ in present), default=0.0)
            total = math.fsum(weight for _, weight in present)
            center = low if low == high else math.fsum(f * weight for f, weight in present) / total
            variance = math.fsum(weight * (f - center) ** 2 for f, weight in present) / total if total else 0.0
            spread = math.sqrt(variance) or 1.0
            mean.append(center)
            sd.append(spread)
            lo.append((low - center) / spread)
            hi.append((high - center) / spread)
        return cls(tuple(mean), tuple(sd), tuple(lo), tuple(hi))
