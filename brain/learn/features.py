"""Decode pass rows and derive the serving features for each model version."""

from __future__ import annotations

import math
from dataclasses import dataclass

from brain.acceptance.log import _opt_num as number
from brain.dataset.schema import FEATURES, PASS_ABILITIES

NAMES = ("v", "vL", "dv", "tPass", "ids", "hw", "sightT", "rSpawn", "rNeed", "gapMode")
# mfv 3 adds the pass's option: the mode flags and kOff (1 - k, the soft sight boldness asked on the oncoming side)
OPTION_NAMES = ("near", "lanes", "kOff")
MODEL_FEATURES = {1: NAMES, 2: NAMES + PASS_ABILITIES, 3: NAMES + PASS_ABILITIES + OPTION_NAMES}
MODES = ("oncoming", "near", "lanes")
K_UNKNOWN = "unknown"  # a hand row's k: never fed to a knob effect (kOff None, standardised 0)
RAW_NAMES = FEATURES[("pass", 1)]
Raw = dict[str, float | str]
Features = tuple[float | None, ...]
Vector = tuple[float, ...]


def raw_input(x: object, fv: int = 1) -> Raw:
    """Read the builder's ordered vector or a raw feature dictionary."""
    names = FEATURES.get(("pass", fv), ())
    if isinstance(x, (list, tuple)):
        x = dict(zip(names, x))
    if not isinstance(x, dict):
        return {}
    raw: Raw = {name: value for name in names if (value := number(x.get(name))) is not None}
    if isinstance(mode := x.get("mode"), str):
        raw["mode"] = mode
    if (k := number(x.get("k"))) is not None:
        raw["k"] = k
    return raw


def row_input(row: dict, mfv: int = 1) -> Raw:
    """The raw model input of a training row.

    mfv 1 / 2 read the row's x as always. mfv 3 adds what the row logged beside x: the mode (the side of
    ``opt``: far = oncoming) and k (``opt.k``, nil = today's path; before ``opt`` the old continuous
    ``explore.k``, else 0.6 when the champion went; a hand row's k is unknown).
    """
    raw = raw_input(row.get("x"), row.get("fv", 1))
    if mfv < 3:
        return raw
    raw.pop("k", None)  # a k the row's x happens to carry is not the pass's: the sources below decide
    opt = row.get("opt") if isinstance(row.get("opt"), dict) else None
    if opt is not None and opt.get("side") in ("far", "near", "lanes"):
        raw["mode"] = "oncoming" if opt["side"] == "far" else opt["side"]
    if row.get("source") in ("hand_pass", "hand_skip"):
        raw["k"] = K_UNKNOWN
        return raw
    if opt is not None:
        k = number(opt.get("k"))
    elif isinstance(explore := row.get("explore"), dict):
        k = number(explore.get("k"))
    else:
        k = 0.6 if row.get("pm") == "go" else None
    if k is not None:
        raw["k"] = k
    return raw


def derive(x: Raw, mfv: int = 1) -> Features | None:
    mode = x.get("mode")
    if mfv < 3 and mode in ("near", "lanes"):
        return None
    if mfv >= 3 and mode is not None and mode not in MODES:
        return None
    # near / lanes (mfv 3 only): the sight terms are None (standardised 0), the mode is a feature
    sighted = mfv < 3 or mode not in ("near", "lanes")
    v, lead, duration = (number(x.get(k)) for k in ("v", "vL", "tPass"))
    sight, spawn = (number(x.get(k)) for k in ("sight", "needSpawn"))
    if v is None or lead is None or duration is None or (sighted and (sight is None or spawn is None)):
        return None
    ids, hw, need, gap = (number(x.get(k)) for k in ("ids", "hw", "need", "gapMode"))
    base = (v, lead, v - lead, min(duration, 20), None if ids is None else min(ids, 6),
            None if hw is None else min(hw, 10),
            min(sight / max(v, 5), 20) if sighted else None,
            min(sight / max(spawn, 1), 3) if sighted else None,
            None if need is None or not sighted else min(sight / max(need, 1), 3), gap)
    abilities = tuple(number(x.get(name)) for name in PASS_ABILITIES)
    if mfv < 3:
        return base + (abilities if mfv == 2 else ())
    k = x.get("k")
    if k == K_UNKNOWN:
        k_off = None
    elif mode in ("near", "lanes"):
        k_off = 0.0
    else:
        k = number(k)
        k_off = 1.0 - k if k is not None and 0 < k <= 1 else 0.0
    return base + abilities + (float(mode == "near"), float(mode == "lanes"), k_off)


@dataclass(frozen=True)
class Scaling:
    mean: Vector
    sd: Vector
    lo: Vector
    hi: Vector

    def transform(self, features: Features) -> Vector:
        return tuple(0.0 if f is None else max(-4.0, min(4.0, max(lo, min(hi, (f - mean) / sd))))
                     for f, mean, sd, lo, hi in zip(features, self.mean, self.sd, self.lo, self.hi))

    def with_prefix(self, other: Scaling) -> Scaling:
        """This scaling with the first inputs taken from ``other`` (a model whose heads are kept)."""
        n = len(other.mean)
        return Scaling(*(tuple(theirs) + tuple(mine[n:]) for theirs, mine in
                         zip((other.mean, other.sd, other.lo, other.hi), (self.mean, self.sd, self.lo, self.hi))))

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
