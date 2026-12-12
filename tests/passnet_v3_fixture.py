"""The mfv 3 fixtures of the Lua tests (docs/briefs/q131_D1b_passnet_mfv3.md), written by Python's own code.

Regenerate after a change of the export or of choose, from the repository root:
    python3 -m tests.passnet_v3_fixture
tests/lua/fixtures/passnet_v3_golden.lua is a fitted model's export (its check vectors pin the features and the
heads); passnet_v3_choose.lua holds the choose cases with Python's answers (index 1-based, nil = none goes) on that
model and on hand-made ones (tie, 1e-9 margin, a default that does not go, nothing goes).
"""

from __future__ import annotations

import math
from pathlib import Path

from brain.learn.features import Scaling, derive
from brain.learn.model import Head, Model
from tests.test_learn_mfv3 import SIGHTED, WIDE, hand_model

FIXTURES = Path(__file__).with_name("lua") / "fixtures"
GOLDEN = FIXTURES / "passnet_v3_golden.lua"
CHOOSE = FIXTURES / "passnet_v3_choose.lua"
BARE = {"v": 14, "vL": 6, "tPass": 7}
FAR_ONLY = {"v": 26, "vL": 12, "tPass": 5, "need": 70, "ids": 2, "gapMode": 1, "aAcc": 3.5, "aBrk": 6, "aLat": 7}


def golden_model() -> Model:
    """A model whose scaling is fitted on fixed rows: oncoming with k nil / 1 / 0.8 / 0.6, near and lanes, varied speeds."""
    points = []
    for i in range(24):
        x = SIGHTED | {"v": 18 + i % 7, "vL": 8 + i % 4, "tPass": 4 + i % 5, "sight": 60 + 13 * i}
        if i % 6 == 1:
            x = {**x, "mode": "oncoming", "k": 0.8}
        elif i % 6 == 2:
            x = {**x, "mode": "oncoming", "k": 0.6}
        elif i % 6 == 3:
            x = {**x, "mode": "near", "need": None}
        elif i % 6 == 4:
            x = {**x, "mode": "lanes", "need": None}
        points.append((derive(x, 3), 1.0))
    scaling = Scaling.fit(points, 3)
    # heads set by hand on the fitted scaling, so that the cases mix going and waiting candidates
    crash_w = (0.1, -0.05, 0.1, 0.15, 0.0, 0.0, -0.2, -0.1, -0.05, 0.0, 0.05, -0.05, 0.1, 0.3, 0.2, 0.6)
    near_w = (0.0, 0.0, 0.05, 0.1, 0.0, 0.0, -0.1, -0.05, 0.0, 0.0, 0.0, 0.0, 0.0, 0.1, 0.1, 0.4)
    mlp_w = tuple(tuple(((i + 3 * j) % 7 - 3) / 10 for i in range(16)) for j in range(3))
    heads = {"crash": Head("lin", -3.2, crash_w), "near": Head("lin", -2.4, near_w),
             "done": Head("mlp", 1.6, mlp_w, (0.9, -0.4, 0.5), (0.1, -0.2, 0.0)),
             "wait": Head("lin", 2.0, tuple(0.05 * (i % 3) for i in range(16)))}
    return Model(scaling, heads, 3)


def cands(*specs: tuple[dict, str, float | None]) -> list[dict]:
    return [{"x": x, "side": side, "k": k} for x, side, k in specs]


def hand_models() -> dict[str, Model]:
    flag = (0.0,) * 13
    return {
        "tie": hand_model(crash=Head("lin", -8, flag + (1e-10, 0.0, 0.0))),
        "nearBetter": hand_model(crash=Head("lin", -8, flag + (-1.0, 0.0, 0.0))),
        "boldCheaper": hand_model(crash=Head("lin", -6, (0.0,) * 15 + (-4.0,))),
        "nearOnly": hand_model(crash=Head("lin", 2, flag + (-10.0, 0.0, 0.0)), wait=Head("const", math.log(4))),
        "stop": hand_model(wait=Head("const", 0.0)),
        # the k candidates would be cheaper on their own (lower) wait; with the default's W they tie and the default stays
        "waitOwn": hand_model(wait=Head("lin", math.log(11), (0.0,) * 15 + (-4.0,))),
    }


def cases() -> list[tuple[str, list[dict]]]:
    far = (SIGHTED, "far", None)
    return [
        ("golden", cands(far, (SIGHTED, "far", 0.8), (SIGHTED, "far", 0.6))),
        ("golden", cands(far, (SIGHTED, "near", None), (SIGHTED, "lanes", None))),
        ("golden", cands((SIGHTED, "near", None), far, (BARE, "lanes", None))),
        ("golden", cands((BARE, "far", None), (BARE, "near", None), (BARE, "lanes", None))),
        ("golden", cands((FAR_ONLY, "near", 0.6), (FAR_ONLY, "lanes", None), (SIGHTED | {"mode": "near", "k": 0.1}, "far", 0.6))),
        ("golden", cands(far, (BARE, "far", 0.8), (SIGHTED, "near", 0.5))),
        ("golden", cands((SIGHTED, "far", 0.6), far, (SIGHTED, "far", 0.8))),
        ("tie", cands(far, far, far)),
        ("tie", cands(far, (SIGHTED, "near", None))),
        ("nearBetter", cands(far, (SIGHTED, "near", None))),
        ("boldCheaper", cands(far, (SIGHTED, "far", 0.8), (SIGHTED, "far", 0.6))),
        ("boldCheaper", cands((SIGHTED, "far", 0.6), (SIGHTED, "far", 0.8), far)),
        ("nearOnly", cands(far, (SIGHTED, "near", None))),
        ("nearOnly", cands(far, (SIGHTED, "far", 0.8))),
        ("stop", cands(far, (SIGHTED, "far", 0.8))),
        ("stop", cands((BARE, "far", None))),
        ("waitOwn", cands(far, (SIGHTED, "far", 0.8), (SIGHTED, "far", 0.6))),
        ("waitOwn", cands((BARE, "far", None), (SIGHTED, "far", 0.8))),
    ]


def lua_of(value: object) -> str:
    if value is None:
        return "nil"
    if isinstance(value, dict):
        return "{" + ", ".join(f"{k} = {lua_of(v)}" for k, v in value.items() if v is not None) + "}"
    if isinstance(value, (list, tuple)):
        return "{" + ", ".join(map(lua_of, value)) + "}"
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, str):
        return '"' + value + '"'
    return "%.17g" % value


def models() -> dict[str, Model]:
    return {"golden": golden_model()} | hand_models()


def choose_text() -> str:
    all_models = models()
    lines = ["return {", "  models = {"]
    for name, model in all_models.items():
        lines.append(f"    {name} = " + model.lua().removeprefix("return ").rstrip("\n").replace("\n", "\n    ") + ",")
    lines += ["  },", "  cases = {"]
    for name, case in cases():
        i, verdicts = all_models[name].choose(case)
        out = [{"goCost": v.go_cost, "go": v.go} if v else {} for v in verdicts]
        lines.append(f"    {{model = \"{name}\", cands = {lua_of(case)}, i = {lua_of(None if i is None else i + 1)}, "
                     f"verdicts = {lua_of(out)}}},")
    lines += ["  },", "}", ""]
    return "\n".join(lines)


if __name__ == "__main__":
    GOLDEN.write_text(golden_model().lua(), encoding="utf-8")
    CHOOSE.write_text(choose_text(), encoding="utf-8")
