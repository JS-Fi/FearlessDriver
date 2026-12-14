"""q137c: the continuous near cost of the encounter gate."""
from __future__ import annotations

import math
import unittest

from brain.learn.gate import COST_ABORT, COST_CRASH, COST_NEAR, encounter_cost, near_severity, tally

BASE = {"behind": 10.0, "crash": False, "near": False, "aborts": 0}


class NearSeverityTests(unittest.TestCase):
    def test_oncoming_time_boundaries(self) -> None:
        self.assertEqual(near_severity({"onc_min": 0.3}), 1.0)
        self.assertEqual(near_severity({"onc_min": 0.0}), 1.0)
        self.assertEqual(near_severity({"onc_min": 1.5}), 0.0)
        self.assertEqual(near_severity({"onc_min": 3.0}), 0.0)
        self.assertAlmostEqual(near_severity({"onc_min": 0.9}), 0.5)

    def test_ttc_boundaries(self) -> None:
        self.assertEqual(near_severity({"ttc_min": 0.5}), 1.0)
        self.assertEqual(near_severity({"ttc_min": 2.0}), 0.0)
        self.assertAlmostEqual(near_severity({"ttc_min": 1.25}), 0.5)

    def test_braking_boundaries(self) -> None:
        self.assertEqual(near_severity({"a_min": -8.0}), 1.0)
        self.assertEqual(near_severity({"a_min": -12.0}), 1.0)
        self.assertEqual(near_severity({"a_min": -4.0}), 0.0)
        self.assertEqual(near_severity({"a_min": -1.0}), 0.0)
        self.assertAlmostEqual(near_severity({"a_min": -6.0}), 0.5)

    def test_the_worst_surrogate_decides(self) -> None:
        row = {"onc_min": 1.5, "ttc_min": 1.25, "a_min": -7.0}
        self.assertAlmostEqual(near_severity(row), 0.75)

    def test_missing_or_invalid_fields_contribute_nothing(self) -> None:
        self.assertAlmostEqual(near_severity({"ttc_min": 1.25, "onc_min": None, "a_min": None, "near": False}), 0.5)
        self.assertEqual(near_severity({"onc_min": math.nan, "ttc_min": "x", "a_min": True, "near": False}), 0.0)

    def test_all_missing_falls_back_to_the_boolean(self) -> None:
        self.assertEqual(near_severity({"near": True}), 1.0)
        self.assertEqual(near_severity({"near": False}), 0.0)
        self.assertEqual(near_severity({}), 0.0)

    def test_surrogates_present_override_the_boolean(self) -> None:
        self.assertEqual(near_severity({"near": True, "onc_min": 2.0}), 0.0)


class EncounterCostTests(unittest.TestCase):
    def test_boolean_row_keeps_its_old_cost(self) -> None:
        self.assertEqual(encounter_cost(dict(BASE, near=True)), 10.0 + COST_NEAR)
        self.assertEqual(encounter_cost(BASE), 10.0)

    def test_a_crash_costs_the_crash_and_the_near_cost_is_not_added(self) -> None:
        row = dict(BASE, crash=True, near=True, onc_min=0.1)
        self.assertEqual(encounter_cost(row), 10.0 + COST_CRASH)

    def test_aborts_still_count(self) -> None:
        self.assertEqual(encounter_cost(dict(BASE, aborts=2, onc_min=0.3)), 10.0 + COST_NEAR + 2 * COST_ABORT)

    def test_closer_encounter_costs_more_with_the_same_time_behind(self) -> None:
        distant = dict(BASE, onc_min=1.4, ttc_min=1.9, a_min=-4.5)
        close = dict(BASE, onc_min=0.5, ttc_min=0.8, a_min=-7.0)
        self.assertLess(encounter_cost(distant), encounter_cost(close))
        self.assertLessEqual(encounter_cost(close), 10.0 + COST_NEAR)

    def test_gate_tally_sees_how_close(self) -> None:
        def cost(onc: float) -> float:
            row = dict(BASE, session="s1", arm="chall", mid="m", onc_min=onc)
            return tally([row], None, frozenset({"m"}))["s1"][1][1]

        self.assertLess(cost(1.4), cost(0.4))


if __name__ == "__main__":
    unittest.main()
