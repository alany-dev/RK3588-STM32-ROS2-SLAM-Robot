#!/usr/bin/env python3
"""Deterministic checks for the 240 fps physical-reference analyzer."""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from physical_compare import analyze_observations


def observations(count, physical_frames, error_ms, **extra):
    items = []
    for index in range(count):
        items.append({
            "led_event_frame": 100 + index,
            "display_event_frame": 100 + index + physical_frames,
            "estimated_e2e_ms": physical_frames * (1000.0 / 240.0) + error_ms,
            **extra,
        })
    return items


class PhysicalCompareTest(unittest.TestCase):
    def test_thirty_observations_within_one_frame_pass(self):
        result = analyze_observations(observations(30, 24, 3.0), 240.0)
        self.assertEqual(result["n"], 30)
        self.assertAlmostEqual(result["frame_period_ms"], 1000.0 / 240.0, places=9)
        self.assertAlmostEqual(result["error_median_ms"], 3.0, places=9)
        self.assertAlmostEqual(result["error_iqr_ms"], 0.0, places=9)
        self.assertTrue(result["within_one_frame"])
        self.assertTrue(result["passed"])
        self.assertTrue(result["within_ticket_doc_gate"])

    def test_more_than_one_frame_error_fails(self):
        result = analyze_observations(observations(30, 24, 4.5), 240.0)
        self.assertGreater(result["error_median_ms"], result["frame_period_ms"])
        self.assertFalse(result["within_one_frame"])
        self.assertFalse(result["passed"])

    def test_fewer_than_thirty_observations_do_not_pass(self):
        result = analyze_observations(observations(29, 24, 0.0), 240.0)
        self.assertFalse(result["passed"])
        self.assertTrue(result["within_one_frame"])

    def test_exposure_and_scan_corrections_shift_physical_latency(self):
        plain = analyze_observations(observations(30, 24, 0.0), 240.0)
        corrected = analyze_observations(
            observations(30, 24, 0.0, display_offset_ms=2.0, led_offset_ms=0.5), 240.0)
        self.assertAlmostEqual(
            corrected["physical_median_ms"] - plain["physical_median_ms"], 1.5, places=9)
        self.assertAlmostEqual(corrected["error_median_ms"], -1.5, places=9)

    def test_invalid_inputs_are_rejected(self):
        with self.assertRaises(ValueError):
            analyze_observations([{"led_event_frame": 2, "display_event_frame": 1,
                                   "estimated_e2e_ms": 100}], 240.0)
        with self.assertRaises(ValueError):
            analyze_observations([{"led_event_frame": 1, "display_event_frame": 2}], 240.0)
        with self.assertRaises(ValueError):
            analyze_observations([], 0)
        self.assertFalse(analyze_observations([], 240.0)["passed"])


if __name__ == "__main__":
    unittest.main()
