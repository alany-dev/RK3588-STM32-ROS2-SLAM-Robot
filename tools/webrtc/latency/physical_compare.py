#!/usr/bin/env python3
"""Analyze 240 fps physical-reference observations (ticket 21).

Each observation pairs an external high-speed-camera frame where the robot's
visual event first appears (led_event_frame) with the frame where the matching
browser-displayed event first appears (display_event_frame), plus the e2e
estimate produced by the production measurement chain (estimated_e2e_ms).

    physical_ms = (display_event_frame - led_event_frame) * 1000 / fps
                  + display_offset_ms - led_offset_ms
    error_ms    = estimated_e2e_ms - physical_ms

display_offset_ms / led_offset_ms are optional explicit corrections for the
exposure midpoint, rolling-shutter row readout and display scan-out (positive
means the physical event happened later inside that camera frame).  They are
per-observation inputs because the correct values depend on the camera and
display hardware; the analyzer does not invent them.

The 240 fps frame period is 4.1667 ms.  Two independently quantized events
bound the raw measurement to ±1 frame; the ticket's acceptance requires N>=30
physical observations with |median error| <= 1 frame, and the baseline doc also
checks |median| <= 10 ms and IQR <= 5 ms.  Both are reported.
"""

import argparse
import json
import math
import statistics
import sys


def percentile(sorted_values, fraction):
    if not sorted_values:
        return 0.0
    index = max(1, math.ceil(fraction * len(sorted_values)))
    return sorted_values[min(index, len(sorted_values)) - 1]


def analyze_observations(observations, fps=240.0):
    if not math.isfinite(fps) or fps <= 0:
        raise ValueError("fps must be a positive finite number")
    period_ms = 1000.0 / fps
    physical = []
    estimated = []
    errors = []
    for index, observation in enumerate(observations or []):
        if not isinstance(observation, dict):
            raise ValueError(f"observation {index} must be an object")
        try:
            led_frame = float(observation["led_event_frame"])
            display_frame = float(observation["display_event_frame"])
            estimate_ms = float(observation["estimated_e2e_ms"])
            led_offset_ms = float(observation.get("led_offset_ms", 0.0))
            display_offset_ms = float(observation.get("display_offset_ms", 0.0))
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f"observation {index} is missing a numeric field: {error}")
        values = (led_frame, display_frame, estimate_ms, led_offset_ms, display_offset_ms)
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f"observation {index} contains a non-finite value")
        if display_frame < led_frame:
            raise ValueError(f"observation {index} has display before LED event")
        physical_ms = (
            (display_frame - led_frame) * period_ms
            + display_offset_ms - led_offset_ms
        )
        physical.append(physical_ms)
        estimated.append(estimate_ms)
        errors.append(estimate_ms - physical_ms)
    n = len(errors)
    if n == 0:
        return {
            "schema": "latency-physical-compare-v1",
            "fps": fps,
            "frame_period_ms": period_ms,
            "n": 0,
            "passed": False,
            "reason": "no_observations",
        }
    sorted_errors = sorted(errors)
    median_error = statistics.median(errors)
    q1 = percentile(sorted_errors, 0.25)
    q3 = percentile(sorted_errors, 0.75)
    iqr = q3 - q1
    within_one_frame = abs(median_error) <= period_ms + 1e-9
    doc_gate = n >= 30 and abs(median_error) <= 10.0 + 1e-9 and iqr <= 5.0 + 1e-9
    return {
        "schema": "latency-physical-compare-v1",
        "fps": fps,
        "frame_period_ms": period_ms,
        "n": n,
        "physical_median_ms": statistics.median(physical),
        "estimated_median_ms": statistics.median(estimated),
        "error_median_ms": median_error,
        "error_mean_ms": statistics.mean(errors),
        "error_min_ms": min(errors),
        "error_max_ms": max(errors),
        "max_abs_error_ms": max(abs(value) for value in errors),
        "error_iqr_ms": iqr,
        "error_half_iqr_ms": iqr / 2.0,
        "within_one_frame": within_one_frame,
        "within_ticket_doc_gate": doc_gate,
        "passed": bool(n >= 30 and within_one_frame),
        "notes": (
            "passed requires N>=30 and |median error| <= 1 frame; "
            "within_ticket_doc_gate also requires |median| <= 10 ms and IQR <= 5 ms"
        ),
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="JSON file with {fps, observations:[...]} or an observations array")
    parser.add_argument("--out", help="optional output JSON path")
    args = parser.parse_args(argv)
    with open(args.input, "r", encoding="utf-8") as handle:
        payload = json.load(handle)
    if isinstance(payload, list):
        observations = payload
        fps = 240.0
    else:
        observations = payload.get("observations", [])
        fps = float(payload.get("fps", 240.0))
    result = analyze_observations(observations, fps)
    text = json.dumps(result, ensure_ascii=False, indent=2)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
    print(text)
    return 0 if result.get("passed") else 1


if __name__ == "__main__":
    sys.exit(main())
