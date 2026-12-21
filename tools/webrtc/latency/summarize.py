#!/usr/bin/env python3
"""Rebuild latency/results/injection_summary.json from the raw runs.

Reads results/raw/<name>.json (viewer) and <name>.summary.json (probe) for
the stepped runs and the single-injection runs, and writes the machine
readable summary used by README.md and tickets 20/21.

Stepped runs with the settle filter (settle_ms=5000) supersede the earlier
unfiltered ones: a jitter-buffer flush after an inject switch can keep the
old delay on screen for a few seconds, which contaminated the 50 ms bucket.
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
RAW = os.path.join(HERE, "results", "raw")
OUT = os.path.join(HERE, "results", "injection_summary.json")

STEPPED = [
    # settle-filtered runs (settle_ms=5000): the acceptance evidence
    ("sched2", True), ("sched2_rev", True), ("sched2_60", True),
    # pre-settle runs kept for the record; not used for acceptance
    ("sched", False), ("sched_rev", False), ("sched60", False),
]
SINGLE = ["inj0", "inj0b", "inj50", "inj50b", "inj100", "inj100b",
          "fps60_inj0", "fps60_inj50", "fps60_inj100"]


def num(v):
    return round(v, 3) if isinstance(v, (int, float)) else v


def load(name, suffix):
    with open(os.path.join(RAW, name + suffix), encoding="utf-8") as fh:
        return json.load(fh)


def stepped(name, settled):
    view = load(name, ".json")
    probe = load(name, ".summary.json")
    groups = view.get("e2e_by_inject", {})
    keys = sorted(groups, key=float)
    base = groups[keys[0]]
    steps = []
    for k in keys:
        g = groups[k]
        step = {"inject_ms": int(float(k)), "n": g["n"],
                "mean_e2e_ms": num(g["mean"]), "p50_e2e_ms": num(g["p50"]),
                "p95_e2e_ms": num(g["p95"])}
        if float(k) != 0:
            step["delta_vs_0_ms"] = num(g["mean"] - base["mean"])
            step["error_ms"] = num(g["mean"] - base["mean"] - float(k))
            step["median_error_ms"] = num(g["p50"] - base["p50"] - float(k))
        steps.append(step)
    inject_actual = []
    for seg in probe.get("schedule", []):
        if seg["inject_ms"] and seg.get("inject_actual_us"):
            inject_actual.append({"inject_ms": seg["inject_ms"],
                                  "p50_us": seg["inject_actual_us"]["p50"],
                                  "mean_us": num(seg["inject_actual_us"]["mean"]),
                                  "max_us": seg["inject_actual_us"]["max"]})
    out = {"name": name, "fps": probe["fps"],
           "schedule_cli": probe.get("schedule_spec"),
           "settle_ms": view.get("settle_ms"),
           "settled": settled,
           "offset_uncertainty_ms": num(view.get("offset_uncertainty_ms", 0.0)),
           "e2e_samples": view["e2e_ms"]["n"],
           "steps": steps,
           "inject_actual": inject_actual,
           "encode_p50_us": probe["encode_us"]["p50"],
           "instrumentation_p50_us": probe["instrumentation_us"]["p50"],
           "instrumentation_p95_us": probe["instrumentation_us"]["p95"]}
    return out


def single(name):
    view = load(name, ".json")
    probe = load(name, ".summary.json")
    return {"name": name, "fps": probe["fps"], "inject_ms": probe["inject_ms"],
            "e2e_mean_ms": num(view["e2e_ms"]["mean"]),
            "e2e_p50_ms": num(view["e2e_ms"]["p50"]),
            "e2e_p95_ms": num(view["e2e_ms"]["p95"]),
            "n": view["e2e_ms"]["n"],
            "capture_to_send_p50_us": probe["capture_to_send_us"]["p50"],
            "inject_actual_p50_us": (probe["inject_actual_us"].get("p50")
                                     if probe["inject_actual_us"]["n"] else None),
            "offset_uncertainty_ms": num(view["offset_uncertainty_ms"]),
            "align_ms": num(view["align_ms"]["p50"]),
            "delta_p_ms": num(view["delta_p_ms"]["p50"]),
            "delta_v_local_ms": num(view["delta_v_local_ms"]["p50"])}


def main():
    summary = {
        "schema": "latency-injection-summary-v1",
        "board": "LubanCat-5 (RK3588, 8 cores: CPU0-3 A55 @1.8 GHz / CPU4-7 A76 @2.304 GHz, Ubuntu 24.04.5, Chromium 151 headless)",
        "probe": "latency_probe.cpp (libdatachannel 0.24.1, libx264 6.1.6 from /home/cat/local)",
        "viewer": "web/viewer.html (requestVideoFrameCallback + av-control ping/pong clock offset)",
        "method": "Stepped runs switch the send delay inside one process, so all levels share one clock-offset estimate and one frame cadence. The viewer groups e2e by the inj field carried on frame_time and drops samples within settle_ms of a switch, because a jitter-buffer flush can keep the previous delay on screen for a few seconds.",
        "acceptance_ms": 10,
        "stepped_runs": [stepped(n, s) for n, s in STEPPED],
        "single_injection_runs": [single(n) for n in SINGLE],
    }
    with open(OUT, "w", encoding="utf-8") as fh:
        json.dump(summary, fh, indent=1, ensure_ascii=False)
        fh.write("\n")
    settled = [r for r in summary["stepped_runs"] if r["settled"]]
    print(f"wrote {OUT}: {len(settled)} settled stepped runs, "
          f"{len(summary['single_injection_runs'])} single runs")
    for r in settled:
        errs = [f"{s['inject_ms']}ms {s['error_ms']:+.3f}" for s in r["steps"] if "error_ms" in s]
        print(" ", r["name"], f"fps={r['fps']}", " ".join(errs))


if __name__ == "__main__":
    main()
