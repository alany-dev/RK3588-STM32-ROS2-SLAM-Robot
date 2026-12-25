#!/usr/bin/env python3
"""Build the RK3588 NPU roofline and 10 Hz perception budget figures.

Inputs are the per-layer profile CSVs produced by ``parse_rknn_profile.py``.
Per-layer MACs are derived from RKNN's ``MacUsage(%)`` and the nominal
single-core peak; ``RW(KB)`` is used as the memory-traffic proxy.  The
assumptions are printed in the figures and repeated in
``results/roofline/README.md``.

Usage:
  /home/yang/rknn232-venv/bin/python tools/npu/yolo26/make_roofline.py
"""

from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = Path(__file__).resolve().parent
PROFILE_DIR = ROOT / "results" / "raw" / "layer_profiles"
OUT_DIR = ROOT / "results" / "roofline"
# Models: ticket-19 finalists (n-seg FP16 640 + n-depth INT8 640x480 rect).  The
# depth layer profile (RKNN_LOG_LEVEL=4, core 0, single run) was captured on
# 2026-12-25 from models/n_depth_640x480_stretch_int8_c32_nyu.rknn; the seg
# profile is the 2026-12-23 baseline capture of yolo26n-seg-rk3588.rknn.

PEAK_FP16_TOPS = 1.0  # nominal single-core, not independently microbenchmarked
PEAK_INT8_TOPS = 2.0  # nominal single-core, not independently microbenchmarked
DDR_THEORY_GBS = 34.1
DDR_MEASURED_GBS = 21.1

MODELS = [
    {
        "name": "seg FP16 640",
        "csv": PROFILE_DIR / "seg_fp16_layers.csv",
        "peak_tops": PEAK_FP16_TOPS,
        "benchmark_ms": 59.3,
        "color": "#1f77b4",
        "marker": "o",
    },
    {
        # Ticket-19 finalist depth: YOLO26n-depth INT8 640x480 rect (NYU32).
        "name": "n-depth INT8 640x480",
        "csv": PROFILE_DIR / "n_depth640x480_int8_layers.csv",
        "peak_tops": PEAK_INT8_TOPS,
        "benchmark_ms": 39.35,
        "color": "#d95f02",
        "marker": "s",
    },
]


def load_layers(path: Path, peak_tops: float):
    rows = list(csv.DictReader(path.open(encoding="utf-8")))
    layers = []
    total_macs = 0.0
    total_bytes = 0.0
    npu_time_us = 0.0
    cpu_time_us = 0.0

    for row in rows:
        time_us = float(row["Time_us"])
        if row["Target"] == "CPU":
            cpu_time_us += time_us
        elif row["Target"] == "NPU":
            npu_time_us += time_us

        if row["Target"] != "NPU" or not row["MacUsage"].strip():
            continue
        pct = max(float(value) for value in row["MacUsage"].split("/"))
        if pct <= 0 or time_us <= 0:
            continue
        rw_kb = float(row["RW_KB"]) if row["RW_KB"].strip() else 0.0
        if rw_kb <= 0:
            continue
        # 2 TOPS INT8 core = 1e12 MAC/s; 1 TFLOPS FP16 core = 5e11 MAC/s.
        macs = pct / 100.0 * (peak_tops * 1e12 / 2.0) * (time_us / 1e6)
        rw_bytes = rw_kb * 1024.0
        layers.append(
            {
                "layer_id": int(row["ID"]),
                "op_type": row["OpType"],
                "data_type": row["DataType"],
                "time_us": time_us,
                "macs": macs,
                "rw_bytes": rw_bytes,
                "ai_flops_per_byte": 2.0 * macs / rw_bytes,
                "achieved_gops": 2.0 * macs / (time_us / 1e6) / 1e9,
                "full_name": row["FullName"],
            }
        )
        total_macs += macs
        total_bytes += rw_bytes

    return layers, {
        "total_macs": total_macs,
        "total_gflops": 2.0 * total_macs / 1e9,
        "total_gb": total_bytes / 1e9,
        "ai_flops_per_byte": 2.0 * total_macs / total_bytes if total_bytes else 0.0,
        "npu_time_ms": npu_time_us / 1000.0,
        "cpu_time_ms": cpu_time_us / 1000.0,
    }


def short_name(name: str) -> str:
    name = name.replace("Conv:/", "").replace("/conv/Conv", "").replace("/Conv", "")
    if len(name) > 34:
        name = "…" + name[-31:]
    return name


def draw_roofline(models, out_png: Path, out_svg: Path):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6.4), sharey=True)
    x = np.logspace(-0.3, 4.2, 400)

    for ax, model in zip(axes, models):
        layers = model["layers"]
        totals = model["totals"]
        peak_gops = model["peak_tops"] * 1000.0
        achieved_gops = totals["total_gflops"] / (model["benchmark_ms"] / 1000.0)

        ax.plot(
            x,
            x * DDR_THEORY_GBS,
            color="#777777",
            linestyle=":",
            linewidth=1.3,
            label=f"DDR theoretical {DDR_THEORY_GBS:.1f} GB/s",
        )
        ax.plot(
            x,
            x * DDR_MEASURED_GBS,
            color="#444444",
            linestyle="-",
            linewidth=1.3,
            label=f"DDR measured {DDR_MEASURED_GBS:.1f} GB/s",
        )
        ax.axhline(
            peak_gops,
            color="#c0392b",
            linewidth=1.3,
            label=f"1-core compute roof {peak_gops:.0f} GOP/s",
        )
        for bw, style in [(DDR_THEORY_GBS, ":"), (DDR_MEASURED_GBS, "-")]:
            ax.axvline(
                peak_gops / bw,
                color="#888888",
                linestyle=style,
                linewidth=0.8,
                alpha=0.8,
            )

        xs = [row["ai_flops_per_byte"] for row in layers]
        ys = [row["achieved_gops"] for row in layers]
        ax.scatter(
            xs,
            ys,
            s=22,
            alpha=0.72,
            color=model["color"],
            marker=model["marker"],
            edgecolors="none",
            label=f"per-layer ({len(layers)} MAC layers)",
        )
        ax.scatter(
            [totals["ai_flops_per_byte"]],
            [achieved_gops],
            s=260,
            color="black",
            marker="*",
            zorder=5,
            label=(
                f"whole model: {achieved_gops:.0f} GOP/s "
                f"({achieved_gops / peak_gops * 100:.1f}% of roof)"
            ),
        )
        ax.annotate(
            f"whole model\n{model['benchmark_ms']:.1f} ms p50\n"
            f"{totals['total_gflops']:.2f} GFLOPs",
            (totals["ai_flops_per_byte"], achieved_gops),
            xytext=(-78, 26),
            textcoords="offset points",
            fontsize=7.5,
            arrowprops={"arrowstyle": "->", "lw": 0.7, "color": "black"},
        )

        for row in sorted(layers, key=lambda item: -item["time_us"])[:5]:
            ax.annotate(
                short_name(row["full_name"]),
                (row["ai_flops_per_byte"], row["achieved_gops"]),
                xytext=(4, 4),
                textcoords="offset points",
                fontsize=6.2,
                color="#222222",
            )

        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_xlim(1, 8000)
        ax.set_ylim(0.5, 3000)
        ax.set_xlabel("Arithmetic intensity (FLOPs/Byte)")
        ax.set_ylabel("Achieved performance (GOP/s, 2×MACs)")
        ax.set_title(
            f"{model['name']} — {totals['total_gflops']:.2f} GFLOPs, "
            f"{model['benchmark_ms']:.1f} ms p50, NPU {totals['npu_time_ms']:.1f} ms"
        )
        ax.grid(True, which="both", alpha=0.22)
        ax.legend(loc="lower left", fontsize=6.8, framealpha=0.92)

    fig.suptitle(
        "RK3588 NPU roofline (single core, nominal peaks; per-layer profiles 2026-12-23/25)",
        fontsize=12,
    )
    fig.text(
        0.01,
        0.012,
        "Assumptions: 1-core FP16 1 TFLOPS, INT8 2 TOPS (nominal, not microbenchmarked); "
        "DDR 34.1 GB/s theoretical / 21.1 GB/s measured system-level; "
        "MACs derived from RKNN MacUsage(%); per-layer times from RKNN_LOG_LEVEL=4 single-run profile.",
        fontsize=7,
        color="#333333",
    )
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    fig.savefig(out_png, dpi=200)
    fig.savefig(out_svg)
    plt.close(fig)


def draw_budget(models, out_png: Path, out_svg: Path):
    # Measured finalist budget (2026-12-25): n-seg FP16 640 + n-depth INT8
    # 640x480 rect, after the cache-sync fix.  `stage` is the board-measured
    # perception_board_smoke system_ms p95 (offer -> join; includes RGA and
    # both models).  CPU post is max(seg, depth) because the two post steps
    # run on independent workers.  The last two entries are reserves.
    rows = [
        (
            "2+2 AUTO (stage p95)",
            [
                ("capture DQ", 16.40, "#8c564b"),
                ("EIS warp", 1.91, "#9467bd"),
                ("stage offer->join p95 (RGA+models+join)", 64.32, "#1f77b4"),
                ("CPU post max(seg 2.99, dep 4.57)", 4.57, "#bcbd22"),
                ("3D postprocess", 2.34, "#7f7f7f"),
                ("ByteTrack (reserve)", 1.00, "#e377c2"),
                ("publish (reserve)", 2.00, "#ff7f0e"),
            ],
        ),
        (
            "1+1 split (stage p95)",
            [
                ("capture DQ", 16.40, "#8c564b"),
                ("EIS warp", 1.91, "#9467bd"),
                ("stage offer->join p95 (RGA+models+join)", 64.14, "#1f77b4"),
                ("CPU post max(seg 2.97, dep 4.57)", 4.57, "#bcbd22"),
                ("3D postprocess", 2.34, "#7f7f7f"),
                ("ByteTrack (reserve)", 1.00, "#e377c2"),
                ("publish (reserve)", 2.00, "#ff7f0e"),
            ],
        ),
    ]

    fig, ax = plt.subplots(figsize=(12, 4.8))
    for row, (label, items) in enumerate(rows):
        left = 0.0
        for name, value, color in items:
            ax.barh(row, value, left=left, color=color, alpha=0.85, edgecolor="white", height=0.55)
            left += value
        ax.text(left + 1.0, row, f"{left:.1f} ms", va="center", fontsize=8)
    ax.set_yticks(range(len(rows)), [label for label, _ in rows])
    ax.axvline(100, color="#c0392b", linestyle="--", linewidth=1.2, label="10 Hz budget = 100 ms")
    ax.set_xlabel("milliseconds (separate p95 values summed; not a joint p95; RGA may overlap NPU)")
    ax.set_title("10 Hz perception budget: capture SOF -> av-perception publish (measured finalist)")
    ax.set_xlim(0, 105)
    ax.grid(True, axis="x", alpha=0.25)
    handles = [plt.Rectangle((0, 0), 0.5, 0.5, color=color, alpha=0.85) for _, _, color in rows[0][1]]
    labels = [name for name, _, _ in rows[0][1]]
    handles.append(plt.Line2D([0], [0], color="#c0392b", linestyle="--", linewidth=1.2))
    labels.append("10 Hz budget = 100 ms")
    ax.legend(handles, labels, loc="upper right", fontsize=6.3, ncol=2, framealpha=0.95)
    fig.text(
        0.01,
        0.012,
        "Measured: capture DQ 16.40, EIS 1.91, stage p95 64.32/64.14 (perception_board_smoke f3b, "
        "offer->join incl. RGA), seg post 2.99 (Model mask 4t A76), depth post 4.57; reserves: "
        "ByteTrack 1, publish 2. Shared-board jitter: one 2+2 pool+post run had a 105.3 ms e2e p95 tail.",
        fontsize=7,
        color="#333333",
    )
    fig.tight_layout(rect=(0, 0.04, 1, 1))
    fig.savefig(out_png, dpi=200)
    fig.savefig(out_svg)
    plt.close(fig)


def main():
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    models = []
    for model in MODELS:
        layers, totals = load_layers(model["csv"], model["peak_tops"])
        models.append({**model, "layers": layers, "totals": totals})

    draw_roofline(models, OUT_DIR / "npu_roofline.png", OUT_DIR / "npu_roofline.svg")
    draw_budget(models, OUT_DIR / "perception_budget.png", OUT_DIR / "perception_budget.svg")

    fieldnames = [
        "model",
        "layer_id",
        "op_type",
        "data_type",
        "time_us",
        "macs",
        "rw_bytes",
        "ai_flops_per_byte",
        "achieved_gops",
        "full_name",
    ]
    with (OUT_DIR / "npu_roofline_layers.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for model in models:
            for row in model["layers"]:
                writer.writerow(
                    {
                        "model": model["name"],
                        "layer_id": row["layer_id"],
                        "op_type": row["op_type"],
                        "data_type": row["data_type"],
                        "time_us": f"{row['time_us']:.1f}",
                        "macs": f"{row['macs']:.0f}",
                        "rw_bytes": f"{row['rw_bytes']:.0f}",
                        "ai_flops_per_byte": f"{row['ai_flops_per_byte']:.2f}",
                        "achieved_gops": f"{row['achieved_gops']:.2f}",
                        "full_name": row["full_name"],
                    }
                )

    summary = {
        "assumptions": {
            "single_core_fp16_tops": PEAK_FP16_TOPS,
            "single_core_int8_tops": PEAK_INT8_TOPS,
            "ddr_theory_gbs": DDR_THEORY_GBS,
            "ddr_measured_gbs": DDR_MEASURED_GBS,
            "note": "Nominal peaks are not independently microbenchmarked; DDR measured is system-level.",
        },
        "models": [
            {
                "name": model["name"],
                "benchmark_ms_p50": model["benchmark_ms"],
                "peak_tops": model["peak_tops"],
                **model["totals"],
                "achieved_gops_benchmark": model["totals"]["total_gflops"]
                / (model["benchmark_ms"] / 1000.0),
                "pct_of_compute_roof": (
                    model["totals"]["total_gflops"]
                    / (model["benchmark_ms"] / 1000.0)
                    / (model["peak_tops"] * 1000.0)
                    * 100.0
                ),
            }
            for model in models
        ],
    }
    (OUT_DIR / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )

    for model in summary["models"]:
        print(
            f"{model['name']}: {model['total_gflops']:.2f} GFLOPs, "
            f"AI {model['ai_flops_per_byte']:.1f} FLOP/B, "
            f"{model['achieved_gops_benchmark']:.1f} GOP/s "
            f"({model['pct_of_compute_roof']:.1f}% of roof), "
            f"NPU {model['npu_time_ms']:.1f} ms, CPU {model['cpu_time_ms']:.1f} ms"
        )


if __name__ == "__main__":
    main()
