#!/usr/bin/env python3
"""Headless polar sky-heatmap generator from obs_qc *_skygrid.csv files."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_skygrid(path: Path, sys_filter: str | None, code_filter: str | None, metric: str) -> np.ndarray:
    grid = np.full((18, 72), np.nan, dtype=float)
    counts = np.zeros((18, 72), dtype=float)
    sums = np.zeros((18, 72), dtype=float)

    with path.open("r", newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if sys_filter and row["sys"] != sys_filter:
                continue
            if code_filter and row["code"] != code_filter:
                continue
            az = float(row["az_deg"])
            el = float(row["el_deg"])
            val = float(row[metric])
            w = max(float(row["n_obs"]), 1.0)
            if metric == "mp_rms_m" and float(row["n_mp"]) == 0:
                continue
            ai = min(max(int(math.floor(az / 5.0)), 0), 71)
            ei = min(max(int(math.floor(el / 5.0)), 0), 17)
            sums[ei, ai] += val * w
            counts[ei, ai] += w

    mask = counts > 0
    grid[mask] = sums[mask] / counts[mask]
    return grid


def main() -> int:
    ap = argparse.ArgumentParser(description="Render polar sky heatmap from obs_qc skygrid.csv")
    ap.add_argument("skygrid", type=Path, help="Input *_skygrid.csv")
    ap.add_argument("--diff", type=Path, help="Optional second *_skygrid.csv for (A - B) differential plot")
    ap.add_argument("--sys", help="Filter constellation (G/R/E/C)")
    ap.add_argument("--code", help="Filter RINEX signal code (e.g. 1C, 5X)")
    ap.add_argument(
        "--metric",
        default="mp_rms_m",
        choices=["completeness_pct", "mean_snr", "min_snr", "mp_rms_m", "slip_pct", "halfc_pct"],
    )
    ap.add_argument("--panel", action="store_true", help="Render 2x2 summary panel (completeness, mean_snr, mp_rms_m, slip_pct)")
    ap.add_argument("-o", "--output", type=Path, required=True, help="Output PNG/SVG path")
    args = ap.parse_args()

    theta = np.radians(np.linspace(0.0, 360.0, 73))
    r = 90.0 - np.linspace(0.0, 90.0, 19)  # zenith = 0, horizon = 90
    filt_tag = f" [{args.sys or '*'}:{args.code or '*'}]" if (args.sys or args.code) else ""

    if args.panel:
        metrics = [
            ("completeness_pct", "Completeness (%)", "viridis"),
            ("mean_snr", "Mean SNR (dB-Hz)", "viridis"),
            ("mp_rms_m", "Multipath RMS (m)", "inferno"),
            ("slip_pct", "Slip Rate (%)", "inferno"),
        ]
        fig, axes = plt.subplots(2, 2, figsize=(11, 9.5), subplot_kw={"projection": "polar"})
        for ax, (met, lbl, default_cmap) in zip(axes.flat, metrics):
            g1 = load_skygrid(args.skygrid, args.sys, args.code, met)
            if args.diff:
                g2 = load_skygrid(args.diff, args.sys, args.code, met)
                grid = g1 - g2
                cmap = "coolwarm"
                t = f"Diff (A-B): {lbl}{filt_tag}"
            else:
                grid = g1
                cmap = default_cmap
                t = f"{lbl}{filt_tag}"
            ax.set_theta_zero_location("N")
            ax.set_theta_direction(-1)
            ax.grid(False)
            pcm = ax.pcolormesh(theta, r, np.ma.masked_invalid(grid), cmap=cmap, shading="flat")
            ax.grid(True, alpha=0.35)
            ax.set_ylim(0, 90)
            ax.set_yticks([0, 30, 60, 90])
            ax.set_yticklabels(["90°", "60°", "30°", "0°"])
            ax.set_title(t, pad=10, fontsize=11)
            fig.colorbar(pcm, ax=ax, pad=0.08, shrink=0.82)
        fig.tight_layout()
        fig.savefig(args.output, dpi=150)
        plt.close(fig)
        print(f"Saved 2x2 polar sky summary panel to {args.output}")
        return 0

    g1 = load_skygrid(args.skygrid, args.sys, args.code, args.metric)
    if args.diff:
        g2 = load_skygrid(args.diff, args.sys, args.code, args.metric)
        grid = g1 - g2
        cmap = "coolwarm"
        title = f"Diff (A - B): {args.metric}{filt_tag}"
    else:
        grid = g1
        cmap = "viridis" if args.metric in ("completeness_pct", "mean_snr", "min_snr") else "inferno"
        title = f"{args.metric}{filt_tag}"

    fig, ax = plt.subplots(figsize=(7, 6), subplot_kw={"projection": "polar"})
    ax.set_theta_zero_location("N")
    ax.set_theta_direction(-1)
    ax.grid(False)
    pcm = ax.pcolormesh(theta, r, np.ma.masked_invalid(grid), cmap=cmap, shading="flat")
    ax.grid(True, alpha=0.35)
    ax.set_ylim(0, 90)
    ax.set_yticks([0, 30, 60, 90])
    ax.set_yticklabels(["90°", "60°", "30°", "0°"])
    ax.set_title(title, pad=14)
    fig.colorbar(pcm, ax=ax, pad=0.08, label=args.metric)
    fig.tight_layout()
    fig.savefig(args.output, dpi=150)
    plt.close(fig)
    print(f"Saved polar sky heatmap to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
