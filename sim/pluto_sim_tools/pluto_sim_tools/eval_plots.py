#!/usr/bin/env python3
"""
Plots for one evaluator run (doc 04 section 4.4):
    ros2 run pluto_sim_tools eval_plots ~/pluto_runs/<run_id>.csv [--out DIR]
xy paths (desired vs true vs estimated), z(t), error over time, error histogram, min separation,
geofence margin. PNGs next to the CSV (or in --out).
"""
import argparse
import csv
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    ids = sorted({int(k[4:].split("_")[0]) for k in rows[0] if k.startswith("true") and k.endswith("_x")})
    col = lambda k: np.array([float(r[k]) if r.get(k, "") != "" else np.nan for r in rows])  # noqa: E731
    return rows, ids, col


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    rows, ids, col = load(a.csv)
    out = a.out or os.path.dirname(os.path.abspath(a.csv))
    base = os.path.join(out, os.path.splitext(os.path.basename(a.csv))[0])
    t = col("t")
    colors = plt.rcParams["axes.prop_cycle"].by_key()["color"]

    fig, ax = plt.subplots(figsize=(7, 7))
    for k, i in enumerate(ids):
        c = colors[k % len(colors)]
        ax.plot(col(f"des{i}_x"), col(f"des{i}_y"), "--", color=c, lw=1, label=f"pluto_{i} desired")
        ax.plot(col(f"true{i}_x"), col(f"true{i}_y"), "-", color=c, lw=1.5, label=f"pluto_{i} true")
        ax.plot(col(f"est{i}_x"), col(f"est{i}_y"), ":", color=c, lw=1, alpha=0.7)
    ax.set_aspect("equal"); ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)"); ax.grid(alpha=0.3)
    ax.set_title("XY: desired (dashed), true (solid), estimated (dotted)"); ax.legend(fontsize=7)
    fig.savefig(base + "_xy.png", dpi=120, bbox_inches="tight"); plt.close(fig)

    fig, axs = plt.subplots(len(ids), 1, figsize=(10, 2.2 * len(ids)), sharex=True)
    for k, i in enumerate(np.atleast_1d(ids)):
        ax = np.atleast_1d(axs)[k]
        ax.plot(t, col(f"des{i}_z"), "--", label="desired"); ax.plot(t, col(f"true{i}_z"), label="true")
        ax.plot(t, col(f"est{i}_z"), ":", label="estimated"); ax.set_ylabel(f"pluto_{i} z (m)"); ax.grid(alpha=0.3)
    np.atleast_1d(axs)[0].legend(fontsize=7); np.atleast_1d(axs)[-1].set_xlabel("t (s, scored phases)")
    fig.savefig(base + "_z.png", dpi=120, bbox_inches="tight"); plt.close(fig)

    fig, axs = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for i in ids:
        axs[0].plot(t, col(f"e_tot_{i}") * 100, label=f"pluto_{i}")
        axs[1].plot(t, col(f"e_loc_xy_{i}") * 100)
    axs[0].axhline(10, color="r", ls="--", lw=1); axs[0].set_ylabel("|p_des - p_true| (cm)"); axs[0].legend(fontsize=7)
    axs[1].set_ylabel("|p_est - p_true| xy (cm)")
    axs[2].plot(t, col("min_sep"), label="min separation (true)"); axs[2].axhline(0.20, color="r", ls="--", lw=1)
    axs[2].set_ylabel("m"); axs[2].set_xlabel("t (s)"); axs[2].legend(fontsize=7)
    for ax in axs:
        ax.grid(alpha=0.3)
    fig.savefig(base + "_errors.png", dpi=120, bbox_inches="tight"); plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 4))
    e = np.concatenate([col(f"e_tot_{i}") for i in ids]) * 100
    ax.hist(e[np.isfinite(e)], bins=60); ax.axvline(10, color="r", ls="--")
    ax.set_xlabel("total error |p_des - p_true| (cm)"); ax.set_ylabel("samples")
    fig.savefig(base + "_hist.png", dpi=120, bbox_inches="tight"); plt.close(fig)

    if rows[0].get(f"fov_{ids[0]}", "") != "":
        fig, ax = plt.subplots(figsize=(10, 3))
        for i in ids:
            ax.plot(t, col(f"fov_{i}") * 100, label=f"pluto_{i}")
        ax.axhline(0, color="r", ls="--"); ax.set_ylabel("geofence margin (cm)"); ax.set_xlabel("t (s)")
        ax.grid(alpha=0.3); ax.legend(fontsize=7)
        fig.savefig(base + "_fov.png", dpi=120, bbox_inches="tight"); plt.close(fig)
    print(f"plots: {base}_{{xy,z,errors,hist,fov}}.png")


if __name__ == "__main__":
    main()
