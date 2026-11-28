#!/usr/bin/env python3
"""
One picture that puts pure VIO, the EKF and the ground truth side by side:

    Pure VIO        OpenVINS as it is (camera + IMU only)
    VIWO EKF        OpenVINS + wheel speed + gyro in a Kalman filter   (fuse_ekf.py)
    Ground truth    GNSS (ordinary GPS, 2 to 3 m accurate)

    source /opt/ros/humble/setup.bash
    python3 vio/scripts/fuse_ekf.py seg_a_full_moving_start        # makes ekf_path.csv (once)
    python3 vio/scripts/plot_compare.py seg_a_full_moving_start

It only READS files that already exist in vio/results/<run>/:
    poses/            the OpenVINS run                  -> pure VIO
    ekf_path.csv      from fuse_ekf.py                  -> VIWO EKF
    ../ground_truth_gnss.csv                            -> ground truth
If ekf_path.csv is missing, only pure VIO and the ground truth are drawn.

Every path is only rotated and shifted onto the GNSS track, never stretched, exactly as in the
other scripts, so the numbers match theirs.

Output, in vio/results/<run>/:
    compare.png           left: the paths.  middle: the same, zoomed on the ground truth.
                          right: distance to GNSS over time (log scale).
    compare_metrics.txt   the same numbers as text
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from plot_vs_gnss import length, load_openvins_path      # helpers we already have


def read_path(csv_path):
    """A path file with the columns t_s, x_m, y_m (more columns are ignored)."""
    rows = list(csv.DictReader(open(csv_path)))
    return np.array([(float(r["t_s"]), float(r["x_m"]), float(r["y_m"])) for r in rows])


def rigid_fit(path, target):
    """Rotation and shift that put `path` onto `target` as well as possible (no stretching). Returns a function."""
    mean_p, mean_t = path.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((target - mean_t).T @ (path - mean_p))
    rotation = u @ np.diag([1.0, np.sign(np.linalg.det(u @ vt))]) @ vt
    return lambda points: (rotation @ (points - mean_p).T).T + mean_t


def main():
    run = sys.argv[1]
    run_dir = Path(f"vio/results/{run}")

    # ---- The paths we compare: name -> (times, positions) ------------------------------------------------
    t, x, y = load_openvins_path(run).T
    methods = {"Pure VIO": (t, np.column_stack([x - x[0], y - y[0]]))}
    if (run_dir / "ekf_path.csv").exists():
        data = read_path(run_dir / "ekf_path.csv")
        methods["VIWO EKF"] = (data[:, 0], data[:, 1:3])
    else:
        print(f"ekf_path.csv not found in {run_dir}: run fuse_ekf.py first. Drawing pure VIO only.")

    # ---- Ground truth, only for the time OpenVINS was running --------------------------------------------
    rows = list(csv.DictReader(open("vio/results/ground_truth_gnss.csv")))
    gnss_t = np.array([float(r["t_s"]) for r in rows])
    gnss_xy = np.array([(float(r["east_m"]), float(r["north_m"])) for r in rows])
    inside = (gnss_t >= t[0]) & (gnss_t <= t[-1])
    gnss_t, gnss_xy = gnss_t[inside], gnss_xy[inside]
    gnss_len = length(gnss_xy)

    # ---- Line each path up with GNSS and measure the gap -------------------------------------------------
    drawn, gaps = {}, {}
    for name, (times, xy) in methods.items():
        at_gnss = np.column_stack([np.interp(gnss_t, times, xy[:, 0]), np.interp(gnss_t, times, xy[:, 1])])
        fit = rigid_fit(at_gnss, gnss_xy)
        drawn[name] = fit(xy)
        gaps[name] = np.hypot(*(fit(at_gnss) - gnss_xy).T)

    lines = [f"run: {run}   GNSS path {gnss_len:.0f} m"]
    for name in methods:
        gap = gaps[name]
        lines.append(f"{name:10s} length {length(methods[name][1]):6.0f} m   error vs GNSS: average {gap.mean():.1f} m, "
                     f"RMS {np.sqrt((gap ** 2).mean()):.1f} m, worst {gap.max():.1f} m")
    text = "\n".join(lines)
    (run_dir / "compare_metrics.txt").write_text(text + "\n")
    print(text)

    # ---- Picture -----------------------------------------------------------------------------------------
    style = {"Pure VIO": ("tab:purple", "--", 1.3), "VIWO EKF": ("tab:green", "-", 2.0)}
    fig, (ax_paths, ax_zoom, ax_error) = plt.subplots(1, 3, figsize=(21, 6.5))

    def draw_paths(ax, title):
        ax.plot(gnss_xy[:, 0], gnss_xy[:, 1], ".", color="black", markersize=4, label=f"Ground truth, GNSS ({gnss_len:.0f} m)")
        for name, path in drawn.items():
            color, linestyle, width = style[name]
            rms = np.sqrt((gaps[name] ** 2).mean())
            ax.plot(path[:, 0], path[:, 1], color=color, ls=linestyle, lw=width,
                    label=f"{name} ({length(methods[name][1]):.0f} m, error {rms:.1f} m)")
        ax.plot(*gnss_xy[0], "o", color="tab:red", markersize=8, label="start")
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("east [m]")
        ax.set_ylabel("north [m]")
        ax.set_title(title)

    draw_paths(ax_paths, f"{run}: all paths")
    ax_paths.legend(fontsize=9)

    draw_paths(ax_zoom, "Zoom on the ground truth")
    margin = max(4.0, 0.08 * max(np.ptp(gnss_xy[:, 0]), np.ptp(gnss_xy[:, 1])))
    ax_zoom.set_xlim(gnss_xy[:, 0].min() - margin, gnss_xy[:, 0].max() + margin)
    ax_zoom.set_ylim(gnss_xy[:, 1].min() - margin, gnss_xy[:, 1].max() + margin)

    ax_error.axhspan(2, 3, color="gray", alpha=0.2, label="GNSS's own accuracy (2 to 3 m)")
    for name, gap in gaps.items():
        color, linestyle, width = style[name]
        ax_error.plot(gnss_t, np.maximum(gap, 0.05), color=color, ls=linestyle, lw=width, label=f"{name}: RMS {np.sqrt((gap ** 2).mean()):.1f} m")
    ax_error.set_yscale("log")
    ax_error.set_xlabel("time since start of recording [s]")
    ax_error.set_ylabel("distance to ground truth [m] (log scale)")
    ax_error.set_title("Error over time")
    ax_error.legend(fontsize=9)
    for ax in (ax_paths, ax_zoom, ax_error):
        ax.grid(True, which="both", alpha=0.4)
    fig.tight_layout()
    fig.savefig(run_dir / "compare.png", dpi=100)
    print(f"saved {run_dir}/compare.png and compare_metrics.txt")


if __name__ == "__main__":
    main()
