"""Export presentation plots and measured metrics from one dashboard recording."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_run(directory):
    info = json.loads((directory / "run.json").read_text())
    with (directory / "samples.csv").open(newline="") as source:
        rows = list(csv.DictReader(source))
    if len(rows) < 2:
        raise ValueError("The recording needs at least two control samples.")

    def numbers(field):
        return np.array([float(row[field]) if row[field] else np.nan for row in rows])

    times = numbers("t_s")
    ball = np.column_stack((numbers("ball_x_mm"), numbers("ball_y_mm")))
    target = np.column_stack((numbers("target_x_mm"), numbers("target_y_mm")))
    phases = np.array([row["phase"] for row in rows])
    return info, times, ball, target, phases, numbers("pulse_limited"), numbers("frame_received")


def export(fig, destination, name):
    for ext in ("svg", "png"):
        fig.savefig(destination / f"{name}.{ext}", dpi=300, facecolor="white")
    plt.close(fig)


def style(axis, xlabel, ylabel, title):
    axis.set(xlabel=xlabel, ylabel=ylabel, title=title)
    axis.grid(color="#e1e5e9", linewidth=0.7)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)


def balancing_plot(info, times, ball, target, destination, axis_choice):
    release = np.array(info["release_mm"])
    if axis_choice == "release":
        distance = np.linalg.norm(release)
        if distance < 1.0:
            raise ValueError("For Q2, release the ball away from center before the run starts.")
        axis = release / distance
        axis_name = "Position along release axis (mm)"
    else:
        axis = np.array([1, 0] if axis_choice == "x" else [0, 1])
        axis_name = f"Ball {axis_choice} (mm)"
    initial = float(release @ axis)
    if abs(initial) < 1.0:
        raise ValueError(f"The release has less than 1 mm displacement on the {axis_choice} axis.")
    measured, desired = ball @ axis, target @ axis
    error = measured - desired
    if not np.isfinite(error).any():
        raise ValueError("The recording contains no detected ball positions.")

    overshoot = max(0.0, float(np.nanmax(-np.sign(initial) * error)))
    tolerance = 0.02 * abs(initial)
    outside = np.flatnonzero(~np.isfinite(error) | (np.abs(error) > tolerance))
    settle_index = outside[-1] + 1 if len(outside) else 0
    final_second = error[times >= times[-1] - 1.0]
    settling_s = (float(times[settle_index]) if settle_index < len(times)
                  and times[-1] - times[settle_index] >= 1.0 else None)
    final_error = (float(np.mean(final_second)) if times[-1] >= 1.0
                   and np.isfinite(final_second).all() else None)

    fig, ax = plt.subplots(figsize=(5, 3.55), layout="constrained")
    # The detected release is captured when the run starts, before the first closed-loop sample.
    ax.plot(np.r_[0.0, times], np.r_[initial, measured], color="#1268a6", label="Hardware ball", linewidth=2)
    ax.plot(times, desired, "--", color="#616b75", label="Target", linewidth=1.4)
    style(ax, "Time from control start (s)", axis_name, "Hardware response to center")
    ax.legend(loc="best", frameon=False)
    export(fig, destination, "q2-hardware-center-response")
    return {
        "axis": axis_choice, "release_displacement_mm": initial,
        "overshoot_mm": overshoot, "overshoot_percent": 100 * overshoot / abs(initial),
        "settling_band_mm": tolerance, "settling_time_s": settling_s,
        "mean_signed_error_final_second_mm": final_error,
    }


def contour_error(ball, path):
    starts, directions = path[:-1], np.diff(path, axis=0)
    offsets = ball[:, None, :] - starts
    length_sq = np.einsum("ij,ij->i", directions, directions)
    along = np.einsum("nij,ij->ni", offsets, directions)
    fraction = np.divide(along, length_sq, out=np.zeros_like(along), where=length_sq > 0)
    projection = np.clip(fraction, 0, 1)[..., None] * directions
    return np.min(np.linalg.norm(offsets - projection, axis=2), axis=1)


def error_metrics(error):
    valid = error[np.isfinite(error)]
    if len(valid) == 0:
        return {"rms_mm": None, "max_abs_mm": None}
    return {"rms_mm": float(np.sqrt(np.mean(valid**2))), "max_abs_mm": float(np.max(np.abs(valid)))}


def tracking_plots(info, times, ball, target, phases, saturation, frame_received, dest, include_approach):
    path = np.asarray(info["path_mm"])
    triangle = info["mode"] == "triangle"
    if triangle:
        start_phases = ("Moving to B", "Settling at B", "Moving to C", "Settling at C",
                        "Moving to Center", "Settling at Center", "Holding center")
        scope = np.ones_like(times, dtype=bool) if include_approach else np.isin(phases, start_phases)
        held = np.flatnonzero(phases == "Holding center")
        if len(held):
            scope[held[0] + 1:] = False
        if include_approach:
            path = np.vstack((info["release_mm"], path))
    else:
        scope = phases == "Following square"
    if np.count_nonzero(scope) < 2 or not np.isfinite(ball[scope]).all(axis=1).any():
        raise ValueError("The recording needs detected samples on the path. For a partial triangle, try --include-approach.")
    t, ball, target = times[scope], ball[scope], target[scope]
    t = t - t[0]
    tracking = np.linalg.norm(target - ball, axis=1)
    contour = contour_error(ball, path)

    fig, ax = plt.subplots(figsize=(5, 4.25), layout="constrained")
    ax.plot(*path.T, "--o", color="#5c6470", markersize=4, linewidth=1.4, label="Planned path")
    ax.plot(*ball.T, color="#1268a6", label="Hardware ball", linewidth=1.8)
    if triangle:
        for label, point in zip(("A", "B", "C", "Center"), path[-4:]):
            ax.annotate(label, point, xytext=(6, 5), textcoords="offset points", fontsize=9)
    ax.set_aspect("equal", adjustable="datalim")
    ax.margins(0.16)
    style(ax, "x (mm)", "y (mm)", "Hardware path")
    ax.legend(loc="best", frameon=False)
    export(fig, dest, "q11-hardware-xy")

    fig, ax = plt.subplots(figsize=(5, 3.55), layout="constrained")
    ax.plot(t, tracking, color="#1268a6", label="Tracking error", linewidth=1.8)
    ax.plot(t, contour, color="#c7651a", label="Contour error", linewidth=1.5)
    style(ax, "Time on path (s)", "Error (mm)", "Hardware trajectory error")
    ax.set_ylim(bottom=0)
    ax.legend(loc="best", frameon=False)
    export(fig, dest, "q11-hardware-error")

    metrics = {
        "tracking_error": error_metrics(tracking), "contour_error": error_metrics(contour),
        "detected_samples": int(np.isfinite(tracking).sum()),
        "missing_camera_frames": int(np.sum(frame_received[scope] == 0)),
        "scored_samples": int(scope.sum()),
        "pulse_limited_fraction": float(np.mean(saturation[scope] == 1)),
        "scope": "including approach to A" if triangle and include_approach else (
            "A through center" if triangle else "square laps"),
    }
    if triangle:
        segments = {}
        labels = ("A", "B", "C", "Center") if include_approach else ("B", "C", "Center")
        for label, start, end in zip(labels, path, path[1:]):
            direction = end - start
            length = np.linalg.norm(direction)
            leg = phases[scope] == f"Moving to {label}"
            if length > 0 and leg.any():
                tangent = direction / length
                normal = np.array([-tangent[1], tangent[0]])
                segments[label] = {
                    "cross_track": error_metrics((ball[leg] - target[leg]) @ normal),
                    "along_track": error_metrics((ball[leg] - target[leg]) @ tangent),
                }
        metrics["moving_segments"] = segments
    return metrics


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="saved dashboard experiment folder")
    parser.add_argument("--output", type=Path, help="directory for plots and metrics (defaults to run folder)")
    parser.add_argument("--axis", choices=("release", "x", "y"), default="release", help="Q2 response projection")
    parser.add_argument("--include-approach", action="store_true", help="include the start-to-A leg in Triangle plots")
    args = parser.parse_args()
    plt.rcParams.update({"font.size": 10, "axes.titleweight": "bold", "svg.fonttype": "none"})
    destination = args.output or args.run
    try:
        info, times, ball, target, phases, saturation, frame_received = load_run(args.run)
        destination.mkdir(parents=True, exist_ok=True)
        if info["mode"] == "balance":
            metrics = balancing_plot(info, times, ball, target, destination, args.axis)
        elif info["mode"] in ("triangle", "square"):
            metrics = tracking_plots(info, times, ball, target, phases, saturation,
                                     frame_received, destination, args.include_approach)
        else:
            raise ValueError(f"Unknown recording mode {info['mode']!r}.")
        report = {**metrics, "settings": info["settings"], "changes": info["changes"],
                  "truncated": info["truncated"], "stop_reason": info["stop_reason"]}
        (destination / "metrics.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    except (OSError, KeyError, ValueError) as exc:
        parser.exit(1, f"Could not plot run. {exc}\n")
    print(f"Saved PNG, SVG and metrics to {destination.resolve()}")


if __name__ == "__main__":
    main()
