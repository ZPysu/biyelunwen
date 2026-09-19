#!/usr/bin/env python3
"""Align S3E replay output with the supplied ground truth and save diagnostics."""
import argparse
import bisect
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

ROBOTS = {"veh1": "alpha_gt.txt", "veh2": "bob_gt.txt", "veh3": "carol_gt.txt"}


def yaw_from_quaternion(qx, qy, qz, qw):
    return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def truth_rows(path):
    rows = []
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            fields = line.split()
            if len(fields) != 8:
                continue
            t, x, y, _, qx, qy, qz, qw = map(float, fields)
            if all(math.isfinite(v) for v in (t, x, y, qx, qy, qz, qw)):
                rows.append((t, x, y, yaw_from_quaternion(qx, qy, qz, qw)))
    rows.sort()
    return rows


def interpolate(rows, stamps, t):
    index = bisect.bisect_left(stamps, t)
    if index == 0 or index >= len(rows):
        return None
    before, after = rows[index - 1], rows[index]
    gap = after[0] - before[0]
    if gap <= 0 or gap > 0.1:
        return None
    ratio = (t - before[0]) / gap
    return (before[1] + ratio * (after[1] - before[1]),
            before[2] + ratio * (after[2] - before[2]),
            angle(before[3] + ratio * angle(after[3] - before[3])))


def choose_axis(events_path, truth):
    samples = {"direct": [], "swapped": []}
    stamps = {robot: [row[0] for row in rows] for robot, rows in truth.items()}
    with events_path.open(newline="", encoding="utf-8") as stream:
        for row in csv.DictReader(stream):
            if row["kind"] != "gnss":
                continue
            robot = row["vehicle"]
            t = int(row["stamp_ns"]) * 1e-9
            value = interpolate(truth[robot], stamps[robot], t)
            if value is None:
                continue
            east, north = float(row["a"]), float(row["b"])
            samples["direct"].append(math.hypot(east - value[0], north - value[1]))
            samples["swapped"].append(math.hypot(east - value[1], north - value[0]))
            if len(samples["direct"]) >= 3000:
                break
    if not samples["direct"]:
        raise RuntimeError("GNSS and ground truth have no timestamp overlap")
    medians = {name: statistics.median(values) for name, values in samples.items()}
    axis = min(medians, key=medians.get)
    if medians[axis] > 20.0:
        raise RuntimeError(f"GNSS/truth coordinate mismatch: {medians}")
    return axis, medians


def choose_yaw_transform(truth, axis):
    candidates = {
        "raw": lambda yaw: yaw,
        "negated": lambda yaw: -yaw,
        "north_clockwise": lambda yaw: math.pi / 2 - yaw,
        "raw_plus_90": lambda yaw: yaw + math.pi / 2,
        "raw_minus_90": lambda yaw: yaw - math.pi / 2,
    }
    errors = defaultdict(list)
    for rows in truth.values():
        for index in range(0, len(rows) - 50, 50):
            first, last = rows[index], rows[index + 50]
            x0, y0 = (first[1], first[2]) if axis == "direct" else (first[2], first[1])
            x1, y1 = (last[1], last[2]) if axis == "direct" else (last[2], last[1])
            if math.hypot(x1 - x0, y1 - y0) < 0.3:
                continue
            bearing = math.atan2(y1 - y0, x1 - x0)
            for name, transform in candidates.items():
                errors[name].append(abs(angle(transform(first[3]) - bearing)))
    scores = {name: statistics.median(values) for name, values in errors.items() if values}
    return min(scores, key=scores.get), scores


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("estimates_csv", type=Path)
    parser.add_argument("events_csv", type=Path)
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    truth = {robot: truth_rows(args.dataset_dir / file) for robot, file in ROBOTS.items()}
    axis, axis_medians = choose_axis(args.events_csv, truth)
    yaw_mode, yaw_scores = choose_yaw_transform(truth, axis)
    yaw_transforms = {
        "raw": lambda yaw: yaw,
        "negated": lambda yaw: -yaw,
        "north_clockwise": lambda yaw: math.pi / 2 - yaw,
        "raw_plus_90": lambda yaw: yaw + math.pi / 2,
        "raw_minus_90": lambda yaw: yaw - math.pi / 2,
    }
    stamps = {robot: [row[0] for row in rows] for robot, rows in truth.items()}
    errors = defaultdict(list)
    yaw_errors = defaultdict(list)
    aligned = args.output_dir / "aligned_trajectory.csv"
    with args.estimates_csv.open(newline="", encoding="utf-8") as source, \
            aligned.open("w", newline="", encoding="utf-8") as target:
        writer = csv.writer(target)
        writer.writerow(["time", "vehicle", "method", "truth_x", "truth_y",
                         "estimate_x", "estimate_y", "position_error",
                         "truth_yaw", "estimate_yaw", "yaw_error", "uwb_updates"])
        for row in csv.DictReader(source):
            robot, method = row["vehicle"], row["method"]
            t = int(row["stamp_ns"]) * 1e-9
            truth_pose = interpolate(truth[robot], stamps[robot], t)
            if truth_pose is None:
                continue
            tx, ty = (truth_pose[0], truth_pose[1]) if axis == "direct" else (
                truth_pose[1], truth_pose[0])
            truth_yaw = angle(yaw_transforms[yaw_mode](truth_pose[2]))
            ex, ey, estimate_yaw = float(row["x"]), float(row["y"]), float(row["yaw"])
            position_error = math.hypot(ex - tx, ey - ty)
            yaw_error = abs(angle(estimate_yaw - truth_yaw))
            if not all(map(math.isfinite, (position_error, yaw_error))):
                continue
            errors[(robot, method)].append(position_error)
            yaw_errors[(robot, method)].append(yaw_error)
            writer.writerow([t, robot, method, tx, ty, ex, ey, position_error,
                             truth_yaw, estimate_yaw, yaw_error, row["uwb_updates"]])
    summary = {
        "dataset": "S3Ev2/S3E_Square_3",
        "coordinate_axis": axis,
        "gnss_truth_median_m": axis_medians,
        "yaw_transform": yaw_mode,
        "yaw_candidate_median_rad": yaw_scores,
        "gnss_proxy": {"sigma_m_per_axis": 2.0, "seed": 20260919,
                       "rate_hz": 1.0, "source": "RTK-GNSS with synthetic noise"},
        "methods": {},
    }
    for (robot, method), values in sorted(errors.items()):
        yaws = yaw_errors[(robot, method)]
        summary["methods"][f"{robot}/{method}"] = {
            "samples": len(values),
            "position_rmse_m": math.sqrt(sum(x * x for x in values) / len(values)),
            "position_max_m": max(values),
            "yaw_mae_rad": statistics.mean(yaws),
        }
    if len(summary["methods"]) != 12:
        raise RuntimeError(f"expected 12 robot/method outputs, got {len(summary['methods'])}")
    output = args.output_dir / "summary.json"
    output.write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n",
                      encoding="utf-8")
    print(json.dumps({"coordinate_axis": axis, "yaw_transform": yaw_mode,
                      "methods": summary["methods"]}, ensure_ascii=False))


if __name__ == "__main__":
    main()
