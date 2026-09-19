#!/usr/bin/env python3
"""Extract the selected S3E ROS2 bag streams into a timestamped replay CSV."""
import argparse
import csv
import json
import math
import sqlite3
import subprocess
from collections import Counter
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROBOTS = {"Alpha": "veh1", "Bob": "veh2", "Carol": "veh3"}
TOPIC_KINDS = {
    "imu/data": "imu",
    "vel": "velocity",
    "fix": "gnss",
    "nlink_linktrack_nodeframe2": "uwb",
}
ORDER = {"velocity": 0, "imu": 1, "gnss": 2, "uwb": 3}


def timestamp_ns(message, fallback):
    if not hasattr(message, "header"):
        return fallback
    stamp = message.header.stamp
    value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return value if value > 0 else fallback


def project_fixes(fixes):
    if not fixes:
        raise RuntimeError("S3E bag has no usable GNSS fixes")
    zone = int((fixes[0][2] + 180.0) // 6) + 1
    args = ["proj", "-f", "%.6f", "+proj=utm", f"+zone={zone}", "+datum=WGS84"]
    if fixes[0][1] < 0:
        args.append("+south")
    coordinates = "".join(f"{lon:.12f} {lat:.12f}\n" for _, lat, lon in fixes)
    result = subprocess.run(args, input=coordinates, text=True, capture_output=True, check=True)
    lines = result.stdout.splitlines()
    if len(lines) != len(fixes):
        raise RuntimeError("PROJ returned a different number of UTM coordinates")
    converted = []
    for line in lines:
        east, north = map(float, line.split()[:2])
        if not math.isfinite(east) or not math.isfinite(north):
            raise RuntimeError("PROJ returned a non-finite UTM coordinate")
        converted.append((east, north))
    return zone, converted


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    bag = args.dataset_dir / "S3E_Square_3.db3"
    if bag.stat().st_size != 8_514_220_032:
        raise RuntimeError(f"incomplete S3E bag: {bag.stat().st_size} bytes")
    args.output_dir.mkdir(parents=True, exist_ok=True)
    conn = sqlite3.connect(f"file:{bag}?mode=ro", uri=True)
    wanted = {}
    for topic_id, name, message_type in conn.execute("SELECT id,name,type FROM topics"):
        parts = name.strip("/").split("/")
        if len(parts) < 2 or parts[0] not in ROBOTS:
            continue
        suffix = "/".join(parts[1:])
        if suffix in TOPIC_KINDS:
            wanted[topic_id] = (ROBOTS[parts[0]], TOPIC_KINDS[suffix],
                                get_message(message_type), name)
    if len(wanted) != 12:
        raise RuntimeError(f"expected 12 three-robot replay topics, found {len(wanted)}")
    ids = ",".join(str(x) for x in wanted)
    query = f"SELECT timestamp,topic_id,data FROM messages WHERE topic_id IN ({ids}) ORDER BY timestamp"
    rows, fixes, counts = [], [], Counter()
    node_ids = {vehicle: Counter() for vehicle in ROBOTS.values()}
    for bag_ns, topic_id, payload in conn.execute(query):
        vehicle, kind, message_type, _ = wanted[topic_id]
        message = deserialize_message(payload, message_type)
        stamp = timestamp_ns(message, bag_ns)
        data = [0.0] * 6
        if kind == "imu":
            data = [message.linear_acceleration.x, message.angular_velocity.z,
                    message.orientation.x, message.orientation.y,
                    message.orientation.z, message.orientation.w]
        elif kind == "velocity":
            data[:2] = [message.twist.linear.x, message.twist.linear.y]
        elif kind == "gnss":
            if message.status.status < 0 or not math.isfinite(message.latitude) or                     not math.isfinite(message.longitude):
                continue
            data[:2] = [message.latitude, message.longitude]
            fixes.append((len(rows), message.latitude, message.longitude))
        else:
            fields = list(message.data)
            if len(fields) < 13:
                continue
            sender = int(fields[0])
            node_ids[vehicle][sender] += 1
            uwb_stamp = int(fields[1]) * 1_000_000_000 + int(fields[2])
            if uwb_stamp > 0:
                stamp = uwb_stamp
            data = [fields[0], fields[5], fields[6], fields[9], fields[10], 0.0]
        if not all(math.isfinite(value) for value in data):
            continue
        rows.append([stamp, vehicle, kind, *data])
        counts[f"{vehicle}/{kind}"] += 1
    conn.close()
    zone, positions = project_fixes(fixes)
    for (index, _, _), (east, north) in zip(fixes, positions):
        rows[index][3:5] = [east, north]
    rows.sort(key=lambda row: (row[0], ORDER[row[2]], row[1]))
    id_map = {}
    for vehicle, ids_for_vehicle in node_ids.items():
        if not ids_for_vehicle:
            raise RuntimeError(f"{vehicle} has no UWB sender id")
        id_map[vehicle] = ids_for_vehicle.most_common(1)[0][0]
    if len(set(id_map.values())) != 3:
        raise RuntimeError(f"UWB sender ids are not distinct: {id_map}")
    output = args.output_dir / "events.csv"
    with output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["stamp_ns", "vehicle", "kind", "a", "b", "c", "d", "e", "f"])
        writer.writerows(rows)
    manifest = {
        "dataset": "PengYu-Team/S3E S3Ev2/S3E_Square_3",
        "dataset_revision": "dd2d0dccb95985468800ed858a5418005ce75cd3",
        "bag_bytes": bag.stat().st_size,
        "utm_zone": zone,
        "uwb_sender_ids": id_map,
        "event_counts": dict(counts),
        "source_topics": {name: [vehicle, kind] for vehicle, kind, _, name in wanted.values()},
        "events_csv": str(output),
    }
    (args.output_dir / "source_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"events": len(rows), "utm_zone": zone, "uwb_sender_ids": id_map},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
