"""配置阶段从同一车型文件生成 C++ 常量，不依赖运行时 ROS 路径。"""
import math
from pathlib import Path
import sys

import yaml

def validate_profile(profile):
    lines = ["#pragma once", "namespace inspection_vehicle {"]
    for group, fields in profile.items():
        lines.append("namespace " + group + " {")
        for key, value in fields.items():
            if type(value) not in (float, int) or not math.isfinite(value):
                raise ValueError(key)
            signed = key == "gps_x" or (group == "inertial" and key in ("body_x", "body_z"))
            optional = key in ("sensor_range", "output_counts", "motor_ki", "damping_ff",
                               "min_depth", "axle_damping", "axle_friction")
            if not signed and (value < 0 or (value == 0 and not optional)):
                raise ValueError(key)
            lines.append(f"constexpr double {key} = {float(value)!r};")
        lines.append("}")
    mass = profile["mass"]
    assembled = (mass["body"] + mass["chassis"] + 2 * mass["knuckle"] + 4 * mass["wheel"]
                 + mass["imu"] + mass["camera"] + mass["gps"] + mass["lidar_support"] + mass["lidar"])
    if not math.isclose(assembled, mass["total"], rel_tol=0, abs_tol=1e-8):
        raise ValueError(f"assembled mass {assembled} kg disagrees with mass.total")
    if profile["wheel_contact"]["min_depth"] >= profile["physical"]["radius"]:
        raise ValueError("wheel min_depth must be smaller than the geometric radius")
    actuator = profile["actuator"]
    sample = profile["encoder"]["sample_ms"]
    motor = actuator["motor_update_ms"]
    servo = actuator["servo_command_ms"]
    if not all(float(t).is_integer() and 1 <= t <= 100 for t in (sample, motor, servo)):
        raise ValueError("actuator periods must be whole milliseconds in [1, 100]")
    if motor % sample != 0:
        raise ValueError("motor_update_ms must be a multiple of encoder.sample_ms")
    physical = profile["physical"]
    if physical["inner_limit"] >= math.pi / 2:
        raise ValueError("inner_limit must be less than pi/2")
    if physical["speed"] > physical["radius"] * physical["wheel_rate"] + 1e-9:
        raise ValueError("straight speed exceeds wheel rating")
    lines.append("}")
    return lines


if __name__ == "__main__":
    source, output = map(Path, sys.argv[1:])
    lines = validate_profile(yaml.safe_load(source.read_text(encoding="utf-8")))
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(chr(10).join(lines) + chr(10), encoding="utf-8")
