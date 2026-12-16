"""配置阶段从同一车型文件生成 C++ 常量，不依赖运行时 ROS 路径。"""
import math
from pathlib import Path
import sys

import yaml

source, output = map(Path, sys.argv[1:])
profile = yaml.safe_load(source.read_text(encoding="utf-8"))
lines = ["#pragma once", "namespace inspection_vehicle {"]
for group, fields in profile.items():
    lines.append("namespace " + group + " {")
    for key, value in fields.items():
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError(key)
        if key != "gps_x" and (value < 0 or (value == 0 and key not in ("sensor_range", "output_counts"))):
            raise ValueError(key)
        lines.append(f"constexpr double {key} = {float(value)!r};")
    lines.append("}")
physical = profile["physical"]
if physical["inner_limit"] >= math.pi / 2:
    raise ValueError("inner_limit must be less than pi/2")
if physical["speed"] > physical["radius"] * physical["wheel_rate"] + 1e-9:
    raise ValueError("straight speed exceeds wheel rating")
lines.append("}")
output.parent.mkdir(parents=True, exist_ok=True)
output.write_text(chr(10).join(lines) + chr(10), encoding="utf-8")
