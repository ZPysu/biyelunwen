#!/usr/bin/env python3
"""从 Gazebo world 文件的静态盒体栅格化生成已知先验占据栅格地图。

标准约定：PGM 图像首行对应世界最高 y（与 map_server/RViz 一致），
known_map_publisher 发布 OccupancyGrid 时再做一次纵轴翻转还原到世界坐标。

用法：
  python3 generate_map_from_world.py \
    --world ../world/test_field.world \
    --output-pgm ../maps/test_field.pgm \
    --output-yaml ../maps/test_field.yaml \
    --resolution 0.05 --origin -10.0 -10.0 --size 20.0 20.0

限制：仅支持无旋转（yaw≈0）的盒体碰撞体，与本试验场一致。
"""

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path


def parse_box_models(world_path):
    """提取所有 static 模型的 (名称, x, y, sx, sy)，忽略旋转非零的模型。"""
    root = ET.parse(world_path).getroot()
    boxes = []
    for model in root.iter('model'):
        if model.findtext('static', 'false').strip().lower() != 'true':
            continue
        pose_text = model.findtext('pose', '0 0 0 0 0 0')
        values = [float(v) for v in pose_text.split()]
        x, y, yaw = values[0], values[1], values[5]
        if abs(yaw) > 1e-6:
            raise SystemExit(f'模型 {model.get("name")} 带旋转，当前脚本不支持')
        for collision in model.iter('collision'):
            box = collision.find('geometry/box/size')
            if box is not None:
                sx, sy = [float(v) for v in box.text.split()][:2]
                boxes.append((model.get('name'), x, y, sx, sy))
                break
    return boxes


def rasterize(boxes, width_m, height_m, resolution, origin_x, origin_y):
    """按栅格中心是否落在盒体内判定占据；返回行=0 对应世界最高 y 的图像。"""
    cols = int(round(width_m / resolution))
    rows = int(round(height_m / resolution))
    image = [[254] * cols for _ in range(rows)]
    occupied = 0
    for name, cx, cy, sx, sy in boxes:
        col_min = math.ceil((cx - sx / 2 - origin_x) / resolution - 0.5)
        col_max = math.floor((cx + sx / 2 - origin_x) / resolution - 0.5)
        row_min = math.ceil((cy - sy / 2 - origin_y) / resolution - 0.5)
        row_max = math.floor((cy + sy / 2 - origin_y) / resolution - 0.5)
        for world_row in range(max(0, row_min), min(rows, row_max + 1)):
            for col in range(max(0, col_min), min(cols, col_max + 1)):
                image_row = rows - 1 - world_row  # 图像首行 = 世界最高 y
                image[image_row][col] = 0
                occupied += 1
    print(f'已栅格化 {len(boxes)} 个盒体，占据像素 {occupied}')
    return image


def write_pgm(image, path):
    with open(path, 'w', encoding='utf-8') as stream:
        stream.write('P2\n')
        stream.write(f'{len(image[0])} {len(image)}\n255\n')
        for row in image:
            stream.write(' '.join(str(v) for v in row) + '\n')


def write_yaml(pgm_name, resolution, origin_x, origin_y, path):
    with open(path, 'w', encoding='utf-8') as stream:
        stream.write(f'image: {pgm_name}\n')
        stream.write(f'resolution: {resolution}\n')
        stream.write(f'origin: [{origin_x}, {origin_y}, 0.0]\n')
        stream.write('negate: 0\n')
        stream.write('occupied_thresh: 0.65\n')
        stream.write('free_thresh: 0.196\n')
        stream.write('mode: trinary\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', required=True)
    parser.add_argument('--output-pgm', required=True)
    parser.add_argument('--output-yaml', required=True)
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--origin', nargs=2, type=float, default=[-10.0, -10.0])
    parser.add_argument('--size', nargs=2, type=float, default=[20.0, 20.0])
    args = parser.parse_args()

    boxes = parse_box_models(args.world)
    image = rasterize(
        boxes, args.size[0], args.size[1], args.resolution,
        args.origin[0], args.origin[1])
    write_pgm(image, args.output_pgm)
    write_yaml(
        Path(args.output_pgm).name, args.resolution,
        args.origin[0], args.origin[1], args.output_yaml)
    print(f'已生成 {args.output_pgm} 和 {args.output_yaml}')


if __name__ == '__main__':
    main()
