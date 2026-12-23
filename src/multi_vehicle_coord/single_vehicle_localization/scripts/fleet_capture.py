#!/usr/bin/env python3
"""可选 WSLg/X11 截图。只读本次 launch 的两个主窗口，不调整窗口位置和大小。"""
from pathlib import Path
import re
import struct
import subprocess
import sys
from tempfile import mkdtemp
import time

from PIL import Image


def belongs_to_launch(pid, launch):
    while pid > 1:
        if pid == launch:
            return True
        status = Path(f'/proc/{pid}/status').read_text()
        pid = int(re.search(r'^PPid:\s+(\d+)', status, re.M)[1])
    return False


def windows(launch):
    # Weston 会在客户窗口外再包一层。用 WM_STATE 识别顶层客户，排除 GL 子窗口和启动画面。
    tree = subprocess.check_output(['xwininfo', '-root', '-tree'], text=True, errors='replace')
    for line in tree.splitlines():
        hit = re.search(r'^\s*(0x[\da-f]+) "([^"]+)": \("([^"]+)"', line)
        if not hit:
            continue
        wid, title, app = hit.groups()
        if app in ('gazebo', 'gzclient') and title == 'Gazebo':
            name = 'gazebo'
        elif app == 'rviz2' and title.endswith(' - RViz'):
            name = 'rviz'
        else:
            continue
        props = subprocess.check_output(['xprop', '-id', wid, 'WM_STATE', '_NET_WM_PID'],
                                        text=True, errors='replace')
        pid = re.search(r'_NET_WM_PID.*=\s*(\d+)', props)
        if pid and 'window state: Normal' in props and belongs_to_launch(int(pid[1]), launch):
            yield name, wid


def capture(wid, path):
    raw = subprocess.check_output(['xwd', '-silent', '-id', wid], timeout=3,
                                  stderr=subprocess.PIPE)
    header = struct.unpack('>25I', raw[:100])
    width, height = header[4:6]
    # WSLg 的 xwd 可能报告 24 位色深，同时每像素实际占 4 字节。
    stride = header[12]
    if header[2] != 2 or header[11] not in (24, 32) or header[7] != 0 or header[14:17] != (0xff0000, 0xff00, 0xff):
        raise ValueError('当前窗口不支持 BGRX 截图')
    offset = header[0] + 12 * header[19]
    mode = 'BGRX' if stride == width * 4 else 'BGR'
    if stride < width * 3 or (mode == 'BGR' and header[11] != 24):
        raise ValueError('无法识别窗口行宽')
    image = Image.frombytes('RGB', (width, height), raw[offset:], 'raw', mode, stride, 1)
    image.save(path, quality=92)


def main(launch):
    root = Path.home() / 'datasets'
    root.mkdir(exist_ok=True)
    folder = Path(mkdtemp(prefix='fleet_frames_', dir=root))
    print(f'窗口截图目录 {folder}', flush=True)
    warned = set()
    while Path(f'/proc/{launch}').exists():
        try:
            for name, wid in windows(launch):
                try:
                    capture(wid, folder / f'{name}_{time.time_ns()}.jpg')
                except (OSError, ValueError, subprocess.SubprocessError) as exc:
                    if wid not in warned:
                        print(f'{name} 截图失败，将继续尝试：{exc}', flush=True)
                        warned.add(wid)
        except (OSError, subprocess.SubprocessError) as exc:
            if 'discovery' not in warned:
                print(f'无法读取 X11 窗口：{exc}', flush=True)
                warned.add('discovery')
        time.sleep(1)


if __name__ == '__main__':
    try:
        main(int(sys.argv[1]))
    except KeyboardInterrupt:
        pass
