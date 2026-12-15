#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
make_frames.py —— 把你的图片转成仿真用的 .bin 帧
====================================================
需要 Pillow：  pip install pillow

用法:
    python make_frames.py <图片文件夹> <输出文件夹>
例:
    python make_frames.py D:\我的赛道图 simulation\data\frames

输出:
    <输出文件夹>/0.bin, 1.bin, ... 每张 188x120 灰度、逐行存放
    （命名顺序按文件名排序）
"""
import sys
import pathlib

try:
    from PIL import Image
except ImportError:
    print('缺少 Pillow，请先执行:  pip install pillow')
    sys.exit(1)


def main():
    if len(sys.argv) < 3:
        print('用法: python make_frames.py <图片文件夹> <输出文件夹>')
        return
    src = pathlib.Path(sys.argv[1])
    dst = pathlib.Path(sys.argv[2])
    dst.mkdir(parents=True, exist_ok=True)

    exts = {'.png', '.jpg', '.jpeg', '.bmp'}
    files = sorted([p for p in src.iterdir() if p.suffix.lower() in exts])
    if not files:
        print('没有找到图片')
        return

    for i, p in enumerate(files):
        im = Image.open(p).convert('L').resize((188, 120))
        (dst / f'{i}.bin').write_bytes(im.tobytes())
        print(f'{p.name} -> {i}.bin')

    # 清掉旧的、多余的 bin
    keep = {f'{i}.bin' for i in range(len(files))}
    for p in dst.glob('*.bin'):
        if p.name not in keep:
            p.unlink()

    print(f'完成，共 {len(files)} 帧。现在可以运行 sim.exe --mode vision')


if __name__ == '__main__':
    main()
