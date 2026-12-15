#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plot_csv.py —— 把仿真输出的 CSV 画成 SVG 图（不需要装任何第三方库）

用法:
    python plot_csv.py track.csv track.svg
    python plot_csv.py vision.csv vision.svg

支持两种 CSV:
  - 赛道仿真: 列 x,y,yaw_deg,v,steer,cam_err,lat   -> 画轨迹 + 误差曲线
  - 视觉仿真: 列 frame,cam_err,...                 -> 画误差曲线
用浏览器打开生成的 .svg 即可。
"""
import csv, sys, math


def read_csv(path):
    with open(path, newline='', encoding='utf-8') as f:
        return list(csv.DictReader(f))


def nice_range(vals, pad=0.05):
    lo, hi = min(vals), max(vals)
    if hi - lo < 1e-6:
        hi = lo + 1.0
    d = (hi - lo) * pad
    return lo - d, hi + d


def polyline(points, color, width=2.0, fill='none'):
    pts = ' '.join(f'{x:.1f},{y:.1f}' for x, y in points)
    return f'<polyline points="{pts}" fill="{fill}" stroke="{color}" stroke-width="{width}"/>'


def make_track_svg(rows):
    xs = [float(r['x']) for r in rows]
    ys = [float(r['y']) for r in rows]
    errs = [float(r['cam_err']) for r in rows]
    W, H = 900, 700
    # --- 轨迹图区域 ---
    left, top, pw, ph = 60, 40, 780, 340
    x0, x1 = nice_range(xs)
    y0, y1 = nice_range(ys)
    scale = min(pw / (x1 - x0), ph / (y1 - y0))
    def tx(x): return left + (x - x0) * scale
    def ty(y): return top + ph - (y - y0) * scale
    traj = polyline([(tx(x), ty(y)) for x, y in zip(xs, ys)], '#d62728', 2.0)
    start = f'<circle cx="{tx(xs[0]):.1f}" cy="{ty(ys[0]):.1f}" r="5" fill="#2ca02c"/>'
    end = f'<circle cx="{tx(xs[-1]):.1f}" cy="{ty(ys[-1]):.1f}" r="5" fill="#1f77b4"/>'
    # --- 误差曲线区域 ---
    ex0, ey0, ew, eh = 60, 430, 780, 200
    e_lo, e_hi = nice_range(errs, 0.1)
    def ex(i): return ex0 + i / max(1, len(errs) - 1) * ew
    def ey(v): return ey0 + eh - (v - e_lo) / (e_hi - e_lo) * eh
    errline = polyline([(ex(i), ey(v)) for i, v in enumerate(errs)], '#ff7f0e', 1.5)
    zero_y = ey(0.0)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
           f'viewBox="0 0 {W} {H}"><rect width="{W}" height="{H}" fill="white"/>']
    svg.append(f'<text x="30" y="22" font-size="16" font-family="sans-serif">'
               f'Trajectory (green=start, blue=end)</text>')
    svg.append(f'<rect x="{left}" y="{top}" width="{pw}" height="{ph}" fill="#fafafa" stroke="#ccc"/>')
    svg.append(traj); svg.append(start); svg.append(end)
    svg.append(f'<text x="{left}" y="{top+ph+18}" font-size="12" fill="#555" font-family="sans-serif">'
               f'x {x0:.2f}..{x1:.2f} m, y {y0:.2f}..{y1:.2f} m</text>')
    svg.append(f'<text x="30" y="{ey0-12}" font-size="16" font-family="sans-serif">'
               f'cam_err (px) vs sample</text>')
    svg.append(f'<rect x="{ex0}" y="{ey0}" width="{ew}" height="{eh}" fill="#fafafa" stroke="#ccc"/>')
    svg.append(f'<line x1="{ex0}" y1="{zero_y:.1f}" x2="{ex0+ew}" y2="{zero_y:.1f}" '
               f'stroke="#999" stroke-dasharray="4,4"/>')
    svg.append(errline)
    svg.append(f'<text x="{ex0}" y="{ey0+eh+18}" font-size="12" fill="#555" font-family="sans-serif">'
               f'{e_lo:.1f} .. {e_hi:.1f} px</text>')
    svg.append('</svg>')
    return '\n'.join(svg)


def make_vision_svg(rows):
    errs = [float(r['cam_err']) for r in rows]
    W, H = 900, 420
    left, top, pw, ph = 60, 50, 780, 280
    lo, hi = nice_range(errs, 0.1)
    def ex(i): return left + i / max(1, len(errs) - 1) * pw
    def ey(v): return top + ph - (v - lo) / (hi - lo) * ph
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">',
           f'<rect width="{W}" height="{H}" fill="white"/>',
           f'<text x="30" y="26" font-size="16" font-family="sans-serif">cam_err per frame (px)</text>',
           f'<rect x="{left}" y="{top}" width="{pw}" height="{ph}" fill="#fafafa" stroke="#ccc"/>']
    svg.append(f'<line x1="{left}" y1="{ey(0):.1f}" x2="{left+pw}" y2="{ey(0):.1f}" '
               f'stroke="#999" stroke-dasharray="4,4"/>')
    svg.append(polyline([(ex(i), ey(v)) for i, v in enumerate(errs)], '#1f77b4', 1.5))
    svg.append(f'<text x="{left}" y="{top+ph+20}" font-size="12" fill="#555" font-family="sans-serif">'
               f'{lo:.1f} .. {hi:.1f} px</text></svg>')
    return '\n'.join(svg)


def main():
    if len(sys.argv) < 3:
        print('用法: python plot_csv.py <输入.csv> <输出.svg>')
        return
    rows = read_csv(sys.argv[1])
    if not rows:
        print('CSV 是空的')
        return
    keys = rows[0].keys()
    svg = make_track_svg(rows) if ('x' in keys and 'y' in keys) else make_vision_svg(rows)
    with open(sys.argv[2], 'w', encoding='utf-8') as f:
        f.write(svg)
    print('已生成', sys.argv[2])


if __name__ == '__main__':
    main()
