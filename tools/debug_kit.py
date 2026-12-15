#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
debug_kit.py —— 视觉循迹小车 电脑端调试工具（纯 Python，不需要装库）
=====================================================================

功能：
  1. 读串口，实时显示状态，并把 CSV 遥测保存到文件
  2. 把串口助手保存的日志(.txt)转成 CSV
  3. 分析 CSV：帧率、误差、丢线、饱和、左右轮差、视觉耗时
     并自动给出“下一步查什么”的建议
  4. 生成 SVG 曲线图（浏览器直接打开）
  5. 对比仿真轨迹和实车日志

固件每 100ms 输出一行：
  CSV,t_ms,fps,err,err1,err2,lane,lost,valid,steer,speed,duty_l,duty_r,vis_us,mode

用法：
  python debug_kit.py serial COM3 --out car.csv
  python debug_kit.py file 串口日志.txt car.csv
  python debug_kit.py analyze car.csv --svg car.svg
  python debug_kit.py compare ../../simulation/track.csv car.csv --svg cmp.svg
  python debug_kit.py demo demo.csv          # 生成一份假数据练习分析

作者：VisionTrack 工程附带
"""

import csv
import math
import os
import sys
import time

COLS = ["t_ms", "fps", "err", "err1", "err2", "lane", "lost", "valid",
        "steer", "speed", "duty_l", "duty_r", "vis_us", "mode"]


# ----------------------------------------------------------------------
# 1. 串口（优先 pyserial；没有就用 Windows API，零依赖）
# ----------------------------------------------------------------------
def open_serial(port, baud):
    try:
        import serial  # type: ignore
        return serial.Serial(port, baud, timeout=0.2)
    except ImportError:
        pass
    if os.name != "nt":
        raise RuntimeError("没有 pyserial，且不是 Windows，无法打开串口")

    import ctypes
    from ctypes import wintypes

    class DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wintypes.DWORD),
            ("BaudRate", wintypes.DWORD),
            ("fBinary", wintypes.DWORD, 1),
            ("fParity", wintypes.DWORD, 1),
            ("fOutxCtsFlow", wintypes.DWORD, 1),
            ("fOutxDsrFlow", wintypes.DWORD, 1),
            ("fDtrControl", wintypes.DWORD, 2),
            ("fDsrSensitivity", wintypes.DWORD, 1),
            ("fTXContinueOnXoff", wintypes.DWORD, 1),
            ("fOutX", wintypes.DWORD, 1),
            ("fInX", wintypes.DWORD, 1),
            ("fErrorChar", wintypes.DWORD, 1),
            ("fNull", wintypes.DWORD, 1),
            ("fRtsControl", wintypes.DWORD, 2),
            ("fAbortOnError", wintypes.DWORD, 1),
            ("fDummy2", wintypes.DWORD, 17),
            ("wReserved", wintypes.WORD),
            ("XonLim", wintypes.WORD),
            ("XoffLim", wintypes.WORD),
            ("ByteSize", wintypes.BYTE),
            ("Parity", wintypes.BYTE),
            ("StopBits", wintypes.BYTE),
            ("XonChar", ctypes.c_char),
            ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char),
            ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char),
            ("wReserved1", wintypes.WORD),
        ]

    class COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [("ReadIntervalTimeout", wintypes.DWORD),
                    ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
                    ("ReadTotalTimeoutConstant", wintypes.DWORD),
                    ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
                    ("WriteTotalTimeoutConstant", wintypes.DWORD)]

    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    def _port_name(port):
        # Windows 设备名: 两个反斜杠 + "." + 一个反斜杠 + COMx
        bs = chr(92)
        return bs * 2 + "." + bs + port
    k32.CreateFileW.restype = wintypes.HANDLE
    handle = k32.CreateFileW(_port_name(port), 0x80000000 | 0x40000000,
                             0, None, 3, 0, None)
    if handle == wintypes.HANDLE(-1).value or handle is None:
        raise RuntimeError("打不开串口 " + port + "，检查是否被串口助手占用")

    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    if not k32.BuildCommDCBW(ctypes.c_wchar_p("baud=%d parity=N data=8 stop=1" % baud),
                             ctypes.byref(dcb)):
        raise RuntimeError("串口参数设置失败")
    if not k32.SetCommState(handle, ctypes.byref(dcb)):
        raise RuntimeError("SetCommState 失败")

    to = COMMTIMEOUTS(0xFFFFFFFF, 0, 0, 0, 0)
    k32.SetCommTimeouts(handle, ctypes.byref(to))
    k32.PurgeComm(handle, 0x0001 | 0x0002)

    class Port:
        def read(self, n=4096):
            buf = ctypes.create_string_buffer(n)
            got = wintypes.DWORD(0)
            k32.ReadFile(handle, buf, n, ctypes.byref(got), None)
            return buf.raw[:got.value]

        def close(self):
            k32.CloseHandle(handle)

    return Port()


# ----------------------------------------------------------------------
# 2. 读串口 / 转日志
# ----------------------------------------------------------------------
def cmd_serial(argv):
    if len(argv) < 2:
        print("用法: python debug_kit.py serial COM3 [--out car.csv] [--baud 115200] [--seconds 60]")
        return
    port = argv[1]
    out = "car_log.csv"
    baud = 115200
    seconds = 0
    for i, a in enumerate(argv):
        if a == "--out" and i + 1 < len(argv): out = argv[i + 1]
        if a == "--baud" and i + 1 < len(argv): baud = int(argv[i + 1])
        if a == "--seconds" and i + 1 < len(argv): seconds = int(argv[i + 1])

    try:
        p = open_serial(port, baud)
    except Exception as e:
        print("打开串口失败: %s" % e)
        print("提示：先用串口助手确认端口号，并关掉占用它的软件。")
        return
    print("已打开 %s @%d，Ctrl+C 结束" % (port, baud))

    rows = []
    buf = ""
    t_start = time.time()
    last_show = 0.0
    try:
        while True:
            chunk = p.read(4096)
            if chunk:
                buf += chunk.decode("ascii", errors="replace")
                while "\n" in buf:
                    line, buf = buf.split("\n", 1)
                    line = line.strip()
                    if not line.startswith("CSV,"):
                        continue
                    parts = line.split(",")[1:]
                    if len(parts) < len(COLS):
                        continue
                    row = dict(zip(COLS, parts[:len(COLS)]))
                    rows.append(row)
                    now = time.time()
                    if now - last_show > 0.5:
                        last_show = now
                        print("t=%6sms fps=%2s err=%7s steer=%6s spd=%5s duty=%5s/%5s" % (
                            row["t_ms"], row["fps"], row["err"], row["steer"],
                            row["speed"], row["duty_l"], row["duty_r"]))
            if seconds and time.time() - t_start >= seconds:
                break
    except KeyboardInterrupt:
        print("\n用户结束")
    finally:
        try: p.close()
        except Exception: pass

    save_rows(rows, out)
    print("已保存 %d 行到 %s" % (len(rows), out))


def cmd_file(argv):
    if len(argv) < 3:
        print("用法: python debug_kit.py file 串口日志.txt car.csv")
        return
    rows = []
    with open(argv[1], "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line.startswith("CSV,"):
                continue
            parts = line.split(",")[1:]
            if len(parts) >= len(COLS):
                rows.append(dict(zip(COLS, parts[:len(COLS)])))
    save_rows(rows, argv[2])
    print("提取 %d 行 -> %s" % (len(rows), argv[2]))


def save_rows(rows, path):
    if not rows:
        return
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=COLS)
        w.writeheader()
        w.writerows(rows)


# ----------------------------------------------------------------------
# 3. 分析
# ----------------------------------------------------------------------
def load_csv(path):
    rows = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        r = csv.DictReader(f)
        for d in r:
            try:
                rows.append({k: float(d[k]) for k in COLS if k in d})
            except (ValueError, KeyError):
                continue
    return rows


def percentile(vals, p):
    if not vals:
        return 0.0
    s = sorted(vals)
    k = int(round((len(s) - 1) * p / 100.0))
    return s[max(0, min(len(s) - 1, k))]


def load_sim_csv(path):
    """把仿真 track.csv 转成和实车一样的字段"""
    out = []
    with open(path, newline="", encoding="utf-8", errors="replace") as f:
        for d in csv.DictReader(f):
            try:
                out.append({
                    "t_ms": float(d.get("t", 0)) * 1000.0,
                    "fps": 0.0,
                    "err": float(d.get("cam_err", 0)),
                    "err1": 0.0, "err2": 0.0,
                    "lane": float(d.get("lane", 0)),
                    "lost": 0.0, "valid": 1.0,
                    "steer": float(d.get("steer", 0)),
                    "speed": float(d.get("speed", 0)),
                    "duty_l": float(d.get("steer", 0)) * 0.0 + 5000.0,
                    "duty_r": float(d.get("steer", 0)) * 0.0 + 5000.0,
                    "vis_us": 0.0, "mode": 5.0,
                })
            except (ValueError, KeyError):
                continue
    return out


def analyze(rows):
    """返回 (metrics dict, suggestions list)"""
    if not rows:
        return {}, ["没有数据：检查串口是否接对、波特率是否为 115200、固件是否烧的是最新版"]

    t0 = rows[0]["t_ms"]
    t1 = rows[-1]["t_ms"]
    dur = max(0.001, (t1 - t0) / 1000.0)

    err = [r["err"] for r in rows]
    steer = [r["steer"] for r in rows]
    speed = [r["speed"] for r in rows]
    dl = [r["duty_l"] for r in rows]
    dr = [r["duty_r"] for r in rows]
    fps = [r["fps"] for r in rows]
    vis = [r["vis_us"] for r in rows]
    lost = [r["lost"] for r in rows]
    mode = [r["mode"] for r in rows]
    lane = [r["lane"] for r in rows]

    abs_err = [abs(x) for x in err]
    n = len(rows)

    # 误差过零次数（判断画龙）
    zc = 0
    for i in range(1, n):
        if err[i - 1] <= 0 < err[i] or err[i - 1] >= 0 > err[i]:
            if abs(err[i]) > 3 and abs(err[i - 1]) > 3:
                zc += 1

    sat = sum(1 for s in steer if abs(s) >= 0.84)
    lost_n = sum(1 for x in lost if x > 0)
    run_n = sum(1 for m in mode if int(m) == 5)

    # 直道上的左右轮占空比偏差（判断两轮不一致）
    diff_list = [dl[i] - dr[i] for i in range(n)
                 if int(lane[i]) == 0 and abs(steer[i]) < 0.15]
    diff_mean = sum(diff_list) / len(diff_list) if diff_list else 0.0

    m = {
        "duration_s": dur,
        "samples": n,
        "fps_avg": sum(fps) / n,
        "fps_min": min(fps),
        "err_mean_abs": sum(abs_err) / n,
        "err_p95_abs": percentile(abs_err, 95),
        "err_max_abs": max(abs_err),
        "zero_cross_per_s": zc / dur,
        "lost_pct": 100.0 * lost_n / n,
        "sat_pct": 100.0 * sat / n,
        "speed_avg": sum(speed) / n,
        "vis_us_avg": sum(vis) / n,
        "vis_us_max": max(vis),
        "run_pct": 100.0 * run_n / n,
        "straight_diff_mean": diff_mean,
        "mode_last": int(mode[-1]),
    }

    sug = []
    if run_n == 0:
        sug.append("整段日志都不是 RUN 模式：先发命令 5 进入闭环，或检查是否被摄像头超时保护停车。")
    if m["fps_avg"] < 25:
        sug.append("帧率只有 %.0f FPS：视觉太慢（看 vis_us）或摄像头帧率设置过低。" % m["fps_avg"])
    if m["vis_us_avg"] > 25000:
        sug.append("视觉平均耗时 %.0f ms：检查是否开了 -O2（camera.c 已带 pragma）、是否降了分辨率。" % (m["vis_us_avg"] / 1000.0))
    if m["lost_pct"] > 10:
        sug.append("丢线比例 %.0f%%：先查光照/曝光（MT9V03X_EXP_TIME_DEF）和 ratio_thres，再看摄像头是否装歪。" % m["lost_pct"])
    if m["sat_pct"] > 35:
        sug.append("转向饱和 %.0f%%：steer_kp 偏大或速度偏快，先降 kp 或降 base_speed。" % m["sat_pct"])
    if m["zero_cross_per_s"] > 2.5 and m["err_p95_abs"] > 15:
        sug.append("误差频繁过零（%.1f 次/秒）：典型“画龙”，减小 steer_kp、增大 steer_kd、增大 err_lpf 平滑。" % m["zero_cross_per_s"])
    if m["err_mean_abs"] > 40:
        sug.append("平均误差很大（%.0f px）：可能摄像头装歪、舵机中位（差速版则是两轮速度不一致），先架空看直道。" % m["err_mean_abs"])
    if abs(m["straight_diff_mean"]) > 600:
        sug.append("直道上左右轮占空比平均差 %.0f：两轮摩擦力/电机不一致，差速混控会把车带偏；检查轮胎和电机，必要时给一侧加补偿。" % m["straight_diff_mean"])
    if not sug:
        sug.append("数据看起来正常：帧率、丢线、饱和、误差都在合理范围。可以逐步提速。")

    return m, sug


def cmd_analyze(argv):
    if len(argv) < 2:
        print("用法: python debug_kit.py analyze car.csv [--svg out.svg]")
        return
    path = argv[1]
    svg = None
    for i, a in enumerate(argv):
        if a == "--svg" and i + 1 < len(argv):
            svg = argv[i + 1]

    rows = load_csv(path)
    m, sug = analyze(rows)
    if not rows:
        print(sug[0]); return

    print("=" * 62)
    print("调试分析报告：%s" % path)
    print("=" * 62)
    print("时长        : %.1f s（%d 个样本）" % (m["duration_s"], m["samples"]))
    print("帧率        : 平均 %.1f FPS，最低 %d" % (m["fps_avg"], m["fps_min"]))
    print("视觉耗时    : 平均 %.1f ms，最大 %.1f ms" % (m["vis_us_avg"] / 1000.0, m["vis_us_max"] / 1000.0))
    print("误差        : 平均 %.1f px，P95 %.1f px，最大 %.1f px" % (
        m["err_mean_abs"], m["err_p95_abs"], m["err_max_abs"]))
    print("丢线比例    : %.1f %%" % m["lost_pct"])
    print("转向饱和    : %.1f %%" % m["sat_pct"])
    print("误差过零    : %.1f 次/秒" % m["zero_cross_per_s"])
    print("平均速度    : %.2f" % m["speed_avg"])
    print("直道轮差    : 平均 %.0f（左-右，占空比）" % m["straight_diff_mean"])
    print("RUN 占比    : %.0f %%，最后模式 %d" % (m["run_pct"], m["mode_last"]))
    print("-" * 62)
    print("建议：")
    for i, s in enumerate(sug, 1):
        print("  %d) %s" % (i, s))
    print("=" * 62)

    if svg:
        write_svg(rows, svg)
        print("曲线图已生成: %s（用浏览器打开）" % svg)


# ----------------------------------------------------------------------
# 4. SVG 绘图
# ----------------------------------------------------------------------
def _poly(points, color, width=1.6):
    pts = " ".join("%.1f,%.1f" % p for p in points)
    return '<polyline points="%s" fill="none" stroke="%s" stroke-width="%.1f"/>' % (pts, color, width)


def _panel(x, y, w, h, title, series):
    """series: [(values, color, label)], values 已归一化到 0..1"""
    out = []
    out.append('<rect x="%d" y="%d" width="%d" height="%d" fill="#fafafa" stroke="#ccc"/>' % (x, y, w, h))
    out.append('<text x="%d" y="%d" font-size="13" fill="#333" font-family="sans-serif">%s</text>'
               % (x, y - 6, title))
    for vals, color in series:
        n = len(vals)
        if n < 2:
            continue
        pts = [(x + i / (n - 1) * w, y + h - v * h) for i, v in enumerate(vals)]
        out.append(_poly(pts, color))
    return "".join(out)


def _norm(vals, lo=None, hi=None):
    if not vals:
        return [0.5]
    lo = min(vals) if lo is None else lo
    hi = max(vals) if hi is None else hi
    if hi - lo < 1e-9:
        return [0.5 for _ in vals]
    return [(v - lo) / (hi - lo) for v in vals]


def write_svg(rows, path):
    W, H = 980, 760
    n = len(rows)
    t = [(r["t_ms"] - rows[0]["t_ms"]) / 1000.0 for r in rows]
    err = [r["err"] for r in rows]
    steer = [r["steer"] for r in rows]
    dl = [r["duty_l"] for r in rows]
    dr = [r["duty_r"] for r in rows]
    speed = [r["speed"] for r in rows]

    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d">' % (W, H, W, H),
           '<rect width="100%" height="100%" fill="white"/>',
           '<text x="24" y="26" font-size="18" font-family="sans-serif">VisionTrack debug log</text>',
           '<text x="24" y="46" font-size="12" fill="#666" font-family="sans-serif">'
           '时长 %.2f s / %d 样本</text>' % (t[-1] if t else 0, n)]

    pw, ph = 900, 120
    x0 = 60
    y = 80
    # 误差（对称归一化）
    mx = max(10.0, max(abs(v) for v in err))
    svg.append(_panel(x0, y, pw, ph, "cam_err (px)  范围 ±%.0f" % mx,
                      [(_norm(err, -mx, mx), "#d62728")]))
    y += ph + 50
    svg.append(_panel(x0, y, pw, ph, "steer (-1..1)", [(_norm(steer, -1, 1), "#2ca02c")]))
    y += ph + 50
    svg.append(_panel(x0, y, pw, ph, "duty left(red) / right(blue) 0..10000",
                      [(_norm(dl, 0, 10000), "#d62728"), (_norm(dr, 0, 10000), "#1f77b4")]))
    y += ph + 50
    svg.append(_panel(x0, y, pw, ph, "speed (0..1)", [(_norm(speed, 0, 1), "#9467bd")]))
    y += ph + 30
    svg.append('<text x="%d" y="%d" font-size="11" fill="#888" font-family="sans-serif">'
               'time 0 .. %.2f s</text>' % (x0, y, t[-1] if t else 0))
    svg.append("</svg>")
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(svg))


# ----------------------------------------------------------------------
# 5. 对比仿真与实车
# ----------------------------------------------------------------------
def cmd_compare(argv):
    if len(argv) < 3:
        print("用法: python debug_kit.py compare 仿真track.csv 实车car.csv [--svg out.svg]")
        return
    sim = load_sim_csv(argv[1])
    car = load_csv(argv[2])
    if not sim or not car:
        print("文件为空或格式不对")
        return
    ms, _ = analyze(sim) if sim else ({}, [])
    mc, sug = analyze(car)
    print("=" * 62)
    print("仿真 vs 实车")
    print("=" * 62)
    print("%-14s %12s %12s" % ("指标", "仿真", "实车"))
    for key, name in [("fps_avg", "帧率"), ("err_mean_abs", "平均|误差|"),
                      ("err_p95_abs", "P95|误差|"), ("sat_pct", "饱和%"),
                      ("lost_pct", "丢线%")]:
        print("%-14s %12.1f %12.1f" % (name, ms.get(key, 0), mc.get(key, 0)))
    print("-" * 62)
    for s in sug:
        print("建议:", s)


# ----------------------------------------------------------------------
# 6. 生成演示数据
# ----------------------------------------------------------------------
def cmd_demo(argv):
    out = argv[1] if len(argv) > 1 else "demo.csv"
    rows = []
    dt = 0.1
    for i in range(300):
        t = i * dt
        err = 25 * math.sin(2 * math.pi * 0.6 * t) + 6 * math.sin(2 * math.pi * 5 * t)
        steer = max(-1, min(1, 0.02 * err + 0.001 * (err - 25 * math.sin(2 * math.pi * 0.6 * (t - dt)))))
        speed = 0.55 if abs(err) < 30 else 0.4
        dl = int(10000 * speed * (1 + 0.85 * steer))
        dr = int(10000 * speed * (1 - 0.85 * steer))
        dl, dr = min(10000, dl), min(10000, dr)
        rows.append(dict(zip(COLS, ["%d" % (t * 1000), "45", "%.2f" % err,
                                    "%.2f" % err, "%.2f" % err,
                                    "0", "0", "1", "%.3f" % steer, "%.3f" % speed,
                                    str(dl), str(dr), "8000", "5"])))
    save_rows(rows, out)
    print("已生成演示数据 %s（%d 行）" % (out, len(rows)))
    m, sug = analyze(load_csv(out))
    print("可以试试: python debug_kit.py analyze %s --svg demo.svg" % out)
    for s in sug[:2]:
        print("提示:", s)


# ----------------------------------------------------------------------
def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    cmd = sys.argv[1]
    rest = sys.argv[1:]
    if cmd == "serial":  cmd_serial(rest)
    elif cmd == "file":  cmd_file(rest)
    elif cmd == "analyze": cmd_analyze(rest)
    elif cmd == "compare": cmd_compare(rest)
    elif cmd == "demo":  cmd_demo(rest)
    else:
        print(__doc__)


if __name__ == "__main__":
    main()
