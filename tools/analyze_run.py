# -*- coding: utf-8 -*-
"""分析一次 bt_monitor 记录：把遥测量和图像里的实际线位置对上来。

用法：
    python tools/analyze_run.py records/20261215_134946
    python tools/analyze_run.py records/xxx --frames 12

输出（全部是数字，不用看图）：
  1) 遥测量统计：err / err_f / steer / speed / duty 的范围、饱和比例、符号翻转次数
  2) 控制器复算：用记录里的 err 序列按 control.c 的算法重算 steer，和记录值比对
     —— 差异大说明车上跑的不是这份代码（没重新编译/烧录）
  3) 图像实测线位置：每帧下方几行的黑线列坐标，和 cam_err 的符号/大小比对
     —— 用来区分“视觉看错”还是“车真的跑偏了”
"""
import sys, os, csv, glob, math
import numpy as np
from PIL import Image


def load_telemetry(rec_dir):
    p = os.path.join(rec_dir, "telemetry.csv")
    rows = list(csv.DictReader(open(p, encoding="utf-8")))
    d = {}
    for k in rows[0].keys():
        d[k] = [r[k] for r in rows]
    out = {}
    for k in ("t_ms", "err", "err_f", "steer", "speed", "lane", "lost", "valid", "duty_l", "duty_r", "fps"):
        if k in d:
            out[k] = np.array([float(v) for v in d[k]])
    return out


def stats(t):
    print("==== 1) 遥测统计 ====")
    n = len(t["t_ms"])
    dur = (t["t_ms"][-1] - t["t_ms"][0]) / 1000.0
    print("帧数 %d，时长 %.1fs，平均帧间隔 %.0fms" % (n, dur, 1000 * dur / max(n - 1, 1)))
    err = t["err"]; ef = t["err_f"]; st = t["steer"]
    print("err     min %+7.1f  max %+7.1f  mean %+7.1f  |err|>90(限幅) %4.0f%%"
          % (err.min(), err.max(), err.mean(), 100.0 * np.mean(np.abs(err) > 90)))
    print("err_f   min %+7.1f  max %+7.1f  mean %+7.1f" % (ef.min(), ef.max(), ef.mean()))
    sat = 100.0 * np.mean(np.abs(st) >= 0.849)
    flips = int(np.sum(st[1:] * st[:-1] < 0))
    print("steer   min %+7.3f  max %+7.3f  打满比例 %4.0f%%  符号翻转 %d 次 (%.1f 次/秒)"
          % (st.min(), st.max(), sat, flips, flips / max(dur, 1e-6)))
    print("speed   min %7.3f  max %7.3f" % (t["speed"].min(), t["speed"].max()))
    if "duty_l" in t:
        print("duty_l  min %6.0f  max %6.0f      duty_r  min %6.0f  max %6.0f"
              % (t["duty_l"].min(), t["duty_l"].max(), t["duty_r"].min(), t["duty_r"].max()))
    lane = {}
    for v in t["lane"]:
        lane[int(v)] = lane.get(int(v), 0) + 1
    print("lane 分布", lane)


def replay_control(t, kp=0.0200, ki=0.0, kd=0.0012, lpf=0.60, elim=90.0,
                   smax=0.85, diff=0.85, base=0.62, vturn=0.38, vshort=0.30,
                   vgain=0.25, vmin=0.30, vslew=1.60, dt=0.005, frame_dt=0.0208):
    """按 control.c 的算法，把记录里的 err 重新跑一遍，返回 steer 序列。"""
    err_f = 0.0; last = 0.0; ei = 0.0; steer_last = 0.0; sp_last = 0.0
    outs = []
    ticks_per_frame = max(int(round(frame_dt / dt)), 1)
    for i, e in enumerate(t["err"]):
        for _ in range(ticks_per_frame):
            err = max(-elim, min(elim, e))
            err_f += lpf * (err - err_f)
            deriv = (err_f - last) / dt
            last = err_f
            steer = kp * err_f + kd * deriv
            steer = max(-smax, min(smax, steer))
            steer_last = steer
            sd = max(-1, min(1, steer * diff))
            sp = base - vgain * (abs(err_f) / 100.0)
            sp = max(vmin, min(base, sp))
            sp = max(sp_last - vslew * dt, min(sp_last + vslew * dt, sp))
            sp_last = sp
        outs.append(steer_last)
    return np.array(outs)


def compare_replay(t):
    print("==== 2) 控制器复算（车上到底跑的是不是这份代码）====")
    rep = replay_control(t)
    rec = t["steer"]
    d = rep - rec
    print("复算 vs 记录  平均绝对差 %.3f   最大差 %.3f   相关 %.3f"
          % (np.mean(np.abs(d)), np.max(np.abs(d)), float(np.corrcoef(rep, rec)[0, 1])))
    if np.mean(np.abs(d)) > 0.15:
        print("  >>> 差异大：车上固件和 code/control.c 可能不是同一份（改了没编译/没烧录/烧的是旧 hex）")
    else:
        print("  >>> 基本一致：固件就是这份代码，可以直接靠改参数解决")


def frame_line(t, rec_dir, n_show=10):
    print("==== 3) 图像实测线位置 vs cam_err ====")
    fs = sorted(glob.glob(os.path.join(rec_dir, "frames", "*.png")))
    if not fs:
        print("没有 frames/")
        return
    idx = np.linspace(0, len(fs) - 1, min(n_show, len(fs))).astype(int)
    print("帧  t_ms    cam_err  下方线列(x) 中心偏移(px)  图像均值")
    for k, i in enumerate(idx):
        a = np.array(Image.open(fs[i]).convert("L"), dtype=np.float32)
        h, w = a.shape
        # 下方 1/3 区域，按行找暗（黑线）像素的加权中心
        band = a[int(h * 0.72):int(h * 0.98), :]
        thr = (band.min() + band.max()) / 2.0
        dark = band < thr
        if dark.sum() > 20:
            xs = np.where(dark)[1]
            cx = xs.mean() * (188.0 / w)
        else:
            cx = float("nan")
        off = cx - 188.0 / 2
        e = t["err"][min(i, len(t["err"]) - 1)]
        print("%3d %7.0f  %+8.1f   %8.1f   %+8.1f   %6.0f"
              % (i, t["t_ms"][min(i, len(t["t_ms"]) - 1)], e, cx if cx == cx else -1, off if off == off else 0, a.mean()))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    rec = sys.argv[1]
    n_show = 10
    if "--frames" in sys.argv:
        n_show = int(sys.argv[sys.argv.index("--frames") + 1])
    t = load_telemetry(rec)
    stats(t)
    print()
    compare_replay(t)
    print()
    frame_line(t, rec, n_show)


if __name__ == "__main__":
    main()
