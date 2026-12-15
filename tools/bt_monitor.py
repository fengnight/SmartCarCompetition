#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
bt_monitor.py —— VisionTrack 图传调试台（蓝牙 SPP）
====================================================

图上看到的：
  · 逆透视（算法真正在用的）画面 + 绿/红边线 + 黄中线 + 青跟踪点 + 紫误差线
  · 左边线/右边线/中线的原始坐标
数值面板：
  · 误差 err / err_f、路段、丢线、转向、速度
  · 左/右轮：PWM 占空比 + 方向 + 目标速度
  · 帧率、视觉耗时、帧龄

用法：
  py tools\bt_monitor.py                  # 自动找串口，打开界面
  py tools\bt_monitor.py --auto           # 同上（脚本里用这个）
  py tools\bt_monitor.py COM4 --baud 460800
  py tools\bt_monitor.py --no-gui COM4    # 只打印 + 存 CSV
  py tools\bt_monitor.py --selftest       # 不接硬件自检
"""

import argparse
import base64
import csv
import math
import os
import struct
import sys
import time
import zlib

SOF0, SOF1 = 0xA5, 0x5A
T_TELEM, T_IMG_HEAD, T_IMG_DATA, T_EDGE, T_VISION = 0x01, 0x02, 0x03, 0x04, 0x05

LANE_NAMES = ["长直", "短线", "左弯", "右弯", "Z弯", "十字", "环岛", "斑马",
              "?", "断路", "丢线", "未知"]
MODE_NAMES = ["停车", "只视觉", "左轮", "右轮", "双轮", "闭环"]

# 数值帧 56 字节
TELEM_FMT = "<IIHH" + "8f" + "hh" + "8B"
TELEM_FIELDS = ["t_ms", "frames", "fps", "vis_us",
                "err", "err1", "err2", "err_f", "steer", "speed",
                "wheel_l", "wheel_r", "duty_l", "duty_r",
                "mode", "lane", "lost", "valid", "cam_ok", "circle",
                "age10", "rsv"]
TELEM_LEN = struct.calcsize(TELEM_FMT)

CSV_COLS = ["t_ms", "fps", "err", "err1", "err2", "lane", "lost", "valid",
            "steer", "speed", "duty_l", "duty_r", "vis_us", "mode",
            "err_f", "wheel_l", "wheel_r", "age_ms", "cam_ok", "circle"]


# ----------------------------------------------------------------------
# 协议
# ----------------------------------------------------------------------
def crc8(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def pack_frame(ftype, body):
    head = bytes([SOF0, SOF1, ftype, len(body) & 0xFF, (len(body) >> 8) & 0xFF])
    return head + body + bytes([crc8(head[2:] + body)])


def decode_rle(data, npix):
    out = bytearray()
    for b in data:
        q = b >> 4
        n = (b & 0x0F) + 1
        out.extend(bytes([q]) * n)
        if len(out) >= npix:
            break
    if len(out) < npix:
        out.extend(bytes(npix - len(out)))
    return bytes(out[:npix])


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.frames = 0
        self.bad = 0
        self.bytes_in = 0
        self.text = bytearray()      # 非帧的 ASCII（固件 printf 输出）

    def _keep_text(self, chunk):
        for b in chunk:
            if 32 <= b < 127 or b in (10, 13):
                self.text.append(b)
        if len(self.text) > 400:
            del self.text[:len(self.text) - 400]

    def feed(self, data):
        self.buf.extend(data)
        self.bytes_in += len(data)
        out = []
        while True:
            buf = self.buf
            i = buf.find(bytes([SOF0, SOF1]))
            if i < 0:
                if len(buf) > 1:
                    self._keep_text(bytes(buf[:len(buf) - 1]))
                    del buf[:len(buf) - 1]
                break
            if i > 0:
                self._keep_text(bytes(buf[:i]))
                del buf[:i]
            if len(buf) < 5:
                break
            ln = buf[3] | (buf[4] << 8)
            if ln > 1024:
                del buf[:1]
                self.bad += 1
                continue
            total = 5 + ln + 1
            if len(buf) < total:
                break
            body = bytes(buf[5:5 + ln])
            if crc8(bytes(buf[2:5]) + body) != buf[total - 1]:
                del buf[:1]
                self.bad += 1
                continue
            out.append((buf[2], body))
            del buf[:total]
            self.frames += 1
        return out


def parse_telem(body):
    if len(body) < TELEM_LEN:
        return None
    return dict(zip(TELEM_FIELDS, struct.unpack(TELEM_FMT, body[:TELEM_LEN])))


def parse_vision(body):
    if len(body) < 14:
        return None
    xs = struct.unpack("<6h", body[:12])
    return {"tgt": [(xs[0], xs[1]), (xs[2], xs[3]), (xs[4], xs[5])],
            "start_y": body[12], "circle_type": body[13]}


# ----------------------------------------------------------------------
# 串口
# ----------------------------------------------------------------------
def list_ports():
    ports = []
    try:
        from serial.tools import list_ports as lp  # type: ignore
        for p in lp.comports():
            ports.append(p.device)
        if ports:
            return sorted(set(ports))
    except Exception:
        pass
    if os.name == "nt":
        try:
            import winreg
            k = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
            i = 0
            while True:
                try:
                    _name, val, _typ = winreg.EnumValue(k, i)
                except OSError:
                    break
                ports.append(str(val))
                i += 1
        except OSError:
            pass
    return sorted(set(ports))


LOG_PATH = "bt_monitor.log"


def _log(msg):
    """任何异常/断线都记一笔，卡死后能查原因"""
    try:
        with open(LOG_PATH, "a", encoding="utf-8") as f:
            f.write(time.strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass


def open_port(port, baud):
    try:
        import serial  # type: ignore
        return serial.Serial(port, baud, timeout=0.05, write_timeout=0.5)
    except ImportError:
        pass
    if os.name != "nt":
        raise RuntimeError("没装 pyserial，且不是 Windows")

    import ctypes
    from ctypes import wintypes

    class DCB(ctypes.Structure):
        _fields_ = [
            ("DCBlength", wintypes.DWORD), ("BaudRate", wintypes.DWORD),
            ("fBinary", wintypes.DWORD, 1), ("fParity", wintypes.DWORD, 1),
            ("fOutxCtsFlow", wintypes.DWORD, 1), ("fOutxDsrFlow", wintypes.DWORD, 1),
            ("fDtrControl", wintypes.DWORD, 2), ("fDsrSensitivity", wintypes.DWORD, 1),
            ("fTXContinueOnXoff", wintypes.DWORD, 1), ("fOutX", wintypes.DWORD, 1),
            ("fInX", wintypes.DWORD, 1), ("fErrorChar", wintypes.DWORD, 1),
            ("fNull", wintypes.DWORD, 1), ("fRtsControl", wintypes.DWORD, 2),
            ("fAbortOnError", wintypes.DWORD, 1), ("fDummy2", wintypes.DWORD, 17),
            ("wReserved", wintypes.WORD), ("XonLim", wintypes.WORD),
            ("XoffLim", wintypes.WORD), ("ByteSize", wintypes.BYTE),
            ("Parity", wintypes.BYTE), ("StopBits", wintypes.BYTE),
            ("XonChar", ctypes.c_char), ("XoffChar", ctypes.c_char),
            ("ErrorChar", ctypes.c_char), ("EofChar", ctypes.c_char),
            ("EvtChar", ctypes.c_char), ("wReserved1", wintypes.WORD),
        ]

    class COMMTIMEOUTS(ctypes.Structure):
        _fields_ = [("ReadIntervalTimeout", wintypes.DWORD),
                    ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
                    ("ReadTotalTimeoutConstant", wintypes.DWORD),
                    ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
                    ("WriteTotalTimeoutConstant", wintypes.DWORD)]

    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    name = chr(92) * 2 + "." + chr(92) + port
    k32.CreateFileW.restype = wintypes.HANDLE
    h = k32.CreateFileW(name, 0x80000000 | 0x40000000, 0, None, 3, 0, None)
    if h == wintypes.HANDLE(-1).value or h is None:
        raise RuntimeError("打不开串口 " + port + "（被别的软件占用？）")

    # 接收缓冲开大一点：1.2KB/帧、10KB/s，默认 4KB 缓冲在界面卡顿时会溢出丢字节
    try:
        k32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
        k32.SetupComm.restype = wintypes.BOOL
        k32.SetupComm(h, wintypes.DWORD(65536), wintypes.DWORD(65536))
    except Exception:
        pass

    dcb = DCB()
    dcb.DCBlength = ctypes.sizeof(DCB)
    if not k32.BuildCommDCBW(ctypes.c_wchar_p("baud=%d parity=N data=8 stop=1" % baud), ctypes.byref(dcb)):
        raise RuntimeError("串口参数设置失败")
    if not k32.SetCommState(h, ctypes.byref(dcb)):
        raise RuntimeError("SetCommState 失败")
    to = COMMTIMEOUTS(0xFFFFFFFF, 0, 0, 0, 0)
    k32.SetCommTimeouts(h, ctypes.byref(to))
    k32.PurgeComm(h, 0x0001 | 0x0002)

    class WinPort:
        def read(self, n=4096):
            b = ctypes.create_string_buffer(n)
            got = wintypes.DWORD(0)
            k32.ReadFile(h, b, n, ctypes.byref(got), None)
            return b.raw[:got.value]

        def write(self, data):
            b = ctypes.create_string_buffer(bytes(data), len(data))
            put = wintypes.DWORD(0)
            k32.WriteFile(h, b, len(data), ctypes.byref(put), None)
            return put.value

        def close(self):
            k32.CloseHandle(h)

    return WinPort()


# ----------------------------------------------------------------------
# 渲染
# ----------------------------------------------------------------------
def make_png(w, h, rgb):
    """RGB → PNG 字节（Tk 8.6 的 PhotoImage 只认 PNG/GIF，不认 PPM）"""
    raw = bytearray()
    stride = w * 3
    for y in range(h):
        raw.append(0)
        raw += rgb[y * stride:(y + 1) * stride]

    def chunk(tag, data):
        c = tag + data
        return struct.pack(">I", len(data)) + c + struct.pack(">I", zlib.crc32(c) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(bytes(raw), 6))
            + chunk(b"IEND", b""))


def write_png(path, w, h, rgb):
    with open(path, "wb") as f:
        f.write(make_png(w, h, rgb))


def nib_to_gray(nibbles):
    return bytes(((q << 4) | q) for q in nibbles)


def render_gray(gray, gw, gh, out_w, out_h):
    rgb = bytearray(out_w * out_h * 3)
    for y in range(out_h):
        base = (y * gh // out_h) * gw
        row = bytearray()
        for x in range(out_w):
            v = gray[base + (x * gw // out_w)]
            row += bytes((v, v, v))
        rgb[y * out_w * 3:(y + 1) * out_w * 3] = row
    return out_w, out_h, rgb


def draw_edges(rgb, w, h, edges, grid_w=188, grid_h=120):
    l, r, c = edges

    def put(x, y, col):
        if 0 <= x < w and 0 <= y < h:
            o = (y * w + x) * 3
            rgb[o], rgb[o + 1], rgb[o + 2] = col

    def line(arr, col):
        for gy in range(grid_h):
            v = arr[gy]
            if v == 255:
                continue
            px = int(v * w / grid_w)
            py = int(gy * h / grid_h)
            for k in (-1, 0, 1):
                put(px + k, py, col)
                put(px, py + k, col)

    line(l, (0, 255, 0))
    line(r, (255, 60, 60))
    line(c, (255, 200, 0))


def draw_targets(rgb, w, h, pts, grid_w=188, grid_h=120):
    for (tx, ty) in pts:
        if tx < 0 or ty < 0:
            continue
        px = int(tx * w / grid_w)
        py = int(ty * h / grid_h)
        for d in range(-4, 5):
            for (x, y) in ((px + d, py), (px, py + d)):
                if 0 <= x < w and 0 <= y < h:
                    o = (y * w + x) * 3
                    rgb[o], rgb[o + 1], rgb[o + 2] = 0, 255, 255


# ----------------------------------------------------------------------
# 数据模型
# ----------------------------------------------------------------------
class State:
    def __init__(self):
        self.telem = None
        self.vision = None
        self.edges = None
        self.gray = None
        self.gw = self.gh = 0
        self.src = 1
        self.fid = -1
        self.expect = 0
        self.chunks = {}
        self.images = 0
        self.err_hist = []
        self.steer_hist = []

    def on_telem(self, t):
        self.telem = t
        self.err_hist.append(t["err"])
        self.steer_hist.append(t["steer"] * 100.0)
        if len(self.err_hist) > 600:
            self.err_hist.pop(0)
            self.steer_hist.pop(0)

    def on_head(self, body):
        if len(body) < 11:
            return
        w, h, bits, enc, src, cnt, fid = struct.unpack("<BBBBBHI", body[:11])
        self.gw, self.gh, self.src = w, h, src
        self.expect = cnt
        self.fid = fid
        self.chunks = {}

    def on_data(self, body):
        if len(body) < 2 or self.expect <= 0:
            return
        idx = struct.unpack("<H", body[:2])[0]
        self.chunks[idx] = body[2:]
        if len(self.chunks) >= self.expect:
            buf = bytearray()
            for i in range(self.expect):
                buf += self.chunks.get(i, b"")
            self.gray = nib_to_gray(decode_rle(bytes(buf), self.gw * self.gh))
            self.images += 1
            self.expect = 0
            self.chunks = {}

    def on_edges(self, body):
        n = 120
        if len(body) >= n * 3:
            self.edges = (list(body[0:n]), list(body[n:2 * n]), list(body[2 * n:3 * n]))

    def on_vision(self, body):
        v = parse_vision(body)
        if v:
            self.vision = v



def dir_text(v):
    if v > 0:
        return "前进 ▲"
    if v < 0:
        return "反转 ▼"
    return "停   ●"


# ----------------------------------------------------------------------
# 控制台模式
# ----------------------------------------------------------------------
def run_console(port, baud, csv_path, seconds):
    p = open_port(port, baud)
    print("已打开 %s @%d —— Ctrl+C 结束" % (port, baud))
    time.sleep(0.2)
    for ch in b"xbv":
        p.write(bytes([ch]))
        time.sleep(0.15)

    parser, st = Parser(), State()
    f = open(csv_path, "w", newline="", encoding="utf-8") if csv_path else None
    wr = csv.DictWriter(f, fieldnames=CSV_COLS) if f else None
    if wr:
        wr.writeheader()

    t0 = time.time()
    last = 0.0
    try:
        while True:
            data = p.read(4096)
            if not data:
                continue
            for ftype, body in parser.feed(data):
                if ftype == T_TELEM:
                    t = parse_telem(body)
                    if not t:
                        continue
                    st.on_telem(t)
                    if wr:
                        row = dict(t)
                        row["age_ms"] = t["age10"] * 10
                        wr.writerow({k: row.get(k, "") for k in CSV_COLS})
                    now = time.time()
                    if now - last > 0.25:
                        last = now
                        print("t=%7d fps=%2d err=%7.1f steer=%6.2f | L %+5d %-6s  R %+5d %-6s | %s" % (
                            t["t_ms"], t["fps"], t["err"], t["steer"],
                            t["duty_l"], dir_text(t["duty_l"]),
                            t["duty_r"], dir_text(t["duty_r"]),
                            LANE_NAMES[t["lane"]] if t["lane"] < len(LANE_NAMES) else "?"))
                elif ftype == T_IMG_HEAD:
                    st.on_head(body)
                elif ftype == T_IMG_DATA:
                    st.on_data(body)
                elif ftype == T_EDGE:
                    st.on_edges(body)
                elif ftype == T_VISION:
                    st.on_vision(body)
            if seconds and time.time() - t0 >= seconds:
                break
    except KeyboardInterrupt:
        print("\n用户结束")
    finally:
        try:
            p.close()
        except Exception:
            pass
        if f:
            f.close()
    print("帧 %d，坏帧 %d，图像 %d 张" % (parser.frames, parser.bad, st.images))


# ----------------------------------------------------------------------
# 图形界面
# ----------------------------------------------------------------------
BG = "#0f1419"
FG = "#dbe4ee"
ACC = "#39c0ed"
DIM = "#6b7a8c"


def demo_step(st, phase):
    """没有硬件也能验证界面：生成一张带弯道的假图 + 假数值"""
    import math as _m
    gw, gh = 94, 60
    gray = bytearray(gw * gh)
    cx = gw // 2 + int(18 * _m.sin(phase * 0.7))
    for y in range(gh):
        c = cx + int((gh - y) * 0.35 * _m.sin(phase))
        for x in range(gw):
            d = abs(x - c)
            gray[y * gw + x] = 20 if d < 4 else (200 + (x % 7) * 5)
    st.gray, st.gw, st.gh, st.src = bytes(gray), gw, gh, 1
    left = [max(0, min(187, cx + (gh - y) * 3 - 20)) if y > 3 else 255 for y in range(120)]
    right = [max(0, min(187, cx + (gh - y) * 3 + 20)) if y > 3 else 255 for y in range(120)]
    mid = [(l + r) // 2 if (l != 255 and r != 255) else 255 for l, r in zip(left, right)]
    st.edges = (left, right, mid)
    st.vision = {"tgt": [(mid[60], 60), (mid[40], 40), (mid[20], 20)], "start_y": 116, "circle_type": 0}
    st.images += 1
    st.fid += 1
    err = (cx - gw // 2) * 2.0
    t = dict(t_ms=int(time.time() * 1000) % 100000, frames=st.images, fps=31, vis_us=9000,
             err=err, err1=err * 0.8, err2=err * 1.2, err_f=err * 0.9,
             steer=max(-0.85, min(0.85, err / 60.0)), speed=0.55,
             wheel_l=0.7, wheel_r=0.4,
             duty_l=int(7000 * (1 + err / 200.0)), duty_r=int(5500 * (1 - err / 200.0)),
             mode=5, lane=2, lost=0, valid=1, cam_ok=1, circle=0, age10=1, rsv=0)
    st.on_telem(t)


def run_gui(port_hint, baud, csv_path, imgdir, auto, gui_test=False, demo=False):
    import tkinter as tk
    from tkinter import ttk

    VW, VH = 376, 240
    st = State()
    parser = Parser()
    os.makedirs(imgdir, exist_ok=True)

    st_conn = {"port": None, "port_handle": None, "wr": None, "fcsv": None,
               "msg": "", "baud": baud, "last_draw": 0.0, "last_save": 0.0,
               "need_image_since": 0.0, "last_nudge": 0.0, "last_rx": 0.0}

    root = tk.Tk()
    root.report_callback_exception = lambda *a: _log("Tk 回调异常: %r" % (a[1],))
    root.title("VisionTrack 图传调试台")
    root.configure(bg=BG)
    root.geometry("1000x640")

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except Exception:
        pass
    style.configure("TButton", padding=6, font=("Microsoft YaHei", 10))
    style.configure("TCombobox", padding=4)

    # ---------- 顶栏 ----------
    top = tk.Frame(root, bg=BG)
    top.pack(side="top", fill="x", padx=8, pady=6)

    def mkbtn(parent, text, cmd, width=8):
        b = tk.Button(parent, text=text, command=cmd, width=width,
                      bg="#1b2634", fg=FG, activebackground="#2a3a4d",
                      activeforeground="#fff", relief="flat",
                      font=("Microsoft YaHei", 10))
        return b

    tk.Label(top, text="串口", bg=BG, fg=DIM).pack(side="left")
    port_box = ttk.Combobox(top, width=10, values=list_ports())
    port_box.pack(side="left", padx=(4, 8))
    baud_box = ttk.Combobox(top, width=8, values=["115200", "230400", "460800"])
    baud_box.set(str(baud))
    baud_box.pack(side="left", padx=(0, 8))

    status_lbl = tk.Label(top, text="未连接", bg=BG, fg="#ffb74d",
                          font=("Microsoft YaHei", 10))
    status_lbl.pack(side="left", padx=8)

    # ---------- 中间 ----------
    mid = tk.Frame(root, bg=BG)
    mid.pack(side="top", fill="both", expand=True, padx=8)

    left = tk.Frame(mid, bg=BG)
    left.pack(side="left", anchor="n")
    canvas = tk.Canvas(left, width=VW, height=VH, bg="#000",
                       highlightthickness=1, highlightbackground="#2a3a4d")
    canvas.pack()
    info_lbl = tk.Label(left, text="", bg=BG, fg="#8fe388", anchor="w",
                        font=("Consolas", 9))
    info_lbl.pack(fill="x")
    diag_lbl = tk.Label(left, text="等待连接…", bg=BG, fg=DIM, anchor="w",
                        justify="left", wraplength=VW, font=("Consolas", 8))
    diag_lbl.pack(fill="x")
    wave = tk.Canvas(left, width=VW, height=96, bg="#0a0f14",
                     highlightthickness=1, highlightbackground="#2a3a4d")
    wave.pack(pady=(4, 0))

    right = tk.Frame(mid, bg=BG)
    right.pack(side="left", fill="both", expand=True, padx=(10, 0))

    vision_lbl = tk.Label(right, text="等待数据…", bg=BG, fg=FG, justify="left",
                          anchor="nw", font=("Consolas", 11))
    vision_lbl.pack(fill="x")

    # 两个电机面板
    def motor_panel(parent, title):
        f = tk.Frame(parent, bg="#141b23", highlightthickness=1,
                     highlightbackground="#2a3a4d")
        f.pack(fill="x", pady=4)
        head = tk.Label(f, text=title, bg="#141b23", fg=ACC, anchor="w",
                        font=("Microsoft YaHei", 10, "bold"))
        head.pack(fill="x", padx=6, pady=(4, 0))
        num = tk.Label(f, text="--", bg="#141b23", fg=FG, anchor="w",
                       font=("Consolas", 12))
        num.pack(fill="x", padx=6)
        bar = tk.Canvas(f, height=18, bg="#0a0f14", highlightthickness=0)
        bar.pack(fill="x", padx=6, pady=(2, 6))
        return f, num, bar

    mf_l, ml_l, mb_l = motor_panel(right, "左轮 LEFT")
    mf_r, ml_r, mb_r = motor_panel(right, "右轮 RIGHT")

    tip = tk.Label(right, text="", bg=BG, fg="#ffb74d", anchor="w",
                   font=("Microsoft YaHei", 9))
    tip.pack(fill="x")

    # ---------- 按钮 ----------
    bottom = tk.Frame(root, bg=BG)
    bottom.pack(side="bottom", fill="x", padx=8, pady=8)

    def send(ch):
        p = st_conn["port_handle"]
        if not p:
            st_conn["msg"] = "还没连接"
            return
        try:
            p.write(ch.encode() if isinstance(ch, str) else ch)
        except Exception as e:
            st_conn["msg"] = "发送失败: %s" % e

    for text, ch in (("停车 0", "0"), ("只视觉 1", "1"), ("闭环 5", "5")):
        mkbtn(bottom, text, lambda c=ch: send(c), 9).pack(side="left", padx=3)
    for text, ch in (("图 开/关", "v"), ("图源 IPM/RAW", "s"), ("分辨率", "g")):
        mkbtn(bottom, text, lambda c=ch: send(c), 12).pack(side="left", padx=3)
    mkbtn(bottom, "存图", lambda: save_png(), 7).pack(side="left", padx=3)
    mkbtn(bottom, "重发图", lambda: (send("V"), status_lbl.config(
        text="已强制打开图像(V)", fg=ACC)), 8).pack(side="left", padx=3)
    mkbtn(bottom, "诊断", lambda: show_diag(), 7).pack(side="left", padx=3)

    photo = {"img": None}

    # ---------- 连接 ----------
    def close_conn(msg="未连接"):
        p = st_conn["port_handle"]
        if p:
            try:
                p.close()
            except Exception:
                pass
        if st_conn["fcsv"]:
            try:
                st_conn["fcsv"].close()
            except Exception:
                pass
        st_conn.update(port_handle=None, fcsv=None, wr=None, port=None)
        status_lbl.config(text=msg, fg="#ffb74d")

    def open_conn(port, baud_val):
        close_conn()
        try:
            p = open_port(port, baud_val)
        except Exception as e:
            st_conn["msg"] = str(e)
            status_lbl.config(text="连接失败：%s" % e, fg="#ff5252")
            return False
        st_conn["port_handle"] = p
        st_conn["port"] = port
        st_conn["baud"] = baud_val
        parser.__init__()
        if csv_path:
            st_conn["fcsv"] = open(csv_path, "w", newline="", encoding="utf-8")
            st_conn["wr"] = csv.DictWriter(st_conn["fcsv"], fieldnames=CSV_COLS)
            st_conn["wr"].writeheader()
        status_lbl.config(text="已连接 %s @%d" % (port, baud_val), fg="#8fe388")
        # x=全关 → b/v=老固件的开关 → B/V=新固件的幂等强制开
        # （这样烧了旧固件也能用，烧了新固件更稳）
        for ch in b"xbvBV":
            send(bytes([ch]))
            time.sleep(0.12)
        st_conn["need_image_since"] = time.time() + 3.0
        st_conn["last_rx"] = time.time()
        _log("已连接 %s @%d" % (port, baud))
        return True

    def do_connect():
        port = port_box.get().strip()
        if not port:
            ports = list_ports()
            port_box["values"] = ports
            port = ports[0] if ports else ""
        if not port:
            status_lbl.config(text="没找到串口：先给蓝牙模块配对", fg="#ff5252")
            return
        try:
            b = int(baud_box.get())
        except ValueError:
            b = 115200
        open_conn(port, b)

    def do_scan():
        ports = list_ports()
        port_box["values"] = ports
        if ports:
            port_box.set(ports[0])
            status_lbl.config(text="找到 %d 个串口" % len(ports), fg=ACC)
        else:
            status_lbl.config(text="没有串口（蓝牙没配对？）", fg="#ff5252")

    def auto_connect():
        if st_conn.get("reconnecting"):
            return
        st_conn["reconnecting"] = True
        try:
            _auto_connect_impl()
        finally:
            st_conn["reconnecting"] = False

    def _auto_connect_impl():
        ports = list_ports()[:8]
        port_box["values"] = ports
        if not ports:
            status_lbl.config(text="没有串口：先在 Windows 蓝牙里配对模块", fg="#ff5252")
            return
        trials = [baud] if not auto else [115200, 460800, 230400]
        for bv in trials:
            for port in ports:
                status_lbl.config(text="正在扫描 %s @%d ..." % (port, bv), fg=ACC)
                root.update()
                try:
                    p = open_port(port, bv)
                except Exception:
                    continue
                pr = Parser()
                got = False
                try:
                    # 先看这个口有没有数据（固件默认会打 CSV/启动信息）
                    t0 = time.time()
                    any_data = False
                    while time.time() - t0 < 0.35:
                        d = p.read(2048)
                        if d:
                            any_data = True
                            break
                    if not any_data:
                        continue
                    for ch in b"xbvBV":
                        p.write(bytes([ch]))
                        time.sleep(0.08)
                    t0 = time.time()
                    while time.time() - t0 < 1.5:
                        d = p.read(4096)
                        if not d:
                            time.sleep(0.01)
                            continue
                        for ft, _body in pr.feed(d):
                            if ft == T_TELEM:
                                got = True
                                break
                        if got:
                            break
                except Exception:
                    got = False
                finally:
                    try:
                        p.close()
                    except Exception:
                        pass
                if got:
                    port_box.set(port)
                    baud_box.set(str(bv))
                    open_conn(port, bv)
                    return
        status_lbl.config(text="没扫到数据：检查波特率/接线，或手动选串口", fg="#ff5252")

    mkbtn(top, "连接", do_connect, 7).pack(side="left", padx=2)
    mkbtn(top, "断开", lambda: close_conn(), 7).pack(side="left", padx=2)
    mkbtn(top, "刷新", do_scan, 7).pack(side="left", padx=2)
    mkbtn(top, "自动找", auto_connect, 8).pack(side="left", padx=2)

    # ---------- 绘图 ----------
    def build_rgb():
        if st.gray is None:
            return None
        w, h, rgb = render_gray(st.gray, st.gw, st.gh, VW, VH)
        if st.edges:
            draw_edges(rgb, w, h, st.edges)
        if st.vision:
            draw_targets(rgb, w, h, st.vision["tgt"])
        t = st.telem
        if t:
            x = int((94.0 + t["err"]) * VW / 188.0)
            x = max(0, min(VW - 1, x))
            for y in range(0, VH, 6):
                for dy in range(3):
                    o = ((y + dy) * VW + x) * 3
                    if o + 2 < len(rgb):
                        rgb[o], rgb[o + 1], rgb[o + 2] = 255, 0, 255
        return w, h, rgb

    def draw_image():
        r = build_rgb()
        if not r:
            return
        w, h, rgb = r
        png = make_png(w, h, bytes(rgb))
        photo["img"] = tk.PhotoImage(data=base64.b64encode(png))
        canvas.delete("all")
        canvas.create_image(0, 0, image=photo["img"], anchor="nw")
        canvas.create_text(6, 6, anchor="nw", fill="#7f8", font=("Consolas", 9),
                           text="%s %dx%d  #%d" % ("IPM" if st.src else "RAW", st.gw, st.gh, st.fid))

    def draw_placeholder():
        """没图的时候别留一块纯黑，直接把原因写在画布上"""
        canvas.delete("all")
        if not st_conn["port_handle"]:
            msg = ("未连接\n\n1. 双击 一键启动图传.bat\n"
                   "2. 或右上角选 COM 口 -> 点 连接")
        elif parser.frames == 0:
            msg = ("收到 %d 字节，但还没有一个完整帧\n\n"
                   "· 波特率不对？（固件/模块/工具要一致）\n"
                   "· 或设备没在发二进制帧（没烧新固件？）\n"
                   "· 看下方文本输出有没有开机信息" % parser.bytes_in)
        elif st.images == 0:
            msg = ("已收到数值帧 %d 个，但没收到图像\n\n"
                   "· 固件里图像没打开：点按钮 '图 开/关' 或发 v\n"
                   "· 或图像帧被丢（坏帧 %d）" % (parser.frames, parser.bad))
        else:
            msg = "图像已收到但内容全黑：查摄像头/曝光，按 s 切 RAW 对比"
        canvas.create_text(VW // 2, VH // 2, text=msg, fill="#ffb74d",
                           justify="center", font=("Microsoft YaHei", 11))

    def draw_wave():
        wave.delete("all")
        if not st.err_hist:
            return
        n = min(len(st.err_hist), 300)
        errs = st.err_hist[-n:]
        sts = st.steer_hist[-n:]
        H, W = 96, VW
        wave.create_line(0, H // 2, W, H // 2, fill="#243040")
        for series, col in ((errs, "#4af"), (sts, "#f66")):
            pts = []
            for i, v in enumerate(series):
                x = i * (W / max(1, n - 1))
                y = H // 2 - max(-H // 2 + 2, min(H // 2 - 2, v * (H / 200.0)))
                pts += [x, y]
            if len(pts) >= 4:
                wave.create_line(*pts, fill=col, width=1)
        wave.create_text(4, 4, anchor="nw", fill="#889", font=("Consolas", 8),
                         text="err(蓝)   steer*100(红)")

    def draw_motor(num_lbl, bar, name, duty, target):
        num_lbl.config(text="%s   占空比 %+5.1f%%   目标 %.2f"
                       % (dir_text(duty), duty / 100.0, target))
        bar.delete("all")
        wbar = max(1, bar.winfo_width())
        bar.create_rectangle(0, 0, wbar, 18, fill="#0a0f14", outline="")
        frac = min(1.0, abs(duty) / 10000.0)
        color = "#ff7043" if duty < 0 else ("#66bb6a" if abs(duty) > 100 else "#546e7a")
        bar.create_rectangle(0, 2, int(wbar * frac), 16, fill=color, outline="")

    def update_panel():
        t = st.telem
        if not t:
            return
        lane = LANE_NAMES[t["lane"]] if t["lane"] < len(LANE_NAMES) else str(t["lane"])
        mode = MODE_NAMES[t["mode"]] if t["mode"] < len(MODE_NAMES) else str(t["mode"])
        v = st.vision
        tgt = ""
        if v:
            tgt = "  跟踪点 " + " ".join("(%d,%d)" % p for p in v["tgt"] if p[0] >= 0)
        vision_lbl.config(text=(
            "误差 err  %8.2f px   滤波 err_f %8.2f\n"
            "预瞄      %8.2f / %.2f\n"
            "路段 %-6s 丢线 %-3s 有效 %-3s\n"
            "转向 %+.2f   速度 %.2f   %s"
        ) % (t["err"], t["err_f"], t["err1"], t["err2"], lane,
             "是" if t["lost"] else "否", "是" if t["valid"] else "否",
             t["steer"], t["speed"], tgt))

        draw_motor(ml_l, mb_l, "L", t["duty_l"], t["wheel_l"])
        draw_motor(ml_r, mb_r, "R", t["duty_r"], t["wheel_r"])

        info_lbl.config(text="fps %2d   vis %4dus   age %4dms   模式 %s   %s"
                        % (t["fps"], t["vis_us"], t["age10"] * 10, mode,
                           "摄像头OK" if t["cam_ok"] else "摄像头异常"))

        txt = parser.text.decode("ascii", "ignore").replace("\r", "")
        last_text = [ln for ln in txt.split("\n") if ln.strip()][-1:] or [""]
        diag_lbl.config(text="收字节 %d | 数值帧 %d | 坏帧 %d | 图像 %d 张\n文本: %s"
                        % (parser.bytes_in, parser.frames, parser.bad, st.images,
                           last_text[0][:60]))

        if st_conn["msg"]:
            tip.config(text=st_conn["msg"])
            st_conn["msg"] = ""

    def save_png(path=None):
        r = build_rgb()
        if not r:
            status_lbl.config(text="还没有图像", fg="#ffb74d")
            return
        w, h, rgb = r
        if path is None:
            path = os.path.join(imgdir, "shot_%d.png" % int(time.time()))
        write_png(path, w, h, rgb)
        status_lbl.config(text="已存图 %s" % os.path.basename(path), fg=ACC)

    def show_diag():
        info = ("串口 %s @%d\n收到字节 %d\n完整帧 %d   坏帧 %d\n图像 %d 张   尺寸 %dx%d\n"
                "固件文本(最后一行): %s") % (
            st_conn["port"] or "未连接", st_conn["baud"], parser.bytes_in,
            parser.frames, parser.bad, st.images, st.gw, st.gh,
            (parser.text.decode("ascii", "ignore").strip().splitlines() or [""])[-1][:80])
        tip.config(text=info.replace("\n", "  |  ")[:300])
        print(info)

    def on_key(ev):
        k = ev.char.lower()
        if k in ("b", "v", "g", "s", "x", "h", "0", "1", "2", "3", "4", "5", "c", "p", "o"):
            send(k)
        elif k == "r":
            save_png()

    root.bind("<Key>", on_key)

    def _pump_once():
        p = st_conn["port_handle"]
        if p:
            try:
                data = p.read(4096)
            except Exception as e:
                data = b""
                st_conn["msg"] = "串口错误: %s" % e
            if data:
                st_conn["last_rx"] = time.time()
                for ftype, body in parser.feed(data):
                    if ftype == T_TELEM:
                        t = parse_telem(body)
                        if t:
                            st.on_telem(t)
                            wr = st_conn["wr"]
                            if wr:
                                row = dict(t)
                                row["age_ms"] = t["age10"] * 10
                                wr.writerow({k: row.get(k, "") for k in CSV_COLS})
                                try:
                                    st_conn["fcsv"].flush()
                                except Exception:
                                    pass
                    elif ftype == T_IMG_HEAD:
                        st.on_head(body)
                    elif ftype == T_IMG_DATA:
                        st.on_data(body)
                    elif ftype == T_EDGE:
                        st.on_edges(body)
                    elif ftype == T_VISION:
                        st.on_vision(body)

        now = time.time()

        if demo:
            if now - st_conn["last_draw"] > 0.15:
                demo_step(st, now)
            st_conn["port_handle"] = st_conn["port_handle"] or "DEMO"

        # 没有图像时把原因写画布上，别留黑屏
        if st.images == 0 and not demo:
            draw_placeholder()

        # 连上了却一直没图：每 4 秒幂等补发一次 V（不会把图像关掉）
        if st_conn["port_handle"] and parser.frames > 0 and st.images == 0:
            if not st_conn["need_image_since"]:
                st_conn["need_image_since"] = now + 3.0
            elif now > st_conn["need_image_since"] and now - st_conn["last_nudge"] > 4.0:
                st_conn["last_nudge"] = now
                send("V")
                status_lbl.config(text="只收到数值、没有图像：已自动重发 V", fg="#ffb74d")

        # ---- 看门狗：链路静默就记录，超时就重连（卡死自愈）----
        if st_conn["port_handle"] and not demo:
            idle = now - st_conn["last_rx"]
            if idle > 3.0:
                status_lbl.config(text="链路静默 %.0f 秒（收到 %d 字节）…" % (idle, parser.bytes_in),
                                  fg="#ff5252")
            if idle > 8.0:
                _log("链路静默 %.1fs，尝试重连（累计字节 %d）" % (idle, parser.bytes_in))
                st_conn["last_rx"] = now
                root.after(10, auto_connect)

        if now - st_conn["last_draw"] > 0.12:
            st_conn["last_draw"] = now
            update_panel()
            draw_image()
            draw_wave()
        if st.gray is not None and now - st_conn["last_save"] > 10.0:
            st_conn["last_save"] = now
            try:
                save_png(os.path.join(imgdir, "auto_%d.png" % int(now)))
            except Exception:
                pass

    def pump():
        """任何异常都不能让刷新循环停掉（否则界面看起来就是“卡死”）"""
        try:
            _pump_once()
        except Exception as e:
            _log("刷新异常: %r" % (e,))
            status_lbl.config(text="刷新异常，已自动恢复：%s" % e, fg="#ff5252")
        finally:
            root.after(20, pump)

    root.protocol("WM_DELETE_WINDOW", lambda: (close_conn(), root.destroy()))

    if gui_test:
        if demo:
            demo_step(st, 0.5)
        root.withdraw()
        state = {}

        def _finish():
            state["drawn"] = photo["img"] is not None
            state["items"] = len(canvas.find_all())
            root.destroy()

        root.after(1300, _finish)
        root.after(150, pump)
        root.mainloop()
        print("界面自检：窗口 OK，画布元素 %d 个，图像%s" %
              (state.get("items", 0), "已绘制" if state.get("drawn") else "未绘制"))
        if demo and not state.get("drawn"):
            raise RuntimeError("演示模式下没有画出图像")
        return

    if port_hint:
        port_box.set(port_hint)
        root.after(300, do_connect)
    elif auto:
        root.after(400, auto_connect)

    root.after(150, pump)
    root.mainloop()


# ----------------------------------------------------------------------
# 自检
# ----------------------------------------------------------------------
def selftest():
    st, parser = State(), Parser()
    t = dict(t_ms=12345, frames=678, fps=48, vis_us=9000,
             err=12.5, err1=8.0, err2=15.0, err_f=11.2, steer=0.25, speed=0.62,
             wheel_l=0.71, wheel_r=0.53, duty_l=7100, duty_r=5300,
             mode=5, lane=2, lost=0, valid=1, cam_ok=1, circle=0, age10=1, rsv=0)
    body = struct.pack(TELEM_FMT, *[t[k] for k in TELEM_FIELDS])
    got = parse_telem(body)
    assert got["duty_l"] == 7100 and got["err"] == 12.5, got
    assert TELEM_LEN == 56, TELEM_LEN

    gw, gh = 94, 60
    nib = bytearray()
    for y in range(gh):
        for x in range(gw):
            nib.append(1 if abs(x - gw // 2) < 6 else 14)
    enc = bytearray()
    i = 0
    while i < len(nib):
        q = nib[i]
        run = 1
        while i + run < len(nib) and nib[i + run] == q and run < 16:
            run += 1
        enc.append((q << 4) | (run - 1))
        i += run

    chunks = [bytes(enc[i:i + 96]) for i in range(0, len(enc), 96)]
    stream = pack_frame(T_IMG_HEAD, struct.pack("<BBBBBHI", gw, gh, 4, 1, 1, len(chunks), 1))
    for i, c in enumerate(chunks):
        stream += pack_frame(T_IMG_DATA, struct.pack("<H", i) + c)
    l = [0 if y < 20 else 255 for y in range(120)]
    r = [187 if y < 60 else 255 for y in range(120)]
    c = [60 + y % 10 if y < 80 else 255 for y in range(120)]
    stream += pack_frame(T_EDGE, bytes(l + r + c))
    stream += pack_frame(T_VISION, struct.pack("<6hBB", 94, 40, 94, 20, 94, 5, 60, 0))
    stream += pack_frame(T_TELEM, body)
    stream = b"CSV,1,48,0,0,0,0,0,1,0.0,0.6,0,0,9000,5\r\n" + stream

    for ftype, b2 in parser.feed(stream):
        if ftype == T_TELEM:
            st.on_telem(parse_telem(b2))
        elif ftype == T_IMG_HEAD:
            st.on_head(b2)
        elif ftype == T_IMG_DATA:
            st.on_data(b2)
        elif ftype == T_EDGE:
            st.on_edges(b2)
        elif ftype == T_VISION:
            st.on_vision(b2)

    assert st.gray is not None and len(st.gray) == gw * gh, "图像没还原"
    assert st.edges is not None and st.vision is not None, "叠加层没还原"
    w, h, rgb = render_gray(st.gray, gw, gh, 376, 240)
    draw_edges(rgb, w, h, st.edges)
    draw_targets(rgb, w, h, st.vision["tgt"])
    png = make_png(w, h, bytes(rgb))
    assert png[:8] == b"\x89PNG\r\n\x1a\n", "PNG 头不对"
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_bt_selftest.png")
    write_png(out, w, h, rgb)
    print("自检通过：帧 %d 坏帧 %d 图像 %d 张 %dx%d 编码 %d B 数值帧 %d B" %
          (parser.frames, parser.bad, st.images, gw, gh, len(enc), TELEM_LEN))
    print("示例图片：", out)
    print("串口列表：", list_ports() or "（没有）")


def main(argv):
    ap = argparse.ArgumentParser(description="VisionTrack 图传调试台")
    ap.add_argument("port", nargs="?", help="串口号，例如 COM4（不给就自动找）")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--auto", action="store_true", help="自动扫描串口并连接")
    ap.add_argument("--csv", default="bt_log.csv")
    ap.add_argument("--imgdir", default="bt_img")
    ap.add_argument("--no-gui", action="store_true")
    ap.add_argument("--seconds", type=int, default=0)
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--gui-test", action="store_true", help="只检查界面能否构建，不弹窗")
    ap.add_argument("--demo", action="store_true", help="假数据演示界面（不接车，验证界面/黑屏问题）")
    a = ap.parse_args(argv)

    if a.selftest:
        selftest()
        return

    if a.no_gui:
        if not a.port:
            ports = list_ports()
            if not ports:
                print("没有串口")
                return
            a.port = ports[0]
        try:
            run_console(a.port, a.baud, a.csv, a.seconds)
        except Exception as e:
            print("出错:", e)
        return

    try:
        run_gui(a.port, a.baud, a.csv, a.imgdir,
                (a.auto or not a.port) and not a.demo, gui_test=a.gui_test, demo=a.demo)
    except Exception as e:
        print("出错:", e)
        print("提示：1) 关掉串口助手/逐飞助手；2) 波特率三边一致；3) --selftest 自检")


if __name__ == "__main__":
    main(sys.argv[1:])
