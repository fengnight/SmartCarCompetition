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
import json
import math
import os
import struct
import sys
import tempfile
import threading
import time
import zlib
import shutil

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
RING_FIELDS = ["ring_state", "ring_side", "ring_mode", "ring_evid", "ring_ms", "ring_fault"]

CSV_COLS = ["t_ms", "fps", "err", "err1", "err2", "lane", "lost", "valid",
            "steer", "speed", "duty_l", "duty_r", "vis_us", "mode",
            "err_f", "wheel_l", "wheel_r", "age_ms", "cam_ok", "circle"] + RING_FIELDS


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
        self.lines = []              # 按 \n 切好的完整文本行（在线调参协议用）
        self._ln = bytearray()       # 还没收完的半行

    def _keep_text(self, chunk):
        for b in chunk:
            if 32 <= b < 127 or b in (10, 13):
                self.text.append(b)
                if b == 10:
                    self.lines.append(self._ln.decode("ascii", "ignore").strip())
                    self._ln = bytearray()
                    if len(self.lines) > 500:      # 没人取走时别无限长
                        del self.lines[:400]
                elif b != 13:
                    self._ln.append(b)
                    if len(self._ln) > 200:
                        del self._ln[:100]
        if len(self.text) > 400:
            del self.text[:len(self.text) - 400]

    def take_lines(self):
        """取走这一轮收到的完整文本行（调用后清空）"""
        out = self.lines
        self.lines = []
        return out

    def feed(self, data):
        self.buf.extend(data)
        self.bytes_in += len(data)
        out = []
        while True:
            buf = self.buf
            i = buf.find(bytes([SOF0, SOF1]))
            if i < 0:
                # 只有当最后 1 字节是帧头第一个字节（0xA5）时才留着等下一包，
                # 其余全当文本处理 —— 否则文本行会一直卡在缓冲区里延迟一行。
                keep = 1 if (len(buf) >= 1 and buf[-1] == SOF0) else 0
                n = len(buf) - keep
                if n > 0:
                    self._keep_text(bytes(buf[:n]))
                    del buf[:n]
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
    result = dict(zip(TELEM_FIELDS, struct.unpack(TELEM_FMT, body[:TELEM_LEN])))
    if len(body) >= 68:
        result.update(zip(RING_FIELDS, struct.unpack_from("<BbbbII", body, 56)))
    return result


def parse_vision(body):
    if len(body) < 14:
        return None
    xs = struct.unpack("<6h", body[:12])
    return {"tgt": [(xs[0], xs[1]), (xs[2], xs[3]), (xs[4], xs[5])],
            "start_y": body[12], "circle_type": body[13]}


# ----------------------------------------------------------------------
# 在线调参（和固件 code/param_store.c 的文本协议一一对应）
# ----------------------------------------------------------------------
def fmt_val(v, dot):
    try:
        return ("%." + str(int(dot)) + "f") % float(v)
    except (TypeError, ValueError):
        return str(v)


class ParamModel:
    """车端参数表 + 本地自动存档。

    固件回话（ASCII，每行以 \n 结尾）：
      @P    <序号> <名字> <当前值> <最小> <最大> <默认> <小数位>
      @PEND <个数> <有未存盘改动?> <Flash 里存过?>
      @OK   <名字> <车端夹过之后的值>
      @ERR  <原因>
      @SAVE ok|fail   @LOAD ok|none   @DEF ok   @AUTOSAVE ok|fail

    车端本来就会自动存 Flash（停车 1.5 秒后），这里再存一份 JSON 到电脑，
    这样“哪天调出来的最好”永远找得回来。
    """

    def __init__(self, root_dir="params"):
        self.root = root_dir
        self.items = []
        self.dirty = 0
        self.stored = 0
        self.last = ""
        self.n_ok = 0
        self.n_err = 0
        self._last_hash = ""

    def clear(self):
        self.items = []
        self.dirty = 0
        self.stored = 0

    def by_name(self, name):
        for it in self.items:
            if it and it["name"] == name:
                return it
        return None

    def on_line(self, line):
        """吃掉一条参数协议行；返回 True 表示这行属于调参协议"""
        if line.startswith("@P "):
            p = line[3:].split()
            if len(p) < 7:
                return True
            try:
                it = {"i": int(p[0]), "name": p[1], "val": float(p[2]),
                      "min": float(p[3]), "max": float(p[4]),
                      "def": float(p[5]), "dot": int(p[6])}
            except ValueError:
                return True
            while len(self.items) <= it["i"]:
                self.items.append(None)
            self.items[it["i"]] = it
            return True

        if line.startswith("@PEND"):
            p = line.split()
            self.dirty = int(p[2]) if len(p) > 2 else 0
            self.stored = int(p[3]) if len(p) > 3 else 0
            self.items = [x for x in self.items if x]
            return True

        if line.startswith("@OK"):
            p = line.split()
            if len(p) >= 3:
                it = self.by_name(p[1])
                if it:
                    try:
                        it["val"] = float(p[2])
                    except ValueError:
                        pass
            self.last = line
            self.n_ok += 1
            return True

        for key in ("@ERR", "@SAVE", "@LOAD", "@DEF", "@AUTOSAVE"):
            if line.startswith(key):
                self.last = line
                if key == "@ERR":
                    self.n_err += 1
                if key in ("@SAVE", "@AUTOSAVE") and "ok" in line:
                    self.dirty = 0
                    self.stored = 1
                return True
        return False

    def values(self):
        return {it["name"]: it["val"] for it in self.items if it}

    def save_local(self, tag=False):
        """存一份到电脑。tag=True 表示“这一刻参数调好了”，额外留一张带时间的快照。"""
        if not self.items:
            return None
        vals = self.values()
        h = json.dumps(vals, sort_keys=True)
        try:
            os.makedirs(self.root, exist_ok=True)
            data = {"time": time.strftime("%Y-%m-%d %H:%M:%S"),
                    "stored_in_flash": bool(self.stored),
                    "params": vals}
            path = os.path.join(self.root, "current.json")
            with open(path, "w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=1)
            if tag and h != self._last_hash:
                self._last_hash = h
                d = os.path.join(self.root, "snapshots")
                os.makedirs(d, exist_ok=True)
                sp = os.path.join(d, "params_%s.json" % time.strftime("%Y%m%d_%H%M%S"))
                with open(sp, "w", encoding="utf-8") as f:
                    json.dump(data, f, ensure_ascii=False, indent=1)
                return sp
        except Exception as e:
            print("保存参数存档失败:", e)
        return path


# 演示模式的假参数表（不接车也能把调参界面点明白）
DEMO_PARAMS = [
    ("kp",     0.0200, 0.0000, 0.1000, 0.0200, 4),
    ("kd",     0.0012, 0.0000, 0.0100, 0.0012, 4),
    ("diff",   0.8500, 0.1000, 1.5000, 0.8500, 2),
    ("vbase",  0.6200, 0.1000, 1.0000, 0.6200, 2),
    ("vturn",  0.3800, 0.1000, 1.0000, 0.3800, 2),
    ("vmin",   0.3000, 0.0000, 1.0000, 0.3000, 2),
    ("smax",   0.8500, 0.2000, 1.0000, 0.8500, 2),
    ("ratio",  160.00, 20.00, 250.00, 160.00, 0),
    ("black",  100.00, 20.00, 250.00, 100.00, 0),
]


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


def open_port(port, baud, timeout=0.05):
    try:
        import serial  # type: ignore
        return serial.Serial(port, baud, timeout=timeout, write_timeout=0.25)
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
        if bits != 4 or enc != 1 or not (1 <= w <= 188 and 1 <= h <= 120 and 1 <= cnt <= 256):
            self.expect = 0
            self.chunks.clear()
            return
        self.pending_geometry = w, h, src
        self.expect = cnt
        self.fid = fid
        self.chunks = {}

    def on_data(self, body):
        if len(body) < 2 or self.expect <= 0:
            return
        idx = struct.unpack("<H", body[:2])[0]
        if idx >= self.expect:
            return
        self.chunks[idx] = body[2:]
        if len(self.chunks) >= self.expect:
            buf = bytearray()
            for i in range(self.expect):
                buf += self.chunks.get(i, b"")
            w, h, src = self.pending_geometry
            if sum((b & 15) + 1 for b in buf) == w*h:
                self.gray = nib_to_gray(decode_rle(bytes(buf), w*h))
                self.gw, self.gh, self.src = w, h, src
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
            for ln in parser.take_lines():        # 调参命令的回话
                if ln.startswith("@"):
                    print(ln)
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


PLAYBACK_HTML = """<!doctype html>
<meta charset="utf-8">
<title>VisionTrack 回放</title>
<style>
body{background:#101418;color:#dfe6ee;font-family:Consolas,monospace;margin:16px}
#v{image-rendering:pixelated;width:376px;height:240px;background:#000;border:1px solid #2a3a4d}
#panel{display:inline-block;vertical-align:top;margin-left:16px;line-height:1.6}
button{background:#1b2634;color:#dfe6ee;border:0;padding:6px 14px;margin:6px 6px 0 0;cursor:pointer}
input[type=range]{width:376px;margin-top:8px}
select{background:#1b2634;color:#dfe6ee;border:0;padding:4px}
</style>
<img id="v" src="">
<div id="panel"><div id="info"></div></div>
<div>
<button id="p">播放 / 暂停</button>
<button id="r">回到开头</button>
速度 <select id="sp"><option value="1">1x</option><option value="2">2x</option><option value="4">4x</option></select>
</div>
<input id="s" type="range" min="0" max="0" value="0">
<div id="meta" style="margin-top:8px;color:#889"></div>
<script>
var F = __DATA__;
var i = 0, playing = true, timer = null, speed = 1;
function show(k){
  if (!F.length) return;
  if (k < 0) k = 0;
  if (k >= F.length) k = F.length - 1;
  i = k;
  var f = F[i];
  document.getElementById('v').src = f.file;
  document.getElementById('info').innerHTML =
    '帧 ' + (i+1) + ' / ' + F.length + '<br>' +
    't = ' + f.t_ms + ' ms<br>' +
    'err = ' + f.err + '<br>' +
    'err_f = ' + f.err_f + '<br>' +
    'steer = ' + f.steer + '<br>' +
    'speed = ' + f.speed + '<br>' +
    'duty = ' + f.duty_l + ' / ' + f.duty_r + '<br>' +
    'lane = ' + f.lane + '   lost = ' + f.lost + '<br>' +
    'fps = ' + f.fps;
  document.getElementById('s').value = i;
}
function step(){
  if (!playing || !F.length) return;
  if (i + 1 >= F.length) { playing = false; return; }
  var dt = (F[i+1].t_ms - F[i].t_ms) / speed;
  if (!(dt > 30)) dt = 30;
  if (dt > 800) dt = 800;
  timer = setTimeout(function(){ show(i+1); step(); }, dt);
}
document.getElementById('p').onclick = function(){ playing = !playing; if (playing) step(); else clearTimeout(timer); };
document.getElementById('r').onclick = function(){ clearTimeout(timer); show(0); playing = true; step(); };
document.getElementById('sp').onchange = function(){ speed = parseFloat(this.value); };
document.getElementById('s').max = Math.max(0, F.length - 1);
document.getElementById('s').oninput = function(){ clearTimeout(timer); playing = false; show(parseInt(this.value)); };
document.getElementById('meta').innerText = '共 ' + F.length + ' 帧，时间轴按记录时刻还原';
show(0); step();
</script>
"""


class Recorder:
    """行车记录仪：一次运行一个文件夹，存 画面帧 + 数值 + 事件 + 回放网页"""

    def __init__(self, root_dir="records"):
        self.dir = os.path.abspath(os.path.join(root_dir, time.strftime("%Y%m%d_%H%M%S") + "_%03d" % (time.time_ns() // 1000000 % 1000)))
        self.fdir = os.path.join(self.dir, "frames")
        os.makedirs(self.fdir, exist_ok=True)
        self.rows = []
        self.events = []
        self.n = 0
        self.t0 = time.time()
        self.telem_path = os.path.join(self.dir, "telemetry.csv")
        with open(self.telem_path, "w", newline="", encoding="utf-8") as f:
            csv.DictWriter(f, fieldnames=CSV_COLS).writeheader()
        self.ev("开始记录")

    def on_telem(self, t):
        row = dict(t, age_ms=t["age10"] * 10)
        with open(self.telem_path, "a", newline="", encoding="utf-8") as f:
            csv.DictWriter(f, fieldnames=CSV_COLS, extrasaction="ignore").writerow(row)

    def ev(self, msg):
        line = "%s  %s" % (time.strftime("%H:%M:%S"), msg)
        self.events.append(line)
        _log("REC " + msg)

    def add(self, w, h, rgb, t):
        name = "frames/f%05d.png" % self.n
        try:
            write_png(os.path.join(self.dir, name), w, h, bytes(rgb))
        except Exception as e:
            self.ev("写帧失败: %r" % (e,))
            return
        row = {"file": name}
        for k in ("t_ms", "err", "err_f", "steer", "speed", "lane",
                  "lost", "valid", "duty_l", "duty_r", "fps"):
            row[k] = (t or {}).get(k, "")
        self.rows.append(row)
        self.n += 1

    def finish(self):
        try:
            self.ev("结束记录，共 %d 帧" % self.n)
            with open(os.path.join(self.dir, "events.log"), "w", encoding="utf-8") as f:
                f.write("\n".join(self.events) + "\n")
            html = PLAYBACK_HTML.replace("__DATA__", json.dumps(self.rows, ensure_ascii=False))
            with open(os.path.join(self.dir, "playback.html"), "w", encoding="utf-8") as f:
                f.write(html)
        except Exception as e:
            _log("结束记录出错: %r" % (e,))
        return self.dir


def run_gui(port_hint, baud, csv_path, imgdir, auto, gui_test=False, demo=False,
            rec_dir="records", record_on=True, param_dir="params"):
    import tkinter as tk
    from tkinter import ttk

    VW, VH = 376, 240
    st = State()
    parser = Parser()
    os.makedirs(imgdir, exist_ok=True)

    st_conn = {"port": None, "port_handle": None, "wr": None, "fcsv": None,
               "msg": "", "baud": baud, "last_draw": 0.0, "last_save": 0.0,
               "need_image_since": 0.0, "last_nudge": 0.0, "last_rx": 0.0,
               "rec": None, "rec_fid": -1, "scanning": False, "scan_result": None,
               "last_demo": 0.0,
               # ---- 在线调参 ----
               "params": ParamModel(param_dir), "pend": {},
               "param_win": None, "param_rebuild_fn": None, "param_rebuild": False,
               "param_msg_lbl": None}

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

    # ---------- 在线调参 ----------
    def demo_param_command(txt):
        """演示模式：不接车也能把调参面板点明白"""
        pm = st_conn["params"]
        cmd = txt.strip()
        lines = []
        if cmd == "?":
            for i, (n, v, lo, hi, df, dot) in enumerate(DEMO_PARAMS):
                lines.append("@P %d %s %s %s %s %s %d"
                             % (i, n, fmt_val(v, dot), fmt_val(lo, dot),
                                fmt_val(hi, dot), fmt_val(df, dot), dot))
            lines.append("@PEND %d 0 1" % len(DEMO_PARAMS))
        elif cmd.startswith("P") and "=" in cmd:
            n, v = cmd[1:].split("=", 1)
            it = pm.by_name(n)
            if it:
                try:
                    it["val"] = float(v)
                except ValueError:
                    pass
                lines.append("@OK %s %s" % (n, fmt_val(it["val"], it["dot"])))
            else:
                lines.append("@ERR unknown %s" % n)
        elif cmd == "S":
            lines.append("@SAVE ok %d" % len(pm.items))
        elif cmd == "L":
            lines.append("@LOAD ok")
        elif cmd == "R":
            for it in pm.items:
                it["val"] = it["def"]
            lines.append("@DEF ok")
        for ln in lines:
            pm.on_line(ln)
        if any(x.startswith("@PEND") or x.startswith("@DEF") for x in lines):
            st_conn["param_rebuild"] = True
        if any(x.startswith("@SAVE") for x in lines):
            pm.save_local(tag=True)

    def send_param(txt):
        if st_conn["port_handle"] == "DEMO":
            demo_param_command(txt)
            return
        send(txt)

    def open_param_win():
        pm = st_conn["params"]
        win = st_conn["param_win"]
        if win is not None:
            try:
                win.deiconify()
                win.lift()
                return
            except Exception:
                st_conn["param_win"] = None

        win = tk.Toplevel(root)
        win.title("在线调参 · 调完自动存到车上 Flash")
        win.configure(bg=BG)
        win.geometry("660x580")
        st_conn["param_win"] = win

        bar = tk.Frame(win, bg=BG)
        bar.pack(side="top", fill="x", padx=8, pady=6)
        msg = tk.Label(win, text="", bg=BG, fg=DIM, anchor="w",
                       font=("Microsoft YaHei", 9))
        msg.pack(side="top", fill="x", padx=10, pady=(0, 4))
        st_conn["param_msg_lbl"] = msg

        body = tk.Frame(win, bg=BG)
        body.pack(fill="both", expand=True, padx=8, pady=(0, 8))
        cv = tk.Canvas(body, bg=BG, highlightthickness=0)
        vsb = tk.Scrollbar(body, orient="vertical", command=cv.yview)
        inner = tk.Frame(cv, bg=BG)
        cv.create_window((0, 0), window=inner, anchor="nw")
        cv.configure(yscrollcommand=vsb.set)
        cv.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")
        inner.bind("<Configure>", lambda e: cv.configure(scrollregion=cv.bbox("all")))

        def wheel(ev):
            cv.yview_scroll(int(-ev.delta / 120), "units")

        cv.bind("<Enter>", lambda e: win.bind_all("<MouseWheel>", wheel))
        cv.bind("<Leave>", lambda e: win.unbind_all("<MouseWheel>"))

        def close_param_win():
            st_conn["param_win"] = None
            st_conn["param_rebuild_fn"] = None
            st_conn["param_msg_lbl"] = None
            try:
                win.unbind_all("<MouseWheel>")
            except Exception:
                pass
            try:
                win.destroy()
            except Exception:
                pass

        win.protocol("WM_DELETE_WINDOW", close_param_win)

        def on_scale(name, v, lbl, dot):
            v = float(v)
            lbl.config(text=fmt_val(v, dot))
            it = pm.by_name(name)
            if it and abs(it["val"] - v) < 1e-12:
                return                  # 只是重建面板时的 set()，不用发
            st_conn["pend"][name] = (v, time.time())

        def rebuild():
            for w in inner.winfo_children():
                w.destroy()
            if not pm.items:
                tk.Label(inner, text="还没有参数表。\n先连上车，再点上面的『读参数』。",
                         bg=BG, fg=DIM, justify="left",
                         font=("Microsoft YaHei", 10)).pack(anchor="w", pady=14, padx=6)
                return
            for it in pm.items:
                if not it:
                    continue
                row = tk.Frame(inner, bg="#141b23")
                row.pack(fill="x", pady=1)
                tk.Label(row, text=it["name"], width=7, anchor="w", bg="#141b23",
                         fg=ACC, font=("Consolas", 10, "bold")).pack(side="left", padx=(6, 0))
                lbl = tk.Label(row, text=fmt_val(it["val"], it["dot"]), width=9,
                               anchor="e", bg="#141b23", fg=FG,
                               font=("Consolas", 10))
                lbl.pack(side="right", padx=(0, 6))
                span = max(it["max"] - it["min"], 1e-9)
                res = max(span / 200.0, 10.0 ** (-int(it["dot"])))
                sc = tk.Scale(row, from_=it["min"], to=it["max"], resolution=res,
                              orient="horizontal", showvalue=0, length=380,
                              bg="#141b23", fg=FG, troughcolor="#0a0f14",
                              highlightthickness=0, sliderlength=14, bd=0,
                              command=lambda v, n=it["name"], lb=lbl, d=it["dot"]:
                                      on_scale(n, v, lb, d))
                sc.pack(side="left", fill="x", expand=True, padx=6)
                sc.set(it["val"])

        def do_read():
            pm.clear()
            st_conn["pend"].clear()
            send_param("?\n")
            msg.config(text="正在读车端参数…", fg="#ffb74d")

        def do_send_all():
            items = [it for it in pm.items if it]
            if not items:
                msg.config(text="还没有参数表，先点『读参数』", fg="#ffb74d")
                return
            msg.config(text="正在下发 %d 个参数…" % len(items), fg="#ffb74d")

            def step(i=0):
                # 一个个发、隔 25ms：车上串口环形缓冲很小，一口气灌进去会丢命令
                if i >= len(items):
                    msg.config(text="已把 %d 个参数下发给车" % len(items), fg=ACC)
                    return
                it = items[i]
                send_param("P%s=%s\n" % (it["name"], fmt_val(it["val"], it["dot"])))
                root.after(25, lambda: step(i + 1))

            step()

        def do_save():
            send_param("S\n")
            msg.config(text="让车端立刻把参数存进 Flash…", fg="#ffb74d")

        def do_reset():
            send_param("R\n")
            msg.config(text="已让车端恢复编译默认值…", fg="#ffb74d")

        def do_snapshot():
            p = pm.save_local(tag=True)
            msg.config(text=("已存档：%s" % p) if p else "还没有参数可存", fg=ACC)

        mkbtn(bar, "读参数", do_read, 8).pack(side="left", padx=3)
        mkbtn(bar, "全部下发", do_send_all, 9).pack(side="left", padx=3)
        mkbtn(bar, "立即存Flash", do_save, 11).pack(side="left", padx=3)
        mkbtn(bar, "恢复默认", do_reset, 9).pack(side="left", padx=3)
        mkbtn(bar, "存档快照", do_snapshot, 9).pack(side="left", padx=3)

        st_conn["param_rebuild_fn"] = rebuild
        rebuild()

    for text, ch in (("停车 0", "0"), ("只视觉 1", "1"), ("闭环 5", "5")):
        mkbtn(bottom, text, lambda c=ch: send(c), 9).pack(side="left", padx=3)
    for text, ch in (("图 开/关", "v"), ("图源 IPM/RAW", "s"), ("分辨率", "g")):
        mkbtn(bottom, text, lambda c=ch: send(c), 12).pack(side="left", padx=3)
    def toggle_rec():
        if st_conn["rec"]:
            d = st_conn["rec"].finish()
            st_conn["rec"] = None
            rec_btn.config(text="录制 ●")
            status_lbl.config(text="记录已保存：%s" % d, fg=ACC)
            _log("记录保存到 " + d)
        else:
            st_conn["rec"] = Recorder(rec_dir)
            st_conn["rec_fid"] = -1
            rec_btn.config(text="录制 ■")

    record_bar = tk.Frame(root, bg=BG)
    record_bar.pack(side="bottom", fill="x", padx=8)
    rec_btn = mkbtn(record_bar, "录制 ●", toggle_rec, 8)
    rec_btn.pack(side="left", padx=3)
    mkbtn(record_bar, "打开记录夹",
          lambda: (os.startfile(rec_dir) if (os.name == "nt" and os.path.isdir(rec_dir)) else None),
          11).pack(side="left", padx=3)
    mkbtn(bottom, "存图", lambda: save_png(), 7).pack(side="left", padx=3)
    mkbtn(bottom, "重发图", lambda: (send("V"), status_lbl.config(
        text="已强制打开图像(V)", fg=ACC)), 8).pack(side="left", padx=3)
    mkbtn(bottom, "诊断", lambda: show_diag(), 7).pack(side="left", padx=3)
    mkbtn(bottom, "调参", open_param_win, 7).pack(side="left", padx=3)

    photo = {"img": None}

    # ---------- 连接 ----------
    def close_conn(msg="未连接", preserve=False):
        if not preserve:
            st_conn["retry"] = None
        if st_conn["rec"] and not preserve:
            try:
                d = st_conn["rec"].finish()
                _log("断开时保存记录: " + d)
            except Exception:
                pass
            st_conn["rec"] = None
            rec_btn.config(text="录制 ●")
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

    def open_conn(port, baud_val, retry=False):
        close_conn(preserve=retry)
        try:
            p = open_port(port, baud_val, timeout=0)
        except Exception as e:
            st_conn["msg"] = str(e)
            status_lbl.config(text="连接失败：%s" % e, fg="#ff5252")
            return False
        st_conn["port_handle"] = p
        st_conn["port"] = port
        st_conn["baud"] = baud_val
        parser.__init__()
        st.expect = 0
        st.chunks.clear()
        st.gray = None
        st_conn["image_base"] = st.images
        st_conn["retry"] = None
        if csv_path:
            try:
                append = retry and os.path.isfile(csv_path) and os.path.getsize(csv_path)
                st_conn["fcsv"] = open(csv_path, "a" if append else "w", newline="", encoding="utf-8")
                st_conn["wr"] = csv.DictWriter(st_conn["fcsv"], fieldnames=CSV_COLS)
                if not append:
                    st_conn["wr"].writeheader()
            except OSError as e:
                _log("CSV 打开失败: %r" % e)
        status_lbl.config(text="已连接 %s @%d" % (port, baud_val), fg="#8fe388")
        # x=全关 → b/v=老固件的开关 → B/V=新固件的幂等强制开
        # （这样烧了旧固件也能用，烧了新固件更稳）
        def init_command(ch):
            if st_conn["port_handle"] is p:
                send(bytes([ch]))

        for index, ch in enumerate(b"xbvBV"):
            root.after(index * 120, init_command, ch)
        st_conn["need_image_since"] = time.time() + 3.0
        st_conn["last_rx"] = time.time()
        _log("已连接 %s @%d" % (port, baud))
        if retry and st_conn["rec"]:
            st_conn["rec"].ev("串口已重新打开 " + port)
        if record_on and not retry:
            try:
                st_conn["rec"] = Recorder(rec_dir)
                st_conn["rec_fid"] = -1
                rec_btn.config(text="录制 ■")
                st_conn["rec"].ev("连接 %s @%d" % (port, baud))
            except Exception as e:
                _log("启动录制失败: %r" % (e,))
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
        """扫描放在后台线程里做：界面绝不卡住（这也是以前“断开就死”的原因）"""
        if st_conn.get("scanning"):
            return
        ports = list_ports()[:8]
        port_box["values"] = ports
        if not ports:
            status_lbl.config(text="没有串口：先在 Windows 蓝牙里配对模块", fg="#ff5252")
            return
        st_conn["scanning"] = True
        st_conn["scan_result"] = None
        status_lbl.config(text="正在后台扫描串口…", fg=ACC)
        trials = [baud] if not auto else [115200, 460800, 230400]

        def worker():
            found = None
            for bv in trials:
                for port in ports:
                    try:
                        p = open_port(port, bv)
                    except Exception:
                        continue
                    got = False
                    try:
                        t0 = time.time()
                        any_data = False
                        while time.time() - t0 < 0.35:
                            if p.read(2048):
                                any_data = True
                                break
                        if any_data:
                            for ch in b"xbvBV":
                                p.write(bytes([ch]))
                                time.sleep(0.08)
                            t0 = time.time()
                            pr = Parser()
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
                        found = (port, bv)
                        break
                if found:
                    break
            st_conn["scan_result"] = found or ("", 0)

        threading.Thread(target=worker, daemon=True).start()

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
        corner = t.get("rsv", 0)
        if corner & 3:
            tgt += "  %s %s" % ("L" if corner & 4 else "R", ("", "approach", "corner", "clear")[corner & 3])
        if 'ring_state' in t:
            phase = ('待机','确认','入环','环内','出环','冷却')[t['ring_state'] % 6]
            side_name = {-1: "左", 0: "无", 1: "右"}
            evidence = side_name.get(t["ring_evid"], "未知")
            active_side = side_name.get(t["ring_side"], "未知")
            tgt += (f"\n环岛候选 {evidence}  控制 {phase} / {active_side}"
                    f"  {t['ring_ms']}ms  超时 {t['ring_fault']}")
        else:
            tgt += "\n环岛候选未收到扩展遥测"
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
        elif k == "t":
            open_param_win()

    root.bind("<Key>", on_key)

    def retry_link(reason):
        port, bv = st_conn["port"], st_conn["baud"]
        _log(reason)
        if st_conn["rec"]:
            st_conn["rec"].ev(reason)
        close_conn(reason, preserve=True)
        st_conn["retry"] = (port, bv, time.monotonic() + 1.0)

    def _pump_once():
        retry = st_conn.get("retry")
        if retry and time.monotonic() >= retry[2]:
            port, bv, _ = retry
            if not open_conn(port, bv, retry=True):
                st_conn["retry"] = (port, bv, time.monotonic() + 3.0)
        p = st_conn["port_handle"]
        if p and not demo:
            try:
                data = p.read(4096)
            except Exception as e:
                data = b""
                retry_link("串口读取失败，正在重连: %s" % e)
            if data:
                st_conn["last_rx"] = time.time()
                for ftype, body in parser.feed(data):
                    if ftype == T_TELEM:
                        t = parse_telem(body)
                        if t:
                            st.on_telem(t)
                            if st_conn["rec"]:
                                try:
                                    st_conn["rec"].on_telem(t)
                                except OSError as e:
                                    st_conn["rec"].ev("遥测写入失败: %r" % e)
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

        # ---- 在线调参：解析车端回话 + 把滑条改动去抖后下发 ----
        pm = st_conn["params"]
        for line in parser.take_lines():
            if not pm.on_line(line):
                continue
            if line.startswith("@PEND"):
                st_conn["param_rebuild"] = True
            if (line.startswith("@SAVE") or line.startswith("@AUTOSAVE")) and "ok" in line:
                pm.save_local(tag=True)      # 车端存进 Flash 的这一刻，电脑也留一张快照
        pend = st_conn["pend"]
        if pend and not st_conn["port_handle"]:
            pend.clear()
            st_conn["msg"] = "没连上车，这次参数改动没发出去"
        if pend:
            now_t = time.time()
            for name, (val, ts) in list(pend.items()):
                if now_t - ts < 0.25:        # 拖动时别一个格一个格地发，停 0.25 秒才发
                    continue
                del pend[name]
                it = pm.by_name(name)
                dot = it["dot"] if it else 2
                send_param("P%s=%s\n" % (name, fmt_val(val, dot)))
                if it:
                    it["val"] = float(val)
                pm.save_local()
        fn = st_conn["param_rebuild_fn"]
        if fn is not None:
            if st_conn["param_rebuild"]:
                st_conn["param_rebuild"] = False
                try:
                    fn()
                except Exception as e:
                    _log("调参面板重建失败: %r" % (e,))
            lbl = st_conn["param_msg_lbl"]
            if lbl is not None:
                try:
                    txt = "参数 %d 个 | %s | %s" % (
                        len(pm.items),
                        "车端已存 Flash" if pm.stored else "车端还没存 Flash",
                        pm.last or "—")
                    lbl.config(text=txt[:120])
                except Exception:
                    pass

        now = time.time()

        # 后台扫描的结果在这里落地（必须在主线程操作 Tk）
        res = st_conn.get("scan_result")
        if res is not None:
            st_conn["scan_result"] = None
            st_conn["scanning"] = False
            rport, rbaud = res
            if rport:
                port_box.set(rport)
                baud_box.set(str(rbaud))
                open_conn(rport, rbaud)
            else:
                status_lbl.config(text="没扫到数据：检查波特率/接线，或手动选口", fg="#ff5252")

        if demo:
            if now - st_conn["last_demo"] > 0.15:
                st_conn["last_demo"] = now
                demo_step(st, now)
            st_conn["port_handle"] = st_conn["port_handle"] or "DEMO"

        # 没有图像时把原因写画布上，别留黑屏
        if st.images == 0 and not demo:
            draw_placeholder()

        # 连上了却一直没图：每 4 秒幂等补发一次 V（不会把图像关掉）
        if st_conn["port_handle"] and parser.frames > 0 and st.images == st_conn.get("image_base", 0):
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
                retry_link("链路静默，正在重连 " + st_conn["port"])

        if now - st_conn["last_draw"] > 0.12:
            st_conn["last_draw"] = now
            update_panel()
            draw_image()
            draw_wave()
            # 行车记录：每来一帧新图存一张（带叠加层），回放时能看清当时算法看到的画面
            if st_conn["rec"] is not None and st.gray is not None and st.images != st_conn["rec_fid"]:
                st_conn["rec_fid"] = st.images
                r = build_rgb()
                if r:
                    st_conn["rec"].add(r[0], r[1], r[2], st.telem)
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
        tmp_rec = None
        if demo:
            demo_step(st, 0.5)
            tmp_rec = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_rec_guitest")
            shutil.rmtree(tmp_rec, ignore_errors=True)
            os.makedirs(tmp_rec, exist_ok=True)
            st_conn["rec"] = Recorder(tmp_rec)
            st_conn["rec_fid"] = -1
            # 顺带把在线调参窗口也建一遍，保证 Tk 代码没有拼错的地方
            st_conn["port_handle"] = "DEMO"
            send_param("?\n")
            open_param_win()
        root.withdraw()
        state = {"params": len(st_conn["params"].items)}

        def _finish():
            state["drawn"] = photo["img"] is not None
            state["items"] = len(canvas.find_all())
            if st_conn["rec"]:
                state["recn"] = st_conn["rec"].n
                st_conn["rec"].finish()
                st_conn["rec"] = None
            root.destroy()

        root.after(1300, _finish)
        root.after(150, pump)
        root.mainloop()
        print("界面自检：窗口 OK，画布元素 %d 个，图像%s 录制 %d 帧" %
              (state.get("items", 0), "已绘制" if state.get("drawn") else "未绘制",
               state.get("recn", 0)))
        if demo and not state.get("drawn"):
            raise RuntimeError("演示模式下没有画出图像")
        if demo and not state.get("recn"):
            raise RuntimeError("演示模式下没有录到帧")
        if demo and not state.get("params"):
            raise RuntimeError("演示模式下调参面板没有参数表")
        if tmp_rec:
            shutil.rmtree(tmp_rec, ignore_errors=True)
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
    ext = parse_telem(body + struct.pack("<BbbbII", 3,-1,-1,0,123,4))
    assert ext["ring_side"] == -1 and ext["ring_ms"] == 123 and ext["ring_fault"] == 4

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

    # 在线调参协议自检（和固件 param_store.c 的文本格式一致）
    p2 = Parser()
    p2.feed(b"@P 0 kp 0.0200 0.0000 0.1000 0.0200 4\r\n")
    p2.feed(b"@P 1 ratio 160 20 250 160 0\r\n")
    p2.feed(b"@PEND 2 0 1\r\n")
    lines = p2.take_lines()
    assert len(lines) == 3 and lines[0] == "@P 0 kp 0.0200 0.0000 0.1000 0.0200 4", lines

    pdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_param_selftest")
    os.makedirs(pdir, exist_ok=True)
    pm = ParamModel(pdir)
    try:
        for ln in lines:
            assert pm.on_line(ln), ln
        assert len(pm.items) == 2, pm.items
        assert pm.items[1]["name"] == "ratio" and pm.items[1]["dot"] == 0, pm.items
        assert pm.stored == 1 and pm.dirty == 0
        assert pm.on_line("@OK kp 0.0210")
        assert abs(pm.values()["kp"] - 0.021) < 1e-9, pm.values()
        assert fmt_val(0.02, 4) == "0.0200"
        pth = pm.save_local(tag=True)
        assert pth and os.path.exists(pth), pth
        assert os.path.exists(os.path.join(pm.root, "current.json"))
        print("调参协议自检通过：%d 个参数，存档 %s" % (len(pm.items), os.path.basename(pth)))
    finally:
        shutil.rmtree(pm.root, ignore_errors=True)

    # 行车记录自检：能不能存帧 + 生成回放网页
    tmp = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_rec_selftest")
    shutil.rmtree(tmp, ignore_errors=True)
    os.makedirs(tmp, exist_ok=True)
    try:
        rec = Recorder(tmp)
        rec.on_telem(t)
        with open(rec.telem_path, encoding="utf-8") as f:
            assert len(list(csv.DictReader(f))) == 1
        rec.add(w, h, rgb, dict(t_ms=1234, err=1.5, err_f=1.2, steer=0.1, speed=0.5,
                                lane=0, lost=0, valid=1, duty_l=100, duty_r=90, fps=30))
        d = rec.finish()
        assert os.path.exists(os.path.join(d, "playback.html")), "回放网页没生成"
        assert os.path.exists(os.path.join(d, "frames", "f00000.png")), "帧没保存"
        html = open(os.path.join(d, "playback.html"), encoding="utf-8").read()
        assert "f00000.png" in html and "__DATA__" not in html, "回放网页内容不对"
        print("录制自检通过：帧+telemetry.csv+events.log+playback.html")
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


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
    ap.add_argument("--rec-dir", default="records", help="行车记录保存目录")
    ap.add_argument("--param-dir", default="params", help="在线调参的本地存档目录")
    ap.add_argument("--no-record", action="store_true", help="连接后不自动录制")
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
                (a.auto or not a.port) and not a.demo, gui_test=a.gui_test, demo=a.demo,
                rec_dir=a.rec_dir, record_on=not a.no_record,
                param_dir=a.param_dir)
    except Exception as e:
        print("出错:", e)
        print("提示：1) 关掉串口助手/逐飞助手；2) 波特率三边一致；3) --selftest 自检")


if __name__ == "__main__":
    main(sys.argv[1:])
