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
import queue
import re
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
# 路段名 → 颜色（直道绿、弯道橙、特殊元素紫、异常红、未知灰）
LANE_COLORS = ["#3ddc84", "#4cc2ff", "#ffb74d", "#ffb74d", "#c792ea", "#c792ea",
               "#c792ea", "#c792ea", "#7d90a6", "#ff5f56", "#ff5f56", "#7d90a6"]


def lane_name_color(v):
    """遥测里的 lane 字节 → (中文名, 颜色)。越界就当未知处理。"""
    if 0 <= v < len(LANE_NAMES):
        return LANE_NAMES[v], LANE_COLORS[v]
    return "未知(%d)" % v, LANE_COLORS[-1]
MODE_NAMES = ["停车", "只视觉", "左轮", "右轮", "双轮", "闭环", "遥控"]

RING_PHASES = ["待机", "确认", "入环", "环内", "出环", "冷却"]
RING_REASONS = ("", "已关闭", "待闭环", "丢跟踪点", "方向冲突",
                "证据中断", "断帧", "未找到内边线", "总超时", "未找到出口")


def ring_badge(phase, side, evid, held_ms):
    """环岛标签 → (文字, 颜色, 是否显示)。

    phase>0 用控制状态（闭环/环岛流程里的权威状态）；
    phase==0 时用视觉证据 ring_evid：遥控时控制状态机不跑，但视觉照常给证据，
    持续 300ms 以上就按“识别到”显示，避免单帧抖动。
    """
    if phase:
        side_txt = {-1: "左", 1: "右"}.get(side, "?")
        name = RING_PHASES[phase % 6]
        color = {"确认": ACC, "入环": GREEN, "环内": GREEN,
                 "出环": AMBER, "冷却": MUTED}.get(name, ACC)
        return "环岛 %s · %s" % (side_txt, name), color, True
    if evid:
        side_txt = "左" if evid < 0 else "右"
        if held_ms >= 300:
            return "环岛 %s · 识别到" % side_txt, GREEN, True
        return "环岛 %s · 检测中" % side_txt, AMBER, True
    return "", MUTED, False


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
            "err_f", "wheel_l", "wheel_r", "age_ms", "cam_ok", "circle"] + RING_FIELDS + ["ring_reason", "ring_hits", "fork_phase", "fork_side", "fork_count"]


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
    if result["rsv"] & 128:
        y = result["rsv"]
        phase = y & 7
        result.update(fork_phase=phase-2 if phase >= 6 else phase,
                      fork_side=0 if phase >= 6 else -1 if y & 8 else 1,
                      fork_count=(y >> 4) & 7)
    if len(body) >= 68:
        result.update(zip(RING_FIELDS, struct.unpack_from("<BbbbII", body, 56)))
    if len(body) >= 70:
        result["ring_reason"], result["ring_hits"] = body[68:70]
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
        self.expect = 0        # 车端 @PBEGIN 报的参数总数
        self.n_recv = 0        # 这一轮真正收到几行 @P
        self.missing = 0       # 差了几行（>0 说明传输丢字节了）

    def clear(self):
        self.items = []
        self.dirty = 0
        self.stored = 0
        self.expect = 0
        self.n_recv = 0
        self.missing = 0

    def by_name(self, name):
        for it in self.items:
            if it and it["name"] == name:
                return it
        return None

    def on_line(self, line):
        """吃掉一条参数协议行；返回 True 表示这行属于调参协议"""
        if line.startswith("@PBEGIN"):
            p = line.split()
            self.expect = int(p[1]) if len(p) > 1 else 0
            self.n_recv = 0
            return True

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
            self.n_recv += 1
            while len(self.items) <= it["i"]:
                self.items.append(None)
            self.items[it["i"]] = it
            return True

        if line.startswith("@PEND"):
            p = line.split()
            self.dirty = int(p[2]) if len(p) > 2 else 0
            self.stored = int(p[3]) if len(p) > 3 else 0
            self.items = [x for x in self.items if x]
            self.missing = max(0, self.expect - len(self.items)) if self.expect else 0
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
    # 显式声明参数类型：64 位下 HANDLE 是 8 字节，按默认 int 传会被截断，
    # 表现是偶发 SetCommState/ReadFile 失败、只收到 0 字节。
    _H = wintypes.HANDLE
    _D = wintypes.DWORD
    _LPD = ctypes.POINTER(wintypes.DWORD)
    k32.SetCommState.argtypes = [_H, ctypes.POINTER(DCB)]
    k32.SetCommState.restype = wintypes.BOOL
    k32.BuildCommDCBW.argtypes = [ctypes.c_wchar_p, ctypes.POINTER(DCB)]
    k32.BuildCommDCBW.restype = wintypes.BOOL
    k32.SetCommTimeouts.argtypes = [_H, ctypes.POINTER(COMMTIMEOUTS)]
    k32.SetCommTimeouts.restype = wintypes.BOOL
    k32.ReadFile.argtypes = [_H, ctypes.c_void_p, _D, _LPD, ctypes.c_void_p]
    k32.ReadFile.restype = wintypes.BOOL
    k32.WriteFile.argtypes = [_H, ctypes.c_void_p, _D, _LPD, ctypes.c_void_p]
    k32.WriteFile.restype = wintypes.BOOL
    k32.PurgeComm.argtypes = [_H, _D]
    k32.CloseHandle.argtypes = [_H]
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
    # 读：MAXDWORD + 总超时 0 = 有就返回、没有立刻返回（不阻塞界面线程）
    # 写：总超时 200ms —— 蓝牙没连上/对端不在时，输出缓冲塞满会让 WriteFile
    #     无限阻塞，整个串口线程就卡死在那一次 write 上，表现就是"一直收不到数据"。
    to = COMMTIMEOUTS(0xFFFFFFFF, 0, 0, 0, 200)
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
            ok = k32.WriteFile(h, b, len(data), ctypes.byref(put), None)
            if not ok or put.value != len(data):
                raise RuntimeError("串口写超时 —— 蓝牙对端不在（模块没连上/车没上电）")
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
def run_probe(port, baud, seconds=6.0):
    """链路体检：只收不解，把「到底收到什么」摊开看。

    用来区分四种情况：
      · 一个字节都没有        → 没连对串口 / 车没上电 / 蓝牙没配对
      · 只有 ASII 文本        → 车在跑，但二进制链路没开（发 B 之前就断了/没发出去）
      · 有 A5 5A 但 CRC 坏    → 波特率不一致 / 丢字节（蓝牙链路质量差）
      · 帧头+帧都对           → 链路没问题，问题在界面
    """
    p = open_port(port, baud)
    print("已打开 %s @%d，先发 x b v B V 打开链路…" % (port, baud))
    time.sleep(0.25)
    for ch in b"xbvBV":
        try:
            p.write(bytes([ch]))
        except Exception as e:
            print("写命令 %r 失败：%r" % (chr(ch), e))
        time.sleep(0.12)

    parser = Parser()
    raw = bytearray()
    t0 = time.time()
    while time.time() - t0 < seconds:
        try:
            data = p.read(4096)
        except Exception as e:
            print("读串口异常：%r" % (e,))
            break
        if not data:
            continue
        raw += data
        for _ in parser.feed(data):
            pass
        if len(raw) > 240000:
            break
    p.close()

    total = len(raw)
    hdr = raw.count(b"\xa5\x5a")
    print("\n—— 体检结果（%.1f 秒）——" % seconds)
    print("收到总字节：%d" % total)
    print("帧头 A5 5A：%d 处   完整帧：%d   坏帧：%d" % (hdr, parser.frames, parser.bad))
    if total:
        head = bytes(raw[:96])
        print("开头 96 字节：")
        print("  hex: " + " ".join("%02X" % c for c in head))
        print("  txt: " + "".join(chr(c) if 32 <= c < 127 else "." for c in head))
        txt = bytes(x for x in raw if 32 <= x < 127).decode("ascii", "ignore")
        sample = [ln for ln in txt.splitlines() if ln.strip()][:5]
        if sample:
            print("文本行（车端 printf）：")
            for ln in sample:
                print("  | " + ln[:70])
    print()
    if parser.frames > 0:
        print("结论：链路正常，能解出 %d 个完整帧。界面还显示『没有完整帧』的话，是界面/线程的问题，把这份输出发我。" % parser.frames)
    elif total == 0:
        print("结论：一个字节都没收到。查：① 选的 COM 口是不是车的蓝牙口（设备管理器 → 端口）② 车有没有上电、蓝牙模块灯闪不闪 ③ 端口是不是被串口助手占着。")
    elif hdr:
        print("结论：收到帧头但解不出来 —— 大概率波特率不一致（车 115200 / 上位机 %d）或蓝牙丢字节。试试把波特率改成 460800 / 230400 再跑一次。" % baud)
    else:
        print("结论：只收到文本，没收到二进制帧。说明车在跑、串口通，'B' 命令没生效或被冲掉了 —— 再跑一次；还不行看车端有没有打印 [BT] link ON。")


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
PAGE = "#0a0e13"
CARD = "#111922"
CARD2 = "#0c131b"
BORDER = "#1f2d3d"
FGTXT = "#e8eef6"
DIM = "#9aaec2"
MUTED = "#7d90a6"
ACC = "#4cc2ff"
GREEN = "#3ddc84"
AMBER = "#ffb74d"
RED = "#ff5f56"
VIOLET = "#c792ea"

UI = "Microsoft YaHei UI"
MONO = "Consolas"


def _dpi_aware():
    """让 Windows 按真实分辨率画字，别把整个窗口拉伸成糊的"""
    if os.name != "nt":
        return
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            import ctypes
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


def _dark_titlebar(root):
    """Win10/11 深色标题栏，和界面配色连成一片"""
    if os.name != "nt":
        return
    try:
        import ctypes
        from ctypes import wintypes
        root.update_idletasks()
        hwnd = ctypes.windll.user32.GetParent(root.winfo_id()) or root.winfo_id()
        dwm = ctypes.windll.dwmapi
        dwm.DwmSetWindowAttribute.argtypes = [wintypes.HWND, wintypes.DWORD,
                                              ctypes.c_void_p, wintypes.DWORD]
        dwm.DwmSetWindowAttribute.restype = ctypes.c_long
        value = ctypes.c_int(1)
        for attr in (20, 19):          # 20 = Win10 1809+ / Win11，19 = 更老版本
            if dwm.DwmSetWindowAttribute(hwnd, attr, ctypes.byref(value),
                                         ctypes.sizeof(value)) == 0:
                break
    except Exception:
        pass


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
             wheel_l=0.70, wheel_r=0.40,
             duty_l=int(7000 * (1 + err / 200.0)), duty_r=int(5500 * (1 - err / 200.0)),
             mode=5, lane=2, lost=0, valid=1, cam_ok=1, circle=0, age10=1,
             rsv=1 if int(phase * 1.3) % 2 else 2,
             ring_state=int(phase * 0.8) % 6, ring_side=1 if int(phase) % 2 else -1,
             ring_mode=1 if int(phase * 0.8) % 6 == 3 else 0, ring_evid=1,
             ring_ms=int((phase * 1000) % 7000), ring_fault=0)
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
  var ring = '';
  if (f.fork_phase > 0) ring = 'Y ' + f.fork_phase + (f.fork_side < 0 ? ' 左' : f.fork_side > 0 ? ' 右' : ' 汇流保护') + ' / 已过 ' + f.fork_count;
  else if (f.ring_state > 0) ring = '相位 ' + f.ring_state + ' / ' + (f.ring_side < 0 ? '左' : f.ring_side > 0 ? '右' : '?');
  else if (f.ring_evid) ring = (f.ring_evid < 0 ? '检测到左环岛' : '检测到右环岛');
  else ring = '无候选';
  document.getElementById('info').innerHTML =
    '帧 ' + (i+1) + ' / ' + F.length + '<br>' +
    't = ' + f.t_ms + ' ms<br>' +
    'err = ' + f.err + '<br>' +
    'err_f = ' + f.err_f + '<br>' +
    'steer = ' + f.steer + '<br>' +
    'speed = ' + f.speed + '<br>' +
    'duty = ' + f.duty_l + ' / ' + f.duty_r + '<br>' +
    'lane = ' + f.lane + '   lost = ' + f.lost + '<br>' +
    '环岛 = ' + ring + '<br>' +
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


class RingDump:
    """车端停车时回传的环岛诊断文本块（固件 dbg_ring_dump 打的 @RING … 行）。

    用法：每收到一行文本就 feed()；收满一块（见到 @RING END）返回整块列表，
    其余情况返回 None。没收过 @RING BEGIN 的零散行直接忽略，避免写出半个文件。
    """

    def __init__(self):
        self.lines = []

    def feed(self, line):
        body = line[5:].strip() if line.startswith("@RING") else line.strip()
        if body.startswith("BEGIN"):
            self.lines = [line]
            return None
        if not self.lines:              # 没等到 BEGIN：丢掉
            return None
        self.lines.append(line)
        if body.startswith("END"):
            out = self.lines
            self.lines = []
            return out
        return None


class Recorder:
    """行车记录仪：一次运行一个文件夹，存 画面帧 + 数值 + 事件 + 回放网页"""

    def __init__(self, root_dir="records"):
        root = os.path.abspath(root_dir)
        os.makedirs(root, exist_ok=True)
        # 文件夹名前面加三位流水号：001_… 002_…，按名字排序就是按时间排序，
        # 一眼看出哪个是最新的，不用去比后面那串时间戳。
        seq = 1
        try:
            for name in os.listdir(root):
                if len(name) > 4 and name[:3].isdigit() and name[3] == "_":
                    seq = max(seq, int(name[:3]) + 1)
        except OSError:
            pass
        stamp = time.strftime("%Y%m%d_%H%M%S") + "_%03d" % (time.time_ns() // 1000000 % 1000)
        self.dir = os.path.join(root, "%03d_%s" % (seq, stamp))
        self.name = os.path.basename(self.dir)
        self.root = root
        self.fdir = os.path.join(self.dir, "frames")
        os.makedirs(self.fdir, exist_ok=True)
        # 根目录留一个 latest.txt，永远指向最后/正在录的那个文件夹
        try:
            with open(os.path.join(root, "latest.txt"), "w", encoding="utf-8") as f:
                f.write(self.name + "\n")
        except OSError:
            pass
        self.rows = []
        self.events = []
        self.n = 0
        self.t0 = time.time()
        self.t_end = None
        self.dur = 0.0
        self.params = []
        self.stop_reason = ""
        self.ring_lines = []            # 停车时车端回传的环岛诊断（@RING …）
        self.telem_path = os.path.join(self.dir, "telemetry.csv")
        # 文件一直开着：以前每帧开关一次文件，Windows 上 10 次/秒的 open/close 很拖速度
        self._fh = open(self.telem_path, "w", newline="", encoding="utf-8")
        self._wr = csv.DictWriter(self._fh, fieldnames=CSV_COLS, extrasaction="ignore")
        self._wr.writeheader()
        self._fh.flush()
        self.ev("开始记录")

    def on_telem(self, t):
        row = dict(t, age_ms=t["age10"] * 10)
        try:
            self._wr.writerow(row)
            self._fh.flush()
        except (ValueError, OSError) as e:
            self.ev("遥测写入失败: %r" % (e,))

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
                  "lost", "valid", "duty_l", "duty_r", "fps",
                  "ring_state", "ring_side", "ring_evid", "fork_phase", "fork_side", "fork_count"):
            row[k] = (t or {}).get(k, "")
        self.rows.append(row)
        self.n += 1

    def set_reason(self, reason):
        """停车原因：USER=手动 / LOST=丢线锁停 / CAM=摄像头断流锁停"""
        self.stop_reason = reason or ""
        names = {"USER": "手动停车",
                 "LOST": "丢线自动锁停",
                 "CAM": "摄像头断流自动锁停"}
        self.ev("停车原因：%s（%s）" % (names.get(reason, reason or "未知"), reason or "-"))

    def save_params(self, items):
        """把发车这一刻的整车参数存下来，事后能对上“这趟用的是哪套参数”"""
        if not items:
            return None
        path = os.path.join(self.dir, "params_start.csv")
        with open(path, "w", newline="", encoding="utf-8") as f:
            wr = csv.writer(f)
            wr.writerow(["name", "value", "min", "max", "default", "dot"])
            for it in items:
                wr.writerow([it["name"],
                             fmt_val(it["val"], it["dot"]),
                             fmt_val(it["min"], it["dot"]),
                             fmt_val(it["max"], it["dot"]),
                             fmt_val(it["def"], it["dot"]),
                             it["dot"]])
        self.params = [dict(it) for it in items]
        self.ev("发车参数存档 %d 项 -> params_start.csv" % len(self.params))
        return path

    def set_ring_dump(self, lines):
        """停车时车端回传的环岛诊断：写 records/<...>/ring_diag.txt。

        内容 = 一小段字段说明 + 车端原文（@RING …），不改写、不丢行，
        以后固件加字段也不用改上位机。
        """
        self.ring_lines = list(lines or [])
        return self._write_ring_file()

    RING_HELP = (
        "# VisionTrack 环岛诊断（停车时由车端串口回传，原样保存）\n"
        "# NM : 入口近似命中 —— total 帧数，b0~b7 是各道门当“凶手”的次数\n"
        "# ST : 状态机 —— reason 最近失败原因 / conf_fail 确认失败 / pmax 最大连续过门帧数\n"
        "#      turn,loop 上一次打角、环内实际时长 / lf,lfb 上次环内帧数、其中看不见线的帧数\n"
        "# EV : 每次检测一条（新的在后）\n"
        "#      side 方向 / ph 最高相位 / rs 结束原因 / g 门位 / h 命中 / e 候选帧 / d 确认ms\n"
        "#      t 打角ms / x 环内ms / y 出环ms / tt 总ms / p 连续过门 / ls 路段 / ts 起跑ms\n"
        "#      b 环内盲帧 / em 环内最大偏差px\n"
        "# 门位 bit0 功能关 bit1 十字 bit2 中线点少 bit3 Z弯 bit4 中线没到远端\n"
        "#      bit5 车没摆正 bit6 没看出弧 bit7 主线没延续（1 = 这道门没过）\n"
        "# 相位 0待机 1确认 2打角 3环内 4出环 5冷却；原因 1关 2没跑 3没跟到线 4方向冲突\n"
        "#      5证据中断 6断帧 7没接上内边线 8总超时 9没出环 10假环\n"
    )

    def _write_ring_file(self):
        if not self.ring_lines:
            return None
        path = os.path.join(self.dir, "ring_diag.txt")
        try:
            with open(path, "w", encoding="utf-8") as f:
                f.write(self.RING_HELP)
                f.write("\n")
                f.write("\n".join(self.ring_lines) + "\n")
            return path
        except OSError as e:
            self.ev("环岛诊断写入失败: %r" % (e,))
            return None

    def finish(self):
        self.t_end = time.time()
        self.dur = max(0.0, self.t_end - self.t0)
        try:
            self.ev("结束记录，共 %d 帧，用时 %.1f 秒" % (self.n, self.dur))
            if not self.params:
                self.ev("发车参数没存上（没收到完整参数表），params_start.csv 不会生成")
            try:
                self._fh.close()
            except Exception:
                pass
            with open(os.path.join(self.dir, "events.log"), "w", encoding="utf-8") as f:
                f.write("\n".join(self.events) + "\n")
            self._write_ring_file()          # 万一 @RING 块比 @EVT STOP 晚到，这里补写一次
            html = PLAYBACK_HTML.replace("__DATA__", json.dumps(self.rows, ensure_ascii=False))
            with open(os.path.join(self.dir, "playback.html"), "w", encoding="utf-8") as f:
                f.write(html)
            # 一份机读的摘要：谁最新、录了多久、为什么停、用的哪套参数
            with open(os.path.join(self.dir, "meta.json"), "w", encoding="utf-8") as f:
                json.dump({"name": self.name,
                           "start": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t0)),
                           "end": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t_end)),
                           "seconds": round(self.dur, 1),
                           "frames": self.n,
                           "stop_reason": self.stop_reason,
                           "ring_diag": bool(self.ring_lines),
                           "params_ok": bool(self.params),
                           "params_count": len(self.params),
                           "params": {it["name"]: it["val"] for it in self.params}},
                          f, ensure_ascii=False, indent=1)
        except Exception as e:
            _log("结束记录出错: %r" % (e,))
        self._rename_final()
        return self.dir

    def _rename_final(self):
        """录完把“帧数 + 录制时长”写进文件夹名。

        开始录的时候还不知道会录多少，所以先用时间戳建目录；
        停录时改名成  001_20261216_155107_502_0123f_045.6s
        （0123f = 123 帧，045.6s = 录了 45.6 秒）。按文件名排序仍然等于按时间排序，
        扫一眼就知道每趟录了多少、跑了多久，不用一个个点开 meta.json。
        """
        suffix = "_%04df_%05.1fs" % (self.n, self.dur)
        newdir = self.dir + suffix
        try:
            if os.path.exists(newdir):
                raise OSError("目标文件夹已存在")
            os.rename(self.dir, newdir)
        except OSError as e:
            _log("录制文件夹改名失败（名字里就没带帧数/时长）: %r" % (e,))
            return False
        self.dir = newdir
        self.fdir = os.path.join(self.dir, "frames")
        self.name = os.path.basename(newdir)
        # latest.txt 永远指向最后/正在录的那个文件夹，改名后要跟着更新
        try:
            with open(os.path.join(self.root, "latest.txt"), "w", encoding="utf-8") as f:
                f.write(self.name + "\n")
        except OSError:
            pass
        # meta.json 里的 name 同步，回放/脚本读到的名字和文件夹一致
        try:
            mp = os.path.join(self.dir, "meta.json")
            with open(mp, encoding="utf-8") as f:
                meta = json.load(f)
            meta["name"] = self.name
            meta["frames"] = self.n
            meta["seconds"] = round(self.dur, 1)
            with open(mp, "w", encoding="utf-8") as f:
                json.dump(meta, f, ensure_ascii=False, indent=1)
        except Exception as e:
            _log("meta.json 改名同步失败: %r" % (e,))
        _log("REC 改名 -> " + self.name)
        return True


# ----------------------------------------------------------------------
# 后台串口：界面只碰队列，串口怎么慢都卡不住窗口
# ----------------------------------------------------------------------
class SerialLink:
    def __init__(self, port_obj):
        self.port = port_obj
        self.rx = queue.Queue()
        self.tx = queue.Queue()
        self.stop = threading.Event()
        self.err = None
        self.thread = threading.Thread(target=self._run, daemon=True, name="bt-link")
        self.thread.start()

    def _run(self):
        p = self.port
        try:
            while not self.stop.is_set():
                try:
                    data = p.read(4096)
                except Exception as e:
                    self.err = e
                    break
                if data:
                    self.rx.put(data)
                chunk = bytearray()
                while len(chunk) < 512:
                    try:
                        chunk += self.tx.get_nowait()
                    except queue.Empty:
                        break
                if chunk:
                    try:
                        p.write(bytes(chunk))
                    except Exception as e:
                        self.err = e
                        break
                if not data:
                    time.sleep(0.004)
        finally:
            try:
                p.close()
            except Exception:
                pass

    def send(self, data):
        if not self.stop.is_set():
            self.tx.put(bytes(data))

    def close(self):
        self.stop.set()


# ----------------------------------------------------------------------
# 画面合成：在摄像头原始分辨率上画，显示时整倍放大（不再逐像素搬 376×240）
# ----------------------------------------------------------------------
def _px(rgb, w, h, x, y, col):
    if 0 <= x < w and 0 <= y < h:
        o = (y * w + x) * 3
        rgb[o], rgb[o + 1], rgb[o + 2] = col


def overlay_edges(rgb, w, h, edges, grid_w=188, grid_h=120):
    l, r, c = edges
    for arr, col in ((l, (0, 255, 0)), (r, (255, 60, 60)), (c, (255, 200, 0))):
        for gy in range(grid_h):
            v = arr[gy]
            if v == 255:
                continue
            _px(rgb, w, h, int(v * w / grid_w), int(gy * h / grid_h), col)


def overlay_targets(rgb, w, h, pts, grid_w=188, grid_h=120):
    for (tx, ty) in pts:
        if tx < 0 or ty < 0:
            continue
        px = int(tx * w / grid_w)
        py = int(ty * h / grid_h)
        for d in range(-2, 3):
            _px(rgb, w, h, px + d, py, (0, 255, 255))
            _px(rgb, w, h, px, py + d, (0, 255, 255))


def overlay_error(rgb, w, h, err):
    x = int((94.0 + err) * w / 188.0)
    x = max(0, min(w - 1, x))
    for y in range(h):
        _px(rgb, w, h, x, y, (255, 0, 255))


def compose_rgb(gray, gw, gh, edges=None, tgt=None, err=None):
    """灰度 + 绿/红边线 + 黄中线 + 青跟踪点 + 紫误差线，合成 gw×gh 的 RGB"""
    rgb = bytearray(gw * gh * 3)
    rgb[0::3] = gray
    rgb[1::3] = gray
    rgb[2::3] = gray
    if edges:
        overlay_edges(rgb, gw, gh, edges)
    if tgt:
        overlay_targets(rgb, gw, gh, tgt)
    if err is not None:
        overlay_error(rgb, gw, gh, err)
    return bytes(rgb)


def run_gui(port_hint, baud, csv_path, imgdir, auto, gui_test=False, demo=False,
            rec_dir="records", record_on=True, param_dir="params"):
    import tkinter as tk
    from tkinter import ttk
    from tkinter import font as tkfont

    _dpi_aware()
    VW, VH = 376, 240          # 画面显示区（设计尺寸，实际按 DPI 放大）

    st = State()
    parser = Parser()
    os.makedirs(imgdir, exist_ok=True)

    if gui_test:
        rec_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_rec_guitest")
        shutil.rmtree(rec_dir, ignore_errors=True)

    root = tk.Tk()
    dpi = float(root.winfo_fpixels("1i"))
    S = max(1.0, min(2.6, dpi / 96.0))

    def z(n):
        return int(round(n * S))

    try:
        root.tk.call("tk", "scaling", dpi / 72.0)
    except tk.TclError:
        pass

    root.title("VisionTrack · 蓝牙图传调试台")
    root.configure(bg=PAGE)
    root.geometry("%dx%d" % (z(1120), z(730)))
    root.minsize(z(1000), z(730))

    try:
        tkfont.nametofont("TkDefaultFont").configure(family=UI, size=10)
        tkfont.nametofont("TkTextFont").configure(family=UI, size=10)
    except Exception:
        pass

    root.option_add("*TCombobox*Listbox.background", CARD2)
    root.option_add("*TCombobox*Listbox.foreground", FGTXT)
    root.option_add("*TCombobox*Listbox.selectBackground", ACC)
    root.option_add("*TCombobox*Listbox.selectForeground", PAGE)
    root.option_add("*TCombobox*Listbox.font", (UI, 10))

    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except Exception:
        pass
    style.configure(".", font=(UI, 10))
    style.configure("Dark.TCombobox", fieldbackground=CARD2, background=CARD,
                    foreground=FGTXT, arrowcolor=DIM, bordercolor=BORDER,
                    lightcolor=CARD, darkcolor=CARD, padding=z(5),
                    selectbackground=CARD2, selectforeground=FGTXT)
    style.map("Dark.TCombobox",
              fieldbackground=[("readonly", CARD2)],
              foreground=[("readonly", FGTXT)],
              background=[("active", "#182433")],
              bordercolor=[("focus", ACC)])

    ui = {
        "link": None, "opening": None, "connected": False,
        "port": "", "baud": baud, "demo": bool(demo),
        "retry_at": 0.0, "last_rx": 0.0, "rx_bytes": 0,
        "fcsv": None, "wr": None,
        "rec": None, "rec_fid": -1, "rec_t0": 0.0, "rec_n": 0,
        "image_base": 0, "last_nudge": 0.0, "last_img_t": 0.0,
        "seq": 0, "draw_key": None, "bw_t": 0.0, "bw_b": 0, "bw": 0.0,
        "img_ts": [], "last_draw": 0.0, "last_panel": 0.0, "last_save": 0.0,
        "err_hist": [], "steer_hist": [], "last_demo": 0.0,
        "scanning": False, "scan_result": None, "ports": [], "ports_ready": False,
        "scanning_ports": False, "conn_key": "", "ph_key": None,
        "pend": {}, "last_param_save": 0.0, "alive": True,
        "params": ParamModel(param_dir), "param_win": None,
        "auto_rec": record_on, "rec_want_params": False, "remote": None,
        "param_rebuild_fn": None, "param_rebuild": False, "param_msg_lbl": None,
        "param_lbls": {}, "param_ask_t": 0.0, "param_read_tries": 0,
        "rc_mode": False, "n_param_tx": 0,
        "ring_evid_side": 0, "ring_evid_since": 0, "ring_evid_t": -1,
        "ring_show_until": 0.0, "ring_badge": ("", MUTED, False),
        "lane_tag": None,
        "img_ms": [], "errors": [],
    }
    pm = ui["params"]
    ring_dump = RingDump()          # 停车回传的 @RING 文本块收集器

    root.report_callback_exception = lambda *a: (
        ui["errors"].append(repr(a[1])), _log("Tk 回调异常: %r" % (a[1],)))

    photo = {"img": None, "item": None}

    # ================= 通用小部件 =================
    def label(parent, text="", fg=FGTXT, bg=CARD, size=10, bold=False,
              mono=False, anchor="w", wrap=0):
        w = tk.Label(parent, text=text, fg=fg, bg=bg, anchor=anchor, justify="left",
                     font=(MONO if mono else UI, size, "bold" if bold else "normal"))
        if wrap:
            w.config(wraplength=wrap)
        return w

    def button(parent, text, cmd, kind="ghost"):
        pal = {"ghost": ("#18222e", FGTXT, "#22303f"),
               "primary": (ACC, "#04121b", "#6fd0ff"),
               "rec": ("#1d2a36", "#ff8a80", "#263747")}[kind]
        b = tk.Button(parent, text=text, command=cmd, bg=pal[0], fg=pal[1],
                      activebackground=pal[2], activeforeground=pal[1],
                      relief="flat", bd=0, highlightthickness=0, takefocus=0,
                      cursor="hand2", padx=z(10), pady=z(5),
                      font=(UI, 9, "bold" if kind == "primary" else "normal"))
        b._pal = pal
        b.bind("<Enter>", lambda e, w=b: w.config(bg=w._pal[2]))
        b.bind("<Leave>", lambda e, w=b: w.config(bg=w._pal[0]))
        return b

    def restyle(b, bg, fg, hover):
        if b._pal == (bg, fg, hover):
            return
        b._pal = (bg, fg, hover)
        b.config(bg=bg, fg=fg, activebackground=hover, activeforeground=fg)

    def set_text(w, text):
        if w.cget("text") != text:
            w.config(text=text)

    def card(parent, title, hint=""):
        outer = tk.Frame(parent, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        head = tk.Frame(outer, bg=CARD)
        head.pack(fill="x", padx=z(12), pady=(z(9), 0))
        label(head, title, size=10, bold=True).pack(side="left")
        h = label(head, hint, fg=MUTED, size=9)
        h.pack(side="right")
        body = tk.Frame(outer, bg=CARD)
        body.pack(fill="both", expand=True, padx=z(12), pady=(z(8), z(12)))
        return outer, body, h

    # ================= 提示 / 连接状态 =================
    tip = None
    conn_dot = None
    conn_txt = None

    def set_tip(text, tone="info"):
        colors = {"info": DIM, "ok": GREEN, "warn": AMBER, "err": RED}
        set_text(tip, text)
        tip.config(fg=colors.get(tone, DIM))

    def set_conn(kind, text=None):
        key = (kind, text)
        if ui["conn_key"] == key:
            return
        ui["conn_key"] = key
        if kind == "on":
            conn_dot.config(fg=GREEN)
            set_text(conn_txt, text or "已连接")
            conn_txt.config(fg=FGTXT)
        elif kind == "connecting":
            conn_dot.config(fg=ACC)
            set_text(conn_txt, "连接中…")
            conn_txt.config(fg=ACC)
        elif kind == "retry":
            conn_dot.config(fg=AMBER)
            set_text(conn_txt, text or "链路中断，重连中…")
            conn_txt.config(fg=AMBER)
        elif kind == "demo":
            conn_dot.config(fg=VIOLET)
            set_text(conn_txt, text or "演示模式")
            conn_txt.config(fg=VIOLET)
        else:
            conn_dot.config(fg=AMBER)
            set_text(conn_txt, text or "未连接")
            conn_txt.config(fg=DIM)

    # ================= 串口 =================
    def send(ch):
        if isinstance(ch, str):
            data = ch.encode("ascii", "ignore")
        else:
            data = bytes(ch)
        # 调参命令行（? / P / S / L / R）必须换行结尾，固件要等到 \r\n 才执行。
        # 这里统一兜底补换行：以前开录时只发了一个 "?"，车端永远不回参数表。
        if data[:1] in (b"?", b"P", b"S", b"L", b"R") and not data.endswith((b"\n", b"\r")):
            data += b"\n"
        if ui["demo"]:
            txt = data.decode("ascii", "ignore")
            if txt[:1] in ("?", "P", "S", "L", "R"):
                demo_param_command(txt)
            return
        link = ui["link"]
        if link is None:
            set_tip("还没连接：右上角选 COM 口 → 点『连接』（先给蓝牙配对）", "warn")
            return
        link.send(data)

    def close_link(silent=False):
        link = ui["link"]
        ui["link"] = None
        if link is not None:
            try:
                link.close()
            except Exception:
                pass
        if ui["fcsv"] is not None:
            try:
                ui["fcsv"].close()
            except Exception:
                pass
        ui["fcsv"] = None
        ui["wr"] = None
        ui["connected"] = False
        if not silent:
            set_conn("off")

    def open_conn(port, baud_val, retry=False):
        if not port or ui["opening"] is not None:
            return False
        close_link(silent=True)
        op = {"ok": None, "port": port, "baud": baud_val, "retry": retry,
              "t0": time.monotonic()}
        ui["opening"] = op
        set_conn("connecting")
        set_tip("正在打开 %s …（蓝牙虚拟串口一般要 1~2 秒，界面不会卡）" % port, "info")

        def work():
            try:
                p = open_port(port, baud_val, timeout=0.03)
            except Exception as e:
                op.update(ok=False, err=str(e))
                return
            if ui["opening"] is not op:      # 等太久已经被放弃
                try:
                    p.close()
                except Exception:
                    pass
                return
            op.update(ok=True, handle=p)

        threading.Thread(target=work, daemon=True, name="open").start()
        return True

    def poll_open():
        op = ui["opening"]
        if not op:
            return
        if op.get("ok") is None:
            if time.monotonic() - op["t0"] > 10.0:
                ui["opening"] = None
                set_conn("off")
                set_tip("打开串口超过 10 秒没反应：拔插蓝牙 / 关掉占用串口的软件再试", "err")
            return
        ui["opening"] = None
        if not op["ok"]:
            set_conn("off")
            set_tip("连接失败：%s（串口被别的软件占用 / 没配对？）" % op.get("err", "未知错误"), "err")
            if op["retry"]:
                ui["retry_at"] = time.monotonic() + 2.5
            return
        try:
            link = SerialLink(op["handle"])
        except Exception as e:
            set_tip("启动接收线程失败：%s" % e, "err")
            return
        ui.update(link=link, port=op["port"], baud=op["baud"], connected=True,
                  last_rx=time.time(), image_base=st.images, retry_at=0.0,
                  last_nudge=time.time(), ph_key=None)
        parser.__init__()
        st.expect = 0
        st.chunks.clear()

        if csv_path:
            try:
                append = op["retry"] and os.path.isfile(csv_path) and os.path.getsize(csv_path)
                ui["fcsv"] = open(csv_path, "a" if append else "w", newline="", encoding="utf-8")
                ui["wr"] = csv.DictWriter(ui["fcsv"], fieldnames=CSV_COLS)
                if not append:
                    ui["wr"].writeheader()
            except OSError as e:
                _log("CSV 打开失败: %r" % e)

        set_tip("已连接 %s @%d，正在让车开图…" % (op["port"], op["baud"]), "ok")
        for index, ch in enumerate(b"xbvBV"):
            root.after(index * 120, lambda c=ch: send(bytes([c])))

        if ui["rec"] is not None:
            ui["rec"].ev("串口重新打开 " + op["port"])
        # 不再“一连上就录”：改成发车（@EVT GO）自动开始、停车（@EVT STOP）自动结束。
        # 想关掉自动录制用 --no-record；手动录还是点底部的『录制』按钮。
        _log("已连接 %s @%d" % (op["port"], op["baud"]))

    def do_connect():
        port = port_box.get().strip()
        if not port:
            ports = ui["ports"]
            port = ports[0] if ports else ""
            if not port:
                refresh_ports()
                set_tip("还没选端口：点『刷新』或等扫描结果；蓝牙要先配对", "warn")
                return
            port_box.set(port)
        try:
            b = int(baud_box.get())
        except ValueError:
            b = 115200
        open_conn(port, b)

    def disconnect():
        ui["retry_at"] = 0.0
        ui["opening"] = None
        close_link()
        if ui["rec"] is not None:
            stop_rec()
        set_tip("已断开", "info")

    def refresh_ports():
        if ui["scanning_ports"]:
            return
        ui["scanning_ports"] = True

        def work():
            try:
                ports = list_ports()
            except Exception:
                ports = []
            ui["ports"] = ports
            ui["ports_ready"] = True
            ui["scanning_ports"] = False

        threading.Thread(target=work, daemon=True, name="ports").start()

    def auto_connect():
        if ui["scanning"]:
            return
        ui["scanning"] = True
        set_tip("正在后台扫描串口（界面不会卡）…", "info")
        trials = [baud] if not auto else [115200, 460800, 230400]

        def worker():
            try:
                ports = list_ports()[:8]
            except Exception:
                ports = []
            ui["ports"] = ports
            ui["ports_ready"] = True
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
            ui["scan_result"] = found or ("", 0)
            ui["scanning"] = False

        threading.Thread(target=worker, daemon=True, name="scan").start()

    def poll_scan():
        res = ui["scan_result"]
        if res is not None:
            ui["scan_result"] = None
            rport, rbaud = res
            if rport:
                port_box.set(rport)
                baud_box.set(str(rbaud))
                open_conn(rport, rbaud)
            else:
                set_tip("没扫到数据：确认车在发、波特率三边一致，或手动选 COM 点『连接』", "err")
        if ui["ports_ready"]:
            ui["ports_ready"] = False
            values = ui["ports"]
            port_box["values"] = values
            if values and not port_box.get():
                port_box.set(values[0])
            if not values:
                set_tip("没找到串口：先在 Windows 蓝牙里配对模块（配对后会多一个 COM 口）", "warn")

    # ================= 在线调参 =================
    def demo_param_command(txt):
        """演示模式：不接车也能把调参面板点明白"""
        cmd = txt.strip()
        lines = []
        if cmd == "?":
            lines.append("@PBEGIN %d" % len(DEMO_PARAMS))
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
            ui["param_rebuild"] = True
        if any(x.startswith("@PEND") for x in lines):
            ui["param_ask_t"] = 0.0
            # 演示模式也走一遍“发车参数存档”，这样 --gui-test 能验证整条链路
            if ui["rec_want_params"] and not pm.missing and ui["rec"] is not None:
                ui["rec_want_params"] = False
                ui["rec"].save_params([x for x in pm.items if x])
        if any(x.startswith("@SAVE") for x in lines):
            pm.save_local(tag=True)

    def send_param(txt):
        if txt[:1] == "P":
            ui["n_param_tx"] += 1        # 只数“真正往车上写参数”的次数（自检用）
        if ui["demo"]:
            demo_param_command(txt)
        else:
            send(txt)

    def open_param_win():
        win = ui["param_win"]
        if win is not None:
            try:
                win.deiconify()
                win.lift()
                return
            except Exception:
                ui["param_win"] = None

        win = tk.Toplevel(root)
        win.title("在线调参 · 拖动即改，车上自动存 Flash")
        win.configure(bg=PAGE)
        win.geometry("%dx%d" % (z(720), z(600)))
        win.minsize(z(560), z(420))
        ui["param_win"] = win

        bar = tk.Frame(win, bg=PAGE)
        bar.pack(side="top", fill="x", padx=z(12), pady=(z(12), z(6)))

        msg = tk.Label(win, text="", bg=PAGE, fg=DIM, anchor="w", font=(UI, 9))
        msg.pack(side="top", fill="x", padx=z(14), pady=(0, z(6)))
        ui["param_msg_lbl"] = msg

        bodyf = tk.Frame(win, bg=PAGE)
        bodyf.pack(fill="both", expand=True, padx=z(12), pady=(0, z(12)))
        cv = tk.Canvas(bodyf, bg=PAGE, highlightthickness=0)
        vsb = tk.Scrollbar(bodyf, orient="vertical", command=cv.yview)
        inner = tk.Frame(cv, bg=PAGE)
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
            ui["param_win"] = None
            ui["param_rebuild_fn"] = None
            ui["param_msg_lbl"] = None
            ui["param_lbls"] = {}
            try:
                win.unbind_all("<MouseWheel>")
            except Exception:
                pass
            try:
                win.destroy()
            except Exception:
                pass

        win.protocol("WM_DELETE_WINDOW", close_param_win)

        building = {"on": False}    # 重建面板时 sc.set() 也会触发 on_scale，别当成人在拖

        def on_scale(name, v, lbl, dot):
            v = float(v)
            lbl.config(text=fmt_val(v, dot))
            if building["on"]:
                return                  # 只是重建面板时的 set()，不用发
            it = pm.by_name(name)
            # 滑块有分辨率，会把车端原值“吸”到最近的刻度上。差半个刻度以内
            # 不算改动 —— 免得点一下滑块、值没变也往车上写一遍。
            if it and abs(it["val"] - v) <= max(0.5 * 10.0 ** (-int(dot)), 1e-9) * 1.0001:
                return
            ui["pend"][name] = (v, time.time())

        def rebuild():
            building["on"] = True
            try:
                for w in inner.winfo_children():
                    w.destroy()
                ui["param_lbls"] = {}
                if not pm.items:
                    tk.Label(inner, text="还没有参数表。\n先连上车，再点上面的『读参数』。",
                             bg=PAGE, fg=DIM, justify="left",
                             font=(UI, 10)).pack(anchor="w", pady=z(20), padx=z(8))
                    return
                for it in pm.items:
                    if not it:
                        continue
                    row = tk.Frame(inner, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
                    row.pack(fill="x", pady=z(2))
                    tk.Label(row, text=it["name"], width=9, anchor="w", bg=CARD,
                             fg=ACC, font=(MONO, 10, "bold")).pack(side="left", padx=(z(10), 0), pady=z(4))
                    lbl = tk.Label(row, text=fmt_val(it["val"], it["dot"]), width=9,
                                   anchor="e", bg=CARD, fg=FGTXT, font=(MONO, 10))
                    lbl.pack(side="right", padx=(0, z(10)))
                    ui["param_lbls"][it["name"]] = lbl
                    span = max(it["max"] - it["min"], 1e-9)
                    res = max(span / 200.0, 10.0 ** (-int(it["dot"])))
                    sc = tk.Scale(row, from_=it["min"], to=it["max"], resolution=res,
                                  orient="horizontal", showvalue=0, length=z(360),
                                  bg=CARD, fg=FGTXT, troughcolor="#0a1118",
                                  activebackground=ACC, highlightthickness=0,
                                  sliderlength=z(14), width=z(9), bd=0,
                                  font=(UI, 8),
                                  command=lambda v, n=it["name"], lb=lbl, d=it["dot"]:
                                          on_scale(n, v, lb, d))
                    sc.pack(side="left", fill="x", expand=True, padx=z(8), pady=z(2))
                    sc.set(it["val"])
            finally:
                building["on"] = False

        def do_read():
            pm.clear()
            ui["pend"].clear()
            ui["param_read_tries"] = 0
            ui["param_ask_t"] = time.time()      # 1.5 秒没回音自动补发
            send_param("?\n")
            msg.config(text="正在读车端参数…", fg=AMBER)

        def do_send_all():
            items = [it for it in pm.items if it]
            if not items:
                msg.config(text="还没有参数表，先点『读参数』", fg=AMBER)
                return
            msg.config(text="正在下发 %d 个参数…" % len(items), fg=AMBER)

            def step(i=0):
                if i >= len(items):
                    msg.config(text="已把 %d 个参数下发给车" % len(items), fg=ACC)
                    return
                it = items[i]
                send_param("P%s=%s\n" % (it["name"], fmt_val(it["val"], it["dot"])))
                root.after(25, lambda: step(i + 1))

            step()

        def do_save():
            send_param("S\n")
            msg.config(text="让车端立刻把参数存进 Flash…", fg=AMBER)

        def do_reset():
            send_param("R\n")
            msg.config(text="已让车端恢复编译默认值…", fg=AMBER)

        def do_snapshot():
            p = pm.save_local(tag=True)
            msg.config(text=("已存档：%s" % p) if p else "还没有参数可存", fg=ACC)

        for text, cmd, kind in (("读参数", do_read, "primary"), ("全部下发", do_send_all, "ghost"),
                                ("立即存 Flash", do_save, "ghost"), ("恢复默认", do_reset, "ghost"),
                                ("存档快照", do_snapshot, "ghost")):
            button(bar, text, cmd, kind).pack(side="left", padx=(0, z(6)))

        ui["param_rebuild_fn"] = rebuild
        rebuild()

    # ================= 录制 =================
    def paint_rec(on):
        if on:
            restyle(rec_btn, "#3a1418", "#ffb3ad", "#4a1a1f")
            set_text(rec_btn, "■ 录制中")
        else:
            restyle(rec_btn, "#1d2a36", "#ff8a80", "#263747")
            set_text(rec_btn, "● 录制")

    def start_rec():
        if ui["rec"] is not None:
            return
        try:
            ui["rec"] = Recorder(rec_dir)
            ui["rec_fid"] = -1
            ui["rec_t0"] = time.time()
            ui["rec_n"] = 0
            ui["rec_want_params"] = True
            paint_rec(True)
            if ui["link"] is not None:
                ui["rec"].ev("连接 %s @%d" % (ui["port"], ui["baud"]))
            # 发车前要一份整车参数：@PEND 回来时存成 params_start.csv。
            # 先清空旧表、并启动“没回音就重读”的计时，避免读到半张表。
            pm.clear()
            ui["pend"].clear()
            ui["param_ask_t"] = time.time()
            ui["param_read_tries"] = 0
            send("?\n")
            set_tip("开始录制：%s（正在读发车参数…）" % ui["rec"].name, "ok")
        except Exception as e:
            _log("启动录制失败: %r" % (e,))
            set_tip("开始录制失败：%s" % e, "err")

    def stop_rec(reason=None):
        rec = ui["rec"]
        ui["rec"] = None
        ui["rec_want_params"] = False
        paint_rec(False)
        set_text(rec_info, "")
        if rec is None:
            return
        if reason:
            rec.set_reason(reason)
        d = rec.finish()
        _log("记录保存到 " + d)
        set_tip("记录已保存：%s（可直接打开 playback.html 回放）" % d, "ok")

    def on_evt(ev):
        """车端运行事件：@EVT GO / @EVT RC / @EVT STOP USER|LOST|CAM

        GO = 车自己跑起来（按 M 发车 / 串口 5）→ 自动开录。
        RC = 遥控接手开车（图传里点方向键）→ **不**自动开录：
             人在手动开，画面里没有循迹数据，录下来也没法复盘；
             想录就手动点底部的『● 录制』，那条路照旧可用。
        """
        ev = (ev or "").upper()
        if ev == "RC":
            ui["rc_mode"] = True
            if ui["rec"] is not None:
                ui["rec"].ev("遥控接手 @EVT RC（不自动录制）")
            set_tip("遥控开车：这段不自动录制（要录请点底部『● 录制』）", "info")
            return
        if ev == "GO":
            if ui["rc_mode"]:
                if ui["rec"] is not None:
                    ui["rec"].ev("发车 @EVT GO（遥控中，不自动录制）")
                return
            if ui["rec"] is None and ui["auto_rec"]:
                start_rec()
                set_tip("发车：自动开始录制", "ok")
            elif ui["rec"] is not None:
                ui["rec"].ev("发车 @EVT GO")
            return
        if ev.startswith("STOP"):
            ui["rc_mode"] = False
            reason = ev[4:].strip() or "USER"
            names = {"USER": "手动停车",
                     "LOST": "丢线自动锁停",
                     "CAM": "摄像头断流自动锁停"}
            if ui["rec"] is not None:
                stop_rec(reason)
                set_tip("停车：%s —— 录制已结束并保存" % names.get(reason, reason), "info")
            else:
                set_tip("停车：%s" % names.get(reason, reason), "info")

    def on_ring_line(line):
        """车端停车时回传的环岛诊断：@RING BEGIN / @RING NM / @RING ST / @RING EV / @RING END。

        一整个块收齐后原样写进当前录像文件夹的 ring_diag.txt。
        车端在发 @EVT STOP 之前先发这一段，所以录音还在进行，文件夹一定存在。
        """
        lines = ring_dump.feed(line)
        if not lines:
            return
        rec = ui["rec"]
        if rec is not None:
            path = rec.set_ring_dump(lines)
            if path:
                rec.ev("环岛诊断 %d 行 -> %s" % (len(lines), os.path.basename(path)))
                set_tip("环岛诊断已写入 %s" % os.path.basename(path), "ok")
        else:
            # 没在录制：也要让人看到，打到日志里
            _log("环岛诊断（未录制）：" + " | ".join(x[len("@RING "):] for x in lines[1:-1]))

    def toggle_rec():
        if ui["rec"] is not None:
            stop_rec()
        else:
            start_rec()

    def open_rec_dir():
        target = rec_dir if os.path.isdir(rec_dir) else "."
        try:
            if os.name == "nt":
                os.startfile(target)
            else:
                set_tip("记录目录：%s" % os.path.abspath(target), "info")
        except Exception as e:
            set_tip("打不开目录：%s（路径 %s）" % (e, target), "err")

    # ================= 遥控驾驶（图传里手动开车） =================
    # 协议：D<前进>,<转向>\r\n，两个整数 -100~100（车端 dbg.c 里解析）。
    # 车端有 APP_RC_TIMEOUT_MS=400ms 断链保护，这里 80ms 重发一次。
    rc = {"win": None, "held": set(), "job": None, "spd": 60, "trn": 50, "lbl": None}

    def rc_vec():
        v = 0.0
        if "W" in rc["held"]:
            v = rc["spd"] / 100.0
        elif "S" in rc["held"]:
            v = -rc["spd"] / 100.0
        w = 0.0
        if "D" in rc["held"]:
            w = rc["trn"] / 100.0
        elif "A" in rc["held"]:
            w = -rc["trn"] / 100.0
        return v, w

    def rc_push():
        v, w = rc_vec()
        # 遥控一开手动模式，就先把“遥控中”记下来：万一来不及收到车端的 @EVT RC，
        # 也不会因为一条 @EVT GO 就把录制打开。
        ui["rc_mode"] = True
        send("D%d,%d\r\n" % (int(round(v * 100)), int(round(w * 100))))
        if rc["lbl"] is not None:
            set_text(rc["lbl"], "前进 %+d%%   转向 %+d%%" % (int(round(v * 100)), int(round(w * 100))))

    def rc_tick():
        if rc["win"] is None:
            return
        rc_push()
        rc["job"] = rc["win"].after(80, rc_tick)

    def rc_press(k):
        rc["held"].add(k)
        rc_push()

    def rc_release(k):
        rc["held"].discard(k)
        rc_push()

    def rc_stop(_e=None):
        rc["held"].clear()
        rc_push()

    def rc_close():
        if rc["job"] is not None:
            try:
                rc["win"].after_cancel(rc["job"])
            except Exception:
                pass
            rc["job"] = None
        rc["held"].clear()
        ui["rc_mode"] = False          # 遥控结束，之后再发车就恢复自动录制
        send("D0,0\r\n")
        send("0")                 # 顺手回停车模式，别让车一直留在遥控模式
        if rc["win"] is not None:
            rc["win"].destroy()
        rc["win"] = None
        set_tip("遥控已关闭，已发停车", "info")

    def open_remote():
        if rc["win"] is not None:
            rc["win"].lift()
            rc["win"].focus_force()
            return
        win = tk.Toplevel(root)
        win.title("遥控驾驶")
        win.configure(bg=PAGE)
        rc["win"] = win
        win.protocol("WM_DELETE_WINDOW", rc_close)

        label(win, "遥控驾驶", size=13, bold=True).pack(anchor="w", padx=z(16), pady=(z(12), z(2)))
        label(win, "W 前进 · S 后退 · A 左转 · D 右转 · 空格停（先点一下窗口再按键）",
              fg=MUTED, size=9).pack(anchor="w", padx=z(16))

        pad = tk.Frame(win, bg=PAGE)
        pad.pack(padx=z(16), pady=z(10))

        def pad_btn(text, key):
            b = button(pad, text, lambda: None)
            b.bind("<ButtonPress-1>", lambda e, k=key: rc_press(k))
            b.bind("<ButtonRelease-1>", lambda e, k=key: rc_release(k))
            b.bind("<Leave>", lambda e, k=key: rc_release(k), add="+")
            return b

        pad_btn("▲ 前进 W", "W").grid(row=0, column=1, padx=z(2), pady=z(2))
        pad_btn("◀ 左转 A", "A").grid(row=1, column=0, padx=z(2), pady=z(2))
        button(pad, "■ 停 空格", rc_stop).grid(row=1, column=1, padx=z(2), pady=z(2))
        pad_btn("右转 D ▶", "D").grid(row=1, column=2, padx=z(2), pady=z(2))
        pad_btn("▼ 后退 S", "S").grid(row=2, column=1, padx=z(2), pady=z(2))

        def scale_row(text, lo, hi, cur, cb):
            box = tk.Frame(win, bg=PAGE)
            box.pack(fill="x", padx=z(16), pady=(z(4), 0))
            label(box, text, fg=MUTED, size=9, bg=PAGE).pack(side="left")
            sc = tk.Scale(box, from_=lo, to=hi, orient="horizontal", length=z(180),
                          bg=PAGE, fg=FGTXT, troughcolor="#0b1117", highlightthickness=0,
                          bd=0, sliderrelief="flat", showvalue=True)
            sc.set(cur)
            sc.config(command=lambda v: cb(int(float(v))))
            sc.pack(side="left", padx=z(8))
            return sc

        def set_spd(v):
            rc["spd"] = v
            rc_push()

        def set_trn(v):
            rc["trn"] = v
            rc_push()

        scale_row("速度 %", 20, 100, rc["spd"], set_spd)
        scale_row("转向 %", 20, 100, rc["trn"], set_trn)

        rc["lbl"] = label(win, "前进 +0%   转向 +0%", fg=ACC, size=10, mono=True)
        rc["lbl"].pack(anchor="w", padx=z(16), pady=(z(8), z(0)))
        label(win, "图传先按 g 切到 94×60，画面才跟得上；车端 400ms 收不到指令会自动停。",
              fg=MUTED, size=9, wrap=z(360)).pack(anchor="w", padx=z(16), pady=(z(6), z(4)))

        tk.Button(win, text="关闭遥控（停车）", command=rc_close, bg="#1d2a36", fg="#ffb3ad",
                  relief="flat", bd=0, highlightthickness=0, cursor="hand2",
                  padx=z(12), pady=z(6), font=(UI, 9, "bold")).pack(padx=z(16), pady=(z(4), z(14)))

        def on_key_down(e):
            k = e.keysym.lower()
            if k in ("w", "a", "s", "d"):
                rc_press(k.upper())
            elif k in ("space", "return"):
                rc_stop()
            elif k == "escape":
                rc_close()

        def on_key_up(e):
            k = e.keysym.lower()
            if k in ("w", "a", "s", "d"):
                rc_release(k.upper())

        win.bind("<KeyPress>", on_key_down)
        win.bind("<KeyRelease>", on_key_up)
        win.focus_force()
        rc["job"] = win.after(80, rc_tick)
        set_tip("遥控已打开：W/S 前后，A/D 转向，空格停", "ok")

    # ================= 画面 =================
    def zoom_factor():
        gw = st.gw or 188
        return max(1, int(round(z(VW) / float(gw))))

    def draw_placeholder(force=False):
        key = (ui["connected"], parser.frames > 0, st.images > 0, parser.bytes_in // 1024)
        if not force and ui["ph_key"] == key:
            return
        ui["ph_key"] = key
        canvas.delete("all")
        photo["item"] = None
        if not ui["connected"]:
            head = "还没有连接"
            lines = ("① 小车通电，蓝牙模块灯闪\n"
                     "② 电脑蓝牙里配对（会出现一个 COM 口）\n"
                     "③ 右上角选 COM 口 → 点『连接』")
        elif parser.frames == 0 and parser.bytes_in == 0:
            head = "串口开了，但一个字节都没收到"
            lines = ("· 选的 COM 口是不是车的蓝牙口（设备管理器 → 端口）\n"
                     "· 车有没有上电？蓝牙模块灯闪不闪？\n"
                     "· 端口被串口助手 / 逐飞助手占着？\n"
                     "· 命令行体检：py tools\\bt_monitor.py COMx --probe")
        elif parser.frames == 0 and parser.bad > 0:
            head = "收到 %d 字节，帧都校验失败（坏帧 %d）" % (parser.bytes_in, parser.bad)
            lines = ("· 波特率不一致？（车 115200 / 工具 / 蓝牙模块三边要一样）\n"
                     "· 蓝牙链路丢字节：靠近一点、换 460800 试试\n"
                     "· 命令行体检：py tools\\bt_monitor.py COMx --probe")
        elif parser.frames == 0:
            head = "收到 %d 字节，但找不到帧头" % parser.bytes_in
            lines = ("· 只收到车端 printf 文本，二进制链路没打开\n"
                     "· 点『连接』重发一次（工具会自动发 x b v B V）\n"
                     "· 看车端串口有没有打印 [BT] link ON\n"
                     "· 命令行体检：py tools\\bt_monitor.py COMx --probe")
        elif st.images == 0:
            head = "数值帧在走，图像没来"
            lines = ("· 车上图像没开：点底部『图像 开/关』或按 v\n"
                     "· 坏帧 %d 个，链路可能不稳\n"
                     "· 点『重发图』重新请求一次" % parser.bad)
        else:
            head = "图像全黑"
            lines = ("· 摄像头没初始化 / 曝光太低\n"
                     "· 按 s 切到 RAW 原图对比\n"
                     "· 量一下摄像头供电")
        canvas.create_text(z(VW) // 2, z(VH) // 2 - z(30), text=head, fill=AMBER,
                           font=(UI, 12, "bold"), width=z(VW) - z(30), justify="center")
        canvas.create_text(z(VW) // 2, z(VH) // 2 + z(36), text=lines, fill=DIM,
                           font=(UI, 9), width=z(VW) - z(50), justify="left")

    def refresh_image():
        if st.gray is None:
            return
        t0 = time.perf_counter()
        edges = st.edges if st.edges else None
        tgt = st.vision["tgt"] if st.vision else None
        err = st.telem["err"] if st.telem else None
        rgb = compose_rgb(st.gray, st.gw, st.gh, edges, tgt, err)
        k = zoom_factor()
        try:
            native = tk.PhotoImage(data=base64.b64encode(make_png(st.gw, st.gh, rgb)))
            photo["img"] = native.zoom(k)
        except tk.TclError as e:
            _log("画面解码失败: %r" % (e,))
            return
        if photo["item"] is None:
            canvas.delete("all")
            photo["item"] = canvas.create_image(0, 0, anchor="nw", image=photo["img"])
            ui["ph_key"] = None
        else:
            canvas.itemconfigure(photo["item"], image=photo["img"])
        # 画面重画会清掉画布上的叠加标签，按缓存补回来，避免每来一帧闪一下
        if ui["lane_tag"]:
            draw_lane_overlay(*ui["lane_tag"])
        if ui["ring_badge"][2]:
            draw_ring_overlay(*ui["ring_badge"])
        fps_img = len([x for x in ui["img_ts"] if time.time() - x < 3.0]) / 3.0
        img_hint.config(text="%s · %d×%d · #%d · %.1f 帧/秒"
                        % ("IPM" if st.src else "RAW", st.gw, st.gh, st.fid, fps_img))
        ui["img_ms"].append((time.perf_counter() - t0) * 1000.0)
        del ui["img_ms"][:-30]
        if ui["rec"] is not None and st.images != ui["rec_fid"]:
            ui["rec_fid"] = st.images
            try:
                ui["rec"].add(st.gw, st.gh, rgb, st.telem)
            except Exception as e:
                _log("录帧失败 %r" % (e,))

    def draw_lane_overlay(name, color):
        """在画面左上角画一个「路段 XXX」的标签（深底彩字，随 DPI 缩放）。

        画面每来一帧会 canvas.delete("all")，所以这里每次都检查还在不在；
        不在就重建，在就只改文字和颜色 —— 不用整块重画。
        """
        items = canvas.find_withtag("lanetag")
        txt = next((i for i in items if canvas.type(i) == "text"), None)
        box = next((i for i in items if canvas.type(i) == "rectangle"), None)
        if txt is None or box is None:
            for i in items:
                canvas.delete(i)
            box = canvas.create_rectangle(0, 0, 0, 0, fill="#0a1118", outline=BORDER,
                                          tags="lanetag")
            txt = canvas.create_text(0, 0, anchor="nw", text="", fill=color,
                                     font=(MONO, 11, "bold"), tags="lanetag")
        canvas.itemconfigure(txt, text="路段 " + name, fill=color)
        canvas.coords(txt, z(8), z(7))
        bx = canvas.bbox(txt)
        if bx:
            canvas.coords(box, bx[0] - z(5), bx[1] - z(3), bx[2] + z(5), bx[3] + z(3))
            canvas.tag_raise(txt, box)

    def draw_ring_overlay(text, color, visible=True):
        """画面右上角的环岛徽标：彩底深字，识别到的时候一眼能看到。

        遥控（DBG_MANUAL）时控制状态机不跑，但视觉的环岛证据照常发；
        这时按证据显示「检测中 / 识别到」，不冒充「入环」。
        """
        items = canvas.find_withtag("ringtag")
        if not visible or not text:
            for i in items:
                canvas.delete(i)
            return
        txt = next((i for i in items if canvas.type(i) == "text"), None)
        box = next((i for i in items if canvas.type(i) == "rectangle"), None)
        if txt is None or box is None:
            for i in items:
                canvas.delete(i)
            box = canvas.create_rectangle(0, 0, 0, 0, fill=color, outline="",
                                          tags="ringtag")
            txt = canvas.create_text(0, 0, anchor="ne", text="", fill="#04121b",
                                     font=(UI, 11, "bold"), tags="ringtag")
        canvas.itemconfigure(txt, text=text)
        canvas.itemconfigure(box, fill=color)
        canvas.coords(txt, z(VW) - z(8), z(7))
        bx = canvas.bbox(txt)
        if bx:
            canvas.coords(box, bx[0] - z(7), bx[1] - z(3), bx[2] + z(7), bx[3] + z(3))
            canvas.tag_raise(txt, box)

    def save_png(path=None, quiet=False):
        if st.gray is None:
            set_tip("还没有图像可存", "warn")
            return
        edges = st.edges if st.edges else None
        tgt = st.vision["tgt"] if st.vision else None
        err = st.telem["err"] if st.telem else None
        rgb = compose_rgb(st.gray, st.gw, st.gh, edges, tgt, err)
        if path is None:
            path = os.path.join(imgdir, "shot_%d.png" % int(time.time()))
        try:
            img = tk.PhotoImage(data=base64.b64encode(make_png(st.gw, st.gh, rgb)))
            img.zoom(zoom_factor()).write(path, format="png")
        except (tk.TclError, OSError) as e:
            write_png(path, st.gw, st.gh, rgb)   # Tk 写不了就退回自己编码
            _log("Tk 写图失败，已用内置编码: %r" % (e,))
        if not quiet:
            set_tip("已存图 %s（%d×%d）" % (os.path.basename(path), st.gw * zoom_factor(),
                                         st.gh * zoom_factor()), "ok")

    def nudge_image():
        send("V")
        set_tip("已让车强制打开图像（V）", "ok")

    def beep_test():
        """让车上的蜂鸣器响 200ms（车端命令 m，串口里 t 也行）。

        用来单独验证蜂鸣器：听到 = 蜂鸣器/接线/驱动方式都对；
        听不到就按 docs/07 引脚表「五点五」查（是不是无源蜂鸣器、是不是接在 C13）。
        """
        if ui["link"] is None and not ui["demo"]:
            set_tip("还没连上车：先点右上角『连接』再测蜂鸣器", "warn")
            return
        send("m")
        set_tip("已让车上蜂鸣器响 200ms —— 听不到就是蜂鸣器/接线的问题", "info")

    def show_diag():
        info = ("串口 %s @%d | 收到字节 %d | 完整帧 %d | 坏帧 %d | 图像 %d 张 %dx%d | 文本 %s"
                % (ui["port"] or "未连接", ui["baud"], parser.bytes_in, parser.frames,
                   parser.bad, st.images, st.gw, st.gh,
                   (parser.text.decode("ascii", "ignore").strip().splitlines() or [""])[-1][:60]))
        print(info)
        set_tip(info, "info")

    # ================= 波形 =================
    def draw_wave():
        wave.delete("all")
        W = wave.winfo_width()
        H = wave.winfo_height()
        if W <= 2:
            W = z(VW)
        if H <= 2:
            H = z(112)
        if not ui["err_hist"]:
            wave.create_text(W // 2, H // 2, text="等待遥测…", fill=MUTED, font=(UI, 9))
            return
        errs = ui["err_hist"]
        sts = ui["steer_hist"]
        n = len(errs)
        ph = (H - z(6)) // 2

        def panel(top, data, color, name, mx_min, unit, fmt):
            mx = max(mx_min, max(abs(v) for v in data) if data else 0.0)
            step = 10.0 if unit == "px" else 0.1
            mx = step * math.ceil(mx / step)
            mid = top + ph // 2
            wave.create_line(0, mid, W, mid, fill="#22303f")
            for frac in (0.25, 0.75):
                y = top + int(ph * frac)
                wave.create_line(0, y, W, y, fill="#16222e")
            wave.create_text(6, top + z(2), anchor="nw", text=name, fill=color,
                             font=(MONO, 8))
            wave.create_text(W - 6, top + z(2), anchor="ne",
                             text=fmt % (data[-1] if data else 0.0), fill=color,
                             font=(MONO, 9, "bold"))
            wave.create_text(W - 6, mid + z(2), anchor="ne", text="±%g%s" % (mx, unit),
                             fill=MUTED, font=(MONO, 8))
            pts = []
            for i, v in enumerate(data):
                x = i * (W - 1) / max(1, n - 1)
                y = mid - (v / mx) * (ph // 2 - z(5))
                y = max(top + z(1), min(top + ph - z(1), y))
                pts += [x, y]
            if len(pts) >= 4:
                wave.create_line(*pts, fill=color, width=1)

        panel(0, errs, ACC, "横向误差 err", 40.0, "px", "%+.1f")
        panel(ph + z(6), sts, AMBER, "转向 steer", 0.3, "", "%+.2f")

    # ================= 数值面板 =================
    def draw_motor(duty, target, widgets):
        dir_lbl, bar, pct, tgt = widgets
        if duty > 0:
            dtext, dcol = "▲ 前进", GREEN
        elif duty < 0:
            dtext, dcol = "▼ 反转", RED
        else:
            dtext, dcol = "● 停", MUTED
        set_text(dir_lbl, dtext)
        dir_lbl.config(fg=dcol)
        set_text(pct, "%+.1f%%" % (duty / 100.0))
        set_text(tgt, "目标 %.2f" % target)
        bar.delete("all")
        W = bar.winfo_width()
        H = bar.winfo_height()
        if W <= 2:
            W, H = z(240), z(10)
        bar.create_rectangle(0, 0, W, H, fill="#0a1118", outline="")
        frac = min(1.0, abs(duty) / 10000.0)
        col = RED if duty < 0 else (GREEN if abs(duty) > 100 else "#41566b")
        if frac > 0:
            bar.create_rectangle(0, 0, max(2, int(W * frac)), H, fill=col, outline="")
        for i in range(1, 10):
            x = int(W * i / 10)
            bar.create_line(x, 0, x, H, fill="#0e1720")

    def update_panel():
        now = time.time()
        if ui["demo"]:
            set_conn("demo", "演示模式 · 假数据")
            set_text(link_lbl, "演示数据")
        elif ui["connected"]:
            set_conn("on", "已连接 %s · %s" % (ui["port"], ui["baud"]))
            set_text(link_lbl, "链路 %.1f KB/s" % (ui["bw"] / 1024.0))
        elif ui["opening"] is not None:
            set_conn("connecting")
            set_text(link_lbl, "链路 —")
        elif ui["retry_at"]:
            set_conn("retry")
        else:
            set_conn("off")
            set_text(link_lbl, "链路 —")

        if ui["rec"] is not None:
            sec = int(now - ui["rec_t0"])
            set_text(rec_info, "%02d:%02d · %d 帧" % (sec // 60, sec % 60, ui["rec"].n))

        t = st.telem
        if t is None:
            set_text(num_hint, "等待遥测")
            if ui["connected"]:
                set_tip("已连上，但还没收到数值帧…", "warn")
            return

        lane, lcol = lane_name_color(t["lane"])
        mode = MODE_NAMES[t["mode"]] if t["mode"] < len(MODE_NAMES) else str(t["mode"])
        set_text(num_hint, "lane %s" % lane)
        set_text(chips["路段"], "%s (%d)" % (lane, t["lane"]))
        chips["路段"].config(fg=lcol)
        ui["lane_tag"] = (lane, lcol)
        if st.gray is not None:              # 还没有图就别在空白画布上挂标签
            draw_lane_overlay(lane, lcol)

        err = t["err"]
        ecol = ACC if abs(err) < 40 else (AMBER if abs(err) < 120 else RED)
        tiles["err"].config(text="%+.1f" % err, fg=ecol)
        tiles["steer"].config(text="%+.2f" % t["steer"],
                              fg=GREEN if t["steer"] >= 0 else AMBER)
        tiles["speed"].config(text="%.2f" % t["speed"])
        tiles["fps"].config(text="%d" % t["fps"])

        set_text(detail1, "预瞄 %+.1f / %+.1f     滤波 %+.1f     路段 %s"
                 % (t["err1"], t["err2"], t["err_f"], lane))
        hist = ui["err_hist"]
        avg_err = (sum(abs(v) for v in hist) / len(hist)) if hist else 0.0
        max_err = max((abs(v) for v in hist), default=0.0)
        csv_on = "开" if ui["wr"] is not None else "关"
        set_text(detail2, "丢线 %s · 有效 %s · 视觉 %.1f ms · 平均 %.1f / 最大 %.1f px · CSV %s"
                 % ("是" if t["lost"] else "否", "是" if t["valid"] else "否",
                    t["vis_us"] / 1000.0, avg_err, max_err, csv_on))

        draw_motor(t["duty_l"], t["wheel_l"], motor_rows["左轮"])
        draw_motor(t["duty_r"], t["wheel_r"], motor_rows["右轮"])

        set_text(chips["模式"], mode)
        chips["模式"].config(fg=ACC)
        set_text(chips["摄像头"], "正常" if t["cam_ok"] else "异常")
        chips["摄像头"].config(fg=GREEN if t["cam_ok"] else RED)
        age = t["age10"] * 10
        set_text(chips["帧龄"], "%d ms" % age)
        chips["帧龄"].config(fg=GREEN if age < 150 else (AMBER if age < 400 else RED))

        if "ring_state" in t:
            phase = t["ring_state"] % 6
            ev = t["ring_evid"]
            # 视觉证据按遥测帧去抖：同一侧连续出现 300ms 才算“识别到”，
            # 只闪一帧的显示成“检测中”，避免遥控时标签乱跳。
            if t["t_ms"] != ui["ring_evid_t"]:
                ui["ring_evid_t"] = t["t_ms"]
                if ev:
                    if ui["ring_evid_side"] != ev:
                        ui["ring_evid_side"] = ev
                        ui["ring_evid_since"] = t["t_ms"]
                    ui["ring_show_until"] = now + 0.6      # 离开环岛后标签再留 0.6 秒
                else:
                    ui["ring_evid_side"] = 0
                    ui["ring_evid_since"] = 0
            held = (t["t_ms"] - ui["ring_evid_since"]) if ui["ring_evid_side"] else 0

            if phase:
                text, color, vis = ring_badge(phase, t["ring_side"], 0, 0)
            elif ui["ring_evid_side"] and now < ui["ring_show_until"]:
                text, color, vis = ring_badge(0, 0, ui["ring_evid_side"], held)
            else:
                text, color, vis = "", MUTED, False
            yp = t.get("fork_phase", 0)
            if 1 <= yp <= 5:
                text = "Y口 %s %s" % (("确认", "选路", "支路", "汇流", "保护")[yp-1],
                                     {-1: "左", 1: "右", 0: "单独保护"}[t["fork_side"]])
                color, vis = ACC, True
            ui["ring_badge"] = (text, color, vis)
            if st.gray is not None:
                draw_ring_overlay(text, color, vis)

            if 1 <= yp <= 5:
                set_text(chips["环岛"], text)
                chips["环岛"].config(fg=ACC)
            elif phase:
                side_txt = {-1: "左", 0: "无", 1: "右"}.get(t["ring_side"], "?")
                set_text(chips["环岛"], "%s/%s %dms"
                         % (RING_PHASES[phase], side_txt, t["ring_ms"]))
                chips["环岛"].config(fg=ACC)
            elif vis:
                side_txt = "左" if ui["ring_evid_side"] < 0 else "右"
                set_text(chips["环岛"], ("识别到 %s" if held >= 300 else "检测中 %s") % side_txt)
                chips["环岛"].config(fg=color)
            else:
                set_text(chips["环岛"], "无")
                chips["环岛"].config(fg=MUTED)

            candidate = {-1: "左", 0: "无", 1: "右"}.get(ev, "?")
            if t["mode"] == 6 and not phase:
                set_text(ring_detail, "遥控中：视觉候选 %s · 不接管控制" % candidate)
            else:
                diagnostic = ""
                if "ring_reason" in t:
                    reason = t["ring_reason"]
                    diagnostic = " / " + (RING_REASONS[reason]
                                          if reason < len(RING_REASONS) and RING_REASONS[reason]
                                          else "证据 %d" % t.get("ring_hits", 0))
                set_text(ring_detail, "环岛候选 %s    超时 %d 次%s"
                         % (candidate, t["ring_fault"], diagnostic))
        else:
            ui["ring_badge"] = ("", MUTED, False)
            if st.gray is not None:
                draw_ring_overlay("", MUTED, False)
            set_text(ring_detail, "未收到环岛扩展遥测")
            set_text(chips["环岛"], "未启用（老遥测）")
            chips["环岛"].config(fg=MUTED)


        if 1 <= t.get("fork_phase", 0) <= 5 and "ring_state" in t:
            set_text(ring_detail, "%s    已通过 %d 次" % (text, t["fork_count"]))
        # 工具按钮上直接写出车端当前状态，不用去猜
        fresh_img = (now - ui["last_img_t"]) < 2.5 and st.images > 0
        set_text(img_btn, ("图像 开  v" if fresh_img else "图像 关  v"))
        restyle(img_btn, "#173225" if fresh_img else "#18222e",
                "#8ff0b8" if fresh_img else FGTXT, "#1f4433" if fresh_img else "#22303f")
        set_text(src_btn, "图源 %s  s" % ("IPM" if st.src else "RAW"))
        if st.gw:
            set_text(res_btn, "分辨率 %d×%d  g" % (st.gw, st.gh))

        active = str(t["mode"])
        for ch, b in mode_btns.items():
            on = (active == ch)
            restyle(b, ACC if on else "#18222e", "#04121b" if on else FGTXT,
                    "#6fd0ff" if on else "#22303f")

    # ================= 帮助 =================
    def show_help():
        win = tk.Toplevel(root)
        win.title("帮助 · 快捷键与面板说明")
        win.configure(bg=PAGE)
        win.geometry("%dx%d" % (z(580), z(620)))
        win.minsize(z(460), z(420))
        txt = tk.Text(win, bg=CARD, fg=FGTXT, relief="flat", bd=0, wrap="word",
                      font=(UI, 10), padx=z(14), pady=z(12), insertbackground=FGTXT,
                      highlightthickness=0)
        txt.pack(fill="both", expand=True, padx=z(10), pady=(z(10), z(6)))
        txt.tag_configure("h", foreground=ACC, font=(UI, 11, "bold"),
                          spacing1=z(10), spacing3=z(3))
        txt.tag_configure("k", foreground=AMBER, font=(MONO, 10))
        txt.tag_configure("d", foreground=MUTED)
        content = [
            ("h", "三步连上\n"),
            ("", "1. 小车通电，蓝牙模块灯闪；电脑蓝牙里配对，设备管理器会多一个 COM 口。\n"
                 "2. 右上角选这个 COM 口（波特率和固件、模块三边一致），点『连接』。\n"
                 "3. 连上后会自动发 x/b/v：打开二进制链路和图像。画面不出来时看画面中间那几行提示。\n"),
            ("h", "快捷键\n"),
            ("k", "0 / 1 / 5    "), ("", "停车 / 只视觉（不开电机）/ 闭环跑车\n"),
            ("k", "v            "), ("", "图像开/关\n"),
            ("k", "s            "), ("", "图源 IPM（逆透视）⇄ RAW（原始摄像头）\n"),
            ("k", "g            "), ("", "分辨率 94×60 ⇄ 188×120\n"),
            ("k", "r            "), ("", "把当前画面存成 PNG（在 bt_img\\ 里）\n"),
            ("k", "t            "), ("", "打开在线调参（拖动滑条即改，车端屏幕当场跟着变）\n"),
            ("k", "m            "), ("", "让车上蜂鸣器响 200ms（测蜂鸣器/接线）\n"),
            ("k", "F1           "), ("", "这个帮助\n"),
            ("h", "画面图例\n"),
            ("", "绿线=左边界   红线=右边界   黄线=中线\n"
                 "青十字=跟踪点   紫竖线=当前误差位置（画面中点是 0）\n"),
            ("h", "面板说明\n"),
            ("", "实时数值：err（横向误差 px，正=偏右）、steer（转向量）、speed（速度指令）、fps（画面帧率）。\n"
                 "电机输出：占空比（名义转速）+ 前进/反转/停 + 差速混控后的目标轮速。\n"
                 "状态：模式（含遥控）、摄像头、帧龄（涨=主循环被卡）、视觉耗时、环岛相位/识别。\n"
                 "环岛：画面右上角徽标。遥控时环岛控制不跑，但视觉候选照常显示：\n"
                 "      同一侧持续 300ms →「识别到」，只闪一帧 →「检测中」，闭环时才显示入环/环内。\n"),
            ("h", "卡住 / 黑屏怎么办\n"),
            ("", "· 串口读写都在后台线程，蓝牙掉线不会把窗口卡死；断链会自己重连，进度看顶部状态。\n"
                 "· 画面一直黑：先按 s 切 RAW，再看『诊断』里的帧计数。\n"
                 "· 窗口真的不动：看 bt_monitor.log 最后几行，把日志发出来。\n"),
            ("d", "\n蓝牙 115200 下大约 4~5 帧/秒；想更流畅就两边都改 460800（见 docs/10）。"),
        ]
        for tag, s in content:
            txt.insert("end", s, tag)
        txt.config(state="disabled")
        tk.Button(win, text="关闭", command=win.destroy, bg="#18222e", fg=FGTXT,
                  relief="flat", bd=0, highlightthickness=0, padx=z(18), pady=z(6),
                  font=(UI, 10), cursor="hand2").pack(pady=(0, z(10)))
        win.bind("<Escape>", lambda e: win.destroy())
        win.transient(root)
        return win

    def on_key(ev):
        try:
            cls = root.focus_get().winfo_class() if root.focus_get() else ""
        except Exception:
            cls = ""
        if cls in ("Entry", "TEntry", "TCombobox", "Spinbox", "Scale", "TScale", "Text"):
            return
        if ev.keysym == "F1":
            show_help()
            return
        k = (ev.char or "").lower()
        if k in ("b", "v", "g", "s", "x", "0", "1", "2", "3", "4", "5", "c", "p", "o", "m"):
            send(k)
        elif k == "r":
            save_png()
        elif k == "t":
            open_param_win()
        elif k in ("?", "h"):
            show_help()

    # ================= 收数据 / 刷新循环 =================
    def handle_frame(ftype, body):
        if ftype == T_TELEM:
            t = parse_telem(body)
            if not t:
                return
            st.on_telem(t)
            ui["err_hist"].append(t["err"])
            ui["steer_hist"].append(t["steer"])
            del ui["err_hist"][:-240]
            del ui["steer_hist"][:-240]
            if ui["rec"] is not None:
                try:
                    ui["rec"].on_telem(t)
                except Exception as e:
                    _log("遥测记录失败: %r" % (e,))
            wr = ui["wr"]
            if wr is not None:
                row = dict(t)
                row["age_ms"] = t["age10"] * 10
                try:
                    wr.writerow({k: row.get(k, "") for k in CSV_COLS})
                    ui["fcsv"].flush()
                except Exception as e:
                    _log("CSV 写入失败: %r" % (e,))
        elif ftype == T_IMG_HEAD:
            st.on_head(body)
        elif ftype == T_IMG_DATA:
            st.on_data(body)
        elif ftype == T_EDGE:
            st.on_edges(body)
            ui["seq"] += 1
        elif ftype == T_VISION:
            st.on_vision(body)
            ui["seq"] += 1

    def drain_rx():
        link = ui["link"]
        if link is None:
            return
        if link.err is not None:
            on_link_lost("串口读取失败：%s" % link.err)
            return
        prev_images = st.images
        got = 0
        while got < 64:
            try:
                data = link.rx.get_nowait()
            except queue.Empty:
                break
            got += 1
            ui["last_rx"] = time.time()
            ui["rx_bytes"] += len(data)
            for ftype, body in parser.feed(data):
                handle_frame(ftype, body)
        if st.images != prev_images:
            now = time.time()
            ui["last_img_t"] = now
            ui["img_ts"].append(now)
            del ui["img_ts"][:-20]
        for line in parser.take_lines():
            if line.startswith("@EVT "):
                on_evt(line[5:].strip())      # 发车/停车事件 → 自动录制
                continue
            if line.startswith("@RING"):
                on_ring_line(line)            # 停车时的环岛诊断 → ring_diag.txt
                continue
            if pm.on_line(line):
                if line.startswith("@PEND"):
                    ui["param_ask_t"] = 0.0        # 参数表回来了，不用补发
                    ui["param_rebuild"] = True
                    if pm.missing:
                        # 收到的行数比 @PBEGIN 报的少 → 传输丢了，排队重读
                        ui["param_ask_t"] = time.time()
                        set_tip("参数表少了 %d 项，准备自动重读…" % pm.missing, "warn")
                    if ui["rec_want_params"] and not pm.missing:
                        # 只有完整参数表才存；缺项时保留 want 标记，等自动重读后再存
                        ui["rec_want_params"] = False
                        if ui["rec"] is not None:
                            items = [x for x in pm.items if x]
                            if items and ui["rec"].save_params(items):
                                set_tip("发车参数已存档 %d 项 → params_start.csv" % len(items), "ok")
                # 车端回 @OK 时带的是“夹到上下限之后”的真值：把它贴回面板上，
                # 一眼就能看到车上实际生效的是多少（被限幅了也不会两边数字不一致）
                if line.startswith("@OK"):
                    p = line.split()
                    if len(p) >= 3:
                        it = pm.by_name(p[1])
                        lbl = ui["param_lbls"].get(p[1])
                        if it and lbl is not None:
                            try:
                                set_text(lbl, fmt_val(it["val"], it["dot"]))
                            except Exception:
                                pass
                if (line.startswith("@SAVE") or line.startswith("@AUTOSAVE")) and "ok" in line:
                    pm.save_local(tag=True)

    def update_param_msg():
        """调参窗口底部那行状态：几项参数、存没存 Flash、车端最后回的那句。"""
        lbl = ui["param_msg_lbl"]
        if lbl is None:
            return
        last = pm.last or "—"
        txt = "参数 %d 个 · %s · %s" % (
            len(pm.items),
            "车端已存 Flash" if pm.stored else "车端还没存 Flash（发车前会存一次）",
            last)
        if pm.missing:
            txt += " · 少了 %d 项" % pm.missing
        try:
            set_text(lbl, txt)
            lbl.config(fg=RED if last.startswith("@ERR") else DIM)
        except Exception:
            pass

    def flush_params():
        # 点了『读参数』一直没回音、或者回来的 @P 行数比车端报的少（蓝牙丢字节），
        # 就自动重读两次，省得人再点一遍还以为调参坏了。
        if ui["param_ask_t"] and time.time() - ui["param_ask_t"] > 1.5:
            ui["param_ask_t"] = 0.0
            if ui["param_read_tries"] < 2 and (ui["link"] is not None or ui["demo"]):
                ui["param_read_tries"] += 1
                pm.clear()
                ui["pend"].clear()
                send_param("?\n")
                set_tip("参数表没读全（第 %d 次自动重读）…" % ui["param_read_tries"], "warn")
            else:
                set_tip("读参数没回音：检查蓝牙能不能双向通（车能发、命令发不进），"
                        "或车是不是没上电", "err")
        pend = ui["pend"]
        if pend and ui["link"] is None and not ui["demo"]:
            pend.clear()
            set_tip("没连上车，这次参数改动没发出去", "warn")
        if not pend:
            fn = ui["param_rebuild_fn"]
            if fn is not None and ui["param_rebuild"]:
                ui["param_rebuild"] = False
                try:
                    fn()
                except Exception as e:
                    _log("调参面板重建失败: %r" % (e,))
            update_param_msg()
            return
        now = time.time()
        for name, (val, ts) in list(pend.items()):
            if now - ts < 0.3:
                continue
            del pend[name]
            it = pm.by_name(name)
            dot = it["dot"] if it else 2
            send_param("P%s=%s\n" % (name, fmt_val(val, dot)))
            if it:
                it["val"] = float(val)
            if now - ui["last_param_save"] > 2.0:
                ui["last_param_save"] = now
                pm.save_local()
        fn = ui["param_rebuild_fn"]
        if fn is not None:
            if ui["param_rebuild"]:
                ui["param_rebuild"] = False
                try:
                    fn()
                except Exception as e:
                    _log("调参面板重建失败: %r" % (e,))
            update_param_msg()

    def on_link_lost(msg):
        if ui["link"] is None:
            return
        _log(msg)
        if ui["rec"] is not None:
            ui["rec"].ev(msg)
        close_link(silent=True)
        set_conn("retry")
        set_tip("%s；1 秒后自动重连（界面照常可用）" % msg, "warn")
        ui["retry_at"] = time.monotonic() + 1.0

    def pump_once():
        now = time.time()
        poll_open()
        poll_scan()
        drain_rx()
        flush_params()

        if now - ui["bw_t"] > 0.5:
            dt = now - ui["bw_t"]
            if dt > 0 and ui["bw_t"]:
                ui["bw"] = (ui["rx_bytes"] - ui["bw_b"]) / dt
            ui["bw_t"] = now
            ui["bw_b"] = ui["rx_bytes"]

        if ui["retry_at"] and time.monotonic() >= ui["retry_at"] and ui["opening"] is None:
            ui["retry_at"] = 0.0
            open_conn(ui["port"], ui["baud"], retry=True)

        if ui["demo"] and now - ui["last_demo"] > 0.1:
            ui["last_demo"] = now
            demo_step(st, now)
            ui["last_img_t"] = now
            ui["img_ts"].append(now)
            del ui["img_ts"][:-20]
            if st.telem:
                ui["err_hist"].append(st.telem["err"])
                ui["steer_hist"].append(st.telem["steer"])
                del ui["err_hist"][:-240]
                del ui["steer_hist"][:-240]

        if (st.gray is not None and (st.images, ui["seq"]) != ui["draw_key"]
                and now - ui["last_draw"] > 0.04):
            ui["last_draw"] = now
            ui["draw_key"] = (st.images, ui["seq"])
            refresh_image()
        elif photo["item"] is None and not ui["demo"]:
            draw_placeholder()

        if now - ui["last_panel"] > 0.15:
            ui["last_panel"] = now
            update_panel()
            draw_wave()
            if st.gray is not None and now - ui["last_save"] > 10.0 and not demo:
                ui["last_save"] = now
                try:
                    save_png(os.path.join(imgdir, "auto_%d.png" % int(now)), quiet=True)
                except Exception:
                    pass

        # 链路自愈：静默 3 秒提示，8 秒重连
        if ui["link"] is not None:
            idle = now - ui["last_rx"]
            if idle > 3.0:
                set_tip("链路静默 %.0f 秒（共收到 %d 字节），正在等数据…"
                        % (idle, ui["rx_bytes"]), "warn")
            if idle > 8.0:
                on_link_lost("链路静默 %.0f 秒" % idle)
            # 只收到数值、一直没有图：每 4 秒幂等补一次 V
            elif parser.frames > 0 and st.images <= ui["image_base"]:
                if now - ui["last_nudge"] > 4.0:
                    ui["last_nudge"] = now
                    send("V")
                    set_tip("只收到数值、没有图像：已自动重发 V", "warn")

    def pump():
        try:
            pump_once()
        except Exception as e:
            _log("刷新异常: %r" % (e,))
            try:
                set_tip("界面刷新异常，已自动恢复：%s" % e, "err")
            except Exception:
                pass
        finally:
            if ui["alive"]:
                root.after(20, pump)

    def on_close():
        ui["alive"] = False
        close_link(silent=True)
        rec = ui["rec"]
        ui["rec"] = None
        if rec is not None:
            try:
                rec.finish()
            except Exception:
                pass
        try:
            root.destroy()
        except Exception:
            pass

    # ================= 顶部：品牌 + 连接 =================
    header = tk.Frame(root, bg=PAGE)
    header.pack(side="top", fill="x", padx=z(16), pady=(z(12), z(8)))

    brand = tk.Frame(header, bg=PAGE)
    brand.pack(side="left")
    label(brand, "VisionTrack", size=17, bold=True).pack(anchor="w")
    label(brand, "蓝牙图传调试台", fg=MUTED, size=9).pack(anchor="w", pady=(z(1), 0))

    ctl = tk.Frame(header, bg=PAGE)
    ctl.pack(side="right")
    conn_box = tk.Frame(ctl, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
    conn_box.pack(side="left", padx=(0, z(8)))
    conn_dot = tk.Label(conn_box, text="●", fg=AMBER, bg=CARD, font=(UI, 11))
    conn_dot.pack(side="left", padx=(z(10), z(4)), pady=z(5))
    conn_txt = tk.Label(conn_box, text="未连接", fg=DIM, bg=CARD, font=(UI, 10))
    conn_txt.pack(side="left", padx=(0, z(12)), pady=z(5))

    tk.Label(ctl, text="端口", bg=PAGE, fg=MUTED, font=(UI, 9)).pack(side="left", padx=(0, z(4)))
    port_box = ttk.Combobox(ctl, width=7, values=[], state="readonly", style="Dark.TCombobox")
    port_box.pack(side="left", padx=(0, z(6)))
    tk.Label(ctl, text="波特率", bg=PAGE, fg=MUTED, font=(UI, 9)).pack(side="left", padx=(0, z(4)))
    baud_box = ttk.Combobox(ctl, width=7, values=["115200", "230400", "460800"],
                            state="readonly", style="Dark.TCombobox")
    baud_box.set(str(baud))
    baud_box.pack(side="left", padx=(0, z(8)))

    button(ctl, "自动找", lambda: auto_connect()).pack(side="left", padx=(0, z(4)))
    button(ctl, "连接", lambda: do_connect(), "primary").pack(side="left", padx=(0, z(4)))
    button(ctl, "断开", lambda: disconnect()).pack(side="left")

    # ================= 底部：工具条 + 提示 =================
    foot = tk.Frame(root, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
    foot.pack(side="bottom", fill="x", padx=z(16), pady=(z(10), z(12)))

    frow = tk.Frame(foot, bg=CARD)
    frow.pack(fill="x", padx=z(12), pady=(z(8), z(6)))

    def group(title):
        if frow.winfo_children():
            tk.Frame(frow, bg=BORDER, width=1).pack(side="left", fill="y", padx=z(10), pady=z(2))
        g = tk.Frame(frow, bg=CARD)
        g.pack(side="left")
        label(g, title, fg=MUTED, size=9).pack(side="left", padx=(0, z(6)))
        return g

    g_mode = group("模式")
    mode_btns = {}
    for text, ch in (("停车", "0"), ("只视觉", "1"), ("闭环", "5")):
        b = button(g_mode, "%s %s" % (text, ch), lambda c=ch: send(c))
        b.pack(side="left", padx=(0, z(4)))
        mode_btns[ch] = b

    g_rc = group("遥控")
    rc_btn = button(g_rc, "遥控驾驶  F2", lambda: open_remote())
    rc_btn.pack(side="left", padx=(0, z(4)))
    root.bind("<F2>", lambda e: open_remote())

    g_img = group("图像")
    img_btn = button(g_img, "图像 开/关  v", lambda: send("v"))
    img_btn.pack(side="left", padx=(0, z(4)))
    src_btn = button(g_img, "图源 IPM  s", lambda: send("s"))
    src_btn.pack(side="left", padx=(0, z(4)))
    res_btn = button(g_img, "分辨率 188×120  g", lambda: send("g"))
    res_btn.pack(side="left", padx=(0, z(4)))

    rec_box = tk.Frame(frow, bg=CARD)
    rec_box.pack(side="right")
    rec_btn = button(rec_box, "● 录制", lambda: toggle_rec(), "rec")
    rec_btn.pack(side="left")
    rec_info = tk.Label(rec_box, text="", bg=CARD, fg=MUTED, font=(MONO, 9),
                        width=12, anchor="e")
    rec_info.pack(side="left", padx=(z(8), 0))
    link_lbl = tk.Label(frow, text="链路 —", bg=CARD, fg=MUTED, font=(MONO, 9),
                        width=13, anchor="w")
    link_lbl.pack(side="right", padx=(0, z(18)))

    trow = tk.Frame(foot, bg=CARD)
    trow.pack(fill="x", padx=z(12), pady=(0, z(8)))
    tip = tk.Label(trow, text="", bg=CARD, fg=DIM, font=(UI, 9), anchor="w")
    tip.pack(side="left", fill="x", expand=True)
    tk.Label(trow, text="F1 帮助 · 0 停车 · 1 只视觉 · 5 闭环 · v 图像 · s 图源 · g 分辨率 · r 存图",
             bg=CARD, fg=MUTED, font=(UI, 8)).pack(side="right")

    # ================= 主体 =================
    body = tk.Frame(root, bg=PAGE)
    body.pack(side="top", fill="both", expand=True, padx=z(16))
    body.grid_columnconfigure(0, weight=0)
    body.grid_columnconfigure(1, weight=1)
    body.grid_rowconfigure(0, weight=1)

    left = tk.Frame(body, bg=PAGE)
    left.grid(row=0, column=0, sticky="nsew", padx=(0, z(12)))
    right = tk.Frame(body, bg=PAGE)
    right.grid(row=0, column=1, sticky="nsew")

    img_card, img_body, img_hint = card(left, "画面", "等待数据")
    img_hint.config(width=34, anchor="e")
    img_card.pack(fill="x")
    canvas = tk.Canvas(img_body, width=z(VW), height=z(VH), bg="#000000",
                       highlightthickness=0, bd=0)
    canvas.pack()

    legend = tk.Frame(img_body, bg=CARD)
    legend.pack(fill="x", pady=(z(8), 0))
    for txt, col in (("● 左边界", "#00ff00"), ("● 右边界", "#ff3c3c"),
                     ("● 中线", "#ffc800"), ("＋ 跟踪点", "#00ffff"),
                     ("┃ 误差线", "#ff00ff")):
        label(legend, txt, fg=col, size=8).pack(side="left", padx=(0, z(10)))

    wave_card, wave_body, wave_hint = card(left, "波形", "err / steer")
    wave_card.pack(fill="both", expand=True, pady=(z(12), 0))
    wave = tk.Canvas(wave_body, height=z(112), bg=CARD2, highlightthickness=0, bd=0)
    wave.pack(fill="both", expand=True)

    num_card, num_body, num_hint = card(right, "实时数值", "等待遥测")
    num_hint.config(width=10, anchor="e")
    num_card.pack(fill="x")

    tiles = {}
    tgrid = tk.Frame(num_body, bg=CARD)
    tgrid.pack(fill="x")
    for i, (key, title, unit, color) in enumerate((
            ("err", "横向误差", "px", ACC),
            ("steer", "转向量", "", AMBER),
            ("speed", "速度指令", "", GREEN),
            ("fps", "画面帧率", "fps", VIOLET))):
        t = tk.Frame(tgrid, bg=CARD2, highlightbackground=BORDER, highlightthickness=1)
        t.grid(row=0, column=i, sticky="nsew", padx=(0 if i == 0 else z(8), 0))
        tgrid.grid_columnconfigure(i, weight=1)
        label(t, title, fg=MUTED, size=9, bg=CARD2).pack(anchor="w", padx=z(10), pady=(z(7), 0))
        row = tk.Frame(t, bg=CARD2)
        row.pack(anchor="w", padx=z(10), pady=(0, z(7)))
        val = tk.Label(row, text="--", bg=CARD2, fg=color, font=(MONO, 19, "bold"),
                       width=7, anchor="w")
        val.pack(side="left")
        if unit:
            label(row, unit, fg=MUTED, size=9, bg=CARD2).pack(side="left", padx=(z(3), 0), pady=(z(8), 0))
        tiles[key] = val

    detail1 = tk.Label(num_body, text="", bg=CARD, fg=DIM, font=(MONO, 9), anchor="w")
    detail1.pack(fill="x", pady=(z(10), 0))
    detail2 = tk.Label(num_body, text="", bg=CARD, fg=MUTED, font=(UI, 9), anchor="w")
    detail2.pack(fill="x", pady=(z(3), 0))

    mot_card, mot_body, mot_hint = card(right, "电机输出", "占空比 / 目标轮速")
    mot_card.pack(fill="x", pady=(z(12), 0))
    motor_rows = {}
    for name, color in (("左轮", ACC), ("右轮", AMBER)):
        row = tk.Frame(mot_body, bg=CARD)
        row.pack(fill="x", pady=z(4))
        label(row, name, fg=DIM, size=9).pack(side="left", padx=(0, z(8)))
        dir_lbl = tk.Label(row, text="—", fg=DIM, bg=CARD, width=6, anchor="w", font=(UI, 9))
        dir_lbl.pack(side="left")
        bar = tk.Canvas(row, height=z(10), bg=CARD, highlightthickness=0, bd=0)
        bar.pack(side="left", fill="x", expand=True, padx=z(8))
        pct = tk.Label(row, text="--", fg=color, bg=CARD, font=(MONO, 11, "bold"),
                       anchor="e", width=8)
        pct.pack(side="left")
        tgt = tk.Label(row, text="", fg=MUTED, bg=CARD, font=(MONO, 9), anchor="e", width=10)
        tgt.pack(side="left", padx=(0, z(2)))
        motor_rows[name] = (dir_lbl, bar, pct, tgt)

    stat_card, stat_body, ring_detail = card(right, "状态", "环岛候选等待遥测")
    stat_card.pack(fill="x", pady=(z(12), 0))
    chips = {}
    sgrid = tk.Frame(stat_body, bg=CARD)
    sgrid.pack(fill="x")
    for i, key in enumerate(("路段", "模式", "摄像头", "帧龄", "环岛")):
        r, c = divmod(i, 3)
        cell = tk.Frame(sgrid, bg=CARD)
        cell.grid(row=r, column=c, sticky="w", padx=(0, z(20)), pady=z(4))
        sgrid.grid_columnconfigure(c, weight=1)
        label(cell, key, fg=MUTED, size=9).pack(side="left", padx=(0, z(6)))
        v = tk.Label(cell, text="—", bg=CARD, fg=FGTXT, font=(UI, 9, "bold"),
                     width=12, anchor="w")
        v.pack(side="left")
        chips[key] = v

    tool_card, tool_body, _ = card(right, "工具", "")
    tool_card.pack(fill="x", pady=(z(12), 0))
    tool_grid = tk.Frame(tool_body, bg=CARD)
    tool_grid.pack(fill="x")
    for i, (text, cmd) in enumerate((("存图  r", save_png), ("重发图  V", nudge_image),
                                     ("诊断", show_diag), ("调参  t", open_param_win),
                                     ("测蜂鸣器  m", beep_test),
                                     ("记录夹", open_rec_dir), ("帮助  F1", show_help))):
        r, c = divmod(i, 4)             # 4 列：7 个按钮也只占两行，不会把卡片撑高被裁掉
        b = button(tool_grid, text, cmd)
        b.grid(row=r, column=c, sticky="ew", padx=(0 if c == 0 else z(6), 0), pady=z(3))
        tool_grid.grid_columnconfigure(c, weight=1)

    # ================= 启动 =================
    if demo:
        set_tip("演示模式：画面和数值都是假的，按钮/图例/调参窗口可以照常点", "info")
    else:
        set_tip("准备就绪：先给蓝牙配对，再点右上角『连接』；按 F1 看快捷键", "info")
    if not gui_test:
        _dark_titlebar(root)
    root.after(120, refresh_ports)
    root.bind("<Key>", on_key)

    if gui_test:
        # 透明但保持映射：窗口不可见，但布局尺寸是真的，才能检查卡片位置
        try:
            root.attributes("-alpha", 0.0)
        except tk.TclError:
            root.withdraw()
        if demo:
            ui["demo"] = True
            demo_step(st, 0.5)
            ui["last_img_t"] = time.time()
            start_rec()
            open_param_win()
            send_param("?\n")
            ui["n_param_tx"] = 0        # 从这里开始数：读参数本身不该往车上写任何参数
            # 把「不带硬件的按钮」也跑一遍，保证回调里没有拼错的变量
            if ui["param_win"] is not None:
                ui["param_win"].withdraw()
            help_win = show_help()
            if help_win is not None:
                help_win.withdraw()
            show_diag()
            nudge_image()
            save_png(os.path.join(imgdir, "_guitest.png"), quiet=True)
        ui["alive"] = True
        result = {}

        if demo:
            def ring_probe():
                """模拟遥控（mode=6）时的环岛证据：控制相位 0，只有视觉候选。"""
                t = st.telem
                if not t:
                    return
                t.update(mode=6, ring_state=0, ring_side=0, ring_evid=-1,
                         ring_ms=0, ring_fault=0, t_ms=5000)
                update_panel()
                t["t_ms"] = 5400          # 同一侧再持续 400ms → 应该从“检测中”变“识别到”
                update_panel()
                result["ring_manual"] = chips["环岛"].cget("text")
                result["mode_manual"] = chips["模式"].cget("text")
                result["ring_badge_txt"] = ui["ring_badge"][0]

            root.after(800, ring_probe)

        def finish():
            try:
                result["drawn"] = photo["item"] is not None
                result["items"] = len(canvas.find_all())
                result["params"] = len(pm.items)
                result["ring_tag"] = bool(canvas.find_withtag("ringtag"))
                result["ring_chip"] = chips["环岛"].cget("text")
                if ui["rec"] is not None:
                    result["recn"] = ui["rec"].n
                    result["rec_params"] = len(ui["rec"].params)
                    result["rec_params_csv"] = os.path.isfile(
                        os.path.join(ui["rec"].dir, "params_start.csv"))
                    ui["rec"].finish()
                    ui["rec"] = None
                # 回归 1：只点了『读参数』，不该有任何 P 命令发出去
                #（以前重建滑块时 sc.set() 会触发 on_scale，把整张表按刻度重写回车上）
                result["param_tx"] = ui["n_param_tx"]
                # 回归 2：遥控接手（@EVT RC）不自动开录，紧接着的 @EVT GO 也不该开
                on_evt("RC")
                on_evt("GO")
                result["rc_no_rec"] = ui["rec"] is None
                if ui["rec"] is not None:
                    ui["rec"].finish()
                    ui["rec"] = None
                result["img_ms"] = list(ui["img_ms"])
                result["errors"] = list(ui["errors"])
                root.update_idletasks()
                geo = {}
                clipped = []

                def walk(w):
                    for c in w.winfo_children():
                        try:
                            if c.winfo_ismapped():
                                rw, ww = c.winfo_reqwidth(), c.winfo_width()
                                rh, wh = c.winfo_reqheight(), c.winfo_height()
                                if ww > 1 and (rw > ww + 2 or rh > wh + 2):
                                    txt = ""
                                    try:
                                        txt = str(c.cget("text"))[:24]
                                    except Exception:
                                        pass
                                    clipped.append((c.winfo_class(), txt, rw, ww, rh, wh))
                        except Exception:
                            pass
                        walk(c)

                walk(root)
                result["clipped"] = clipped
                # 路段标签必须真的画在画布上（回归用：改布局时别把它弄丢）
                tags = [i for i in canvas.find_withtag("lanetag") if canvas.type(i) == "text"]
                result["lane_tag"] = canvas.itemcget(tags[0], "text") if tags else ""
                result["lane_chip"] = chips["路段"].cget("text")
                for name, w in (("画面", img_card), ("波形", wave_card), ("数值", num_card),
                                ("电机", mot_card), ("状态", stat_card), ("工具", tool_card),
                                ("底栏", foot)):
                    geo[name] = (w.winfo_x(), w.winfo_y(), w.winfo_width(), w.winfo_height())
                result["geo"] = geo
                result["win"] = (root.winfo_width(), root.winfo_height())
            except Exception as e:
                result.setdefault("errors", []).append("finish 异常: %r" % (e,))
            finally:
                # 不管自检本身出什么错，窗口一定要关，别把命令行挂住
                ui["alive"] = False
                try:
                    root.destroy()
                except Exception:
                    pass

        def hard_close():
            ui["alive"] = False
            try:
                root.destroy()
            except Exception:
                pass

        root.after(1600, finish)
        root.after(6000, hard_close)   # 兜底：自检窗口最多存在 6 秒
        root.after(120, pump)
        root.mainloop()
        shutil.rmtree(rec_dir, ignore_errors=True)
        try:
            os.remove(os.path.join(imgdir, "_guitest.png"))
        except OSError:
            pass
        ms = result.get("img_ms") or [0.0]
        med = sorted(ms)[len(ms) // 2]
        bench = 0.0
        if demo and st.gray is not None:
            # 只测“我们自己的渲染代码”：合成 + PNG 编码，不受整机忙闲影响
            t0 = time.perf_counter()
            for _ in range(20):
                make_png(st.gw, st.gh, compose_rgb(
                    st.gray, st.gw, st.gh, st.edges,
                    st.vision["tgt"] if st.vision else None,
                    st.telem["err"] if st.telem else None))
            bench = (time.perf_counter() - t0) / 20.0 * 1000.0
        print("界面自检：画布元素 %d 个，图像%s，调参 %d 个，录制 %d 帧；"
              "合成+编码 %.2f ms/帧；实际刷新中位 %.2f ms（最多 %.2f ms）"
              % (result.get("items", 0), "已绘制" if result.get("drawn") else "未绘制",
                 result.get("params", 0), result.get("recn", 0),
                 bench, med, max(ms)))
        print("窗口 %dx%d  卡片位置 %s" % (result.get("win", (0, 0))[0],
                                         result.get("win", (0, 0))[1], result.get("geo", {})))
        if result.get("clipped"):
            print("控件被裁切 %d 个：%s" % (len(result["clipped"]), result["clipped"][:8]))
        if result.get("errors"):
            raise RuntimeError("界面回调异常: %s" % result["errors"][0])
        print("路段显示：画面标签 %r，状态格 %r"
              % (result.get("lane_tag", ""), result.get("lane_chip", "")))
        print("环岛显示：画面徽标 %s，状态格 %r"
              % ("有" if result.get("ring_tag") else "无", result.get("ring_chip", "")))
        print("录制参数存档：%s 项，params_start.csv %s"
              % (result.get("rec_params", 0), "已生成" if result.get("rec_params_csv") else "没有"))
        if demo:
            if not result.get("drawn"):
                raise RuntimeError("演示模式下没有画出图像")
            if result.get("rec_params") != len(DEMO_PARAMS):
                raise RuntimeError("录制没存到发车参数：%r" % result.get("rec_params"))
            if not result.get("rec_params_csv"):
                raise RuntimeError("录制没有生成 params_start.csv")
            if not result.get("ring_tag"):
                raise RuntimeError("演示模式下没有画出环岛徽标")
            if not result.get("recn"):
                raise RuntimeError("演示模式下没有录到帧")
            if not result.get("params"):
                raise RuntimeError("演示模式下调参面板没有参数表")
            if result.get("param_tx"):
                raise RuntimeError("只是『读参数』，却往车上写了 %d 次参数"
                                   % result["param_tx"])
            if not result.get("rc_no_rec"):
                raise RuntimeError("遥控接手时又自动开录了")
            if result.get("ring_manual") != "识别到 左":
                raise RuntimeError("遥控时环岛证据没显示成『识别到 左』：%r"
                                   % result.get("ring_manual"))
            if result.get("mode_manual") != "遥控":
                raise RuntimeError("遥控模式没翻译成中文：%r" % result.get("mode_manual"))
            if result.get("ring_badge_txt") != "环岛 左 · 识别到":
                raise RuntimeError("画面环岛徽标不对：%r" % result.get("ring_badge_txt"))
            if not result.get("lane_tag", "").startswith("路段"):
                raise RuntimeError("画面上没有路段标签")
            if bench > 10.0:
                raise RuntimeError("合成+编码 %.1f ms/帧，太慢了（应该 <10ms）" % bench)
        return

    if port_hint:
        port_box.set(port_hint)
        root.after(300, do_connect)
    elif auto:
        root.after(400, auto_connect)

    root.after(40, pump)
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
    fork = parse_telem(body[:55] + bytes([0x9a]))
    assert fork["fork_phase"] == 2 and fork["fork_count"] == 1 and fork["fork_side"] == -1
    assert "fork_phase" not in got
    ext = parse_telem(body + struct.pack("<BbbbII", 3,-1,-1,0,123,4))
    assert ext["ring_side"] == -1 and ext["ring_ms"] == 123 and ext["ring_fault"] == 4
    diagnostic = parse_telem(body + struct.pack("<BbbbII", 3, -1, -1, 0, 123, 4) + bytes((7, 2)))
    assert diagnostic["ring_reason"] == 7 and diagnostic["ring_hits"] == 2

    # 停车时车端回传的 @RING 文本块：要从字节流里整块取出来（和二进制帧共存）
    p_ring = Parser()
    p_ring.feed(b"plain text before\r\n"
                b"@RING BEGIN ev=1\r\n"
                b"@RING NM total=1 b0=0 b1=0 b2=0 b3=0 b4=0 b5=0 b6=0 b7=0\r\n"
                b"@RING EV n=1 side=-1 ph=3 rs=7 c=0 g=0[00000000] h=0\r\n"
                b"@RING END\r\n")
    rd = RingDump()
    blocks = [b for b in (rd.feed(ln) for ln in p_ring.take_lines()) if b]
    assert len(blocks) == 1 and len(blocks[0]) == 4, blocks
    assert blocks[0][0].startswith("@RING BEGIN") and blocks[0][-1] == "@RING END"
    # 没有 BEGIN 的零散行（比如只有一行手抖的 @RING END）不能拼出半块
    assert RingDump().feed("@RING END") is None

    # 环岛标签：闭环相位优先；遥控时（相位 0）用视觉证据，300ms 才算“识别到”
    assert ring_badge(0, 0, 0, 0)[2] is False
    assert ring_badge(0, 0, -1, 100)[0] == "环岛 左 · 检测中"
    assert ring_badge(0, 0, 1, 500)[0] == "环岛 右 · 识别到"
    assert ring_badge(3, 1, 1, 0)[0] == "环岛 右 · 环内"
    assert ring_badge(2, -1, 0, 0)[0] == "环岛 左 · 入环"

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

    # 后台串口线程自检：收发都不在界面线程，掉线也不会卡窗口
    class _StubPort:
        def __init__(self, data):
            self.data = bytearray(data)
            self.written = bytearray()
            self.closed = False

        def read(self, n=4096):
            out = bytes(self.data[:n])
            del self.data[:n]
            return out

        def write(self, data):
            self.written += bytes(data)
            return len(data)

        def close(self):
            self.closed = True

    stub = _StubPort(stream)
    link = SerialLink(stub)
    got = bytearray()
    t_end = time.time() + 2.0
    while time.time() < t_end and len(got) < len(stream):
        try:
            got += link.rx.get(timeout=0.05)
        except queue.Empty:
            pass
    link.send(b"x")
    time.sleep(0.2)
    link.close()
    time.sleep(0.2)
    assert bytes(got) == bytes(stream), "后台线程没收全数据 %d/%d" % (len(got), len(stream))
    assert b"x" in stub.written, "后台线程没把命令写出去"
    print("后台串口自检通过：收到 %d 字节，写出 %r，线程已退出" % (len(got), bytes(stub.written)))
    print("串口列表：", list_ports() or "（没有）")

    # 在线调参协议自检（和固件 param_store.c 的文本格式一致）
    p2 = Parser()
    p2.feed(b"@PBEGIN 2\r\n")
    p2.feed(b"@P 0 kp 0.0200 0.0000 0.1000 0.0200 4\r\n")
    p2.feed(b"@P 1 ratio 160 20 250 160 0\r\n")
    p2.feed(b"@PEND 2 0 1\r\n")
    lines = p2.take_lines()
    assert len(lines) == 4 and lines[0] == "@PBEGIN 2", lines
    assert lines[1] == "@P 0 kp 0.0200 0.0000 0.1000 0.0200 4", lines

    pdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "_param_selftest")
    os.makedirs(pdir, exist_ok=True)
    pm = ParamModel(pdir)
    try:
        for ln in lines:
            assert pm.on_line(ln), ln
        assert len(pm.items) == 2, pm.items
        assert pm.items[1]["name"] == "ratio" and pm.items[1]["dot"] == 0, pm.items
        assert pm.stored == 1 and pm.dirty == 0
        assert pm.missing == 0, "完整的参数表不该报缺项"
        # 传输丢行时 ParamModel 要能发现（上位机据此自动重读）
        pm3 = ParamModel(pdir)
        for ln in ("@PBEGIN 3", "@P 0 kp 0.0200 0.0000 0.1000 0.0200 4", "@PEND 3 0 1"):
            assert pm3.on_line(ln), ln
        assert pm3.missing == 2, pm3.missing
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
        # 停车时车端回传的环岛诊断 → ring_diag.txt
        ring_lines = ["@RING BEGIN ev=1",
                      "@RING NM total=312 b0=0 b1=0 b2=0 b3=0 b4=60 b5=80 b6=5 b7=3",
                      "@RING ST reason=5 conf_fail=2 pmax=2 blocked=0 faults=1"
                      " turn=250 loop=1140 lf=49 lfb=23",
                      "@RING EV n=1 side=-1 ph=3 rs=7 c=1 g=64[01000000] h=2 e=9 d=60"
                      " t=250 x=1140 y=0 tt=2100 p=1 ls=0 ts=12345 b=23 em=18",
                      "@RING END"]
        rec.set_ring_dump(ring_lines)
        d = rec.finish()
        assert os.path.exists(os.path.join(d, "playback.html")), "回放网页没生成"
        assert os.path.exists(os.path.join(d, "frames", "f00000.png")), "帧没保存"
        html = open(os.path.join(d, "playback.html"), encoding="utf-8").read()
        assert "f00000.png" in html and "__DATA__" not in html, "回放网页内容不对"
        # 录完的文件夹名必须带“帧数 + 录制时长”，例如 001_..._0001f_000.0s
        base = os.path.basename(d.rstrip("\\/"))
        assert re.search(r"_\d{4,}f_\d+\.\ds$", base), "文件夹名没带帧数/时长: %s" % base
        assert "_0001f_" in base, "帧数和实际不符: %s" % base
        meta = json.load(open(os.path.join(d, "meta.json"), encoding="utf-8"))
        assert meta["name"] == base and meta["frames"] == 1, "meta.json 和改名后的文件夹不一致"
        diag = os.path.join(d, "ring_diag.txt")
        assert os.path.exists(diag), "ring_diag.txt 没生成"
        txt = open(diag, encoding="utf-8").read()
        assert txt.count("@RING") == 5, "环岛诊断行数不对"
        assert "g=64[01000000]" in txt and "lfb=23" in txt, "环岛诊断内容不对"
        assert meta.get("ring_diag") is True, "meta.json 没标出 ring_diag"
        latest = open(os.path.join(tmp, "latest.txt"), encoding="utf-8").read().strip()
        assert latest == base, "latest.txt 没跟着改名更新"
        print("录制自检通过：帧+telemetry.csv+events.log+playback.html+ring_diag.txt，"
              "目录名带帧数/时长 -> %s" % base)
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
    ap.add_argument("--probe", action="store_true",
                    help="链路体检：只收不解，打印收到的字节/帧头/坏帧，判断卡在哪")
    ap.add_argument("--seconds-probe", type=float, default=6.0)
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

    if a.probe:
        if not a.port:
            ports = list_ports()
            if not ports:
                print("没有串口")
                return
            print("没给端口，用第一个：", ports[0])
            a.port = ports[0]
        run_probe(a.port, a.baud, a.seconds_probe)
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
