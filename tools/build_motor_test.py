#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
build_motor_test.py —— 编译独立的马达引脚测试固件（不改主程序）

原理和 tools/build_firmware.py 一样：调用 MounRiver Studio 自带的 RISC-V GCC，
把 motor_pin_test 的源码 + libraries 里的逐飞库/芯片 SDK 编译链接成 hex。

用法（在 VisionTrack 根目录）：
    py tools/build_motor_test.py

产物（firmware/motor_pin_test/build/）：
    motor_pin_test.hex    ← 用 WCHISPTool 烧录，芯片选 CH32V307
    motor_pin_test.elf / .map / build.log

如果 Python 启动器不可用，用：
    C:/Users/feng_night/AppData/Local/Programs/Python/Python315/python.exe tools/build_motor_test.py
"""
import argparse
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
FW = ROOT / "firmware"
TEST = FW / "motor_pin_test"
OUT = TEST / "build"

DEFAULT_TOOLCHAIN = pathlib.Path(
    r"C:/SmartCarCompetition/MounRiver_Studio2/resources/app/resources/win32/"
    r"components/WCH/Toolchain/RISC-V Embedded GCC/bin"
)

# 只编译测试工程自己的代码 + 逐飞库/芯片 SDK；绝对不包含 E04_pwm_demo 的源码
SOURCE_DIRS = [
    "motor_pin_test/code",
    "motor_pin_test/user/src",
    "libraries/sdk/Core",
    "libraries/sdk/Peripheral",
    "libraries/sdk/Startup",
    "libraries/zf_common",
    "libraries/zf_components",
    "libraries/zf_device",
    "libraries/zf_driver",
]

INCLUDE_DIRS = [
    "motor_pin_test/code",
    "libraries/sdk/Core",
    "libraries/sdk/Peripheral",
    "libraries/sdk/Startup",
    "libraries/sdk/Ld",
    "libraries/zf_common",
    "libraries/zf_device",
    "libraries/zf_driver",
    "libraries/zf_components",
    "libraries/doc",
]


def build_args():
    args = [
        "-march=rv32imafc", "-mabi=ilp32f", "-msmall-data-limit=8",
        "-mno-save-restore", "-fmax-errors=20", "-O0", "-fmessage-length=0",
        "-fsigned-char", "-ffunction-sections", "-fdata-sections", "-fno-common",
        "-pedantic", "-Wunused", "-Wuninitialized", "-Wall", "-g",
    ]
    for d in INCLUDE_DIRS:
        args += ["-I", str((FW / d).resolve()).replace("\\", "/")]

    sources = []
    for d in SOURCE_DIRS:
        for f in sorted((FW / d).iterdir()):
            if f.suffix.lower() in (".c", ".s"):
                sources.append(str(f).replace("\\", "/"))
    args += sources

    args += [
        "-T", str(FW / "libraries/sdk/Ld/Link.ld").replace("\\", "/"),
        "-nostartfiles", "-Xlinker", "--gc-sections",
        "-L", str(FW / "libraries/zf_device").replace("\\", "/"),
        "-Wl,-Map," + str(OUT / "motor_pin_test.map").replace("\\", "/"),
        "--specs=nano.specs", "-u", "_printf_float",
        "--specs=nosys.specs", "-Wl,--print-memory-usage",
        "-o", str(OUT / "motor_pin_test.elf").replace("\\", "/"),
        "-lzf_device_config", "-lm",
    ]
    return args, len(sources)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--toolchain", default=str(DEFAULT_TOOLCHAIN),
                    help="RISC-V GCC 的 bin 目录")
    ns = ap.parse_args()

    bin_dir = pathlib.Path(ns.toolchain)
    gcc = bin_dir / "riscv-none-embed-gcc.exe"
    objcopy = bin_dir / "riscv-none-embed-objcopy.exe"
    if not gcc.exists():
        print("找不到工具链:", gcc)
        print("请用 --toolchain 指定 ...\\RISC-V Embedded GCC\\bin 目录")
        return 2

    OUT.mkdir(parents=True, exist_ok=True)
    args, n = build_args()
    rsp = OUT / "build.rsp"

    # GCC 在 Windows 下按 ANSI/GBK 读 @文件 里的路径，所以用 GBK 写
    text = "\n".join(('"%s"' % a) if " " in a else a for a in args)
    rsp.write_text(text, encoding="gbk")

    print("源文件 %d 个，开始编译..." % n)
    log = OUT / "build.log"
    with open(log, "w", encoding="utf-8", errors="replace") as fp:
        p = subprocess.run([str(gcc), "@" + str(rsp)], cwd=str(OUT),
                           stdout=fp, stderr=subprocess.STDOUT)
    rsp.unlink(missing_ok=True)

    if p.returncode != 0:
        print("编译失败，看", log)
        print(log.read_text(encoding="utf-8", errors="replace")[-3000:])
        return p.returncode

    hexf = OUT / "motor_pin_test.hex"
    subprocess.run([str(objcopy), "-O", "ihex",
                    str(OUT / "motor_pin_test.elf"), str(hexf)],
                   cwd=str(OUT), check=False)

    tail = log.read_text(encoding="utf-8", errors="replace").splitlines()
    print("\n".join(tail[-10:]))
    print("成功：", hexf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
