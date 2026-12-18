#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
build_firmware.py —— 一键编译 VisionTrack 固件（不打开 MounRiver 也能验证）

原理：调用 MounRiver Studio 自带的 RISC-V GCC，按工程相同的头文件/源文件/
链接脚本编译，生成 firmware/build_output/ 下的 elf / hex / map。

用法（在 VisionTrack 根目录）：
    python tools/build_firmware.py
    python tools/build_firmware.py --toolchain "D:/MounRiver/.../RISC-V Embedded GCC/bin"

默认工具链路径（这台电脑）：
    C:/SmartCarCompetition/MounRiver_Studio2/resources/app/resources/win32/
        components/WCH/Toolchain/RISC-V Embedded GCC/bin

注意：
  · 这是“命令行验证编译”，和 MounRiver GUI 的构建等价（同样的源码和链接脚本）。
  · 平时改代码后仍建议用 MounRiver 编译/下载；本脚本用于快速检查有没有编译错误。
  · 编译参数与工程一致：rv32imafc / O0（camera.c 内部有 pragma O2）。
"""
import argparse
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
FW = ROOT / "firmware"
OUT = FW / "build_output"

DEFAULT_TOOLCHAIN = pathlib.Path(
    r"C:/SmartCarCompetition/MounRiver_Studio2/resources/app/resources/win32/"
    r"components/WCH/Toolchain/RISC-V Embedded GCC/bin"
)

SOURCE_DIRS = [
    "E04_pwm_demo/code",
    "E04_pwm_demo/user/src",
    "libraries/sdk/Core",
    "libraries/sdk/Peripheral",
    "libraries/sdk/Startup",
    "libraries/zf_common",
    "libraries/zf_components",
    "libraries/zf_device",
    "libraries/zf_driver",
]

INCLUDE_DIRS = [
    "E04_pwm_demo/code",
    "E04_pwm_demo/user/inc",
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


def build_args(toolchain):
    args = [
        "-march=rv32imafc", "-mabi=ilp32f", "-msmall-data-limit=8",
        "-mno-save-restore", "-fmax-errors=20", "-O0", "-fmessage-length=0",
        "-fsigned-char", "-ffunction-sections", "-fdata-sections", "-fno-common",
        "-pedantic", "-Wunused", "-Wuninitialized", "-Wall", "-g",
    ]
    for path in [str(FW.parent), FW.parent.as_posix()]:
        args.append("-fdebug-prefix-map=" + path + "=.")
    for d in INCLUDE_DIRS:
        args += ["-I", str((FW / d).resolve()).replace("\\", "/")]

    sources = []
    for d in SOURCE_DIRS:
        for f in sorted((FW / d).iterdir()):
            if f.suffix.lower() in (".c", ".s"):
                sources.append(str(f).replace("\\", "/"))
    args += ["../" + pathlib.Path(src).relative_to(FW).as_posix() for src in sources]

    args += [
        "-T", str(FW / "libraries/sdk/Ld/Link.ld").replace("\\", "/"),
        "-nostartfiles", "-Xlinker", "--gc-sections",
        "-L", str(FW / "libraries/zf_device").replace("\\", "/"),
        "-Wl,-Map," + str(OUT / "E04_pwm_demo.map").replace("\\", "/"),
        "--specs=nano.specs", "-u", "_printf_float",
        "--specs=nosys.specs", "-Wl,--print-memory-usage",
        "-o", str(OUT / "E04_pwm_demo.elf").replace("\\", "/"),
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
    args, n = build_args(bin_dir)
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

    # 生成 hex
    hexf = OUT / "E04_pwm_demo.hex"
    subprocess.run([str(objcopy), "-O", "ihex",
                    str(OUT / "E04_pwm_demo.elf"), str(hexf)],
                   cwd=str(OUT), check=True)

    tail = log.read_text(encoding="utf-8", errors="replace").splitlines()
    print("\n".join(tail[-8:]))
    print("成功：", hexf)
    return 0


if __name__ == "__main__":
    sys.exit(main())
