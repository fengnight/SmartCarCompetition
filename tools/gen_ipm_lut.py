#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
gen_ipm_lut.py —— 重新生成逆透视查表 ipm_lut.h
==================================================
什么时候需要重新生成？
  1. 换了摄像头镜头 / 改了摄像头安装角度
  2. 重新做了相机标定（改了内参、畸变、单应性矩阵）
否则不用动，工程里已带生成好的 ipm_lut.h。

原理：
  原始工程的逆透视为每个目标像素 (row,col) 计算对应的原图像素，
  并存成指针表 uint8_t* PerImg_ip[120][188]，在 32 位机上要 90KB，
  CH32V307 只有 64KB RAM，放不下。
  这里把映射表离线算好，每 3 列存一个采样点（行、列各 1 字节），
  运行时线性插值，精度约 1 像素，占用 Flash 15KB、RAM 0。

注意：
  下面的相机内参/畸变/单应矩阵必须与 code/Perspective.c（电脑仿真版）
  中的数值保持一致，否则仿真和实车看到的图像会不一样。

用法：
  python gen_ipm_lut.py
  会同时覆盖：
    ../simulation/vision/ipm_lut.h
    ../firmware/E04_pwm_demo/code/ipm_lut.h
"""
import pathlib

W, H = 188, 120
STEP = 3

# ====== 与 Perspective.c 保持一致的标定参数 ======
cameraMatrix = [[148.404692, 0.0, 96.738556],
                [0.0, 151.874202, 50.592531],
                [0.0, 0.0, 1.0]]
distCoeffs = [-1.101773, 1.298787, -0.006304, 0.004262, -0.684578]
move_xy = [0, -9]
change_un_Mat = [[0.333333, -0.380787, 34.597222],
                 [0.0, 0.121528, 8.958333],
                 [0.0, -0.004051, 0.701389]]
# =================================================


def find_xy1(x, y):
    d = change_un_Mat[2][0] * x + change_un_Mat[2][1] * y + change_un_Mat[2][2]
    lx = int((change_un_Mat[0][0] * x + change_un_Mat[0][1] * y + change_un_Mat[0][2]) / d)
    ly = int((change_un_Mat[1][0] * x + change_un_Mat[1][1] * y + change_un_Mat[1][2]) / d)
    if 0 <= lx < W and 0 <= ly < H:
        return ly, lx
    return -1, -1


def find_xy(x, y):
    fx, fy = cameraMatrix[0][0], cameraMatrix[1][1]
    ux, uy = cameraMatrix[0][2], cameraMatrix[1][2]
    k1, k2, k3, p1, p2 = distCoeffs[0], distCoeffs[1], distCoeffs[4], distCoeffs[2], distCoeffs[3]
    xc = (x - ux) / fx
    yc = (y - uy) / fy
    r2 = xc * xc + yc * yc
    dra = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
    dtx = 2.0 * p1 * xc * yc + p2 * (r2 + 2.0 * xc * xc)
    dty = p1 * (r2 + 2.0 * yc * yc) + 2.0 * p2 * xc * yc
    xd = (xc * dra + dtx) * fx + ux
    yd = (yc * dra + dty) * fy + uy
    if 0 <= yd < H and 0 <= xd < W:
        return int(yd), int(xd)
    return -1, -1


def main():
    ncols = (W + STEP - 1) // STEP + 1
    lut = [[(255, 255)] * ncols for _ in range(H)]
    for r in range(H):
        for b in range(ncols):
            c = min(b * STEP, W - 1)
            src = find_xy1(c, r)
            if src[0] != -1:
                lut[r][b] = find_xy(src[1] - move_xy[0], src[0] - move_xy[1])

    lines = [
        '/* ipm_lut.h - 自动生成: 逆透视采样表 (每 %d 列一个采样点, 线性插值) */' % STEP,
        '#ifndef IPM_LUT_H',
        '#define IPM_LUT_H',
        '#include <stdint.h>',
        '#define IPM_LUT_STEP %d' % STEP,
        '#define IPM_LUT_COLS %d' % ncols,
        '/* [row][bucket] = (src_row, src_col); 255 表示该点无效(视作黑色) */',
        'static const uint8_t ipm_lut[%d][%d][2] = {' % (H, ncols),
    ]
    for r in range(H):
        lines.append('  {' + ','.join('{%d,%d}' % lut[r][b] for b in range(ncols)) + '},')
    lines += ['};', '#endif', '']
    text = '\n'.join(lines)

    here = pathlib.Path(__file__).resolve().parent
    targets = [
        here.parent / 'simulation' / 'vision' / 'ipm_lut.h',
        here.parent / 'firmware' / 'E04_pwm_demo' / 'code' / 'ipm_lut.h',
    ]
    for t in targets:
        t.write_text(text, encoding='utf-8')
        print('已生成', t)


if __name__ == '__main__':
    main()
