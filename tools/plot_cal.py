#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
plot_cal.py — 把固件 dump 出来的三次校准曲线画成 PNG（只用 Pillow，不依赖 matplotlib）

固件在标定完成后把三次原始曲线存进 NVS，下次开机（或开机时按住 KEY1）会通过串口打印：

    CDUMP,1,0,0,-858
    CDUMP,1,1,102,-861
    ...

用法：
    python plot_cal.py cal.log        # 输出 cal_curves.png + 每箭统计

日志用 idf.py monitor 或任何串口工具抓到文件即可。
"""
import re
import sys
from collections import defaultdict

from PIL import Image, ImageDraw, ImageFont

LINE = re.compile(r"^CDUMP,(\d+),(\d+),(-?\d+),(-?\d+)\s*$")

FONT_PATHS = [r"C:\Windows\Fonts\consola.ttf", r"G:\tools\fonts\NotoSansSC-Regular.otf"]


def font(size):
    for p in FONT_PATHS:
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            continue
    return ImageFont.load_default()


def load(path):
    shots = defaultdict(list)
    for raw in open(path, encoding="utf-8-sig", errors="replace"):
        m = LINE.match(raw.strip())
        if m:
            shot, idx, t, d = (int(x) for x in m.groups())
            shots[shot].append((t, d, idx))
    for k in shots:
        shots[k].sort(key=lambda x: x[2])
    return shots


def stats(samples):
    d = [x[1] for x in samples]
    base = sum(d[:3]) / max(1, len(d[:3]))
    peak = max(d) - base
    trough = min(d) - base
    worst = 0.0
    for i in range(1, len(samples)):
        dt = samples[i][0] - samples[i - 1][0]
        if dt > 0:
            slope = (samples[i][1] - samples[i - 1][1]) / dt * 1000.0
            worst = min(worst, slope)
    return base, peak, trough, worst


def draw_panel(img, dr, box, samples, title, base):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(210, 210, 215))
    t = [s[0] / 1000.0 for s in samples]
    d = [s[1] for s in samples]
    if not d:
        return
    lo, hi = min(d), max(d)
    if hi - lo < 1:
        hi, lo = lo + 1, lo - 1
    pad = (hi - lo) * 0.12
    lo -= pad
    hi += pad
    tmax = max(t) if max(t) > 0 else 1.0

    def px(i):
        return x0 + 46 + (t[i] / tmax) * (x1 - x0 - 60)

    def py(v):
        return y1 - 24 - (v - lo) / (hi - lo) * (y1 - y0 - 58)

    # 网格 + 坐标
    f = font(12)
    dr.text((x0 + 6, y0 + 3), title, fill=(30, 30, 35), font=font(13))
    for k in range(5):
        v = lo + (hi - lo) * k / 4
        yy = py(v)
        dr.line([(x0 + 46, yy), (x1 - 14, yy)], fill=(238, 238, 242))
        dr.text((x0 + 4, yy - 7), f"{v:.0f}", fill=(120, 120, 130), font=f)
    # 基线
    dr.line([(x0 + 46, py(base)), (x1 - 14, py(base))], fill=(150, 150, 150))
    # 曲线
    pts = [(px(i), py(d[i])) for i in range(len(d))]
    dr.line(pts, fill=(30, 110, 200), width=2)
    for p in pts:
        dr.ellipse([p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2], fill=(30, 110, 200))
    # 时间轴
    for k in range(5):
        tt = tmax * k / 4
        xx = x0 + 46 + (tt / tmax) * (x1 - x0 - 60)
        dr.text((xx - 10, y1 - 18), f"{tt:.1f}s", fill=(120, 120, 130), font=f)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    shots = load(sys.argv[1])
    if not shots:
        print("没找到 CDUMP 行；日志里应该有 'CDUMP,' 开头的行")
        return 1

    keys = sorted(shots)
    W, H = 1000, 220 * len(keys) + 20
    img = Image.new("RGB", (W, H), (255, 255, 255))
    dr = ImageDraw.Draw(img)
    for i, shot in enumerate(keys):
        s = shots[shot]
        base, peak, trough, worst = stats(s)
        title = (f"shot {shot}   n={len(s)}   span={peak - trough:.0f}   peak={peak:+.0f}   trough={trough:+.0f}   "
                 f"max fall={worst:.0f} counts/s")
        draw_panel(img, dr, (10, 10 + i * 220, W - 10, 210 + i * 220), s, title, base)

    img.save("cal_curves.png")
    print("wrote cal_curves.png")
    for shot in keys:
        base, peak, trough, worst = stats(shots[shot])
        print(f"shot {shot}: n={len(shots[shot])} base={base:.0f} peak={peak:+.0f} "
              f"trough={trough:+.0f} fall={worst:.0f} c/s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
