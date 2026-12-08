#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
release_zoom.py — 放大看每一箭「撒放」前后：响片 + IMU 同一条时间轴

用法：
    python release_zoom.py                     # 读设备
    python release_zoom.py --file rec.bin --png out.png
    python release_zoom.py --file rec.bin --win 3   # 以 F 为中心 ±3 秒
"""
import argparse
import math
import sys
import time

if sys.platform == "win32":
    try:
        import ctypes
        ctypes.windll.kernel32.SetConsoleOutputCP(65001)
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

import attitude as at
import cal_replay as cr
from arm_curve import Serial

COLORS = [(90, 200, 255), (240, 170, 90), (150, 230, 150)]


def find_release(hx):
    """F：单步跌幅最大处"""
    best, idx = 0, len(hx) - 1
    for i in range(1, len(hx)):
        d = hx[i - 1][1] - hx[i][1]
        if d > best:
            best, idx = d, i
    return idx, best


def make_font(sz):
    from PIL import ImageFont
    for p in (r"G:\tools\fonts\NotoSansSC-Regular.otf", r"C:\Windows\Fonts\consola.ttf"):
        try:
            return ImageFont.truetype(p, sz)
        except Exception:
            pass
    return ImageFont.load_default()


def draw(rec, win_s, png):
    from PIL import Image, ImageDraw
    f11, f13, f15 = make_font(11), make_font(13), make_font(15)
    shots = sorted(rec["shots"])
    rows = len(shots)
    W, H = 1180, 120 + rows * 230
    img = Image.new("RGB", (W, H), (20, 20, 24))
    dr = ImageDraw.Draw(img)
    dr.text((12, 8), f"记录 #{rec['seq']}  撒放窗口 ±{win_s:g}s   "
                     f"span={rec['span']} noise={rec['noise']}", fill=(230, 230, 240), font=f15)

    for r, k in enumerate(shots):
        sh = rec["shots"][k]
        hx, imu = sh["hx"], sh["imu"]
        idx, drop = find_release(hx)
        t_mid = hx[idx][0] / 1000.0
        t0, t1 = t_mid - win_s, t_mid + win_s

        x0, y0, x1, y1 = 66, 60 + r * 230, W - 150, 60 + r * 230 + 190
        dr.rectangle([x0, y0, x1, y1], outline=(58, 58, 68))
        dr.text((x0 + 6, y0 + 3), f"第 {k} 箭：撒放在 {t_mid:.2f}s，单步跌 {drop:,} counts",
                fill=(210, 210, 220), font=f13)

        sel = [(t / 1000.0, v) for t, v in hx if t0 <= t / 1000.0 <= t1]
        if not sel:
            continue
        lo = min(v for _, v in sel)
        hi = max(v for _, v in sel)

        def X(t):
            return x0 + 54 + (t - t0) / (t1 - t0) * (x1 - x0 - 60)

        def Y(v):
            return y1 - 16 - (v - lo) / max(1, (hi - lo)) * (y1 - y0 - 40)

        for q in range(5):
            v = lo + (hi - lo) * q / 4
            yy = Y(v)
            dr.line([(x0 + 54, yy), (x1 - 6, yy)], fill=(40, 40, 48))
            dr.text((x0 + 2, yy - 6), f"{v/1000:.0f}k", fill=(130, 130, 140), font=f11)
        for q in range(7):
            tt = t0 + (t1 - t0) * q / 6
            xx = X(tt)
            dr.line([(xx, y0 + 20), (xx, y1 - 16)], fill=(32, 32, 38))
            dr.text((xx - 14, y1 - 12), f"{tt:.1f}s", fill=(120, 120, 130), font=f11)

        dr.line([(X(t), Y(v)) for t, v in sel], fill=COLORS[r % 3], width=2)
        for t, v in sel:
            px, py = X(t), Y(v)
            dr.ellipse([px - 2, py - 2, px + 2, py + 2], fill=(235, 235, 240))

        # 同一时间窗的 IMU：角速度模长
        isel = [s for s in imu if t0 <= s[0] <= t1]
        if isel:
            gm = [math.sqrt(s[4] ** 2 + s[5] ** 2 + s[6] ** 2) / 32.8 for s in isel]
            gmax = max(gm) or 1.0
            dr.line([(X(s[0]), y1 - 16 - (g / gmax) * (y1 - y0 - 40) * 0.9) for s, g in zip(isel, gm)],
                    fill=(240, 120, 120), width=1)
            dr.text((x1 - 150, y0 + 4), f"|ω| max {gmax:.0f} dps", fill=(240, 120, 120), font=f11)

        dr.text((x1 + 6, y0 + 20), f"{len(sel)} 点 HX", fill=(140, 140, 150), font=f11)
        dr.text((x1 + 6, y0 + 38), f"{len(isel)} 点 IMU", fill=(140, 140, 150), font=f11)
        dr.text((x1 + 6, y0 + 62), "蓝=响片", fill=COLORS[r % 3], font=f11)
        dr.text((x1 + 6, y0 + 80), "红=|角速度|", fill=(240, 120, 120), font=f11)

    img.save(png)
    print("wrote", png)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--file")
    ap.add_argument("--png", default="release_zoom.png")
    ap.add_argument("--win", type=float, default=3.0)
    ap.add_argument("--save")
    args = ap.parse_args()

    if args.file:
        raw = open(args.file, "rb").read()
        blobs = cr.parse_blobs_from_bytes(raw)
    else:
        print(f"连接 {args.port} 读取记录…", flush=True)
        ser = Serial(args.port)
        ser.pulse_reset()
        blobs = cr.collect(ser)
        ser.close()
        if args.save:
            import struct
            with open(args.save, "wb") as fh:
                for s, sl, d in blobs:
                    fh.write(struct.pack("<III", 0xB10B, s, len(d)))
                    fh.write(d)

    recs = [r for r in (cr.parse_record(d, s, sl) for s, sl, d in blobs) if r]
    if not recs:
        print("没有记录")
        return 1
    draw(recs[-1], args.win, args.png)
    return 0


if __name__ == "__main__":
    sys.exit(main())
