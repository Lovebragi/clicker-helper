#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
strain_live.py — 实时窗口：横轴时间，纵轴应变片（HX711）读数

固件现在每采到一个 HX711 样本就打一行（10 Hz）：
    CSV,t_ms,ok,raw,delta,peak,zero,sps,page=0,bat=3948,pct=81

用法：
    python strain_live.py                 # 连 COM8 实时看
    python strain_live.py --port COM5
    python strain_live.py --file run.log  # 回放日志
    python strain_live.py --png out.png   # 不开窗，把当前缓冲区画成图

窗口里可以：暂停/继续、清空、切换时间窗（15/30/60/120 s）、导出 PNG/CSV。
"""
import argparse
import ctypes
import os
import sys
import time
from collections import deque
from ctypes import wintypes as wt

# Windows 控制台默认 GBK，中文会乱码
if sys.platform == "win32":
    try:
        ctypes.windll.kernel32.SetConsoleOutputCP(65001)
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

WINDOWS = [15, 30, 60, 120]


# ---------------------------------------------------------------- 串口（Win32）

class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [("ReadIntervalTimeout", wt.DWORD), ("ReadTotalTimeoutMultiplier", wt.DWORD),
                ("ReadTotalTimeoutConstant", wt.DWORD), ("WriteTotalTimeoutMultiplier", wt.DWORD),
                ("WriteTotalTimeoutConstant", wt.DWORD)]


INVALID_HANDLE = ctypes.c_void_p(-1).value


class Serial:
    def __init__(self, port):
        self.k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self.k32.CreateFileW.restype = ctypes.c_void_p
        self.k32.CreateFileW.argtypes = [wt.LPCWSTR, wt.DWORD, wt.DWORD, ctypes.c_void_p,
                                         wt.DWORD, wt.DWORD, ctypes.c_void_p]
        self.h = self.k32.CreateFileW(f"\\\\.\\{port}", 0x80000000 | 0x40000000, 0, None, 3, 0, None)
        if self.h in (INVALID_HANDLE, 0, None):
            raise OSError(ctypes.get_last_error(), f"打不开 {port}（被占用或没插？）")
        to = COMMTIMEOUTS(0xFFFFFFFF, 0xFFFFFFFF, 30, 0, 0)
        self.k32.SetCommTimeouts(ctypes.c_void_p(self.h), ctypes.byref(to))
        self.buf = b""
        self.dtr = False

    def _set_dtr(self, v):
        self.dtr = v
        self.k32.EscapeCommFunction(ctypes.c_void_p(self.h), 5 if v else 6)

    def _set_rts(self, v):
        self.k32.EscapeCommFunction(ctypes.c_void_p(self.h), 3 if v else 4)
        self._set_dtr(self.dtr)

    def lines(self, timeout=0.03):
        n = 8192
        buf = ctypes.create_string_buffer(n)
        got = wt.DWORD(0)
        t_end = time.time() + timeout
        while True:
            if self.k32.ReadFile(ctypes.c_void_p(self.h), buf, n, ctypes.byref(got), None):
                if got.value:
                    self.buf += buf.raw[:got.value]
                    break
            if time.time() > t_end:
                break
            time.sleep(0.003)
        out = []
        while b"\n" in self.buf:
            ln, self.buf = self.buf.split(b"\n", 1)
            out.append(ln.decode("utf-8", "replace").strip("\r"))
        return out

    def close(self):
        self.k32.CloseHandle(ctypes.c_void_p(self.h))


# ---------------------------------------------------------------- 解析

def parse_csv_line(ln):
    """CSV,t_ms,ok,raw,delta,peak,zero,sps[,page=..,bat=..,pct=..] → (t_ms, delta, raw) 或 None"""
    if not ln.startswith("CSV,"):
        return None
    p = ln.split(",")
    try:
        return int(p[1]), int(p[4]), int(p[3])
    except (IndexError, ValueError):
        return None


# ---------------------------------------------------------------- 画图

def make_font(sz):
    for p in (r"G:\tools\fonts\NotoSansSC-Regular.otf", r"C:\Windows\Fonts\consola.ttf"):
        try:
            from PIL import ImageFont
            return ImageFont.truetype(p, sz)
        except Exception:
            pass
    from PIL import ImageFont
    return ImageFont.load_default()


def draw(buf, window_s, paused, sps):
    """buf: deque[(t_s, delta)]；返回 PIL.Image"""
    from PIL import Image, ImageDraw
    W, H = 1120, 560
    img = Image.new("RGB", (W, H), (22, 22, 26))
    dr = ImageDraw.Draw(img)
    f10, f12, f14, f28 = make_font(11), make_font(13), make_font(15), make_font(30)

    px0, py0, px1, py1 = 64, 16, W - 190, H - 46

    if not buf:
        dr.text((px0, py0 + 200), "等待数据…（设备在菜单/Start 页都会 10 Hz 输出 CSV）",
                fill=(200, 200, 210), font=f14)
        return img

    t_now = buf[-1][0]
    t0 = max(0.0, t_now - window_s)
    vis = [(t, d) for t, d in buf if t >= t0]
    if not vis:
        vis = [buf[-1]]
    dmin = min(d for _, d in vis)
    dmax = max(d for _, d in vis)
    if dmax - dmin < 20:
        mid = (dmax + dmin) / 2
        dmin, dmax = mid - 10, mid + 10
    pad = (dmax - dmin) * 0.12
    dmin -= pad
    dmax += pad

    def X(t):
        return px0 + (t - t0) / max(0.001, (t_now - t0)) * (px1 - px0)

    def Y(v):
        return py1 - (v - dmin) / (dmax - dmin) * (py1 - py0)

    # 网格 + 刻度
    for k in range(6):
        v = dmin + (dmax - dmin) * k / 5
        yy = Y(v)
        dr.line([(px0, yy), (px1, yy)], fill=(42, 42, 50))
        dr.text((6, yy - 7), f"{v:,.0f}", fill=(140, 140, 150), font=f10)
    span_t = t_now - t0
    for k in range(7):
        tt = t0 + span_t * k / 6
        xx = X(tt)
        dr.line([(xx, py0), (xx, py1)], fill=(38, 38, 44))
        dr.text((xx - 14, py1 + 8), f"{tt:.0f}s", fill=(140, 140, 150), font=f10)

    # 零线
    if dmin < 0 < dmax:
        dr.line([(px0, Y(0)), (px1, Y(0))], fill=(70, 70, 80))
        dr.text((px0 + 4, Y(0) - 14), "0", fill=(110, 110, 120), font=f10)

    # 曲线
    pts = [(X(t), Y(d)) for t, d in vis]
    if len(pts) > 1:
        dr.line(pts, fill=(90, 200, 255), width=2)

    # 暂停时画一条竖线
    if paused:
        dr.text((px1 - 70, py0 + 4), "PAUSED", fill=(240, 160, 60), font=f14)

    # 右侧数值
    rx = px1 + 18
    cur = buf[-1][1]
    dr.text((rx, py0 + 4), "当前 delta", fill=(150, 150, 160), font=f12)
    dr.text((rx, py0 + 22), f"{cur:,}", fill=(90, 200, 255), font=f28)
    dr.text((rx, py0 + 68), f"窗口 min {dmin:,.0f}", fill=(160, 160, 170), font=f12)
    dr.text((rx, py0 + 86), f"窗口 max {dmax:,.0f}", fill=(160, 160, 170), font=f12)
    dr.text((rx, py0 + 104), f"峰峰 {(dmax - dmin):,.0f}", fill=(160, 160, 170), font=f12)
    dr.text((rx, py0 + 130), f"样本 {len(buf)}", fill=(160, 160, 170), font=f12)
    dr.text((rx, py0 + 148), f"采样 {sps:.1f} Hz", fill=(160, 160, 170), font=f12)
    dr.text((rx, py0 + 166), f"窗口 {window_s}s", fill=(160, 160, 170), font=f12)

    dr.text((8, H - 18), "横轴 时间(s)   纵轴 应变片 delta(counts)   ← 越往上越“弯”",
            fill=(110, 110, 120), font=f10)
    return img


ENABLE = {"run": True}


def run_gui(port=None, samples=None, selftest=False):
    import tkinter as tk
    from PIL import ImageTk

    buf = deque(maxlen=40000)
    if samples:
        for t, d in samples:
            buf.append((t, d))
    ser = None
    if port:
        ser = Serial(port)
        print(f"已连接 {port}，等待设备输出 CSV…（10 Hz）", flush=True)

    state = {"paused": False, "win": 1, "t0": time.time(), "sps": 0.0, "last_count": 0}

    root = tk.Tk()
    root.title("StickS3 · 应变片实时曲线")
    root.configure(bg="#16161a")
    canvas = tk.Canvas(root, bg="#16161a", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    bar = tk.Frame(root, bg="#16161a")
    bar.pack(fill="x")
    status = tk.Label(root, text="", bg="#16161a", fg="#8a8a96", anchor="w")
    status.pack(fill="x")

    holder = {}

    def redraw():
        img = draw(buf, WINDOWS[state["win"]], state["paused"], state["sps"])
        holder["p"] = ImageTk.PhotoImage(img)
        canvas.delete("all")
        canvas.config(width=img.width, height=img.height)
        canvas.create_image(0, 0, image=holder["p"], anchor="nw")

    def pump():
        got = 0
        if ser and not state["paused"]:
            for ln in ser.lines(0.02):
                r = parse_csv_line(ln)
                if r:
                    t_ms, delta, raw = r
                    buf.append((t_ms / 1000.0, delta))
                    got += 1
        now = time.time()
        if now - state["t0"] >= 1.0:
            n = len(buf)
            state["sps"] = (n - state["last_count"]) / (now - state["t0"])
            state["last_count"] = n
            state["t0"] = now
        status.config(text=f"端口 {port or '-'} | 样本 {len(buf)} | {state['sps']:.1f} Hz | "
                           f"当前 {buf[-1][1] if buf else '-'} | 窗口 {WINDOWS[state['win']]}s")
        redraw()
        root.after(100, pump)

    def toggle_pause():
        state["paused"] = not state["paused"]
        btn_pause.config(text="继续" if state["paused"] else "暂停")

    def clear():
        buf.clear()
        state["last_count"] = 0

    def cycle_window():
        state["win"] = (state["win"] + 1) % len(WINDOWS)
        btn_win.config(text=f"窗口 {WINDOWS[state['win']]}s")

    def save_png():
        from tkinter import filedialog
        p = filedialog.asksaveasfilename(defaultextension=".png")
        if p:
            draw(buf, WINDOWS[state["win"]], state["paused"], state["sps"]).save(p)

    def save_csv():
        from tkinter import filedialog
        p = filedialog.asksaveasfilename(defaultextension=".csv")
        if p:
            with open(p, "w", encoding="utf-8") as fh:
                fh.write("t_s,delta\n")
                for t, d in buf:
                    fh.write(f"{t:.3f},{d}\n")

    btn_pause = tk.Button(bar, text="暂停", command=toggle_pause)
    btn_pause.pack(side="left", padx=6, pady=6)
    tk.Button(bar, text="清空", command=clear).pack(side="left", padx=6)
    btn_win = tk.Button(bar, text=f"窗口 {WINDOWS[state['win']]}s", command=cycle_window)
    btn_win.pack(side="left", padx=6)
    tk.Button(bar, text="导出 PNG", command=save_png).pack(side="left", padx=6)
    tk.Button(bar, text="导出 CSV", command=save_csv).pack(side="left", padx=6)
    tk.Button(bar, text="退出", command=root.destroy).pack(side="right", padx=6)

    pump()
    if selftest:
        root.withdraw()
        root.after(900, root.destroy)
    root.mainloop()
    if ser:
        ser.close()


def synth(n=600):
    import math
    out = []
    for i in range(n):
        t = i * 0.1
        v = 120 * math.sin(t * 0.8) + 60 * math.sin(t * 5.0) + (400 if 20 < t < 22 else 0)
        out.append((t, int(v)))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--file")
    ap.add_argument("--png")
    ap.add_argument("--synth", action="store_true")
    ap.add_argument("--gui-test", action="store_true")
    args = ap.parse_args()

    samples = None
    if args.synth:
        samples = synth()
    if args.file:
        samples = []
        for ln in open(args.file, encoding="utf-8-sig", errors="replace"):
            r = parse_csv_line(ln.strip())
            if r:
                samples.append((r[0] / 1000.0, r[1]))

    if args.png:
        buf = deque(samples or [], maxlen=40000)
        draw(buf, 60, False, 10.0).save(args.png)
        print("wrote", args.png)
        return 0

    port = None if (args.file or args.synth) else args.port
    run_gui(port=port, samples=samples, selftest=args.gui_test)
    return 0


if __name__ == "__main__":
    sys.exit(main())
