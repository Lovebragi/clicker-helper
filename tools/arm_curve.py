#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
arm_curve.py — 响片弯曲曲线记录 / 显示 / 相位切分（Windows，无第三方依赖）

读 StickS3 的 USB 串口，画「横轴时间、纵轴响片弯曲程度」，并按射箭过程切分 A~F 六个阶段。

数据来源三选一：
  1) --live        边打边看：固件在标定记录时输出 `CAL,shot,idx,t_ms,delta`
  2) --reset       读 flash：复位设备，固件开机 dump `CDUMP,shot,idx,t_ms,delta`
  3) --file x.log  读已经存好的日志

用法：
    python arm_curve.py                     # 默认：复位设备，读取 flash 里三次标定曲线
    python arm_curve.py --live              # 实时
    python arm_curve.py --file cal.log      # 离线
    python arm_curve.py --png out.png       # 不开窗，只出图（调试用）

阶段定义（用户给的物理过程）：
    A 掰开响片上箭，响片大幅弯曲        → 最大弯曲 a
    B 上箭完成，响片搭在箭杆上，相对稳定 → 稳定弯曲 b
    C 举弓/拉弓，响片在箭杆上移动        → 在 b 附近轻微起伏
    D 响片从箭头根部移到最粗处，弯曲变大  → 最大弯曲 d
    E 从最粗处向尖端移动，弯曲变小        → 尖端处弯曲 e
    F 划过尖端击中响片座：断崖式下降 + 短暂震动
"""
import argparse
import ctypes
import sys

# Windows 控制台默认是 GBK，中文输出会变乱码；切到 UTF-8 代码页
if sys.platform == "win32":
    try:
        ctypes.windll.kernel32.SetConsoleOutputCP(65001)
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
import math
import os
import statistics
import sys
import time
from ctypes import wintypes as wt

# ---------------------------------------------------------------- 串口（Win32）


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [("ReadIntervalTimeout", wt.DWORD), ("ReadTotalTimeoutMultiplier", wt.DWORD),
                ("ReadTotalTimeoutConstant", wt.DWORD), ("WriteTotalTimeoutMultiplier", wt.DWORD),
                ("WriteTotalTimeoutConstant", wt.DWORD)]


INVALID_HANDLE = ctypes.c_void_p(-1).value
GENERIC_READ, GENERIC_WRITE, OPEN_EXISTING = 0x80000000, 0x40000000, 3


class Serial:
    def __init__(self, port, baud=115200):
        self.k32 = ctypes.WinDLL("kernel32", use_last_error=True)
        self.k32.CreateFileW.restype = ctypes.c_void_p
        self.k32.CreateFileW.argtypes = [wt.LPCWSTR, wt.DWORD, wt.DWORD, ctypes.c_void_p,
                                         wt.DWORD, wt.DWORD, ctypes.c_void_p]
        self.h = self.k32.CreateFileW(f"\\\\.\\{port}", GENERIC_READ | GENERIC_WRITE, 0, None,
                                      OPEN_EXISTING, 0, None)
        if self.h in (INVALID_HANDLE, 0, None):
            raise OSError(ctypes.get_last_error(), f"打不开 {port}（被占用或没插？）")
        to = COMMTIMEOUTS(0xFFFFFFFF, 0xFFFFFFFF, 50, 0, 0)
        self.k32.SetCommTimeouts(ctypes.c_void_p(self.h), ctypes.byref(to))
        self.buf = b""
        self.dtr = False

    def read(self, timeout=0.05):
        n = 4096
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
            time.sleep(0.005)

    def lines(self, timeout=0.05):
        """只返回完整的行，半个行留在缓冲里等下一次"""
        self.read(timeout)
        out = []
        while b"\n" in self.buf:
            ln, self.buf = self.buf.split(b"\n", 1)
            out.append(ln.decode("utf-8", "replace").strip("\r"))
        return out

    def pop_line(self, timeout=0.1):
        """取下一整行；没有就返回 None（供二进制帧解析用）"""
        self.read(timeout)
        i = self.buf.find(b"\n")
        if i < 0:
            return None
        ln, self.buf = self.buf[:i], self.buf[i + 1:]
        return ln.decode("utf-8", "replace").strip("\r")

    def read_exact(self, n, timeout=8.0):
        """读够 n 字节（二进制帧用）"""
        t_end = time.time() + timeout
        while len(self.buf) < n and time.time() < t_end:
            self.read(0.05)
        if len(self.buf) < n:
            raise TimeoutError(f"要 {n} 字节，只收到 {len(self.buf)}")
        data, self.buf = self.buf[:n], self.buf[n:]
        return data

    def skip_newline(self, timeout=1.0):
        t_end = time.time() + timeout
        while time.time() < t_end:
            if self.buf.startswith(b"\n"):
                self.buf = self.buf[1:]
                return
            if self.buf.startswith(b"\r"):
                self.buf = self.buf[1:]
                continue
            if not self.buf:
                self.read(0.02)
                continue
            return

    # ---- 控制线（照抄 esptool 的 USB-JTAG 复位序列）----
    def _set_dtr(self, v):
        self.dtr = v
        self.k32.EscapeCommFunction(ctypes.c_void_p(self.h), 5 if v else 6)

    def _set_rts(self, v):
        self.k32.EscapeCommFunction(ctypes.c_void_p(self.h), 3 if v else 4)
        # Windows 上要让驱动把 SET_CONTROL_LINE_STATE 真正发出去，得顺带写一次 DTR
        self._set_dtr(self.dtr)

    def pulse_reset(self):
        """硬复位到 app（esptool HardReset 的等价实现）：IO0 保持高，只拉 EN"""
        self._set_dtr(False)      # IO0 = HIGH → 正常启动
        self._set_rts(True)       # EN = LOW  → 复位
        time.sleep(0.2)
        self._set_rts(False)      # EN = HIGH → 运行
        time.sleep(0.2)

    def close(self):
        self.k32.CloseHandle(ctypes.c_void_p(self.h))


# ---------------------------------------------------------------- 解析

def parse(lines, shots=None, live=None):
    """从 `CAL,...` / `CDUMP,...` 行里取样本：返回 {shot: [(t_ms, delta)]}"""
    out = {}
    for ln in lines:
        ln = ln.strip()
        if not (ln.startswith("CAL,") or ln.startswith("CDUMP,")):
            continue
        p = ln.split(",")
        try:
            if p[0] == "CAL" and len(p) >= 5:
                shot, idx, t, d = int(p[1]), int(p[2]), int(p[3]), int(p[4])
                src = "CAL"
            elif p[0] == "CDUMP" and len(p) >= 5:
                shot, idx, t, d = int(p[1]), int(p[2]), int(p[3]), int(p[4])
                src = "CDUMP"
            else:
                continue
        except ValueError:
            continue
        if shots and shot not in shots:
            continue
        out.setdefault(shot, []).append((t, d, idx))
    for k in out:
        out[k].sort(key=lambda x: x[2])
        out[k] = [(t, d) for t, d, _ in out[k]]
    return out


# ---------------------------------------------------------------- 相位切分

def smooth(v, k=3):
    if len(v) < k:
        return list(v)
    out = []
    for i in range(len(v)):
        a = max(0, i - k // 2)
        b = min(len(v), i + k // 2 + 1)
        out.append(sum(v[a:b]) / (b - a))
    return out


def segment(samples):
    """输入 [(t_ms, delta)]，输出 A~F 相位边界、a/b/d/e 与归一化弯曲序列"""
    n = len(samples)
    if n < 8:
        return None
    t = [s[0] / 1000.0 for s in samples]
    raw = [float(s[1]) for s in samples]

    # 1) 基线：开头 10%（至少 4 点）的中位数
    nb = max(4, int(n * 0.10))
    base = statistics.median(raw[:nb])

    # 2) 弯曲方向：让“偏离更大”的那一侧为正
    up = max(raw) - base
    dn = base - min(raw)
    sign = 1.0 if up >= dn else -1.0
    bend = [sign * (v - base) for v in raw]
    sb = smooth(bend, 3)
    span = max(sb) - min(sb)
    if span <= 0:
        span = 1.0
    dmax = max(sb)

    # 3) A：前 40% 里第一个显著局部极大（装箭的大幅弯曲）
    lim = max(3, min(n - 2, int(n * 0.4)))
    a_i, a_val = 0, sb[0]
    for i in range(1, lim):
        if sb[i] >= sb[i - 1] and sb[i] >= sb[i + 1] and sb[i] > 0.35 * dmax:
            a_i, a_val = i, sb[i]
            break

    # 4) B：A 之后回落的平台（只在 A 后面一小段里找局部低谷，否则会找到最后的“弹回”）
    b_i = a_i
    win_end = min(n - 1, a_i + max(5, n // 3))
    if a_i + 1 < win_end:
        b_i = min(range(a_i + 1, win_end), key=lambda i: sb[i])
    b_val = statistics.median(sb[b_i:min(n, b_i + 5)])

    # 5) F：断崖（单样本跌幅最大处，且要足够大）
    diffs = [sb[i - 1] - sb[i] for i in range(1, n)]
    med = statistics.median([abs(d) for d in diffs]) or 1.0
    thr = max(4 * med, 0.12 * span)
    f_i = None
    for i in range(b_i + 1, n):
        if sb[i - 1] - sb[i] > thr:
            f_i = i
            break
    tail = f_i if f_i is not None else n

    # 6) D：B 之后（断崖之前）的最大弯曲 = 箭头最粗处
    d_i = max(range(b_i, tail), key=lambda i: sb[i])
    d_val = sb[d_i]

    # 7) E：D 之后到断崖之间的最小弯曲 = 箭头尖端
    e_i = d_i
    if d_i + 1 < tail:
        e_i = min(range(d_i + 1, tail), key=lambda i: sb[i])
    e_val = sb[e_i]

    if f_i is None:
        f_i = n - 1

    return {
        "t": t, "bend": sb, "raw": raw, "base": base, "sign": sign,
        "a": a_val, "a_i": a_i,
        "b": b_val, "b_i": b_i,
        "d": d_val, "d_i": d_i,
        "e": e_val, "e_i": e_i,
        "f_i": f_i, "f_drop": sb[f_i - 1] - sb[f_i] if f_i > 0 else 0.0,
        "tA": t[a_i], "tB": t[b_i], "tD": t[d_i], "tE": t[e_i], "tF": t[f_i],
    }


PHASES = [("A", "nock"), ("B", "hold"), ("C", "draw"), ("D", "thick"), ("E", "to tip"),
          ("F", "slip/hit")]
PHASE_COLORS = ["#f2c14e", "#7fb069", "#4a9eda", "#b06ab3", "#e07a5f", "#c0272d"]


def phase_bounds(seg):
    """A: 0..a  B: a..b  C: b..d   D: 最粗处附近  E: d..f  F: f..结尾"""
    n = len(seg["bend"])
    d0 = seg["d_i"]
    d1 = min(n - 1, d0 + 2)
    pts = [0, seg["a_i"], seg["b_i"], d0, d1, seg["f_i"], n - 1]
    for i in range(1, len(pts)):
        if pts[i] < pts[i - 1]:
            pts[i] = pts[i - 1]
    out = []
    for k, name in enumerate("ABCDEF"):
        i0 = min(pts[k], n - 1)
        i1 = min(max(pts[k + 1], i0 + 1), n - 1)
        out.append((name, i0, i1))
    return out

# ---------------------------------------------------------------- 合成数据（自测）

def synth_shot(scale=1.0):
    """造一箭（弯曲量，单位 counts）：A 装箭 → B 平台 → C 缓变 → D 最粗 → E 尖端 → F 断崖"""
    b = []
    b += [0, 0, 5]                                          # 静止
    b += [1800, 2200, 2100]                                 # A 装箭
    b += [1100, 1080, 1090, 1110, 1095, 1105, 1090, 1100]    # B 搭在箭杆上
    b += [1110, 1120, 1130, 1150, 1160, 1180]                # C 拉弓（缓慢线性）
    b += [1250, 1400, 1550, 1700, 1850, 1900]                # D 到箭头最粗处
    b += [1800, 1700, 1600, 1520]                            # E 到尖端
    b += [60, -40, 80, -30, 40]                              # F 划过尖端、击中响片座
    return [(i * 100, int(-v * scale - 500)) for i, v in enumerate(b)]

# ---------------------------------------------------------------- 绘图（PIL / Tk）

def dim(hexcol, f=0.22):
    r, g, b = (int(hexcol[i:i + 2], 16) for i in (1, 3, 5))
    bg = 24
    return (int(r * f + bg * (1 - f)), int(g * f + bg * (1 - f)), int(b * f + bg * (1 - f)))


def draw_panel(dr, font_fn, box, seg, title):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(70, 70, 80))
    if not seg:
        dr.text((x0 + 8, y0 + 8), title + "  (数据太少)", fill=(200, 60, 60), font=font_fn(13))
        return
    t, bend = seg["t"], seg["bend"]
    tmax = max(t) if t and max(t) > 0 else 1.0
    lo, hi = min(bend), max(bend)
    span = max(hi - lo, 1.0)
    lo -= span * 0.15
    hi += span * 0.15
    px0, px1 = x0 + 52, x1 - 16
    py0, py1 = y0 + 26, y1 - 26

    def X(i):
        return px0 + (t[i] / tmax) * (px1 - px0)

    def Y(v):
        return py1 - (v - lo) / (hi - lo) * (py1 - py0)

    # 相位底色 + 字母
    for (name, i0, i1), col in zip(phase_bounds(seg), PHASE_COLORS):
        dr.rectangle([X(i0), py0, max(X(i1), X(i0) + 1), py1], fill=dim(col), outline=col)
        dr.text((X(i0) + 3, py0 + 2), name, fill=col, font=font_fn(12))

    dr.text((x0 + 6, y0 + 4), title, fill=(225, 225, 230), font=font_fn(12))
    for k in range(5):
        v = lo + (hi - lo) * k / 4
        yy = Y(v)
        dr.line([(px0, yy), (px1, yy)], fill=(48, 48, 56))
        dr.text((x0 + 4, yy - 6), f"{v:.0f}", fill=(140, 140, 150), font=font_fn(10))
    for k in range(5):
        tt = tmax * k / 4
        xx = px0 + tt / tmax * (px1 - px0)
        dr.line([(xx, py0), (xx, py1)], fill=(42, 42, 50))
        dr.text((xx - 8, py1 + 6), f"{tt:.1f}s", fill=(140, 140, 150), font=font_fn(10))

    # a/b/d/e 参考线
    for key, col in (("a", "#f2c14e"), ("b", "#7fb069"), ("d", "#b06ab3"), ("e", "#e07a5f")):
        v = seg[key]
        yy = Y(v)
        dr.line([(px0, yy), (px1, yy)], fill=col)
        dr.text((px1 - 62, yy - 11), f"{key}={v:.0f}", fill=col, font=font_fn(10))

    pts = [(X(i), Y(bend[i])) for i in range(len(t))]
    dr.line(pts, fill=(235, 235, 240), width=2)
    for p in pts:
        dr.ellipse([p[0] - 2, p[1] - 2, p[0] + 2, p[1] + 2], fill=(120, 200, 255))
    # 断崖标记
    if seg["f_i"] < len(t):
        xx, yy = X(seg["f_i"]), Y(bend[seg["f_i"]])
        dr.line([(xx, py0), (xx, py1)], fill=(192, 39, 45), width=1)
        dr.text((xx + 4, py1 - 14), "F", fill=(192, 39, 45), font=font_fn(12))


def render_png(shots, path):
    from PIL import Image, ImageDraw, ImageFont

    def font(sz):
        for p in (r"C:\Windows\Fonts\consola.ttf", r"G:\tools\fonts\NotoSansSC-Regular.otf"):
            try:
                return ImageFont.truetype(p, sz)
            except OSError:
                pass
        return ImageFont.load_default()

    keys = sorted(shots)
    W, H = 1100, 200 * len(keys) + 16
    img = Image.new("RGB", (W, H), (24, 24, 28))
    dr = ImageDraw.Draw(img)
    for i, k in enumerate(keys):
        seg = segment(shots[k])
        title = f"shot {k}"
        if seg:
            title += (f"   span={seg['d'] - min(0, seg['e']):.0f}   a={seg['a']:.0f} b={seg['b']:.0f}"
                      f" d={seg['d']:.0f} e={seg['e']:.0f}")
        draw_panel(dr, font, (8, 8 + i * 200, W - 8, 192 + i * 200), seg, title)
    img.save(path)
    print("wrote", path)


# ---------------------------------------------------------------- Tk 窗口

def run_gui(shots, live=False, port=None, selftest=False):
    import tkinter as tk
    from PIL import Image, ImageDraw, ImageFont, ImageTk

    _fonts = {}

    def font(sz=12):
        if sz in _fonts:
            return _fonts[sz]
        for p in (r"C:\Windows\Fonts\consola.ttf", r"G:\tools\fonts\NotoSansSC-Regular.otf"):
            try:
                _fonts[sz] = ImageFont.truetype(p, sz)
                return _fonts[sz]
            except OSError:
                pass
        _fonts[sz] = ImageFont.load_default()
        return _fonts[sz]

    root = tk.Tk()
    root.title("StickS3 · 响片弯曲曲线")
    root.configure(bg="#18181c")

    img_holder = {}

    def redraw():
        keys = sorted(shots)
        if not keys:
            img = Image.new("RGB", (1100, 200), (24, 24, 28))
            ImageDraw.Draw(img).text((20, 90), "还没有数据：按下面按钮读取 flash / 实时 / 打开日志",
                                     fill=(200, 200, 210), font=font())
        else:
            W, H = 1100, 200 * len(keys) + 16
            img = Image.new("RGB", (W, H), (24, 24, 28))
            dr = ImageDraw.Draw(img)
            for i, k in enumerate(keys):
                seg = segment(shots[k])
                title = f"shot {k}"
                if seg:
                    title += (f"   a={seg['a']:.0f} b={seg['b']:.0f} d={seg['d']:.0f}"
                              f" e={seg['e']:.0f}   tF={seg['tF']:.1f}s")
                draw_panel(dr, font, (8, 8 + i * 200, W - 8, 192 + i * 200), seg, title)
        photo = ImageTk.PhotoImage(img)
        img_holder["p"] = photo
        canvas.delete("all")
        canvas.config(width=img.width, height=img.height)
        canvas.create_image(0, 0, image=photo, anchor="nw")
        status.config(text=f"样本：{ {k: len(v) for k, v in shots.items()} }")

    canvas = tk.Canvas(root, bg="#18181c", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    status = tk.Label(root, text="", bg="#18181c", fg="#8a8a96", anchor="w")
    status.pack(fill="x")

    bar = tk.Frame(root, bg="#18181c")
    bar.pack(fill="x")

    def load_dump():
        try:
            ser = Serial(port)
        except OSError as e:
            status.config(text=f"打开串口失败：{e}")
            return
        status.config(text="正在复位设备并读取 flash 曲线…")
        ser.pulse_reset()
        t_end = time.time() + 8
        buf = []
        while time.time() < t_end:
            buf += ser.lines(0.2)
            if any("curve dump done" in b for b in buf):
                break
        ser.close()
        got = parse(buf)
        shots.clear()
        shots.update(got)
        status.config(text=f"从 flash 读到 {len(got)} 箭" if got else "没读到数据（做过标定吗？）")
        redraw()

    def load_file():
        from tkinter import filedialog
        p = filedialog.askopenfilename(filetypes=[("log", "*.log *.txt"), ("all", "*.*")])
        if not p:
            return
        got = parse(open(p, encoding="utf-8-sig", errors="replace").read().splitlines())
        shots.clear()
        shots.update(got)
        status.config(text=f"从文件读到 {len(got)} 箭")
        redraw()

    def save_png():
        from tkinter import filedialog
        p = filedialog.asksaveasfilename(defaultextension=".png")
        if p:
            render_png(shots, p)

    tk.Button(bar, text="读取 flash（复位设备）", command=load_dump).pack(side="left", padx=6, pady=6)
    tk.Button(bar, text="打开日志文件", command=load_file).pack(side="left", padx=6)
    tk.Button(bar, text="导出 PNG", command=save_png).pack(side="left", padx=6)
    tk.Button(bar, text="重新切分", command=redraw).pack(side="left", padx=6)
    tk.Button(bar, text="退出", command=root.destroy).pack(side="right", padx=6)

    if live:
        ser = Serial(port)
        state = {"last": 0.0}

        def pump():
            got = False
            for ln in ser.lines(0.02):
                if ln.startswith("CAL,"):
                    p = ln.split(",")
                    try:
                        shots.setdefault(int(p[1]), []).append((int(p[3]), int(p[4])))
                        got = True
                    except (IndexError, ValueError):
                        pass
            if got and time.time() - state["last"] > 0.4:
                state["last"] = time.time()
                redraw()
            root.after(150, pump)

        pump()
        status.config(text="实时模式：在设备上按 K1 开始记录")

    redraw()
    if selftest:
        root.withdraw()
        root.after(800, root.destroy)
    root.mainloop()


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--file")
    ap.add_argument("--live", action="store_true", help="边打边看 CAL 流")
    ap.add_argument("--reset", action="store_true", help="复位设备并读 CDUMP（默认）")
    ap.add_argument("--png", help="不开窗，只输出 PNG")
    ap.add_argument("--synth", action="store_true", help="用合成数据自测")
    ap.add_argument("--gui-test", action="store_true", help="建窗口但立刻关掉（自检用）")
    args = ap.parse_args()

    shots = {}
    if args.synth:
        shots = {1: synth_shot(1.0), 2: synth_shot(0.92), 3: synth_shot(1.08)}
    elif args.file:
        shots = parse(open(args.file, encoding="utf-8-sig", errors="replace").read().splitlines())
    elif args.live:
        if args.png:
            print("--live 需要窗口，不能和 --png 一起用")
            return 1
        return run_gui({}, live=True, port=args.port) or 0
    else:
        ser = Serial(args.port)
        ser.pulse_reset()
        t_end = time.time() + 8
        buf = []
        while time.time() < t_end:
            buf += ser.lines(0.2)
            if any("curve dump done" in b for b in buf):
                break
        ser.close()
        shots = parse(buf)

    if not shots:
        print("没有数据。做过三次标定吗？(菜单应显示 CAL ok)  也可以 --file / --live / --synth")
        return 1

    for k in sorted(shots):
        seg = segment(shots[k])
        if not seg:
            print(f"shot {k}: 样本太少 ({len(shots[k])})")
            continue
        print(f"shot {k}: n={len(shots[k])}  a={seg['a']:.0f}  b={seg['b']:.0f}  d={seg['d']:.0f}  "
              f"e={seg['e']:.0f}  tA={seg['tA']:.1f}s tB={seg['tB']:.1f}s tD={seg['tD']:.1f}s "
              f"tE={seg['tE']:.1f}s tF={seg['tF']:.1f}s")

    if args.png:
        render_png(shots, args.png)
    else:
        run_gui(shots, port=args.port, selftest=args.gui_test)
    return 0


if __name__ == "__main__":
    sys.exit(main())
