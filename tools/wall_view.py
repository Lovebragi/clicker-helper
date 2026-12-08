#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
wall_view.py — 把设备的姿态投影到「靶面（竖直墙面）」上，看瞄准点轨迹

思路：
  1. 用陀螺积分 + 加速度修正（互补滤波）跟踪设备姿态（roll/pitch/yaw）；
  2. 把姿态变化换算成「瞄准点在竖直墙面上的落点」：
       X = D·tan(Δyaw)，Y = D·tan(Δpitch)    （Δ 相对第一帧）
     绕瞄准轴的 roll 不改变落点，所以和设备怎么绑、20° 夹角都不影响；
  3. 画成 2D 轨迹图（单位 cm，原点 = 开始时的瞄准点），可调距离 D。

用法：
    python wall_view.py                 # 读设备记录（会复位设备）
    python wall_view.py --file rec.bin  # 离线（cal_replay.py --save 存的文件）
    python wall_view.py --synth --png x.png
"""
import argparse
import math
import struct
import sys
import time

if sys.platform == "win32":
    try:
        import ctypes
        ctypes.windll.kernel32.SetConsoleOutputCP(65001)
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

from cal_replay import ACC_LSB_PER_G, GYR_LSB_PER_DPS, collect, parse_blobs_from_bytes, parse_record
from arm_curve import Serial

DISTS = [2.0, 5.0, 10.0, 18.0]
SPEEDS = [0.25, 0.5, 1.0, 2.0, 4.0, 8.0]


# ---------------------------------------------------------------- 数学

def mat_mul_vec(m, v):
    return (m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2])


def rot_matrix(roll, pitch, yaw):
    """设备 → 世界（世界 Z 轴朝上，X 右，Y 前？这里只用它算指向，绕 Z 的朝向是任意基准）"""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    # R = Rz(yaw) · Ry(pitch) · Rx(roll)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def scale(a, k):
    return (a[0] * k, a[1] * k, a[2] * k)


def norm(a):
    n = math.sqrt(dot(a, a)) or 1.0
    return (a[0] / n, a[1] / n, a[2] / n)


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def euler_track(imu, flip=(1, 1, 1), alpha=0.02):
    """互补滤波：陀螺积分 + 加速度修正，返回 [(t, roll, pitch, yaw)]（弧度）"""
    out = []
    roll = pitch = yaw = None
    t_prev = None
    for (t, ax, ay, az, gx, gy, gz) in imu:
        ax *= flip[0]
        ay *= flip[1]
        az *= flip[2]
        gxr = math.radians(gx / GYR_LSB_PER_DPS)
        gyr = math.radians(gy / GYR_LSB_PER_DPS)
        gzr = math.radians(gz / GYR_LSB_PER_DPS)
        r_acc = math.atan2(ay, az)
        p_acc = math.atan2(-ax, math.hypot(ay, az))
        if roll is None:
            roll, pitch, yaw = r_acc, p_acc, 0.0
        else:
            dt = max(0.0, t - t_prev)
            roll = (1 - alpha) * (roll + gxr * dt) + alpha * r_acc
            pitch = (1 - alpha) * (pitch + gyr * dt) + alpha * p_acc
            yaw += gzr * dt
        out.append((t, roll, pitch, yaw))
        t_prev = t
    return out


def wall_track(imu, flip=(1, 1, 1), dist=5.0, alpha=0.02):
    """
    瞄准点在墙面上的轨迹（cm）。

    物理模型：设备刚性固定在弓上，瞄准方向跟着设备一起转。
      · 绕竖直轴转 Δyaw   -> 落点横向移动 D·tan(Δyaw)
      · 绕水平横轴转 Δpitch -> 落点上下移动 D·tan(Δpitch)
      · 绕瞄准轴（roll）转  -> 落点不动
    所以和设备怎么绑、和 20° 夹角都无关，只看「相对第一帧」转了多少。
    返回 [(t, x_cm, y_cm)]
    """
    if not imu:
        return []
    eu = euler_track(imu, flip, alpha)
    r0, p0, y0 = eu[0][1], eu[0][2], eu[0][3]
    out = []
    for (t, roll, pitch, yaw) in eu:
        dyaw = yaw - y0
        while dyaw > math.pi:
            dyaw -= 2 * math.pi
        while dyaw < -math.pi:
            dyaw += 2 * math.pi
        dp = pitch - p0
        out.append((t, dist * math.tan(dyaw) * 100.0, -dist * math.tan(dp) * 100.0))
    return out


# ---------------------------------------------------------------- 画图

def make_font(sz):
    from PIL import ImageFont
    for p in (r"G:\tools\fonts\NotoSansSC-Regular.otf", r"C:\Windows\Fonts\consola.ttf"):
        try:
            return ImageFont.truetype(p, sz)
        except Exception:
            pass
    return ImageFont.load_default()


def nice_step(v):
    """把 v 取整到 1/2/5 × 10^n"""
    if v <= 0:
        return 1.0
    e = math.floor(math.log10(v))
    base = 10 ** e
    for m in (1, 2, 5, 10):
        if v <= m * base:
            return m * base
    return 10 * base


def draw_wall(rec, tracks, pos, dist, speed, playing, shot_colors):
    from PIL import Image, ImageDraw
    W, H = 1000, 880
    img = Image.new("RGB", (W, H), (18, 18, 22))
    dr = ImageDraw.Draw(img)
    f10, f12, f14, f22 = make_font(11), make_font(13), make_font(15), make_font(22)
    dr.text((12, 8), f"记录 #{rec['seq']}   墙面上的瞄准点轨迹：距离 {dist:g} m   "
                     f"{'播放中' if playing else '暂停'}   {speed}×   t={pos:.2f}s",
            fill=(230, 230, 240), font=f14)

    # 自动量程（按已播放+整体范围）
    allv = [abs(v) for tr in tracks for (t, x, y) in tr if x is not None for v in (x, y)]
    peak = max(allv) if allv else 1.0
    rng = max(5.0, nice_step(peak * 1.2))
    step = nice_step(rng / 4)

    x0, y0, x1, y1 = 66, 44, W - 216, H - 66
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    half = min(x1 - x0, y1 - y0) / 2

    def X(v):
        return cx + v / rng * half

    def Y(v):
        return cy - v / rng * half

    # 网格
    n = int(rng / step)
    for k in range(-n, n + 1):
        v = k * step
        col = (60, 60, 70) if k == 0 else (40, 40, 48)
        dr.line([(X(v), y0), (X(v), y1)], fill=col)
        dr.line([(x0, Y(v)), (x1, Y(v))], fill=col)
        if abs(v) > 1e-9 and (n <= 4 or k % 2 == 0):
            dr.text((X(v) - 10, y1 + 6), f"{v:.0f}", fill=(125, 125, 135), font=f10)
            dr.text((x0 - 46, Y(v) - 6), f"{v:.0f}", fill=(125, 125, 135), font=f10)
    dr.text((cx - 22, y1 + 24), "X (cm)", fill=(140, 140, 150), font=f10)
    dr.text((x0 - 60, y0 - 18), "Y (cm)", fill=(140, 140, 150), font=f10)

    # 参考圈（10/25/50 cm 里合适的几个）
    for rr in (5, 10, 20, 50, 100):
        if rr <= rng:
            dr.ellipse([X(-rr), Y(rr), X(rr), Y(-rr)], outline=(52, 52, 60))
    # 原点十字
    dr.line([(X(-rng * 0.07), Y(0)), (X(rng * 0.07), Y(0))], fill=(190, 80, 80))
    dr.line([(X(0), Y(-rng * 0.07)), (X(0), Y(rng * 0.07))], fill=(190, 80, 80))

    # 轨迹
    for si, tr in enumerate(tracks):
        col = shot_colors[si % len(shot_colors)]
        rest = [(X(x), Y(y)) for (t, x, y) in tr if x is not None and t > pos]
        done = [(X(x), Y(y)) for (t, x, y) in tr if x is not None and t <= pos]
        if len(rest) > 1:
            dr.line(rest, fill=(52, 52, 60), width=1)
        if len(done) > 1:
            dr.line(done, fill=col, width=2)
        if done:
            px, py = done[-1]
            dr.ellipse([px - 5, py - 5, px + 5, py + 5], fill=col)
            dr.text((px + 8, py - 16), f"{si + 1}", fill=col, font=f12)

    # 右栏
    rx = W - 196
    dr.text((rx, 60), "墙面落点", fill=(150, 150, 160), font=f12)
    cur = None
    for si, tr in enumerate(tracks):
        for (t, x, y) in tr:
            if x is not None and t <= pos:
                cur = (x, y, si + 1)
    if cur:
        dr.text((rx, 78), f"X {cur[0]:+8.1f} cm", fill=(120, 200, 255), font=f22)
        dr.text((rx, 108), f"Y {cur[1]:+8.1f} cm", fill=(120, 220, 160), font=f22)
        dr.text((rx, 144), f"第 {cur[2]} 箭", fill=(160, 160, 170), font=f12)
        ang = math.degrees(math.atan2(math.hypot(cur[0], cur[1]), dist * 100.0))
        dr.text((rx, 164), f"偏离 {ang:.2f}°", fill=(160, 160, 170), font=f12)
    dr.text((rx, 200), f"量程 ±{rng:.0f} cm（每格 {step:.0f}）", fill=(140, 140, 150), font=f12)
    dr.text((rx, 230), "原点 = 开始时的瞄准点", fill=(118, 118, 128), font=f10)
    dr.text((rx, 246), "姿态 = 陀螺积分 + 加速度修正", fill=(118, 118, 128), font=f10)
    dr.text((rx, 262), "只反映转动，不含平移", fill=(118, 118, 128), font=f10)
    dr.text((rx, 278), "与设备怎么绑无关（只看转动）", fill=(118, 118, 128), font=f10)
    return img

# ---------------------------------------------------------------- GUI

def run_gui(records, selftest=False, dist=5.0, flip=(1, 1, 1)):
    import tkinter as tk
    from PIL import ImageTk

    st = {"idx": 0, "pos": 0.0, "speed": 2, "playing": False, "t_last": time.time(),
          "dist": dist, "flip": list(flip)}
    COLORS = [(90, 200, 255), (240, 170, 90), (150, 230, 150)]

    root = tk.Tk()
    root.title("StickS3 · 墙面投影轨迹")
    root.configure(bg="#16161a")
    left = tk.Frame(root, bg="#16161a")
    left.pack(side="left", fill="y")
    right = tk.Frame(root, bg="#16161a")
    right.pack(side="right", fill="both", expand=True)

    lst = tk.Listbox(left, width=28, height=9, bg="#101014", fg="#d0d0d8",
                     selectbackground="#2a4a6a", font=("Consolas", 11))
    lst.pack(padx=8, pady=8, fill="y")
    for r in records:
        lst.insert("end", f"#{r['seq']}  span={r['span']}  {len(r['shots'])}箭")
    if records:
        lst.selection_set(0)

    info = tk.Label(left, text="", bg="#16161a", fg="#8a8a96", justify="left", anchor="nw")
    info.pack(padx=8, pady=4, fill="x")

    opt = tk.LabelFrame(left, text="投影", bg="#16161a", fg="#9a9aa6")
    opt.pack(padx=8, pady=6, fill="x")
    flips = []
    for i, nm in enumerate("XYZ"):
        v = tk.IntVar(value=1 if flip[i] < 0 else 0)
        tk.Checkbutton(opt, text=f"翻转 {nm}", variable=v, bg="#16161a", fg="#c8c8d2",
                       selectcolor="#101014", activebackground="#16161a",
                       command=lambda: rebuild()).pack(anchor="w")
        flips.append(v)

    canvas = tk.Canvas(right, bg="#16161a", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    bar = tk.Frame(right, bg="#16161a")
    bar.pack(fill="x")

    holder = {}
    cur = {"rec": None, "tracks": None, "t_end": 0.0}

    def rebuild():
        if not cur["rec"]:
            return
        st["flip"] = [(-1 if v.get() else 1) for v in flips]
        tracks = []
        t_end = 0.0
        for k in sorted(cur["rec"]["shots"]):
            sh = cur["rec"]["shots"][k]
            tr = wall_track(sh["imu"], tuple(st["flip"]), st["dist"])
            tracks.append(tr)
            if tr:
                t_end = max(t_end, tr[-1][0])
        cur["tracks"] = tracks
        cur["t_end"] = t_end or 1.0
        scale.config(to=cur["t_end"])
        info.config(text=f"#{cur['rec']['seq']}  槽{cur['rec']['slot']}\n"
                         f"span={cur['rec']['span']} noise={cur['rec']['noise']}\n"
                         f"时长 {cur['t_end']:.1f}s")
        btn_dist.config(text=f"{st['dist']:g} m")
        redraw()

    def redraw():
        if not cur["rec"] or cur["tracks"] is None:
            return
        img = draw_wall(cur["rec"], cur["tracks"], st["pos"], st["dist"],
                        SPEEDS[st["speed"]], st["playing"], COLORS)
        holder["p"] = ImageTk.PhotoImage(img)
        canvas.delete("all")
        canvas.config(width=img.width, height=img.height)
        canvas.create_image(0, 0, image=holder["p"], anchor="nw")

    def load(idx):
        st["idx"] = idx
        cur["rec"] = records[idx]
        st["pos"] = 0.0
        rebuild()

    def tick():
        now = time.time()
        dt = now - st["t_last"]
        st["t_last"] = now
        if st["playing"] and cur["tracks"] is not None:
            st["pos"] += dt * SPEEDS[st["speed"]]
            if st["pos"] >= cur["t_end"]:
                st["pos"] = cur["t_end"]
                st["playing"] = False
                btn_play.config(text="播放")
            scale.set(st["pos"])
            redraw()
        root.after(33, tick)

    def on_select(_e=None):
        s = lst.curselection()
        if s:
            load(s[0])

    def toggle_play():
        if cur["tracks"] is None:
            return
        if st["pos"] >= cur["t_end"] - 1e-6:
            st["pos"] = 0.0
        st["playing"] = not st["playing"]
        st["t_last"] = time.time()
        btn_play.config(text="暂停" if st["playing"] else "播放")

    def restart():
        st["pos"] = 0.0
        scale.set(0)
        redraw()

    def cycle_speed():
        st["speed"] = (st["speed"] + 1) % len(SPEEDS)
        btn_speed.config(text=f"{SPEEDS[st['speed']]}×")
        redraw()

    def cycle_dist():
        i = (DISTS.index(st["dist"]) + 1) % len(DISTS) if st["dist"] in DISTS else 0
        st["dist"] = DISTS[i]
        btn_dist.config(text=f"{st['dist']:g} m")
        rebuild()

    def seek(v):
        st["pos"] = float(v)
        redraw()

    def save_png():
        from tkinter import filedialog
        p = filedialog.asksaveasfilename(defaultextension=".png")
        if p and cur["tracks"] is not None:
            draw_wall(cur["rec"], cur["tracks"], st["pos"], st["dist"],
                      SPEEDS[st["speed"]], st["playing"], COLORS).save(p)

    btn_play = tk.Button(bar, text="播放", command=toggle_play, width=6)
    btn_play.pack(side="left", padx=6, pady=6)
    tk.Button(bar, text="回到开头", command=restart).pack(side="left", padx=4)
    btn_speed = tk.Button(bar, text=f"{SPEEDS[st['speed']]}×", command=cycle_speed, width=6)
    btn_speed.pack(side="left", padx=4)
    btn_dist = tk.Button(bar, text=f"{st['dist']:g} m", command=cycle_dist, width=6)
    btn_dist.pack(side="left", padx=4)
    scale = tk.Scale(bar, from_=0, to=1, orient="horizontal", resolution=0.01, length=420,
                     bg="#16161a", fg="#c0c0cc", highlightthickness=0, command=seek)
    scale.pack(side="left", padx=6)
    tk.Button(bar, text="导出 PNG", command=save_png).pack(side="left", padx=4)

    lst.bind("<<ListboxSelect>>", on_select)
    if records:
        load(0)
    else:
        info.config(text="没有记录：先在设备上做三次标定")
    tick()
    if selftest:
        root.withdraw()
        root.after(900, root.destroy)
    root.mainloop()


# ---------------------------------------------------------------- main

def synth_record(seq=1):
    """物理自洽的合成数据：先定义姿态随时间的变化，再由姿态反算加速度和角速度"""
    rate = 100
    T = 4.0

    def angles(t):
        roll = math.radians(20.0)                       # 设备相对重力 20°
        ramp = min(1.0, max(0.0, (t - 1.2) / 1.8))      # 1.2~3.0 s 拉弓
        yaw = math.radians(3.0) * ramp                  # 水平偏 3°
        pitch = math.radians(-1.2) * ramp               # 上下偏 1.2°
        return roll, pitch, yaw

    shots = {}
    for k in (1, 2, 3):
        imu = []
        for i in range(int(T * rate)):
            t = i / rate
            roll, pitch, yaw = angles(t)
            R = rot_matrix(roll, pitch, yaw)
            # 世界系 +Z 朝上：静止时加速度计测到的是 R^T·(0,0,1)
            ax, ay, az = R[2][0], R[2][1], R[2][2]
            r2, p2, y2 = angles(t + 0.01)
            gx = math.degrees((r2 - roll) / 0.01)
            gy = math.degrees((p2 - pitch) / 0.01)
            gz = math.degrees((y2 - yaw) / 0.01)
            imu.append((t,
                        int(ax * ACC_LSB_PER_G), int(ay * ACC_LSB_PER_G), int(az * ACC_LSB_PER_G),
                        int(gx * GYR_LSB_PER_DPS), int(gy * GYR_LSB_PER_DPS),
                        int(gz * GYR_LSB_PER_DPS)))
        hx = [(i * 100, int(500 + 200 * math.sin(i / 5.0))) for i in range(40)]
        shots[k] = {"hx": hx, "imu": imu, "dur_ms": 4000}
    return {"seq": seq, "slot": 1, "uptime": 0, "span": 1000, "noise": 50,
            "imu_rate": rate, "shots": shots}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--file")
    ap.add_argument("--png")
    ap.add_argument("--synth", action="store_true")
    ap.add_argument("--dist", type=float, default=5.0)
    ap.add_argument("--flip", default="")
    ap.add_argument("--gui-test", action="store_true")
    args = ap.parse_args()

    flip = tuple(-1 if c in args.flip.lower() else 1 for c in "xyz")

    if args.synth:
        records = [synth_record(1)]
    elif args.file:
        raw = open(args.file, "rb").read()
        records = [r for r in (parse_record(d, s, sl)
                               for s, sl, d in parse_blobs_from_bytes(raw)) if r]
    else:
        print(f"连接 {args.port}，复位设备并读取 flash 记录…", flush=True)
        ser = Serial(args.port)
        ser.pulse_reset()
        blobs = collect(ser)
        ser.close()
        records = [r for r in (parse_record(d, s, sl) for s, sl, d in blobs) if r]

    print(f"解析出 {len(records)} 条记录")
    if not records:
        print("没有记录：设备上还没做过标定")
        return 1

    if args.png:
        rec = records[-1]
        tracks = [wall_track(rec["shots"][k]["imu"], flip, args.dist)
                  for k in sorted(rec["shots"])]
        t_end = max((tr[-1][0] for tr in tracks if tr), default=1.0)
        draw_wall(rec, tracks, t_end, args.dist, 1.0, False,
                  [(90, 200, 255), (240, 170, 90), (150, 230, 150)]).save(args.png)
        print("wrote", args.png)
        return 0

    run_gui(records, selftest=args.gui_test, dist=args.dist, flip=flip)
    return 0


if __name__ == "__main__":
    sys.exit(main())
