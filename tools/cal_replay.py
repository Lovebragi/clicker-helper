#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
cal_replay.py — 回放 flash 里的标定记录（最多 10 条）：响片曲线 + 六轴 IMU + 姿态角

固件以二进制帧发出记录：

    BLOB,<seq>,<slot>,<len>\n  +  <len> 字节原始数据  +  \n
    ...
    CDONE,<n>\n

记录布局（见固件 calibration.h）：
    0x0000 头：magic "CAL2", seq, uptime_ms, span, noise, nshots, imu_rate
    0x0040 每箭 32 B：n_hx, n_imu, dur_ms, hx_base
    0x1000 HX delta  3×400×int32
    0x22C0 HX dt_ms  3×400×uint16
    0x2C20 IMU       3×2000×6×int16（整轴取反后的 acc/gyr，单位 LSB）

窗口：左边选记录，右边三块图 — 响片 / **姿态角（度）** / 角速度。
姿态角由加速度算：roll=atan2(ay,az)、pitch=atan2(-ax,√(ay²+az²))，
可选“以起始为零点”（弓举平时的姿态当 0°）和 X/Y/Z 轴取反（适配倒装）。

用法：
    python cal_replay.py                 # 复位设备、读回所有记录、开窗
    python cal_replay.py --file rec.bin  # 离线（--save 存下来的原始字节）
    python cal_replay.py --png out.png   # 只出图
    python cal_replay.py --synth --png x.png   # 合成数据自测
"""
import argparse
import math
import os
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

from arm_curve import Serial, segment, PHASE_COLORS

MAGIC = 0x324C4143
HDR = struct.Struct("<IIIiiHHI")
SHOT = struct.Struct("<HHiiiii8s")
OFF_SHOT, OFF_HXD = 0x0040, 0x1000
MAX_SHOTS, HX_MAX, IMU_MAX = 6, 400, 2000


def block_offsets(nshots):
    """按记录里的箭数算各数据块偏移（与固件 calibration.c 一致）"""
    off_hxt = OFF_HXD + MAX_SHOTS * HX_MAX * 4
    off_imu = off_hxt + MAX_SHOTS * HX_MAX * 2
    off_imud = off_imu + MAX_SHOTS * IMU_MAX * 12
    return off_hxt, off_imu, off_imud
SPEEDS = [0.25, 0.5, 1.0, 2.0, 4.0, 8.0]
SHOT_GAP_S = 0.6
ACC_LSB_PER_G = 4096.0      # ±8 g
GYR_LSB_PER_DPS = 32.8      # ±1000 dps


# ---------------------------------------------------------------- 读取

def collect(ser, timeout=60.0, verbose=True):
    blobs = []
    t_end = time.time() + timeout
    while time.time() < t_end:
        ln = ser.pop_line(0.15)
        if ln is None:
            continue
        if ln.startswith("BLOB,"):
            try:
                seq, slot, n = (int(x) for x in ln.split(",")[1:4])
            except ValueError:
                continue
            data = ser.read_exact(n, 10.0)
            ser.skip_newline()
            blobs.append((seq, slot, data))
            if verbose:
                print(f"  收到记录 #{seq}（槽 {slot}，{n} 字节）", flush=True)
        elif ln.startswith("CDONE"):
            break
    return blobs


def parse_record(data, seq, slot):
    magic, rseq, uptime, span, noise, nshots, imu_rate, _pad = HDR.unpack_from(data, 0)
    if magic != MAGIC:
        return None
    rec = {"seq": rseq or seq, "slot": slot, "uptime": uptime, "span": span, "noise": noise,
           "imu_rate": imu_rate or 100, "shots": {}}
    off_hxt, off_imu, off_imud = block_offsets(nshots)
    for k in range(min(nshots, MAX_SHOTS)):
        (n_hx, n_imu, dur, _base, hx_start, imu_start, session_ms,
         _p) = SHOT.unpack_from(data, OFF_SHOT + k * SHOT.size)
        n_hx = min(n_hx, HX_MAX)
        n_imu = min(n_imu, IMU_MAX)
        hx = []
        if n_hx:
            d = struct.unpack_from(f"<{n_hx}i", data, OFF_HXD + k * HX_MAX * 4)
            dt = struct.unpack_from(f"<{n_hx}H", data, off_hxt + k * HX_MAX * 2)
            t = hx_start if hx_start >= 0 else 0
            for i in range(n_hx):
                t += 0 if i == 0 else dt[i]
                hx.append((t, d[i]))
        imu = []
        if n_imu:
            raw = struct.unpack_from(f"<{n_imu * 6}h", data, off_imu + k * IMU_MAX * 12)
            idt = struct.unpack_from(f"<{n_imu}H", data, off_imud + k * IMU_MAX * 2)
            t = imu_start if imu_start >= 0 else 0
            for i in range(n_imu):
                t += 0 if i == 0 else idt[i]
                imu.append((t / 1000.0,) + tuple(raw[i * 6:(i + 1) * 6]))
        rec["shots"][k + 1] = {"hx": hx, "imu": imu, "dur_ms": dur,
                               "session_ms": session_ms}
    return rec


# ---------------------------------------------------------------- 姿态

def attitude_of(imu, flip=(1, 1, 1), smooth_s=0.15):
    """由加速度算 roll/pitch（度），返回 [(t, roll, pitch)]，已做时间平滑"""
    if not imu:
        return []
    rate = len(imu) / max(1e-3, imu[-1][0]) if imu[-1][0] > 0 else 100.0
    k = max(1, int(round(smooth_s * rate)))
    fx, fy, fz = flip
    raw = []
    for t, ax, ay, az, _gx, _gy, _gz in imu:
        ax *= fx
        ay *= fy
        az *= fz
        roll = math.degrees(math.atan2(ay, az))
        pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        raw.append((t, roll, pitch))
    out = []
    for i in range(len(raw)):
        a = max(0, i - k // 2)
        b = min(len(raw), i + k // 2 + 1)
        r = sum(x[1] for x in raw[a:b]) / (b - a)
        p = sum(x[2] for x in raw[a:b]) / (b - a)
        out.append((raw[i][0], r, p))
    return out


def zero_attitude(att, win_s=1.0):
    """用开头 win_s 秒的中位数当零点，返回 (att', roll0, pitch0)"""
    if not att:
        return att, 0.0, 0.0
    sel = [a for a in att if a[0] <= win_s] or att[:3]
    r0 = sorted(x[1] for x in sel)[len(sel) // 2]
    p0 = sorted(x[2] for x in sel)[len(sel) // 2]
    return [(t, r - r0, p - p0) for t, r, p in att], r0, p0


# ---------------------------------------------------------------- 时间轴

def build_timeline(rec, flip=(1, 1, 1), zero=True):
    """三箭按「本次标定开始」为原点放到同一条真实时间轴上"""
    hx, imu, segs, atts = [], [], {}, {}
    end = 0.0
    for k in sorted(rec["shots"]):
        sh = rec["shots"][k]
        base = (sh.get("session_ms") or 0) / 1000.0
        hx += [(base + t / 1000.0, d, k) for t, d in sh["hx"]]
        imu += [(base + t, *vals, k) for (t, *vals) in sh["imu"]]
        att = attitude_of(sh["imu"], flip)
        r0 = p0 = 0.0
        if zero:
            att, r0, p0 = zero_attitude(att)
        atts[k] = {"att": [(base + t, roll, pitch) for t, roll, pitch in att],
                   "r0": r0, "p0": p0}
        if len(sh["hx"]) >= 8:
            seg = segment(sh["hx"])
            if seg:
                seg["shot"] = k
                seg["t0_abs"] = base
                from arm_curve import phase_bounds
                seg["bounds"] = phase_bounds(seg)
                segs[k] = seg
        dur = (sh["hx"][-1][0] / 1000.0) if sh["hx"] else (sh["imu"][-1][0] if sh["imu"] else 0.0)
        end = max(end, base + dur)
    return hx, imu, segs, atts, end


# ---------------------------------------------------------------- 画图

def make_font(sz):
    from PIL import ImageFont
    for p in (r"G:\tools\fonts\NotoSansSC-Regular.otf", r"C:\Windows\Fonts\consola.ttf"):
        try:
            return ImageFont.truetype(p, sz)
        except Exception:
            pass
    return ImageFont.load_default()


def dim(hexcol, f=0.18):
    r, g, b = (int(hexcol[i:i + 2], 16) for i in (1, 3, 5))
    return (int(r * f + 22 * (1 - f)), int(g * f + 22 * (1 - f)), int(b * f + 22 * (1 - f)))


def panel(dr, box, series, title, t_end, pos, colors, labels, f10, f12, bands=True):
    x0, y0, x1, y1 = box
    dr.rectangle(box, outline=(58, 58, 68))
    dr.text((x0 + 6, y0 + 3), title, fill=(210, 210, 220), font=f12)
    allv = [v for s in series for _, v in s]
    if not allv:
        return
    lo, hi = min(allv), max(allv)
    if hi - lo < 1e-6:
        hi, lo = hi + 1, lo - 1
    pad = (hi - lo) * 0.12
    lo, hi = lo - pad, hi + pad
    px0, px1 = x0 + 54, x1 - 12
    py0, py1 = y0 + 20, y1 - 14

    def X(t):
        return px0 + (t / max(1e-6, t_end)) * (px1 - px0)

    def Y(v):
        return py1 - (v - lo) / (hi - lo) * (py1 - py0)

    for k in range(5):
        v = lo + (hi - lo) * k / 4
        yy = Y(v)
        dr.line([(px0, yy), (px1, yy)], fill=(40, 40, 48))
        dr.text((x0 + 4, yy - 6), f"{v:.1f}", fill=(135, 135, 145), font=f10)
    step = 1.0
    for cand in (0.5, 1.0, 2.0, 5.0, 10.0, 20.0):
        step = cand
        if t_end / cand <= 8:
            break
    nstep = int(t_end / step)
    for k in range(nstep + 1):
        tt = k * step
        xx = X(tt)
        dr.line([(xx, py0), (xx, py1)], fill=(34, 34, 40))
        lab = f"{tt:.1f}s" if step < 1 else f"{tt:.0f}s"
        dr.text((xx - 12, py1 + 2), lab, fill=(120, 120, 130), font=f10)

    for si, s in enumerate(series):
        pts = [(X(t), Y(v)) for t, v in s]
        if len(pts) > 1:
            dr.line(pts, fill=colors[si], width=2)
        if labels:
            dr.text((px1 - 160 + si * 56, y0 + 3), labels[si], fill=colors[si], font=f10)

    if pos is not None:
        xx = X(pos)
        if px0 <= xx <= px1:
            dr.line([(xx, py0), (xx, py1)], fill=(255, 90, 90), width=2)


def draw_view(rec, tl, pos, speed, playing, mount_note=""):
    from PIL import Image, ImageDraw
    hx, imu, segs, atts, t_end = tl
    W, H = 1180, 780
    img = Image.new("RGB", (W, H), (22, 22, 26))
    dr = ImageDraw.Draw(img)
    f10, f12, f14, f24 = make_font(11), make_font(13), make_font(15), make_font(24)

    dr.text((10, 6), f"记录 #{rec['seq']}   span={rec['span']}  noise={rec['noise']}   "
                     f"IMU {rec['imu_rate']} Hz{mount_note}   "
                     f"{'播放中' if playing else '暂停'}   {speed}×   t={pos:.1f}s / {t_end:.1f}s",
            fill=(230, 230, 240), font=f14)

    # 响片图 + 相位底色
    top = (10, 34, W - 210, 34 + 210)
    for k, seg in segs.items():
        for (name, i0, i1), col in zip(seg["bounds"], PHASE_COLORS):
            ta = seg["t0_abs"] + seg["t"][i0]
            tb = seg["t0_abs"] + seg["t"][min(i1, len(seg["t"]) - 1)]
            sx = (W - 210 - 10 - 54 - 12) / max(1e-6, t_end)
            xa = 10 + 54 + ta * sx
            xb = 10 + 54 + tb * sx
            dr.rectangle([xa, top[1] + 20, max(xb, xa + 1), top[3] - 14],
                         fill=dim(col), outline=col)
            if xb - xa > 12:
                dr.text((xa + 3, top[1] + 22), name, fill=col, font=f12)
    panel(dr, top, [[(t, d) for t, d, _ in hx]], "响片 delta（counts）", t_end, pos,
          [(90, 200, 255)], None, f10, f12)

    # 姿态角
    rolls, pitches = [], []
    for k in sorted(atts):
        for t, r, p in atts[k]["att"]:
            rolls.append((t, r))
            pitches.append((t, p))
    mid = (10, 34 + 220, W - 210, 34 + 220 + 210)
    panel(dr, mid, [rolls, pitches],
          "姿态角（度，由加速度算；roll=atan2(ay,az)，pitch=atan2(-ax,√(ay²+az²))）",
          t_end, pos, [(240, 150, 90), (150, 200, 255)], ["roll", "pitch"], f10, f12)

    # 角速度
    bot = (10, 34 + 440, W - 210, 34 + 440 + 210)
    panel(dr, bot,
          [[(t, v[3] / GYR_LSB_PER_DPS) for t, *v, _ in imu],
           [(t, v[4] / GYR_LSB_PER_DPS) for t, *v, _ in imu],
           [(t, v[5] / GYR_LSB_PER_DPS) for t, *v, _ in imu]],
          "角速度（dps）", t_end, pos,
          [(240, 120, 120), (120, 220, 120), (120, 160, 240)], ["gx", "gy", "gz"], f10, f12)

    # 右栏
    rx = W - 196
    cur_hx = None
    for t, d, k in hx:
        if t <= pos:
            cur_hx = (t, d, k)
        else:
            break
    cur_att = None
    cur_imu = None
    for k in sorted(atts):
        for (t, r, p) in atts[k]["att"]:
            if t <= pos:
                cur_att = (t, r, p, k)
        for (t, *v, _kk) in imu:
            if t <= pos:
                cur_imu = (t, v)
            else:
                break
    dr.text((rx, 40), "响片 / 姿态", fill=(150, 150, 160), font=f12)
    dr.text((rx, 56), f"{cur_hx[1]:,}" if cur_hx else "-", fill=(90, 200, 255), font=f24)
    if cur_att:
        dr.text((rx, 92), f"roll  {cur_att[1]:+6.1f}°", fill=(240, 150, 90), font=f14)
        dr.text((rx, 112), f"pitch {cur_att[2]:+6.1f}°", fill=(150, 200, 255), font=f14)
        sh = atts.get(cur_att[3])
        if sh and (abs(sh["r0"]) > 0.01 or abs(sh["p0"]) > 0.01):
            dr.text((rx, 134), f"起始 {sh['r0']:+.1f} / {sh['p0']:+.1f}", fill=(150, 150, 160),
                    font=f10)
        dr.text((rx, 150), f"第 {cur_att[3]} 箭", fill=(160, 160, 170), font=f12)
    if cur_imu:
        v = cur_imu[1]
        dr.text((rx, 172), "acc (g)", fill=(150, 150, 160), font=f12)
        for i, nm in enumerate(("x", "y", "z")):
            dr.text((rx + 6, 188 + i * 16), f"{nm} {v[i]/ACC_LSB_PER_G:+.3f}",
                    fill=(200, 200, 210), font=f12)
        dr.text((rx, 246), "gyro (dps)", fill=(150, 150, 160), font=f12)
        for i, nm in enumerate(("x", "y", "z")):
            dr.text((rx + 6, 264 + i * 16), f"{nm} {v[3+i]/GYR_LSB_PER_DPS:+.1f}",
                    fill=(200, 200, 210), font=f12)
    ph = "-"
    if cur_hx and cur_hx[2] in segs:
        seg = segs[cur_hx[2]]
        lt = cur_hx[0] - seg["t0_abs"]
        for (name, i0, i1) in seg["bounds"]:
            if seg["t"][i0] <= lt <= seg["t"][min(i1, len(seg["t"]) - 1)]:
                ph = name
    dr.text((rx, 320), f"相位 {ph}", fill=(240, 200, 90), font=f14)
    return img


# ---------------------------------------------------------------- GUI

def run_gui(records, selftest=False):
    import tkinter as tk
    from PIL import ImageTk

    st = {"idx": 0, "pos": 0.0, "speed": 3, "playing": False, "t_last": time.time(),
          "flip": [1, 1, 1], "zero": True}
    root = tk.Tk()
    root.title("StickS3 · 标定回放（响片 + 姿态 + 角速度）")
    root.configure(bg="#16161a")
    left = tk.Frame(root, bg="#16161a")
    left.pack(side="left", fill="y")
    right = tk.Frame(root, bg="#16161a")
    right.pack(side="right", fill="both", expand=True)

    lst = tk.Listbox(left, width=30, height=10, bg="#101014", fg="#d0d0d8",
                     selectbackground="#2a4a6a", font=("Consolas", 11))
    lst.pack(padx=8, pady=8, fill="y")
    for r in records:
        lst.insert("end", f"#{r['seq']}  span={r['span']}  {len(r['shots'])}箭  "
                          f"HX {sum(len(s['hx']) for s in r['shots'].values())}  "
                          f"IMU {sum(len(s['imu']) for s in r['shots'].values())}")
    if records:
        lst.selection_set(0)

    info = tk.Label(left, text="", bg="#16161a", fg="#8a8a96", justify="left", anchor="nw")
    info.pack(padx=8, pady=4, fill="x")

    # 倒装适配：翻转轴 + 以起始为零点
    opt = tk.LabelFrame(left, text="姿态", bg="#16161a", fg="#9a9aa6")
    opt.pack(padx=8, pady=6, fill="x")
    flips = []
    for i, nm in enumerate("XYZ"):
        v = tk.IntVar(value=0)
        cb = tk.Checkbutton(opt, text=f"翻转 {nm}", variable=v, bg="#16161a", fg="#c8c8d2",
                            selectcolor="#101014", activebackground="#16161a",
                            command=lambda: on_opt())
        cb.pack(anchor="w")
        flips.append(v)
    zero_var = tk.IntVar(value=1)
    tk.Checkbutton(opt, text="以起始姿态为 0°", variable=zero_var, bg="#16161a", fg="#c8c8d2",
                   selectcolor="#101014", activebackground="#16161a",
                   command=lambda: on_opt()).pack(anchor="w")

    canvas = tk.Canvas(right, bg="#16161a", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    bar = tk.Frame(right, bg="#16161a")
    bar.pack(fill="x")

    holder = {}
    cur = {"rec": None, "tl": None}

    def rebuild():
        if not cur["rec"]:
            return
        st["flip"] = [v.get() for v in flips]
        st["zero"] = bool(zero_var.get())
        cur["tl"] = build_timeline(cur["rec"], tuple(st["flip"]), st["zero"])
        t_end = cur["tl"][4]
        scale.config(to=t_end if t_end > 0 else 1)
        if st["pos"] > t_end:
            st["pos"] = t_end
        redraw()

    def redraw():
        if not cur["rec"] or not cur["tl"]:
            return
        note = "" if all(f == 1 for f in st["flip"]) else f"   翻轴{st['flip']}"
        note += "   相对起始" if st["zero"] else "   绝对角"
        img = draw_view(cur["rec"], cur["tl"], st["pos"], SPEEDS[st["speed"]], st["playing"], note)
        holder["p"] = ImageTk.PhotoImage(img)
        canvas.delete("all")
        canvas.config(width=img.width, height=img.height)
        canvas.create_image(0, 0, image=holder["p"], anchor="nw")

    def on_opt():
        rebuild()

    def load(idx):
        st["idx"] = idx
        cur["rec"] = records[idx]
        st["pos"] = 0.0
        info.config(text=f"#{records[idx]['seq']}  槽{records[idx]['slot']}\n"
                         f"span={records[idx]['span']} noise={records[idx]['noise']}")
        rebuild()

    def tick():
        now = time.time()
        dt = now - st["t_last"]
        st["t_last"] = now
        if st["playing"] and cur["tl"]:
            t_end = cur["tl"][4]
            st["pos"] += dt * SPEEDS[st["speed"]]
            if st["pos"] >= t_end:
                st["pos"] = t_end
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
        if not cur["tl"]:
            return
        t_end = cur["tl"][4]
        if st["pos"] >= t_end - 1e-6:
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

    def seek(v):
        st["pos"] = float(v)
        redraw()

    def save_png():
        from tkinter import filedialog
        p = filedialog.asksaveasfilename(defaultextension=".png")
        if p and cur["rec"]:
            note = "" if all(f == 1 for f in st["flip"]) else f"   翻轴{st['flip']}"
            note += "   相对起始" if st["zero"] else "   绝对角"
            draw_view(cur["rec"], cur["tl"], st["pos"], SPEEDS[st["speed"]],
                      st["playing"], note).save(p)

    btn_play = tk.Button(bar, text="播放", command=toggle_play, width=6)
    btn_play.pack(side="left", padx=6, pady=6)
    tk.Button(bar, text="回到开头", command=restart).pack(side="left", padx=4)
    btn_speed = tk.Button(bar, text=f"{SPEEDS[st['speed']]}×", command=cycle_speed, width=6)
    btn_speed.pack(side="left", padx=4)
    scale = tk.Scale(bar, from_=0, to=1, orient="horizontal", resolution=0.01, length=520,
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


# ---------------------------------------------------------------- 合成数据（自测）

def synth_record(seq=1):
    """造一条记录：弓举平 → 20° → 拉弓到 35° → 撒放（响片断崖）"""
    rate = 100
    shots = {}
    t0 = 0.0
    for k in (1, 2, 3):
        imu = []
        hx = []
        for i in range(int(4.0 * rate)):
            t = i / rate
            # 姿态：一开始 20°，拉弓 1.5~3.0 s 渐变到 35°，3.2 s 后回到 20°
            ang = 20.0
            if 1.5 <= t < 3.0:
                ang = 20.0 + (t - 1.5) / 1.5 * 15.0
            elif t >= 3.0:
                ang = 35.0 - min(1.0, (t - 3.0)) * 15.0
            r = math.radians(ang)
            # 设备倒装：z 轴朝下的分量 = cos，y 轴分量 = sin（取反后的存法）
            ax = 0.0
            ay = math.sin(r) * ACC_LSB_PER_G
            az = math.cos(r) * ACC_LSB_PER_G
            gx = 0.3 * math.sin(2 * math.pi * 3 * t)
            gy = 0.2 * math.sin(2 * math.pi * 5 * t + 1)
            gz = 0.1 * math.sin(2 * math.pi * 7 * t)
            imu.append((t, int(ax), int(ay), int(az),
                        int(gx * GYR_LSB_PER_DPS), int(gy * GYR_LSB_PER_DPS),
                        int(gz * GYR_LSB_PER_DPS)))
        for i in range(int(4.0 * 10)):
            t = i * 100
            d = int(400 + 300 * math.sin(t / 900.0))
            if t > 3000:
                d = int(2000 - (t - 3000) * 0.6)
            hx.append((t, d))
        shots[k] = {"hx": hx, "imu": imu, "dur_ms": 4000}
    return {"seq": seq, "slot": 1, "uptime": 0, "span": 1200, "noise": 60,
            "imu_rate": rate, "shots": shots}


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM8")
    ap.add_argument("--file")
    ap.add_argument("--save")
    ap.add_argument("--png")
    ap.add_argument("--synth", action="store_true")
    ap.add_argument("--flip", default="", help="翻转轴，如 xyz / y")
    ap.add_argument("--zero", type=int, default=1, help="1=以起始姿态为0°")
    ap.add_argument("--gui-test", action="store_true")
    args = ap.parse_args()

    flip = (1, 1, 1)
    fl = args.flip.lower()
    if fl:
        flip = (-1 if "x" in fl else 1, -1 if "y" in fl else 1, -1 if "z" in fl else 1)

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
        if args.save:
            with open(args.save, "wb") as fh:
                for seq, slot, data in blobs:
                    fh.write(struct.pack("<III", 0xB10B, seq, len(data)))
                    fh.write(data)
            print("saved", args.save)
        records = [r for r in (parse_record(d, s, sl) for s, sl, d in blobs) if r]

    print(f"解析出 {len(records)} 条记录")
    for r in records[:12]:
        print(f"  #{r['seq']} slot={r['slot']} span={r['span']} noise={r['noise']} "
              f"shots={ {k: (len(v['hx']), len(v['imu'])) for k, v in r['shots'].items()} }")
    if not records:
        print("没有记录：设备上还没做过标定，或 cal 分区是空的")
        return 1

    if args.png:
        rec = records[-1]
        tl = build_timeline(rec, flip, bool(args.zero))
        draw_view(rec, tl, 0.0, 1.0, False,
                  ("" if flip == (1, 1, 1) else f"   翻轴{flip}") +
                  ("   相对起始" if args.zero else "   绝对角")).save(args.png)
        print("wrote", args.png)
        return 0

    run_gui(records, selftest=args.gui_test)
    return 0


def parse_blobs_from_bytes(raw):
    out, off = [], 0
    while off + 12 <= len(raw):
        magic, seq, n = struct.unpack_from("<III", raw, off)
        if magic != 0xB10B:
            break
        off += 12
        out.append((seq, 0, raw[off:off + n]))
        off += n
    return out


if __name__ == "__main__":
    sys.exit(main())
