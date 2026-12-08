#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
attitude.py — 姿态解算（无奇异点），供 cal_replay / wall_view 共用

· 用 3×3 旋转矩阵积分陀螺，再用加速度做倾斜修正（Mahony 风格的互补滤波）
· 不用欧拉角，所以「倒着绑」「45° 斜绑」都不会出现 ±180° 跳变
· 没有磁力计：yaw（绕重力轴）只能靠陀螺积分，会缓慢漂移

对外三个函数：
    mat_track(imu, flip)          -> [(t, R)]                R: 设备系 → 世界系（世界 +Z 朝上）
    tilt_track(imu, axis, flip)   -> [(t, deg)]             某根轴与「第一帧方向」的夹角
    aim_track(imu, axis, dist)    -> [(t, x_cm, y_cm)]      瞄准点在竖直墙面上的落点
"""
import math

ACC_LSB_PER_G = 4096.0
GYR_LSB_PER_DPS = 32.8


# ---------------------------------------------------------------- 基础

def mat_vec(m, v):
    return (m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2])


def mat_mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a):
    n = math.sqrt(dot(a, a))
    if n < 1e-9:
        return (0.0, 0.0, 1.0)
    return (a[0] / n, a[1] / n, a[2] / n)


def rodrigues(axis, ang):
    """绕单位轴转 ang 弧度的旋转矩阵"""
    x, y, z = axis
    c, s = math.cos(ang), math.sin(ang)
    C = 1 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def rot_between(a, b):
    """把单位向量 a 转到 b 的最小旋转"""
    a, b = norm(a), norm(b)
    c = max(-1.0, min(1.0, dot(a, b)))
    if c > 1 - 1e-8:
        return ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    if c < -1 + 1e-8:
        # 反向：绕任意垂直轴转 180°
        tmp = (1.0, 0.0, 0.0) if abs(a[0]) < 0.9 else (0.0, 1.0, 0.0)
        return rodrigues(norm(cross(a, tmp)), math.pi)
    axis = norm(cross(a, b))
    return rodrigues(axis, math.acos(c))


UP = (0.0, 0.0, 1.0)


# ---------------------------------------------------------------- 姿态积分

def gyro_bias(imu, window_s=0.6):
    """用开头一小段（通常还没开始拉弓）估陀螺零偏，单位 dps"""
    if not imu:
        return (0.0, 0.0, 0.0)
    sel = [s for s in imu if s[0] <= window_s] or imu[:10]
    n = len(sel)
    return (sum(s[4] for s in sel) / n / GYR_LSB_PER_DPS,
            sum(s[5] for s in sel) / n / GYR_LSB_PER_DPS,
            sum(s[6] for s in sel) / n / GYR_LSB_PER_DPS)


def mat_track(imu, flip=(1, 1, 1), kp=2.0, bias_s=0.6, adaptive=True):
    """
    返回 [(t, R)]，R 把设备系向量映射到世界系（世界 +Z = 重力反方向）。

    · 先扣掉陀螺零偏（取开头 bias_s 秒的均值），这一步对 yaw 漂移很关键
    · 加速度做倾斜修正；但加速计在动作瞬间会引入线加速度，
      所以当 |a| 明显偏离 1 g 时把修正增益调小（adaptive）
    """
    if not imu:
        return []
    fx, fy, fz = flip
    bx, by, bz = gyro_bias(imu, bias_s)
    out = []
    R = None
    t_prev = None
    for (t, ax, ay, az, gx, gy, gz) in imu:
        a = (ax * fx, ay * fy, az * fz)
        if R is None:
            R = rot_between(a, UP)
        else:
            dt = t - t_prev
            if dt > 0:
                w = (math.radians(gx / GYR_LSB_PER_DPS - bx),
                     math.radians(gy / GYR_LSB_PER_DPS - by),
                     math.radians(gz / GYR_LSB_PER_DPS - bz))
                ang = math.sqrt(dot(w, w)) * dt
                if ang > 1e-12:
                    R = mat_mul(R, rodrigues(norm(w), ang))
                if kp > 0:
                    mag = math.sqrt(dot(a, a)) / ACC_LSB_PER_G
                    gain = 1.0
                    if adaptive:
                        dev = abs(mag - 1.0)
                        gain = max(0.08, 1.0 - dev * 8.0)   # 偏离 1g 越多，越不信加速计
                    g_pred = (R[2][0], R[2][1], R[2][2])
                    e = cross(norm(a), g_pred)
                    e_len = math.sqrt(dot(e, e))
                    if e_len > 1e-9:
                        R = mat_mul(R, rodrigues(norm(e), kp * gain * dt * e_len))
        out.append((t, R))
        t_prev = t
    return out


def tilt_track(imu, axis=(0, 0, 1), flip=(1, 1, 1), kp=2.0):
    """axis 与「第一帧 axis 方向」的夹角（度）"""
    Rs = mat_track(imu, flip, kp)
    if not Rs:
        return []
    u0 = norm(mat_vec(Rs[0][1], axis))
    return [(t, math.degrees(math.acos(max(-1.0, min(1.0, dot(norm(mat_vec(R, axis)), u0))))))
            for t, R in Rs]


def aim_track(imu, axis=(0, 0, 1), dist=5.0, flip=(1, 1, 1), kp=2.0):
    """
    瞄准点在竖直墙面上的落点（cm）。原点 = 第一帧时 axis 指到的位置。
    只反映转动，不含平移。
    """
    Rs = mat_track(imu, flip, kp)
    if not Rs:
        return []
    u0 = norm(mat_vec(Rs[0][1], axis))
    f = u0
    e2 = norm(tuple(UP[i] - f[i] * dot(UP, f) for i in range(3)))
    e1 = norm(cross(f, e2))
    out = []
    for t, R in Rs:
        u = norm(mat_vec(R, axis))
        s = dot(u, f)
        if s <= 0.2:
            out.append((t, None, None))
            continue
        out.append((t, dist * dot(u, e1) / s * 100.0, dist * dot(u, e2) / s * 100.0))
    return out
