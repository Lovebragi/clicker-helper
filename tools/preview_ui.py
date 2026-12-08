#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
preview_ui.py — 按 s3_clicker/main/screen.c 的逻辑在 PC 上画出三个界面

    menu    竖屏 135x240
    start   横屏 240x135（HX711 实时数据）
    calib   横屏 240x135（占位）

    python preview_ui.py       # 输出到 ./preview/
"""
import os
import re

from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
MAIN_DIR = os.path.normpath(os.path.join(HERE, "..", "main"))
OUT_DIR = os.environ.get("OUT_DIR", os.path.join(HERE, "preview"))


def rgb565(c):
    return (((c >> 11) & 0x1F) * 255 // 31,
            ((c >> 5) & 0x3F) * 255 // 63,
            (c & 0x1F) * 255 // 31)


C_BG = rgb565(0x1082)
C_CARD = rgb565(0x2104)
C_LINE = rgb565(0x4208)
C_DIM = rgb565(0x8410)
C_TEXT = rgb565(0xFFFF)
C_ACCENT = rgb565(0x07FF)
C_GREEN = rgb565(0x07E0)
C_RED = rgb565(0xF800)
C_YELLOW = rgb565(0xFFE0)
C_ORANGE = rgb565(0xFD20)
C_DARK = rgb565(0x0841)


def load_font():
    txt = open(os.path.join(MAIN_DIR, "font8.h"), encoding="utf-8", errors="replace").read()
    body = txt[txt.index("FONT8"):]
    raw = [int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{2})", body)]
    return [raw[i * 8:(i + 1) * 8] for i in range(95)]


FONT = load_font()


class Canvas:
    def __init__(self, w, h):
        self.w, self.h = w, h
        self.img = Image.new("RGB", (w, h), C_BG)
        self.d = ImageDraw.Draw(self.img)

    def clear(self, c=C_BG):
        self.d.rectangle([0, 0, self.w - 1, self.h - 1], fill=c)

    def fill_rect(self, x, y, w, h, c):
        if w > 0 and h > 0:
            self.d.rectangle([x, y, x + w - 1, y + h - 1], fill=c)

    def rect(self, x, y, w, h, c):
        self.d.rectangle([x, y, x + w - 1, y + h - 1], outline=c)

    def hline(self, x, y, w, c):
        self.d.line([x, y, x + w - 1, y], fill=c)

    def vline(self, x, y, h, c):
        self.d.line([x, y, x, y + h - 1], fill=c)

    def char(self, ch, x, y, scale, fg, bg=None):
        if not (32 <= ord(ch) <= 126):
            ch = "?"
        g = FONT[ord(ch) - 32]
        if bg is not None:
            self.fill_rect(x, y, 8 * scale, 8 * scale, bg)
        for gy in range(8):
            bits = g[gy]
            for gx in range(8):
                if bits & (0x80 >> gx):
                    self.fill_rect(x + gx * scale, y + gy * scale, scale, scale, fg)

    def text(self, s, x, y, scale, fg, bg=None):
        for ch in s:
            self.char(ch, x, y, scale, fg, bg)
            x += 8 * scale

    def text_center(self, s, cx, y, scale, fg, bg=None):
        self.text(s, cx - len(s) * 8 * scale // 2, y, scale, fg, bg)

    def text_right(self, s, rx, y, scale, fg, bg=None):
        self.text(s, rx - len(s) * 8 * scale, y, scale, fg, bg)


# ---------------- 与 screen.c 对应 ----------------

def header_bar(c, title, right):
    c.fill_rect(0, 0, c.w, 18, C_CARD)
    c.text(title, 4, 5, 1, C_ACCENT, C_CARD)
    if right:
        c.text_right(right, c.w - 4, 5, 1, C_DIM, C_CARD)
    c.hline(0, 18, c.w, C_LINE)


def footer_hint(c, hint, fg=C_DIM):
    c.hline(0, c.h - 22, c.w, C_LINE)
    c.fill_rect(0, c.h - 21, c.w, 21, C_CARD)
    c.text_center(hint, c.w // 2, c.h - 14, 1, fg, C_CARD)


def menu_button(c, y, label, focused):
    x, w, h = 8, c.w - 16, 52
    fill = C_ACCENT if focused else C_CARD
    fg = C_DARK if focused else C_TEXT
    c.fill_rect(x, y, w, h, fill)
    c.rect(x, y, w, h, C_TEXT if focused else C_LINE)
    c.text_center(label, c.w // 2, y + (h - 16) // 2, 2, fg, fill)


def screen_menu(v, focus):
    c = Canvas(135, 240)
    header_bar(c, "MAIN", "K1 K2")
    c.text_center("StickS3 clicker", c.w // 2, 28, 1, C_DIM)
    menu_button(c, 52, "Start", focus == 0)
    menu_button(c, 116, "Calib", focus == 1)
    if v["ok"]:
        c.text_center("HX711 ok  %d sps" % v["sps"], c.w // 2, 182, 1, C_GREEN)
    else:
        c.text_center("HX711 --", c.w // 2, 182, 1, C_RED)
    c.text_center("raw %d" % v["raw"], c.w // 2, 194, 1, C_DIM)
    footer_hint(c, "K1:enter K2:move")
    return c.img


def screen_start(v):
    c = Canvas(240, 135)
    header_bar(c, "HX711", ("%d sps" % v["sps"]) if v["ok"] else "waiting")

    g = v["delta"] / v["scale"]
    s = "%.1f" % g if abs(g) < 1000 else "%.0f" % g
    scale = 4 if len(s) <= 4 else (3 if len(s) <= 6 else 2)
    fg = C_ORANGE if v["delta"] < 0 else C_TEXT
    x, y = 8, 22
    c.text(s, x, y, scale, fg)
    unit_x = x + len(s) * 8 * scale + 6
    if unit_x <= 160:
        c.text("g", unit_x, y + scale * 8 - 8, 1, C_DIM)

    rx = c.w - 4
    c.text_right("raw %d" % v["raw"], rx, 22, 1, C_DIM)
    c.text_right("pk %d" % v["peak"], rx, 34, 1, C_DIM)
    c.text_right("z %d" % v["zero"], rx, 46, 1, C_DIM)

    bx, by, bw, bh = 8, 62, c.w - 16, 26
    c.fill_rect(bx, by, bw, bh, C_CARD)
    c.rect(bx, by, bw, bh, C_LINE)
    full = max(v["peak"], v["min_full"])
    inner = bw - 6
    w = min(abs(v["delta"]) * inner // full, inner)
    if w > 0:
        c.fill_rect(bx + 3, by + 3, w, bh - 6, C_RED if v["delta"] < 0 else C_GREEN)
    px = bx + 3 + max(v["peak"], 0) * inner // full
    if px < bx + bw - 1:
        c.vline(px, by + 1, bh - 2, C_YELLOW)

    c.text("double K1 = back", 6, 100, 1, C_DIM)
    c.text("%d c/g" % v["scale"], 6, 114, 1, C_DIM)
    c.text_right("K2x2 rot", c.w - 6, 114, 1, C_DIM)
    return c.img


def screen_calib():
    c = Canvas(240, 135)
    header_bar(c, "CALIB", "todo")
    c.text_center("Not ready", c.w // 2, 46, 2, C_TEXT)
    c.text_center("calibration reserved", c.w // 2, 74, 1, C_DIM)
    c.text_center("tare + known weight", c.w // 2, 88, 1, C_DIM)
    c.text_center("double K1 = back", c.w // 2, 108, 1, C_ACCENT)
    return c.img


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    samples = {"raw": 18847, "delta": -12300, "peak": 25000, "zero": 31147,
               "scale": 1000, "sps": 10, "ok": True, "min_full": 1000}

    imgs = {
        "menu": screen_menu(samples, 0),
        "menu_focus2": screen_menu(samples, 1),
        "start": screen_start(samples),
        "calib": screen_calib(),
    }
    for name, img in imgs.items():
        img.save(os.path.join(OUT_DIR, name + ".png"))

    # 拼一张：左边菜单（竖屏），右边 start（横屏）上、calib 下
    zoom, gap = 3, 12
    mw, mh = 135 * zoom, 240 * zoom
    lw, lh = 240 * zoom, 135 * zoom
    sheet = Image.new("RGB", (gap * 3 + mw + lw, gap * 2 + mh), (24, 24, 28))
    sheet.paste(imgs["menu"].resize((mw, mh), Image.NEAREST), (gap, gap))
    sheet.paste(imgs["start"].resize((lw, lh), Image.NEAREST), (gap * 2 + mw, gap))
    sheet.paste(imgs["calib"].resize((lw, lh), Image.NEAREST),
                (gap * 2 + mw, gap * 2 + lh))
    path = os.path.join(OUT_DIR, "s3_clicker_screens.png")
    sheet.save(path)
    print("wrote", path)


if __name__ == "__main__":
    main()
