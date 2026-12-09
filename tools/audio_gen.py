# -*- coding: utf-8 -*-
"""把 audio_src/*.wav 转成 clips.h（16 kHz 单声道 int16 数组）"""
import io
import os
import struct
import wave

SRC = r"G:\dsh-workspace\clicker_sensor\audio_src"
OUT = r"G:\dsh-workspace\clicker_sensor\firmware\s3_clicker\main\clips.h"

CLIPS = [
    ("nock", "clip_nock"),
    ("p50", "clip_p50"),
    ("p60", "clip_p60"),
    ("p70", "clip_p70"),
    ("p80", "clip_p80"),
    ("p90", "clip_p90"),
    ("clip12", "clip_final"),
    ("welcome", "clip_welcome"),
    ("relax", "clip_relax"),
]


def load(name):
    path = os.path.join(SRC, name + ".wav")
    with wave.open(path, "rb") as w:
        assert w.getnchannels() == 1 and w.getsampwidth() == 2, (name, w.getnchannels(), w.getsampwidth())
        rate = w.getframerate()
        raw = w.readframes(w.getnframes())
    samples = struct.unpack("<%dh" % (len(raw) // 2), raw)
    return rate, samples


def main():
    lines = []
    lines.append("/* 自动生成：audio_gen.py —— 16 kHz 单声道 int16 PCM */")
    lines.append("#pragma once")
    lines.append("#include <stdint.h>")
    lines.append("")
    lines.append("#define CLIP_RATE 16000")
    lines.append("")
    total = 0
    meta = []
    for name, sym in CLIPS:
        rate, s = load(name)
        assert rate == 16000, (name, rate)
        total += len(s)
        meta.append((sym, len(s)))
        lines.append(f"/* {name}: {len(s)} samples = {len(s)/16000:.2f} s */")
        lines.append(f"static const int16_t {sym}[{len(s)}] = {{")
        for i in range(0, len(s), 16):
            lines.append("    " + ",".join(str(v) for v in s[i:i + 16]) + ",")
        lines.append("};")
        lines.append("")

    lines.append("typedef struct { const int16_t *data; uint32_t n; } clip_t;")
    lines.append("static const clip_t clip_table[] = {")
    for sym, n in meta:
        lines.append(f"    {{ {sym}, {n} }},")
    lines.append("};")
    lines.append(f"#define CLIP_COUNT {len(meta)}")
    lines.append("")
    io.open(OUT, "w", encoding="utf-8", newline="\n").write("\n".join(lines))
    print(f"wrote {OUT}: {len(meta)} clips, {total} samples = {total/16000:.2f} s, "
          f"{total*2/1024:.0f} KB")


if __name__ == "__main__":
    main()
