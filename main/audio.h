/*
 * audio.h — ES8311 + I2S 播放内置提示音
 *
 * 硬件：I2S0 TX → ES8311(0x18) → AW8737 功放 → 喇叭
 *   MCLK G18 / BCLK G17 / LRCK G15 / DAC 数据 G14
 *   功放 SHDN 由 PMIC 的 PYG3 控制（0x11 bit3），必须先拉高
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"

/* 内置片段编号（对应 clips.h 的 clip_table 顺序） */
enum {
    CLIP_ID_NOCK = 0,   /* 已搭箭 */
    CLIP_ID_50,
    CLIP_ID_60,
    CLIP_ID_70,
    CLIP_ID_80,
    CLIP_ID_90,
    CLIP_ID_FINAL,      /* 视频前 1.2 s */
    CLIP_ID_WELCOME,    /* 欢迎使用响片小帮手 */
    CLIP_ID_RELAX,      /* 请放松（拉弓过久时温柔提示） */
};

bool audio_init(i2c_master_bus_handle_t bus);
bool audio_ready(void);
bool audio_busy(void);
bool audio_is_active(void);
/* Codec + I2S + amp on/off; autooff and non-Start pages keep them off. */
void audio_activate(void);
void audio_deactivate(void);
/* 科幻滑音：进度 0~100 映射到音高，内部做平滑滑音 */
void audio_play_beep(void);
void audio_play_pickup(void);
void audio_play_nock(void);
void audio_play_relax(void);
void audio_play_welcome(void);   /* theme-aware boot welcome */   /* theme-aware relax voice */   /* theme-aware nock voice */
/* themes */
enum {
    AUDIO_THEME_DEFAULT = 0,
    AUDIO_THEME_TEEMO,
    AUDIO_THEME_CORKI,
    AUDIO_THEME_COUNT
};
void audio_set_theme(int theme);
int  audio_theme(void);   /* "go pick arrows" voice */   /* 合成的"滴滴"提示音 */

/* release cue selection */
enum {
    AUDIO_CUE_OFF = 0,
    AUDIO_CUE_BEEP,
    AUDIO_CUE_LASER,
    AUDIO_CUE_GARAND,
    AUDIO_CUE_MEOW,
    AUDIO_CUE_COUNT
};
void audio_set_release_cue(int kind);
int  audio_release_cue(void);
void audio_play_release_cue(void);
void audio_tone_begin(void);
void audio_tone_progress(int pct);
void audio_set_glide(bool on);   /* 只开关正弦滑音，棘轮不受影响 */
bool audio_glide(void);
void audio_tone_end(void);   /* 正在播放（此时不要刷屏） */
void audio_play(int clip_id);         /* 非阻塞：入队播放 */
void audio_stop(void);
void audio_test_tone(int ms);
/* 音量 0~100（同时记住，后面播放都用它） */
void audio_set_volume(int pct);
int  audio_volume(void);
void audio_diag_boot(void);      /* 功放排查序列 */   /* 1 kHz 测试音，排查通路用 */
