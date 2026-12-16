/*
 * screen.h — 三个界面
 *   menu   竖屏 135x240：Start / Calibration 两个按钮，焦点高亮 + 顶部电量
 *   start  横屏 240x135：HX711 实时数据（大数字 + 力度条）
 *   calib  横屏 240x135：三次射箭标定流程
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "calibration.h"

typedef struct {
    bool     ok;
    int32_t  raw;
    int32_t  delta;
    int32_t  peak;
    int32_t  zero;
    int32_t  scale;   /* counts per gram */
    uint32_t sps;
} hx_view_t;

/* batt_pct < 0 表示读不到电池 */
void screen_splash(void);   /* boot logo (shown while welcome voice plays) */
void screen_menu(const hx_view_t *v, int focus, int batt_pct);
void screen_start(const hx_view_t *v, int batt_pct, int progress, int state,
                  int tilt_deg, bool bow_up, bool paused, int shots, int beeps);
void screen_calib(const cal_t *c, int batt_pct);
void screen_color_test(void);
/* focus: 0=亮度 1=音量 */
void screen_setup(int focus, int bl_pct, int vol_pct, int off_sec,
                  bool auto_fix, bool glide, bool learn, int cue, bool pbar, bool pickup, int theme, int batt_pct);
