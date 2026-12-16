/*
 * screen.c — 菜单 / Start（HX711 横屏实时）/ Calibration（三次射箭标定）
 *
 * 字体只有 8x8 点阵，所以尺寸都按 8 的倍数：
 *   竖屏 135x240 一行 16 字符
 *   横屏 240x135 一行 30 字符
 */
#include "screen.h"
#include "rclock.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "board.h"
#include "audio.h"
#include "calibration.h"
#include "lcd.h"

/* ---------------- 公共 ---------------- */

static void header_bar(const char *title, const char *right)
{
    lcd_fill_rect(0, 0, lcd_width(), 18, C_CARD);
    lcd_text(title, 4, 5, 1, C_ACCENT, C_CARD);
    if (right && *right) lcd_text_right(right, lcd_width() - 4, 5, 1, C_DIM, C_CARD);
    lcd_hline(0, 18, lcd_width(), C_LINE);
}

/* 无标题顶栏：左=时钟，右=电量 */
static void status_bar(const char *left, const char *right)
{
    lcd_fill_rect(0, 0, lcd_width(), 18, C_CARD);
    if (left && *left)  lcd_text(left, 4, 5, 1, C_TEXT, C_CARD);
    if (right && *right) lcd_text_right(right, lcd_width() - 4, 5, 1, C_DIM, C_CARD);
    lcd_hline(0, 18, lcd_width(), C_LINE);
}

static void footer_hint(const char *hint, uint16_t fg)
{
    lcd_hline(0, lcd_height() - 22, lcd_width(), C_LINE);
    lcd_fill_rect(0, lcd_height() - 21, lcd_width(), 21, C_CARD);
    lcd_text_center(lcd_width() / 2, lcd_height() - 14, 1, fg, C_CARD, hint);
}

static const char *scaled_g_text(const hx_view_t *v, char *buf, size_t n)
{
    if (v->scale <= 0) {
        snprintf(buf, n, "%ld", (long)v->delta);
        return buf;
    }
    float g = (float)v->delta / (float)v->scale;
    if (fabsf(g) < 1000.0f) {
        snprintf(buf, n, "%.1f", (double)g);
    } else {
        snprintf(buf, n, "%.0f", (double)g);
    }
    return buf;
}

/* 右上角的电量文字，例如 "87%"；读不到就 "--" */
static void batt_text(char *buf, size_t n, int pct)
{
    if (pct >= 0) {
        snprintf(buf, n, "%d%%", pct);
    } else {
        snprintf(buf, n, "--");
    }
}

/* 开机 logo：直接拷 135x240 RGB565 到帧缓冲（欢迎语音播放期间不黑屏） */
extern const uint8_t splash_bin_start[] asm("_binary_splash_bin_start");

void screen_splash(void)
{
    if (!lcd_ready()) return;
    lcd_set_landscape(false);
    lcd_set_portrait_flip(true);   /* 所有页面统一 180 度翻转 */
    uint16_t *fb = lcd_fb();
    if (!fb) return;
    size_t n = (size_t)lcd_width() * (size_t)lcd_height() * 2;
    memcpy(fb, splash_bin_start, n);
    lcd_flush();
}

/* ---------------- 菜单（竖屏） ---------------- */

static void menu_button(int y, const char *label, bool focused)
{
    int x = 8, w = lcd_width() - 16, h = 52;
    uint16_t fill = focused ? C_ACCENT : C_CARD;
    uint16_t fg = focused ? C_DARK : C_TEXT;

    lcd_fill_rect(x, y, w, h, fill);
    lcd_frame_rect(x, y, w, h, focused ? C_TEXT : C_LINE);
    lcd_text_center(lcd_width() / 2, y + (h - 16) / 2, 2, fg, (int)fill, label);
}

void screen_menu(const hx_view_t *v, int focus, int batt_pct)
{
    lcd_set_landscape(false);
    lcd_set_portrait_flip(true);   /* 所有页面统一 180 度翻转 */
    lcd_clear(C_BG);

    char hhmm[8], bat[8];
    batt_text(bat, sizeof(bat), batt_pct);
    rclock_hhmm(hhmm, sizeof(hhmm));
    status_bar(hhmm, bat);                    /* 左：时间  右：电量 */

    /* 副标题行：版本号（原来在顶栏中间，会和时钟挤在一起） */
    {
        char sub[24];
        snprintf(sub, sizeof(sub), "clicker %s", FW_VERSION);
        lcd_text_center(lcd_width() / 2, 22, 1, C_ACCENT, (int)C_BG, sub);
    }
    /* 135 px 宽、8 px/字符 → 最多 16 字符，这里用 15 字符刚好 */


    menu_button(34, "Start", focus == 0);
    menu_button(92, "Calib", focus == 1);
    menu_button(150, "Setup", focus == 2);

    char line[40];
    snprintf(line, sizeof(line), "HX %s CAL %s", v->ok ? "ok" : "--",
             cal_has_span() ? "ok" : "--");
    lcd_text_center(lcd_width() / 2, 210, 1, v->ok ? C_GREEN : C_RED, (int)C_BG, line);

    footer_hint("K1:enter K2:move", C_DIM);
    lcd_flush();
}

/* ---------------- Start（横屏，HX711 实时） ---------------- */

void screen_start(const hx_view_t *v, int batt_pct, int progress, int state,
                  int tilt_deg, bool bow_up, bool paused, int shots, int beeps)
{
    /* 竖屏 + 180° 翻转：设备倒立绑在弓把上时文字正读，进度条沿设备长轴 */
    lcd_set_portrait_flip(true);
    lcd_set_landscape(false);
    lcd_clear(C_BG);

    const int H = lcd_height();    /* 240 */
    const int W = lcd_width();     /* 135 */
    char buf[40];
    char b[8];
    batt_text(b, sizeof(b), batt_pct);

    const char *st_name = "READY";
    uint16_t st_col = C_DIM;
    switch (state) {
    case 1: st_name = "OPEN";     st_col = C_DIM;    break;
    case 2: st_name = "NOCKED";   st_col = C_YELLOW; break;
    case 3: st_name = "DRAW";     st_col = C_GREEN;  break;
    case 4: st_name = "RELEASED"; st_col = C_RED;    break;
    default: break;
    }

    /* ---- 进度条：顶满屏幕上下沿（不再留状态栏） ---- */
    const int bx = 3, bw = 46;
    const int bh = H;                    /* 从 y=0 到 y=H */
    lcd_fill_rect(bx, 0, bw, bh, C_CARD);
    lcd_frame_rect(bx, 0, bw, bh, C_LINE);

    const int inner_h = bh - 6;
    int fill_h = (progress * inner_h) / 100;
    if (fill_h > 0) {
        uint16_t col = C_GREEN;
        if (progress >= 95) col = C_RED;
        else if (progress >= 70) col = C_YELLOW;
#if START_BAR_REVERSE
        lcd_fill_rect(bx + 3, 3, bw - 6, fill_h, col);
#else
        lcd_fill_rect(bx + 3, bh - 3 - fill_h, bw - 6, fill_h, col);
#endif
    }
    for (int p = 20; p < 100; p += 20) {
        int y = 3 + (p * inner_h) / 100;
        lcd_hline(bx + 2, y, bw - 4, C_LINE);
    }

    /* ---- 右侧数据列（原来的状态栏内容都挪到这里） ---- */
    const int tx = bx + bw + 5;

    /* 第 1 行：状态 + 电量 */
    snprintf(buf, sizeof(buf), "%s", v->ok ? st_name : "WAIT");
    lcd_text(buf, tx, 4, 1, st_col, (int)C_BG);
    lcd_text(b, tx, 20, 1, C_DIM, (int)C_BG);

    /* 进度百分比（大号） */
    snprintf(buf, sizeof(buf), "%d%%", progress);
    lcd_text(buf, tx, 40, 3, st_col, (int)C_BG);

    /* 倾角 */
    lcd_text("tilt", tx, 82, 1, C_DIM, (int)C_BG);
    snprintf(buf, sizeof(buf), "%d %s", tilt_deg, bow_up ? "UP" : "--");
    lcd_text(buf, tx, 96, 1, bow_up ? C_GREEN : C_DIM, (int)C_BG);

    const char *hint = "put arrow";
    if (state == 1) hint = "hold 1.5s";
    else if (state == 2) hint = "nocked";
    else if (state == 3) hint = "draw...";
    else if (state == 4) hint = "release";
    lcd_text(hint, tx, 116, 1, st_col, (int)C_BG);

    /* 实时读数 */
    lcd_text("now", tx, 150, 1, C_DIM, (int)C_BG);
    snprintf(buf, sizeof(buf), "%ld", (long)v->delta);
    lcd_text(buf, tx, 164, 1, v->delta < 0 ? C_ORANGE : C_TEXT, (int)C_BG);

    /* HX711 状态 */
    snprintf(buf, sizeof(buf), "HX %s", v->ok ? "ok" : "--");
    lcd_text(buf, tx, 190, 1, v->ok ? C_GREEN : C_RED, (int)C_BG);

    /* 诊断计数：S=撒放次数 B=滴滴次数（不用插线就能判断） */
    snprintf(buf, sizeof(buf), "S%3d B%3d", shots, beeps);
    lcd_text(buf, tx, 208, 1, C_DIM, (int)C_BG);

    if (paused) {
        lcd_clear(C_BG);
        lcd_text_center(W / 2, 90, 2, C_YELLOW, (int)C_BG, "PAUSED");
        lcd_text_center(W / 2, 140, 1, C_DIM, (int)C_BG, "K1: resume");
        lcd_text_center(W / 2, 158, 1, C_DIM, (int)C_BG, "2xK1: menu");
    }

    lcd_flush();
}

void screen_calib(const cal_t *c, int batt_pct)
{
    /* 与 Start 页一致：竖屏 + 180° 翻转 */
    lcd_set_portrait_flip(true);
    lcd_set_landscape(false);
    lcd_clear(C_BG);

    char buf[40];
    char b[8];
    char right[24];
    batt_text(b, sizeof(b), batt_pct);
    snprintf(right, sizeof(right), "%d/%d %s", c->shot, CAL_SHOTS, b);
    header_bar("CALIB", right);

    const int cx = lcd_width() / 2;

    switch (c->state) {
    case CAL_CONFIRM: {
        lcd_text_center(cx, 76, 2, C_TEXT, (int)C_BG, "RECAL?");
        lcd_text_center(cx, 116, 1, C_DIM, (int)C_BG, "6 shots");
        lcd_text_center(cx, 150, 1, C_ACCENT, (int)C_BG, "K1: yes");
        lcd_text_center(cx, 168, 1, C_DIM, (int)C_BG, "K2: cancel");
        break;
    }
    case CAL_REC: {
        snprintf(buf, sizeof(buf), "%ld", (long)c->cur);
        int len = (int)strlen(buf);
        int scale = (len <= 7) ? 3 : 2;
        lcd_text(buf, 8, 40, scale, c->cur < 0 ? C_ORANGE : C_TEXT, (int)C_BG);
        lcd_text("REC", 8, 92, 2, C_RED, (int)C_BG);
        snprintf(buf, sizeof(buf), "%.1fs n%d", (double)(c->dur_ms / 1000.0), c->samples);
        lcd_text(buf, 50, 92, 1, C_TEXT, (int)C_BG);
        snprintf(buf, sizeof(buf), "peak %ld", (long)c->peak);
        lcd_text(buf, 8, 116, 1, C_DIM, (int)C_BG);
        lcd_text_center(cx, 150, 1, C_DIM, (int)C_BG, "nock draw click");
        lcd_text_center(cx, 168, 1, C_ACCENT, (int)C_BG, "K1: stop");
        break;
    }
    case CAL_SHOT_DONE: {
        lcd_text_center(cx, 64, 2, C_GREEN, (int)C_BG, "SHOT OK");
        snprintf(buf, sizeof(buf), "n %ld  %.1fs", (long)c->last_n,
                 (double)(c->last_dur / 1000.0));
        lcd_text_center(cx, 104, 1, C_TEXT, (int)C_BG, buf);
        snprintf(buf, sizeof(buf), "peak %ld", (long)c->last_peak);
        lcd_text_center(cx, 120, 1, C_DIM, (int)C_BG, buf);
        if (c->shot < CAL_SHOTS) {
            snprintf(buf, sizeof(buf), "K1: shot %d", c->shot + 1);
        } else {
            snprintf(buf, sizeof(buf), "K1: finish");
        }
        lcd_text_center(cx, 152, 1, C_ACCENT, (int)C_BG, buf);
        lcd_text_center(cx, 170, 1, C_DIM, (int)C_BG, "2xK1: finish");
        break;
    }
    case CAL_ALL_DONE: {
        lcd_text_center(cx, 56, 2, C_GREEN, (int)C_BG, "CALIB");
        lcd_text_center(cx, 82, 2, C_GREEN, (int)C_BG, "DONE");
        snprintf(buf, sizeof(buf), "span %ld", (long)c->span);
        lcd_text_center(cx, 118, 1, C_TEXT, (int)C_BG, buf);
        snprintf(buf, sizeof(buf), "noise %ld", (long)c->noise);
        lcd_text_center(cx, 134, 1, C_DIM, (int)C_BG, buf);
        lcd_text_center(cx, 154, 1, c->saved ? C_GREEN : C_RED, (int)C_BG,
                        c->saved ? "saved" : "NOT saved");
        lcd_text_center(cx, 174, 1, C_ACCENT, (int)C_BG, "2xK1: back");
        break;
    }
    default: {   /* CAL_PROMPT */
        snprintf(buf, sizeof(buf), "SHOT %d/%d", c->shot, CAL_SHOTS);
        lcd_text_center(cx, 64, 2, C_TEXT, (int)C_BG, buf);
        lcd_text_center(cx, 104, 1, C_DIM, (int)C_BG, "nock, draw,");
        lcd_text_center(cx, 120, 1, C_DIM, (int)C_BG, "release");
        lcd_text_center(cx, 152, 1, C_ACCENT, (int)C_BG, "K1: start");
        lcd_text_center(cx, 170, 1, C_DIM, (int)C_BG, "2xK1: finish");
        break;
    }
    }

    lcd_flush();
}


/* ---- 颜色测试：长按 K2 进入，用来判断 RGB/BGR、反色是否正确 ---- */
void screen_color_test(void)
{
    lcd_set_landscape(false);
    lcd_set_portrait_flip(true);   /* 所有页面统一 180 度翻转 */
    lcd_clear(RGB565(0, 0, 0));

    struct { const char *name; uint16_t col; } sw[] = {
        {"RED",   RGB565(255, 0, 0)},
        {"GREEN", RGB565(0, 255, 0)},
        {"BLUE",  RGB565(0, 0, 255)},
        {"WHITE", RGB565(255, 255, 255)},
        {"YELLOW", RGB565(255, 255, 0)},
    };
    const int n = (int)(sizeof(sw) / sizeof(sw[0]));
    const int h = lcd_height() / n;
    for (int i = 0; i < n; i++) {
        lcd_fill_rect(0, i * h, lcd_width(), h - 2, sw[i].col);
        /* 黑字写在色块左上 */
        lcd_text(sw[i].name, 4, i * h + 4, 1, RGB565(0, 0, 0), (int)sw[i].col);
    }
    lcd_flush();
}

/* ---------------- Setup（竖屏：亮度 / 音量） ---------------- */

/* value: 右侧文字；blocks: 0~5 格进度块 */
static void setup_cell(int x, int y, int w, int h, const char *name, const char *value,
                       int blocks, bool focused)
{
    uint16_t fill = focused ? C_ACCENT : C_CARD;
    lcd_fill_rect(x, y, w, h, fill);
    lcd_frame_rect(x, y, w, h, focused ? C_TEXT : C_LINE);
    lcd_text(name, x + 3, y + 4, 1, focused ? C_DARK : C_TEXT, (int)fill);
    lcd_text(value, x + 3, y + 15, 1, focused ? C_DARK : C_ACCENT, (int)fill);
    int bx = x + 3, by = y + 27, bw = w - 6, bh = 3;
    for (int i = 0; i < 5; i++) {
        int seg = bw / 5 - 2;
        int sx = bx + i * (bw / 5);
        bool on = i < blocks;
        uint16_t c = on ? (focused ? C_DARK : C_GREEN) : C_LINE;
        lcd_fill_rect(sx, by, seg, bh, c);
    }
}

void screen_setup(int focus, int bl_pct, int vol_pct, int off_sec,
                  bool auto_fix, bool glide, bool learn, int cue, bool pbar, bool pickup,
                  int theme, int batt_pct)
{
    lcd_set_landscape(false);
    lcd_set_portrait_flip(true);
    lcd_clear(C_BG);

    char b[16];
    batt_text(b, sizeof(b), batt_pct);
    header_bar("SETUP", b);

    char v[16];
    const int cw = 63, xl = 3, xr = 69;
    const int y0 = 21, step = 39, ch = 36;

    snprintf(v, sizeof(v), "%d%%", bl_pct);
    setup_cell(xl, y0 + 0 * step, cw, ch, "Bright", v, bl_pct / 20, focus == 0);

    snprintf(v, sizeof(v), "%d%%", vol_pct);
    setup_cell(xl, y0 + 1 * step, cw, ch, "Volume", v, vol_pct / 20, focus == 1);

    if (off_sec > 0) snprintf(v, sizeof(v), "%ds", off_sec);
    else             snprintf(v, sizeof(v), "off");
    int blocks = off_sec <= 0 ? 0 : (off_sec >= 60 ? 5 : (off_sec >= 30 ? 3 : 1));
    setup_cell(xl, y0 + 2 * step, cw, ch, "AutoOff", v, blocks, focus == 2);

    setup_cell(xl, y0 + 3 * step, cw, ch, "AutoFix", auto_fix ? "ON" : "OFF",
               auto_fix ? 5 : 0, focus == 3);

    setup_cell(xl, y0 + 4 * step, cw, ch, "Glide", glide ? "ON" : "OFF",
               glide ? 5 : 0, focus == 4);

    setup_cell(xr, y0 + 0 * step, cw, ch, "Learn", learn ? "ON" : "OFF",
               learn ? 5 : 0, focus == 5);

    {
        static const char *names[] = { "OFF", "BEEP", "LASER", "GAR", "MEOW" };
        int k = (cue >= 0 && cue < 5) ? cue : 0;
        setup_cell(xr, y0 + 1 * step, cw, ch, "R cue", names[k], k == 0 ? 0 : 5, focus == 6);
    }

    setup_cell(xr, y0 + 2 * step, cw, ch, "P bar", pbar ? "ON" : "OFF",
               pbar ? 5 : 0, focus == 7);

    setup_cell(xr, y0 + 3 * step, cw, ch, "Pickup", pickup ? "ON" : "OFF",
               pickup ? 5 : 0, focus == 8);

    {
        static const char *tnames[] = { "Default", "Teemo", "Corki" };
        int k = (theme >= 0 && theme < AUDIO_THEME_COUNT) ? theme : 0;
        setup_cell(xr, y0 + 4 * step, cw, ch, "Theme", tnames[k], 0, focus == 9);
    }

    footer_hint("K1:chg K2:next", C_DIM);
    lcd_flush();
}
