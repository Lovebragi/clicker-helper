/*
 * lcd.h — ST7789P3 + 135x240 全帧缓冲，支持竖屏 / 横屏两种逻辑方向
 *
 * 竖屏 = 135x240，横屏 = 240x135。像素总数一样，所以一块缓冲够用。
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>

bool lcd_init(void);
void lcd_deinit(void);
bool lcd_reinit(int mhz);   /* 换 SPI 时钟重新初始化（用于开机频率扫描） */
int  lcd_spi_mhz(void);
bool lcd_ready(void);

/* 逻辑方向（横屏页进/出时调用），切换后需要整屏重画 */
void lcd_set_landscape(bool land);
bool lcd_is_landscape(void);

/* 横屏的两种 90°/270°，0 或 1；调用后需要整屏重画 */
void lcd_set_land_rot(int rot);
/* 竖屏是否 180° 翻转（倒立安装时用） */
void lcd_set_portrait_flip(bool flip);
int  lcd_land_rot(void);

int  lcd_width(void);
int  lcd_height(void);

void lcd_flush(void);

/* 背光亮度 0~100（LEDC PWM，GPIO38） */
void lcd_set_backlight(int pct);
/* 面板显示开关（关掉能再省 2~3 mA） */
void lcd_panel_on(bool on);
int  lcd_backlight(void);
void lcd_boot_splash(void);  /* 红→绿→蓝 闪三下，用来确认屏初始化成功 */
void lcd_bench(void);         /* 诊断：整帧单次发送，测真实带宽 */
void lcd_test_pattern(void);   /* 彩条 + 1px 棋盘，用来判断数据链是否正常 */
uint16_t *lcd_fb(void);

void lcd_clear(uint16_t color);
void lcd_fill_rect(int x, int y, int w, int h, uint16_t color);
void lcd_frame_rect(int x, int y, int w, int h, uint16_t color);
void lcd_hline(int x, int y, int w, uint16_t color);
void lcd_vline(int x, int y, int h, uint16_t color);
void lcd_pixel(int x, int y, uint16_t color);

void lcd_char(char ch, int x, int y, int scale, uint16_t fg, int bg);
void lcd_text(const char *s, int x, int y, int scale, uint16_t fg, int bg);
void lcd_textf(int x, int y, int scale, uint16_t fg, int bg, const char *fmt, ...);
void lcd_text_center(int cx, int y, int scale, uint16_t fg, int bg, const char *s);
void lcd_text_right(const char *s, int right_x, int y, int scale, uint16_t fg, int bg);
int  lcd_text_width(const char *s, int scale);
