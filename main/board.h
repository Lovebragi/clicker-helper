/*
 * board.h — M5Stack StickS3（ESP32-S3-PICO-1-N8R8）硬件定义
 *
 *   LCD  ST7789P3 135x240   MOSI=G39 SCK=G40 DC=G45 CS=G41 RST=G21 BL=G38
 *   HX711 DAT=G10 CLK=G9    Grove 5V 由 PMIC 0x06 bit3 打开，上电等 500 ms
 *   KEY1=G11 KEY2=G12       按下为低
 *   PMIC M5PM1 @0x6e        Grove 5V + L3B（屏/外设轨）
 */
#pragma once

#include <stdint.h>

/* ---------------- 屏 ---------------- */
#define LCD_PANEL_W 135   /* 竖屏 */
#define LCD_PANEL_H 240
#define LCD_PIXELS  (LCD_PANEL_W * LCD_PANEL_H)

#define PIN_LCD_MOSI 39
#define PIN_LCD_SCK  40
#define PIN_LCD_DC   45
#define PIN_LCD_CS   41
#define PIN_LCD_RST  21
#define PIN_LCD_BL   38

/* 135x240 的玻璃贴在 240x320 的控制器上 */
#define LCD_GAP_PORT_X 52
/* 180 度翻转后窗口起点移到对角：240-135-52 = 53，否则右边一列出界 */
#define LCD_GAP_PORT_X_FLIP 53
#define LCD_GAP_PORT_Y 40
#define LCD_GAP_LAND_X 40
#define LCD_GAP_LAND_Y 52

#define LCD_INVERT_COLOR 1
/* 复位时序：ST7789 要求复位释放后 ≥120 ms 才能发 SLPOUT */
#define LCD_RESET_PULSE_MS 20
#define LCD_RESET_SETTLE_MS 150
/* 开机三色闪（红绿蓝）：既是开机动画，也是“屏初始化成功”的指示灯 */
#define LCD_BOOT_SPLASH 0
/* SPI 时钟（MHz）。花屏/雪花时先降到 26 或 20 试，能干净就说明是走线/电平问题 */
#define LCD_SPI_MHZ 26
/* 开机先画 1.5 s 测试图（彩条 + 1px 棋盘），用来判断是数据链问题还是 UI 问题 */
#define LCD_BOOT_TEST 0
/* 开机扫一遍 20/26/40 MHz，各画一张纯色图（红/绿/蓝），用来判断是不是频率太高导致雪花 */
#define LCD_BOOT_SWEEP 0
/* 背光：1 = 高电平点亮（这颗板子 BL 走 LEDC PWM，高有效） */
#define LCD_BL_ACTIVE 1

/*
 * 横屏有两种 90°/270° 的可能，默认用 0。
 * 如果横屏时字是倒的，用「横屏页里双击 KEY2」循环切换（会存到 NVS 记住），
 * 或者把这里改成 1 重新编译。
 */
/* 横屏旋转：0 与 1 相差 180°。设备倒装在弓把上，取 0 = 上下倒转 */
#define LCD_LAND_ROT_DEFAULT 0
/* 竖屏是否 180° 翻转（匹配弓把安装方向） */
#define LCD_PORTRAIT_FLIP_DEFAULT 1

/* ---------------- I2C（只有 PMIC 用） ---------------- */
#define PIN_I2C_SDA 47
#define PIN_I2C_SCL 48
#define PMIC_ADDR   0x6e
#define BMI270_ADDR 0x68

/* I2S（ES8311 音频） */
#define PIN_I2S_MCLK 18
#define PIN_I2S_BCLK 17
#define PIN_I2S_LRCK 15
#define PIN_I2S_DOUT 14   /* 原理图：ES8311 DSDIN = G14_I2S_DDAC = MCU 数据输出 */

#define I2C_CLK_HZ  400000

/* ---------------- HX711 ---------------- */
#define PIN_HX_DT  10
#define PIN_HX_SCK 9
/* 打开 Grove 5V 之后等这么久：HX711 上电复位 + 第一次转换 */
#define HX711_POWER_UP_MS 500
/* 标定系数：每个 1 g 对应多少个 AD 码 */
#define HX_SCALE_DEFAULT 1000
/* 力度条的最小满量程，避免没有信号时条形图乱跳 */
#define HX_BAR_MIN_COUNTS 1000

/* ---------------- 按键 ---------------- */
#define PIN_KEY1 11
#define PIN_KEY2 12
/* 去抖 / 长按 / 双击的时间常数在 key_logic.h（微秒） */

/*
 * 演示 / 自测开关：1 = 不用手按键，开机后按脚本自动走一遍界面流程
 * （接不上板子时用它验证状态机 / 横屏 / 旋转不崩）。正式固件保持 0。
 */
#ifndef DEMO_AUTO_NAV
#define DEMO_AUTO_NAV 0

/* 举弓判定：设备 X 轴与重力方向的夹角 ≤ 这个值就算「弓立起来了」 */
#define TILT_UP_DEG 15.0f

/* 进度条填充方向：0 = 从右往左，1 = 从左往右 */
#define START_BAR_REVERSE 0

/* 多久没动作就熄屏（毫秒） */
#define IDLE_OFF_MS 15000

/* 开机播放一段提示音，用来验证 ES8311/喇叭通路（1 = 开） */
#define AUDIO_BOOT_TEST 1
#endif

/* ---------------- 颜色（RGB565） ---------------- */
#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((b) & 0xF8) >> 3)))

/* ---- 箭靶配色：黑 / 白 / 靶心黄 / 靶环红 / 靶环蓝 ---- */
#define C_BG     RGB565(8, 10, 14)          /* 近黑（靶外圈） */
#define C_CARD   RGB565(20, 28, 40)         /* 深蓝黑（卡片） */
#define C_LINE   RGB565(40, 56, 80)         /* 蓝黑描边 */
#define C_DIM    RGB565(150, 165, 190)      /* 灰蓝（次要文字） */
#define C_TEXT   RGB565(255, 255, 255)      /* 白 */
#define C_ACCENT RGB565(255, 205, 0)        /* 靶心黄 */
#define C_GREEN  RGB565(40, 110, 235)       /* 靶环蓝（原"绿"位，表示正常/OK） */
#define C_RED    RGB565(225, 45, 45)        /* 靶环红 */
#define C_YELLOW RGB565(255, 205, 0)        /* 黄 */
#define C_ORANGE RGB565(255, 145, 30)       /* 琥珀（负数读数） */
#define C_DARK   RGB565(0, 0, 0)            /* 黄底上的黑字 */

/* 固件版本（主菜单顶部显示） */
#define FW_VERSION "v0.2.5"
