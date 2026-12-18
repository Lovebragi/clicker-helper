/*
 * power.h — M5PM1 (0x6e) 初始化：Grove 5V + L3B 外设电源轨
 */
#pragma once

#include <stdbool.h>
#include "driver/i2c_master.h"

/*
 * 一次性把 StickS3 需要的电源打开，并在返回前等 500 ms
 * （HX711 复位 + 第一次转换、屏的 L3B 轨都需要这个时间）：
 *   0x06 bit3 = 1   DCDC_5V boost（Grove 5V 的前提）
 *   0x10 bit2 = 1   PMIC GPIO2 设为输出（L3B_EN：屏/音频/外设轨）
 *   0x13 bit2 = 0   推挽输出
 *   0x11 bit2 = 1   输出高
 * 顺序来自 M5Unified / StickS3 实测可用的配置。
 */
bool power_init(i2c_master_bus_handle_t bus);

/* 扬声器功放 AW8737 的 SHDN（PMIC 0x11 bit3） */
bool power_spk_enable(bool on);
bool power_spk_is_on(void);   /* amp enabled? */
/* USB 是否插着（主循环 5 秒更新一次，别在音频任务里读 I2C） */
void power_dump_info(void);   /* 打印 PMIC 身份 / 电源来源 / 唤醒源 */
void power_set_5v_boost(bool on);
/* Green STATUS_LED: PWR_CFG(0x06) bit4 = LED_EN_PP (binary on/off only). */
bool power_set_status_led(bool on);
void power_set_usb_state(bool on);
bool power_usb_present(void);
bool power_spk_level(bool on);

/* 单位 mV，任何一个读失败就置 -1 */
void power_read_rails(int *mv_bat, int *mv_vin, int *mv_5v);

/* 电池电压 → 电量百分比（0~100）。mv <= 0 或读失败返回 -1 */
int power_batt_percent(int mv);
