/*
 * hx711.h — HX711 24 bit 称重 ADC，GPIO 位操作
 *   DAT=G10  CLK=G9   通道 A / 增益 128（25 个时钟）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

void hx711_begin(int pin_dt, int pin_sck);

/* Power down / wake the HX711 (PD_SCK high >60 us = off, low = on). */
void hx711_power(bool on);

/* 数据就绪（DAT 拉低）返回 true，此时一次读取约 100 us */
bool hx711_ready(void);

/* 非阻塞：没准备好的话直接返回 false，不卡 UI */
bool hx711_try_read(int32_t *raw);

/* 阻塞等待，最多 timeout_ms；超时返回 false */
bool hx711_read(int32_t *raw, uint32_t timeout_ms);
