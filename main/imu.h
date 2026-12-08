/*
 * imu.h — BMI270 @0x68（SDA=G47 SCL=G48）
 *
 * 按你的要求「整轴取反」：ax/ay/az、gx/gy/gz 全部取反后输出。
 * 注意：整轴取反是镜像（不是旋转），平放时 z 会变成 -1 g，
 * 直接拿取反后的值算横滚会显示 180°。所以姿态角 roll/pitch
 * 在驱动里用「未取反的原始加速度」算，保证平放 = 0°、向右倾 = 正。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

typedef struct {
    int16_t ax, ay, az;   /* 已取反，单位 LSB（±8 g） */
    int16_t gx, gy, gz;   /* 已取反，单位 LSB（±1000 dps） */
    float   roll, pitch;  /* 度，由未取反的原始加速度算 */
} imu_sample_t;

bool    imu_init(i2c_master_bus_handle_t bus);
bool    imu_read(imu_sample_t *out);
uint8_t imu_chip_id(void);
