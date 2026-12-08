/*
 * input.h — 两个按键的单击 / 双击识别
 *
 * 只有 KEY1=G11、KEY2=G12，按下为低。单击要等双击窗口过去才报，
 * 所以「确定」会慢 280 ms —— 这是双击必须付出的代价。
 */
#pragma once

#include <stdint.h>

#define EV_K1_SINGLE (1u << 0)
#define EV_K1_DOUBLE (1u << 1)
#define EV_K2_SINGLE (1u << 2)
#define EV_K2_DOUBLE (1u << 3)
#define EV_K1_LONG   (1u << 4)
#define EV_K2_LONG   (1u << 5)

void     input_init(void);
uint32_t input_poll(void);   /* 每 20~50 ms 调一次，返回事件位图 */
