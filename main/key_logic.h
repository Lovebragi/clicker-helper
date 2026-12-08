/*
 * key_logic.h — 按键判定核心（纯逻辑，不依赖 ESP-IDF）
 *
 * 单独抽出来是为了能在 PC 上跑单元测试（tools/test_key_logic.c）：
 *   去抖     电平变化要连续保持 KEY_DEBOUNCE_US 才认（约 1 个采样周期）
 *   单击     松开后 KEY_DOUBLE_US 内没有第二次松开 → SINGLE
 *   双击     KEY_DOUBLE_US 内第二次松开 → DOUBLE，并取消待定的 SINGLE
 *   长按     按住 >= KEY_LONG_US → 松开不算单击
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define KEY_DEBOUNCE_US 25000
#define KEY_LONG_US     700000
#define KEY_DOUBLE_US   280000

typedef enum {
    KEY_EV_NONE = 0,
    KEY_EV_SINGLE,
    KEY_EV_DOUBLE,
    KEY_EV_LONG,
} key_event_t;

typedef struct {
    bool    down;       /* 去抖后的状态，true = 按下 */
    bool    pend;       /* 正在确认中的电平 */
    bool    pend_valid; /* pend 是否有效（pend 可能是 false，不能拿它当标志）*/
    int64_t t_pend;     /* 开始确认的时刻 */
    int64_t t_press;    /* 本次按下时刻 */
    int64_t t_release;  /* 待定单击的松开时刻，<0 表示没有 */
    bool    long_fired; /* 本次按下是否已触发长按 */
} key_logic_t;

void        key_logic_reset(key_logic_t *k, int64_t now_us);
key_event_t key_logic_update(key_logic_t *k, bool raw_pressed, int64_t now_us);
