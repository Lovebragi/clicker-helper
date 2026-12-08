/*
 * key_logic.c — 见 key_logic.h（这里只有状态机，没有 GPIO / 定时器）
 */
#include "key_logic.h"

void key_logic_reset(key_logic_t *k, int64_t now_us)
{
    k->down = false;
    k->pend = false;
    k->pend_valid = false;
    k->t_pend = now_us;
    k->t_press = now_us;
    k->t_release = -1;
    k->long_fired = false;
}

key_event_t key_logic_update(key_logic_t *k, bool raw_pressed, int64_t now_us)
{
    key_event_t ev = KEY_EV_NONE;

    /* ---- 去抖：电平变化要连续保持 KEY_DEBOUNCE_US ---- */
    if (raw_pressed == k->down) {
        k->pend_valid = false;
    } else {
        if (!k->pend_valid || raw_pressed != k->pend) {
            k->pend = raw_pressed;
            k->pend_valid = true;
            k->t_pend = now_us;
        } else if (now_us - k->t_pend >= KEY_DEBOUNCE_US) {
            k->down = raw_pressed;
            k->pend_valid = false;
            if (raw_pressed) {
                k->t_press = now_us;
                k->long_fired = false;
            } else if (!k->long_fired) {
                if (k->t_release >= 0 && now_us - k->t_release <= KEY_DOUBLE_US) {
                    ev = KEY_EV_DOUBLE;
                    k->t_release = -1;
                } else {
                    k->t_release = now_us;
                }
            } else {
                k->t_release = -1;   /* 长按结束，不算单击 */
            }
        }
    }

    /* ---- 长按 ---- */
    if (k->down && !k->long_fired && (now_us - k->t_press) >= KEY_LONG_US) {
        k->long_fired = true;
        ev = KEY_EV_LONG;
    }

    /* ---- 单击待定期过期 ---- */
    if (!k->down && k->t_release >= 0 && (now_us - k->t_release) > KEY_DOUBLE_US) {
        k->t_release = -1;
        ev = KEY_EV_SINGLE;
    }

    return ev;
}
