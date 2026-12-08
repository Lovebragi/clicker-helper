/*
 * input.c — 把 GPIO / 定时器接到 key_logic 状态机上
 *
 * 判定规则全在 key_logic.c，这边只负责采样（主循环 40 Hz）和映射事件位。
 */
#include "input.h"

#include "driver/gpio.h"
#include "esp_timer.h"

#include "board.h"
#include "key_logic.h"

static key_logic_t s_k1, s_k2;

static inline bool raw_pressed(int pin)
{
    return gpio_get_level(pin) == 0;
}

void input_init(void)
{
    gpio_config_t kb = {
        .pin_bit_mask = (1ULL << PIN_KEY1) | (1ULL << PIN_KEY2),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&kb);

    int64_t now = esp_timer_get_time();
    key_logic_reset(&s_k1, now);
    key_logic_reset(&s_k2, now);
}

static uint32_t map_event(key_event_t e)
{
    switch (e) {
    case KEY_EV_SINGLE: return 1;
    case KEY_EV_DOUBLE: return 2;
    case KEY_EV_LONG: return 3;
    default: return 0;
    }
}

uint32_t input_poll(void)
{
    int64_t now = esp_timer_get_time();
    uint32_t ev = 0;

    uint32_t e1 = map_event(key_logic_update(&s_k1, raw_pressed(PIN_KEY1), now));
    if (e1 == 1) ev |= EV_K1_SINGLE;
    else if (e1 == 2) ev |= EV_K1_DOUBLE;
    else if (e1 == 3) ev |= EV_K1_LONG;

    uint32_t e2 = map_event(key_logic_update(&s_k2, raw_pressed(PIN_KEY2), now));
    if (e2 == 1) ev |= EV_K2_SINGLE;
    else if (e2 == 2) ev |= EV_K2_DOUBLE;
    else if (e2 == 3) ev |= EV_K2_LONG;

    return ev;
}
