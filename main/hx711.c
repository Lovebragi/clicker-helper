/*
 * hx711.c — HX711 位操作驱动（10 SPS 模块，硬件固定）
 *
 * 时序：DAT 变低 = 新数据就绪 → 打 25 个 CLK（24 位数据 + 1 个选择下一通道/增益）
 * 第 25 个脉冲后保持 CLK 低，芯片开始下一次转换（约 100 ms @10 SPS）。
 */
#include "hx711.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static int s_dt = -1;
static int s_sck = -1;

void hx711_begin(int pin_dt, int pin_sck)
{
    s_dt = pin_dt;
    s_sck = pin_sck;

    gpio_config_t out = {
        .pin_bit_mask = 1ULL << s_sck,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    gpio_set_level(s_sck, 0);

    gpio_config_t in = {
        .pin_bit_mask = 1ULL << s_dt,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
    };
    gpio_config(&in);
}

void hx711_power(bool on)
{
    if (s_sck < 0) return;
    if (on) {
        gpio_set_level(s_sck, 0);
    } else {
        /* HX711 power-down: PD_SCK high for >60 us */
        gpio_set_level(s_sck, 1);
        esp_rom_delay_us(100);
    }
}

bool hx711_ready(void)
{
    return s_dt >= 0 && gpio_get_level(s_dt) == 0;
}

static int32_t read_raw(void)
{
    uint32_t v = 0;
    for (int i = 0; i < 24; i++) {
        gpio_set_level(s_sck, 1);
        esp_rom_delay_us(2);
        v = (v << 1) | (gpio_get_level(s_dt) ? 1u : 0u);
        gpio_set_level(s_sck, 0);
        esp_rom_delay_us(2);
    }
    /* 第 25 个脉冲：通道 A、增益 128 */
    gpio_set_level(s_sck, 1);
    esp_rom_delay_us(2);
    gpio_set_level(s_sck, 0);
    esp_rom_delay_us(2);

    if (v & 0x800000u) v |= 0xFF000000u;   /* 符号扩展 */
    return (int32_t)v;
}

bool hx711_try_read(int32_t *raw)
{
    if (!hx711_ready()) return false;
    int32_t v = read_raw();
    if (raw) *raw = v;
    return true;
}

bool hx711_read(int32_t *raw, uint32_t timeout_ms)
{
    int64_t t0 = esp_timer_get_time();
    while (!hx711_ready()) {
        if ((uint64_t)(esp_timer_get_time() - t0) > (uint64_t)timeout_ms * 1000ULL) return false;
        vTaskDelay(1);
    }
    int32_t v = read_raw();
    if (raw) *raw = v;
    return true;
}
