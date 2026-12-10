/*
 * rclock.c - wall clock = anchor_unix + (now - anchor_uptime)
 */
#include "rclock.h"

#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "rclock";

static uint32_t s_base_unix;      /* unix seconds at anchor */
static int64_t  s_base_us;        /* uptime (us) at anchor */
static bool     s_valid;
static int      s_tz_min;   /* local offset in minutes */

void rclock_init(void)
{
    nvs_handle_t h;
    if (nvs_open("cfg", NVS_READONLY, &h) == ESP_OK) {
        uint32_t last = 0;
        int32_t tzm = 0;
        if (nvs_get_i32(h, "tz", &tzm) == ESP_OK) s_tz_min = (int)tzm;
        if (nvs_get_u32(h, "clk", &last) == ESP_OK && last > 1700000000u) {
            /* 只知道"上次关机时的时刻"，按现在起算（误差 = 关机时长，通常可接受） */
            s_base_unix = last;
            s_base_us = esp_timer_get_time();
            s_valid = true;
            ESP_LOGI(TAG, "restored clock %lu (may be off by offline time)", (unsigned long)last);
        }
        nvs_close(h);
    }
    if (!s_valid) ESP_LOGW(TAG, "clock not set yet (waiting for phone sync)");
}

void rclock_set_unix(uint32_t sec)
{
    if (sec < 1700000000u) {
        ESP_LOGW(TAG, "ignoring bad time %lu", (unsigned long)sec);
        return;
    }
    s_base_unix = sec;
    s_base_us = esp_timer_get_time();
    s_valid = true;

    nvs_handle_t h;
    if (nvs_open("cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "clk", sec);
        nvs_set_i32(h, "tz", s_tz_min);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "clock synced: %lu", (unsigned long)sec);
}

uint32_t rclock_unix(void)
{
    if (!s_valid) return 0;
    int64_t dt = esp_timer_get_time() - s_base_us;
    return s_base_unix + (uint32_t)(dt / 1000000);
}

bool rclock_valid(void)
{
    return s_valid;
}

void rclock_set_tz(int minutes)
{
    if (minutes < -14 * 60 || minutes > 14 * 60) return;
    s_tz_min = minutes;
    nvs_handle_t h;
    if (nvs_open("cfg", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "tz", minutes);
        nvs_commit(h);
        nvs_close(h);
    }
}

int rclock_hhmm(char *buf, size_t n)
{
    if (!buf || n < 6) return 0;
    if (!s_valid) {
        snprintf(buf, n, "--:--");
        return 0;
    }
    uint32_t local = rclock_unix() + (uint32_t)(s_tz_min * 60);
    uint32_t sec_of_day = local % 86400u;
    unsigned hh = (unsigned)(sec_of_day / 3600u);
    unsigned mm = (unsigned)((sec_of_day % 3600u) / 60u);
    snprintf(buf, n, "%02u:%02u", hh, mm);
    return 1;
}
