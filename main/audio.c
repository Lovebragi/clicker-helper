/*
 * audio.c — ES8311 + I2S 播放（单声道 16 kHz 16 bit）
 *
 * 用 espressif/esp_codec_dev 里的 ES8311 驱动（寄存器初始化表由它负责），
 * 我们只做：I2S 通道 + 控制/数据接口 + 打开 DAC + 音量 + 播放队列。
 */
#include "audio.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board.h"
#include "clips.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "es8311_codec.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "power.h"

static const char *TAG = "audio";

static i2s_chan_handle_t s_tx;
static i2c_master_dev_handle_t s_codec_i2c;

/* 直接读写 ES8311 寄存器（不走 esp_codec_dev） */
static bool codec_wr(uint8_t reg, uint8_t val)
{
    if (!s_codec_i2c) return false;
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(s_codec_i2c, b, 2, 100) == ESP_OK;
}

static int codec_rd(uint8_t reg)
{
    uint8_t v = 0;
    if (!s_codec_i2c) return -1;
    if (i2c_master_transmit_receive(s_codec_i2c, &reg, 1, &v, 1, 100) != ESP_OK) return -1;
    return v;
}

static QueueHandle_t s_q;
static bool s_ok;
static bool s_inited;
static volatile bool s_active;
static volatile bool s_link_on;
static volatile bool s_busy;        /* 兼容旧引用：任一路在播 */
static volatile bool s_clip_busy;   /* play_samples（语音/滴滴）在播 */
static SemaphoreHandle_t s_i2s_mtx;   /* 串行化 I2S 写入 */
static volatile bool s_tone_busy;     /* 棘轮任务正在写 */
static TaskHandle_t s_tone_task_h;   /* 旧名保留，实际是混音任务 */
static TaskHandle_t s_mix_task_h;
static volatile bool s_abort;     /* 新提示音抢占正在播的 */
static volatile int s_playing;
static int s_vol = 90;
static int64_t s_clip_end_us;      /* when the last clip finished being queued to I2S */

/* 12 x 512 DMA frames @16 kHz = 384 ms; keep the link alive long enough to play the tail. */
#define AUDIO_DMA_DRAIN_US 450000

/* 音量 0~100 */
#define AUDIO_VOLUME 85


/* 直接写 I2S（带超时）；失败就关掉音频，避免卡死主循环 */
static bool write_pcm(const void *buf, size_t bytes)
{
    if (!s_tx) return false;
    if (!s_link_on) return true;   /* link off: silently skip */
    if (s_i2s_mtx && xSemaphoreTake(s_i2s_mtx, pdMS_TO_TICKS(300)) != pdTRUE) return false;
    if (!s_link_on) {
        if (s_i2s_mtx) xSemaphoreGive(s_i2s_mtx);
        return true;
    }
    size_t written = 0;
    int64_t t0 = esp_timer_get_time();
    esp_err_t e = i2s_channel_write(s_tx, buf, bytes, &written, pdMS_TO_TICKS(60));
    if (s_i2s_mtx) xSemaphoreGive(s_i2s_mtx);
    int64_t dt_us = esp_timer_get_time() - t0;
    static int slow_logged;
    if (dt_us > 50000 && slow_logged < 5) {
        slow_logged++;
        ESP_LOGW(TAG, "i2s write slow: %lld us for %u B", (long long)dt_us, (unsigned)bytes);
    }
    if (e != ESP_OK || written != bytes) {
        ESP_LOGW(TAG, "i2s write failed (%s, %u/%u), audio disabled",
                 esp_err_to_name(e), (unsigned)written, (unsigned)bytes);
        s_ok = false;
        return false;
    }
    return true;
}


/* ---------------- 科幻滑音（代替百分比语音） ---------------- */

/* 嵌入的 sci-fi 充能音效（16 kHz 单声道 int16，0~7.7 s） */
/* 撒放提示音（16 kHz 单声道 int16，已去头尾静音） */
extern const uint8_t sfx_laser_start[]  asm("_binary_sfx_laser_bin_start");
extern const uint8_t sfx_laser_end[]    asm("_binary_sfx_laser_bin_end");
extern const uint8_t sfx_garand_start[] asm("_binary_sfx_garand_bin_start");
extern const uint8_t sfx_garand_end[]   asm("_binary_sfx_garand_bin_end");
extern const uint8_t sfx_meow1_start[]  asm("_binary_sfx_meow1_bin_start");
extern const uint8_t sfx_meow1_end[]    asm("_binary_sfx_meow1_bin_end");
extern const uint8_t sfx_meow7_start[]  asm("_binary_sfx_meow7_bin_start");
extern const uint8_t sfx_meow7_end[]    asm("_binary_sfx_meow7_bin_end");
extern const uint8_t sfx_meow8_start[]  asm("_binary_sfx_meow8_bin_start");
extern const uint8_t sfx_meow8_end[]    asm("_binary_sfx_meow8_bin_end");
extern const uint8_t sfx_meowv_start[]  asm("_binary_sfx_meowv_bin_start");
extern const uint8_t sfx_meowv_end[]    asm("_binary_sfx_meowv_bin_end");
extern const uint8_t sfx_pickup_start[] asm("_binary_sfx_pickup_bin_start");
extern const uint8_t sfx_pickup_end[]   asm("_binary_sfx_pickup_bin_end");
extern const uint8_t sfx_pickup2_start[] asm("_binary_sfx_pickup2_bin_start");
extern const uint8_t sfx_pickup2_end[]   asm("_binary_sfx_pickup2_bin_end");
extern const uint8_t sfx_pickup3_start[] asm("_binary_sfx_pickup3_bin_start");
extern const uint8_t sfx_pickup3_end[]   asm("_binary_sfx_pickup3_bin_end");
extern const uint8_t sfx_tm_nock1_start[] asm("_binary_sfx_tm_nock1_bin_start");
extern const uint8_t sfx_tm_nock1_end[]   asm("_binary_sfx_tm_nock1_bin_end");
extern const uint8_t sfx_tm_nock2_start[] asm("_binary_sfx_tm_nock2_bin_start");
extern const uint8_t sfx_tm_nock2_end[]   asm("_binary_sfx_tm_nock2_bin_end");
extern const uint8_t sfx_tm_pickup1_start[] asm("_binary_sfx_tm_pickup1_bin_start");
extern const uint8_t sfx_tm_pickup1_end[]   asm("_binary_sfx_tm_pickup1_bin_end");
extern const uint8_t sfx_tm_pickup2_start[] asm("_binary_sfx_tm_pickup2_bin_start");
extern const uint8_t sfx_tm_pickup2_end[]   asm("_binary_sfx_tm_pickup2_bin_end");
extern const uint8_t sfx_tm_ratchet1_start[] asm("_binary_sfx_tm_ratchet1_bin_start");
extern const uint8_t sfx_tm_ratchet1_end[]   asm("_binary_sfx_tm_ratchet1_bin_end");
extern const uint8_t sfx_tm_ratchet2_start[] asm("_binary_sfx_tm_ratchet2_bin_start");
extern const uint8_t sfx_tm_ratchet2_end[]   asm("_binary_sfx_tm_ratchet2_bin_end");
extern const uint8_t sfx_tm_release1_start[] asm("_binary_sfx_tm_release1_bin_start");
extern const uint8_t sfx_tm_release1_end[]   asm("_binary_sfx_tm_release1_bin_end");
extern const uint8_t sfx_tm_release2_start[] asm("_binary_sfx_tm_release2_bin_start");
extern const uint8_t sfx_tm_release2_end[]   asm("_binary_sfx_tm_release2_bin_end");
extern const uint8_t sfx_tm_relax_start[]   asm("_binary_sfx_tm_relax_bin_start");
extern const uint8_t sfx_tm_relax_end[]     asm("_binary_sfx_tm_relax_bin_end");
extern const uint8_t sfx_ck_welcome_start[] asm("_binary_sfx_ck_welcome_bin_start");
extern const uint8_t sfx_ck_welcome_end[]   asm("_binary_sfx_ck_welcome_bin_end");
extern const uint8_t sfx_ck_nock1_start[] asm("_binary_sfx_ck_nock1_bin_start");
extern const uint8_t sfx_ck_nock1_end[]   asm("_binary_sfx_ck_nock1_bin_end");
extern const uint8_t sfx_ck_nock2_start[] asm("_binary_sfx_ck_nock2_bin_start");
extern const uint8_t sfx_ck_nock2_end[]   asm("_binary_sfx_ck_nock2_bin_end");
extern const uint8_t sfx_ck_pickup_start[] asm("_binary_sfx_ck_pickup_bin_start");
extern const uint8_t sfx_ck_pickup_end[]   asm("_binary_sfx_ck_pickup_bin_end");
extern const uint8_t sfx_ck_ratchet1_start[] asm("_binary_sfx_ck_ratchet1_bin_start");
extern const uint8_t sfx_ck_ratchet1_end[]   asm("_binary_sfx_ck_ratchet1_bin_end");
extern const uint8_t sfx_ck_ratchet2_start[] asm("_binary_sfx_ck_ratchet2_bin_start");
extern const uint8_t sfx_ck_ratchet2_end[]   asm("_binary_sfx_ck_ratchet2_bin_end");
extern const uint8_t sfx_ck_ratchet3_start[] asm("_binary_sfx_ck_ratchet3_bin_start");
extern const uint8_t sfx_ck_ratchet3_end[]   asm("_binary_sfx_ck_ratchet3_bin_end");
extern const uint8_t sfx_ck_relax_start[]   asm("_binary_sfx_ck_relax_bin_start");
extern const uint8_t sfx_ck_relax_end[]     asm("_binary_sfx_ck_relax_bin_end");



typedef struct { const uint8_t *s, *e; } sfx_t;
static const sfx_t s_meows[] = {
    { sfx_meow1_start, sfx_meow1_end },
    { sfx_meow7_start, sfx_meow7_end },
    { sfx_meow8_start, sfx_meow8_end },
    { sfx_meowv_start, sfx_meowv_end },
};
#define MEOW_COUNT ((int)(sizeof(s_meows) / sizeof(s_meows[0])))

/* ---- Teemo theme clips (final v2) ---- */
static const sfx_t s_tm_nock[] = {
    { sfx_tm_nock1_start, sfx_tm_nock1_end },
    { sfx_tm_nock2_start, sfx_tm_nock2_end },
};
static const sfx_t s_tm_pickup[] = {
    { sfx_tm_pickup1_start, sfx_tm_pickup1_end },
    { sfx_tm_pickup2_start, sfx_tm_pickup2_end },
};
static const sfx_t s_tm_ratchet[] = {
    { sfx_tm_ratchet1_start, sfx_tm_ratchet1_end },
    { sfx_tm_ratchet2_start, sfx_tm_ratchet2_end },
};
static const sfx_t s_tm_relax[] = {
    { sfx_tm_relax_start, sfx_tm_relax_end },
};
static const sfx_t s_tm_release[] = {
    { sfx_tm_release1_start, sfx_tm_release1_end },
    { sfx_tm_release2_start, sfx_tm_release2_end },
};

/* ---- Corki theme clips (coarse 0~24s segments + ready-to-fly) ---- */
static const sfx_t s_ck_welcome[] = {
    { sfx_ck_welcome_start, sfx_ck_welcome_end },
};
static const sfx_t s_ck_nock[] = {
    { sfx_ck_nock1_start, sfx_ck_nock1_end },   /* coarse #3 */
    { sfx_ck_nock2_start, sfx_ck_nock2_end },   /* 随时可以起飞 */
};
static const sfx_t s_ck_pickup[] = {
    { sfx_ck_pickup_start, sfx_ck_pickup_end }, /* coarse #5 */
};
static const sfx_t s_ck_ratchet[] = {
    { sfx_ck_ratchet1_start, sfx_ck_ratchet1_end },  /* coarse #2 */
    { sfx_ck_ratchet2_start, sfx_ck_ratchet2_end },  /* coarse #6 */
    { sfx_ck_ratchet3_start, sfx_ck_ratchet3_end },  /* coarse #8 */
};
static const sfx_t s_ck_relax[] = {
    { sfx_ck_relax_start, sfx_ck_relax_end },        /* coarse #4 */
};
#define CK_NOCK_ID    120
#define CK_PICKUP_ID  122
#define CK_WELCOME_ID 123
#define CK_RELAX_ID   124
#define TM_NOCK_ID    110
#define TM_PICKUP_ID  112
#define TM_RELEASE_ID 116
#define TM_RELAX_ID   118

static int s_release_cue = AUDIO_CUE_BEEP;

/* 棘轮咔哒（参数来自调试页导出：level6.4 rate10->2 f3500->6000 Q6 decay4.5ms） */
#define RATCHET_LEVEL    6.4f
#define RATCHET_RATE_HI  10.0f
#define RATCHET_RATE_LO  2.0f
#define RATCHET_F_LO     3500.0f
#define RATCHET_F_HI     6000.0f
#define RATCHET_DECAY_MS 4.5f

#define TONE_F_MIN   180.0f     /* 0%   时的音高 */
#define TONE_F_MAX   3182.5f    /* 90% 时的音高：比滴滴声(3350)低 5%，便于区分 */
#define TONE_RATE    16000.0f

static volatile bool s_tone_on;
static volatile int s_theme = AUDIO_THEME_DEFAULT;
static const int16_t *volatile s_tone_buf;
static volatile uint32_t s_tone_len;
static volatile uint32_t s_tone_pos;
static volatile bool s_glide_on = true;   /* 棘轮开关 */
static volatile int  s_tone_pct;

/* ---- 混音：唯一往 I2S 写的任务 ----
   棘轮（实时合成） + 语音/滴滴（内存里的片段）相加后一起输出。
   之前两路各自 write_pcm 抢同一个通道，语音会被棘轮挤得断断续续。 */
#define MIX_FRAMES 256

static const int16_t *volatile s_clip_buf;
static volatile uint32_t s_clip_len;
static volatile uint32_t s_clip_pos;
static volatile bool     s_clip_run;
static volatile int      s_clip_lead;     /* 播放前的静音样本数 */
static SemaphoreHandle_t s_clip_done;

static void mix_task(void *arg)
{
    (void)arg;
    static int16_t st[MIX_FRAMES * 2];

    float click_acc = 0.0f;
    float click_phase = 0.0f;
    float click_f = RATCHET_F_LO;
    int   click_left = 0;

    while (1) {
        if (!s_active) {
            s_tone_busy = false;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        bool ratchet = s_tone_on && s_glide_on;
        bool theme_ratchet = ratchet && (s_theme == AUDIO_THEME_TEEMO || s_theme == AUDIO_THEME_CORKI);
        if (!ratchet || theme_ratchet) {
            click_left = 0;
            click_acc = 0.0f;
        }
        s_tone_busy = ratchet;

        if (ratchet && !theme_ratchet) {
            float pct = (float)s_tone_pct;
            if (pct < 0) pct = 0;
            if (pct > 100) pct = 100;
            float prog = pct / 100.0f;
            float click_rate = RATCHET_RATE_HI + (RATCHET_RATE_LO - RATCHET_RATE_HI) * prog;
            float click_f_t  = RATCHET_F_LO + (RATCHET_F_HI - RATCHET_F_LO) * prog;
            click_acc += click_rate * (float)MIX_FRAMES / TONE_RATE;
            if (click_acc >= 1.0f) {
                click_acc -= 1.0f;
                click_left = 200;
                click_phase = 0.0f;
                click_f = click_f_t;
            }
        }

        for (int i = 0; i < MIX_FRAMES; i++) {
            int32_t s = 0;

            /* --- ratchet layer (Teemo: raw clip, no pitch change) --- */
            if (theme_ratchet) {
                if (s_tone_buf && s_tone_pos < s_tone_len) s += s_tone_buf[s_tone_pos++];
            } else if (ratchet && click_left > 0) {
                click_phase += click_f / TONE_RATE;
                if (click_phase >= 1.0f) click_phase -= 1.0f;
                float env = expf(-(200 - click_left) / (RATCHET_DECAY_MS * TONE_RATE / 1000.0f));
                float cl = 0.55f * env * sinf(2.0f * (float)M_PI * click_phase);
                s += (int32_t)(cl * (RATCHET_LEVEL / 6.4f) * 14000.0f);
                click_left--;
            }

            /* --- clip layer (voice / beep) --- */
            if (s_clip_run && s_abort) {
                s_clip_run = false;
                if (s_clip_done) xSemaphoreGive(s_clip_done);
            }
            if (s_clip_run) {
                if (s_clip_lead > 0) {
                    s_clip_lead--;
                } else if (s_clip_pos < s_clip_len) {
                    s += s_clip_buf[s_clip_pos++];
                } else {
                    s_clip_run = false;
                    if (s_clip_done) xSemaphoreGive(s_clip_done);
                }
            }

            if (s > 30000) s = 30000;
            if (s < -30000) s = -30000;
            st[2 * i] = (int16_t)s;
            st[2 * i + 1] = (int16_t)s;
        }

        if (!write_pcm(st, sizeof(st))) {
            s_tone_on = false;
            if (s_clip_run) {
                s_clip_run = false;
                if (s_clip_done) xSemaphoreGive(s_clip_done);
            }
        }
    }
}

void audio_mix_start(void)
{
    if (!s_clip_done) s_clip_done = xSemaphoreCreateBinary();
    if (!s_mix_task_h) xTaskCreate(mix_task, "mix", 4096, NULL, 4, &s_mix_task_h);
}

void audio_tone_begin(void)
{
    if (!s_ok) return;
    ESP_LOGI(TAG, "tone begin");
    audio_mix_start();
    s_tone_pct = 0;
    if (s_theme == AUDIO_THEME_TEEMO || s_theme == AUDIO_THEME_CORKI) {
        if (!s_tone_on) {
            const sfx_t *cl;
            if (s_theme == AUDIO_THEME_CORKI)
                cl = &s_ck_ratchet[(int)(esp_random() % 3)];
            else
                cl = &s_tm_ratchet[(int)(esp_random() % 2)];
            s_tone_buf = (const int16_t *)cl->s;
            s_tone_len = (uint32_t)((cl->e - cl->s) / 2);
            s_tone_pos = 0;
        }
    }
    s_tone_on = true;
}

void audio_tone_progress(int pct) { s_tone_pct = pct; }

void audio_set_glide(bool on) { s_glide_on = on; }
bool audio_glide(void) { return s_glide_on; }
void audio_tone_end(void)
{
    if (s_tone_on) ESP_LOGI(TAG, "tone end");
    s_tone_on = false;
    s_tone_busy = false;
    /* 混音任务每个 MIX_FRAMES 周期清一次 busy，等它落地即可 */
    for (int i = 0; i < 80 && s_tone_busy; i++) vTaskDelay(pdMS_TO_TICKS(1));
}


/* ---------------- 合成的"滴滴"提示音（代替素材里的 1.2 s） ---------------- */
#define BEEP_ID 100
#define PICKUP_ID 101
static int16_t *s_beep;
static uint32_t s_beep_n;

/* 6 声电子滴：音高 3350 Hz、每声 90 ms、间隔 92 ms
   （参数是从原来那段 1.2 s 素材里实测出来的） */
static void beep_build(void)
{
    if (s_beep) return;
    const int sr = CLIP_RATE;
    const int on = sr * 90 / 1000;
    const int gap = sr * 92 / 1000;
    const int count = 6;
    uint32_t total = (uint32_t)(count * on + (count - 1) * gap + sr * 5 / 1000);
    s_beep = calloc(total, sizeof(int16_t));
    if (!s_beep) return;
    s_beep_n = total;

    const float f0 = 3350.0f;
    for (int k = 0; k < count; k++) {
        int base = k * (on + gap);
        for (int i = 0; i < on; i++) {
            float t = (float)i / (float)sr;
            float w = 2.0f * (float)M_PI * f0 * t;
            float v = sinf(w) + 0.18f * sinf(2.0f * w) + 0.06f * sinf(3.0f * w);
            float env = expf(-0.66f * (float)i / (float)on);   /* 轻微衰减，像原素材 */
            if (i < 48) env *= (float)i / 48.0f;               /* 3 ms 起音，避免爆音 */
            int32_t s = (int32_t)(v / 1.24f * env * 0.60f * 30000.0f);
            s_beep[base + i] = (int16_t)s;
        }
    }
}

void audio_play_pickup(void)
{
    if (!s_ok || !s_q) return;
    int id;
    if (s_theme == AUDIO_THEME_TEEMO)
        id = TM_PICKUP_ID + (int)(esp_random() % 2);
    else if (s_theme == AUDIO_THEME_CORKI)
        id = CK_PICKUP_ID;
    else
        id = PICKUP_ID + (int)(esp_random() % 3);   /* three variants, random */
    xQueueSend(s_q, &id, 0);
}

void audio_play_relax(void)
{
    if (s_theme == AUDIO_THEME_CORKI) {
        audio_play(CK_RELAX_ID);
    } else if (s_theme == AUDIO_THEME_TEEMO) {
        audio_play(TM_RELAX_ID);
    } else {
        audio_play(CLIP_ID_RELAX);
    }
}

void audio_play_nock(void)
{
    if (s_theme == AUDIO_THEME_CORKI) {
        audio_play(CK_NOCK_ID + (int)(esp_random() % 2));
    } else if (s_theme == AUDIO_THEME_TEEMO) {
        /* segment 1 is the boot welcome now; nock = segment 2 only */
        audio_play(TM_NOCK_ID + 1);
    } else {
        audio_play(CLIP_ID_NOCK);
    }
}

void audio_play_welcome(void)
{
    if (s_theme == AUDIO_THEME_CORKI) {
        audio_play(CK_WELCOME_ID);
    } else if (s_theme == AUDIO_THEME_TEEMO) {
        audio_play(TM_NOCK_ID);   /* yuumi final v2 segment 1 */
    } else {
        audio_play(CLIP_ID_WELCOME);
    }
}

void audio_play_beep(void)
{
    if (!s_ok || !s_q) {
        ESP_LOGW(TAG, "beep: audio not ready (ok=%d q=%p)", (int)s_ok, (void *)s_q);
        return;
    }
    int id = BEEP_ID;
    BaseType_t r = xQueueSend(s_q, &id, 0);
    ESP_LOGI(TAG, "beep queued (%d), n=%u", (int)r, (unsigned)s_beep_n);
}

static void play_samples(const int16_t *data, uint32_t n)
{
    if (!s_ok || !data || n == 0) return;
    audio_mix_start();

    s_clip_busy = true;
    s_busy = true;
    ESP_LOGI(TAG, "play %u samples (mixed with ratchet)", (unsigned)n);

    /* 打断正在播的上一条（否则新提示要排队等它播完） */
    if (s_clip_run) {
        s_abort = true;
        for (int i = 0; i < 120 && s_clip_run; i++) vTaskDelay(pdMS_TO_TICKS(2));
    }
    s_abort = false;

    /* 前导 120 ms 静音：codec/功放上电后前几十毫秒会被吃掉 */
    /* amp already warm (Start screen keeps it on) -> almost no lead-in */
    s_clip_lead = power_spk_is_on() ? (int)(CLIP_RATE * 8 / 1000)
                                    : (int)(CLIP_RATE * 120 / 1000);
    s_clip_pos = 0;
    s_clip_len = n;
    s_clip_buf = data;
    s_clip_run = true;

    /* 等混音任务播完（最多 8 秒兜底） */
    if (s_clip_done) {
        xSemaphoreTake(s_clip_done, pdMS_TO_TICKS(8000));
    } else {
        while (s_clip_run) vTaskDelay(pdMS_TO_TICKS(5));
    }

    s_clip_end_us = esp_timer_get_time();
    s_clip_run = false;
    s_clip_busy = false;
    s_busy = s_tone_busy;
    ESP_LOGI(TAG, "play done");
}

void audio_set_release_cue(int kind)
{
    if (kind < 0) kind = 0;
    if (kind >= AUDIO_CUE_COUNT) kind = AUDIO_CUE_COUNT - 1;
    s_release_cue = kind;
    ESP_LOGI(TAG, "release cue = %d", kind);
}

void audio_set_theme(int theme)
{
    if (theme < 0 || theme >= AUDIO_THEME_COUNT) theme = AUDIO_THEME_DEFAULT;
    s_theme = theme;
}

int audio_theme(void) { return s_theme; }

int audio_release_cue(void) { return s_release_cue; }

void audio_play_release_cue(void)
{
    if (!s_ok) return;
    if (s_theme == AUDIO_THEME_TEEMO) {
        if (s_release_cue == AUDIO_CUE_OFF) return;
        int id = TM_RELEASE_ID + (int)(esp_random() % 2);
        audio_play(id);
        return;
    }
    switch (s_release_cue) {
    case AUDIO_CUE_OFF:
        return;
    case AUDIO_CUE_BEEP:
        audio_play_beep();
        return;
    case AUDIO_CUE_LASER:
        play_samples((const int16_t *)sfx_laser_start,
                     (uint32_t)((sfx_laser_end - sfx_laser_start) / 2));
        return;
    case AUDIO_CUE_GARAND:
        play_samples((const int16_t *)sfx_garand_start,
                     (uint32_t)((sfx_garand_end - sfx_garand_start) / 2));
        return;
    case AUDIO_CUE_MEOW: {
        /* 每次随机挑一段猫叫 */
        int k = (int)(esp_random() % (uint32_t)MEOW_COUNT);
        const sfx_t *m = &s_meows[k];
        ESP_LOGI(TAG, "release cue: meow %d", k);
        play_samples((const int16_t *)m->s, (uint32_t)((m->e - m->s) / 2));
        return;
    }
    default:
        return;
    }
}

static void play_clip(int id)
{
    if (id >= CK_NOCK_ID && id < CK_NOCK_ID + 2) {
        const sfx_t *cl = &s_ck_nock[id - CK_NOCK_ID];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id == CK_PICKUP_ID) {
        const sfx_t *cl = &s_ck_pickup[0];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id == CK_WELCOME_ID) {
        const sfx_t *cl = &s_ck_welcome[0];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id == CK_RELAX_ID) {
        const sfx_t *cl = &s_ck_relax[0];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id >= TM_NOCK_ID && id < TM_NOCK_ID + 2) {
        const sfx_t *cl = &s_tm_nock[id - TM_NOCK_ID];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id >= TM_PICKUP_ID && id < TM_PICKUP_ID + 2) {
        const sfx_t *cl = &s_tm_pickup[id - TM_PICKUP_ID];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id == TM_RELAX_ID) {
        const sfx_t *cl = &s_tm_relax[0];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id >= TM_RELEASE_ID && id < TM_RELEASE_ID + 2) {
        const sfx_t *cl = &s_tm_release[id - TM_RELEASE_ID];
        play_samples((const int16_t *)cl->s, (uint32_t)((cl->e - cl->s) / 2));
        return;
    }
    if (id >= PICKUP_ID && id < PICKUP_ID + 3) {
        static const uint8_t *const s_start[3] = {
            sfx_pickup_start, sfx_pickup2_start, sfx_pickup3_start };
        static const uint8_t *const s_end[3] = {
            sfx_pickup_end, sfx_pickup2_end, sfx_pickup3_end };
        int k = id - PICKUP_ID;
        play_samples((const int16_t *)s_start[k],
                     (uint32_t)((s_end[k] - s_start[k]) / 2));
        return;
    }
    if (id == BEEP_ID) {
        if (s_beep && s_beep_n) play_samples(s_beep, s_beep_n);
        return;
    }
    if (id < 0 || id >= CLIP_COUNT) return;
    play_samples(clip_table[id].data, clip_table[id].n);
}

/* 1 kHz 测试音（用来判断「codec/功放通不通」） */
void audio_test_tone(int ms)
{
    if (!s_ok) return;
    const int sr = CLIP_RATE;
    int16_t st[2 * 128];
    int total = sr * ms / 1000;
    for (int done = 0; done < total;) {
        int n = (total - done > 128) ? 128 : total - done;
        for (int i = 0; i < n; i++) {
            float ph = 2.0f * 3.14159265f * 1000.0f * (float)(done + i) / (float)sr;
            int16_t v = (int16_t)(9000.0f * sinf(ph));
            st[2 * i] = v;
            st[2 * i + 1] = v;
        }
        if (!write_pcm(st, (size_t)n * 4)) break;
        done += n;
    }
    /* 静音尾巴：避免最后一条 DMA 描述符被反复重播 */
    {
        static int16_t zero[512 * 2];
        for (int i = 0; i < 6; i++) {
            if (!write_pcm(zero, sizeof(zero))) break;
        }
    }
    /* 通道常开（auto_clear 输出静音） */
    ESP_LOGI(TAG, "play done");
    s_clip_busy = false;
    s_busy = s_tone_busy;      /* 棘轮可能还在跑 */
}

static void audio_task(void *arg)
{
    (void)arg;
    int id;
    while (1) {
        if (xQueueReceive(s_q, &id, portMAX_DELAY) == pdTRUE) {
            s_abort = false;
            s_playing = id;
            play_clip(id);
            s_playing = -1;
        }
    }
}

static bool codec_init_regs(void)
{
    static const uint8_t k_init[][2] = {
        {0x00, 0x80},   /* RESET / CSM power on */
        {0x01, 0xB5},   /* CLOCK_MANAGER / MCLK = BCLK */
        {0x02, 0x18},   /* CLOCK_MANAGER / MULT_PRE = 3 */
        {0x03, 0x10},   /* CLOCK_MANAGER */
        {0x09, 0x0C},   /* SDP_IN: I2S, 16 bit */
        {0x0A, 0x0C},   /* SDP_OUT: I2S, 16 bit */
        {0x0C, 0x00},
        {0x0D, 0x01},   /* SYSTEM / power up analog */
        {0x0E, 0x02},
        {0x12, 0x00},   /* SYSTEM / power-up DAC */
        {0x13, 0x10},   /* SYSTEM / enable output to HP drive */
        {0x14, 0x1A},
        {0x17, 0xBF},
        {0x1C, 0x6A},
        {0x32, 0xBF},   /* DAC volume = 0 dB */
        {0x37, 0x08},   /* bypass DAC equalizer */
    };
    int failed = 0;
    for (int i = 0; i < (int)(sizeof(k_init) / sizeof(k_init[0])); i++) {
        if (!codec_wr(k_init[i][0], k_init[i][1])) failed++;
    }
    ESP_LOGI(TAG, "ES8311 init regs (failed=%d)", failed);
    return failed == 0;
}

/* Same sequence as esp_codec_dev es8311_suspend(): mute, power down, clock-gate. */
static void codec_suspend(void)
{
    static const uint8_t k_sleep[][2] = {
        {0x32, 0x00}, {0x17, 0x00}, {0x0E, 0xFF}, {0x12, 0x02},
        {0x14, 0x00}, {0x0D, 0xFA}, {0x15, 0x00}, {0x02, 0x10},
        {0x00, 0x00}, {0x00, 0x1F}, {0x01, 0x30}, {0x01, 0x00},
        {0x45, 0x00}, {0x0D, 0xFC}, {0x02, 0x00},
    };
    for (int i = 0; i < (int)(sizeof(k_sleep) / sizeof(k_sleep[0])); i++) {
        codec_wr(k_sleep[i][0], k_sleep[i][1]);
    }
    ESP_LOGI(TAG, "ES8311 suspended");
}

bool audio_init(i2c_master_bus_handle_t bus)
{
    s_ok = false;
    if (!bus) return false;

    /* 1) 功放使能（PMIC PYG3 = 0x11 bit3） */
    power_spk_enable(true);

    /* 2) I2S0 TX：16 kHz，MCLK = 256 × 16 kHz = 4.096 MHz */
    ESP_LOGI(TAG, "init step: i2s_new_channel");
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 12;
    chan_cfg.dma_frame_num = 512;
    /* 播完后 DMA 没有新数据时输出静音，而不是把最后一个缓冲反复重播（之前"卡住重复最后一段"就是它） */
    chan_cfg.auto_clear_after_cb = true;    /* 没数据时输出静音（实验：通道常开） */
    if (!s_i2s_mtx) s_i2s_mtx = xSemaphoreCreateMutex();
    esp_err_t err = i2s_new_channel(&chan_cfg, &s_tx, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s_new_channel: %s", esp_err_to_name(err));
        return false;
    }

    ESP_LOGI(TAG, "init step: init_std_mode");
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(CLIP_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                        I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,   /* M5 官方：StickS3 不用 MCLK，codec 用 BCLK */
            .bclk = PIN_I2S_BCLK,
            .ws = PIN_I2S_LRCK,
            .dout = PIN_I2S_DOUT,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {false, false, false},
        },
    };
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    err = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s init std: %s", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "init step: channel_enable");
    err = i2s_channel_enable(s_tx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2s enable: %s", esp_err_to_name(err));
        return false;
    }

    /* 3) 控制接口（I2C）+ 数据接口（I2S） */
    /* 3) ES8311：自己用 I2C 配置（M5Unified 官方序列），不用 esp_codec_dev */
    i2c_device_config_t cdev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x18,
        .scl_speed_hz = 100000,
    };
    esp_err_t cerr = i2c_master_bus_add_device(bus, &cdev_cfg, &s_codec_i2c);
    if (cerr != ESP_OK) {
        ESP_LOGE(TAG, "codec i2c add failed: %s", esp_err_to_name(cerr));
        return false;
    }

    codec_init_regs();

    ESP_LOGI(TAG, "init step: beep_build");
    beep_build();
    ESP_LOGI(TAG, "init step: beep done n=%u", (unsigned)s_beep_n);

    s_q = xQueueCreate(8, sizeof(int));
    xTaskCreate(audio_task, "audio", 4096, NULL, 3, NULL);

    /* ---- 自检：把关键寄存器读回来看看 ---- */
    {
        int v = -1;
        const int regs[] = {0x00, 0x01, 0x02, 0x03, 0x09, 0x0A, 0x0C, 0x0D, 0x0E, 0x12,
                            0x13, 0x14, 0x17, 0x1C, 0x31, 0x32, 0x37, 0x45};
        char line[160];
        int pos = 0;
        for (int i = 0; i < (int)(sizeof(regs) / sizeof(regs[0])); i++) {
            v = -1;
            int err2 = (v = codec_rd(regs[i]), v < 0 ? -1 : 0);
            pos += snprintf(line + pos, sizeof(line) - pos, "%02x=%s%02x ",
                            regs[i], err2 == ESP_CODEC_DEV_OK ? "" : "?", v & 0xff);
            if (pos > (int)sizeof(line) - 12) break;
        }
        ESP_LOGI(TAG, "ES8311 regs: %s", line);
    }
    s_ok = true;
    s_inited = true;
    s_active = true;
    s_link_on = true;
    power_spk_level(true);          /* 功放常开（I2C 只在初始化阶段做） */
    audio_set_volume(s_vol);
    ESP_LOGI(TAG, "ES8311 ready: %d Hz mono, vol %d, %d clips", CLIP_RATE, AUDIO_VOLUME, CLIP_COUNT);
    return true;
}

bool audio_ready(void) { return s_ok; }
bool audio_busy(void)
{
    if (s_clip_busy || s_tone_busy) return true;
    /* Last queued samples can still be sitting in the I2S DMA queue. */
    if (s_clip_end_us > 0 &&
        esp_timer_get_time() - s_clip_end_us < AUDIO_DMA_DRAIN_US) return true;
    return false;
}
bool audio_is_active(void) { return s_active; }

void audio_activate(void)
{
    if (!s_inited || s_active || !s_tx) return;
    esp_err_t e = i2s_channel_enable(s_tx);
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "i2s enable failed: %s", esp_err_to_name(e));
        return;
    }
    s_link_on = true;
    s_abort = false;
    codec_init_regs();
    s_ok = true;
    audio_set_volume(s_vol);
    s_active = true;
    power_spk_enable(true);
    ESP_LOGI(TAG, "audio on (codec+amp)");
}

void audio_deactivate(void)
{
    if (!s_active) return;
    bool had_clip = s_clip_run || s_clip_busy;
    s_ok = false;
    audio_stop();
    if (had_clip) {
        s_abort = true;
        for (int i = 0; i < 1000 && (s_clip_run || s_clip_busy); i++) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
        s_abort = false;
    }
    if (!had_clip && s_clip_end_us > 0) {
        int64_t elapsed = esp_timer_get_time() - s_clip_end_us;
        if (elapsed < AUDIO_DMA_DRAIN_US) {
            int drain_ms = (int)((AUDIO_DMA_DRAIN_US - elapsed + 999) / 1000);
            ESP_LOGI(TAG, "audio drain %d ms before off", drain_ms);
            vTaskDelay(pdMS_TO_TICKS(drain_ms));
        }
    }
    s_active = false;
    codec_suspend();
    if (s_i2s_mtx) xSemaphoreTake(s_i2s_mtx, portMAX_DELAY);
    s_link_on = false;
    if (s_tx) i2s_channel_disable(s_tx);
    if (s_i2s_mtx) xSemaphoreGive(s_i2s_mtx);
    power_spk_enable(false);
    ESP_LOGI(TAG, "audio off");
}

void audio_play(int clip_id)
{
    if (!s_ok || !s_q) return;
    /* 抢占：打断当前正在播的，丢掉排队里旧的，只留最新一条 */
    if (s_playing >= 0) s_abort = true;
    xQueueReset(s_q);
    xQueueSend(s_q, &clip_id, 0);
}

void audio_diag_boot(void)
{
    if (!s_ok) return;
    audio_set_volume(s_vol);      /* 用用户设置里保存的音量 */
    ESP_LOGI(TAG, "boot audio: welcome, vol=%d%%", s_vol);
    audio_play_welcome();
}

/* 官方注意事项：电池供电时音量建议 <75%，否则可能因功率过大意外重启 */
#define VOL_LIMIT_BAT 75

void audio_set_volume(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    s_vol = pct;
    if (!power_usb_present() && pct > VOL_LIMIT_BAT) pct = VOL_LIMIT_BAT;
    if (!s_ok) return;
    /* esp_codec_dev_set_out_vol() 的 0~100 映射在这个 codec 上几乎是平的
       （实测 20% 反而比 85% 还响），所以直接写 ES8311 的 DAC 音量寄存器：
       20% -> -30 dB, 100% -> 0 dB（线性 dB） */
    float db = -30.0f * (float)(100 - pct) / 80.0f;
    if (db > 0) db = 0;
    int reg = (int)((db + 95.5f) * 255.0f / 127.5f);
    if (reg < 0) reg = 0;
    if (reg > 255) reg = 255;
    codec_wr(0x32, (uint8_t)reg);
    ESP_LOGI(TAG, "volume %d%% -> reg 0x32=0x%02x (%.1f dB)", pct, reg, db);
}

int audio_volume(void) { return s_vol; }

void audio_stop(void)
{
    /* also end the tone/ratchet state: pausing or leaving Start must not
       leave a synth ratchet running or a themed ratchet clip "stuck on" */
    audio_tone_end();
    if (!s_q) return;
    xQueueReset(s_q);
}
