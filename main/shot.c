/*
 * shot.c — Start 页的一箭状态机（见 shot.h）
 *
 * 判定都用「相对量」：
 *   搭箭    |delta| > 35% span（span 来自标定；没标定就用 1M 兜底）
 *   接触    |delta| 比搭箭后的平台高 1.5%，连续 3 个样本
 *   进度    0.3 × 上升比例 + 0.7 × 回落比例（回落按峰值→72% 峰值归一化），单调不回退
 *   撒放    单样本跌幅 > max(15% span, 10% 峰值)
 *   语音    每跨过一个 10% 档只发一次；同一时刻跨多档只发最高的一档
 */
#include "shot.h"

#include <string.h>

#include "board.h"
#include "calibration.h"
#include "esp_log.h"

static const char *TAG = "shot";

#define NOCK_OPEN_PCT   0.35f   /* 响片被掰开：|a| 超过 span 的 35%（只是"掰开"，不算搭箭） */
#define NOCK_BAND_LO    450000  /* 压在箭杆上时的读数下沿（实测 0.5~0.7M 游动） */
#define NOCK_BAND_HI    780000  /* 上沿 */
#define NOCK_HOLD_MS    1500    /* 在带内连续保持这么久才算搭箭 */
#define NOCK_LOST_PCT   0.08f   /* 掉到 8% span 以下 = 响片回弹，回到 IDLE */
#define RISE_PCT        0.015f  /* 接触：比平台高 1.5% */
#define RISE_SAMPLES    3
#define DROP_SPAN_PCT   0.15f   /* 撒放：单步跌幅下限（相对 span） */
#define DROP_PEAK_PCT   0.10f   /* 撒放：单步跌幅下限（相对峰值） */
#define FILL_TIMEOUT_MS 15000

static shot_state_t s_state;
static int32_t s_plateau;
static int32_t s_s0;
static int32_t s_peak;
static int     s_progress;
static int     s_marks;
static int64_t s_t_state;
static int64_t s_t_contact;
static int64_t s_t_hold;      /* 进入“压在箭杆上”的起始时刻 */
static int     s_rise_cnt;
static int32_t s_prev;
static int32_t s_rel_milli = 740;
static int32_t s_rest;        /* 静止基线（零点漂移跟踪） */
static bool    s_rest_init;
static int     s_tilt;        /* 最近一次倾角（度） */
static bool    s_bow_up;
static int32_t s_shot_max;   /* 这一箭的最大读数（用于在线学量程） */
static bool    s_have_prev;

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

void shot_reset(void)
{
    s_state = SHOT_IDLE;
    s_plateau = s_s0 = s_peak = 0;
    s_progress = 0;
    s_marks = 0;
    s_rise_cnt = 0;
    s_have_prev = false;
    s_prev = 0;
    s_t_state = 0;
    s_t_contact = 0;
    s_t_hold = 0;
    s_rest = 0;
    s_rest_init = false;
    s_shot_max = 0;
}

shot_state_t shot_state(void) { return s_state; }
int shot_progress(void) { return s_progress; }
bool shot_active(void) { return s_state == SHOT_FILL || s_state == SHOT_DONE; }

bool shot_bow_up(void) { return s_bow_up; }

uint32_t shot_feed(int32_t delta, int64_t now_ms, int32_t span, int tilt_deg)
{
    uint32_t ev = 0;
    s_tilt = tilt_deg;
    s_bow_up = (tilt_deg <= (int)TILT_UP_DEG);
    s_rel_milli = cal_release_ratio();
    if (span <= 0) span = 1000000;

    /* 静止基线：空闲时慢跟随，一旦开始记这一箭就冻结 */
    if (!s_rest_init) {
        s_rest = delta;
        s_rest_init = true;
    } else if (s_state == SHOT_IDLE) {
        s_rest += (delta - s_rest) / 16;
    }
    /* 轻平滑，避免单点噪声让进度条抖 */
    static int32_t s_smooth;
    s_smooth += (iabs32(delta - s_rest) - s_smooth) / 2;
    int32_t a = iabs32(delta - s_rest);
    if (a > s_shot_max) s_shot_max = a;
    if (s_state == SHOT_IDLE) s_shot_max = a;

    switch (s_state) {
    case SHOT_IDLE:
        if ((float)a > span * NOCK_OPEN_PCT) {
            /* 只说明响片被掰开了，还要等它压在箭杆上稳定住 */
            s_state = SHOT_OPENED;
            s_t_state = now_ms;
            s_t_hold = 0;
            s_plateau = a;
            s_rise_cnt = 0;
            ESP_LOGI(TAG, "clicker opened: %ld", (long)a);
        }
        break;

    case SHOT_OPENED: {
        bool in_band = (a >= NOCK_BAND_LO && a <= NOCK_BAND_HI);
        if (in_band) {
            if (s_t_hold == 0) {
                s_t_hold = now_ms;
                ESP_LOGI(TAG, "on shaft: %ld (hold %d ms)", (long)a, NOCK_HOLD_MS);
            } else if (now_ms - s_t_hold >= NOCK_HOLD_MS) {
                s_state = SHOT_NOCKED;
                s_t_state = now_ms;
                s_plateau = a;
                s_rise_cnt = 0;
                ESP_LOGI(TAG, "nocked: held %ld ms at %ld", (long)(now_ms - s_t_hold), (long)a);
                s_t_hold = 0;
                ev |= SHOT_EV_NOCK;
            }
        } else {
            if (s_t_hold) ESP_LOGI(TAG, "left band: %ld (reset hold)", (long)a);
            s_t_hold = 0;
            if ((float)a < span * NOCK_LOST_PCT) {
                s_state = SHOT_IDLE;
                ESP_LOGI(TAG, "nock aborted, a=%ld", (long)a);
            }
        }
        break;
    }

    case SHOT_NOCKED:
        if (now_ms - s_t_state < 400) {
            if (a > s_plateau) s_plateau = a;   /* 尖峰还在衰减，跟住 */
            s_rise_cnt = 0;
        } else {
            if ((float)a > s_plateau * (1.0f + RISE_PCT)) {
                if (s_rise_cnt < 255) s_rise_cnt++;
            } else {
                s_rise_cnt = 0;
                s_plateau += (a - s_plateau) / 16;   /* 慢跟随，抗温漂 */
            }
            /* 弓已经立起来（倾角 ≤15°）时 3 个样本就认；没立起来则要求 8 个样本，
               这样即使某次举弓角度偏大也不会完全不触发 */
            int need = s_bow_up ? RISE_SAMPLES : (RISE_SAMPLES + 5);
            if (s_rise_cnt >= need) {
                s_state = SHOT_FILL;
                s_t_contact = now_ms;
                s_s0 = s_plateau;
                s_peak = (a > s_s0) ? a : s_s0;
                s_progress = 0;
                s_marks = 0;
                ev |= SHOT_EV_CONTACT;
                ESP_LOGI(TAG, "contact: base %ld -> %ld", (long)s_s0, (long)a);
            }
            /* 又掉下去了：说明箭被拿走了 */
            if (now_ms - s_t_state > 1500 && (float)a < span * 0.20f) {
                s_state = SHOT_IDLE;
                ESP_LOGI(TAG, "arrow removed, idle");
            }
        }
        break;

    case SHOT_FILL: {
        if (a > s_peak) s_peak = a;

        int32_t drop_thr = (int32_t)(span * DROP_SPAN_PCT);
        int32_t drop_peak = (int32_t)(s_peak * DROP_PEAK_PCT);
        if (drop_peak > drop_thr) drop_thr = drop_peak;
        if (s_have_prev && (s_prev - a) > drop_thr) {
            s_progress = 100;
            s_state = SHOT_DONE;
            s_t_state = now_ms;
            ev |= SHOT_EV_DONE;
            /* 用这一箭实测的「撒放前读数/峰值」修正标定比例，越打越准 */
            if (s_peak > 0) {
                int32_t obs = (int32_t)((int64_t)s_prev * 1000 / s_peak);
                cal_update_release_ratio(obs);
            }
            cal_update_span(s_shot_max);
            ESP_LOGI(TAG, "release: %ld -> %ld", (long)s_prev, (long)a);
            break;
        }

        /* 进度：D 段起点（读数开始变大处）= 0%，一路走到 e = 100%
           路径长度按读数变化量算：
             上升段 = 峰值 - 起点，回落段 = 峰值 - e
           e 由标定得到的「撒放前读数/峰值」比例估（默认 0.74 × 峰值） */
        int32_t e_level = (int32_t)((int64_t)s_peak * s_rel_milli / 1000);
        int32_t rise_span = s_peak - s_s0;
        int32_t fall_span = s_peak - e_level;
        int32_t total = rise_span + fall_span;
        int p = 0;
        if (total > 0) {
            int64_t traveled;
            if (a >= s_peak) {
                traveled = (int64_t)(a - s_s0);              /* 还在上升段 */
            } else {
                traveled = (int64_t)rise_span + (s_peak - a); /* 已进入回落段 */
            }
            p = (int)(traveled * 100 / total);
        }
        if (p < 0) p = 0;
        if (p > 99) p = 99;                /* 100% 只由跌落事件给 */
        if (p > s_progress) s_progress = p;

        /* 语音档位：只发最高的那一档 */
        int mark = 0;
        if (s_progress >= 95) mark = 95;
        else if (s_progress >= 90) mark = 90;
        else if (s_progress >= 80) mark = 80;
        else if (s_progress >= 70) mark = 70;
        else if (s_progress >= 60) mark = 60;
        else if (s_progress >= 50) mark = 50;

        if (mark > s_marks) {
            s_marks = mark;
            if (mark == 50) ev |= SHOT_EV_50;
            else if (mark == 60) ev |= SHOT_EV_60;
            else if (mark == 70) ev |= SHOT_EV_70;
            else if (mark == 80) ev |= SHOT_EV_80;
            else if (mark == 90) ev |= SHOT_EV_90;
            else if (mark == 95) ev |= SHOT_EV_95;
        }

        if (now_ms - s_t_contact > FILL_TIMEOUT_MS) {
            s_state = SHOT_IDLE;
            s_progress = 0;
            ESP_LOGW(TAG, "fill timeout");
        }
        break;
    }

    case SHOT_DONE:
        s_progress = 100;
        if (now_ms - s_t_state > 2000) {
            s_state = SHOT_IDLE;
            s_progress = 0;
            s_marks = 0;
            ESP_LOGI(TAG, "done -> idle");
        }
        break;

    default:
        s_state = SHOT_IDLE;
        break;
    }

    s_prev = a;
    s_have_prev = true;
    return ev;
}
