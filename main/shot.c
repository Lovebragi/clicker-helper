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

/* 实测（当前装备）：静息读数≈负值；搭箭压在箭杆上 1.4~1.9M；手掰开 >2.0M */
#define NOCK_BAND_LO    1350000 /* 搭箭区间下沿（delta 绝对值） */
#define NOCK_BAND_HI    1950000 /* 搭箭区间上沿（delta 绝对值） */
#define NOCK_OPEN_ABS   2000000 /* 掰开响片的判据 */
#define NOCK_HOLD_MS    400     /* 在搭箭区间里连续保持这么久才算搭箭 */
#define NOCK_REST_ABS   500000  /* delta 低于这个值 = 回到静息 */
#define NOCK_REBOUND_LEVEL 1000000 /* 读数掉到 100 万以下 = 响片回弹（搭箭/拉弓时都在 140 万以上） */
#define NOCK_BAND_SLACK 120000  /* 区间容差：读数在动，留点余量 */
/* 实测：箭尖电平 / 搭箭平台 = 0.82~0.89（9 箭），取 0.86 */
#define TIP_RATIO       0.860f
#define NOCK_LEAVE_PCT  0.015f  /* 离开平台：比搭箭电平低 2% 量程 */
#define NOCK_LEAVE_MS   200     /* 且要持续 100 ms，滤掉噪声尖峰 */
#define RISE_PCT        0.030f  /* 接触：比平台高 4%（漂移约 0.1%，挡得住） */
#define RISE_SAMPLES    4
#define DROP_SPAN_PCT   0.15f   /* 撒放：单步跌幅下限（相对 span） */
#define DROP_PEAK_PCT   0.10f   /* 撒放：单步跌幅下限（相对峰值） */
#define FILL_TIMEOUT_MS 15000
#define DRIFT_STEP_PCT  0.004f  /* 单样本变化小于 0.4% 量程 = 漂移，不算动作 */
#define NOCK_SLOW_STEP  40      /* 慢跟随门限：单样本变化小于它才认为是漂移 */
#define NOCK_SLOW_DIV   50      /* 基线时间常数 ≈ 50 样本 ≈ 5 秒 */

static shot_state_t s_state;
static int32_t s_plateau;
static int32_t s_s0;
static int32_t s_peak;
static int     s_progress;
static int     s_marks;
static int64_t s_t_state;
static int64_t s_t_contact;
static int32_t s_e_level;     /* 本箭推算的 e 电平 */
static int64_t s_t_prev;      /* 上一样本时刻（算 dt 用） */
static int32_t s_a_ema16;    /* 更慢的平滑（α=1/16），用于平台->u 判据 */
static int32_t s_u_level;     /* 箭杆前端最低点 u（0% 基准） */
static int64_t s_leave_t;     /* 开始离开平台的时刻 */
static bool    s_leave_fired; /* 滑音起点事件已发 */
static bool    s_u_fixed;     /* u 是否已经定住 */
static bool    s_bow_ref_done;/* 举弓后是否已重取基线 */
static bool    s_auto_fix_on = true;  /* Start 页自动修正开关 */
static bool    s_learn_on = false;    /* 每箭在线修正标定 */
static int64_t s_t_bow_settle;/* 弓立起来稳定的起始时刻 */
static int     s_pct_max;     /* 本箭达到过的最大进度 */
static int64_t s_t_hold;      /* 进入“压在箭杆上”的起始时刻 */
static int     s_rise_cnt;
static int32_t s_prev;
static int32_t s_rel_milli = 740;
static int32_t s_rest;        /* 静止基线（零点漂移跟踪） */
static bool    s_rest_init;
static int     s_tilt;        /* 最近一次倾角（度） */
static bool    s_bow_up;
static int32_t s_shot_max;   /* 这一箭的最大读数（用于在线学量程） */
static int32_t s_a_ema;      /* |delta-rest| 的平滑值（抗抖动用） */
static int32_t s_a_last;     /* 上次更新进度时的读数（死区判断用） */
static int64_t s_t_log;      /* 调试日志节流 */
static bool    s_have_prev;
static bool    s_relax_done;   /* 这一箭是否已提示过放松 */
static bool    s_bow_timer_on; /* 举弓计时是否在跑 */
static bool    s_bow_was_up;   /* 这一箭是否举过弓（滴滴的前提） */
static int64_t s_t_bow;        /* 举弓开始时刻 */

static int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

void shot_set_auto_fix(bool on) { s_auto_fix_on = on; }
void shot_set_learn(bool on) { s_learn_on = on; }

void shot_reset(void)
{
    s_state = SHOT_IDLE;
    s_plateau = s_s0 = s_peak = 0;
    s_progress = 0;
    s_marks = 0;
    s_rise_cnt = 0;
    s_have_prev = false;
    s_relax_done = false;
    s_bow_timer_on = false;
    s_e_level = 0;
    s_pct_max = 0;
    s_t_bow = 0;
    s_prev = 0;
    s_t_state = 0;
    s_t_contact = 0;
    s_t_hold = 0;
    s_a_last = 0;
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

    /* 采样间隔：EMA 用时间常数，10/80 SPS 都适用 */
    int64_t dt_ms = s_t_prev ? (now_ms - s_t_prev) : 10;
    if (dt_ms < 1) dt_ms = 1;
    if (dt_ms > 500) dt_ms = 500;      /* 断流保护 */
    s_t_prev = now_ms;

    /* 静止基线：空闲时慢跟随，一旦开始记这一箭就冻结 */
    if (!s_rest_init) {
        s_rest = delta;
        s_rest_init = true;
    } else if (s_state == SHOT_IDLE) {
        /* 只在真正“空载”时更新基线；delta 明显不在静息区就不动它。
           之前无条件慢跟随，会把搭箭值（1.5M）当成静息，导致永远不触发。 */
        if (iabs32(delta) < NOCK_REST_ABS) {
            s_rest += (delta - s_rest) / 16;
        }
    }
    /* 轻平滑，避免单点噪声让进度条抖 */
    static int32_t s_smooth;
    s_smooth += (iabs32(delta - s_rest) - s_smooth) / 2;
    int32_t a = iabs32(delta - s_rest);
    if (a > s_shot_max) s_shot_max = a;
    if (s_state == SHOT_IDLE) s_shot_max = a;

    /* 举弓计时：弓立起来就计时，连续 10 秒没撒放 → 提示放松（不看百分比） */
    if (s_state == SHOT_NOCKED || s_state == SHOT_FILL) {
        if (s_bow_up) {
            s_bow_was_up = true;
            if (!s_bow_timer_on) {
                s_bow_timer_on = true;
                s_t_bow = now_ms;
                s_relax_done = false;
            } else if (!s_relax_done && now_ms - s_t_bow > 10000) {
                s_relax_done = true;
                ev |= SHOT_EV_RELAX;
                ESP_LOGI(TAG, "bow up %ld ms -> relax prompt", (long)(now_ms - s_t_bow));
            }
        } else {
            /* 弓放下了：计时清零，下次举起重新算 */
            s_bow_timer_on = false;
        }
    }

    /* 慢跟随：搭箭静置时会蠕变/温漂，只有变化极慢时才让基线追上去；
       一旦真正拉弓（每样本几千 counts）基线立刻停止跟随，信号完整保留 */
    if (s_state == SHOT_IDLE || s_state == SHOT_OPENED || s_state == SHOT_NOCKED) {
        int32_t step = delta - s_rest;
        if (iabs32(step) < NOCK_SLOW_STEP) {
            s_rest += step / NOCK_SLOW_DIV;
        }
    }

    switch (s_state) {
    case SHOT_IDLE:
    case SHOT_OPENED: {
        /* 掰开响片（>2.0M）只说明"打开了"，不算搭箭 */
        if (s_state == SHOT_IDLE && delta > NOCK_OPEN_ABS) {
            s_state = SHOT_OPENED;
            s_t_state = now_ms;
            s_t_hold = 0;
            ESP_LOGI(TAG, "clicker opened: %ld", (long)delta);
            break;
        }

        /* 用 delta 绝对值（带符号）+ 400ms 平滑判断 */
        s_a_ema += (int32_t)((float)(delta - s_a_ema) * ((float)dt_ms / (400.0f + (float)dt_ms)));
        if (now_ms - s_t_log > 500) {
            s_t_log = now_ms;
            ESP_LOGI(TAG, "delta=%ld ema=%ld state=%d", (long)delta, (long)s_a_ema, (int)s_state);
        }
        int32_t am = s_a_ema;
        if (am >= NOCK_BAND_LO - NOCK_BAND_SLACK && am <= NOCK_BAND_HI + NOCK_BAND_SLACK) {
            if (s_t_hold == 0) {
                s_t_hold = now_ms;
                ESP_LOGI(TAG, "on shaft: %ld (need %d ms)", (long)delta, NOCK_HOLD_MS);
            } else if (now_ms - s_t_hold >= NOCK_HOLD_MS) {
                s_state = SHOT_NOCKED;
                s_t_state = now_ms;
                s_plateau = a;
                s_rise_cnt = 0;
                s_bow_was_up = false;
                s_u_level = 0;
                s_u_fixed = false;
                s_leave_t = 0;
                s_leave_fired = false;
                s_a_ema = a;
                s_a_ema16 = a;
                s_bow_ref_done = false;
                s_t_bow_settle = 0;
                ESP_LOGI(TAG, "nocked: held %ld ms at %ld", (long)(now_ms - s_t_hold), (long)delta);
                s_rest = delta;   /* 以搭箭读数作为后续相对量的零点 */
                s_t_hold = 0;
                ev |= SHOT_EV_NOCK;
            }
        } else {
            if (s_t_hold) ESP_LOGI(TAG, "left band: %ld", (long)delta);
            s_t_hold = 0;
            if (s_state == SHOT_OPENED && delta < NOCK_REST_ABS) {
                s_state = SHOT_IDLE;
                ESP_LOGI(TAG, "back to idle, delta=%ld", (long)delta);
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
            /* 硬门控：弓没立起来（倾角 > TILT_UP_DEG）时绝不算开始拉弓 */
            if (s_rise_cnt >= RISE_SAMPLES && s_bow_up) {
                s_state = SHOT_FILL;
                s_t_contact = now_ms;
                s_a_last = a;
                s_s0 = s_plateau;
                s_peak = (a > s_s0) ? a : s_s0;
                s_progress = 0;
                s_marks = 0;
                s_pct_max = 0;
                s_relax_done = false;
                ev |= SHOT_EV_CONTACT;
                ESP_LOGI(TAG, "contact: base %ld -> %ld", (long)s_s0, (long)a);
            }
            /* 举弓稳定 0.5 s 后重取基线：扣掉姿态改变带来的整体偏移 */
            if (s_bow_up && s_auto_fix_on) {
                if (!s_bow_ref_done) {
                    if (s_t_bow_settle == 0) {
                        s_t_bow_settle = now_ms;
                    } else if (now_ms - s_t_bow_settle > 500 &&
                               iabs32(delta - s_rest) < span / 20) {
                        s_rest = delta;
                        s_bow_ref_done = true;
                        s_u_level = 0;
                        s_u_fixed = false;
                        ESP_LOGI(TAG, "re-zero after bow up: %ld", (long)delta);
                    }
                }
            } else {
                s_t_bow_settle = 0;
                s_bow_ref_done = false;
            }

            /* 离开搭箭平台、开始靠近箭杆前端 u：a 开始变负 → 启动滑音 */
            {
                /* 慢平滑：噪声降到约 1/4，足够分辨 5% 量程的位移 */
                s_a_ema16 += (int32_t)((float)(a - s_a_ema16) * ((float)dt_ms / (1600.0f + (float)dt_ms)));
                int32_t leave_thr = -(int32_t)((float)span * NOCK_LEAVE_PCT);
                bool below = (s_a_ema16 < leave_thr) && (a < leave_thr / 2);
                if (below) {
                    if (s_leave_t == 0) {
                        s_leave_t = now_ms;
                        ESP_LOGI(TAG, "leave candidate: ema16=%ld a=%ld thr=%ld",
                                 (long)s_a_ema16, (long)a, (long)leave_thr);
                    } else if (!s_leave_fired && now_ms - s_leave_t >= NOCK_LEAVE_MS) {
                        s_leave_fired = true;
                        if (s_bow_up) ev |= SHOT_EV_GLIDE;
                        ESP_LOGI(TAG, "left platform: ema16=%ld a=%ld thr=%ld (nock %ld)",
                                 (long)s_a_ema16, (long)a, (long)leave_thr, (long)s_rest);
                    }
                } else {
                    s_leave_t = 0;
                }
                if (a < 0 && !s_u_fixed && a < s_u_level) s_u_level = a;   /* 记住 u */
            }

            /* 兜底：如果已经明显进入箭头（读数上升）但滑音还没启动，就补发 */
            if (!s_leave_fired && s_bow_up &&
                (float)a > (float)span * RISE_PCT) {
                s_leave_fired = true;
                s_leave_t = 0;
                ev |= SHOT_EV_GLIDE;
                ESP_LOGI(TAG, "glide fallback at a=%ld (missed platform->u)", (long)a);
            }
            /* 进入箭头（读数开始明显上升）后，u 就定住不再变 */
            if (a > (span / 100)) s_u_fixed = true;

            /* 响片回弹 = now 掉到 100 万以下：即使没进 FILL、进度没到 90%，也报滴滴并结束这一箭 */
            if (s_bow_was_up && delta < NOCK_REBOUND_LEVEL) {
                s_state = SHOT_DONE;
                s_t_state = now_ms;
                s_progress = 100;
                ev |= SHOT_EV_DONE;
                ESP_LOGI(TAG, "released from NOCKED (delta=%ld), shot ends", (long)delta);
                break;
            }
            /* 又掉下去了：说明箭被拿走了 */
            if (now_ms - s_t_state > 1500 && delta < NOCK_REST_ABS) {
                s_state = SHOT_IDLE;
                ESP_LOGI(TAG, "arrow removed, idle");
            }
        }
        break;

    case SHOT_FILL: {
        /* 弓放下了：冻结进度（不涨、不发档位事件），等再立起来 */
        if (!s_bow_up) {
            s_prev = a;
            s_rest += (delta - s_rest) / 64;
            break;
        }
        if (a > s_peak) s_peak = a;
        bool s_seen_rebound = (delta < NOCK_REBOUND_LEVEL);   /* now 掉到 100 万以下 */

        int32_t drop_thr = (int32_t)(span * DROP_SPAN_PCT);
        int32_t drop_peak = (int32_t)(s_peak * DROP_PEAK_PCT);
        if (drop_peak > drop_thr) drop_thr = drop_peak;
        if (s_seen_rebound || (s_have_prev && (s_prev - a) > drop_thr)) {
            s_progress = 100;
            s_state = SHOT_DONE;
            s_t_state = now_ms;
            ev |= SHOT_EV_DONE;
            /* 可选：每箭用实测结果微调标定模型 */
            if (s_learn_on) {
                /* 箭尖电平 = 撒放前最后一个样本（s_prev 是 a 值，加回 rest 得 delta）
                   比例 = 箭尖 / 平台 */
                if (s_rest > 200000) {
                    int32_t tip_delta = s_prev + s_rest;
                    int32_t obs = (int32_t)((int64_t)tip_delta * 1000 / s_rest);
                    if (obs > 600 && obs < 980) cal_update_release_ratio(obs);
                }
                cal_update_span(s_shot_max);
                ESP_LOGI(TAG, "e_level=%ld (cal_b=%ld rest=%ld) span=%ld ratio=%ld", (long)s_e_level, (long)cal_arrow_b(), (long)s_rest, (long)cal_span(), (long)cal_release_ratio());
            }
            ESP_LOGI(TAG, "release: %ld -> %ld", (long)s_prev, (long)a);
            break;
        }

        /* 进度：D 段起点（读数开始变大处）= 0%，一路走到 e = 100%
           路径长度按读数变化量算：
             上升段 = 峰值 - 起点，回落段 = 峰值 - e
           e 由标定得到的「撒放前读数/峰值」比例估（默认 0.74 × 峰值） */
        /* 进度：0% = 箭杆前端 u（进入箭头前的最低点），100% = 箭尖（delta≈0 → a = -rest）
           路径 = u→y（上升段） + y→v（下降段） */
        /* v（箭尖）：优先用标定出来的箭尖电平 b（直径 0 处的 delta），
           没有标定时退回旧假设 delta=0 */
        /* 箭尖电平 = TIP_RATIO × 搭箭平台（比例关系，9 箭实测 0.82~0.89）
           行程 = (1 - TIP_RATIO) × 平台，progress = (-a) / 行程 × 100 */
        int32_t rest = s_rest;
        if (rest < 200000) rest = 200000;          /* 防止基线异常导致除零 */
        float tip_ratio = (float)cal_release_ratio() / 1000.0f;   /* 默认 0.86，标定/Learn 修正 */
        if (tip_ratio < 0.60f || tip_ratio > 0.98f) tip_ratio = TIP_RATIO;
        int32_t tip_delta = (int32_t)((float)rest * tip_ratio);   /* 箭尖处的 delta */
        int32_t tip_a     = tip_delta - rest;      /* 箭尖处的 a（负值） */
        int32_t travel    = -tip_a;                /* 正行程 */
        if (travel < 1000) travel = 1000;
        s_e_level = tip_a;

        /* 进度起点 = 本箭峰值读数（a 空间）：拉弓时 a 停在峰值附近 -> 0%，
           读数开始回落（撒放前 1 秒）才往 100% 走。
           原来以 0 为起点，而拉弓时 a 是正值，进度恒为 0，pct_max 永远是 0。 */
        int32_t ref = s_peak;
        if (ref < 1000) ref = 1000;
        int32_t denom = ref - tip_a;
        if (denom < 2000) denom = 2000;
        int p = (int)(((int64_t)(ref - a) * 100) / denom);
        if (p < 0) p = 0;
        if (p > 99) p = 99;                /* 100% 只由跌落事件给 */
        /* 死区：读数累计变化超过 1.5% 量程才更新进度（挡缓慢漂移）；
           进度可以是双向的——靠位后回缩时音调要跟着降下来 */
        int32_t dead = (int32_t)((float)span * 0.015f);
        if (s_a_last == 0 || iabs32(a - s_a_last) > dead) {
            s_a_last = a;
            s_progress = p;
            if (p > s_pct_max) s_pct_max = p;
        }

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


/* ---------------- 给记录用的只读访问 ---------------- */
int32_t shot_nock_level(void) { return s_rest; }
int32_t shot_peak(void) { return s_peak; }
int32_t shot_e_level(void) { return s_e_level; }
int32_t shot_u_level(void) { return s_u_level; }
int     shot_progress_max(void) { return s_pct_max; }
int64_t shot_contact_ms(void) { return s_t_contact; }
