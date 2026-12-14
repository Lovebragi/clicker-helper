/*
 * shot.h — Start 页的“一箭”状态机：搭箭 → 接触箭头 → 填充进度 → 响片掉落
 *
 * 判定全部基于应变片读数（delta）相对标定量程 span 的比例：
 *   IDLE    : |delta| 快速超过 35% span              → 认为搭上箭（EV_NOCK）
 *   NOCKED  : 记录搭箭后的平台值，等读数再缓慢上升 3% → 响片碰到箭头（EV_CONTACT）
 *   FILL    : 进度 0% 起于 D 段起点（读数开始变大），100% 到 e（撒放前的读数）
 *   DONE    : 一次跌落超过 20% span 或进度到 100%     → 响片掉落（EV_DONE）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SHOT_IDLE = 0,
    SHOT_OPENED,      /* 响片被掰开，但还没确认压在箭杆上 */
    SHOT_NOCKED,
    SHOT_FILL,
    SHOT_DONE,
} shot_state_t;

/* 事件位 */
#define SHOT_EV_NOCK     (1u << 0)
#define SHOT_EV_CONTACT  (1u << 1)
#define SHOT_EV_50       (1u << 2)
#define SHOT_EV_60       (1u << 3)
#define SHOT_EV_70       (1u << 4)
#define SHOT_EV_80       (1u << 5)
#define SHOT_EV_90       (1u << 6)
#define SHOT_EV_95       (1u << 7)
#define SHOT_EV_DONE     (1u << 8)
#define SHOT_EV_RELAX    (1u << 9)
#define SHOT_EV_GLIDE    (1u << 10)  /* 滑音起点：离开搭箭平台、开始靠近 u */   /* 拉弓超过 10 秒还没撒放 → 提示放松 */

#define SHOT_RELEASE_RATIO 0.72f   /* 撒放时读数约为峰值的 72%（实测 69~80%） */

void         shot_set_auto_fix(bool on);
void         shot_set_learn(bool on);      /* 每箭在线修正 开关 */   /* 举弓后自动重定基线 开关 */
void         shot_reset(void);
shot_state_t shot_state(void);
int          shot_progress(void);      /* 0~100 */
bool         shot_active(void);        /* 正在填 / 已完成 */
uint32_t     shot_feed(int32_t delta, int64_t now_ms, int32_t span, int tilt_deg);
bool         shot_bow_up(void);   /* 弓是否已经立起来（倾角 ≤ TILT_UP_DEG） */

/* 记录用只读访问 */
int32_t shot_nock_level(void);
int32_t shot_peak(void);
int32_t shot_e_level(void);
int32_t shot_u_level(void);
int     shot_progress_max(void);
int64_t shot_contact_ms(void);
int64_t shot_bow_start_ms(void);
int     shot_hold_tilt(void);   /* tilt during the hold phase (deg) */   /* time the bow went vertical (draw start) */
