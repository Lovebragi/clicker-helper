/*
 * calibration.h — 三次射箭标定（HX711 响片曲线 + BMI270 六轴），存 10 条记录
 *
 * 流程（每箭一次）：
 *   PROMPT --K1--> REC --K1--> SHOT_DONE --K1--> 下一箭 REC ...
 *   第 3 箭结束后算 span/noise、写 flash 记录。
 *
 * 存储：分区表里的 `cal` 分区（1 MB），10 个 96 KB 槽位，环形覆盖（slot = seq % 10）。
 * 一条记录 ≈ 83 KB：
 *   0x0000 头（magic/seq/uptime/span/noise/nshots/imu_rate）
 *   0x0040 每箭头 3×32 B（n_hx, n_imu, dur_ms, hx_base）
 *   0x1000 HX delta 3×400×int32
 *   0x22C0 HX dt    3×400×uint16
 *   0x2C20 IMU      3×2000×6×int16（已整轴取反，单位 LSB）
 *   0x14560 IMU dt  3×2000×uint16
 *
 * 时间基准：每箭记录时 K1 按下那一刻 = 0。每箭头里存 hx_start_ms / imu_start_ms
 * （第一条样本相对 0 的时刻），之后每点用 dt 累加 —— 两路数据因此共用一条时间轴。
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define CAL_SHOTS        6       /* 最多 6 箭，可提前结束 */
#define CAL_MAX_SAMPLES  400    /* HX711：10 SPS × 40 s */
#define CAL_IMU_MAX      2000   /* IMU：100 Hz × 20 s（每箭上限） */
#define CAL_SLOTS        10
#define CAL_SLOT_SIZE    (200 * 1024)
#define CAL_IMU_RATE     100

typedef enum {
    CAL_CONFIRM = 0,   /* 进入标定前的确认页 */
    CAL_PROMPT,
    CAL_REC,
    CAL_SHOT_DONE,
    CAL_ALL_DONE,
} cal_state_t;

typedef struct {
    cal_state_t state;
    int         shot;         /* 1..CAL_SHOTS */
    int         samples;      /* 本次 HX 样本数 */
    int         imu_samples;  /* 本次 IMU 样本数 */
    int32_t     dur_ms;
    int32_t     cur;
    int32_t     peak;
    int32_t     last_peak;
    int32_t     last_n;
    int32_t     last_dur;
    int32_t     span;
    int32_t     noise;
    int32_t     rel_milli;
    bool        saved;
} cal_t;

void        cal_init(void);
void        cal_start_session(void);
void        cal_begin_confirm(void);   /* 进入标定：先问“是否重新校准” */
float       cal_arrow_k(void);         /* 箭支模型斜率 counts/mm */
int32_t     cal_arrow_b(void);         /* 箭尖(直径0)对应的 delta */
void        cal_k1(void);
void        cal_finish(void);      /* 提前结束标定（≥2 箭才保存） */
int         cal_shots_done(void);
void        cal_feed(int32_t delta, int64_t now_ms);                  /* HX711 新样本 */
void        cal_imu_feed(const int16_t a[3], const int16_t g[3], int64_t now_ms);
void        cal_tick(int64_t now_ms);

const cal_t *cal_get(void);
bool        cal_has_span(void);
int32_t     cal_span(void);
int32_t     cal_noise(void);
/* 撒放时读数 / 峰值（千分比，默认 740）；进度条用它把 e 定成 100% */
int32_t     cal_release_ratio(void);
/* 每次撒放后按实测的「e/峰值」微调这个比例（EMA），让进度条越用越准 */
void        cal_update_release_ratio(int32_t observed_milli);
/* 在线学习量程：每箭结束后用整箭最大读数做 EMA，标定页因此变成可选 */
void        cal_update_span(int32_t observed);

/* 串口按帧输出所有记录：BLOB,<seq>,<slot>,<len> + <len> 字节 + '\n'，最后 CDONE,<n> */
void        cal_dump_bin(void);
bool        cal_dump_pending(void);
int         cal_record_count(void);
