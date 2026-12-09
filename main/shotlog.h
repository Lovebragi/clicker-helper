/*
 * shotlog.h — 每箭的记录（存 flash，掉电不丢）
 *
 * 分区 shotlog 512 KB，每条 32 字节 → 最多 16384 箭（环形覆盖）
 */
#pragma once

#include <stdint.h>

typedef struct {
    uint32_t seq;        /* 递增序号 */
    uint32_t t_ms;       /* 记录时刻（开机以来的 ms） */
    int32_t  nock;       /* 搭箭时的读数 */
    int32_t  peak;       /* 这一箭的峰值 */
    int32_t  rel;        /* 撒放瞬间的读数 */
    int32_t  e_level;    /* 标定推算的 e 电平（0% 补偿用） */
    int16_t  pct_rel;    /* 撒放时的进度 % */
    int16_t  pct_max;    /* 这一箭达到过的最大进度 % */
    uint16_t dur_ms;     /* 从接触到撒放的时长 */
    uint16_t flags;      /* bit0: 到了 90%；bit1: 触发过放松提示 */
    /* ---- 以下为详细字段（分析用）---- */
    int32_t  u_level;    /* 离开平台后的最低点 u（0% 基准） */
    int32_t  rest;       /* 本箭基线（搭箭电平） */
    int32_t  span_used;  /* 本箭使用的量程 */
    int16_t  tilt;       /* 撒放时的倾角（度） */
    uint16_t beeps;      /* 本箭是否响了滴滴（0/1） */
    int32_t  tip_level;  /* 100% 基准（箭尖电平） */
} shot_rec_t;

void shotlog_init(void);
void shotlog_append(const shot_rec_t *r);
uint32_t shotlog_count(void);
void shotlog_dump(void);      /* 打印成 CSV 行：SLOG,seq,... */
