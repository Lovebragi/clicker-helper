/*
 * trace.h - per-shot curve recording (strain + IMU), see trace.c for layout
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool     trace_init(void);
bool     trace_ready(void);
bool     trace_active(void);
uint32_t trace_count(void);
void     trace_erase_all(void);

/* start a record; bow_up tells whether the bow was already raised */
void trace_begin(int64_t now_ms, int32_t span, int32_t rest, bool bow_up);

/* one strain sample (delta) */
void trace_add(int32_t delta, int64_t now_ms);

/* one IMU sample (whole shot); bow_up is used once to stamp raise_ms */
void trace_imu(const int16_t a[3], const int16_t g[3], int64_t now_ms, bool bow_up);

/* finish and write to flash */
void trace_end(int32_t pct_max, int beeps, int tilt, int64_t now_ms);
