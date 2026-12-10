/*
 * rclock.h - wall clock kept in RAM, offset from uptime, anchored by the phone over BLE
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

void     rclock_init(void);              /* restore last known time from NVS */
void     rclock_set_unix(uint32_t sec);  /* anchor: phone sends current unix seconds */
uint32_t rclock_unix(void);              /* current wall clock (0 if never synced) */
bool     rclock_valid(void);
void     rclock_set_tz(int minutes);   /* local = utc + minutes */
int      rclock_hhmm(char *buf, size_t n);   /* "21:36" or "--:--" */
