/*
 * trace.h — Start 页每箭的完整曲线记录（Learn 打开时启用）
 *
 * 和 calibration 的区别：
 *   calibration 记录"标定过程中的 6 箭"，用来算模型，一箭一份大块数据
 *   trace       记录"平时射的每一箭"，用来事后画图分析，环形覆盖
 *
 * flash 布局：trace 分区 2 MB，每条记录 8 KB，共 256 条（环形）
 *   记录内容：
 *     header 32 B: magic "TRC1", seq, t_ms, n, span, rest, pct_max, beeps, tilt
 *     samples: n × int32  (delta)
 *     dt:      n × uint8  (相对上一样本的毫秒数 / 4，即 4 ms 分辨率)
 *   n 上限 1600（10 SPS = 160 s，80 SPS = 20 s）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

bool     trace_init(void);                 /* 找分区，统计已存条数 */
bool     trace_ready(void);
void     trace_begin(int64_t now_ms, int32_t span, int32_t rest);
void     trace_add(int32_t delta, int64_t now_ms);
void     trace_end(int32_t pct_max, int beeps, int tilt);
bool     trace_active(void);
uint32_t trace_count(void);
void     trace_erase_all(void);
