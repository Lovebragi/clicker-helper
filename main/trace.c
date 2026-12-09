/*
 * trace.c — 每箭曲线环形记录（见 trace.h 的布局说明）
 */
#include "trace.h"

#include <string.h>

#include "esp_log.h"
#include "esp_partition.h"

static const char *TAG = "trace";

#define TRACE_MAGIC   0x31435254u   /* "TRC1" */
#define TRACE_SLOT    8192          /* 每条记录 8 KB */
#define TRACE_HDR     32
#define TRACE_MAX_N   1600          /* samples 上限 */

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t t_ms;
    uint32_t n;
    int32_t  span;
    int32_t  rest;
    int16_t  pct_max;
    uint16_t beeps;
    int16_t  tilt;
    uint16_t pad;
} trace_hdr_t;

static const esp_partition_t *s_part;
static uint32_t s_count;        /* 已写入的条数（= 下一条的序号） */
static bool     s_active;       /* 正在记录一箭 */
static int      s_n;
static int64_t  s_t_prev;
static trace_hdr_t s_hdr;
static int32_t  s_buf[TRACE_MAX_N];
static uint8_t  s_dt[TRACE_MAX_N];

static void build_record(uint8_t *page, const trace_hdr_t *h, const int32_t *v, const uint8_t *dt)
{
    memset(page, 0, TRACE_SLOT);
    memcpy(page, h, sizeof(*h));
    memcpy(page + TRACE_HDR, v, (size_t)h->n * 4);
    memcpy(page + TRACE_HDR + (size_t)h->n * 4, dt, (size_t)h->n);
}

bool trace_init(void)
{
    s_count = 0;
    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "trace");
    if (!s_part) {
        ESP_LOGW(TAG, "no trace partition (partition table not flashed?)");
        return false;
    }
    trace_hdr_t h;
    uint32_t max = s_part->size / TRACE_SLOT;
    for (uint32_t i = 0; i < max; i++) {
        if (esp_partition_read(s_part, (size_t)i * TRACE_SLOT, &h, sizeof(h)) != ESP_OK) break;
        if (h.magic != TRACE_MAGIC) break;
        s_count = i + 1;
    }
    ESP_LOGI(TAG, "trace partition %u KB, %u slots, %u records stored",
             (unsigned)(s_part->size / 1024), (unsigned)max, (unsigned)s_count);
    return true;
}

bool trace_ready(void) { return s_part != NULL; }
bool trace_active(void) { return s_active; }
uint32_t trace_count(void) { return s_count; }

void trace_begin(int64_t now_ms, int32_t span, int32_t rest)
{
    if (!s_part) return;
    memset(&s_hdr, 0, sizeof(s_hdr));
    s_hdr.magic = TRACE_MAGIC;
    s_hdr.t_ms  = (uint32_t)now_ms;
    s_hdr.span  = span;
    s_hdr.rest  = rest;
    s_n = 0;
    s_t_prev = now_ms;
    s_active = true;
}

void trace_add(int32_t delta, int64_t now_ms)
{
    if (!s_active) return;
    if (s_n >= TRACE_MAX_N) { s_active = false; return; }
    int64_t d = now_ms - s_t_prev;
    if (d < 0) d = 0;
    if (d > 1020) d = 1020;
    s_dt[s_n] = (uint8_t)(d / 4);          /* 4 ms 分辨率 */
    s_buf[s_n] = delta;
    s_n++;
    s_t_prev = now_ms;
}

void trace_end(int32_t pct_max, int beeps, int tilt)
{
    if (!s_active || !s_part) { s_active = false; return; }
    s_active = false;
    if (s_n < 10) return;                  /* 太短的记录丢掉 */

    s_hdr.seq     = s_count + 1;
    s_hdr.n       = (uint32_t)s_n;
    s_hdr.pct_max = (int16_t)pct_max;
    s_hdr.beeps   = (uint16_t)beeps;
    s_hdr.tilt    = (int16_t)tilt;

    uint32_t max = s_part->size / TRACE_SLOT;
    uint32_t idx = s_count % max;
    size_t off = (size_t)idx * TRACE_SLOT;

    /* 每条 8 KB，正好两个 4 KB 扇区 */
    static uint8_t page[TRACE_SLOT];
    esp_err_t e = esp_partition_erase_range(s_part, off, TRACE_SLOT);
    if (e == ESP_OK) {
        build_record(page, &s_hdr, s_buf, s_dt);
        e = esp_partition_write(s_part, off, page, TRACE_SLOT);
    }
    if (e == ESP_OK) {
        s_count++;
        ESP_LOGI(TAG, "shot trace #%u written (n=%d)", (unsigned)s_hdr.seq, s_n);
    } else {
        ESP_LOGE(TAG, "trace write failed: %s", esp_err_to_name(e));
    }
}

void trace_erase_all(void)
{
    if (!s_part) return;
    esp_partition_erase_range(s_part, 0, s_part->size);
    s_count = 0;
    ESP_LOGI(TAG, "trace erased");
}
