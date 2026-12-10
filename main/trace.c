/*
 * trace.c - per-shot ring buffer: strain + decimated IMU (TRC2)
 *
 * Layout (8192 B per record):
 *   offset 0   header 56 B:
 *       0  u32 magic   "TRC2" (0x32435254)
 *       4  u32 seq
 *       8  u32 t_ms        uptime at end of record
 *      12  u32 unix        wall clock at end (0 = clock not synced)
 *      16  u16 n_hx        strain sample count
 *      18  u16 n_imu       imu sample count
 *      20  i32 span        calibration span used
 *      24  i32 rest        nock plateau (delta at nock)
 *      28  i16 pct_max     max progress reached
 *      30  u16 beeps       release cue fired
 *      32  i16 tilt        tilt at release (deg)
 *      34  u16 flags       bit0 bow already up at begin, bit1 imu truncated
 *      36  u32 raise_ms    ms from record start to bow raise
 *      40  u32 t_rel_ms    total duration
 *      44  u16 hx_unit     ms per strain dt unit (4)
 *      46  u16 imu_unit    ms per imu dt unit (4)
 *      48  u8  pad[8]
 *   +56  n_hx  x i32      strain raw
 *   +..  n_hx  x u8       strain dt
 *   +..  n_imu x 12 x i16 imu (ax ay az gx gy gz)
 *   +..  n_imu x u8       imu dt
 *
 * IMU is captured for the WHOLE shot (from contact). raise_ms marks when the
 * bow actually went up, so analysis can look at the stable phase only.
 */
#include "trace.h"

#include <string.h>

#include "esp_log.h"
#include "esp_partition.h"
#include "rclock.h"

static const char *TAG = "trace";

#define TRACE_MAGIC2   0x32435254u   /* "TRC2" */
#define TRACE_SLOT     8192
#define TRACE_HDR      56
#define TRACE_MAX_N    500           /* strain: 50 s @ 10 SPS */
#define TRACE_IMU_MAX  400           /* imu: 16 s @ 25 Hz (whole shot) */
#define IMU_UNIT_MS    4

#define FLAG_BOW_UP    0x0001
#define FLAG_IMU_TRUNC 0x0002

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t t_ms;
    uint32_t unix;
    uint16_t n_hx;
    uint16_t n_imu;
    int32_t  span;
    int32_t  rest;
    int16_t  pct_max;
    uint16_t beeps;
    int16_t  tilt;
    uint16_t flags;
    uint32_t raise_ms;
    uint32_t t_rel_ms;
    uint16_t hx_unit;
    uint16_t imu_unit;
    uint8_t  pad[8];
} trace_hdr_t;

_Static_assert(sizeof(trace_hdr_t) == TRACE_HDR, "trace header must be 56 bytes");

static const esp_partition_t *s_part;
static uint32_t s_count;        /* records already stored (= next seq - 1) */
static bool     s_active;
static int      s_n;
static int      s_imu_n;
static int64_t  s_t_prev;
static int64_t  s_t_prev_imu;
static bool     s_raise_marked;
static int64_t  s_t_start;
static trace_hdr_t s_hdr;

static int32_t  s_buf[TRACE_MAX_N];
static uint8_t  s_dt[TRACE_MAX_N];
static int16_t  s_imu[TRACE_IMU_MAX][6];
static uint8_t  s_imu_dt[TRACE_IMU_MAX];

static void build_record(uint8_t *page)
{
    memset(page, 0, TRACE_SLOT);
    memcpy(page, &s_hdr, sizeof(s_hdr));

    size_t off = TRACE_HDR;
    memcpy(page + off, s_buf, (size_t)s_n * 4);
    off += (size_t)s_n * 4;
    memcpy(page + off, s_dt, (size_t)s_n);
    off += (size_t)s_n;
    memcpy(page + off, s_imu, (size_t)s_imu_n * 12);
    off += (size_t)s_imu_n * 12;
    memcpy(page + off, s_imu_dt, (size_t)s_imu_n);
    off += (size_t)s_imu_n;
    ESP_LOGD(TAG, "record uses %u of %u bytes", (unsigned)off, (unsigned)TRACE_SLOT);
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
        if (h.magic != TRACE_MAGIC2) break;
        s_count = i + 1;
    }
    ESP_LOGI(TAG, "trace partition %u KB, %u slots, %u records (TRC2)",
             (unsigned)(s_part->size / 1024), (unsigned)max, (unsigned)s_count);
    return true;
}

bool trace_ready(void) { return s_part != NULL; }
bool trace_active(void) { return s_active; }
uint32_t trace_count(void) { return s_count; }

void trace_begin(int64_t now_ms, int32_t span, int32_t rest, bool bow_up)
{
    if (!s_part) return;
    memset(&s_hdr, 0, sizeof(s_hdr));
    s_hdr.magic    = TRACE_MAGIC2;
    s_hdr.span     = span;
    s_hdr.rest     = rest;
    s_hdr.hx_unit  = 4;
    s_hdr.imu_unit = IMU_UNIT_MS;
    s_hdr.flags    = bow_up ? FLAG_BOW_UP : 0;
    s_n = 0;
    s_imu_n = 0;
    s_t_start = now_ms;
    s_t_prev = now_ms;
    s_t_prev_imu = now_ms;
    s_raise_marked = bow_up;
    s_active = true;
}

void trace_add(int32_t delta, int64_t now_ms)
{
    if (!s_active) return;
    if (s_n >= TRACE_MAX_N) { s_active = false; return; }
    int64_t d = now_ms - s_t_prev;
    if (d < 0) d = 0;
    if (d > 1020) d = 1020;
    s_dt[s_n] = (uint8_t)(d / 4);
    s_buf[s_n] = delta;
    s_n++;
    s_t_prev = now_ms;
}

/* called for every IMU sample while a record is active (whole shot) */
void trace_imu(const int16_t a[3], const int16_t g[3], int64_t now_ms, bool bow_up)
{
    if (!s_active) return;
    /* first sample taken while the bow is up -> analysis split point */
    if (!s_raise_marked && bow_up) {
        int64_t r = now_ms - s_t_start;
        s_hdr.raise_ms = r > 0 ? (uint32_t)r : 0;
        s_raise_marked = true;
    }
    if (s_imu_n >= TRACE_IMU_MAX) {
        s_hdr.flags |= FLAG_IMU_TRUNC;
        return;
    }
    int64_t d = now_ms - s_t_prev_imu;
    if (d < 0) d = 0;
    if (d > 1020) d = 1020;
    s_imu_dt[s_imu_n] = (uint8_t)(d / IMU_UNIT_MS);
    s_imu[s_imu_n][0] = a[0];
    s_imu[s_imu_n][1] = a[1];
    s_imu[s_imu_n][2] = a[2];
    s_imu[s_imu_n][3] = g[0];
    s_imu[s_imu_n][4] = g[1];
    s_imu[s_imu_n][5] = g[2];
    s_imu_n++;
    s_t_prev_imu = now_ms;
}

void trace_end(int32_t pct_max, int beeps, int tilt, int64_t now_ms)
{
    if (!s_active || !s_part) { s_active = false; return; }
    s_active = false;
    if (s_n < 10) return;

    s_hdr.seq     = s_count + 1;
    s_hdr.t_ms    = (uint32_t)now_ms;
    s_hdr.unix    = rclock_unix();
    s_hdr.n_hx    = (uint16_t)s_n;
    s_hdr.n_imu   = (uint16_t)s_imu_n;
    s_hdr.pct_max = (int16_t)pct_max;
    s_hdr.beeps   = (uint16_t)beeps;
    s_hdr.tilt    = (int16_t)tilt;
    int64_t rel = now_ms - s_t_start;
    s_hdr.t_rel_ms = rel > 0 ? (uint32_t)rel : 0;

    uint32_t max = s_part->size / TRACE_SLOT;
    uint32_t idx = s_count % max;
    size_t off = (size_t)idx * TRACE_SLOT;

    static uint8_t page[TRACE_SLOT];
    esp_err_t e = esp_partition_erase_range(s_part, off, TRACE_SLOT);
    if (e == ESP_OK) {
        build_record(page);
        e = esp_partition_write(s_part, off, page, TRACE_SLOT);
    }
    if (e == ESP_OK) {
        s_count++;
        ESP_LOGI(TAG, "shot trace #%u written: %d strain + %d imu samples, raise@%ums",
                 (unsigned)s_hdr.seq, s_n, s_imu_n, (unsigned)s_hdr.raise_ms);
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
