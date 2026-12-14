/*
 * calibration.c — 标定流程 + 10 条记录（HX711 + IMU）的 flash 存储
 * 布局见 calibration.h 顶部注释。
 */
#include "calibration.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

static const char *TAG = "cal";

#define NVS_NS  "cal"
#define CAL_MAGIC 0x324C4143u   /* "CAL2" */

#define OFF_HDR   0x0000
#define OFF_SHOT  0x0040
#define OFF_HXD   0x1000
#define OFF_HXT   (OFF_HXD + CAL_SHOTS * CAL_MAX_SAMPLES * 4)
#define OFF_IMU   (OFF_HXT + CAL_SHOTS * CAL_MAX_SAMPLES * 2)
#define OFF_IMUD  (OFF_IMU + CAL_SHOTS * CAL_IMU_MAX * 12)
#define REC_LEN   (OFF_IMUD + CAL_SHOTS * CAL_IMU_MAX * 2)

typedef struct {
    uint32_t magic;
    uint32_t seq;
    uint32_t uptime_ms;
    int32_t  span;
    int32_t  noise;
    uint16_t nshots;
    uint16_t imu_rate;
    uint32_t pad;
} cal_hdr_t;

typedef struct {
    uint16_t n_hx;
    uint16_t n_imu;
    int32_t  dur_ms;
    int32_t  hx_base;
    int32_t  hx_start_ms;   /* 第一条 HX 样本相对「K1 按下」的时刻 */
    int32_t  imu_start_ms;  /* 第一条 IMU 样本相对「K1 按下」的时刻 */
    int32_t  session_ms;    /* 这一箭的 K1 按下时刻，相对「本次标定开始」 */
    uint8_t  pad[8];
} cal_shot_t;

/* ---------------- 状态 ---------------- */

static cal_t   s_cal;
static int32_t s_buf[CAL_SHOTS][CAL_MAX_SAMPLES];
static uint16_t s_dt[CAL_SHOTS][CAL_MAX_SAMPLES];
static int     s_shot_n[CAL_SHOTS];
static int32_t s_shot_span[CAL_SHOTS];
static int32_t s_shot_base[CAL_SHOTS];   /* 每箭的搭箭电平（绝对 delta） */
static float   s_arrow_k = 0;
static int32_t s_arrow_b = 0;
static int32_t s_shot_rel[CAL_SHOTS];   /* 每箭 e/peak 千分比 */
static int32_t s_shot_noise[CAL_SHOTS];
static int     s_shot_idx;
static int     s_record_shots = CAL_SHOTS;
static int64_t s_t_start;
static int64_t s_last_hx_ms;

/* 当前这一箭的 IMU（只保留当前箭，结束就写 flash） */
static int16_t s_imu[CAL_IMU_MAX][6];
static uint16_t s_imu_dt[CAL_IMU_MAX];
static int     s_imu_n;
static int64_t s_last_imu_ms;
static int32_t s_imu_start_ms;
static int32_t s_hx_start_ms;
static int64_t s_session_start;
static int32_t s_shot_session_ms;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static const esp_partition_t *s_part;
static uint32_t s_last_seq;

/* ---------------- 小工具 ---------------- */

static void sort_n(int32_t *v, int n)
{
    for (int i = 0; i < n; i++) {
        for (int j = i + 1; j < n; j++) {
            if (v[j] < v[i]) {
                int32_t t = v[i];
                v[i] = v[j];
                v[j] = t;
            }
        }
    }
}

static bool slot_magic(int slot, uint32_t *magic, uint32_t *seq)
{
    if (!s_part) return false;
    uint32_t h[2] = {0, 0};
    if (esp_partition_read(s_part, (size_t)slot * CAL_SLOT_SIZE, h, sizeof(h)) != ESP_OK) return false;
    if (h[0] != CAL_MAGIC) return false;
    if (magic) *magic = h[0];
    if (seq) *seq = h[1];
    return true;
}

static void part_init(void)
{
    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, "cal");
    if (!s_part) {
        ESP_LOGW(TAG, "cal partition not found (partition table not flashed?)");
        return;
    }
    s_last_seq = 0;
    int cnt = 0;
    for (int i = 0; i < CAL_SLOTS; i++) {
        uint32_t q;
        if (slot_magic(i, NULL, &q)) {
            cnt++;
            if (q > s_last_seq) s_last_seq = q;
        }
    }
    ESP_LOGI(TAG, "cal partition %d KB @0x%lx, %d records, last seq=%lu",
             (int)(s_part->size / 1024), (unsigned long)s_part->address, cnt,
             (unsigned long)s_last_seq);
}

/* ---------------- NVS ---------------- */

static void load_nvs(void)
{
    nvs_handle_t h;
    int32_t span = 0, noise = 0;
    uint8_t saved = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i32(h, "span", &span);
        nvs_get_i32(h, "noise", &noise);
        nvs_get_u8(h, "saved", &saved);
        int32_t rel = 0;
        if (nvs_get_i32(h, "rel", &rel) != ESP_OK) rel = 0;
        /* 箭尖/平台 的比例：本机 9 箭实测 0.82~0.89，默认 0.86 */
        s_cal.rel_milli = (rel > 600 && rel < 980) ? rel : 860;
        int32_t ak = 0, ab = 0;
        if (nvs_get_i32(h, "ak", &ak) == ESP_OK && ak > 0) {
            s_arrow_k = (float)ak / 1000.0f;
        }
        if (nvs_get_i32(h, "ab", &ab) == ESP_OK) {
            s_arrow_b = ab;
        }
        nvs_close(h);
    }
    if (s_cal.rel_milli <= 0) s_cal.rel_milli = 860;
    s_cal.span = (saved && span > 0) ? span : 0;
    s_cal.noise = noise;
    s_cal.saved = (saved != 0 && span > 0);
    if (s_cal.saved) {
        ESP_LOGI(TAG, "loaded calibration: span=%ld noise=%ld k=%.1f b=%ld", (long)s_cal.span, (long)s_cal.noise, (double)s_arrow_k, (long)s_arrow_b);
    }
}

static void save_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_i32(h, "span", s_cal.span);
    nvs_set_i32(h, "noise", s_cal.noise);
    nvs_set_u8(h, "saved", 1);
    nvs_set_i32(h, "rel", s_cal.rel_milli);
    /* 箭支模型：k 存成 milli（counts/mm ×1000），b 直接存 counts */
    nvs_set_i32(h, "ak", (int32_t)(s_arrow_k * 1000.0f));
    nvs_set_i32(h, "ab", s_arrow_b);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGI(TAG, "saved span=%ld noise=%ld", (long)s_cal.span, (long)s_cal.noise, (double)s_arrow_k, (long)s_arrow_b);
}

static void set_flag(const char *key, uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, key, v);
    nvs_commit(h);
    nvs_close(h);
}

static uint8_t get_flag(const char *key)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, key, &v);
        nvs_close(h);
    }
    return v;
}

/* ---------------- flash 写 ---------------- */

int cal_record_count(void)
{
    int cnt = 0;
    for (int i = 0; i < CAL_SLOTS; i++) {
        if (slot_magic(i, NULL, NULL)) cnt++;
    }
    return cnt;
}

/* 本次标定要写的槽位：seq+1 的环形位置；进会话时先擦掉它 */
static int s_target_slot = -1;

static void slot_prepare(void)
{
    if (!s_part) return;
    s_target_slot = (int)((s_last_seq + 1) % CAL_SLOTS);
    esp_err_t err = esp_partition_erase_range(s_part, (size_t)s_target_slot * CAL_SLOT_SIZE,
                                              CAL_SLOT_SIZE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "erase slot %d failed: %s", s_target_slot, esp_err_to_name(err));
        s_target_slot = -1;
    }
}

static void write_shot(int k)
{
    if (!s_part || s_target_slot < 0) return;
    size_t base = (size_t)s_target_slot * CAL_SLOT_SIZE;

    cal_shot_t sh = {0};
    sh.n_hx = (uint16_t)s_shot_n[k];
    portENTER_CRITICAL(&s_mux);
    sh.n_imu = (uint16_t)(s_imu_n > CAL_IMU_MAX ? CAL_IMU_MAX : s_imu_n);
    portEXIT_CRITICAL(&s_mux);
    sh.dur_ms = s_cal.last_dur;
    sh.hx_start_ms = s_hx_start_ms;
    sh.imu_start_ms = s_imu_start_ms;
    sh.session_ms = s_shot_session_ms;

    esp_partition_write(s_part, base + OFF_SHOT + (size_t)k * sizeof(cal_shot_t), &sh, sizeof(sh));
    esp_partition_write(s_part, base + OFF_HXD + (size_t)k * CAL_MAX_SAMPLES * 4, s_buf[k],
                        (size_t)s_shot_n[k] * 4);
    esp_partition_write(s_part, base + OFF_HXT + (size_t)k * CAL_MAX_SAMPLES * 2, s_dt[k],
                        (size_t)s_shot_n[k] * 2);
    esp_partition_write(s_part, base + OFF_IMU + (size_t)k * CAL_IMU_MAX * 12, s_imu,
                        (size_t)sh.n_imu * 12);
    esp_partition_write(s_part, base + OFF_IMUD + (size_t)k * CAL_IMU_MAX * 2, s_imu_dt,
                        (size_t)sh.n_imu * 2);
    ESP_LOGI(TAG, "shot %d written: hx=%d imu=%d", k + 1, sh.n_hx, sh.n_imu);
}

static void write_header(void)
{
    if (!s_part || s_target_slot < 0) return;
    cal_hdr_t h = {0};
    h.magic = CAL_MAGIC;
    h.seq = s_last_seq + 1;
    h.uptime_ms = (uint32_t)(esp_timer_get_time() / 1000);
    h.span = s_cal.span;
    h.noise = s_cal.noise;
    h.nshots = (uint16_t)s_record_shots;
    h.imu_rate = CAL_IMU_RATE;
    esp_err_t err = esp_partition_write(s_part, (size_t)s_target_slot * CAL_SLOT_SIZE, &h, sizeof(h));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write header failed: %s", esp_err_to_name(err));
        return;
    }
    s_last_seq = h.seq;
    ESP_LOGI(TAG, "record #%lu saved to slot %d", (unsigned long)h.seq, s_target_slot);
}

/* ---------------- flash 读（二进制帧） ---------------- */

void cal_dump_bin(void)
{
    if (!s_part) {
        printf("CERR,no partition\n");
        return;
    }
    int seqs[CAL_SLOTS], slots[CAL_SLOTS], cnt = 0;
    for (int i = 0; i < CAL_SLOTS; i++) {
        uint32_t q;
        if (slot_magic(i, NULL, &q)) {
            seqs[cnt] = (int)q;
            slots[cnt] = i;
            cnt++;
        }
    }
    for (int i = 1; i < cnt; i++) {   /* seq 升序 */
        int ks = seqs[i], kv = slots[i], j = i - 1;
        while (j >= 0 && seqs[j] > ks) {
            seqs[j + 1] = seqs[j];
            slots[j + 1] = slots[j];
            j--;
        }
        seqs[j + 1] = ks;
        slots[j + 1] = kv;
    }

    static uint8_t bounce[4096];
    for (int r = 0; r < cnt; r++) {
        printf("BLOB,%d,%d,%d\n", seqs[r], slots[r], REC_LEN);
        size_t base = (size_t)slots[r] * CAL_SLOT_SIZE;
        int left = REC_LEN;
        size_t off = 0;
        while (left > 0) {
            int n = left > (int)sizeof(bounce) ? (int)sizeof(bounce) : left;
            if (esp_partition_read(s_part, base + off, bounce, n) != ESP_OK) {
                memset(bounce, 0, n);
            }
            fwrite(bounce, 1, n, stdout);
            off += n;
            left -= n;
        }
        fflush(stdout);
        printf("\n");
    }
    printf("CDONE,%d\n", cnt);
    set_flag("dump", 0);
    ESP_LOGI(TAG, "dumped %d records (%d bytes each)", cnt, REC_LEN);
}

bool cal_dump_pending(void) { return get_flag("dump") != 0; }

/* ---------------- 标定流程 ---------------- */

void cal_init(void)
{
    memset(&s_cal, 0, sizeof(s_cal));
    memset(s_shot_span, 0, sizeof(s_shot_span));
    memset(s_shot_rel, 0, sizeof(s_shot_rel));
    memset(s_shot_noise, 0, sizeof(s_shot_noise));
    memset(s_shot_n, 0, sizeof(s_shot_n));
    s_imu_n = 0;
    load_nvs();
    part_init();
    s_cal.state = CAL_PROMPT;
    s_cal.shot = 1;
    s_shot_idx = 0;
}

void cal_begin_confirm(void)
{
    s_cal.state = CAL_CONFIRM;
    ESP_LOGI(TAG, "confirm: recalibrate?");
}

void cal_start_session(void)
{
    s_cal.state = CAL_PROMPT;
    s_cal.shot = 1;
    s_shot_idx = 0;
    s_cal.samples = 0;
    s_cal.imu_samples = 0;
    s_cal.dur_ms = 0;
    s_cal.peak = 0;
    s_cal.last_peak = s_cal.last_n = s_cal.last_dur = 0;
    memset(s_shot_span, 0, sizeof(s_shot_span));
    memset(s_shot_rel, 0, sizeof(s_shot_rel));
    memset(s_shot_noise, 0, sizeof(s_shot_noise));
    memset(s_shot_n, 0, sizeof(s_shot_n));
    s_imu_n = 0;
    s_session_start = esp_timer_get_time();
    s_shot_session_ms = 0;
    slot_prepare();
    ESP_LOGI(TAG, "session start: %d shots, span=%ld, records=%d, target slot=%d", CAL_SHOTS,
             (long)s_cal.span, cal_record_count(), s_target_slot);
}

static void stop_recording(void)
{
    int n = s_cal.samples;
    int n_imu;
    portENTER_CRITICAL(&s_mux);
    n_imu = s_imu_n;
    portEXIT_CRITICAL(&s_mux);

    s_cal.last_n = n;
    s_cal.last_dur = s_cal.dur_ms;
    s_cal.imu_samples = n_imu;

    if (n > 0) {
        int32_t base = 0;
        int nb = (n < 3) ? n : 3;
        for (int i = 0; i < nb; i++) base += s_buf[s_shot_idx][i];
        base /= nb;

        int32_t peak = 0, lo = 0x7FFFFFFF, hi = -0x7FFFFFFF;
        for (int i = 0; i < n; i++) {
            int32_t d = s_buf[s_shot_idx][i] - base;
            if (d < 0) d = -d;
            if (d > peak) peak = d;
            if (i < 4) {
                if (s_buf[s_shot_idx][i] < lo) lo = s_buf[s_shot_idx][i];
                if (s_buf[s_shot_idx][i] > hi) hi = s_buf[s_shot_idx][i];
            }
        }
        s_shot_base[s_shot_idx] = base;
        s_shot_span[s_shot_idx] = peak;
        s_shot_noise[s_shot_idx] = (hi > lo) ? (hi - lo) : 0;

        /* 这一箭「撒放前读数 / 峰值」，用来把 e 定在 100% */
        {
            int32_t best = 0, bi = -1;
            for (int i = 1; i < n; i++) {
                int32_t d = s_buf[s_shot_idx][i - 1] - s_buf[s_shot_idx][i];
                if (d > best) { best = d; bi = i; }
            }
            /* 注意：这里要用「D 段峰值」（撒放前 3 秒内的最大读数），
               不能用整箭峰值——整箭峰值是搭箭那一瞬间的尖峰。 */
            if (bi > 0) {
                int32_t lo_i = bi - 30;
                if (lo_i < 0) lo_i = 0;
                int32_t peak_d = 0;
                for (int i = lo_i; i < bi; i++) {
                    int32_t v = s_buf[s_shot_idx][i] - base;
                    if (v < 0) v = -v;
                    if (v > peak_d) peak_d = v;
                }
                int32_t e_val = s_buf[s_shot_idx][bi - 1] - base;
                if (e_val < 0) e_val = -e_val;
                if (peak_d > 0) {
                    int32_t m = (int32_t)((int64_t)e_val * 1000 / peak_d);
                    if (m > 300 && m < 980) s_shot_rel[s_shot_idx] = m;
                }
            }
        }
        s_shot_n[s_shot_idx] = n;
        s_cal.last_peak = peak;
    } else {
        s_shot_span[s_shot_idx] = 0;
        s_shot_noise[s_shot_idx] = 0;
        s_shot_n[s_shot_idx] = 0;
        s_cal.last_peak = 0;
        ESP_LOGW(TAG, "shot %d: no HX samples", s_cal.shot);
    }

    s_cal.state = CAL_SHOT_DONE;   /* 先停，IMU 任务就不会再写缓冲 */
    write_shot(s_shot_idx);
    ESP_LOGI(TAG, "shot %d done: hx=%d imu=%d dur=%ld ms peak=%ld", s_cal.shot, n, n_imu,
             (long)s_cal.dur_ms, (long)s_cal.last_peak);

    if (s_cal.shot >= CAL_SHOTS) {
        cal_finish();
    }
}

/* 用已完成的箭数算 span/noise/比例；≥2 箭才保存 */
void cal_finish(void)
{
    int nsh = s_cal.shot;
    if (nsh > CAL_SHOTS) nsh = CAL_SHOTS;
    if (nsh < 2) {
        ESP_LOGW(TAG, "need >= 2 shots to finish, have %d", nsh);
        return;
    }
    s_record_shots = nsh;

    /* 逐箭日志：搭箭电平 p、峰值 y（相对 p）、推断的 k */
    for (int i = 0; i < nsh; i++) {
        ESP_LOGI(TAG, "shot %d: p=%ld y=%ld (+%ld) k=%.0f counts/mm",
                 i + 1, (long)s_shot_base[i], (long)(s_shot_base[i] + s_shot_span[i]),
                 (long)s_shot_span[i], (double)s_shot_span[i] / 0.7);
    }

    /* 离群剔除：峰值 < 中位数 60% 的箭（几乎没压到箭头/中途放弃）不参与统计 */
    int32_t sp[CAL_SHOTS], ns[CAL_SHOTS], rl[CAL_SHOTS];
    memcpy(sp, s_shot_span, sizeof(sp));
    memcpy(ns, s_shot_noise, sizeof(ns));
    memcpy(rl, s_shot_rel, sizeof(rl));
    sort_n(sp, nsh);
    int32_t med = sp[nsh / 2];
    int kept = 0;
    for (int i = 0; i < nsh; i++) {
        if (s_shot_span[i] >= (int32_t)((float)med * 0.6f)) {
            sp[kept] = s_shot_span[i];
            ns[kept] = s_shot_noise[i];
            rl[kept] = s_shot_rel[i];
            kept++;
        } else {
            ESP_LOGW(TAG, "shot %d dropped as outlier (span %ld < 60%% of %ld)",
                     i + 1, (long)s_shot_span[i], (long)med);
        }
    }
    if (kept < 2) {           /* 剔除后不够，就不过滤 */
        ESP_LOGW(TAG, "only %d kept, fall back to all", kept);
        kept = nsh;
        memcpy(sp, s_shot_span, sizeof(sp));
        memcpy(ns, s_shot_noise, sizeof(ns));
        memcpy(rl, s_shot_rel, sizeof(rl));
    }
    sort_n(sp, kept);
    sort_n(ns, kept);
    sort_n(rl, kept);
    s_cal.span = sp[kept / 2];
    s_cal.noise = ns[kept / 2];

    /* 箭支模型：k = 峰值 / (5.8-5.1) mm = 峰值/0.7；b = p - 5.1k（箭尖读数） */
    {
        int32_t ksum = 0;
        int32_t bsum = 0;
        int cnt = 0;
        for (int i = 0; i < nsh; i++) {
            if (s_shot_span[i] < (int32_t)((float)s_cal.span * 0.6f)) continue;
            float k = (float)s_shot_span[i] / 0.7f;
            ksum += (int32_t)k;
            bsum += s_shot_base[i] - (int32_t)(5.1f * k);
            cnt++;
        }
        if (cnt > 0) {
            s_arrow_k = (float)ksum / (float)cnt;
            s_arrow_b = bsum / cnt;
            ESP_LOGI(TAG, "arrow model: k=%.0f counts/mm, b=%ld (tip level)",
                     (double)s_arrow_k, (long)s_arrow_b);
        }
    }
    int32_t rel = s_cal.rel_milli > 0 ? s_cal.rel_milli : 860;
    for (int i = 0; i < kept; i++) {
        if (rl[i] > 300 && rl[i] < 980) { rel = rl[i]; break; }
    }
    s_cal.rel_milli = rel;
    s_cal.saved = (s_cal.span > 0);
    if (s_cal.saved) {
        save_nvs();
        write_header();
        set_flag("dump", 1);
    } else {
        ESP_LOGW(TAG, "span=0, record not committed");
    }
    s_cal.state = CAL_ALL_DONE;
    ESP_LOGI(TAG, "calibration finished with %d shots: span=%ld noise=%ld rel=%ld records=%d",
             nsh, (long)s_cal.span, (long)s_cal.noise, (long)rel, cal_record_count());
}

int cal_shots_done(void) { return s_cal.shot; }

void cal_k1(void)
{
    int64_t now = esp_timer_get_time();
    switch (s_cal.state) {
    case CAL_CONFIRM:
        cal_start_session();
        return;
    case CAL_PROMPT:
    case CAL_SHOT_DONE:
        if (s_cal.state == CAL_SHOT_DONE) {
            if (s_cal.shot >= CAL_SHOTS) return;
            s_cal.shot++;
            s_shot_idx = s_cal.shot - 1;
        }
        s_cal.samples = 0;
        s_cal.dur_ms = 0;
        s_cal.peak = 0;
        portENTER_CRITICAL(&s_mux);
        s_imu_n = 0;
        portEXIT_CRITICAL(&s_mux);
        s_t_start = now;
        s_last_hx_ms = 0;
        s_last_imu_ms = 0;
        s_hx_start_ms = -1;
        s_imu_start_ms = -1;
        s_shot_session_ms = (int32_t)((now - s_session_start) / 1000);
        s_cal.state = CAL_REC;
        ESP_LOGI(TAG, "shot %d: recording start", s_cal.shot);
        break;
    case CAL_REC:
        stop_recording();
        break;
    default:
        break;
    }
}

void cal_feed(int32_t delta, int64_t now_ms)
{
    s_cal.cur = delta;
    if (s_cal.state != CAL_REC) return;

    if (s_cal.samples == 0) {
        s_hx_start_ms = (int32_t)(now_ms - (int32_t)(s_t_start / 1000));
    }
    if (s_cal.samples < CAL_MAX_SAMPLES) {
        s_buf[s_shot_idx][s_cal.samples] = delta;
        s_dt[s_shot_idx][s_cal.samples] =
            (uint16_t)((s_cal.samples == 0) ? 0 : (now_ms - s_last_hx_ms));
    }
    s_last_hx_ms = now_ms;

    int32_t d = delta;
    if (d < 0) d = -d;
    if (d > s_cal.peak) s_cal.peak = d;
    s_cal.samples++;
    s_cal.dur_ms = (int32_t)((now_ms * 1000 - s_t_start) / 1000);

    if (s_cal.samples >= CAL_MAX_SAMPLES) {
        ESP_LOGW(TAG, "shot %d HX buffer full, auto-stop", s_cal.shot);
        stop_recording();
    }
}

void cal_imu_feed(const int16_t a[3], const int16_t g[3], int64_t now_ms)
{
    portENTER_CRITICAL(&s_mux);
    if (s_cal.state == CAL_REC) {
        if (s_imu_n == 0) {
            s_imu_start_ms = (int32_t)(now_ms - (int32_t)(s_t_start / 1000));
        }
        if (s_imu_n < CAL_IMU_MAX) {
            s_imu_dt[s_imu_n] = (s_imu_n == 0)
                                    ? 0
                                    : (uint16_t)(now_ms - s_last_imu_ms);
            s_imu[s_imu_n][0] = a[0];
            s_imu[s_imu_n][1] = a[1];
            s_imu[s_imu_n][2] = a[2];
            s_imu[s_imu_n][3] = g[0];
            s_imu[s_imu_n][4] = g[1];
            s_imu[s_imu_n][5] = g[2];
        }
        s_imu_n++;
        if (s_imu_n > CAL_IMU_MAX) s_imu_n = CAL_IMU_MAX + 1;
    }
    portEXIT_CRITICAL(&s_mux);
    s_last_imu_ms = now_ms;
    (void)s_last_imu_ms;
}

void cal_tick(int64_t now_ms)
{
    if (s_cal.state == CAL_REC && s_cal.samples > 0) {
        s_cal.dur_ms = (int32_t)((now_ms * 1000 - s_t_start) / 1000);
    }
}

const cal_t *cal_get(void) { return &s_cal; }
bool cal_has_span(void) { return s_cal.saved && s_cal.span > 0; }
int32_t cal_span(void) { return s_cal.span; }
int32_t cal_noise(void) { return s_cal.noise; }
int32_t cal_release_ratio(void) { return (s_cal.rel_milli > 600 && s_cal.rel_milli < 980) ? s_cal.rel_milli : 860; }

void cal_update_span(int32_t observed)
{
    if (observed < 100000 || observed > 8000000) return;
    int32_t cur = (s_cal.span > 0) ? s_cal.span : observed;
    int32_t next = (cur * 7 + observed) / 8;          /* EMA 1/8，慢慢跟 */
    if (next < 100000) next = 100000;
    if (next > 8000000) next = 8000000;
    int32_t old = s_cal.span;
    s_cal.span = next;
    s_cal.saved = true;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "span", next);
        nvs_set_u8(h, "saved", 1);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "span: %ld -> %ld (observed %ld)", (long)old, (long)next, (long)observed);
}

void cal_update_release_ratio(int32_t observed_milli)
{
    if (observed_milli < 300 || observed_milli > 950) return;
    int32_t cur = cal_release_ratio();
    int32_t next = (cur * 3 + observed_milli) / 4;      /* EMA 0.25 */
    if (next < 300) next = 300;
    if (next > 950) next = 950;
    s_cal.rel_milli = next;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, "rel", next);
        nvs_commit(h);
        nvs_close(h);
    }
    ESP_LOGI(TAG, "release ratio: %ld -> %ld (observed %ld)", (long)cur, (long)next,
             (long)observed_milli);
}


float cal_arrow_k(void) { return s_arrow_k; }
int32_t cal_arrow_b(void) { return s_arrow_b; }
