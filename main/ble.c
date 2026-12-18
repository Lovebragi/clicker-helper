/*
 * ble.c - BLE transfer of raw calibration / trace slots (see ble.h)
 */
#include "ble.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "rclock.h"
#include "esp_partition.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#if __has_include("nimble/nimble_port.h")
#define HAVE_NIMBLE 1
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#else
#define HAVE_NIMBLE 0
#endif

static const char *TAG = "ble";

#define CAL_SLOT_SIZE   (200 * 1024)
#define CAL_SLOTS       10
#define CAL_REC_LEN     186496
#define TRACE_SLOT_SIZE 8192
#define SHOTLOG_SLOT    64
#define SHOTLOG_MAGIC   0x534C4F47u
#define TRACE_SLOTS     256
#define TRACE_REC_LEN   8192

#define FRAME_META     0x02
#define FRAME_DATA     0x03
#define FRAME_END      0x04
#define FRAME_CALLIST  0x05
#define FRAME_TRLIST   0x06
#define FRAME_SHOTLIST 0x07

static bool s_inited;
static bool s_suspended;
static bool s_stack_up;
static volatile uint16_t s_conn = 0xFFFF;
static volatile uint16_t s_tx_handle;
static volatile int s_mtu = 23;

static QueueHandle_t s_cmd_q;
static const esp_partition_t *s_cal_part;
static const esp_partition_t *s_trc_part;
static const esp_partition_t *s_shot_part;
static uint8_t s_io[4096];

#if HAVE_NIMBLE

/* ---------- notify helpers ---------- */

static int s_tx_err_logged;

static int send_frame(const uint8_t *buf, int len)
{
    if (s_conn == 0xFFFF) {
        if (s_tx_err_logged++ < 3) ESP_LOGW(TAG, "notify skipped: no conn");
        return -1;
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(buf, (uint16_t)len);
    if (!om) return -1;
    int rc = ble_gatts_notify_custom(s_conn, s_tx_handle, om);
    if (rc != 0 && s_tx_err_logged++ < 5) {
        ESP_LOGW(TAG, "notify rc=%d (handle=%u conn=%u mtu=%d)",
                 rc, (unsigned)s_tx_handle, (unsigned)s_conn, s_mtu);
    }
    return rc;
}

/* payload per notification = MTU - 3 (ATT) - 5 (frame header) */
static int chunk_payload(void)
{
    int p = s_mtu - 3 - 5;
    if (p > 235) p = 235;
    if (p < 16) p = 16;
    return p;
}

static void send_list_cal(void)
{
    uint8_t out[3 + CAL_SLOTS * 5];
    int n = 0;
    for (int i = 0; i < CAL_SLOTS; i++) {
        uint32_t magic = 0, seq = 0;
        if (!s_cal_part) break;
        if (esp_partition_read(s_cal_part, (size_t)i * CAL_SLOT_SIZE, &magic, 4) != ESP_OK) break;
        if (magic != 0x324C4143u) continue;                 /* "CAL2" */
        esp_partition_read(s_cal_part, (size_t)i * CAL_SLOT_SIZE + 4, &seq, 4);
        out[3 + n * 5 + 0] = (uint8_t)i;
        memcpy(&out[3 + n * 5 + 1], &seq, 4);
        n++;
    }
    out[0] = FRAME_CALLIST;
    out[1] = (uint8_t)n;
    out[2] = 0;
    send_frame(out, 3 + n * 5);
    ESP_LOGI(TAG, "callist %d", n);
}

static void send_list_trace(void)
{
    uint8_t out[3 + 32];
    memset(out, 0, sizeof(out));
    int cnt = 0;
    for (int i = 0; i < TRACE_SLOTS; i++) {
        uint32_t magic = 0;
        if (!s_trc_part) break;
        if (esp_partition_read(s_trc_part, (size_t)i * TRACE_SLOT_SIZE, &magic, 4) != ESP_OK) break;
        if (magic != 0x31435254u && magic != 0x32435254u) continue;  /* TRC1 or TRC2 */
        out[3 + (i >> 3)] |= (uint8_t)(1u << (i & 7));
        cnt++;
    }
    out[0] = FRAME_TRLIST;
    out[1] = (uint8_t)(cnt & 0xFF);
    out[2] = (uint8_t)(cnt >> 8);
    send_frame(out, 3 + 32);
    ESP_LOGI(TAG, "trlist %d", cnt);
}

static void stream_region(const esp_partition_t *part, int slot, int slot_size, int total, uint8_t kind)
{
    if (!part) return;
    size_t base = (size_t)slot * (size_t)slot_size;

    /* META */
    uint8_t meta[6];
    meta[0] = FRAME_META;
    meta[1] = kind;
    uint32_t t32 = (uint32_t)total;
    memcpy(&meta[2], &t32, 4);
    if (send_frame(meta, 6) != 0) { ESP_LOGW(TAG, "meta failed"); return; }

    int pay = chunk_payload();
    int off = 0;
    while (off < total) {
        int n = total - off;
        if (n > (int)sizeof(s_io)) n = (int)sizeof(s_io);
        if (esp_partition_read(part, base + off, s_io, (size_t)n) != ESP_OK) break;

        int done = 0;
        while (done < n) {
            int take = n - done;
            if (take > pay) take = pay;
            uint8_t frame[5 + 235];
            frame[0] = FRAME_DATA;
            uint32_t o = (uint32_t)(off + done);
            memcpy(&frame[1], &o, 4);
            memcpy(&frame[5], s_io + done, (size_t)take);

            int rc = send_frame(frame, 5 + take);
            int guard = 0;
            while (rc != 0 && guard++ < 60) {
                vTaskDelay(pdMS_TO_TICKS(4));
                rc = send_frame(frame, 5 + take);
            }
            if (rc != 0) { ESP_LOGW(TAG, "stream aborted at %d", off + done); return; }
            done += take;
        }
        off += n;
    }
    uint8_t endb = FRAME_END;
    int erc = send_frame(&endb, 1);
    int eguard = 0;
    while (erc != 0 && eguard++ < 60) {
        vTaskDelay(pdMS_TO_TICKS(4));
        erc = send_frame(&endb, 1);
    }
    if (erc != 0) ESP_LOGW(TAG, "END frame failed rc=%d", erc);
    ESP_LOGI(TAG, "stream %s slot %d done (%d bytes)", kind == 1 ? "cal" : "trace", slot, total);
}

/* ---------- shotlog summary stream (kind 3) ---------- */

static uint32_t s_emit_off;

static bool emit_data(const uint8_t *payload, int len)
{
    uint8_t frame[5 + 235];
    int done = 0;
    int pay = chunk_payload();
    while (done < len) {
        int take = len - done;
        if (take > pay) take = pay;
        frame[0] = FRAME_DATA;
        uint32_t o = s_emit_off;
        memcpy(&frame[1], &o, 4);
        memcpy(&frame[5], payload + done, (size_t)take);
        int rc = send_frame(frame, 5 + take);
        int guard = 0;
        while (rc != 0 && guard++ < 60) {
            vTaskDelay(pdMS_TO_TICKS(4));
            rc = send_frame(frame, 5 + take);
        }
        if (rc != 0) return false;
        s_emit_off += (uint32_t)take;
        done += take;
    }
    return true;
}

static void stream_shotlog(void)
{
    if (!s_shot_part) { ESP_LOGW(TAG, "no shotlog partition"); return; }
    uint32_t total_slots = s_shot_part->size / SHOTLOG_SLOT;

    uint32_t count = 0;
    for (uint32_t i = 0; i < total_slots; i++) {
        uint32_t magic = 0;
        if (esp_partition_read(s_shot_part, (size_t)i * SHOTLOG_SLOT, &magic, 4) != ESP_OK) break;
        if (magic == SHOTLOG_MAGIC) count++;
    }

    uint32_t total = 4 + count * 60;
    uint8_t meta[6];
    meta[0] = FRAME_META;
    meta[1] = 3;
    memcpy(&meta[2], &total, 4);
    if (send_frame(meta, 6) != 0) return;

    s_emit_off = 0;
    uint8_t buf[1000];
    int n = 4;
    memcpy(buf, &count, 4);

    for (uint32_t i = 0; i < total_slots; i++) {
        uint32_t magic = 0;
        if (esp_partition_read(s_shot_part, (size_t)i * SHOTLOG_SLOT, &magic, 4) != ESP_OK) break;
        if (magic != SHOTLOG_MAGIC) continue;
        if (n + 60 > (int)sizeof(buf)) {
            if (!emit_data(buf, n)) { ESP_LOGW(TAG, "emit aborted"); return; }
            n = 4;
            memcpy(buf, &count, 4);   /* 只有第一块带头部，后续块不含 */
            n = 0;
        }
        uint32_t idx = i;
        memcpy(buf + n, &idx, 4);
        n += 4;
        esp_partition_read(s_shot_part, (size_t)i * SHOTLOG_SLOT + 8, buf + n, 52);
        n += 52;
        esp_partition_read(s_shot_part, (size_t)i * SHOTLOG_SLOT + 60, buf + n, 4);
        n += 4;
    }
    if (n > 0) emit_data(buf, n);

    uint8_t endb = FRAME_END;
    send_frame(&endb, 1);
    ESP_LOGI(TAG, "shotlog streamed: %lu records, %lu bytes",
             (unsigned long)count, (unsigned long)total);
}

/* ---------- command worker ---------- */

static void ble_worker(void *arg)
{
    (void)arg;
    char cmd[24];
    while (1) {
        if (xQueueReceive(s_cmd_q, cmd, portMAX_DELAY) != pdTRUE) continue;
        if (cmd[0] == 'T' && cmd[1] >= '0' && cmd[1] <= '9') {
            /* format: T<unix>[,<tz minutes>] */
            char *comma = strchr(cmd, ',');
            if (comma) {
                *comma = 0;
                rclock_set_tz(atoi(comma + 1));
            }
            rclock_set_unix((uint32_t)strtoul(&cmd[1], NULL, 10));
        }
        else if (cmd[0] == 'S') stream_shotlog();
        else if (cmd[0] == 'L') send_list_cal();
        else if (cmd[0] == 'T') send_list_trace();
        else if (cmd[0] == 'c') {
            int slot = atoi(&cmd[1]);
            if (slot >= 0 && slot < CAL_SLOTS) stream_region(s_cal_part, slot, CAL_SLOT_SIZE, CAL_REC_LEN, 1);
        } else if (cmd[0] == 't') {
            int slot = atoi(&cmd[1]);
            if (slot >= 0 && slot < TRACE_SLOTS) stream_region(s_trc_part, slot, TRACE_SLOT_SIZE, TRACE_REC_LEN, 2);
        }
    }
}

/* ---------- GATT ---------- */

static int gatt_access(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn; (void)attr; (void)arg;
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        char buf[24];
        if (len > sizeof(buf) - 1) len = sizeof(buf) - 1;
        if (os_mbuf_copydata(ctxt->om, 0, len, buf) == 0) {
            buf[len] = 0;
            xQueueSend(s_cmd_q, buf, 0);
            ESP_LOGI(TAG, "cmd '%s'", buf);
        }
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(0xFFE0),
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = BLE_UUID16_DECLARE(0xFFE1),
                .access_cb = gatt_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                .uuid = BLE_UUID16_DECLARE(0xFFE2),
                .access_cb = gatt_access,
                .flags = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = (uint16_t *)&s_tx_handle,
            },
            { 0 },
        },
    },
    { 0 },
};

static int gap_event(struct ble_gap_event *event, void *arg);

static void advertise(void)
{
    if (s_suspended || !s_stack_up) return;
    struct ble_gap_adv_params advp;
    struct ble_hs_adv_fields fields;
    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids16 = (ble_uuid16_t[]){ BLE_UUID16_INIT(0xFFE0) };
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    const char *name = ble_svc_gap_device_name();
    fields.name = (uint8_t *)name;
    fields.name_len = (uint8_t)strlen(name);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) { ESP_LOGE(TAG, "adv fields rc=%d", rc); return; }

    memset(&advp, 0, sizeof(advp));
    advp.conn_mode = BLE_GAP_CONN_MODE_UND;
    advp.disc_mode = BLE_GAP_DISC_MODE_GEN;
    /* 第 5 个参数是 GAP 事件回调，传 NULL 就收不到 CONNECT 事件，
       导致 s_conn 永远是 0xFFFF、所有 notify 被丢弃 */
    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER, &advp, gap_event, NULL);
    if (rc != 0) ESP_LOGE(TAG, "adv start rc=%d", rc);
    else ESP_LOGI(TAG, "advertising as '%s'", name);
}

static void on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    advertise();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "host reset, reason=%d", reason);
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            ESP_LOGI(TAG, "connected");
        } else if (!s_suspended) {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        s_conn = 0xFFFF;
        ESP_LOGI(TAG, "disconnected, re-advertising");
        if (!s_suspended) advertise();
        break;
    case BLE_GAP_EVENT_MTU:
        s_mtu = event->mtu.value;
        ESP_LOGI(TAG, "mtu=%d", s_mtu);
        break;
    default:
        break;
    }
    return 0;
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static bool ble_stack_start(void)
{
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init: %s", esp_err_to_name(err));
        return false;
    }

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    ble_svc_gap_device_name_set("ClickerS3");

    s_tx_handle = 0;
    int rc = ble_gatts_count_cfg(gatt_svcs);
    rc |= ble_gatts_add_svcs(gatt_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "gatt add rc=%d", rc);
        nimble_port_deinit();
        return false;
    }
    ESP_LOGI(TAG, "gatt ready, TX value handle=%u", (unsigned)s_tx_handle);

    s_stack_up = true;
    nimble_port_freertos_init(host_task);
    return true;
}
#endif /* HAVE_NIMBLE */

bool ble_init(void)
{
#if HAVE_NIMBLE
    s_cal_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "cal");
    s_trc_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "trace");
    s_shot_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "shotlog");
    s_cmd_q = xQueueCreate(4, 24);
    if (!s_cmd_q) return false;

    if (!s_inited) {
        xTaskCreate(ble_worker, "ble_worker", 4096, NULL, 4, NULL);
        s_inited = true;
    }
    s_suspended = false;
    if (!ble_stack_start()) return false;
    ESP_LOGI(TAG, "BLE started (service FFE0, RX FFE1, TX FFE2)");
    return true;
#else
    ESP_LOGW(TAG, "BT not compiled in (CONFIG_BT_ENABLED=n) -> BLE disabled");
    return false;
#endif
}

bool ble_suspend(void)
{
#if HAVE_NIMBLE
    if (!s_inited) return false;
    s_suspended = true;
    if (!s_stack_up) return true;
    if (s_cmd_q) xQueueReset(s_cmd_q);
    esp_err_t rc = nimble_port_stop();
    if (rc == ESP_OK) rc = nimble_port_deinit();
    else ESP_LOGW(TAG, "nimble_port_stop: %s", esp_err_to_name(rc));
    s_stack_up = false;
    s_conn = 0xFFFF;
    s_mtu = 23;
    s_tx_handle = 0;
    ESP_LOGI(TAG, "BLE stopped (%s)", rc == ESP_OK ? "off" : "error");
    return rc == ESP_OK;
#else
    s_suspended = true;
    return false;
#endif
}

bool ble_resume(void)
{
#if HAVE_NIMBLE
    if (!s_inited) return false;
    if (!s_stack_up) {
        s_suspended = false;
        if (!ble_stack_start()) {
            ESP_LOGE(TAG, "BLE resume failed");
            return false;
        }
        ESP_LOGI(TAG, "BLE resumed");
    } else {
        s_suspended = false;
        advertise();
    }
    return true;
#else
    return false;
#endif
}

bool ble_connected(void)
{
#if HAVE_NIMBLE
    return s_stack_up && s_conn != 0xFFFF;
#else
    return false;
#endif
}

int ble_mtu(void)
{
#if HAVE_NIMBLE
    return s_stack_up ? s_mtu : 0;
#else
    return 0;
#endif
}
