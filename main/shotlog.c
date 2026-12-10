#include "shotlog.h"
#include "rclock.h"

#include <string.h>

#include "esp_log.h"
#include "esp_partition.h"

static const char *TAG = "slog";

#define SLOG_MAGIC 0x534C4F47u   /* "SLOG" */

static const esp_partition_t *s_part;
static uint32_t s_count;
static uint32_t s_seq;

typedef struct {
    uint32_t magic;
    uint32_t seq;
    shot_rec_t rec;          /* 32 字节 */
    uint32_t unix;          /* 记录时刻（已校准的墙钟，0=未校准） */        /* 补齐到 64 字节：正好 64 条/4KB 扇区 */
} slot_t;

void shotlog_init(void)
{
    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "shotlog");
    if (!s_part) {
        ESP_LOGW(TAG, "no shotlog partition");
        return;
    }
    /* 扫描已写入的条数 */
    s_count = 0;
    slot_t slot;
    uint32_t max = s_part->size / sizeof(slot_t);
    for (uint32_t i = 0; i < max; i++) {
        if (esp_partition_read(s_part, i * sizeof(slot_t), &slot, sizeof(slot)) != ESP_OK) break;
        if (slot.magic != SLOG_MAGIC) break;
        s_count = i + 1;
        s_seq = slot.seq;
    }
    ESP_LOGI(TAG, "shotlog: %lu slots, %lu shots stored (%.1f KB each record)",
             (unsigned long)max, (unsigned long)s_count, (double)sizeof(slot_t) / 1024.0);
}

void shotlog_append(const shot_rec_t *r)
{
    if (!s_part || !r) return;
    uint32_t max = s_part->size / sizeof(slot_t);
    uint32_t idx = s_count % max;

    slot_t slot;
    memset(&slot, 0, sizeof(slot));
    slot.magic = SLOG_MAGIC;
    slot.rec = *r;
    slot.seq = r->seq;
    slot.unix = rclock_unix();

    if ((idx % 64) == 0) {
        /* 每 64 条 = 正好 4 KB 一个扇区，写之前先擦掉 */
        esp_partition_erase_range(s_part, idx * sizeof(slot_t), 4096);
    }
    esp_err_t e = esp_partition_write(s_part, idx * sizeof(slot_t), &slot, sizeof(slot));
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "write failed %s", esp_err_to_name(e));
        return;
    }
    s_count++;
    s_seq = r->seq;
}

uint32_t shotlog_count(void) { return s_count; }

void shotlog_dump(void)
{
    if (!s_part) return;
    slot_t slot;
    uint32_t max = s_part->size / sizeof(slot_t);
    uint32_t n = s_count > max ? max : s_count;
    for (uint32_t i = 0; i < n; i++) {
        if (esp_partition_read(s_part, i * sizeof(slot_t), &slot, sizeof(slot)) != ESP_OK) break;
        if (slot.magic != SLOG_MAGIC) continue;
        const shot_rec_t *r = &slot.rec;
        printf("SLOG,%lu,%lu,%ld,%ld,%ld,%ld,%d,%d,%u,%u\n",
               (unsigned long)r->seq, (unsigned long)r->t_ms,
               (long)r->nock, (long)r->peak, (long)r->rel, (long)r->e_level,
               (int)r->pct_rel, (int)r->pct_max, (unsigned)r->dur_ms, (unsigned)r->flags);
    }
    printf("SDONE,%lu\n", (unsigned long)n);
}
