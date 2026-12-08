/*
 * test_key_logic.c — PC 上跑按键判定单元测试（不依赖 ESP-IDF）
 *
 *   gcc -std=c99 -Wall -I..\main test_key_logic.c ..\main\key_logic.c -o test_key_logic.exe
 *   .\test_key_logic.exe
 *
 * 采样周期按主循环的 25 ms 走。
 */
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "key_logic.h"

#define STEP_US 25000
#define MAX_EV 8

static key_logic_t K;
static int64_t T;

static int g_fail;

typedef struct {
    key_event_t e[MAX_EV];
    int n;
} evlist_t;

static void steps(bool pressed, int count, evlist_t *out)
{
    for (int i = 0; i < count; i++) {
        T += STEP_US;
        key_event_t e = key_logic_update(&K, pressed, T);
        if (e != KEY_EV_NONE && out->n < MAX_EV) out->e[out->n++] = e;
    }
}

static const char *ename(key_event_t e)
{
    switch (e) {
    case KEY_EV_SINGLE: return "SINGLE";
    case KEY_EV_DOUBLE: return "DOUBLE";
    case KEY_EV_LONG: return "LONG";
    default: return "NONE";
    }
}

static void expect(const char *name, const evlist_t *got, const key_event_t *want, int want_n)
{
    bool ok = (got->n == want_n);
    for (int i = 0; ok && i < want_n; i++) ok = (got->e[i] == want[i]);

    printf("%-28s ", name);
    if (ok) {
        printf("PASS\n");
        return;
    }
    g_fail++;
    printf("FAIL\n    got:");
    for (int i = 0; i < got->n; i++) printf(" %s", ename(got->e[i]));
    printf("\n    want:");
    for (int i = 0; i < want_n; i++) printf(" %s", ename(want[i]));
    printf("\n");
}

static void begin(void)
{
    T = 0;
    key_logic_reset(&K, 0);
}

int main(void)
{
    evlist_t got;

    /* 1. 点一下：100 ms 按下，然后放开 → 一个 SINGLE */
    begin();
    memset(&got, 0, sizeof(got));
    steps(true, 4, &got);
    steps(false, 20, &got);
    {
        const key_event_t want[] = {KEY_EV_SINGLE};
        expect("single tap", &got, want, 1);
    }

    /* 2. 双击：按下 100 ms、松开 50 ms、再按 100 ms → 一个 DOUBLE，没有 SINGLE */
    begin();
    memset(&got, 0, sizeof(got));
    steps(true, 4, &got);
    steps(false, 2, &got);
    steps(true, 4, &got);
    steps(false, 20, &got);
    {
        const key_event_t want[] = {KEY_EV_DOUBLE};
        expect("double tap", &got, want, 1);
    }

    /* 3. 长按 750 ms → LONG，松开不算单击 */
    begin();
    memset(&got, 0, sizeof(got));
    steps(true, 30, &got);
    steps(false, 20, &got);
    {
        const key_event_t want[] = {KEY_EV_LONG};
        expect("long press", &got, want, 1);
    }

    /* 4. 单个采样毛刺（25 ms）不该算按键 */
    begin();
    memset(&got, 0, sizeof(got));
    steps(true, 1, &got);
    steps(false, 20, &got);
    expect("glitch ignored", &got, NULL, 0);

    /* 5. 两次间隔很长的单击 → 两个 SINGLE */
    begin();
    memset(&got, 0, sizeof(got));
    steps(true, 4, &got);
    steps(false, 20, &got);
    steps(true, 4, &got);
    steps(false, 20, &got);
    {
        const key_event_t want[] = {KEY_EV_SINGLE, KEY_EV_SINGLE};
        expect("two separate taps", &got, want, 2);
    }

    /* 6. 35 ms 的快速点按也要能认出来（人类手速下限附近） */
    begin();
    memset(&got, 0, sizeof(got));
    steps(true, 2, &got);   /* 50 ms 按住 */
    steps(false, 20, &got);
    {
        const key_event_t want[] = {KEY_EV_SINGLE};
        expect("fast tap (50ms hold)", &got, want, 1);
    }

    printf(g_fail ? "\n%d FAILED\n" : "\nALL PASS\n", g_fail);
    return g_fail ? 1 : 0;
}
