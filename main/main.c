/*
 * s3_clicker — M5Stack StickS3 上的响片/拉力计界面固件
 *
 * 操作逻辑：
 *   开始页（竖屏）：两个按钮 Start / Calibration
 *     KEY1 短按 = 确定（进入当前高亮的按钮）
 *     KEY2 短按 = 移动焦点
 *     KEY1 双击 = 退出（在子页面里回到开始页）
 *   进入 Start（横屏 240x135）：实时显示 HX711 数据（大数字 + 力度条）
 *     KEY2 双击 = 循环横屏的两种方向（存进 NVS，掉电记住）
 *   进入 Calibration（横屏）：占位页，内容待做
 *
 * 硬件：
 *   LCD  ST7789P3 135x240  MOSI=39 SCK=40 DC=45 CS=41 RST=21 BL=38
 *   HX711 DAT=G10 CLK=G9   Grove 5V 由 PMIC 0x06 bit3 打开，等 500 ms
 *   KEY1=G11 KEY2=G12      按下为低
 */
#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs_flash.h"

#include "board.h"
#include "audio.h"
#include "calibration.h"
#include "imu.h"
#include "hx711.h"
#include "input.h"
#include "lcd.h"
#include "power.h"
#include "screen.h"
#include "shot.h"
#include "shotlog.h"
#include "trace.h"
#include "ble.h"
#include "rclock.h"

static const char *TAG = "app";

#define LOOP_MS 25        /* 40 Hz：按键采样 25 ms 一次 */
#define START_DRAW_EVERY 2 /* 横屏页 20 fps，够看又不浪费 SPI */

typedef enum {
    SCR_MENU = 0,
    SCR_START,
    SCR_CALIB,
    SCR_SETUP,
} screen_id_t;

static screen_id_t s_screen = SCR_MENU;
static int s_focus;              /* 0 = Start, 1 = Calib, 2 = Setup */
static int s_setup_focus;        /* Setup 页里 0 = 亮度, 1 = 音量 */
static int s_bl_pct = 100;
static int s_vol_pct = 90;
static int s_off_sec = 15;   /* 自动熄屏：0=关，15/30/60 秒 */

static hx_view_t s_view;
static int64_t s_last_prompt_ms;
static int64_t s_last_active;      /* 最后一次“有动作”的时刻 */
static bool    s_screen_off;       /* 当前是否熄屏省电 */
static int32_t s_prev_delta;
static int32_t s_zero_track;   /* 静息基准（跟踪 raw 最小值） */
static int s_idle_cnt;
static volatile float s_imu_tilt;
static volatile bool  s_imu_face_down;
static volatile float s_imu_z;            /* az/n: +1 = screen faces down */   /* screen faces down, within 15 deg of horizontal */
static volatile float s_imu_ax, s_imu_ay, s_imu_az;   /* latest accel (negated axes) for rotation wake */
static float s_sleep_gx, s_sleep_gy, s_sleep_gz;
static bool  s_sleep_g_valid;
static bool     s_pickup_armed;   /* after a shot, waiting to play pick-arrows */
static int64_t  s_pickup_t0;      /* when the face-down condition started */
static bool     s_pickup_voice_pending;
static bool     s_pickup_voice_seen;
static int64_t  s_pickup_voice_t0;
static bool s_beep_fired;   /* 这一箭是否已经响过滴滴 */
static bool s_paused;       /* Start 页暂停中 */
static bool s_auto_fix = true;   /* Start 页自动修正 */
static bool s_glide = true;      /* 滑音开关 */
static bool s_learn = false;
static int  s_release_cue = AUDIO_CUE_BEEP;
static bool s_pbar = true;   /* Start page progress bar */
static bool s_pickup_on = true;   /* 'go pick arrows' voice enable */  /* release cue selection */     /* 每箭在线修正标定 */
static int  s_theme = AUDIO_THEME_DEFAULT;
static bool s_color_test;        /* 颜色测试页 */
static int  s_shot_cnt;           /* 本会话撒放次数 */
static int  s_beep_cnt;           /* beep count this session */
static int  s_clk_min = -1;      /* last drawn minute (menu clock refresh) */
static bool    s_boot_audio;      /* one-off boot welcome keeps audio alive */
static int64_t s_boot_audio_t0;
static bool    s_boot_audio_seen;
static bool    s_hx_ok;
static int     s_retare_n;
static int64_t s_retare_sum;
static int32_t s_scale = HX_SCALE_DEFAULT;

#if DEMO_AUTO_NAV
/* 自测脚本：时间(ms) → 注入的按键事件 */
static const struct {
    int64_t  t_ms;
    uint32_t ev;
    const char *name;
} k_demo[] = {
    {2500, EV_K2_SINGLE, "focus calib"},
    {3000, EV_K1_SINGLE, "enter calib"},
    {3500, EV_K1_SINGLE, "shot1 start"},
    {6500, EV_K1_SINGLE, "shot1 stop"},
    {7000, EV_K1_SINGLE, "shot2 start"},
    {10000, EV_K1_SINGLE, "shot2 stop"},
    {10500, EV_K1_SINGLE, "shot3 start"},
    {13500, EV_K1_SINGLE, "shot3 stop"},
    {15000, EV_K1_DOUBLE, "back to menu"},
    {16000, EV_K2_SINGLE, "focus start"},
    {16500, EV_K1_SINGLE, "enter start"},
};
#define DEMO_N ((int)(sizeof(k_demo) / sizeof(k_demo[0])))
#endif


/* ---------------- UI 设置持久化 ---------------- */

static void ui_load(void)
{
    nvs_handle_t h;
    uint8_t bl = 100, vol = 90, tmo = 15, afix = 1, glide = 1, learn = 0;
    uint8_t rcue = AUDIO_CUE_BEEP;
    uint8_t pbar = 1;
    uint8_t pick = 1;
    uint8_t theme = 0;
    if (nvs_open("ui", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "bl", &bl);
        nvs_get_u8(h, "vol", &vol);
        nvs_get_u8(h, "tmo", &tmo);
        nvs_get_u8(h, "afix", &afix);
        nvs_get_u8(h, "glide", &glide);
        nvs_get_u8(h, "learn", &learn);
        nvs_get_u8(h, "rcue", &rcue);
        nvs_get_u8(h, "pbar", &pbar);
        nvs_get_u8(h, "pick", &pick);
        nvs_get_u8(h, "theme", &theme);
        nvs_close(h);
    }
    s_bl_pct = (bl >= 20 && bl <= 100) ? bl : 100;
    s_vol_pct = (vol >= 20 && vol <= 100) ? vol : 90;
    s_off_sec = (tmo == 0 || tmo == 15 || tmo == 30 || tmo == 60) ? tmo : 15;
    s_auto_fix = (afix != 0);
    s_glide = (glide != 0);
    s_learn = (learn != 0);
    s_release_cue = (rcue < AUDIO_CUE_COUNT) ? (int)rcue : AUDIO_CUE_BEEP;
    s_pbar = (pbar != 0);
    s_pickup_on = (pick != 0);
    s_theme = (theme < AUDIO_THEME_COUNT) ? (int)theme : AUDIO_THEME_DEFAULT;
}

static void ui_save(void)
{
    nvs_handle_t h;
    if (nvs_open("ui", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "bl", (uint8_t)s_bl_pct);
    nvs_set_u8(h, "vol", (uint8_t)s_vol_pct);
    nvs_set_u8(h, "tmo", (uint8_t)s_off_sec);
    nvs_set_u8(h, "afix", s_auto_fix ? 1 : 0);
    nvs_set_u8(h, "glide", s_glide ? 1 : 0);
    nvs_set_u8(h, "learn", s_learn ? 1 : 0);
    nvs_set_u8(h, "rcue", (uint8_t)s_release_cue);
    nvs_set_u8(h, "pbar", s_pbar ? 1 : 0);
    nvs_set_u8(h, "pick", s_pickup_on ? 1 : 0);
    nvs_set_u8(h, "theme", (uint8_t)s_theme);
    nvs_commit(h);
    nvs_close(h);
}

static int next_pct(int pct)
{
    return (pct >= 100) ? 20 : pct + 20;
}

/* ---------------- IMU 采样任务（100 Hz） ---------------- */

static void imu_task(void *arg)
{
    (void)arg;
    while (1) {
        imu_sample_t s;
        if (imu_read(&s)) {
            int16_t a[3] = {s.ax, s.ay, s.az};
            int16_t g[3] = {s.gx, s.gy, s.gz};
            cal_imu_feed(a, g, esp_timer_get_time() / 1000);
            /* Learn 记录：IMU 全程采集；举弓时刻由 bow_up 打标（供分析切片） */
            if (trace_active()) {
                trace_imu(a, g, esp_timer_get_time() / 1000, shot_bow_up());
            }

            /* 倾角：设备 X 轴与重力方向的夹角（倒立安装时举弓 ≈ 180°→取 0°） */
            float ax = (float)s.ax, ay = (float)s.ay, az = (float)s.az;
            s_imu_ax = ax;
            s_imu_ay = ay;
            s_imu_az = az;
            float n = sqrtf(ax * ax + ay * ay + az * az);
            if (n > 1.0f) {
                float c = ax / n;
                if (c < 0) c = -c;               /* 正倒不管，只看与垂线夹角 */
                if (c > 1.0f) c = 1.0f;
                s_imu_tilt = acosf(c) * 57.29578f;
                /* screen normal = Z (negated): flat screen-up az=-1g, screen-down az=+1g */
                s_imu_z = az / n;
                s_imu_face_down = s_imu_z > 0.966f;
            }
        }
        /* 标定记录时 100 Hz，平时 25 Hz 省电 */
        int ms = (cal_get()->state == CAL_REC) ? 10 : 40;
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}


/* ---------------- HX711 去皮 ---------------- */

static bool hx_tare(int32_t *zero_out)
{
    int64_t sum = 0;
    int n = 0;
    for (int i = 0; i < 20 && n < 12; i++) {
        int32_t v;
        if (hx711_read(&v, 100)) {
            sum += v;
            n++;
        }
    }
    if (n < 4) return false;
    *zero_out = (int32_t)(sum / n);
    ESP_LOGI(TAG, "HX711 tare=%ld (%d samples)", (long)*zero_out, n);
    return true;
}

/* ---------------- autooff / audio state helpers ---------------- */

static bool gravity_norm(float *x, float *y, float *z)
{
    float ax = s_imu_ax, ay = s_imu_ay, az = s_imu_az;
    float n = sqrtf(ax * ax + ay * ay + az * az);
    if (n < 1000.0f) return false;
    *x = ax / n;
    *y = ay / n;
    *z = az / n;
    return true;
}

static bool imu_rotated_since_sleep(void)
{
    if (!s_sleep_g_valid) return false;
    float x, y, z;
    if (!gravity_norm(&x, &y, &z)) return false;
    float dot = x * s_sleep_gx + y * s_sleep_gy + z * s_sleep_gz;
    return dot < 0.8660254f;      /* angle > 30 deg */
}

static void enter_autooff(void)
{
    if (s_screen_off) return;
    ESP_LOGI(TAG, "autooff: enter");

    if (trace_active()) {
        trace_end(shot_progress_max(), s_beep_fired ? 1 : 0, (int)s_imu_tilt,
                  esp_timer_get_time() / 1000);
    }
    float x, y, z;
    if (gravity_norm(&x, &y, &z)) {
        s_sleep_gx = x;
        s_sleep_gy = y;
        s_sleep_gz = z;
        s_sleep_g_valid = true;
    } else {
        s_sleep_g_valid = false;
    }

    s_boot_audio = false;
    s_pickup_voice_pending = false;
    s_pickup_voice_seen = false;
    s_pickup_armed = false;
    s_pickup_t0 = 0;

    lcd_set_backlight(0);
    lcd_panel_on(false);
    s_idle_cnt = 0;
    s_screen_off = true;
    power_set_status_led(false);

    audio_deactivate();
    ble_suspend();
    hx711_power(false);
    ESP_LOGI(TAG, "autooff: HX711 power-down");
    s_hx_ok = false;
    s_retare_n = 0;
    s_retare_sum = 0;
    s_view.ok = false;
    s_view.raw = 0;
    s_view.delta = 0;
    s_view.zero = 0;
    s_view.peak = 0;
    s_zero_track = 0;
    s_prev_delta = 0;
    shot_reset();
}

static void leave_autooff(void)
{
    if (!s_screen_off) return;
    s_screen_off = false;
    s_idle_cnt = 0;
    lcd_panel_on(true);
    lcd_set_backlight(s_bl_pct);
    power_set_status_led(true);
    ble_resume();
    hx711_power(true);
    ESP_LOGI(TAG, "autooff: HX711 power-up");
    s_hx_ok = false;
    s_retare_n = 0;
    s_retare_sum = 0;
    s_view.ok = false;
    s_view.raw = 0;
    s_view.delta = 0;
    s_view.zero = 0;
    s_view.peak = 0;
    s_zero_track = 0;
    s_prev_delta = 0;
    s_sleep_g_valid = false;
    ESP_LOGI(TAG, "autooff: leave");
}

static void sync_audio_state(int64_t now)
{
    if (s_boot_audio) {
        if (audio_busy()) {
            s_boot_audio_seen = true;
        } else if (s_boot_audio_seen || now - s_boot_audio_t0 > 3000000) {
            s_boot_audio = false;
        }
    }
    bool want = (s_screen == SCR_START && !s_paused && !s_screen_off) || s_boot_audio;
    if (want) {
        if (!audio_is_active()) audio_activate();
    } else if (audio_is_active()) {
        audio_deactivate();
    }
}

/* ---------------- 主程序 ---------------- */

void app_main(void)
{
    /* 二进制帧不能被 LF→CRLF 翻译：关掉 USB-Serial-JTAG 的换行转换 */
    usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF);
    usb_serial_jtag_vfs_set_rx_line_endings(ESP_LINE_ENDINGS_LF);

    printf("\n");
    ESP_LOGI(TAG, "=== s3_clicker : StickS3 ===");

    esp_err_t nerr = nvs_flash_init();
    if (nerr == ESP_ERR_NVS_NO_FREE_PAGES || nerr == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nerr = nvs_flash_init();
    }
    if (nerr != ESP_OK) ESP_LOGW(TAG, "NVS init failed: %s", esp_err_to_name(nerr));

    cal_init();
    shotlog_init();
    trace_init();
    rclock_init();
    ble_init();   /* BLE: 手机直读标定/曲线 */   /* 读上次保存的标定值 */

    /* I2C：只有 PMIC 在这条总线上（G47/G48） */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        ESP_LOGE(TAG, "i2c bus init failed");
        bus = NULL;
    }

    /* 电源：Grove 5V + L3B，内部等 500 ms */
    bool pwr_ok = bus ? power_init(bus) : false;
    if (!pwr_ok) ESP_LOGW(TAG, "PMIC init incomplete: Grove 5V / L3B may be off");
    power_set_status_led(true);       /* screen is on at boot */

    bool lcd_ok = lcd_init();
    if (!lcd_ok) ESP_LOGE(TAG, "LCD init failed (headless mode)");

#if LCD_BOOT_SPLASH
    /* 红 → 绿 → 蓝 各 0.25 s：既是开机动画，也是“屏真的初始化成功”的指示灯 */
    if (lcd_ok) lcd_boot_splash();
#endif

#if LCD_BOOT_SWEEP
    /*
     * 频率扫描：20 MHz 纯红 → 26 MHz 纯绿 → 40 MHz 纯蓝。
     * 哪张是均匀的纯色，就说明那个频率能跑；剩下的雪花就是频率/走线问题。
     */
    if (lcd_ok) {
        static const struct {
            int mhz;
            uint16_t color;
            const char *name;
        } sweep[] = {
            {20, 0xF800, "solid RED   @ 20 MHz"},
            {26, 0x07E0, "solid GREEN @ 26 MHz"},
            {40, 0x001F, "solid BLUE  @ 40 MHz"},
        };
        for (int i = 0; i < (int)(sizeof(sweep) / sizeof(sweep[0])); i++) {
            if (!lcd_reinit(sweep[i].mhz)) {
                ESP_LOGE(TAG, "SWEEP: reinit %d MHz failed", sweep[i].mhz);
                continue;
            }
            ESP_LOGI(TAG, "SWEEP: %s", sweep[i].name);
            lcd_clear(sweep[i].color);
            lcd_flush();
            vTaskDelay(pdMS_TO_TICKS(1500));
        }
        /* 回到默认时钟继续 */
        if (!lcd_reinit(LCD_SPI_MHZ)) ESP_LOGE(TAG, "reinit default clock failed");
    }
#endif

#if LCD_BOOT_SWEEP
    if (lcd_ok) lcd_bench();   /* 先量几种分条粒度的耗时 */
#endif

#if LCD_BOOT_TEST
    /* 开机 1.5 s 硬件自检图：彩条 + 1 px 棋盘 + 文字。
       彩条干净说明 SPI/DMA/窗口都正常；棋盘有噪点说明数据链有问题。 */
    if (lcd_ok) {
        ESP_LOGI(TAG, "LCD TEST: portrait 135x240");
        lcd_test_pattern();
        vTaskDelay(pdMS_TO_TICKS(1200));
        ESP_LOGI(TAG, "LCD TEST: landscape 240x135 (rot=%d)", lcd_land_rot());
        lcd_set_landscape(true);
        lcd_test_pattern();
        vTaskDelay(pdMS_TO_TICKS(1200));
        lcd_set_landscape(false);
    }
#endif

    hx711_begin(PIN_HX_DT, PIN_HX_SCK);
    input_init();

    /* BMI270：标定记录需要 100 Hz 六轴，单独开一个采样任务 */
    ESP_LOGI(TAG, "CPU fixed at 80 MHz (no DFS)");

    ui_load();
    ESP_LOGI(TAG, "AutoOff=%d s, brightness=%d%%, volume=%d%%", s_off_sec, s_bl_pct, s_vol_pct);
    shot_set_auto_fix(s_auto_fix);
    shot_set_learn(s_learn);
    audio_set_glide(s_glide);
    audio_set_release_cue(s_release_cue);
    audio_set_theme(s_theme);
    if (lcd_ok) lcd_set_backlight(s_bl_pct);

    /* 先把开机画面画出来：欢迎语音要播 2~3 秒，别让屏幕黑着 */
    if (lcd_ok) screen_splash();   /* 应用保存的亮度 */
    bool audio_ok = audio_init(bus);
    if (!audio_ok) ESP_LOGW(TAG, "ES8311 init failed, no sound");
    audio_set_volume(s_vol_pct);

    bool imu_ok = bus ? imu_init(bus) : false;
    if (imu_ok) {
        BaseType_t rc = xTaskCreate(imu_task, "imu", 4096, NULL, 4, NULL);
        ESP_LOGI(TAG, "boot: imu task create rc=%d", (int)rc);
    } else {
        ESP_LOGW(TAG, "BMI270 init failed, IMU not recorded");
    }

#if AUDIO_BOOT_TEST
if (audio_ok) {
    s_boot_audio = true;
    s_boot_audio_t0 = esp_timer_get_time();
    s_boot_audio_seen = false;
    audio_diag_boot();   /* one-off welcome; audio is otherwise Start-only */
}
#endif
    /* 有记录且插着 USB（说明有人在读），或者开机按住 KEY1，就把记录发出去 */
    /* 只在开机时按住 KEY1 才导标定：插着 USB 就导会让启动日志被二进制刷满 */
    if (cal_record_count() > 0 && gpio_get_level(PIN_KEY1) == 0) {
        ESP_LOGI(TAG, "dumping %d calibration records (binary frames)", cal_record_count());
        cal_dump_bin();
    }

    memset(&s_view, 0, sizeof(s_view));
    s_view.scale = s_scale;
    s_view.zero = 0;

    /* 不再开机阻塞等 HX711：插上后主循环会自动去皮（retare 逻辑），真正随插随用 */
    ESP_LOGI(TAG, "HX711: no boot wait, auto-tare when data arrives");

    int s_bat_mv = -1;
    /* 开机先读一次电池，别让菜单前几秒显示 "--" */
    {
        int mv_bat = -1, mv_vin = -1, mv_5v = -1;
        if (bus) power_read_rails(&mv_bat, &mv_vin, &mv_5v);
        s_bat_mv = mv_bat;
        power_set_usb_state(mv_vin > 4300);
        ESP_LOGI(TAG, "battery %d mV (%d%%)", mv_bat, power_batt_percent(mv_bat));
    }

    bool dirty = true;
    s_last_active = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    int64_t now = esp_timer_get_time();
    int64_t fps_t0 = now, menu_t0 = now, bat_t0 = now, cal_t0 = now;
    uint32_t sps_count = 0;
    uint32_t s_tick = 0;
    while (1) {
        now = esp_timer_get_time();
        s_tick++;
        uint32_t ev = input_poll();

#if DEMO_AUTO_NAV
        static int demo_i = 0;
        static int64_t demo_t0 = 0;
        if (!demo_t0) demo_t0 = now;
        while (demo_i < DEMO_N && (now - demo_t0) / 1000 >= k_demo[demo_i].t_ms) {
            ESP_LOGI(TAG, "DEMO: %s", k_demo[demo_i].name);
            ev |= k_demo[demo_i].ev;
            demo_i++;
            break;   /* 每轮最多注入一个 */
        }
#endif

        /* ---- 按键 ---- */
        /* screen off: first key only wakes; IMU rotation >30 deg also wakes. */
        if (s_screen_off) {
            bool wake = false;
            const char *reason = "";
            if (ev != 0) {
                ev = 0;
                wake = true;
                reason = "key";
            } else if (imu_rotated_since_sleep()) {
                wake = true;
                reason = "imu>30";
            }
            if (wake) {
                ESP_LOGI(TAG, "autooff wake: %s", reason);
                leave_autooff();
                dirty = true;
            } else {
                goto loop_delay;
            }
        }

        if (ev & EV_K1_DOUBLE) {
            if (s_screen == SCR_CALIB && cal_shots_done() >= 2 &&
                cal_get()->state != CAL_ALL_DONE) {
                ESP_LOGI(TAG, "double K1 in calib -> finish early (%d shots)", cal_shots_done());
                cal_finish();
            }
            if (s_screen != SCR_MENU) {
                ESP_LOGI(TAG, "double K1 -> back to menu");
                s_screen = SCR_MENU;
                if (shot_active()) shot_reset();
                audio_stop();
                dirty = true;
            }
        } else if (ev & EV_K1_SINGLE) {
            if (s_screen == SCR_MENU) {
                if (s_focus == 0) s_screen = SCR_START;
                else if (s_focus == 1) s_screen = SCR_CALIB;
                else s_screen = SCR_SETUP;
                ESP_LOGI(TAG, "enter %s", s_screen == SCR_START ? "start" :
                                        (s_screen == SCR_CALIB ? "calib" : "setup"));
                if (s_screen == SCR_CALIB) cal_begin_confirm();
                if (s_screen == SCR_START) { shot_reset(); audio_stop(); s_paused = false; }
                if (s_screen == SCR_SETUP) s_setup_focus = 0;
                dirty = true;
            } else if (s_screen == SCR_SETUP) {
                /* K1：把当前选中项按 20→40→60→80→100→20 循环 */
                if (s_setup_focus == 0) {
                    s_bl_pct = next_pct(s_bl_pct);
                    lcd_set_backlight(s_bl_pct);
                } else if (s_setup_focus == 1) {
                    s_vol_pct = next_pct(s_vol_pct);
                    audio_set_volume(s_vol_pct);
                } else if (s_setup_focus == 2) {
                    /* 15 -> 30 -> 60 -> 关 -> 15 */
                    s_off_sec = (s_off_sec == 15) ? 30 : (s_off_sec == 30) ? 60 : (s_off_sec == 60) ? 0 : 15;
                    s_idle_cnt = 0;                 /* 改完重新计时 */
                    if (s_screen_off) { leave_autooff(); dirty = true; }
                } else if (s_setup_focus == 3) {
                    s_auto_fix = !s_auto_fix;
                    shot_set_auto_fix(s_auto_fix);
                } else if (s_setup_focus == 4) {
                    s_glide = !s_glide;
                    audio_set_glide(s_glide);     /* 只静音滑音层，棘轮继续 */
                } else if (s_setup_focus == 5) {
                    s_learn = !s_learn;
                    shot_set_learn(s_learn);
                } else if (s_setup_focus == 6) {
                    s_release_cue = (s_release_cue + 1) % AUDIO_CUE_COUNT;
                    audio_set_release_cue(s_release_cue);
                } else if (s_setup_focus == 7) {
                    s_pbar = !s_pbar;
                    ESP_LOGI(TAG, "progress bar %s", s_pbar ? "ON" : "OFF");
                } else if (s_setup_focus == 8) {
                    s_pickup_on = !s_pickup_on;
                    ESP_LOGI(TAG, "pickup voice %s", s_pickup_on ? "ON" : "OFF");
                } else {
                    s_theme = (s_theme + 1) % AUDIO_THEME_COUNT;
                    audio_set_theme(s_theme);
                    ESP_LOGI(TAG, "theme %d", s_theme);
                }
                ui_save();
                ESP_LOGI(TAG, "setup: brightness=%d%% volume=%d%%", s_bl_pct, s_vol_pct);
                dirty = true;
            } else if (s_screen == SCR_CALIB) {
                cal_k1();
                dirty = true;
            } else if (s_screen == SCR_START) {
                s_paused = !s_paused;
                if (s_paused) {
                    audio_stop();
                    shot_reset();
                    s_pickup_armed = false;
                    s_pickup_t0 = 0;
                    ESP_LOGI(TAG, "paused");
                } else {
                    shot_reset();
                    ESP_LOGI(TAG, "resumed");
                }
                dirty = true;
            }
        }

        if (ev & EV_K1_LONG) {
            if (s_screen == SCR_MENU) {
                /* 菜单长按 KEY1：把 flash 里的三次曲线打到串口，方便 PC 端随时重新读 */
                ESP_LOGI(TAG, "manual dump of calibration curves");
                cal_dump_bin();
                ESP_LOGI(TAG, "dumping %lu shot records", (unsigned long)shotlog_count());
                shotlog_dump();
                dirty = true;
            }
        }

        if (ev & EV_K2_SINGLE) {
            if (s_screen == SCR_MENU) {
                s_focus = (s_focus + 1) % 3;
                ESP_LOGI(TAG, "focus %d", s_focus);
                dirty = true;
            } else if (s_screen == SCR_CALIB) {
                /* 确认页按 K2 = 取消，回菜单 */
                if (cal_get()->state == CAL_CONFIRM) {
                    s_screen = SCR_MENU;
                    dirty = true;
                    ESP_LOGI(TAG, "calibration cancelled");
                }
            } else if (s_screen == SCR_SETUP) {
                s_setup_focus = (s_setup_focus + 1) % 10;
                ESP_LOGI(TAG, "setup focus %d", s_setup_focus);
                dirty = true;
            }
        }
        if (ev & EV_K2_LONG) {
            if (s_screen == SCR_MENU) {
                s_color_test = !s_color_test;
                ESP_LOGI(TAG, "color test %d", (int)s_color_test);
                dirty = true;
            }
        }
        if (ev & EV_K2_DOUBLE) {
            if (s_screen == SCR_START) {
                int rot = lcd_land_rot() ? 0 : 1;
                lcd_set_land_rot(rot);
                ESP_LOGI(TAG, "landscape rot -> %d (saved)", rot);
                dirty = true;
            }
        }
        /* boot welcome once, then codec+amp only while Start is active */
        {
            bool boot_was = s_boot_audio;
            sync_audio_state(now);
            if (boot_was && !s_boot_audio) {
                dirty = true;
                ESP_LOGI(TAG, "boot audio finished -> show home screen");
            }
        }

        /* HX711 诊断：连续 2 秒没有采样就报 DAT 电平 */
        {
            static int64_t t_last_sample, t_diag;
            static int32_t last_raw;
            if (s_view.raw != last_raw) { last_raw = s_view.raw; t_last_sample = now; }
        if (!s_hx_ok && now - t_diag > 2000000) {
                t_diag = now;
                ESP_LOGI(TAG, "hx711: no data, DAT=%d SCK=%d",
                         gpio_get_level(PIN_HX_DT), gpio_get_level(PIN_HX_SCK));
            }
        }

        /* ---- HX711（10 SPS，非阻塞）---- */
        int32_t raw;
        if (hx711_try_read(&raw)) {
            s_view.raw = raw;
            sps_count++;
            if (!s_hx_ok) {
                /* 取前 12 个样本里的最小值当静息基准（比平均更抗“搭着箭开机”） */
                if (s_retare_n == 0 || raw < s_retare_sum) s_retare_sum = raw;
                if (++s_retare_n >= 12) {
                    s_view.zero = (int32_t)s_retare_sum;
                    s_zero_track = (int32_t)s_retare_sum;
                    s_hx_ok = true;
                    s_view.ok = true;
                    s_retare_n = 0;
                    s_retare_sum = 0;
                    ESP_LOGI(TAG, "HX711 up, rest baseline=%ld", (long)s_view.zero);
                    dirty = true;
                }
            } else {
                /* 静息基准跟住 raw 的最小值，并极缓慢上浮以补偿温漂/机械漂移 */
                if (raw < s_zero_track) {
                    s_zero_track = raw;
                } else {
                    s_zero_track += (raw - s_zero_track) / 2048;
                }
                s_view.zero = s_zero_track;
                s_view.delta = raw - s_zero_track;
                {
                    static int64_t t_dbg;
                    if (now - t_dbg > 500000) {
                        t_dbg = now;
                        ESP_LOGI("hx", "raw=%ld zero=%ld delta=%ld",
                                 (long)raw, (long)s_view.zero, (long)s_view.delta);
                    }
                }
                if (s_view.delta > s_view.peak) s_view.peak = s_view.delta;
                if (-s_view.delta > s_view.peak) s_view.peak = -s_view.delta;
                if (!s_paused) cal_feed(s_view.delta, now / 1000);

                if (s_screen == SCR_START && !s_paused && s_hx_ok) {
                    if (s_learn) trace_add(s_view.delta, now / 1000);
                    uint32_t sev = shot_feed(s_view.delta, now / 1000, cal_span(), (int)s_imu_tilt);
                    if (sev & SHOT_EV_NOCK)    audio_play_nock();
                    /* 百分比改成连续滑音：音高跟着进度走，越接近 100% 越高 */
                    if ((sev & (SHOT_EV_GLIDE | SHOT_EV_CONTACT)) && shot_bow_up()) audio_tone_begin();
                    if (s_learn && (sev & SHOT_EV_CONTACT) && !trace_active())
                        trace_begin(now / 1000, cal_span(), shot_nock_level(), shot_bow_up());
                    if (shot_state() == SHOT_FILL && shot_bow_up()) audio_tone_progress(shot_progress());
                    if (sev & SHOT_EV_RELAX) audio_play_relax();

                    /* 一次举弓只响一次：到 90%（或以上）触发；响片回弹也触发（若还没响过） */
                    if (shot_state() == SHOT_IDLE) s_beep_fired = false;
                    uint32_t beep_ev = sev & SHOT_EV_DONE;   /* 只在响片回弹时响滴滴 */
                    if (beep_ev && !s_beep_fired) {
                        s_beep_fired = true;
                        s_beep_cnt++;
                        audio_tone_end();
                        audio_play_release_cue();
                s_pickup_armed = s_pickup_on;
                s_pickup_t0 = 0;
                        ESP_LOGI(TAG, "beeps: ev=0x%x pct=%d", (unsigned)beep_ev, shot_progress());
                    }
                    if (sev & SHOT_EV_DONE) {
                        s_shot_cnt++;
                        audio_tone_end();
                        shot_rec_t r;
                        memset(&r, 0, sizeof(r));
                        r.seq    = shotlog_count() + 1;
                        r.t_ms   = (uint32_t)(now / 1000);
                        r.nock   = shot_nock_level();
                        r.peak   = shot_peak();
                        r.rel    = s_view.delta;
                        r.e_level = shot_e_level();
                        r.pct_rel = (int16_t)shot_progress();
                        r.pct_max = (int16_t)shot_progress_max();
                        {
                            int64_t dur = now / 1000 - shot_bow_start_ms();
                            if (dur < 0) dur = 0;
                            if (dur > 65535) dur = 65535;
                            r.dur_ms = (uint16_t)dur;
                        }
                        r.u_level = shot_hold_tilt();   /* 该字段现在存的是保持阶段倾角 */
                        r.rest    = shot_nock_level();
                        r.span_used = cal_span();
                        r.tip_level = shot_e_level();
                        r.tilt    = (int16_t)s_imu_tilt;
                        r.beeps   = s_beep_fired ? 1 : 0;
                        shotlog_append(&r);
                        if (trace_active())
                            trace_end(r.pct_max, s_beep_fired ? 1 : 0, (int)s_imu_tilt, now / 1000);
                        ESP_LOGI(TAG, "released at %d%% (max %d%%), shot logged #%lu",
                                 shot_progress(), shot_progress_max(), (unsigned long)r.seq);
                    }
                    dirty = true;
                }
            }

            /* 每个样本一行：PC 端实时窗口用（10 Hz） */
            {
                static bool last_fd;
                if (s_imu_face_down != last_fd) {
                    last_fd = s_imu_face_down;
                    ESP_LOGI(TAG, "face_down=%d z=%.2f (screen facing %s)",
                             (int)s_imu_face_down, (double)s_imu_z,
                             s_imu_face_down ? "DOWN" : "UP/other");
                }
            }

            /* ---- play pickup voice: after release cue, screen-down for 2 s ---- */
            if (s_screen == SCR_START && !s_paused && s_pickup_armed && s_pickup_on) {
                if (!audio_busy() && s_imu_face_down) {
                    if (s_pickup_t0 == 0) {
                        s_pickup_t0 = now;
                    } else if (now - s_pickup_t0 > 1500000) {   /* face-down hold: 1.5 s */
                        ESP_LOGI(TAG, "bow on stand -> play pickup voice");
                        audio_play_pickup();
                        s_pickup_armed = false;
                        s_pickup_t0 = 0;
                        s_pickup_voice_pending = true;
                        s_pickup_voice_seen = false;
                        s_pickup_voice_t0 = now;
                    }
                } else {
                    s_pickup_t0 = 0;
                }
            } else {
                s_pickup_t0 = 0;
            }

            printf("CSV,%lld,%d,%ld,%ld,%ld,%ld,%lu,page=%d,bat=%d,pct=%d\n", (long long)(now / 1000),
                   s_view.ok ? 1 : 0, (long)s_view.raw, (long)s_view.delta, (long)s_view.peak,
                   (long)s_view.zero, (unsigned long)s_view.sps, (int)s_screen, s_bat_mv,
                   power_batt_percent(s_bat_mv));
        }

        /* pickup voice finished -> autooff (only when AutoOff is enabled, still face-down on Start) */
        if (s_pickup_voice_pending) {
            if (audio_busy()) {
                s_pickup_voice_seen = true;
            } else if (s_pickup_voice_seen || now - s_pickup_voice_t0 > 3000000) {
                s_pickup_voice_pending = false;
                if (s_off_sec > 0 && s_screen == SCR_START && !s_paused &&
                    !s_screen_off && s_imu_face_down) {
                    ESP_LOGI(TAG, "pickup voice done -> autooff");
                    enter_autooff();
                    goto loop_delay;
                }
            }
        }

        /* ---- 1 Hz 采样率 + 电池电压 ---- */
        if (now - fps_t0 >= 1000000) {
            s_view.sps = sps_count;
            /* 每 10 秒打一次实测采样率，确认硬件是 10 还是 80 SPS */
            {
                static int64_t sps_log_t;
                if (now - sps_log_t >= 10000000) {
                    sps_log_t = now;
                    ESP_LOGI(TAG, "hx711 sps=%lu", (unsigned long)sps_count);
                }
            }
            sps_count = 0;
            fps_t0 = now;
        }
        /* 电池 5 秒读一次就够（电压变化很慢） */
        if (now - bat_t0 >= 5000000) {
            int mv_bat = -1, mv_vin = -1, mv_5v = -1;
            if (bus) power_read_rails(&mv_bat, &mv_vin, &mv_5v);
            s_bat_mv = mv_bat;
            power_set_usb_state(mv_vin > 4300);

            /* 充电诊断：每 60 秒一行（usb/vin 用来判断是否真的在充） */
            {
                static int64_t chg_t0;
                if (now - chg_t0 >= 60000000) {
                    chg_t0 = now;
                    ESP_LOGI(TAG, "chg: bat=%d mV vin=%d mV 5v=%d mV usb=%d pct=%d",
                             mv_bat, mv_vin, mv_5v, (int)power_usb_present(),
                             power_batt_percent(mv_bat));
                }
            }   /* >4.3V 认为插着 USB */
            bat_t0 = now;
        }

        cal_tick(now / 1000);

        /* CSV 已经改成“每个样本一行”，见上面 HX711 分支 */

        /* ---- 空闲熄屏（省电）：用循环计数 ---- */
        if (ev != 0) s_idle_cnt = 0;
        if (s_screen == SCR_START && shot_bow_up()) s_idle_cnt = 0;
        if (s_view.ok) {
            int32_t d = s_view.delta - s_prev_delta;
            if (d < 0) d = -d;
            if (cal_span() > 0 && d > cal_span() / 20) s_idle_cnt = 0;
        }
        s_prev_delta = s_view.delta;
        s_idle_cnt++;
        if (s_off_sec > 0 && s_idle_cnt * LOOP_MS > s_off_sec * 1000 &&
            cal_get()->state != CAL_REC) {
            ESP_LOGI(TAG, "idle: autooff after %d ms", s_idle_cnt * LOOP_MS);
            enter_autooff();
        }

        /* ---- 画屏（开机欢迎语播放/排空期间保留 splash）---- */
        if (lcd_ok && !s_screen_off && !s_boot_audio) {
            int pct = power_batt_percent(s_bat_mv);
            switch (s_screen) {
            case SCR_START:
                if (s_paused) {
                    /* 暂停：只画一次 PAUSED 画面，之后完全冻结（读数也不刷新） */
                    if (dirty) {
                        screen_start(&s_view, pct, s_pbar ? shot_progress() : 0, (int)shot_state(),
                                     (int)s_imu_tilt, shot_bow_up(), true, s_shot_cnt, s_beep_cnt);
                        dirty = false;
                    }
                    break;
                }
                /* 菜单顶栏显示时间：分钟变了就标脏重绘 */
    {
        char hhmm[8];
        rclock_hhmm(hhmm, sizeof(hhmm));
        int m = (hhmm[3] - '0') * 10 + (hhmm[4] - '0');
        if (m != s_clk_min) { s_clk_min = m; dirty = true; }
    }
    if ((s_tick % START_DRAW_EVERY) == 0) screen_start(&s_view, pct, s_pbar ? shot_progress() : 0, (int)shot_state(), (int)s_imu_tilt, shot_bow_up(), s_paused, s_shot_cnt, s_beep_cnt);
                break;
            case SCR_CALIB:
                /* 记录中 10 Hz 刷新，其它状态按需 */
                if (dirty || now - cal_t0 > 100000) {
                    screen_calib(cal_get(), pct);
                    dirty = false;
                    cal_t0 = now;
                }
                break;
            case SCR_SETUP:
                if (dirty || now - menu_t0 > 500000) {
                    screen_setup(s_setup_focus, s_bl_pct, s_vol_pct, s_off_sec, s_auto_fix, s_glide, s_learn, s_release_cue, s_pbar, s_pickup_on, s_theme, pct);
                    dirty = false;
                    menu_t0 = now;
                }
                break;
            default:
                if (s_color_test) {
                    if (dirty) {
                        screen_color_test();
                        dirty = false;
                        menu_t0 = now;
                    }
                    break;
                }
                if (dirty || now - menu_t0 > 500000) {
                    screen_menu(&s_view, s_focus, pct);
                    dirty = false;
                    menu_t0 = now;
                }
                break;
            }
        } else {
            dirty = false;
        }

loop_delay:
        /* 记录期间跑到 100 Hz，让 HX711 的读取延迟 ≤10 ms，便于和 IMU 对齐 */
        int period_ms = (!s_screen_off && cal_get()->state == CAL_REC) ? 10 : LOOP_MS;
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(period_ms));
    }
}
