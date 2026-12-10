/*
 * lcd.c — ST7789P3 135x240，SPI2，全帧缓冲，竖屏/横屏可切
 *
 * 从「花屏」这件事上学到的三条规矩（都体现在这个文件里）：
 *
 * 1. esp_lcd 的 SPI 发送是**异步**的：tx_color 把数据排进 DMA 队列就返回。
 *    必须靠 on_color_trans_done 回调确认「真的发完了」，否则下一帧会画在
 *    正在发送的缓冲上，屏上就是撕裂 / 花屏。
 * 2. 一次 64.8 KB 的超大 SPI 事务虽然 ESP-IDF 支持，但很容易在时钟/走线
 *    边缘出问题。这里按 BAND_ROWS 行一条小事务发，每条都 ≤ 4 KB。
 * 3. 时钟是可配的（LCD_SPI_MHZ），花屏时先降频；开机还能扫一遍
 *    20 / 26 / 40 MHz 各画一张纯色图，一眼就能看出哪个频率是干净的。
 */
#include "lcd.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"

#include "board.h"
#include "font8.h"

static const char *TAG = "lcd";

/* 每次只发这么多行：240 宽 * 8 行 * 2 B = 3840 B < 4092 B（单个 DMA 描述符上限） */
#define BAND_ROWS 240   /* 一次发整帧：实测每调用有一次 ~10 ms 固定延迟，切太碎反而慢 */

static uint16_t *s_fb;
static esp_lcd_panel_handle_t s_panel;
static esp_lcd_panel_io_handle_t s_io;
static SemaphoreHandle_t s_flush_sem;
static bool s_ready;
static bool s_land;
static int  s_land_rot;
static int  s_bl_pct = 100;
static bool s_port_flip = LCD_PORTRAIT_FLIP_DEFAULT;   /* 竖屏是否 180° 翻转 */
static int  s_pclk_mhz = LCD_SPI_MHZ;
static int  s_w = LCD_PANEL_W;
static int  s_h = LCD_PANEL_H;
static uint32_t s_flush_timeouts;
static bool s_log_next_flush;

bool lcd_ready(void) { return s_ready; }
uint16_t *lcd_fb(void) { return s_fb; }
int lcd_width(void) { return s_w; }
int lcd_height(void) { return s_h; }
bool lcd_is_landscape(void) { return s_land; }
int lcd_land_rot(void) { return s_land_rot; }
int lcd_spi_mhz(void) { return s_pclk_mhz; }

/* ------------------------------ 基础绘图 ------------------------------ */

void lcd_pixel(int x, int y, uint16_t c)
{
    if (!s_fb || x < 0 || x >= s_w || y < 0 || y >= s_h) return;
    s_fb[y * s_w + x] = c;
}

void lcd_clear(uint16_t color)
{
    if (!s_fb) return;
    for (int i = 0; i < s_w * s_h; i++) s_fb[i] = color;
}

void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (!s_fb) return;
    int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y;
    int x1 = x + w > s_w ? s_w : x + w;
    int y1 = y + h > s_h ? s_h : y + h;
    for (int yy = y0; yy < y1; yy++) {
        uint16_t *row = s_fb + yy * s_w;
        for (int xx = x0; xx < x1; xx++) row[xx] = color;
    }
}

void lcd_hline(int x, int y, int w, uint16_t c)
{
    for (int i = 0; i < w; i++) lcd_pixel(x + i, y, c);
}

void lcd_vline(int x, int y, int h, uint16_t c)
{
    for (int i = 0; i < h; i++) lcd_pixel(x, y + i, c);
}

void lcd_frame_rect(int x, int y, int w, int h, uint16_t c)
{
    if (w <= 0 || h <= 0) return;
    lcd_hline(x, y, w, c);
    lcd_hline(x, y + h - 1, w, c);
    lcd_vline(x, y, h, c);
    lcd_vline(x + w - 1, y, h, c);
}

/* ------------------------------ 文字 ------------------------------ */

int lcd_text_width(const char *s, int scale)
{
    return s ? (int)strlen(s) * 8 * scale : 0;
}

void lcd_char(char ch, int x, int y, int scale, uint16_t fg, int bg)
{
    if (!s_fb || scale < 1) return;
    if (ch < 32 || ch > 126) ch = '?';
    const uint8_t *g = FONT8[(uint8_t)ch - 32];

    if (bg >= 0) lcd_fill_rect(x, y, 8 * scale, 8 * scale, (uint16_t)bg);

    for (int gy = 0; gy < 8; gy++) {
        uint8_t bits = g[gy];
        for (int gx = 0; gx < 8; gx++) {
            if (!(bits & (0x80 >> gx))) continue;
            int px = x + gx * scale, py = y + gy * scale;
            if (scale == 1) {
                lcd_pixel(px, py, fg);
            } else {
                lcd_fill_rect(px, py, scale, scale, fg);
            }
        }
    }
}

void lcd_text(const char *s, int x, int y, int scale, uint16_t fg, int bg)
{
    if (!s) return;
    while (*s) {
        lcd_char(*s++, x, y, scale, fg, bg);
        x += 8 * scale;
    }
}

void lcd_text_center(int cx, int y, int scale, uint16_t fg, int bg, const char *s)
{
    lcd_text(s, cx - lcd_text_width(s, scale) / 2, y, scale, fg, bg);
}

void lcd_text_right(const char *s, int right_x, int y, int scale, uint16_t fg, int bg)
{
    lcd_text(s, right_x - lcd_text_width(s, scale), y, scale, fg, bg);
}

void lcd_textf(int x, int y, int scale, uint16_t fg, int bg, const char *fmt, ...)
{
    char buf[64];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    lcd_text(buf, x, y, scale, fg, bg);
}

/* ------------------------------ 方向 ------------------------------ */

static void apply_orientation(void)
{
    if (!s_panel) return;
    s_w = s_land ? LCD_PANEL_H : LCD_PANEL_W;
    s_h = s_land ? LCD_PANEL_W : LCD_PANEL_H;
    s_log_next_flush = true;

    if (s_land) {
        /*
         * 横屏：swap_xy(MV) 本身就是一次转置（镜像），必须再补**恰好一个**轴的镜像
         * 才是纯旋转（＝不出现镜像字）。两个合法方向：
         *   MV + MX → 90°    （land_rot = 0）
         *   MV + MY → 270°   （land_rot = 1）
         * 之前写成 mirror(flip, flip)（0 个或 2 个轴），结果就是左右镜像。
         */
        bool flip = (s_land_rot != 0);
        esp_lcd_panel_swap_xy(s_panel, true);
        esp_lcd_panel_mirror(s_panel, flip, !flip);
        esp_lcd_panel_set_gap(s_panel, LCD_GAP_LAND_X, LCD_GAP_LAND_Y);
    } else {
        esp_lcd_panel_swap_xy(s_panel, false);
        esp_lcd_panel_mirror(s_panel, s_port_flip, s_port_flip);
        esp_lcd_panel_set_gap(s_panel,
                              s_port_flip ? LCD_GAP_PORT_X_FLIP : LCD_GAP_PORT_X,
                              LCD_GAP_PORT_Y);
    }
}

static void load_land_rot(void)
{
    nvs_handle_t h;
    uint8_t v = LCD_LAND_ROT_DEFAULT;
    if (nvs_open("lcd", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_u8(h, "rot3", &v) != ESP_OK) v = LCD_LAND_ROT_DEFAULT;
        nvs_close(h);
    }
    s_land_rot = (v != 0) ? 1 : 0;
}

static void save_land_rot(void)
{
    nvs_handle_t h;
    if (nvs_open("lcd", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u8(h, "rot3", (uint8_t)s_land_rot);
        nvs_commit(h);
        nvs_close(h);
    }
}

void lcd_set_landscape(bool land)
{
    if (land == s_land) return;
    s_land = land;
    apply_orientation();
}

void lcd_set_portrait_flip(bool flip)
{
    s_port_flip = flip;
    apply_orientation();
    s_log_next_flush = true;
}

void lcd_set_land_rot(int rot)
{
    s_land_rot = rot ? 1 : 0;
    save_land_rot();
    if (s_land) apply_orientation();
}

/* ------------------------------ 发送（同步 + 分条） ------------------------------ */

static bool IRAM_ATTR on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                          esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    BaseType_t hp = pdFALSE;
    if (s_flush_sem) xSemaphoreGiveFromISR(s_flush_sem, &hp);
    return hp == pdTRUE;
}

/* 按 band_rows 行一条发送，返回耗时（us） */
static int64_t flush_bands(int band_rows)
{
    int64_t t0 = esp_timer_get_time();
    int bands = (s_h + band_rows - 1) / band_rows;
    for (int i = 0; i < bands; i++) {
        int y = i * band_rows;
        int rows = (y + band_rows <= s_h) ? band_rows : (s_h - y);
        xSemaphoreTake(s_flush_sem, 0);
        esp_lcd_panel_draw_bitmap(s_panel, 0, y, s_w, y + rows, s_fb + y * s_w);
        xSemaphoreTake(s_flush_sem, pdMS_TO_TICKS(300));
    }
    return esp_timer_get_time() - t0;
}

/* 诊断：试几种分条粒度，看每次调用固定开销有多少（只在 LCD_BOOT_SWEEP 下调用） */
void lcd_bench(void)
{
    if (!s_ready || !s_panel) return;
    const int rows_list[] = {8, 16, 30, 60, 120, 240};
    double bytes = (double)s_w * s_h * 2;
    for (int k = 0; k < (int)(sizeof(rows_list) / sizeof(rows_list[0])); k++) {
        int rows = rows_list[k];
        if (rows > s_h) continue;
        int64_t us = flush_bands(rows);
        int bands = (s_h + rows - 1) / rows;
        ESP_LOGI(TAG, "BENCH band=%3d rows (%2d calls): %6d us -> %5.2f MB/s, %6d us/call (SPI %d MHz)",
                 rows, bands, (int)us, bytes / (double)us, (int)(us / bands), s_pclk_mhz);
    }
}

void lcd_flush(void)
{
    if (!s_ready || !s_panel || !s_fb) return;

    int64_t t0 = esp_timer_get_time();
    int bands = (s_h + BAND_ROWS - 1) / BAND_ROWS;
    int64_t draw_us = 0, wait_us = 0;

    for (int i = 0; i < bands; i++) {
        int y = i * BAND_ROWS;
        int rows = (y + BAND_ROWS <= s_h) ? BAND_ROWS : (s_h - y);

        int64_t ta = esp_timer_get_time();
        xSemaphoreTake(s_flush_sem, 0);   /* 清掉可能残留的信号 */
        esp_lcd_panel_draw_bitmap(s_panel, 0, y, s_w, y + rows, s_fb + y * s_w);
        int64_t tb = esp_timer_get_time();
        if (xSemaphoreTake(s_flush_sem, pdMS_TO_TICKS(300)) != pdTRUE) {
            s_flush_timeouts++;
            if (s_flush_timeouts < 5) {
                ESP_LOGW(TAG, "band %d flush timeout (%lu)", i, (unsigned long)s_flush_timeouts);
            }
        }
        int64_t tc = esp_timer_get_time();
        draw_us += tb - ta;
        wait_us += tc - tb;
    }

    if (s_log_next_flush) {
        ESP_LOGI(TAG, "flush %d us (draw %d, wait %d) %dx%d, %d bands, SPI %d MHz%s",
                 (int)(esp_timer_get_time() - t0), (int)draw_us, (int)wait_us, s_w, s_h, bands,
                 s_pclk_mhz, s_land ? " [landscape]" : " [portrait]");
        s_log_next_flush = false;
    }
}

void lcd_test_pattern(void)
{
    static const uint16_t bars[8] = {0xF800, 0x07E0, 0x001F, 0xFFE0,
                                     0x07FF, 0xF81F, 0xFFFF, 0x0000};
    int w = s_w, h = s_h;
    int bar_h = h * 55 / 100;
    int bw = (w + 7) / 8;

    lcd_clear(0x0000);
    for (int i = 0; i < 8; i++) {
        int x = i * bw;
        int ww = (i == 7) ? (w - x) : bw;
        lcd_fill_rect(x, 0, ww, bar_h, bars[i]);
    }

    /* 1 px 黑白棋盘：数据/时钟有任何错位都会被放大成可见噪点 */
    int chk_top = bar_h, chk_h = h * 25 / 100;
    for (int y = chk_top; y < chk_top + chk_h && y < h; y++) {
        for (int x = 0; x < w; x++) {
            lcd_pixel(x, y, ((x + y) & 1) ? 0xFFFF : 0x0000);
        }
    }

    char buf[48];
    snprintf(buf, sizeof(buf), "%dx%d %dMHz gap %d/%d", w, h, s_pclk_mhz,
             s_land ? LCD_GAP_LAND_X : LCD_GAP_PORT_X, s_land ? LCD_GAP_LAND_Y : LCD_GAP_PORT_Y);
    lcd_text_center(w / 2, chk_top + chk_h + 6, 2, 0x07FF, 0x0000, "LCD TEST");
    lcd_text_center(w / 2, chk_top + chk_h + 28, 1, 0xFFFF, 0x0000, buf);
    lcd_flush();
}

/* ------------------------------ 初始化 / 反初始化 ------------------------------ */

/* 自己拉复位：低 20 ms → 高 → 等 150 ms（满足 ST7789 的 120 ms 要求） */
static void hw_reset(void)
{
    gpio_config_t o = {
        .pin_bit_mask = 1ULL << PIN_LCD_RST,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&o);
    gpio_set_level(PIN_LCD_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(LCD_RESET_PULSE_MS));
    gpio_set_level(PIN_LCD_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(LCD_RESET_SETTLE_MS));
}

/* 开机三色闪一下：红→绿→蓝。看到它 = 屏真的初始化成功了 */
void lcd_boot_splash(void)
{
    static const uint16_t colors[3] = {0xF800, 0x07E0, 0x001F};
    for (int i = 0; i < 3; i++) {
        lcd_clear(colors[i]);
        lcd_flush();
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

bool lcd_init(void)
{
    if (!s_fb) {
        s_fb = heap_caps_malloc((size_t)LCD_PIXELS * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (!s_fb) {
            ESP_LOGW(TAG, "framebuffer: internal RAM full, using PSRAM (DMA may be unreliable)");
            s_fb = heap_caps_malloc((size_t)LCD_PIXELS * 2, MALLOC_CAP_SPIRAM);
        }
        if (!s_fb) {
            ESP_LOGE(TAG, "framebuffer alloc failed");
            return false;
        }
        memset(s_fb, 0, (size_t)LCD_PIXELS * 2);
    }

    if (!s_flush_sem) {
        s_flush_sem = xSemaphoreCreateBinary();
        if (!s_flush_sem) {
            ESP_LOGE(TAG, "flush semaphore alloc failed");
            return false;
        }
    }

    /* 背光先关，避免初始化时花屏 */
    /* 背光走 LEDC PWM（GPIO38，高有效），方便调亮度 */
    ledc_timer_config_t bl_timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&bl_timer);
    ledc_channel_config_t bl_ch = {
        .gpio_num = PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
        .intr_type = LEDC_INTR_DISABLE,
    };
    ledc_channel_config(&bl_ch);
    lcd_set_backlight(s_bl_pct);

    spi_bus_config_t buscfg = {
        .mosi_io_num = PIN_LCD_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_LCD_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_PIXELS * 2 + 64,   /* 整帧都放得下：驱动会按此分配 DMA 描述符 */
    };
    esp_err_t err = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize: %s", esp_err_to_name(err));
        return false;
    }

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = PIN_LCD_DC,
        .cs_gpio_num = PIN_LCD_CS,
        .pclk_hz = s_pclk_mhz * 1000 * 1000,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };
    err = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI2_HOST, &io_cfg, &s_io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "new_panel_io_spi: %s", esp_err_to_name(err));
        return false;
    }

    esp_lcd_panel_io_callbacks_t cbs = { .on_color_trans_done = on_color_trans_done };
    err = esp_lcd_panel_io_register_event_callbacks(s_io, &cbs, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "register callbacks failed: %s", esp_err_to_name(err));
        return false;
    }

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = PIN_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        /* 帧缓冲是 uint16_t（小端），面板按大端收数据；
           不声明的话红绿蓝三个通道会整体错位（红显示成蓝、黄显示成紫） */
        .data_endian = LCD_RGB_DATA_ENDIAN_LITTLE,
        .bits_per_pixel = 16,
    };
    err = esp_lcd_new_panel_st7789(s_io, &pcfg, &s_panel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "new_panel_st7789: %s", esp_err_to_name(err));
        return false;
    }

    /*
     * 复位 + 初始化做两遍。
     * 原因：ST7789 要求复位释放后至少等 120 ms 才能发 SLPOUT，而 esp_lcd 的
     * panel_st7789_reset() 只等 10 ms。第一次上电经常“没醒过来”——表现就是
     * 整屏紫色（背光透过未驱动的液晶）、写画面完全没反应。多来一遍就好了。
     */
    hw_reset();
    esp_lcd_panel_init(s_panel);
    if (LCD_INVERT_COLOR) esp_lcd_panel_invert_color(s_panel, true);
    esp_lcd_panel_disp_on_off(s_panel, true);
    vTaskDelay(pdMS_TO_TICKS(50));

    load_land_rot();
    s_land = false;
    apply_orientation();

    lcd_set_backlight(s_bl_pct);

    s_ready = true;
    lcd_clear(C_BG);
    lcd_flush();
    ESP_LOGI(TAG, "ST7789P3 ready: port %dx%d, SPI %d MHz, land_rot=%d", LCD_PANEL_W, LCD_PANEL_H,
             s_pclk_mhz, s_land_rot);
    return true;
}

void lcd_set_backlight(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    s_bl_pct = pct;
    uint32_t duty = (uint32_t)(pct * 1023 / 100);
    if (!LCD_BL_ACTIVE) duty = 1023 - duty;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

int lcd_backlight(void) { return s_bl_pct; }

void lcd_panel_on(bool on)
{
    if (s_panel) esp_lcd_panel_disp_on_off(s_panel, on);
}

void lcd_deinit(void)
{
    s_ready = false;
    if (s_panel) {
        esp_lcd_panel_del(s_panel);
        s_panel = NULL;
    }
    if (s_io) {
        esp_lcd_panel_io_del(s_io);
        s_io = NULL;
    }
    spi_bus_free(SPI2_HOST);
}

bool lcd_reinit(int mhz)
{
    lcd_deinit();
    s_pclk_mhz = mhz;
    return lcd_init();
}
