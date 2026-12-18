/*
 * power.c — M5PM1 PMIC（StickS3 的电源协处理器）
 *
 * 寄存器：
 *   0x06  PWR_CFG      bit3 = DCDC_5V / Grove 5V boost 使能
 *   0x10  GPIO 方向    bit2 = PMIC GPIO2（L3B_EN，屏/音频/外设轨）
 *   0x11  GPIO 输出电平 bit2
 *   0x13  GPIO 驱动类型 bit2 = 1 开漏 / 0 推挽
 *   0x22  VBAT   mV，小端 2 字节
 *   0x24  VIN
 *   0x26  5VOUT
 *
 * 注意：这些寄存器是 PMIC 这颗协处理器自己保存的状态，ESP32 复位不会清掉，
 * 所以上电读到旧值属正常。
 */
#include "power.h"

#include "board.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "pmic";

static i2c_master_dev_handle_t s_dev;

static bool pmic_open(i2c_master_bus_handle_t bus)
{
    if (s_dev) return true;
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = PMIC_ADDR,
        .scl_speed_hz = 100000,
    };
    if (i2c_master_bus_add_device(bus, &cfg, &s_dev) != ESP_OK) {
        ESP_LOGE(TAG, "PMIC @0x%02x not found", PMIC_ADDR);
        return false;
    }
    return true;
}

static bool pmic_read_u8(uint8_t reg, uint8_t *v)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, v, 1, 100) == ESP_OK;
}

/* 读-改-写一个寄存器，set_bits 置 1，clr_bits 清 0 */
static bool pmic_update(uint8_t reg, uint8_t set_bits, uint8_t clr_bits)
{
    uint8_t v = 0;
    if (!pmic_read_u8(reg, &v)) {
        ESP_LOGE(TAG, "read 0x%02x failed", reg);
        return false;
    }
    uint8_t nv = (uint8_t)((v | set_bits) & ~clr_bits);
    uint8_t w[2] = {reg, nv};
    if (i2c_master_transmit(s_dev, w, 2, 100) != ESP_OK) {
        ESP_LOGE(TAG, "write 0x%02x failed", reg);
        return false;
    }
    ESP_LOGI(TAG, "0x%02x: 0x%02x -> 0x%02x", reg, v, nv);
    return true;
}

static bool pmic_read_u16(uint8_t reg, uint16_t *out)
{
    uint8_t b[2] = {0};
    if (i2c_master_transmit_receive(s_dev, &reg, 1, b, 2, 100) != ESP_OK) return false;
    *out = (uint16_t)(b[0] | (b[1] << 8));
    return true;
}

/* 打印 M5PM1 身份与电源状态（数据手册 表3：0x00-0x05） */
void power_dump_info(void)
{
    uint8_t id = 0, model = 0, hw = 0, sw = 0, src = 0, wake = 0, cfg = 0;
    pmic_read_u8(0x00, &id);  pmic_read_u8(0x01, &model);
    pmic_read_u8(0x02, &hw);  pmic_read_u8(0x03, &sw);
    pmic_read_u8(0x04, &src); pmic_read_u8(0x05, &wake);
    pmic_read_u8(0x06, &cfg);
    ESP_LOGI(TAG, "M5PM1 id=0x%02x model=0x%02x hw=%d sw=%d src=0x%02x wake=0x%02x pwr_cfg=0x%02x",
             id, model, hw, sw, src, wake, cfg);
    ESP_LOGI(TAG, "  src bit0=USB bit1=5VIN bit2=BAT   (当前: %s)",
             (src & 1) ? "USB" : ((src & 2) ? "5VIN" : ((src & 4) ? "电池" : "未知")));
}

bool power_init(i2c_master_bus_handle_t bus)
{
    if (!pmic_open(bus)) return false;

    bool ok = true;
    /* PWR_CFG(0x06)：bit3=EXT_5V 输出（Grove/Hat 5V + 红外供电，M5 默认也开），
       bit0=CHG_EN 允许充电。输出模式下 USB 充电仍然正常（见 M5 文档）。 */
    ok &= pmic_update(0x06, 0x09, 0x00);   /* set bit3(EXT_5V)+bit0(CHG_EN)，clear 0 */
    ok &= pmic_update(0x16, 0x00, 0xF0);   /* GPIO2/GPIO3 功能位=00 普通 GPIO（M5PM1 0x16） */
    ok &= pmic_update(0x10, 0x04, 0x00);   /* GPIO2 = 输出（L3B_EN） */
    ok &= pmic_update(0x13, 0x00, 0x04);   /* 推挽 */
    ok &= pmic_update(0x11, 0x04, 0x00);   /* 输出高 */

    /* HX711 上电复位 + 第一次转换、屏的外设轨稳定，都要等一会儿 */
    vTaskDelay(pdMS_TO_TICKS(HX711_POWER_UP_MS));
    if (ok) power_dump_info();
    return ok;
}

int power_batt_percent(int mv)
{
    /* 单节锂电的近似放电曲线（250 mAh，空载） */
    static const int mv_tab[] = {4200, 4100, 4000, 3900, 3800, 3700, 3600, 3500, 3400, 3300, 3000};
    static const int pct_tab[] = {100, 96, 87, 76, 60, 45, 30, 20, 10, 5, 0};
    const int n = (int)(sizeof(mv_tab) / sizeof(mv_tab[0]));

    if (mv <= 0) return -1;
    if (mv >= mv_tab[0]) return 100;
    if (mv <= mv_tab[n - 1]) return 0;
    for (int i = 0; i < n - 1; i++) {
        if (mv <= mv_tab[i] && mv >= mv_tab[i + 1]) {
            int span_mv = mv_tab[i] - mv_tab[i + 1];
            int span_pct = pct_tab[i] - pct_tab[i + 1];
            return pct_tab[i + 1] + (mv - mv_tab[i + 1]) * span_pct / span_mv;
        }
    }
    return 0;
}

/* 只改 PYG3 电平（方向/推挽由 power_spk_enable 配好） */
static bool s_spk_on_state;

bool power_spk_is_on(void) { return s_spk_on_state; }

bool power_spk_level(bool on)
{
    s_spk_on_state = on;
    return pmic_update(0x11, on ? 0x08 : 0x00, on ? 0x00 : 0x08);
}

static bool s_usb_present = true;

void power_set_5v_boost(bool on)
{
    /* bit3: 1 = 5V 升压输出, 0 = 升压关闭（可接外部 5V 输入） */
    if (s_dev) pmic_update(0x06, 0x08, on ? 0x08 : 0x00);
    ESP_LOGI(TAG, "5V boost -> %s", on ? "ON" : "OFF");
}

bool power_set_status_led(bool on)
{
    /* bit4: LED_EN_PP -> Q3 gate -> green STATUS_LED (fixed 1k, no dimming). */
    bool ok = pmic_update(0x06, on ? 0x10 : 0x00, on ? 0x00 : 0x10);
    if (ok) ESP_LOGI(TAG, "status LED -> %s", on ? "ON" : "OFF");
    return ok;
}

void power_set_usb_state(bool on)
{
    if (on == s_usb_present) return;
    s_usb_present = on;
    ESP_LOGI(TAG, "USB %s", on ? "plugged" : "unplugged");
}
bool power_usb_present(void) { return s_usb_present; }

bool power_spk_enable(bool on)
{
    /* PYG3 控扬声器功放 SHDN：0x10 bit3 = 方向(输出)，0x13 bit3 = 推挽，0x11 bit3 = 电平 */
    bool ok = true;
    ok &= pmic_update(0x16, 0x00, 0xC0);   /* GPIO3 功能位=00（GPIO），否则写电平无效 */
    ok &= pmic_update(0x10, 0x08, 0x00);
    ok &= pmic_update(0x13, 0x00, 0x08);
    ok &= pmic_update(0x11, on ? 0x08 : 0x00, on ? 0x00 : 0x08);
    s_spk_on_state = on;
    return ok;
}

void power_read_rails(int *mv_bat, int *mv_vin, int *mv_5v)
{
    uint16_t v;
    *mv_bat = (s_dev && pmic_read_u16(0x22, &v)) ? (int)v : -1;
    *mv_vin = (s_dev && pmic_read_u16(0x24, &v)) ? (int)v : -1;
    *mv_5v  = (s_dev && pmic_read_u16(0x26, &v)) ? (int)v : -1;
}
