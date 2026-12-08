/*
 * imu.c — BMI270 初始化 + 读取
 *
 * 关键点：
 *  1. BMI270 上电后必须下载 Bosch 配置表（bmi270_init() 内部从 bmi270.c 的
 *     bmi270_config_file[] 分块写入），不加载配置表加速度计/陀螺都没有数据。
 *  2. 这块板子的贴装方向与常规坐标相反，用户要求「整轴取反」：
 *     acc 和 gyr 的 x/y/z 全部乘 -1，在读取出口统一处理。
 */
#include "imu.h"

#include <math.h>
#include <string.h>

#include "board.h"
#include "bmi270.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

static const char *TAG = "imu";

static struct bmi2_dev s_dev;
static i2c_master_dev_handle_t s_imu_dev;
static bool s_ok;
static uint8_t s_chip;

/* ---------------- Bosch 移植层 ---------------- */
static int8_t bmi_i2c_read(uint8_t reg, uint8_t *data, uint32_t len, void *intf)
{
    (void)intf;
    return i2c_master_transmit_receive(s_imu_dev, &reg, 1, data, len, 100) == ESP_OK ? 0 : -1;
}

static int8_t bmi_i2c_write(uint8_t reg, const uint8_t *data, uint32_t len, void *intf)
{
    (void)intf;
    uint8_t buf[128];
    if (len + 1 > sizeof(buf)) return -1;
    buf[0] = reg;
    memcpy(buf + 1, data, len);
    return i2c_master_transmit(s_imu_dev, buf, len + 1, 100) == ESP_OK ? 0 : -1;
}

static void bmi_delay_us(uint32_t us, void *intf)
{
    (void)intf;
    esp_rom_delay_us(us);
}

uint8_t imu_chip_id(void) { return s_chip; }

bool imu_init(i2c_master_bus_handle_t bus)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BMI270_ADDR,
        .scl_speed_hz = I2C_CLK_HZ,
    };
    esp_err_t err = i2c_master_bus_add_device(bus, &cfg, &s_imu_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c add device failed: %s", esp_err_to_name(err));
        return false;
    }

    memset(&s_dev, 0, sizeof(s_dev));
    s_dev.intf = BMI2_I2C_INTF;
    s_dev.intf_ptr = &s_imu_dev;
    s_dev.read = bmi_i2c_read;
    s_dev.write = bmi_i2c_write;
    s_dev.delay_us = bmi_delay_us;
    s_dev.read_write_len = 32;

    int8_t rslt = bmi270_init(&s_dev);   /* 内部加载配置表 */
    s_chip = s_dev.chip_id;
    if (rslt != BMI2_OK) {
        ESP_LOGE(TAG, "bmi270_init failed rslt=%d chip=0x%02x", rslt, s_chip);
        return false;
    }
    ESP_LOGI(TAG, "BMI270 ready chip=0x%02x", s_chip);

    struct bmi2_sens_config cfg2[2];
    memset(cfg2, 0, sizeof(cfg2));

    cfg2[0].type = BMI2_ACCEL;
    cfg2[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ;
    cfg2[0].cfg.acc.range = BMI2_ACC_RANGE_8G;
    cfg2[0].cfg.acc.bwp = BMI2_ACC_NORMAL_AVG4;
    cfg2[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

    cfg2[1].type = BMI2_GYRO;
    cfg2[1].cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
    cfg2[1].cfg.gyr.range = BMI2_GYR_RANGE_1000;
    cfg2[1].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
    cfg2[1].cfg.gyr.noise_perf = BMI2_PERF_OPT_MODE;
    cfg2[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

    rslt = bmi2_set_sensor_config(cfg2, 2, &s_dev);
    if (rslt != BMI2_OK) {
        ESP_LOGE(TAG, "set_sensor_config failed %d", rslt);
        return false;
    }
    uint8_t list[2] = {BMI2_ACCEL, BMI2_GYRO};
    rslt = bmi2_sensor_enable(list, 2, &s_dev);
    if (rslt != BMI2_OK) {
        ESP_LOGE(TAG, "sensor_enable failed %d", rslt);
        return false;
    }

    s_ok = true;
    return true;
}

bool imu_read(imu_sample_t *out)
{
    if (!s_ok) return false;
    struct bmi2_sens_data d;
    if (bmi2_get_sensor_data(&d, &s_dev) != BMI2_OK) return false;

    /* 整轴取反（原始值待会儿还要用来算姿态角，所以先存下来） */
    int16_t rx = d.acc.x, ry = d.acc.y, rz = d.acc.z;

    out->ax = (int16_t)(-d.acc.x);
    out->ay = (int16_t)(-d.acc.y);
    out->az = (int16_t)(-d.acc.z);
    out->gx = (int16_t)(-d.gyr.x);
    out->gy = (int16_t)(-d.gyr.y);
    out->gz = (int16_t)(-d.gyr.z);

    /* 姿态：用未取反的原始加速度，平放 = 0°，向右倾 = 正 */
    float ax = (float)rx, ay = (float)ry, az = (float)rz;
    out->roll = atan2f(ay, az) * 57.29578f;
    out->pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
    return true;
}
