/**
 * @file    mpu6050.c
 * @brief   MPU6050 陀螺仪驱动（寄存器直读，只做航向，不依赖任何第三方组件）
 *
 * 只用到三件事：
 *   ① I2C 写寄存器：唤醒、设量程、设滤波
 *   ② I2C 读 GYRO_ZOUT_H/L：拿到 Z 轴角速度原始值
 *   ③ 减零偏 + 乘 dt 累加 = 航向角
 *
 * 加速度计完全没用 —— 做航向只需要陀螺仪，加速度计是给倾角补偿用的，
 * 这台车在平地上跑，用不上。
 */
#include "mpu6050.h"
#include "car_board.h"

#include <math.h>

#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "mpu6050";

/* ---- MPU6050 寄存器 ---- */
#define REG_SMPLRT_DIV    0x19
#define REG_CONFIG        0x1A
#define REG_GYRO_CONFIG   0x1B
#define REG_GYRO_ZOUT_H   0x47
#define REG_PWR_MGMT_1    0x6B
#define REG_WHO_AM_I      0x75

/* GYRO_CONFIG 的 FS_SEL 位选量程，灵敏度见数据手册：
 *   FS_SEL=0 ±250°/s -> 131.0 LSB/(°/s)
 *   FS_SEL=1 ±500°/s ->  65.5 LSB/(°/s)   <- 本工程用这个
 *   FS_SEL=2 ±1000°/s -> 32.8 LSB/(°/s)
 *   FS_SEL=3 ±2000°/s -> 16.4 LSB/(°/s)
 * 原地转向峰值约 250°/s，±500 有 2 倍余量，又比 ±1000 精细一倍。 */
#define GYRO_CONFIG_VAL   0x08      /* FS_SEL=1，±500°/s */
#define GYRO_LSB_PER_DPS  65.5f

static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;

static bool  s_ready   = false;
static float s_bias    = 0.0f;      /* 零偏，原始值单位 */
static float s_yaw_deg = 0.0f;      /* 累积航向角 */
static float s_rate    = 0.0f;      /* 上一次的角速度（度/秒） */

/* ------------------------------------------------------------------------ */
/* I2C 小工具                                                                */
/* ------------------------------------------------------------------------ */

static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    const uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), 100);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, out, len, 100);
}

/** 读 Z 轴角速度原始值（有符号 16 位） */
static esp_err_t read_gyro_z_raw(int16_t *raw)
{
    uint8_t b[2] = { 0 };

    esp_err_t err = reg_read(REG_GYRO_ZOUT_H, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }

    *raw = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
    return ESP_OK;
}

/* ------------------------------------------------------------------------ */
/* 初始化                                                                    */
/* ------------------------------------------------------------------------ */

esp_err_t mpu6050_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    /* ---- 1) 建 I2C 总线 ---- */
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = CAR_MPU_I2C_PORT,
        .sda_io_num        = CAR_MPU_SDA,
        .scl_io_num        = CAR_MPU_SCL,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C 总线创建失败: %s", esp_err_to_name(err));
        return err;
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = CAR_MPU_I2C_ADDR,
        .scl_speed_hz    = 400000,
    };

    err = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C 设备添加失败: %s", esp_err_to_name(err));
        return err;
    }

    /* ---- 2) 确认芯片在 ---- */
    uint8_t who = 0;
    err = reg_read(REG_WHO_AM_I, &who, 1);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "读 WHO_AM_I 失败（检查 SDA/SCL 接线）: %s", esp_err_to_name(err));
        return err;
    }
    if (who != 0x68 && who != 0x70) {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X，不是 MPU6050（应为 0x68）", who);
        return ESP_ERR_NOT_FOUND;
    }

    /* ---- 3) 配置 ---- */
    reg_write(REG_PWR_MGMT_1, 0x80);        /* 软复位 */
    vTaskDelay(pdMS_TO_TICKS(50));
    reg_write(REG_PWR_MGMT_1, 0x01);        /* 唤醒，时钟用 X 轴陀螺 PLL（比内部 RC 稳） */
    vTaskDelay(pdMS_TO_TICKS(10));

    reg_write(REG_SMPLRT_DIV, 0x04);        /* 1kHz / (1+4) = 200Hz 采样 */
    reg_write(REG_CONFIG,     0x03);        /* DLPF 42Hz，滤掉电机振动噪声 */
    reg_write(REG_GYRO_CONFIG, GYRO_CONFIG_VAL);

    vTaskDelay(pdMS_TO_TICKS(50));

    /* ---- 3.5) 回读配置，确认写入真的生效 ----
     * 如果 GYRO_CONFIG 没写进去（比如 I2C 时好时坏），量程就还是默认的 ±250°/s，
     * 而我们按 ±500°/s 换算，转角会**差一倍** —— 表现为「程序说转了 90°，
     * 实际只转了 45°」。所以这里必须回读确认。 */
    uint8_t rb_cfg = 0, rb_pwr = 0;

    reg_read(REG_GYRO_CONFIG, &rb_cfg, 1);
    reg_read(REG_PWR_MGMT_1,  &rb_pwr, 1);

    if ((rb_cfg & 0x18) != (GYRO_CONFIG_VAL & 0x18)) {
        ESP_LOGE(TAG, "GYRO_CONFIG 回读 0x%02X，与期望 0x%02X 不符（量程没设上！）",
                 rb_cfg, GYRO_CONFIG_VAL);
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (rb_pwr & 0x40) {
        ESP_LOGE(TAG, "芯片仍在休眠（PWR_MGMT_1=0x%02X），唤醒失败", rb_pwr);
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_LOGI(TAG, "配置回读确认：GYRO_CONFIG=0x%02X（FS_SEL=%d，±%d°/s，%.1f LSB/°/s）",
             rb_cfg, (rb_cfg >> 3) & 0x03,
             250 << ((rb_cfg >> 3) & 0x03), (double)GYRO_LSB_PER_DPS);

    /* ---- 4) 零偏标定（带静止检测，失败自动重试）---- */
    s_ready = false;

    esp_err_t cerr = ESP_FAIL;
    for (int attempt = 1; attempt <= CAR_MPU_CALIB_RETRY; attempt++) {
        cerr = mpu6050_calibrate();
        if (cerr == ESP_OK) {
            break;
        }
        ESP_LOGW(TAG, "零偏标定第 %d 次失败，%d ms 后重试（请别动车）",
                 attempt, 500);
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    if (cerr == ESP_OK) {
        s_ready = true;
        ESP_LOGI(TAG, "MPU6050 就绪：SDA=IO%d SCL=IO%d 量程±500°/s 零偏 %.3f°/s",
                 (int)CAR_MPU_SDA, (int)CAR_MPU_SCL,
                 (double)(s_bias / GYRO_LSB_PER_DPS));
    } else {
        ESP_LOGE(TAG, "零偏标定一直失败（车一直在动？）"
                      " -> 本次不启用陀螺仪航向");
    }

    return cerr;
}

/* ------------------------------------------------------------------------ */
/* 零偏标定                                                                  */
/* ------------------------------------------------------------------------ */

esp_err_t mpu6050_calibrate(void)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 静止检测：角速度的「极差」比方差更直观——
     * 静止时噪声大概 ±30 LSB，极差百来个；
     * 一动手就是几千（几十度每秒）。 */
    int32_t sum   = 0;
    int32_t vmin  =  32767;
    int32_t vmax  = -32768;
    int     n     = 0;

    for (int i = 0; i < CAR_MPU_CALIB_SAMPLES; i++) {
        int16_t raw = 0;

        if (read_gyro_z_raw(&raw) == ESP_OK) {
            sum += raw;
            if (raw < vmin) vmin = raw;
            if (raw > vmax) vmax = raw;
            n++;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    if (n < CAR_MPU_CALIB_SAMPLES / 2) {
        ESP_LOGE(TAG, "零偏标定采样不足（%d/%d），检查 SDA/SCL 接线",
                 n, CAR_MPU_CALIB_SAMPLES);
        return ESP_ERR_INVALID_RESPONSE;
    }

    const int32_t spread = vmax - vmin;

    if (spread > CAR_MPU_CALIB_MAX_SPREAD) {
        ESP_LOGW(TAG, "标定时检测到车体在动（极差 %d LSB ≈ %.1f°/s），"
                      "本次零偏不可信",
                 (int)spread, (double)((float)spread / GYRO_LSB_PER_DPS));
        return ESP_ERR_INVALID_STATE;      /* 让调用者重试或降级 */
    }

    s_bias    = (float)sum / (float)n;
    s_yaw_deg = 0.0f;
    s_rate    = 0.0f;

    ESP_LOGI(TAG, "陀螺零偏标定完成：偏差 %.1f LSB (%.3f°/s)，噪声极差 %d LSB",
             (double)s_bias, (double)(s_bias / GYRO_LSB_PER_DPS), (int)spread);
    return ESP_OK;
}

float mpu6050_get_bias_dps(void)
{
    return s_bias / GYRO_LSB_PER_DPS;
}

/* ------------------------------------------------------------------------ */
/* 周期更新                                                                  */
/* ------------------------------------------------------------------------ */

void mpu6050_update(float dt_s)
{
    if (!s_ready || dt_s <= 0.0f) {
        return;
    }

    int16_t raw = 0;
    if (read_gyro_z_raw(&raw) != ESP_OK) {
        return;             /* 单次读失败就跳过，不影响整体 */
    }

    /* 减零偏 -> 转成度/秒 -> 乘方向系数 */
    const float rate_dps = ((float)raw - s_bias) / GYRO_LSB_PER_DPS * CAR_MPU_Z_SIGN;

    s_rate     = rate_dps;
    s_yaw_deg += rate_dps * dt_s;
}

float mpu6050_get_yaw_deg(void)
{
    return s_yaw_deg;
}

float mpu6050_get_rate_dps(void)
{
    return s_rate;
}

void mpu6050_reset_yaw(void)
{
    s_yaw_deg = 0.0f;
}

bool mpu6050_is_ready(void)
{
    return s_ready;
}
