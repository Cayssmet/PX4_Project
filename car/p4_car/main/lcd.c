/**
 * @file    lcd.c
 * @brief   2.4 寸 SPI TFT（ST7789V，240x320）驱动 + 上电自检
 *
 * 硬件参数全部在 car_board.h 第 16 节。
 *
 * 为什么用 IDF 自带的 esp_lcd：
 *   不用引第三方库（TFT_eSPI 是 Arduino 生态，混进 IDF 工程反而麻烦）。
 *   面板只会走 ESP-IDF 的 SPI 主机（SPI2_HOST），与电机/编码器/I2C 都不冲突。
 *
 * ⚠ 三个踩坑点（自检日志会提示怎么判读）：
 *   1. IPS 屏大多要 INVON 反色，否则画面是底片 —— LCD_INVERT_COLOR
 *   2. RGB565 字节序：面板默认"高字节先"，而我们的 uint16_t 数组在内存里是低字节先，
 *      所以必须告诉面板用 little-endian（RAMCTRL bit3），否则红蓝互换
 *   3. ST7789 手册的串行周期是 62.5ns，40MHz 属于"普遍能跑但看线长"，
 *      花屏先降 LCD_SPI_CLK_HZ 到 26MHz
 */

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/spi_master.h"
#include "driver/ledc.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "car_board.h"
#include "lcd.h"

static const char *TAG = "lcd";

/* 分块缓冲：一次最多刷 LCD_CHUNK_LINES 行，宽度按两种朝向下最宽的那种算 */
#define LCD_BUF_MAX_W   320
static uint16_t s_buf[LCD_BUF_MAX_W * LCD_CHUNK_LINES];

static esp_lcd_panel_io_handle_t s_io = NULL;
static esp_lcd_panel_handle_t    s_panel = NULL;
static int s_w = LCD_H_RES;
static int s_h = LCD_V_RES;
static bool s_backlight_ready = false;

/* ========================================================================= */
/* 内部函数                                                                  */
/* ========================================================================= */

/** 背光 PWM：和电机共用 LEDC_TIMER_0（20kHz / 10bit），只占一个通道。
 *  LCD_PIN_BL 配成 GPIO_NUM_NC 表示背光直连 3.3V，不做 PWM。 */
static esp_err_t backlight_init(void)
{
    if (LCD_PIN_BL < 0) {
        ESP_LOGW(TAG, "背光脚未配置（直连 3.3V），跳过 PWM 调光");
        return ESP_OK;
    }
    const ledc_timer_config_t timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = CAR_PWM_RESOLUTION,
        .timer_num       = CAR_LEDC_TIMER,
        .freq_hz         = CAR_PWM_FREQ_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "背光定时器配置失败：%s", esp_err_to_name(err));
        return err;
    }

    const ledc_channel_config_t ch = {
        .gpio_num   = LCD_PIN_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LCD_BL_LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = CAR_LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    err = ledc_channel_config(&ch);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "背光通道配置失败：%s", esp_err_to_name(err));
        return err;
    }
    s_backlight_ready = true;
    return ESP_OK;
}

/** 按 LCD_ROTATION 设置 MADCTL。0=竖屏正装，1=横屏，2/3=各自翻转 180° */
static void apply_rotation(void)
{
    switch (LCD_ROTATION) {
    case 1:
        esp_lcd_panel_swap_xy(s_panel, true);
        esp_lcd_panel_mirror(s_panel, true, false);
        s_w = LCD_V_RES;
        s_h = LCD_H_RES;
        break;
    case 2:
        esp_lcd_panel_swap_xy(s_panel, false);
        esp_lcd_panel_mirror(s_panel, true, true);
        s_w = LCD_H_RES;
        s_h = LCD_V_RES;
        break;
    case 3:
        esp_lcd_panel_swap_xy(s_panel, true);
        esp_lcd_panel_mirror(s_panel, false, true);
        s_w = LCD_V_RES;
        s_h = LCD_H_RES;
        break;
    case 0:
    default:
        esp_lcd_panel_swap_xy(s_panel, false);
        esp_lcd_panel_mirror(s_panel, false, false);
        s_w = LCD_H_RES;
        s_h = LCD_V_RES;
        break;
    }
}

/* ========================================================================= */
/* 对外接口                                                                  */
/* ========================================================================= */

/* 完整的 ST7789V 初始化序列（240x320 常用那套，和 TFT_eSPI / Adafruit 驱动一致）。
 * IDF 内置驱动只发 SLPOUT / MADCTL / COLMOD / RAMCTRL，缺这一套时很多模块白屏。 */
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[14];
} st7789_init_cmd_t;

static const st7789_init_cmd_t s_vendor_init[] = {
    { 0xB2, 5,  { 0x0C, 0x0C, 0x00, 0x33, 0x33 } },              /* PORCTRL  前后沿 */
    { 0xB7, 1,  { 0x35 } },                                       /* GCTRL    VGH/VGL */
    { 0xBB, 1,  { 0x19 } },                                       /* VCOMS    VCOM */
    { 0xC0, 1,  { 0x2C } },                                       /* LCMCTRL  */
    { 0xC2, 1,  { 0x01 } },                                       /* VDVVRHEN */
    { 0xC3, 1,  { 0x12 } },                                       /* VRHS     */
    { 0xC4, 1,  { 0x20 } },                                       /* VDVS     */
    { 0xC6, 1,  { 0x0F } },                                       /* FRCTRL2  60Hz */
    { 0xD0, 2,  { 0xA4, 0xA1 } },                                 /* PWCTRL1  */
    { 0xE0, 14, { 0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54,
                  0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23 } },         /* 正 gamma */
    { 0xE1, 14, { 0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44,
                  0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23 } },         /* 负 gamma */
};

static esp_err_t st7789_vendor_init(void)
{
    const size_t n = sizeof(s_vendor_init) / sizeof(s_vendor_init[0]);
    for (size_t i = 0; i < n; i++) {
        esp_err_t err = esp_lcd_panel_io_tx_param(s_io, s_vendor_init[i].cmd,
                                                  s_vendor_init[i].data,
                                                  s_vendor_init[i].len);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

/** 复位 + 基础初始化 + vendor 序列 + 旋转 + 反色 + 开显示。
 *  手动拉过 RST 之后必须重跑一遍，否则面板还在复位态。 */
static esp_err_t panel_bringup(void)
{
    esp_err_t err;

    if ((err = esp_lcd_panel_reset(s_panel)) != ESP_OK) {
        ESP_LOGE(TAG, "面板复位失败：%s", esp_err_to_name(err));
        return err;
    }
    if ((err = esp_lcd_panel_init(s_panel)) != ESP_OK) {
        ESP_LOGE(TAG, "面板基础初始化失败：%s", esp_err_to_name(err));
        return err;
    }
#if LCD_VENDOR_INIT
    if ((err = st7789_vendor_init()) != ESP_OK) {
        ESP_LOGE(TAG, "vendor 初始化序列失败：%s", esp_err_to_name(err));
        return err;
    }
#endif
    apply_rotation();
    if ((err = esp_lcd_panel_invert_color(s_panel, LCD_INVERT_COLOR)) != ESP_OK ||
        (err = esp_lcd_panel_disp_on_off(s_panel, true)) != ESP_OK) {
        ESP_LOGE(TAG, "开显示失败：%s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

esp_err_t lcd_init(void)
{
    esp_err_t err;

    /* 背光先关掉：初始化过程中屏上会乱闪，容易误判成"花屏" */
    (void)backlight_init();
    lcd_set_backlight(0);

    /* ---- 1. SPI 总线 ---- */
    const spi_bus_config_t buscfg = {
        .mosi_io_num     = LCD_PIN_MOSI,
        .miso_io_num     = -1,
        .sclk_io_num     = LCD_PIN_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = LCD_BUF_MAX_W * LCD_CHUNK_LINES * sizeof(uint16_t),
    };
    err = spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI 总线初始化失败：%s", esp_err_to_name(err));
        return err;
    }

    /* ---- 2. 面板 IO（DC 由驱动内部翻转，不用自己管）---- */
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num       = LCD_PIN_CS,
        .dc_gpio_num       = LCD_PIN_DC,
        .spi_mode          = LCD_SPI_MODE,
        .pclk_hz           = LCD_SPI_CLK_HZ,
        .trans_queue_depth = 10,
        .lcd_cmd_bits      = 8,
        .lcd_param_bits    = 8,
        .flags.dc_high_on_cmd = LCD_DC_HIGH_ON_CMD,
    };
    err = esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_cfg, &s_io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "面板 IO 创建失败：%s", esp_err_to_name(err));
        return err;
    }

    /* ---- 3. 面板（ST7789）---- */
    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order  = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian    = LCD_DATA_LITTLE_ENDIAN ? LCD_RGB_DATA_ENDIAN_LITTLE
                                                : LCD_RGB_DATA_ENDIAN_BIG,
        .bits_per_pixel = 16,
    };
    err = esp_lcd_new_panel_st7789(s_io, &panel_cfg, &s_panel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ST7789 面板创建失败：%s", esp_err_to_name(err));
        return err;
    }

    /* 硬件复位 -> 初始化 -> 补 vendor 序列 -> 旋转 -> 反色 -> 开显示
     * 不用 ESP_ERROR_CHECK：屏坏了不该让整车 abort。 */
    if ((err = panel_bringup()) != ESP_OK) {
        return err;
    }
#if LCD_VENDOR_INIT
    ESP_LOGI(TAG, "已补发 %d 条 ST7789V vendor 初始化命令",
             (int)(sizeof(s_vendor_init) / sizeof(s_vendor_init[0])));
#endif

    ESP_LOGI(TAG, "ST7789 就绪：%d x %d，SPI %d MHz，mode %d，DC%s，反色 %d，%s字节序",
             s_w, s_h, (int)(LCD_SPI_CLK_HZ / 1000000), LCD_SPI_MODE,
             LCD_DC_HIGH_ON_CMD ? "反相" : "常规", LCD_INVERT_COLOR,
             LCD_DATA_LITTLE_ENDIAN ? "小端" : "大端");

    /* 背光慢慢亮，顺便验证 BL 这根线通不通 */
    for (int p = 0; p <= LCD_BL_DEFAULT_PCT; p += 10) {
        lcd_set_backlight(p);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    lcd_set_backlight(LCD_BL_DEFAULT_PCT);

    return ESP_OK;
}

int lcd_width(void)  { return s_w; }
int lcd_height(void) { return s_h; }

void lcd_set_backlight(int percent)
{
    if (!s_backlight_ready) {
        return;
    }
    if (percent < 0)   percent = 0;
    if (percent > 100) percent = 100;

    const uint32_t max_duty = (1u << 10) - 1;                 /* 10bit */
    const uint32_t duty = (uint32_t)((max_duty * (uint32_t)percent) / 100u);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LCD_BL_LEDC_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LCD_BL_LEDC_CHANNEL);
}

void lcd_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (s_panel == NULL || w <= 0 || h <= 0) {
        return;
    }

    /* 裁剪到屏幕内 */
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > s_w) { w = s_w - x; }
    if (y + h > s_h) { h = s_h - y; }
    if (w <= 0 || h <= 0) {
        return;
    }

    /* 按行分块，一块一次 DMA，中间不重新分配内存 */
    for (int done = 0; done < h; done += LCD_CHUNK_LINES) {
        int lines = h - done;
        if (lines > LCD_CHUNK_LINES) {
            lines = LCD_CHUNK_LINES;
        }
        const int count = lines * w;
        for (int i = 0; i < count; i++) {
            s_buf[i] = color;
        }
        esp_lcd_panel_draw_bitmap(s_panel, x, y + done, x + w, y + done + lines, s_buf);
    }
}

void lcd_fill(uint16_t color)
{
    lcd_fill_rect(0, 0, s_w, s_h, color);
}

void lcd_frame(int x, int y, int w, int h, int thickness, uint16_t color)
{
    if (thickness <= 0) {
        return;
    }
    lcd_fill_rect(x, y, w, thickness, color);                           /* 上 */
    lcd_fill_rect(x, y + h - thickness, w, thickness, color);           /* 下 */
    lcd_fill_rect(x, y, thickness, h, color);                           /* 左 */
    lcd_fill_rect(x + w - thickness, y, thickness, h, color);           /* 右 */
}

esp_err_t lcd_blit(int x0, int y0, int w, int h, const uint16_t *data)
{
    if (s_panel == NULL || data == NULL || w <= 0 || h <= 0) {
        return ESP_ERR_INVALID_STATE;
    }
    if (w > LCD_BUF_MAX_W) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 一次 DMA 最多 LCD_BUF_MAX_W * LCD_CHUNK_LINES 像素，按行切 */
    int rows = (LCD_BUF_MAX_W * LCD_CHUNK_LINES) / w;
    if (rows <= 0) {
        rows = 1;
    }

    for (int done = 0; done < h; done += rows) {
        int n = h - done;
        if (n > rows) {
            n = rows;
        }
        const esp_err_t err = esp_lcd_panel_draw_bitmap(
            s_panel, x0, y0 + done, x0 + w, y0 + done + n,
            data + (size_t)done * (size_t)w);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

/* ========================================================================= */
/* 硬件探测（不用万用表，看屏幕就知道哪根线没接对）                          */
/* ========================================================================= */

void lcd_hw_probe(void)
{
    if (s_panel == NULL) {
        return;
    }

    ESP_LOGI(TAG, "=========== 硬件探测开始 ===========");

    /* ---- 探测 1：BL 是不是真的在 IO9 上 ----
     * 整块屏变黑 = 背光确实由 IO9 控制；
     * 一直是白 = 屏的背光根本没经过 IO9（多半直连 3.3V）。 */
    if (LCD_PIN_BL >= 0) {
        ESP_LOGI(TAG, "[探测1] 关背光 1 秒 —— 屏幕应当**完全没光**（全黑，不是变暗）");
        lcd_set_backlight(0);
        vTaskDelay(pdMS_TO_TICKS(1000));
        lcd_set_backlight(LCD_BL_DEFAULT_PCT);
        vTaskDelay(pdMS_TO_TICKS(600));
        ESP_LOGI(TAG, "[探测1] 结束。还是一直白 = 背光不受 IO9 控制");
    } else {
        ESP_LOGW(TAG, "[探测1] 跳过：背光脚配成了 NC（直连 3.3V）");
    }

    /* ---- 探测 2：RST 是不是真的接到屏的 RESET 脚 ----
     * 拉低 RST 会让屏进复位态，通常能看到闪一下/花一下；
     * 如果 IO10 实际接的是背光，那就会看到**背光跟着闪三下**（说明 BL/RST 接反了）。 */
    if (LCD_PIN_RST >= 0) {
        ESP_LOGI(TAG, "[探测2] 拉低 RST 三次 —— 屏幕（或背光）应当闪三下");
        for (int i = 0; i < 3; i++) {
            gpio_set_level(LCD_PIN_RST, 0);
            vTaskDelay(pdMS_TO_TICKS(300));
            gpio_set_level(LCD_PIN_RST, 1);
            vTaskDelay(pdMS_TO_TICKS(400));
        }
        if (panel_bringup() != ESP_OK) {
            ESP_LOGE(TAG, "探测2 后重新初始化失败");
        }
        ESP_LOGI(TAG, "[探测2] 结束。三次都没闪 = RST 没接到屏的 RESET 脚");
    } else {
        ESP_LOGW(TAG, "[探测2] 跳过：RST 脚配成了 NC（软复位）");
    }

    /* ---- 探测 3：命令通路 ----
     * 先写满红色再 DISPOFF。命令能进屏的话，灭屏时画面必然变化。 */
    ESP_LOGI(TAG, "[探测3] 写满红色后灭屏 1 秒 —— 屏幕应当明显变一次");
    lcd_fill(LCD_RED);
    vTaskDelay(pdMS_TO_TICKS(600));
    esp_lcd_panel_disp_on_off(s_panel, false);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_lcd_panel_disp_on_off(s_panel, true);
    vTaskDelay(pdMS_TO_TICKS(400));
    ESP_LOGI(TAG, "[探测3] 结束。一直没变化 = 命令没进屏（DC 或 CS 没接对）");
    ESP_LOGI(TAG, "=========== 硬件探测结束 ===========");
}

/* ========================================================================= */
/* 自检图案                                                                  */
/* ========================================================================= */

void lcd_test_run(void)
{
    if (s_panel == NULL) {
        ESP_LOGE(TAG, "屏幕没初始化成功，跳过自检");
        return;
    }

    ESP_LOGI(TAG, "========== 屏幕自检开始 ==========");

    /* ---- 0. 硬件探测：先判定是背光、复位还是数据线的问题 ---- */
    lcd_hw_probe();

    /* ---- 1. 纯色：先确认"有没有画面 + 反没反色" ---- */
    static const struct {
        uint16_t    color;
        const char *name;
    } solid[] = {
        { LCD_RED,   "红" },
        { LCD_GREEN, "绿" },
        { LCD_BLUE,  "蓝" },
        { LCD_WHITE, "白" },
        { LCD_BLACK, "黑" },
    };

    const int64_t t0 = esp_timer_get_time();
    for (int i = 0; i < 5; i++) {
        ESP_LOGI(TAG, "[纯色 %d/5] 整屏%s（600ms）—— 屏上应只剩这一种颜色",
                 i + 1, solid[i].name);
        lcd_fill(solid[i].color);
        vTaskDelay(pdMS_TO_TICKS(600));
    }
    const int64_t spent_ms = (esp_timer_get_time() - t0) / 1000;
    ESP_LOGI(TAG, "5 次整屏共 %lld ms（含 3000ms 延时）-> 单次刷屏约 %lld ms",
             (long long)spent_ms, (long long)((spent_ms - 3000) / 5));

    /* ---- 2. 八色竖条：看 RGB 通道顺序 ---- */
    ESP_LOGI(TAG, "[八色竖条] 左起：红 绿 蓝 黄 青 紫 白 黑");
    static const uint16_t bars[8] = {
        LCD_RED, LCD_GREEN, LCD_BLUE, LCD_YELLOW,
        LCD_CYAN, LCD_MAGENTA, LCD_WHITE, LCD_BLACK,
    };
    const int seg = s_w / 8;
    for (int i = 0; i < 8; i++) {
        lcd_fill_rect(i * seg, 0, seg, s_h, bars[i]);
    }
    vTaskDelay(pdMS_TO_TICKS(1500));

    /* ---- 3. 棋盘格：像素错位 / 丢行 / 撕裂会立刻露出来 ---- */
    ESP_LOGI(TAG, "[棋盘格] 16px 黑白方格——边界应当笔直，不该有斜边或错位");
    lcd_fill(LCD_BLACK);
    for (int y = 0; y < s_h; y += 16) {
        for (int x = 0; x < s_w; x += 16) {
            if ((((x / 16) + (y / 16)) & 1) == 0) {
                continue;
            }
            lcd_fill_rect(x, y, 16, 16, LCD_WHITE);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(1500));

    /* ---- 4. 定格判读图 ---- */
    lcd_fill(LCD_BLACK);
    lcd_frame(0, 0, s_w, s_h, 4, LCD_WHITE);

    /* 四角不同颜色：一眼看出屏幕装反/旋转错 */
    const int corner = 24;
    lcd_fill_rect(0, 0, corner, corner, LCD_RED);                       /* 左上 红 */
    lcd_fill_rect(s_w - corner, 0, corner, corner, LCD_GREEN);          /* 右上 绿 */
    lcd_fill_rect(0, s_h - corner, corner, corner, LCD_BLUE);           /* 左下 蓝 */
    lcd_fill_rect(s_w - corner, s_h - corner, corner, corner, LCD_YELLOW); /* 右下 黄 */

    /* 中心十字 + 同心框 */
    lcd_fill_rect(0, s_h / 2, s_w, 1, LCD_WHITE);
    lcd_fill_rect(s_w / 2, 0, 1, s_h, LCD_WHITE);
    lcd_frame(s_w / 4, s_h / 4, s_w / 2, s_h / 2, 1, LCD_GRAY);

    /* 底部灰阶条：验亮度分级（应能数出 8 级） */
    for (int i = 0; i < 8; i++) {
        const int v = i * 36;
        lcd_fill_rect(i * (s_w / 8), s_h - 20, s_w / 8, 20, LCD_RGB565(v, v, v));
    }

    ESP_LOGI(TAG, "========== 自检完成，屏上定格 ==========");
    ESP_LOGI(TAG, "判读（先看三段探测各自有没有反应，再决定动哪个宏）：");
    ESP_LOGI(TAG, "  探测1 屏幕没变黑   -> BL 没走 IO9：查 BL 线，或屏上的 BL 直接接在 3.3V");
    ESP_LOGI(TAG, "  探测2 背光闪三下   -> BL 和 RST 接反了：把 LCD_PIN_BL / LCD_PIN_RST 对调");
    ESP_LOGI(TAG, "  探测2、3 全无反应   -> 命令没进屏：量 DC(IO11)/CS(IO12) 通断；"
                  "再试 LCD_SPI_MODE=3、LCD_DC_HIGH_ON_CMD=1");
    ESP_LOGI(TAG, "  探测正常但一直白   -> 数据线：LCD_DATA_LITTLE_ENDIAN 反过来试；量 MOSI(IO13)");
    ESP_LOGI(TAG, "  画面整体反相       -> LCD_INVERT_COLOR 改 0");
    ESP_LOGI(TAG, "  红蓝互换 / 发紫    -> LCD_DATA_LITTLE_ENDIAN 改 0");
    ESP_LOGI(TAG, "  图案转了 90/180°    -> LCD_ROTATION 依次试 1 / 2 / 3");
    ESP_LOGI(TAG, "  花屏 / 竖条 / 断带 -> LCD_SPI_CLK_HZ 降到 26MHz 或 20MHz");
}
