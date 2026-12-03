/*
 * 纯电机控制器 + ST7735S 中文彩屏参数页（裸机，无小智/WiFi/语音/音频/舵机）
 *
 * 流程：按下启动键 → 等待 1 秒 → 电机旋转 → 到设定时间 或 霍尔次数到 即停。
 *   无霍尔时以旋转时间为准；霍尔次数设 0 表示不计数、纯定时停机。
 *
 * 界面（对照原版参数页）：
 *   标题“模式 调节”；三行竖排卡片：电机速度 / 旋转时间 / 霍尔次数
 *   EC11 按下 = 上下切换光标选择参数项；旋转 = 更改当前选中项数值。
 *
 * 引脚定义（与原固件保持一致）：
 *   屏 ST7735S：SCK=13 MOSI=14 RST=15 DC=17 CS=21 背光=40
 *   电机 PWM GPIO8；AIN1=9 AIN2=10 STBY=11
 *   霍尔 GPIO42；启动键 GPIO4；指示灯 GPIO16
 *   EC11 A相=5 B相=6 按下=7
 */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <driver/spi_master.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_io_spi.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <nvs_flash.h>
#include <string.h>
#include "font_cn.h"

static const char* TAG = "Scraper";

/* ---------- 屏幕引脚 ---------- */
#define LCD_SCK_GPIO   13
#define LCD_MOSI_GPIO  14
#define LCD_CS_GPIO    21
#define LCD_DC_GPIO    17
#define LCD_RST_GPIO   15
#define LCD_BL_GPIO    40
#define LCD_W          128
#define LCD_H          160

/* ---------- 控制引脚 ---------- */
#define MOTOR_PWM_GPIO    8
#define MOTOR_AIN1_GPIO   9
#define MOTOR_AIN2_GPIO   10
#define MOTOR_STBY_GPIO   11
#define HALL_GPIO         42
#define START_BUTTON_GPIO 4
#define BUTTON_LED_GPIO   16
#define ENC_A_GPIO        5
#define ENC_B_GPIO        6
#define ENC_SW_GPIO       7

/* ---------- 阶段 ---------- */
enum {
    PK_IDLE = 0,
    PK_DELAY,        /* 按下后等待 1 秒再启动电机 */
    PK_MOTOR_RUN
};

/* ---------- 参数 ---------- */
static int motor_speed_  = 60;   /* 电机速度 % */
static int run_time_s_   = 3;    /* 旋转时间 秒 */
static int hall_target_  = 3;    /* 霍尔次数，0=不计数，纯定时停机 */
static int edit_mode_   = 0;    /* 0=电机速 1=旋转时间 2=霍尔次数 */

/* ---------- NVS 参数掉电保存 ---------- */
#define NVS_NS "scraper"

static int nvs_load_i(const char* key, int def) {
    nvs_handle_t h;
    int v = def;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_get_i32(h, key, (int32_t*)&v) != ESP_OK) v = def;
        nvs_close(h);
    }
    return v;
}

static void nvs_save_i(const char* key, int v) {
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_i32(h, key, v);
        nvs_commit(h);
        nvs_close(h);
    }
}

static void nvs_save_all(void) {
    nvs_save_i("motor", motor_speed_);
    nvs_save_i("time", run_time_s_);
    nvs_save_i("hall", hall_target_);
}

/* ---------- 运行状态 ---------- */
static volatile int phase_ = PK_IDLE;
static uint32_t phase_t_ = 0;

static volatile long hall_count_ = 0;
static volatile long hall_total_ = 0;
static volatile int64_t hall_last_us_ = 0;

static volatile bool start_pressed_ = false;
static volatile int64_t start_btn_us_ = 0;
static volatile bool enc_pressed_ = false;
static volatile int64_t enc_sw_last_us_ = 0;
static volatile int enc_ticks_ = 0;
static volatile uint8_t enc_state_ = 0;

static uint32_t btn_last_ms_ = 0;
static uint32_t mode_switch_ms_ = 0;
static int32_t enc_acc_ = 0;

static char screen_msg_[32] = "待机";

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static int clamp_i(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ================= 屏幕驱动 ================= */

static esp_lcd_panel_io_handle_t lcd_io_ = NULL;
static uint16_t lcd_fb_[LCD_W * LCD_H];
static uint8_t  lcd_tx_[LCD_W * LCD_H * 2];

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

/* 按 alpha(0..15) 把 fg 混到 bg 上 */
static uint16_t blend565(uint16_t fg, uint16_t bg, int a) {
    int fr = (fg >> 11) & 0x1F, fg_ = (fg >> 5) & 0x3F, fb = fg & 0x1F;
    int br = (bg >> 11) & 0x1F, bg_ = (bg >> 5) & 0x3F, bb = bg & 0x1F;
    fr  = (fr  * a + br  * (15 - a) + 7) / 15;
    fg_ = (fg_ * a + bg_ * (15 - a) + 7) / 15;
    fb  = (fb  * a + bb  * (15 - a) + 7) / 15;
    return (uint16_t)((fr << 11) | (fg_ << 5) | fb);
}

/* 原版参数页配色 */
#define C_BG       rgb565(6, 20, 32)      /* 0x061420 深蓝底 */
#define C_TITLE    rgb565(127, 227, 255)   /* 0x7FE3FF 标题青 */
#define C_CARD_SEL rgb565(99, 224, 255)    /* 0x63E0FF 选中卡片 */
#define C_CARD_BG  rgb565(28, 127, 166)    /* 0x1C7FA6 未选卡片 */
#define C_BRD_SEL  rgb565(255, 255, 255)    /* 选中白边 */
#define C_BRD_BG   rgb565(10, 42, 58)      /* 未选描边 */
#define C_TXT_SEL  rgb565(0, 16, 24)       /* 选中深色字 */
#define C_TXT_BG   rgb565(216, 246, 255)   /* 未选浅色字 */
#define C_WHITE    0xFFFF

static void lcd_cmd(uint8_t cmd, const void* data, size_t len) {
    esp_lcd_panel_io_tx_param(lcd_io_, cmd, data, len);
}

static void lcd_set_window(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
    uint8_t d[4] = {0, x0, 0, x1};
    lcd_cmd(0x2A, d, 4);
    uint8_t e[4] = {0, y0, 0, y1};
    lcd_cmd(0x2B, e, 4);
}

static void lcd_flush(void) {
    lcd_set_window(0, 0, LCD_W - 1, LCD_H - 1);
    int n = LCD_W * LCD_H;
    for (int i = 0; i < n; i++) {
        uint16_t c = lcd_fb_[i];
        lcd_tx_[i * 2]     = (uint8_t)(c >> 8);
        lcd_tx_[i * 2 + 1] = (uint8_t)(c & 0xFF);
    }
    esp_lcd_panel_io_tx_color(lcd_io_, 0x2C, lcd_tx_, sizeof(lcd_tx_));
}

static void lcd_clear(uint16_t color) {
    for (int i = 0; i < LCD_W * LCD_H; i++) lcd_fb_[i] = color;
}

static void lcd_pixel(int x, int y, uint16_t color) {
    if (x < 0 || x >= LCD_W || y < 0 || y >= LCD_H) return;
    lcd_fb_[y * LCD_W + x] = color;
}

static void fill_rect(int x, int y, int w, int h, uint16_t color) {
    for (int r = 0; r < h; r++)
        for (int c = 0; c < w; c++)
            lcd_pixel(x + c, y + r, color);
}

static void border_rect(int x, int y, int w, int h, uint16_t color, int th) {
    for (int t = 0; t < th; t++) {
        for (int c = 0; c < w; c++) {
            lcd_pixel(x + c, y + t, color);
            lcd_pixel(x + c, y + h - 1 - t, color);
        }
        for (int r = 0; r < h; r++) {
            lcd_pixel(x + t, y + r, color);
            lcd_pixel(x + w - 1 - t, y + r, color);
        }
    }
}

/* ---------- 中文字模渲染 ---------- */

static int cn_lookup(uint32_t cp) {
    for (int i = 0; i < FONT_CN_GLYPHS; i++)
        if (cn_cp[i] == cp) return i;
    return -1;
}

static uint32_t utf8_next(const char** p) {
    const uint8_t* s = (const uint8_t*)*p;
    uint8_t c = s[0];
    uint32_t cp; int len;
    if (c < 0x80) { cp = c; len = 1; }
    else if ((c & 0xE0) == 0xC0) { cp = c & 0x1F; len = 2; }
    else if ((c & 0xF0) == 0xE0) { cp = c & 0x0F; len = 3; }
    else { cp = c; len = 1; }
    for (int i = 1; i < len; i++) cp = (cp << 6) | (s[i] & 0x3F);
    *p = (const char*)(s + len);
    return cp;
}

static int cn_text_width(const char* s) {
    int w = 0;
    while (*s) {
        uint32_t cp = utf8_next(&s);
        int g = cn_lookup(cp);
        if (g >= 0) w += cn_w[g] + 1;
    }
    return w;
}

static void cn_draw_glyph(int x, int y, uint32_t cp, uint16_t fg, uint16_t bg) {
    int g = cn_lookup(cp);
    if (g < 0) return;
    int w = cn_w[g], h = cn_h[g];
    int rowbytes = (w + 1) / 2;
    for (int r = 0; r < h; r++) {
        for (int c = 0; c < w; c++) {
            uint8_t byte = cn_bitmap[cn_off[g] + r * rowbytes + c / 2];
            int a = (c & 1) ? (byte & 0x0F) : (byte >> 4);
            if (a == 0) continue;
            lcd_pixel(x + c, y + r, a == 15 ? fg : blend565(fg, bg, a));
        }
    }
}

static void cn_text(int x, int y, const char* s, uint16_t fg, uint16_t bg) {
    while (*s) {
        uint32_t cp = utf8_next(&s);
        int g = cn_lookup(cp);
        if (g >= 0) {
            cn_draw_glyph(x, y, cp, fg, bg);
            x += cn_w[g] + 1;
        }
    }
}

/* ================= 界面绘制 ================= */

#define CARD_X    5
#define CARD_W    118
#define CARD_H    32
#define CARD_Y0   21
#define CARD_DY   34

static void draw_card(int idx, int sel, const char* text) {
    int y = CARD_Y0 + idx * CARD_DY;
    uint16_t bg   = sel ? C_CARD_SEL : C_CARD_BG;
    uint16_t brd  = sel ? C_BRD_SEL  : C_BRD_BG;
    uint16_t fg   = sel ? C_TXT_SEL  : C_TXT_BG;
    fill_rect(CARD_X, y, CARD_W, CARD_H, bg);
    border_rect(CARD_X, y, CARD_W, CARD_H, brd, 2);
    int tw = cn_text_width(text);
    int tx = CARD_X + (CARD_W - tw) / 2;
    int ty = y + (CARD_H - FONT_CN_LINE_H) / 2;
    cn_text(tx, ty, text, fg, bg);
}

static void screen_refresh(void) {
    lcd_clear(C_BG);

    /* 标题居中 */
    const char* title = "模式 调节";
    int tw = cn_text_width(title);
    cn_text((LCD_W - tw) / 2, 3, title, C_TITLE, C_BG);

    char line[32];
    snprintf(line, sizeof(line), "电机速度 %d%%", motor_speed_);
    draw_card(0, edit_mode_ == 0, line);

    snprintf(line, sizeof(line), "旋转时间 %d 秒", run_time_s_);
    draw_card(1, edit_mode_ == 1, line);

    snprintf(line, sizeof(line), "霍尔 %d 次", hall_target_);
    draw_card(2, edit_mode_ == 2, line);

    lcd_flush();
}

/* ================= 中断 ================= */

static void start_btn_isr(void* arg) {
    (void)arg;
    /* 先确认引脚确实为低，滤除边沿毛刺；长按键抖动做 80ms 去抖 */
    if (gpio_get_level(START_BUTTON_GPIO) != 0) return;
    int64_t now = esp_timer_get_time();
    if (now - start_btn_us_ < 80000) return;
    start_btn_us_ = now;
    start_pressed_ = true;
}

static void enc_sw_isr(void* arg) {
    (void)arg;
    if (gpio_get_level(ENC_SW_GPIO) != 0) return;
    int64_t now = esp_timer_get_time();
    if (now - enc_sw_last_us_ < 50000) return;
    enc_sw_last_us_ = now;
    enc_pressed_ = true;
}

static const int8_t ENC_TBL[16] = {
    0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0
};

static void enc_isr(void* arg) {
    (void)arg;
    uint8_t s = (uint8_t)((gpio_get_level(ENC_A_GPIO) << 1) | gpio_get_level(ENC_B_GPIO));
    enc_state_ = (uint8_t)(((enc_state_ << 2) | s) & 0x0F);
    enc_ticks_ += ENC_TBL[enc_state_];
}

static void hall_isr(void* arg) {
    (void)arg;
    int64_t now = esp_timer_get_time();
    if (now - hall_last_us_ < 2000) return;
    hall_last_us_ = now;
    hall_count_++;
    hall_total_++;
}

/* ================= 电机 ================= */

static void motor_on(int pct) {
    gpio_set_level(MOTOR_STBY_GPIO, 1);
    gpio_set_level(MOTOR_AIN1_GPIO, 1);
    gpio_set_level(MOTOR_AIN2_GPIO, 0);
    uint32_t duty = (uint32_t)(clamp_i(pct, 0, 100) * 1023 / 100);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
}

static void motor_off(void) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_1);
    gpio_set_level(MOTOR_AIN1_GPIO, 1);
    gpio_set_level(MOTOR_AIN2_GPIO, 1);
}

/* ================= 启停 ================= */

static bool start(void) {
    if (phase_ != PK_IDLE) {
        ESP_LOGW(TAG, "已经在运行中，忽略本次开始指令");
        return false;
    }
    hall_count_ = 0;
    hall_last_us_ = esp_timer_get_time();
    phase_ = PK_DELAY;
    phase_t_ = now_ms();
    snprintf(screen_msg_, sizeof(screen_msg_), "运行");
    ESP_LOGI(TAG, "开始循环（START），1 秒后启动电机 速度=%d%% 时间=%d 秒 霍尔目标=%d",
             motor_speed_, run_time_s_, hall_target_);
    return true;
}

static void stop(void) {
    motor_off();
    phase_ = PK_IDLE;
    snprintf(screen_msg_, sizeof(screen_msg_), "停止");
    ESP_LOGI(TAG, "停止（STOP），电机断电");
}

/* ================= 旋钮调参 ================= */

static void set_param(const char* name, int v) {
    if (!strcmp(name, "motor")) motor_speed_ = clamp_i(v, 5, 100);
    else if (!strcmp(name, "time")) run_time_s_ = clamp_i(v, 1, 60);
    else if (!strcmp(name, "hall")) hall_target_ = clamp_i(v, 0, 999);
}

static void handle_encoder(void) {
    int32_t raw = enc_ticks_;
    enc_ticks_ = 0;
    enc_acc_ += raw;
    int steps = enc_acc_ / 4;
    if (steps == 0) return;
    enc_acc_ -= steps * 4;

    switch (edit_mode_) {
        case 0: set_param("motor", motor_speed_ + steps * 5); break;
        case 1: set_param("time", run_time_s_ + steps); break;
        case 2: set_param("hall", hall_target_ + steps); break;
    }
    nvs_save_all();   /* 改完即落盘，掉电不丢 */
    ESP_LOGI(TAG, "旋钮调整 模式=%d 电机速=%d 时间=%d 霍尔=%d",
             edit_mode_, motor_speed_, run_time_s_, hall_target_);
}

/* ================= 状态机 ================= */

static void state_machine(uint32_t now) {
    switch (phase_) {
        case PK_IDLE:
            break;

        case PK_DELAY:
            /* 按下后等待 1 秒再启动 */
            if (now - phase_t_ >= 1000) {
                motor_on(motor_speed_);
                phase_ = PK_MOTOR_RUN;
                phase_t_ = now;
                ESP_LOGI(TAG, "阶段：电机启动 速度=%d%% 定时=%d 秒 霍尔目标=%d",
                         motor_speed_, run_time_s_, hall_target_);
            }
            break;

        case PK_MOTOR_RUN: {
            bool time_done = (now - phase_t_) >= (uint32_t)run_time_s_ * 1000;
            bool hall_done = hall_target_ > 0 && hall_count_ >= hall_target_;
            if (time_done || hall_done) {
                motor_off();
                phase_ = PK_IDLE;
                snprintf(screen_msg_, sizeof(screen_msg_), "完成");
                ESP_LOGI(TAG, "阶段：电机停止 已计霍尔=%ld 次（%s）",
                         hall_count_, hall_done ? "hall done" : "time done");
            }
            break;
        }

        default:
            phase_ = PK_IDLE;
            break;
    }
}

/* ================= 初始化 ================= */

static void init_gpio(void) {
    gpio_config_t out = {};
    out.mode = GPIO_MODE_OUTPUT;
    out.pin_bit_mask = (1ULL << MOTOR_AIN1_GPIO) | (1ULL << MOTOR_AIN2_GPIO) |
                       (1ULL << MOTOR_STBY_GPIO) | (1ULL << BUTTON_LED_GPIO);
    gpio_config(&out);
    gpio_set_level(MOTOR_STBY_GPIO, 1);
    gpio_set_level(MOTOR_AIN1_GPIO, 1);
    gpio_set_level(MOTOR_AIN2_GPIO, 1);

    gpio_config_t in = {};
    in.mode = GPIO_MODE_INPUT;
    in.pull_up_en = GPIO_PULLUP_ENABLE;
    in.pin_bit_mask = (1ULL << START_BUTTON_GPIO) | (1ULL << ENC_A_GPIO) |
                       (1ULL << ENC_B_GPIO) | (1ULL << ENC_SW_GPIO) | (1ULL << HALL_GPIO);
    gpio_config(&in);

    gpio_install_isr_service(0);
    gpio_set_intr_type(START_BUTTON_GPIO, GPIO_INTR_NEGEDGE);
    gpio_isr_handler_add(START_BUTTON_GPIO, start_btn_isr, NULL);
    gpio_set_intr_type(ENC_SW_GPIO, GPIO_INTR_NEGEDGE);
    gpio_isr_handler_add(ENC_SW_GPIO, enc_sw_isr, NULL);
    gpio_set_intr_type(HALL_GPIO, GPIO_INTR_POSEDGE);
    gpio_isr_handler_add(HALL_GPIO, hall_isr, NULL);
    gpio_set_intr_type(ENC_A_GPIO, GPIO_INTR_ANYEDGE);
    gpio_isr_handler_add(ENC_A_GPIO, enc_isr, NULL);
    gpio_set_intr_type(ENC_B_GPIO, GPIO_INTR_ANYEDGE);
    gpio_isr_handler_add(ENC_B_GPIO, enc_isr, NULL);
}

static void init_pwm(void) {
    ledc_timer_config_t mt = {};
    mt.speed_mode = LEDC_LOW_SPEED_MODE;
    mt.duty_resolution = LEDC_TIMER_10_BIT;
    mt.timer_num = LEDC_TIMER_1;
    mt.freq_hz = 20000;
    mt.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&mt);

    ledc_channel_config_t mc = {};
    mc.gpio_num = MOTOR_PWM_GPIO;
    mc.speed_mode = LEDC_LOW_SPEED_MODE;
    mc.channel = LEDC_CHANNEL_1;
    mc.timer_sel = LEDC_TIMER_1;
    mc.duty = 0;
    mc.hpoint = 0;
    ledc_channel_config(&mc);

    motor_off();
}

static void lcd_init(void) {
    /* 背光 */
    gpio_config_t bl = {};
    bl.pin_bit_mask = 1ULL << LCD_BL_GPIO;
    bl.mode = GPIO_MODE_OUTPUT;
    gpio_config(&bl);
    gpio_set_level(LCD_BL_GPIO, 0);   /* 背光推迟到首帧刷完再开，避免冷启动白屏 */

    /* 等面板电源轨稳定，避免冷启动时初始化命令被丢掉 */
    vTaskDelay(pdMS_TO_TICKS(300));

    /* RST：先拉低 200ms 再释放，高电平保持 200ms 等面板内部复位完成 */
    gpio_config_t rst = {};
    rst.pin_bit_mask = 1ULL << LCD_RST_GPIO;
    rst.mode = GPIO_MODE_OUTPUT;
    gpio_config(&rst);
    gpio_set_level(LCD_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(200));
    gpio_set_level(LCD_RST_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(200));

    /* SPI 总线（DMA 自动通道） */
    spi_bus_config_t bus = {};
    bus.mosi_io_num = LCD_MOSI_GPIO;
    bus.miso_io_num = -1;
    bus.sclk_io_num = LCD_SCK_GPIO;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = sizeof(lcd_tx_);
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO));

    /* 面板 IO（与原固件 esp_lcd_new_panel_io_spi 一致） */
    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.cs_gpio_num = LCD_CS_GPIO;
    io_cfg.dc_gpio_num = LCD_DC_GPIO;
    io_cfg.spi_mode = 0;
    io_cfg.pclk_hz = 4 * 1000 * 1000;
    io_cfg.trans_queue_depth = 10;
    io_cfg.lcd_cmd_bits = 8;
    io_cfg.lcd_param_bits = 8;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(SPI3_HOST, &io_cfg, &lcd_io_));
    vTaskDelay(pdMS_TO_TICKS(10));

    /* ST7735S 初始化序列（取自原固件已验证的 t5_init） */
    const uint8_t fr1[] = {0x05, 0x3C, 0x3C};
    const uint8_t fr3[] = {0x05, 0x3C, 0x3C, 0x05, 0x3C, 0x3C};
    const uint8_t b4[]  = {0x03};
    const uint8_t pw1[] = {0xA4, 0x04, 0x84};
    const uint8_t pw2[] = {0xC8};
    const uint8_t pw3[] = {0x0D, 0x00};
    const uint8_t pw4[] = {0x8D, 0x2A};
    const uint8_t pw5[] = {0x8D, 0xEE};
    const uint8_t vm1[] = {0x1D};
    const uint8_t gmp[] = {0x0C, 0x0A, 0x06, 0x00, 0x1A, 0x11, 0x0B, 0x0A,
                           0x0B, 0x0C, 0x19, 0x33, 0x00, 0x06, 0x02, 0x10};
    const uint8_t gmn[] = {0x0D, 0x0F, 0x03, 0x00, 0x11, 0x0A, 0x06, 0x08,
                           0x09, 0x0D, 0x1C, 0x3A, 0x00, 0x09, 0x07, 0x10};

    lcd_cmd(0x01, NULL, 0); vTaskDelay(pdMS_TO_TICKS(200));
    lcd_cmd(0x11, NULL, 0); vTaskDelay(pdMS_TO_TICKS(500));
    lcd_cmd(0xB1, fr1, 3);
    lcd_cmd(0xB2, fr1, 3);
    lcd_cmd(0xB3, fr3, 6);
    lcd_cmd(0xB4, b4, 1);
    lcd_cmd(0xC0, pw1, 3);
    lcd_cmd(0xC1, pw2, 1);
    lcd_cmd(0xC2, pw3, 2);
    lcd_cmd(0xC3, pw4, 2);
    lcd_cmd(0xC4, pw5, 2);
    lcd_cmd(0xC5, vm1, 1);
    lcd_cmd(0x21, NULL, 0);
    uint8_t mad[] = {0xC8}; lcd_cmd(0x36, mad, 1);
    uint8_t col[] = {0x05}; lcd_cmd(0x3A, col, 1);
    lcd_cmd(0xE0, gmp, 16);
    lcd_cmd(0xE1, gmn, 16);
    lcd_cmd(0x13, NULL, 0); vTaskDelay(pdMS_TO_TICKS(20));
    lcd_cmd(0x29, NULL, 0); vTaskDelay(pdMS_TO_TICKS(150));

    lcd_clear(C_BG);
    lcd_flush();
    vTaskDelay(pdMS_TO_TICKS(50));
    lcd_flush();   /* 冷启动后再补一帧，确保面板显存被正确锁存 */
    gpio_set_level(LCD_BL_GPIO, 1);   /* 首帧就绪后再点亮背光 */
    ESP_LOGI(TAG, "[LCD] ST7735S ready");
}

static void controller_task(void* arg) {
    (void)arg;
    uint32_t led_t = 0, hb_t = 0;
    ESP_LOGI(TAG, "[启动] 纯电机控制器就绪 电机速=%d 时间=%d 霍尔=%d",
             motor_speed_, run_time_s_, hall_target_);

    while (true) {
        uint32_t now = now_ms();

        if (now - hb_t > 1000) {
            hb_t = now;
            ESP_LOGI(TAG, "心跳 阶段=%d 霍尔=%ld/%d 电平=%d",
                     phase_, hall_count_, hall_target_, gpio_get_level(HALL_GPIO));
        }

        if (start_pressed_) {
            start_pressed_ = false;
            /* 二次确认：引脚仍为低才是真按下，滤除毛刺误触发 */
            if (gpio_get_level(START_BUTTON_GPIO) != 0) {
                ESP_LOGW(TAG, "启动键电平已恢复高，丢弃抖动触发");
            } else if (now - btn_last_ms_ >= 400) {
                btn_last_ms_ = now;
                if (start()) ESP_LOGI(TAG, "开始电机");
                else { stop(); ESP_LOGI(TAG, "已停止"); }
            }
        }

        if (enc_pressed_) {
            enc_pressed_ = false;
            if (now - mode_switch_ms_ >= 250) {
                mode_switch_ms_ = now;
                edit_mode_ = (edit_mode_ + 1) % 3;
                ESP_LOGI(TAG, "切换光标到参数项=%d", edit_mode_);
            }
        }

        handle_encoder();
        state_machine(now);

        if (now - led_t > 500) {
            led_t = now;
            if (phase_ == PK_IDLE)
                gpio_set_level(BUTTON_LED_GPIO, gpio_get_level(BUTTON_LED_GPIO) ? 0 : 1);
            else
                gpio_set_level(BUTTON_LED_GPIO, 1);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* 屏幕刷新独立任务：整屏 SPI 刷新不占用控制循环，避免按键/电机被阻塞 */
static void lcd_task(void* arg) {
    (void)arg;
    while (true) {
        screen_refresh();
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}

void app_main(void) {
    /* NVS：读取上次保存的参数 */
    esp_err_t nvs_e = nvs_flash_init();
    if (nvs_e == ESP_ERR_NVS_NO_FREE_PAGES || nvs_e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    motor_speed_ = nvs_load_i("motor", 60);
    run_time_s_  = nvs_load_i("time", 3);
    hall_target_ = nvs_load_i("hall", 3);
    ESP_LOGI(TAG, "上电参数 电机速=%d 时间=%d 霍尔=%d",
             motor_speed_, run_time_s_, hall_target_);

    init_gpio();
    init_pwm();
    lcd_init();
    xTaskCreate(controller_task, "scraper", 4096, NULL, 5, NULL);
    xTaskCreate(lcd_task, "scraper_lcd", 4096, NULL, 3, NULL);
}
