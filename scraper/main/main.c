/*
 * 纯刮板控制器 + ST7735S 简单文字屏
 * 去掉小智 / WiFi / 云端 / 语音 / 音频。
 *
 * 引脚定义（与原固件保持一致）：
 *   屏 ST7735S：SCK=13 MOSI=14 RST=15 DC=17 CS=21 背光=40
 *   舵机信号   GPIO18
 *   电机 PWM   GPIO8
 *   AIN1       GPIO9
 *   AIN2       GPIO10
 *   STBY       GPIO11
 *   霍尔信号   GPIO42
 *   启动键     GPIO4  (另一端 GND)
 *   指示灯     GPIO16 (串 220Ω，另一端 GND)
 *   EC11 A相   GPIO5
 *   EC11 B相   GPIO6
 *   EC11 按下  GPIO7
 */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <driver/spi_master.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <string.h>
#include <math.h>
#include "font5x7.h"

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
#define SERVO_GPIO        18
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
    PK_GAP1,
    PK_SERVO_DOWN,
    PK_GAP2,
    PK_MOTOR_RUN,
    PK_GAP3,
    PK_SERVO_UP
};

/* ---------- 参数（原固件默认值） ---------- */
static int down_angle_   = 90;
static int servo_speed_  = 60;
static int motor_speed_  = 60;
static int hall_target_  = 3;
static int edit_mode_     = 0;   /* 0=角度 1=舵速 2=电机速 3=霍尔次数 */

/* ---------- 运行状态 ---------- */
static volatile int phase_ = PK_IDLE;
static uint32_t phase_t_ = 0;

static float servo_pos_ = 0.0f;
static float servo_target_ = 0.0f;
static bool servo_moving_ = false;
static uint32_t servo_last_ms_ = 0;
static float servo_log_pos_ = -999.0f;
static uint32_t servo_log_ms_ = 0;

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

/* 屏幕反馈消息 */
static char screen_msg_[32] = "READY";

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static int clamp_i(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ================= 屏幕驱动 ================= */

static spi_device_handle_t lcd_dev_ = NULL;
static uint16_t lcd_fb_[LCD_W * LCD_H];
static uint8_t  lcd_tx_[LCD_W * LCD_H * 2];

static inline uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}

#define C_BLACK   0x0000
#define C_WHITE   0xFFFF
#define C_RED     rgb565(255, 0, 0)
#define C_GREEN   rgb565(0, 255, 0)
#define C_YELLOW  rgb565(255, 255, 0)
#define C_CYAN    rgb565(0, 255, 255)
#define C_BLUE    rgb565(0, 80, 255)
#define C_GRAY    rgb565(120, 120, 120)

static void lcd_write_cmd(uint8_t cmd) {
    gpio_set_level(LCD_DC_GPIO, 0);
    spi_transaction_t t = {};
    t.length = 8;
    t.tx_buffer = &cmd;
    spi_device_transmit(lcd_dev_, &t);
}

static void lcd_write_data(const void* buf, int len) {
    gpio_set_level(LCD_DC_GPIO, 1);
    spi_transaction_t t = {};
    t.length = len * 8;
    t.tx_buffer = buf;
    spi_device_transmit(lcd_dev_, &t);
}

static void lcd_set_window(uint8_t x0, uint8_t y0, uint8_t x1, uint8_t y1) {
    lcd_write_cmd(0x2A);
    uint8_t d[4] = {0, x0, 0, x1};
    lcd_write_data(d, 4);
    lcd_write_cmd(0x2B);
    uint8_t e[4] = {0, y0, 0, y1};
    lcd_write_data(e, 4);
    lcd_write_cmd(0x2C);
}

static void lcd_flush(void) {
    lcd_set_window(0, 0, LCD_W - 1, LCD_H - 1);
    int n = LCD_W * LCD_H;
    for (int i = 0; i < n; i++) {
        uint16_t c = lcd_fb_[i];
        lcd_tx_[i * 2]     = (uint8_t)(c >> 8);
        lcd_tx_[i * 2 + 1] = (uint8_t)(c & 0xFF);
    }
    lcd_write_data(lcd_tx_, sizeof(lcd_tx_));
}

static void lcd_clear(uint16_t color) {
    for (int i = 0; i < LCD_W * LCD_H; i++) lcd_fb_[i] = color;
}

static void lcd_pixel(int x, int y, uint16_t color) {
    if (x < 0 || x >= LCD_W || y < 0 || y >= LCD_H) return;
    lcd_fb_[y * LCD_W + x] = color;
}

static int glyph_index(char ch) {
    const char* p = strchr(FONT_ORDER, ch);
    return p ? (int)(p - FONT_ORDER) : 0;
}

static void lcd_char(int x, int y, char ch, uint16_t fg, uint16_t bg, int scale) {
    const unsigned char* g = FONT5X7[glyph_index(ch)];
    for (int c = 0; c < FONT_W; c++) {
        for (int r = 0; r < FONT_H; r++) {
            uint16_t color = (g[c] & (1 << r)) ? fg : bg;
            for (int dy = 0; dy < scale; dy++)
                for (int dx = 0; dx < scale; dx++)
                    lcd_pixel(x + c * scale + dx, y + r * scale + dy, color);
        }
    }
}

static int lcd_str(int x, int y, const char* s, uint16_t fg, uint16_t bg, int scale) {
    int cx = x;
    for (; *s; s++) {
        lcd_char(cx, y, *s, fg, bg, scale);
        cx += (FONT_W + 1) * scale;
    }
    return cx;
}

static void lcd_init(void) {
    /* 背光 */
    gpio_config_t bl = {};
    bl.pin_bit_mask = 1ULL << LCD_BL_GPIO;
    bl.mode = GPIO_MODE_OUTPUT;
    gpio_config(&bl);
    gpio_set_level(LCD_BL_GPIO, 1);

    /* RST：高 10ms -> 低 100ms -> 高 200ms（与原驱动一致） */
    gpio_config_t rst = {};
    rst.pin_bit_mask = 1ULL << LCD_RST_GPIO;
    rst.mode = GPIO_MODE_OUTPUT;
    gpio_config(&rst);
    gpio_set_level(LCD_RST_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(LCD_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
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

    spi_device_interface_config_t dev = {};
    dev.spics_io_num = LCD_CS_GPIO;
    dev.clock_speed_hz = 4 * 1000 * 1000;
    dev.mode = 0;
    dev.queue_size = 7;
    ESP_ERROR_CHECK(spi_bus_add_device(SPI3_HOST, &dev, &lcd_dev_));

    /* DC */
    gpio_config_t dc = {};
    dc.pin_bit_mask = 1ULL << LCD_DC_GPIO;
    dc.mode = GPIO_MODE_OUTPUT;
    gpio_config(&dc);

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

    lcd_write_cmd(0x01); vTaskDelay(pdMS_TO_TICKS(200));   /* SWRESET */
    lcd_write_cmd(0x11); vTaskDelay(pdMS_TO_TICKS(500));   /* SLPOUT */
    lcd_write_cmd(0xB1); lcd_write_data(fr1, 3);
    lcd_write_cmd(0xB2); lcd_write_data(fr1, 3);
    lcd_write_cmd(0xB3); lcd_write_data(fr3, 6);
    lcd_write_cmd(0xB4); lcd_write_data(b4, 1);
    lcd_write_cmd(0xC0); lcd_write_data(pw1, 3);
    lcd_write_cmd(0xC1); lcd_write_data(pw2, 1);
    lcd_write_cmd(0xC2); lcd_write_data(pw3, 2);
    lcd_write_cmd(0xC3); lcd_write_data(pw4, 2);
    lcd_write_cmd(0xC4); lcd_write_data(pw5, 2);
    lcd_write_cmd(0xC5); lcd_write_data(vm1, 1);
    lcd_write_cmd(0x21);                                    /* INVON 反显 */
    lcd_write_cmd(0x36); uint8_t mad[] = {0xC8}; lcd_write_data(mad, 1); /* MY|MX|BGR */
    lcd_write_cmd(0x3A); uint8_t col[] = {0x05}; lcd_write_data(col, 1);  /* RGB565 */
    lcd_write_cmd(0xE0); lcd_write_data(gmp, 16);
    lcd_write_cmd(0xE1); lcd_write_data(gmn, 16);
    lcd_write_cmd(0x13); vTaskDelay(pdMS_TO_TICKS(20));   /* NORON */
    lcd_write_cmd(0x29); vTaskDelay(pdMS_TO_TICKS(150));   /* DISPON */

    lcd_clear(C_BLACK);
    lcd_flush();
    ESP_LOGI(TAG, "[LCD] ST7735S ready");
}

/* 屏幕刷新：阶段 / 角度 / 霍尔 / 速度 / 当前调节项 */
static const char* phase_name(int p) {
    switch (p) {
        case PK_IDLE:       return "IDLE";
        case PK_SERVO_DOWN: return "DOWN";
        case PK_GAP2:       return "GAP2";
        case PK_MOTOR_RUN:  return "RUN";
        case PK_GAP3:       return "GAP3";
        case PK_SERVO_UP:   return "HOME";
        default:            return "----";
    }
}

static uint16_t phase_color(int p) {
    switch (p) {
        case PK_IDLE:       return C_GREEN;
        case PK_SERVO_DOWN: return C_YELLOW;
        case PK_MOTOR_RUN:  return C_CYAN;
        case PK_SERVO_UP:   return C_BLUE;
        default:            return C_GRAY;
    }
}

static const char* mode_name(int m) {
    switch (m) {
        case 0: return "ANG";
        case 1: return "SVO";
        case 2: return "MOT";
        default:return "HAL";
    }
}

static void screen_refresh(void) {
    lcd_clear(C_BLACK);

    lcd_str(6, 6, phase_name(phase_), phase_color(phase_), C_BLACK, 2);

    char line[32];
    snprintf(line, sizeof(line), "ANG %d", down_angle_);
    lcd_str(6, 34, line, C_WHITE, C_BLACK, 2);

    snprintf(line, sizeof(line), "HALL %ld/%d", hall_count_, hall_target_);
    lcd_str(6, 58, line, C_WHITE, C_BLACK, 2);

    snprintf(line, sizeof(line), "SPD %d", motor_speed_);
    lcd_str(6, 82, line, C_WHITE, C_BLACK, 2);

    snprintf(line, sizeof(line), "SET %s %d", mode_name(edit_mode_),
             edit_mode_ == 0 ? down_angle_ :
             edit_mode_ == 1 ? servo_speed_ :
             edit_mode_ == 2 ? motor_speed_ : hall_target_);
    lcd_str(6, 106, line, C_GRAY, C_BLACK, 2);

    lcd_str(6, 132, screen_msg_, C_YELLOW, C_BLACK, 1);

    lcd_flush();
}

/* ================= 中断 ================= */

static void start_btn_isr(void* arg) {
    (void)arg;
    int64_t now = esp_timer_get_time();
    if (now - start_btn_us_ < 60000) return;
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

/* ================= 执行器 ================= */

static void servo_write(float angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    float pulse_us = 500.0f + (2500.0f - 500.0f) * angle / 180.0f;
    uint32_t duty = (uint32_t)(pulse_us / 20000.0f * 16383.0f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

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
    servo_target_ = (float)down_angle_;
    servo_moving_ = true;
    servo_last_ms_ = now_ms();
    phase_ = PK_SERVO_DOWN;
    phase_t_ = now_ms();
    snprintf(screen_msg_, sizeof(screen_msg_), "START");
    ESP_LOGI(TAG, "开始循环（START）舵机下降 目标=%d 度", down_angle_);
    return true;
}

static void stop(void) {
    motor_off();
    phase_ = PK_IDLE;
    servo_target_ = 0.0f;
    servo_moving_ = true;
    servo_last_ms_ = now_ms();
    snprintf(screen_msg_, sizeof(screen_msg_), "STOP");
    ESP_LOGI(TAG, "停止（STOP），电机断电 舵机归位 0 度");
}

/* ================= 旋钮调参 ================= */

static void set_param(const char* name, int v) {
    if (!strcmp(name, "angle")) down_angle_  = clamp_i(v, 0, 180);
    else if (!strcmp(name, "servo")) servo_speed_ = clamp_i(v, 5, 180);
    else if (!strcmp(name, "motor")) motor_speed_ = clamp_i(v, 5, 100);
    else if (!strcmp(name, "hall"))  hall_target_  = clamp_i(v, 0, 999);
}

static void handle_encoder(void) {
    int32_t raw = enc_ticks_;
    enc_ticks_ = 0;
    enc_acc_ += raw;
    int steps = enc_acc_ / 4;
    if (steps == 0) return;
    enc_acc_ -= steps * 4;

    switch (edit_mode_) {
        case 0:
            set_param("angle", down_angle_ + steps);
            if (phase_ == PK_IDLE) {
                servo_target_ = (float)down_angle_;
                servo_moving_ = true;
                servo_last_ms_ = now_ms();
            }
            break;
        case 1: set_param("servo", servo_speed_ + steps * 5); break;
        case 2: set_param("motor", motor_speed_ + steps * 5); break;
        case 3: set_param("hall",  hall_target_ + steps); break;
    }
    ESP_LOGI(TAG, "旋钮调整 模式=%d 角度=%d 舵速=%d 电机速=%d 霍尔=%d",
             edit_mode_, down_angle_, servo_speed_, motor_speed_, hall_target_);
}

/* ================= 舵机步进 ================= */

static void servo_tick(uint32_t now) {
    float dt = (now - servo_last_ms_) / 1000.0f;
    servo_last_ms_ = now;
    if (dt > 0.2f) dt = 0.2f;
    if (!servo_moving_) return;

    float step = (float)servo_speed_ * dt;
    float diff = servo_target_ - servo_pos_;
    if (fabsf(diff) <= step) {
        servo_pos_ = servo_target_;
        servo_moving_ = false;
    } else {
        servo_pos_ += diff > 0 ? step : -step;
    }
    servo_write(servo_pos_);

    if (fabsf(servo_pos_ - servo_log_pos_) >= 5.0f || (now - servo_log_ms_) >= 300) {
        servo_log_pos_ = servo_pos_;
        servo_log_ms_ = now;
        ESP_LOGI(TAG, "舵机 角度=%.1f/目标%.1f 阶段=%d 运动=%d",
                 servo_pos_, servo_target_, phase_, servo_moving_ ? 1 : 0);
    }
    if (!servo_moving_) {
        ESP_LOGI(TAG, "舵机 到位 角度=%.1f 目标=%.1f", servo_pos_, servo_target_);
    }
}

/* ================= 状态机 ================= */

static void state_machine(uint32_t now) {
    switch (phase_) {
        case PK_IDLE:
            break;

        case PK_SERVO_DOWN:
            if (!servo_moving_) { phase_ = PK_GAP2; phase_t_ = now; }
            break;

        case PK_GAP2:
            if (now - phase_t_ >= 1000) {
                motor_on(motor_speed_);
                phase_ = PK_MOTOR_RUN;
                ESP_LOGI(TAG, "阶段：电机启动 速度=%d%% 霍尔目标=%d 次",
                         motor_speed_, hall_target_);
            }
            break;

        case PK_MOTOR_RUN: {
            bool hall_done = hall_target_ > 0 && hall_count_ >= hall_target_;
            bool no_pulse = (esp_timer_get_time() - hall_last_us_) > 10000000LL;
            if (hall_done || no_pulse) {
                motor_off();
                phase_ = PK_GAP3;
                phase_t_ = now;
                snprintf(screen_msg_, sizeof(screen_msg_), "DONE");
                ESP_LOGI(TAG, "阶段：电机停止 已计霍尔=%ld 次（%s）",
                         hall_count_, hall_done ? "hall done" : "no pulse protect");
            }
            break;
        }

        case PK_GAP3:
            if (now - phase_t_ >= 1000) {
                servo_target_ = 0;
                servo_moving_ = true;
                servo_last_ms_ = now;
                phase_ = PK_SERVO_UP;
                ESP_LOGI(TAG, "阶段：舵机回原位");
            }
            break;

        case PK_SERVO_UP:
            if (!servo_moving_) {
                phase_ = PK_IDLE;
                ESP_LOGI(TAG, "一个完整循环结束");
            }
            break;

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
    ledc_timer_config_t st = {};
    st.speed_mode = LEDC_LOW_SPEED_MODE;
    st.duty_resolution = LEDC_TIMER_14_BIT;
    st.timer_num = LEDC_TIMER_0;
    st.freq_hz = 50;
    st.clk_cfg = LEDC_AUTO_CLK;
    ledc_timer_config(&st);

    ledc_channel_config_t sc = {};
    sc.gpio_num = SERVO_GPIO;
    sc.speed_mode = LEDC_LOW_SPEED_MODE;
    sc.channel = LEDC_CHANNEL_0;
    sc.timer_sel = LEDC_TIMER_0;
    sc.duty = 0;
    sc.hpoint = 0;
    ledc_channel_config(&sc);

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
    servo_write(0.0f);
}

static void controller_task(void* arg) {
    (void)arg;
    uint32_t led_t = 0, hb_t = 0, lcd_t = 0;
    ESP_LOGI(TAG, "[启动] 纯刮板控制器就绪 角度=%d 舵速=%d 电机速=%d 霍尔=%d",
             down_angle_, servo_speed_, motor_speed_, hall_target_);

    while (true) {
        uint32_t now = now_ms();

        if (now - hb_t > 1000) {
            hb_t = now;
            ESP_LOGI(TAG, "心跳 阶段=%d 霍尔=%ld/%d 电平=%d 舵机=%.1f/目标%.1f",
                     phase_, hall_count_, hall_target_,
                     gpio_get_level(HALL_GPIO), servo_pos_, servo_target_);
        }

        if (start_pressed_) {
            start_pressed_ = false;
            if (now - btn_last_ms_ >= 400) {
                btn_last_ms_ = now;
                if (start()) ESP_LOGI(TAG, "开始刮板");
                else { stop(); ESP_LOGI(TAG, "已停止"); }
            }
        }

        if (enc_pressed_) {
            enc_pressed_ = false;
            if (now - mode_switch_ms_ >= 250) {
                mode_switch_ms_ = now;
                edit_mode_ = (edit_mode_ + 1) % 4;
                snprintf(screen_msg_, sizeof(screen_msg_), "MODE %d", edit_mode_);
                ESP_LOGI(TAG, "切换调节模式=%d", edit_mode_);
            }
        }

        handle_encoder();
        servo_tick(now);
        state_machine(now);

        if (now - led_t > 500) {
            led_t = now;
            if (phase_ == PK_IDLE)
                gpio_set_level(BUTTON_LED_GPIO, gpio_get_level(BUTTON_LED_GPIO) ? 0 : 1);
            else
                gpio_set_level(BUTTON_LED_GPIO, 1);
        }

        if (now - lcd_t > 200) {
            lcd_t = now;
            screen_refresh();
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void) {
    init_gpio();
    init_pwm();
    lcd_init();
    xTaskCreate(controller_task, "scraper", 4096, NULL, 5, NULL);
}
