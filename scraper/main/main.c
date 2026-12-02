/*
 * 纯刮板控制器（去掉小智/WiFi/音频/屏幕）
 * 引脚与原固件完全一致：
 *   舵机信号   GPIO18
 *   电机 PWM   GPIO8
 *   AIN1       GPIO9
 *   AIN2       GPIO10
 *   STBY       GPIO11
 *   霍尔信号   GPIO42
 *   启动键     GPIO4   (另一端 GND)
 *   指示灯     GPIO16  (串 220Ω，另一端 GND)
 *   EC11 A相   GPIO5
 *   EC11 B相   GPIO6
 *   EC11 按下  GPIO7
 */
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_timer.h>
#include <esp_log.h>
#include <string.h>
#include <math.h>

static const char* TAG = "Scraper";

/* ---------- 引脚定义（不改动） ---------- */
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
static int edit_mode_    = 0;   /* 0=角度 1=舵速 2=电机速 3=霍尔次数 */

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

static uint32_t now_ms(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static int clamp_i(int v, int lo, int hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

/* ---------- 中断 ---------- */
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

/* ---------- 执行器 ---------- */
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

/* ---------- 启停 ---------- */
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
    ESP_LOGI(TAG, "开始循环（START）舵机下降 目标=%d 度", down_angle_);
    return true;
}

static void stop(void) {
    motor_off();
    phase_ = PK_IDLE;
    servo_target_ = 0.0f;
    servo_moving_ = true;
    servo_last_ms_ = now_ms();
    ESP_LOGI(TAG, "停止（STOP），电机断电 舵机归位 0 度");
}

/* ---------- 旋钮调参 ---------- */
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

/* ---------- 舵机步进 ---------- */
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

/* ---------- 状态机 ---------- */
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

/* ---------- 初始化 ---------- */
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
    uint32_t led_t = 0, hb_t = 0;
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

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main(void) {
    init_gpio();
    init_pwm();
    xTaskCreate(controller_task, "scraper", 4096, NULL, 5, NULL);
}
