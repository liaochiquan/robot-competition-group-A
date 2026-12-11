#include "motor.h"
#include "board_config.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include <math.h>

#define MODE LEDC_LOW_SPEED_MODE
static const int pins[] = {MOTOR_LEFT_IN1_GPIO, MOTOR_LEFT_IN2_GPIO, MOTOR_RIGHT_IN1_GPIO, MOTOR_RIGHT_IN2_GPIO};
static int last_sign[2];
static int64_t last_drive[2];
static float applied_pwm[2];

// 一个轮子占两个通道。两脚都低用于滑行，两脚都高用于制动。
static esp_err_t coast_pair(int first, int level)
{
    esp_err_t a = ledc_stop(MODE, first, level);
    esp_err_t b = ledc_stop(MODE, first + 1, level);
    if (a == ESP_OK && b == ESP_OK) applied_pwm[first / 2] = 0;
    return a != ESP_OK ? a : b;
}

esp_err_t motor_init(void)
{
    ledc_timer_config_t timer = {.speed_mode = MODE, .timer_num = LEDC_TIMER_0,
        .duty_resolution = MOTOR_PWM_BITS, .freq_hz = MOTOR_PWM_HZ, .clk_cfg = LEDC_AUTO_CLK};
    esp_err_t err = ledc_timer_config(&timer);
    for (int i = 0; i < 4 && err == ESP_OK; i++) {
        ledc_channel_config_t channel = {.gpio_num = pins[i], .speed_mode = MODE,
            .channel = i, .timer_sel = LEDC_TIMER_0, .duty = 0};
        err = ledc_channel_config(&channel);
    }
    return err;
}

static esp_err_t wheel(int index, float percent, float limit)
{
    int first = index * 2;
    int sign = (percent > 0) - (percent < 0);
    int64_t now = esp_timer_get_time();
    // 若刚向前驱动又收到倒车要求，先让两脚都变低，等换向间隔过去再驱动。
    if (!sign || (last_sign[index] == -sign && now - last_drive[index] < REVERSE_PAUSE_MS * 1000LL))
        return coast_pair(first, 0);
    int active = first + (sign < 0);
    int other = first + (sign > 0);
    esp_err_t err = ledc_stop(MODE, other, 0);
    if (err != ESP_OK) return err;
    float magnitude = fminf(fabsf(percent), limit);
    unsigned duty = lroundf(magnitude * ((1u << MOTOR_PWM_BITS) - 1) / 100.0f);
    // 普通档位先写占空比，再通知 LEDC 应用新值。
    if (magnitude >= 100.0f) {
        // 满档时驱动脚持续为高。ledc_stop 停的是脉冲切换，最后的 1 让轮子继续满档驱动。
        err = ledc_stop(MODE, active, 1);
    } else {
        err = ledc_set_duty(MODE, active, duty);
        if (err == ESP_OK) err = ledc_update_duty(MODE, active);
    }
    if (err == ESP_OK) {
        last_sign[index] = sign;
        last_drive[index] = now;
        applied_pwm[index] = sign * 100.0f * duty / ((1u << MOTOR_PWM_BITS) - 1);
    }
    return err;
}

void motor_get_applied_pwm(float pwm[2])
{
    pwm[0] = applied_pwm[0] * MOTOR_LEFT_SIGN;
    pwm[1] = applied_pwm[1] * MOTOR_RIGHT_SIGN;
}

esp_err_t motor_stop(void)
{
    esp_err_t a = coast_pair(0, 0);
    esp_err_t b = coast_pair(2, 0);
    return a != ESP_OK ? a : b;
}

esp_err_t motor_brake(void)
{
    esp_err_t a = coast_pair(0, 1);
    esp_err_t b = coast_pair(2, 1);
    return a != ESP_OK ? a : b;
}

esp_err_t motor_set(float left, float right)
{
    if (!isfinite(left) || !isfinite(right)) return ESP_ERR_INVALID_ARG;
    float running_limit = fmaxf(MOTOR_MAX_PERCENT, MOTOR_OPEN_MAX_PERCENT);
    float left_limit = fminf(100.0f, fmaxf(running_limit, MOTOR_LEFT_START_PERCENT));
    float right_limit = fminf(100.0f, fmaxf(running_limit, MOTOR_RIGHT_START_PERCENT));
    esp_err_t err = wheel(0, left * MOTOR_LEFT_SIGN, left_limit);
    if (err == ESP_OK) err = wheel(1, right * MOTOR_RIGHT_SIGN, right_limit);
    if (err != ESP_OK) motor_stop();
    return err;
}

esp_err_t motor_test_left_pwm(unsigned percent)
{
    if (RUN_MODE != MODE_PWM_COMPARE_TEST) return ESP_ERR_NOT_SUPPORTED;
    if (percent > 100) return ESP_ERR_INVALID_ARG;
    // 左轮单测统一用 AIN1 驱动，方便比较 GPIO 直驱和 PWM 两次测试。
    esp_err_t err = wheel(0, percent, 100.0f);
    if (err != ESP_OK) motor_stop();
    return err;
}
