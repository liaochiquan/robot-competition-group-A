#include "esc.h"
#include "board_config.h"
#include "driver/ledc.h"
#include "esp_timer.h"
#include <math.h>

_Static_assert(ESC_MIN_US >= 900 && ESC_MIN_US <= 1100, "invalid stop pulse");
_Static_assert(ESC_MAX_US > ESC_MIN_US && ESC_LIMIT_US > ESC_MIN_US, "invalid throttle range");
_Static_assert(ESC_ARM_LOW_MS > 0 && ESC_START_HOLD_MS > 0 && ESC_SLEW_US_PER_20MS > 0, "invalid timing");
_Static_assert(ESC_START_US > ESC_MIN_US && ESC_PWM_HZ > 0 && ESC_PWM_HZ * ESC_HARD_LIMIT_US < 1000000, "invalid PWM");

static bool initialized, starting;
static int current_us, target_us;
static int64_t ready_at, hold_until, next_step;

// 把微秒换成定时器的格数。这里一个 PWM 周期分成 16384 格。
static unsigned ticks(int us)
{
    return (unsigned)(((int64_t)us * ESC_PWM_HZ * 16384 + 500000) / 1000000);
}
static int limited(int us)
{
    if (us > ESC_HARD_LIMIT_US) us = ESC_HARD_LIMIT_US;
    if (us > ESC_LIMIT_US) us = ESC_LIMIT_US;
    if (us > ESC_MAX_US) us = ESC_MAX_US;
    return us;
}
static esp_err_t write_pulse(int us)
{
    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_4, ticks(limited(us)));
    if (err == ESP_OK) err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_4);
    if (err == ESP_OK) current_us = limited(us);
    return err;
}
esp_err_t esc_init(void)
{
    if (!ESC_OUTPUT_ENABLED || (RUN_MODE != MODE_ESC_TEST && RUN_MODE != MODE_FULL_CAR))
        return ESP_OK;
    ledc_timer_config_t timer = {.speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = LEDC_TIMER_1,
        .duty_resolution = LEDC_TIMER_14_BIT, .freq_hz = ESC_PWM_HZ, .clk_cfg = LEDC_AUTO_CLK};
    esp_err_t err = ledc_timer_config(&timer);
    if (err != ESP_OK) return err;
    ledc_channel_config_t channel = {.gpio_num = ESC_SIGNAL_GPIO, .speed_mode = LEDC_LOW_SPEED_MODE,
        .timer_sel = LEDC_TIMER_1, .channel = LEDC_CHANNEL_4, .duty = ticks(ESC_MIN_US)};
    err = ledc_channel_config(&channel);
    if (err != ESP_OK) return err;
    initialized = true;
    starting = false;
    current_us = target_us = ESC_MIN_US;
    ready_at = esp_timer_get_time() + ESC_ARM_LOW_MS * 1000LL;
    return ESP_OK;
}
bool esc_ready(void) { return initialized && esp_timer_get_time() >= ready_at; }
int esc_output_us(void) { return initialized ? current_us : 0; }

esp_err_t esc_stop(void)
{
    if (!initialized) return ESP_ERR_NOT_SUPPORTED;
    starting = false;
    hold_until = 0;
    target_us = ESC_MIN_US;
    return write_pulse(ESC_MIN_US);
}
esp_err_t esp_stop(void) { return esc_stop(); }

esp_err_t esc_set_throttle(float percent)
{
    if (!initialized) return ESP_ERR_NOT_SUPPORTED;
    if (!isfinite(percent) || percent < 0) return ESP_ERR_INVALID_ARG;
    if (percent == 0) return esc_stop();
    if (!esc_ready()) return ESP_ERR_INVALID_STATE;
    if (target_us == ESC_MIN_US) {
        starting = true;
        hold_until = 0;
    }
    // 先求允许的最高脉宽，再把整个滑块均匀映射进去，避免推到一半就达到上限。
    const int full_throttle_us = limited(ESC_MAX_US);
    target_us = ESC_MIN_US + lroundf((full_throttle_us - ESC_MIN_US) * fminf(percent, 100) / 100);
    if (target_us == ESC_MIN_US) return esc_stop();
    return ESP_OK;
}
// 升到起转脉宽才开始算保持时间。即使定时器晚到，也只改变一个步长。
esp_err_t esc_update(void)
{
    if (!initialized) return ESP_ERR_NOT_SUPPORTED;
    int64_t now = esp_timer_get_time();
    if (target_us == ESC_MIN_US || now < next_step) return ESP_OK;
    next_step = now + 20000;
    if (starting && hold_until && now >= hold_until) starting = false;
    int goal = starting ? limited(ESC_START_US) : target_us;
    int step = goal - current_us;
    if (step > ESC_SLEW_US_PER_20MS) step = ESC_SLEW_US_PER_20MS;
    if (step < -ESC_SLEW_US_PER_20MS) step = -ESC_SLEW_US_PER_20MS;
    if (step) {
        esp_err_t err = write_pulse(current_us + step);
        if (err != ESP_OK) return err;
    }
    if (starting && current_us == goal && !hold_until)
        hold_until = now + ESC_START_HOLD_MS * 1000LL;
    return ESP_OK;
}
