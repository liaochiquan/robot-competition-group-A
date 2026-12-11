#include "encoder.h"
#include "board_config.h"
#include "driver/pulse_cnt.h"
#include "esp_check.h"
#include <math.h>
#include <string.h>

static pcnt_unit_handle_t units[2];
static uint32_t previous[2];
static encoder_sample_t state;
static const float counts_per_rev[] = {ENCODER_LEFT_COUNTS_PER_REV, ENCODER_RIGHT_COUNTS_PER_REV};
static const int direction[] = {ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN};

// 一根信号线变化时，读取另一根线的电平来判断加一还是减一。A、B 互换后再配置一次。
static esp_err_t phase(pcnt_unit_handle_t unit, int edge, int level, bool swapped)
{
    pcnt_chan_config_t cfg = {.edge_gpio_num = edge, .level_gpio_num = level};
    pcnt_channel_handle_t ch;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(unit, &cfg, &ch), "encoder", "channel");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(ch, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
        PCNT_CHANNEL_EDGE_ACTION_DECREASE), "encoder", "edge");
    return pcnt_channel_set_level_action(ch,
        swapped ? PCNT_CHANNEL_LEVEL_ACTION_KEEP : PCNT_CHANNEL_LEVEL_ACTION_INVERSE,
        swapped ? PCNT_CHANNEL_LEVEL_ACTION_INVERSE : PCNT_CHANNEL_LEVEL_ACTION_KEEP);
}

esp_err_t encoder_reset(void)
{
    for (int i = 0; i < 2; i++)
        ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(units[i]), "encoder", "clear");
    memset(previous, 0, sizeof(previous));
    memset(&state, 0, sizeof(state));
    state.calibrated = counts_per_rev[0] > 0 && counts_per_rev[1] > 0;
    return ESP_OK;
}

esp_err_t encoder_init(void)
{
    const int a[] = {ENCODER_LEFT_A_GPIO, ENCODER_RIGHT_A_GPIO};
    const int b[] = {ENCODER_LEFT_B_GPIO, ENCODER_RIGHT_B_GPIO};
    pcnt_unit_config_t cfg = {.low_limit = -30000, .high_limit = 30000, .flags.accum_count = 1};
    for (int i = 0; i < 2; i++) {
        ESP_RETURN_ON_ERROR(pcnt_new_unit(&cfg, &units[i]), "encoder", "unit");
        ESP_RETURN_ON_ERROR(phase(units[i], a[i], b[i], false), "encoder", "A");
        ESP_RETURN_ON_ERROR(phase(units[i], b[i], a[i], true), "encoder", "B");
        ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(units[i], cfg.low_limit), "encoder", "low");
        ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(units[i], cfg.high_limit), "encoder", "high");
        ESP_RETURN_ON_ERROR(pcnt_unit_enable(units[i]), "encoder", "enable");
        ESP_RETURN_ON_ERROR(pcnt_unit_start(units[i]), "encoder", "start");
    }
    return encoder_reset();
}

esp_err_t encoder_update(float seconds, encoder_sample_t *sample)
{
    if (!sample || !isfinite(seconds) || seconds <= 0) return ESP_ERR_INVALID_ARG;
    for (int i = 0; i < 2; i++) {
        int raw;
        ESP_RETURN_ON_ERROR(pcnt_unit_get_count(units[i], &raw), "encoder", "read");
        // 先算本次比上次多走了多少，再加到总数。硬件读数绕回起点时也能得到这一段的增量。
        int64_t delta = (int64_t)(int32_t)((uint32_t)raw - previous[i]) * direction[i];
        previous[i] = raw;
        state.count[i] += delta;
        if (state.calibrated) {
            // 把这一小段时间里的计数换成每分钟圈数，再平滑读数，减少低速跳动。
            float rpm = delta * 60.0f / (counts_per_rev[i] * seconds);
            state.rpm[i] += seconds / (0.08f + seconds) * (rpm - state.rpm[i]);
        }
    }
    *sample = state;
    return ESP_OK;
}
