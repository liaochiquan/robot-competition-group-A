#ifndef CAR_ENCODER_H
#define CAR_ENCODER_H
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
typedef struct {
    // count 是累计计数，rpm 是每分钟圈数；数组先左后右。两轮都填了有效每圈计数时才计算 rpm。
    int64_t count[2];
    float rpm[2];
    bool calibrated;
} encoder_sample_t;
esp_err_t encoder_init(void);
esp_err_t encoder_update(float seconds, encoder_sample_t *sample);
esp_err_t encoder_reset(void);
#endif
