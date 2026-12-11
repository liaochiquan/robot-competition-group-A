#ifndef CAR_MOTION_H
#define CAR_MOTION_H
#include "encoder.h"
typedef struct {
    float left, right; /* 左右轮各取 -100 到 100；正数前进，负数后退，0 停止 */
    bool closed, brake;
} motion_request_t;
typedef struct {
    // 下标 0 是左轮，1 是右轮。pwm 是驱动百分比，target 是闭环目标转速（RPM）。
    float pwm[2], target[2];
    const char *fault;
    bool stall_fault;
} motion_output_t;
esp_err_t motion_init(void);
esp_err_t motion_update(motion_request_t request, const encoder_sample_t *enc,
                        float seconds, motion_output_t *out);
#endif
