#ifndef CAR_PID_H
#define CAR_PID_H
#include <stdbool.h>
// 每个轮子各保存一份。停车时清掉历史误差，下次起步就不会沿用上次的补偿。
typedef struct {
    float kp, ki, kd, limit, integral, previous;
    bool primed;
} wheel_pid_t;
bool pid_configure(wheel_pid_t *pid, float kp, float ki, float kd, float limit);
void pid_reset(wheel_pid_t *pid);
// error = 目标转速减实测转速，seconds 是采样间隔；返回这一周期请求的 PWM 百分比。
float pid_update(wheel_pid_t *pid, float error, float seconds);
#endif
