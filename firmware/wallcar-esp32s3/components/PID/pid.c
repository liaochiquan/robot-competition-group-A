#include "pid.h"
#include <math.h>
bool pid_configure(wheel_pid_t *p, float kp, float ki, float kd, float limit)
{
    if (!p || !isfinite(kp) || !isfinite(ki) || !isfinite(kd) || !isfinite(limit) ||
        kp < 0 || ki < 0 || kd < 0 || limit <= 0) return false;
    *p = (wheel_pid_t){.kp=kp, .ki=ki, .kd=kd, .limit=limit};
    return true;
}
void pid_reset(wheel_pid_t *p)
{
    p->integral = 0;
    p->previous = 0;
    p->primed = false;
}
float pid_update(wheel_pid_t *p, float error, float seconds)
{
    if (!isfinite(error) || !isfinite(seconds) || seconds <= 0) {
        pid_reset(p);
        return 0;
    }
    // 第一次采样还没有上一次误差可比，所以变化率从 0 开始。
    float derivative = p->primed ? (error - p->previous) / seconds : 0;
    float base = p->kp * error + p->kd * derivative;
    float integral = fminf(p->limit, fmaxf(-p->limit, p->integral + p->ki * error * seconds));
    // PWM 已顶到限值时，继续累加同方向误差会让之后更难减速，因此这次跳过累加。
    float candidate = base + integral;
    if (!((candidate > p->limit && error > 0) || (candidate < -p->limit && error < 0)))
        p->integral = integral;
    p->previous = error;
    p->primed = true;
    return fminf(p->limit, fmaxf(-p->limit, base + p->integral));
}
