#include "motion.h"
#include "pid.h"
#include "motor.h"
#include "board_config.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <math.h>
static wheel_pid_t pid[2];
static float ramp[2], quiet[2];
static int64_t last_count[2];
static bool last_closed;
static int drive_direction[2];
static int64_t start_until[2];
static const float start_percent[] = {MOTOR_LEFT_START_PERCENT, MOTOR_RIGHT_START_PERCENT};

esp_err_t motion_init(void)
{
    if (!pid_configure(&pid[0], LEFT_KP, LEFT_KI, LEFT_KD, MOTOR_MAX_PERCENT) ||
        !pid_configure(&pid[1], RIGHT_KP, RIGHT_KI, RIGHT_KD, MOTOR_MAX_PERCENT))
        return ESP_ERR_INVALID_ARG;
    return motor_init();
}

static float approach(float from, float to, float step)
{
    return from + fmaxf(-step, fminf(step, to - from));
}
esp_err_t motion_update(motion_request_t r, const encoder_sample_t *e, float dt, motion_output_t *out)
{
    esp_err_t err = ESP_OK;
    float input[] = {r.left, r.right};
    float previous_pwm[2];
    motor_get_applied_pwm(previous_pwm);
    int64_t now = esp_timer_get_time();
    *out = (motion_output_t){0};
    if (r.closed && !e->calibrated) {
        out->fault = "编码器尚未校准";
        motor_stop();
        return ESP_ERR_INVALID_STATE;
    }
    for (int i = 0; i < 2; i++) {
        bool moved = e->count[i] != last_count[i];
        last_count[i] = e->count[i];
        if (last_closed != r.closed || input[i] == 0 || r.brake) {
            ramp[i] = quiet[i] = 0;
            drive_direction[i] = 0;
            start_until[i] = 0;
            pid_reset(&pid[i]);
            if (input[i] == 0 || r.brake) continue;
        }
        float limit = r.closed ? MOTOR_MAX_RPM : MOTOR_OPEN_MAX_PERCENT;
        // 开环把滑块换成 PWM；闭环把滑块换成目标转速，再用实测转速算 PWM。
        float goal = limit * input[i] / 100;
        if (goal * ramp[i] < 0) {
            goal = 0;
            pid_reset(&pid[i]);
        }
        ramp[i] = approach(ramp[i], goal, dt * (r.closed ? RPM_SLEW_PER_S : MOTOR_SLEW_PER_S));
        float duty = ramp[i];
        if (r.closed) {
            out->target[i] = ramp[i];
            duty = pid_update(&pid[i], ramp[i] - e->rpm[i], dt);
            if (ramp[i] * duty <= 0) duty = 0;
        } else {
            int direction = (duty > 0) - (duty < 0);
            // 起步或换向才重新计时，手机重复发送同方向指令不会延长起转助力。
            if (direction != drive_direction[i]) {
                start_until[i] = direction ? now + MOTOR_START_MS * 1000LL : 0;
                drive_direction[i] = direction;
            }
            if (direction && now < start_until[i]) {
                duty = copysignf(fmaxf(fabsf(duty), start_percent[i]), duty);
            } else {
                duty = copysignf(fminf(fabsf(duty), MOTOR_OPEN_MAX_PERCENT), duty);
            }
        }
        out->pwm[i] = duty;
        // 本次编码器增量对应上一周期已写入的 PWM。换向等待时驱动层可能输出 0。
        quiet[i] = (!moved && fabsf(previous_pwm[i]) >= STALL_DUTY_PERCENT) ? quiet[i] + dt : 0;
        if (quiet[i] * 1000 >= STALL_TIMEOUT_MS) {
            out->fault = i == 0 ? "左轮有驱动指令但编码器无计数变化" : "右轮有驱动指令但编码器无计数变化";
            out->stall_fault = true;
            ESP_LOGW("motion", "wheel=%s applied_pwm=%.1f%% requested_pwm=%.1f%% no_count_ms=%.0f",
                     i == 0 ? "left" : "right", previous_pwm[i], duty, quiet[i] * 1000);
        } else if (r.closed && fabsf(e->rpm[i]) > 2 * MOTOR_MAX_RPM)
            out->fault = i == 0 ? "左轮反馈转速过高" : "右轮反馈转速过高";
        else if (r.closed && fabsf(e->rpm[i]) > 5 && e->rpm[i] * duty < -100)
            out->fault = i == 0 ? "左轮反馈方向与驱动相反" : "右轮反馈方向与驱动相反";
        if (out->fault) {
            err = ESP_FAIL;
            break;
        }
    }
    last_closed = r.closed;
    if (err != ESP_OK) {
        out->pwm[0] = out->pwm[1] = 0;
        out->target[0] = out->target[1] = 0;
        esp_err_t stop_err = motor_stop();
        if (stop_err == ESP_OK) return err;
        out->stall_fault = false;
        out->fault = "电机 PWM 停止失败";
        return stop_err;
    }
    err = r.brake ? motor_brake() : motor_set(out->pwm[0], out->pwm[1]);
    motor_get_applied_pwm(out->pwm);
    if (err != ESP_OK) out->fault = "电机 PWM 驱动调用失败";
    return err;
}
