#ifndef CAR_MOTOR_H
#define CAR_MOTOR_H
#include "esp_err.h"
esp_err_t motor_init(void);
// 左右分别传入带方向的 PWM 百分比；0 停止驱动，负数倒转。
esp_err_t motor_set(float left, float right);
esp_err_t motor_stop(void);
// 两输入都拉高进行制动测试。motor_stop 则让车轮滑行。
esp_err_t motor_brake(void);
void motor_get_applied_pwm(float pwm[2]);
esp_err_t motor_test_left_pwm(unsigned percent);
#endif
