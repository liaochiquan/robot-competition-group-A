#ifndef CAR_BOARD_CONFIG_H
#define CAR_BOARD_CONFIG_H

#include "driver/gpio.h"

// 左轮接驱动板 AIN1、AIN2，右轮接 BIN1、BIN2。GPIO 后面的数字是 ESP32 引脚号。
#define MOTOR_LEFT_IN1_GPIO   GPIO_NUM_4
#define MOTOR_LEFT_IN2_GPIO   GPIO_NUM_5
#define MOTOR_RIGHT_IN1_GPIO  GPIO_NUM_6
#define MOTOR_RIGHT_IN2_GPIO  GPIO_NUM_7
// 每轮各有 A、B 两根反馈线。程序根据它们跳变的先后判断方向。
#define ENCODER_LEFT_A_GPIO   GPIO_NUM_15
#define ENCODER_LEFT_B_GPIO   GPIO_NUM_16
#define ENCODER_RIGHT_A_GPIO  GPIO_NUM_10
#define ENCODER_RIGHT_B_GPIO  GPIO_NUM_11
#define ESC_SIGNAL_GPIO       GPIO_NUM_12

// 车轮 PWM 每秒重复多少次；BITS 决定一个周期可分多少档。
#define MOTOR_PWM_HZ          20000
#define MOTOR_PWM_BITS        10
// 每隔多少毫秒读一次编码器、更新一次车轮。下一行是行驶指令最长有效时间。
#define CONTROL_PERIOD_MS     20
#define MOTION_TIMEOUT_MS     500
// 商家标注的基础脉冲数与软件计边沿的倍数。测速直接使用下面实测的每圈计数。
#define ENCODER_BASE_PPR      7
#define ENCODER_MULTIPLIER    4
/* 手转车轮 5 圈，将累计计数变化的绝对值除以 5。可填小数；任一轮填 0 都会停用两轮测速。 */
#define ENCODER_LEFT_COUNTS_PER_REV  28.8f
#define ENCODER_RIGHT_COUNTS_PER_REV 27.8f

/* 风机电调三芯线：白接 GPIO12，黑接公共地，红线是 5 V 输出，单独包好绝缘。 */
// 电调看高电平持续多久。50 Hz 表示每 20 ms 发一次，MIN_US 和 MAX_US 是协议两端的微秒数。
#define ESC_PWM_HZ 50
#define ESC_MIN_US 1000
#define ESC_MAX_US 2000
// 上电保持停机脉宽的时间，单位毫秒。计时结束后还要手动发油门才会起转。
#define ESC_ARM_LOW_MS 3000
// 想改网页 100% 对应的脉宽就调这项，单位微秒；最终还受 esc.h 的硬上限限制。
#define ESC_LIMIT_US 1600
// 先升到这个起转脉宽，保持下一行设定的毫秒数，再向滑块的目标调整。
#define ESC_START_US 1150
#define ESC_START_HOLD_MS 500
// 每 20 ms 最多改变的微秒数。关闭风机直接回到停机脉宽。
#define ESC_SLEW_US_PER_20MS 15
// 有控制权时，车轮任务超过这段时间没更新状态，风机定时器就会触发故障。
#define ESC_CONTROL_TIMEOUT_MS 250
// 1 允许电调测试和整车模式输出信号；0 关闭电调输出。
#define ESC_OUTPUT_ENABLED 1
// 下列编号对应串口里的模式数字。要切换模式，修改下面的 RUN_MODE。
#define MODE_SAFE_IDLE     0
#define MODE_MOTOR_TEST    1
#define MODE_ENCODER_TEST  2
#define MODE_PID_TEST      3
#define MODE_ESC_TEST      4
#define MODE_WIFI_TEST     5
#define MODE_FULL_CAR      6
#define MODE_GPIO_MOTOR_TEST 7
#define MODE_PWM_COMPARE_TEST 8
#define MODE_TOF_TEST       9
#ifndef RUN_MODE
#define RUN_MODE           MODE_TOF_TEST
#endif
// 前进时轮子倒转，改相应 MOTOR 符号；轮向对但前进计数减小，改 ENCODER 符号。取 1 或 -1。
#define MOTOR_LEFT_SIGN    1
#define MOTOR_RIGHT_SIGN  -1
#define ENCODER_LEFT_SIGN  1
#define ENCODER_RIGHT_SIGN 1
/* MOTOR_MAX_PERCENT 限制闭环输出；MOTOR_OPEN_MAX_PERCENT 限制开环持续输出，单位都是 %。 */
#define MOTOR_MAX_PERCENT  30.0f
#define MOTOR_OPEN_MAX_PERCENT 100.0f
/* 开环起步时短暂加大驱动，帮车轮转起来。右轮引用左轮的值，改一处即可同步调整。 */
#define MOTOR_LEFT_START_PERCENT 100.0f
#define MOTOR_RIGHT_START_PERCENT MOTOR_LEFT_START_PERCENT
// 起转助力持续多少毫秒。下一行是闭环模式下滑块推满时的目标转速（转/分钟）。
#define MOTOR_START_MS 500
#define MOTOR_MAX_RPM      40.0f
/* 开环每秒最多改变多少个百分点；下一行控制闭环目标转速每秒能改变多少 RPM。 */
#define MOTOR_SLEW_PER_S   200.0f
#define RPM_SLEW_PER_S     50.0f
// 换向前停驱的毫秒数。下面两项表示驱动力达到多少百分比且持续多久没计数才报故障。
#define REVERSE_PAUSE_MS   250
#define STALL_TIMEOUT_MS   1000
#define STALL_DUTY_PERCENT 15.0f
// 每轮单独调。KP 看当前转速差，KI 补偿长期偏差，KD 看误差变化快慢。
#define LEFT_KP  0.45f
#define LEFT_KI  0.25f
#define LEFT_KD  0.0f
#define RIGHT_KP 0.45f
#define RIGHT_KI 0.25f
#define RIGHT_KD 0.0f
// 手机要连的热点名和密码。OWNER_TIMEOUT_MS 是控制会话在没有有效指令后保留的毫秒数。
#define WIFI_SSID "WallCar"
#define WIFI_PASSWORD "Set-a-local-password"
#define OWNER_TIMEOUT_MS 3000

#endif
