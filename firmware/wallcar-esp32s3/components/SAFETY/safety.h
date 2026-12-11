#ifndef CAR_SAFETY_H
#define CAR_SAFETY_H
#include "motion.h"
typedef enum {CAR_INIT,CAR_STANDBY,CAR_READY,CAR_RUNNING,CAR_STOPPED,CAR_FAULT} car_state_t;
typedef struct {
    car_state_t state;
    bool connected, owned;
    bool fan_ready;
    bool can_reset_fault;
    int fan_us;
    const char *fault;
    encoder_sample_t enc;
    motion_output_t out;
} car_status_t;
bool safety_init(void);
void safety_ready(void);
void safety_connection(bool connected);
// 一个页面取得控制权后，其令牌随指令发送。离开或超时后要重新申请。
bool safety_claim(char token[33]);
bool safety_command(const char *token, unsigned seq, const char *action, motion_request_t request);
motion_request_t safety_poll(void);
void safety_fault(const char *reason, bool stall_fault);
// 只允许清除堵转故障。成功后回到待机，操作者要重新取得控制权。
bool safety_reset_stall(void);
void safety_publish(encoder_sample_t sample, motion_output_t output);
car_status_t safety_status(void);
bool safety_fan_command(const char *token, unsigned seq, float percent);
void safety_fan_tick(void *unused);
#endif
