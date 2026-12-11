#ifndef CAR_ESC_H
#define CAR_ESC_H
#include "esp_err.h"
#include <stdbool.h>
// 驱动最终允许的最大脉宽（微秒）。日常调整网页满档用 board_config.h 的 ESC_LIMIT_US。
#define ESC_HARD_LIMIT_US 1600
esp_err_t esc_init(void);
/* esc_ready 表示解锁计时已结束；esc_output_us 返回最近写入的脉宽，输出未启用时返回 0。 */
bool esc_ready(void);
int esc_output_us(void);
esp_err_t esc_update(void);
esp_err_t esc_set_throttle(float percent);
esp_err_t esc_stop(void);
esp_err_t esp_stop(void);
#endif
