#ifndef CAR_WIFI_H
#define CAR_WIFI_H
#include "esp_err.h"
// 启动小车自己的 Wi-Fi 热点，并在串口打印控制页面地址。
esp_err_t car_wifi_start(void);
#endif
