#ifndef CAR_WEB_SERVER_H
#define CAR_WEB_SERVER_H
#include "esp_err.h"
// 启动手机页面和指令接口。热点建立后由 main 调用。
esp_err_t web_server_start(void);
#endif
