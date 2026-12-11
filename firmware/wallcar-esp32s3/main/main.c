#include "board_config.h"
#include "motor.h"
#include "safety.h"
#include "wifi.h"
#include "esc.h"
#include "web_server.h"
#include "tof_test.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <unistd.h>

// 模式 7、8 用串口单测左轮。每次有效按键只驱动半秒，然后自动停。
static void single_motor_test(bool use_pwm)
{
    const gpio_config_t config = {
        .pin_bit_mask = (1ULL << MOTOR_LEFT_IN1_GPIO) | (1ULL << MOTOR_LEFT_IN2_GPIO) |
                        (1ULL << MOTOR_RIGHT_IN1_GPIO) | (1ULL << MOTOR_RIGHT_IN2_GPIO),
        .mode = GPIO_MODE_OUTPUT,
    };
    if (use_pwm) {
        ESP_ERROR_CHECK(motor_init());
        ESP_ERROR_CHECK(motor_stop());
        ESP_LOGI("motor_test", "Left PWM at %d Hz for 500 ms: g=30%%, m=60%%, 7=70%%, 8=80%%, 9=90%%, h=max",
                 MOTOR_PWM_HZ);
    } else {
        ESP_ERROR_CHECK(gpio_config(&config));
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_LEFT_IN1_GPIO, 0));
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_LEFT_IN2_GPIO, 0));
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_RIGHT_IN1_GPIO, 0));
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_RIGHT_IN2_GPIO, 0));
        ESP_LOGI("motor_test", "Press g for left motor GPIO drive, 500 ms");
    }
    for (;;) {
        char key = 0;
        unsigned percent = 0;
        if (read(STDIN_FILENO, &key, 1) == 1) {
            if (key == 'g') percent = 30;
            if (use_pwm) {
                if (key == 'm') percent = 60;
                if (key >= '7' && key <= '9') percent = (key - '0') * 10;
                if (key == 'h') percent = 100;
            }
        }
        if (percent > 0) {
            ESP_LOGI("motor_test", "Left motor ON");
            if (use_pwm) {
                ESP_LOGI("motor_test", "Left PWM command: %u%%", percent);
                ESP_ERROR_CHECK(motor_test_left_pwm(percent));
            } else {
                ESP_ERROR_CHECK(gpio_set_level(MOTOR_LEFT_IN1_GPIO, 1));
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            if (use_pwm) {
                ESP_ERROR_CHECK(motor_stop());
            } else {
                ESP_ERROR_CHECK(gpio_set_level(MOTOR_LEFT_IN1_GPIO, 0));
            }
            ESP_LOGI("motor_test", "Left motor OFF");
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static bool wheels, counters;
// 车轮任务反复执行：读编码器 → 取当前有效指令 → 算左右轮输出 → 更新网页可读的状态。
static void controller(void *context)
{
    TickType_t next=xTaskGetTickCount();
    int64_t previous=esp_timer_get_time(), last_log=previous;
    encoder_sample_t enc={0};
    while (true) {
        vTaskDelayUntil(&next,pdMS_TO_TICKS(CONTROL_PERIOD_MS));
        int64_t now=esp_timer_get_time();
        // 用两次实际采样相隔的秒数换算转速。
        float dt=(now-previous)/1000000.0f;
        previous=now;
        motion_output_t out={0};
        if (counters && encoder_update(dt,&enc)!=ESP_OK) safety_fault("编码器读取失败", false);
        motion_request_t req=safety_poll();
        if (wheels) {
            esp_err_t err = motion_update(req,&enc,dt,&out);
            if (err != ESP_OK) {
                ESP_LOGE("motion","%s (%s), closed=%d request=%.0f,%.0f count=%lld,%lld rpm=%.1f,%.1f",
                    out.fault,esp_err_to_name(err),req.closed,req.left,req.right,
                    (long long)enc.count[0],(long long)enc.count[1],enc.rpm[0],enc.rpm[1]);
                safety_fault(out.fault, out.stall_fault);
            }
        }
        safety_publish(enc,out);
        if ((RUN_MODE==MODE_ENCODER_TEST || RUN_MODE==MODE_PID_TEST) && now-last_log>=250000) {
            ESP_LOGI("test","count=%lld,%lld calibrated=%d RPM=%.2f,%.2f target=%.2f,%.2f duty=%.2f,%.2f",
                (long long)enc.count[0],(long long)enc.count[1],enc.calibrated,enc.rpm[0],enc.rpm[1],
                out.target[0],out.target[1],out.pwm[0],out.pwm[1]);
            last_log=now;
        }
    }
}
// 上电从这里开始。先看 RUN_MODE，再启动这个模式需要的模块。
void app_main(void)
{
    ESP_LOGI("car","RUN_MODE=%d",RUN_MODE);
    if (RUN_MODE == MODE_TOF_TEST) {
        esp_err_t err = car_wifi_start();
        if (err == ESP_OK) err = tof_page_start();
        if (err != ESP_OK) ESP_LOGW("tof", "Web page unavailable: %s", esp_err_to_name(err));
        tof_test_run();
        return;
    }
    if (RUN_MODE == MODE_GPIO_MOTOR_TEST || RUN_MODE == MODE_PWM_COMPARE_TEST) {
        single_motor_test(RUN_MODE == MODE_PWM_COMPARE_TEST);
        return;
    }
    if (!safety_init()) { ESP_LOGE("car","mutex allocation failed"); return; }
    if (RUN_MODE==MODE_SAFE_IDLE) { ESP_LOGI("car","Safe idle"); return; }
    wheels=RUN_MODE==MODE_MOTOR_TEST || RUN_MODE==MODE_PID_TEST || RUN_MODE==MODE_FULL_CAR;
    counters=wheels || RUN_MODE==MODE_ENCODER_TEST;
    esp_err_t err=esc_init();
    if (err==ESP_OK && wheels) err=motion_init();
    if (err==ESP_OK && counters) err=encoder_init();
    if (err==ESP_OK && esc_output_us()) {
        esp_timer_create_args_t args = {.callback=safety_fan_tick, .name="esc_control"};
        esp_timer_handle_t timer;
        err=esp_timer_create(&args,&timer);
        if (err==ESP_OK) err=esp_timer_start_periodic(timer,20000);
    }
    if (err==ESP_OK && RUN_MODE!=MODE_ENCODER_TEST) err=car_wifi_start();
    if (err==ESP_OK && RUN_MODE!=MODE_ENCODER_TEST) err=web_server_start();
    if (err==ESP_OK && xTaskCreate(controller,"wheel_control",4096,NULL,6,NULL)!=pdPASS)
        err=ESP_ERR_NO_MEM;
    if (err!=ESP_OK) {
        ESP_LOGE("car","init failed: %s",esp_err_to_name(err));
        safety_fault("初始化失败", false);
        return;
    }
    safety_ready();
}
