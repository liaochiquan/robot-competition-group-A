#include "safety.h"
#include "esc.h"
#include "board_config.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

static SemaphoreHandle_t lock;
static car_status_t status;
static char owner[33];
static unsigned sequence;
static int64_t lease_until, motion_until;
static motion_request_t requested;
static bool stop_pending;
static float fan_request;
static bool fan_stop_pending;
static int64_t controller_seen;

// 松开方向键只停轮子；释放控制权时也撤销令牌，并请求风机停机。
static void stop(bool release)
{
    requested = (motion_request_t){0};
    stop_pending = true;
    motion_until = 0;
    if (release) {
        fan_request = 0;
        fan_stop_pending = true;
        status.owned = false;
        owner[0] = 0;
    }
    if (status.state != CAR_FAULT && status.state != CAR_INIT) status.state = CAR_STOPPED;
}

static void expire(int64_t now)
{
    if (status.owned && now >= lease_until) stop(true);
    if (motion_until && now >= motion_until) stop(true);
}

bool safety_init(void)
{
    lock = xSemaphoreCreateMutex();
    return lock != NULL;
}
void safety_ready(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (status.state == CAR_INIT) status.state = CAR_STANDBY;
    xSemaphoreGive(lock);
}
void safety_connection(bool connected)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    status.connected = connected;
    if (!connected) stop(true);
    xSemaphoreGive(lock);
}
bool safety_claim(char token[33])
{
    xSemaphoreTake(lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    expire(now);
    bool ok = status.connected && !status.owned && status.state != CAR_INIT && status.state != CAR_FAULT;
    if (ok) {
        for (int i = 0; i < 4; i++) snprintf(owner+i*8, 9, "%08lx", (unsigned long)esp_random());
        memcpy(token, owner, sizeof(owner));
        sequence = 0;
        status.owned = true;
        status.state = CAR_READY;
        lease_until = now + OWNER_TIMEOUT_MS * 1000LL;
    }
    xSemaphoreGive(lock);
    return ok;
}
bool safety_command(const char *token, unsigned seq, const char *action, motion_request_t r)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    expire(now);
    /* 无线请求可能乱序。旧的行驶指令不能重新开动车轮，当前控制者的停车请求仍然有效。 */
    bool ok = status.owned && strcmp(owner, token) == 0 &&
              (seq > sequence || strcmp(action,"stop") == 0);
    if (ok && strcmp(action,"motion")==0) {
        ok = isfinite(r.left) && isfinite(r.right) && fabsf(r.left)<=100 && fabsf(r.right)<=100 &&
             (!r.closed || status.enc.calibrated) &&
             (RUN_MODE == MODE_FULL_CAR || (RUN_MODE == MODE_PID_TEST && r.closed) ||
              (RUN_MODE == MODE_MOTOR_TEST && !r.closed)) && (!r.brake || RUN_MODE == MODE_MOTOR_TEST);
        if (ok) {
            requested = r;
            status.state = CAR_RUNNING;
            motion_until = now + MOTION_TIMEOUT_MS * 1000LL;
        }
    } else if (ok && strcmp(action,"stop")==0) stop(false);
    else if (ok && strcmp(action,"release")==0) stop(true);
    else if (ok) ok = strcmp(action,"heartbeat")==0;
    if (ok) {
        if (seq > sequence) sequence = seq;
        lease_until = now + OWNER_TIMEOUT_MS * 1000LL;
    }
    xSemaphoreGive(lock);
    return ok;
}
motion_request_t safety_poll(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    expire(esp_timer_get_time());
    motion_request_t copy = requested;
    if (stop_pending) {
        copy = (motion_request_t){0};
        stop_pending = false;
    }
    xSemaphoreGive(lock);
    return copy;
}
void safety_fault(const char *reason, bool stall_fault)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    stop(true);
    if (status.state != CAR_FAULT || !stall_fault) {
        status.state = CAR_FAULT;
        status.fault = reason;
        status.can_reset_fault = stall_fault;
    }
    xSemaphoreGive(lock);
}
bool safety_reset_stall(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = status.connected && status.state == CAR_FAULT && status.can_reset_fault;
    if (ok) {
        stop(true);
        status.can_reset_fault = false;
        status.fault = NULL;
        status.state = CAR_STANDBY;
    }
    xSemaphoreGive(lock);
    return ok;
}
void safety_publish(encoder_sample_t e, motion_output_t o)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    status.enc=e;
    controller_seen = esp_timer_get_time();
    status.out=o;
    xSemaphoreGive(lock);
}
car_status_t safety_status(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    car_status_t copy=status;
    xSemaphoreGive(lock);
    return copy;
}

bool safety_fan_command(const char *token, unsigned seq, float percent)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    expire(now);
    bool ok = status.owned && !strcmp(owner, token) && (seq > sequence || percent == 0) &&
              status.fan_us > 0 && isfinite(percent) && percent >= 0 &&
              (percent == 0 || status.fan_ready);
    if (ok) {
        if (seq > sequence) sequence = seq;
        fan_request = fminf(percent, 100);
        lease_until = now + OWNER_TIMEOUT_MS * 1000LL;
        if (percent == 0) {
            ok = esp_stop() == ESP_OK;
            status.fan_us = esc_output_us();
            fan_stop_pending = !ok;
            if (!ok) {
                stop(true);
                status.state = CAR_FAULT;
                status.fan_ready = false;
                status.fault = "电调 PWM 更新失败";
                status.can_reset_fault = false;
            }
        }
    }
    xSemaphoreGive(lock);
    return ok;
}

/* 定时器和网页关风机时先拿同一把锁，保证两边不会同时改油门。 */
void safety_fan_tick(void *unused)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    int64_t now = esp_timer_get_time();
    expire(now);
    if (status.owned && now - controller_seen > ESC_CONTROL_TIMEOUT_MS * 1000LL) {
        stop(true);
        status.state = CAR_FAULT;
        status.fault = "控制任务超时";
        status.can_reset_fault = false;
    }
    esp_err_t err = ESP_OK;
    if (fan_stop_pending || fan_request == 0) {
        if (fan_stop_pending || esc_output_us() > ESC_MIN_US) err = esp_stop();
        fan_stop_pending = false;
    } else {
        err = esc_set_throttle(fan_request);
        if (err == ESP_OK) err = esc_update();
    }
    if (err != ESP_OK) {
        stop(true);
        esp_stop();
        status.state = CAR_FAULT;
        status.fault = "电调 PWM 更新失败";
        status.can_reset_fault = false;
    }
    status.fan_ready = esc_ready() && status.state != CAR_FAULT;
    status.fan_us = esc_output_us();
    xSemaphoreGive(lock);
}
