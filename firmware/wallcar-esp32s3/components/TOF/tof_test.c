#include <stdio.h>
#include "tof_test.h"
#include "esp_http_server.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vl53l7cx_api.h"

#define TOF_SDA GPIO_NUM_8
#define TOF_SCL GPIO_NUM_9
#define TOF_I2C_HZ 400000
#define TOF_FRAME_HZ 5

// 放在静态内存中，避免固件传输缓冲区占用主任务栈。
static VL53L7CX_Configuration sensor;
static VL53L7CX_ResultsData frame;
static const char *TAG = "tof";
// 网页任务只读快照，I²C 和 ULD 始终由同一任务访问。
static portMUX_TYPE page_lock = portMUX_INITIALIZER_UNLOCKED;
static char latest[640] = "等待传感器初始化";

static void publish(const char *message)
{
    portENTER_CRITICAL(&page_lock);
    strlcpy(latest, message, sizeof(latest));
    portEXIT_CRITICAL(&page_lock);
}

static esp_err_t show_page(httpd_req_t *req)
{
    extern const char page[] asm("_binary_heatmap_html_start");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, page);
}

static esp_err_t get_frame(httpd_req_t *req)
{
    char snapshot[sizeof(latest)];
    portENTER_CRITICAL(&page_lock);
    memcpy(snapshot, latest, sizeof(snapshot));
    portEXIT_CRITICAL(&page_lock);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, snapshot);
}

esp_err_t tof_page_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    httpd_handle_t server;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) return err;
    httpd_uri_t route = {.uri="/", .method=HTTP_GET, .handler=show_page};
    err = httpd_register_uri_handler(server, &route);
    if (err == ESP_OK) {
        httpd_uri_t data = {.uri="/api/frame", .method=HTTP_GET, .handler=get_frame};
        err = httpd_register_uri_handler(server, &data);
    }
    if (err != ESP_OK) httpd_stop(server);
    return err;
}

static bool ok(const char *step, uint8_t status)
{
    if (status == 0) return true;
    ESP_LOGE(TAG, "%s failed: ULD status %u", step, status);
    char message[96];
    snprintf(message, sizeof(message), "%s failed: ULD status %u", step, status);
    publish(message);
    return false;
}

static void print_frame(void)
{
    char matrix[sizeof(latest)];
    char *out = matrix;
    out += sprintf(out, "frame %u (mm), zone 0..63\n", sensor.streamcount);
    for (int zone = 0; zone < 64; ++zone) {
        // 配置为每区一个目标。只显示检测到目标且状态为 5 的距离。
        if (frame.nb_target_detected[zone] && frame.target_status[zone] == 5) {
            out += sprintf(out, " %5d", frame.distance_mm[zone]);
        } else {
            out += sprintf(out, "    --");
        }
        if (zone % 8 == 7) *out++ = '\n';
    }
    *out = '\0';
    publish(matrix);
    fputs(matrix, stdout);
}

void tof_test_run(void)
{
    i2c_config_t bus = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = TOF_SDA, .scl_io_num = TOF_SCL,
        .sda_pullup_en = GPIO_PULLUP_DISABLE, .scl_pullup_en = GPIO_PULLUP_DISABLE,
        .master.clk_speed = TOF_I2C_HZ,
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0, &bus));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, bus.mode, 0, 0, 0));
    sensor.platform.address = VL53L7CX_DEFAULT_I2C_ADDRESS;
    vTaskDelay(pdMS_TO_TICKS(100));
    uint8_t alive = 0;
    ESP_LOGI(TAG, "Probing address 0x29 on SDA=%d SCL=%d", TOF_SDA, TOF_SCL);
    if (!ok("identify", vl53l7cx_is_alive(&sensor, &alive))) return;
    if (!alive) {
        ESP_LOGE(TAG, "Unexpected sensor ID/revision at 0x29");
        publish("0x29 设备识别失败，请检查模块型号与接线");
        return;
    }
    ESP_LOGI(TAG, "ID accepted, uploading firmware");
    publish("已识别传感器，正在上传固件");
    if (!ok("init", vl53l7cx_init(&sensor))) return;
    if (!ok("resolution", vl53l7cx_set_resolution(&sensor, VL53L7CX_RESOLUTION_8X8))) return;
    if (!ok("frequency", vl53l7cx_set_ranging_frequency_hz(&sensor, TOF_FRAME_HZ))) return;
    if (!ok("start", vl53l7cx_start_ranging(&sensor))) return;
    int64_t last_frame = esp_timer_get_time();
    while (true) {
        uint8_t ready = 0;
        if (!ok("poll", vl53l7cx_check_data_ready(&sensor, &ready))) break;
        if (ready) {
            if (!ok("read frame", vl53l7cx_get_ranging_data(&sensor, &frame))) break;
            last_frame = esp_timer_get_time();
            print_frame();
        } else if (esp_timer_get_time() - last_frame > 3000000) {
            ESP_LOGE(TAG, "No new frame for 3 seconds");
            publish("已连续 3 秒没有新帧，请检查模块连接");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ok("stop", vl53l7cx_stop_ranging(&sensor));
}
