#include "wifi.h"
#include "board_config.h"
#include "safety.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

// 手机离开热点时通知安全模块撤销控制权，重新连上也要再点一次启动。
static void event(void *ctx, esp_event_base_t base, int32_t id, void *payload)
{
    if (id == WIFI_EVENT_AP_STACONNECTED) safety_connection(true);
    if (id == WIFI_EVENT_AP_STADISCONNECTED || id == WIFI_EVENT_AP_STOP) safety_connection(false);
}
esp_err_t car_wifi_start(void)
{
    ESP_RETURN_ON_ERROR(nvs_flash_init(),"wifi","NVS");
    ESP_RETURN_ON_ERROR(esp_netif_init(),"wifi","netif");
    ESP_RETURN_ON_ERROR(esp_event_loop_create_default(),"wifi","event loop");
    esp_netif_t *net = esp_netif_create_default_wifi_ap();
    if (!net) return ESP_ERR_NO_MEM;
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&init),"wifi","init");
    if (RUN_MODE != MODE_TOF_TEST) {
        ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT,ESP_EVENT_ANY_ID,event,NULL),"wifi","events");
    }
    wifi_config_t config = {.ap = {.ssid=WIFI_SSID, .password=WIFI_PASSWORD,
        .max_connection=1, .channel=1, .authmode=WIFI_AUTH_WPA2_PSK}};
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_AP),"wifi","AP mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP,&config),"wifi","AP config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(),"wifi","start");
    esp_netif_ip_info_t ip;
    ESP_RETURN_ON_ERROR(esp_netif_get_ip_info(net,&ip),"wifi","IP");
    ESP_LOGI("wifi","%s http://" IPSTR, WIFI_SSID, IP2STR(&ip.ip));
    return ESP_OK;
}
