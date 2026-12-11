#include "web_server.h"
#include "board_config.h"
#include "safety.h"
#include "esp_http_server.h"
#include "cJSON.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
// 编译时已把 index.html 装进固件，访问首页就能直接读到页面。
extern const char page[] asm("_binary_index_html_start");

static esp_err_t reply(httpd_req_t *r, const char *status, const char *json)
{
    httpd_resp_set_status(r,status);
    httpd_resp_set_type(r,"application/json");
    httpd_resp_set_hdr(r,"Cache-Control","no-store");
    return httpd_resp_sendstr(r,json);
}
static esp_err_t index_page(httpd_req_t *r)
{
    httpd_resp_set_type(r,"text/html; charset=utf-8");
    return httpd_resp_sendstr(r,page);
}
static esp_err_t get_status(httpd_req_t *r)
{
    car_status_t s = safety_status();
    const char *states[]={"初始化","待机","就绪","行驶指令生效","已停车","故障"};
    char data[640];
    snprintf(data,sizeof(data),"{\"state\":\"%s\",\"mode\":%d,\"connected\":%d,\"owned\":%d,"
        "\"calibrated\":%d,\"fault\":\"%s\",\"can_reset_fault\":%d,\"count\":[%lld,%lld],\"rpm\":[%.2f,%.2f],"
        "\"target\":[%.2f,%.2f],\"pwm\":[%.2f,%.2f],\"fan_ready\":%d,\"fan_us\":%d}",
        states[s.state],RUN_MODE,s.connected,s.owned,s.enc.calibrated,s.fault?s.fault:"",
        s.can_reset_fault,
        (long long)s.enc.count[0],(long long)s.enc.count[1],s.enc.rpm[0],s.enc.rpm[1],
        s.out.target[0],s.out.target[1],s.out.pwm[0],s.out.pwm[1],s.fan_ready,s.fan_us);
    return reply(r,"200 OK",data);
}
// 收齐请求、检查 JSON，再交给安全模块核对权限。车轮由控制任务统一更新。
static esp_err_t command(httpd_req_t *r)
{
    char body[384], type[40], token[34]={0};
    if (httpd_req_get_hdr_value_str(r,"Content-Type",type,sizeof(type)) != ESP_OK ||
        strcmp(type,"application/json") || !r->content_len || r->content_len >= sizeof(body))
        return reply(r,"400 Bad Request","{}");
    size_t got=0;
    while (got < r->content_len) {
        int n=httpd_req_recv(r,body+got,r->content_len-got);
        if (n<=0) return ESP_FAIL;
        got+=n;
    }
    body[got]=0;
    if (memchr(body,0,got)) return reply(r,"400 Bad Request","{}");
    cJSON *j=cJSON_ParseWithOpts(body,NULL,true);
    if (!cJSON_IsObject(j)) {
        cJSON_Delete(j);
        return reply(r,"400 Bad Request","{}");
    }
    const char *action=r->user_ctx;
    char response[64]="{}";
    const char *result="403 Forbidden";
    motion_request_t req={0};
    if (!strcmp(action,"system")) {
        const cJSON *op=cJSON_GetObjectItemCaseSensitive(j,"action");
        action=cJSON_IsString(op)?op->valuestring:"";
        if (strcmp(action,"claim") && strcmp(action,"release") && strcmp(action,"reset_fault")) action="";
    }
    if (!strcmp(action,"claim")) {
        if (safety_claim(token)) {
            snprintf(response,sizeof(response),"{\"token\":\"%s\"}",token);
            result="200 OK";
        } else result="409 Conflict";
    } else if (!strcmp(action,"reset_fault")) {
        result = safety_reset_stall() ? "200 OK" : "409 Conflict";
    } else {
        const cJSON *seq=cJSON_GetObjectItemCaseSensitive(j,"seq");
        bool valid=cJSON_IsNumber(seq) && seq->valuedouble>=1 && seq->valuedouble<=2147483647 &&
                   seq->valuedouble==floor(seq->valuedouble);
        if (!strcmp(action,"motion")) {
            const cJSON *left=cJSON_GetObjectItemCaseSensitive(j,"left");
            const cJSON *right=cJSON_GetObjectItemCaseSensitive(j,"right");
            const cJSON *closed=cJSON_GetObjectItemCaseSensitive(j,"closed");
            const cJSON *brake=cJSON_GetObjectItemCaseSensitive(j,"brake");
            valid=valid && cJSON_IsNumber(left) && cJSON_IsNumber(right) && cJSON_IsBool(closed) &&
                  (!brake || cJSON_IsBool(brake));
            if (valid) req=(motion_request_t){left->valuedouble,right->valuedouble,cJSON_IsTrue(closed),cJSON_IsTrue(brake)};
        }
        if (!valid) result="400 Bad Request";
        else if (httpd_req_get_hdr_value_str(r,"X-Control-Token",token,sizeof(token))==ESP_OK) {
            if (!strcmp(action,"fan")) {
                const cJSON *p=cJSON_GetObjectItemCaseSensitive(j,"percent");
                if (!cJSON_IsNumber(p) || !isfinite(p->valuedouble) || p->valuedouble<0)
                    result="400 Bad Request";
                else if (safety_fan_command(token,(unsigned)seq->valuedouble,fmin(100,p->valuedouble)))
                    result="200 OK";
            }
            else if (safety_command(token,(unsigned)seq->valuedouble,action,req)) result="200 OK";
        }
    }
    cJSON_Delete(j);
    return reply(r,result,response);
}
esp_err_t web_server_start(void)
{
    httpd_config_t config=HTTPD_DEFAULT_CONFIG();
    config.recv_wait_timeout=2;
    httpd_handle_t server;
    esp_err_t err=httpd_start(&server,&config);
    if (err!=ESP_OK) return err;
    httpd_uri_t routes[]={
        {.uri="/",.method=HTTP_GET,.handler=index_page},
        {.uri="/api/status",.method=HTTP_GET,.handler=get_status},
        {.uri="/api/system",.method=HTTP_POST,.handler=command,.user_ctx="system"},
        {.uri="/api/motion",.method=HTTP_POST,.handler=command,.user_ctx="motion"},
        {.uri="/api/heartbeat",.method=HTTP_POST,.handler=command,.user_ctx="heartbeat"},
        {.uri="/api/stop",.method=HTTP_POST,.handler=command,.user_ctx="stop"},
        {.uri="/api/fan",.method=HTTP_POST,.handler=command,.user_ctx="fan"}};
    for (size_t i=0;i<sizeof(routes)/sizeof(routes[0]);i++) {
        err=httpd_register_uri_handler(server,&routes[i]);
        if (err!=ESP_OK) {
            httpd_stop(server);
            return err;
        }
    }
    return ESP_OK;
}
