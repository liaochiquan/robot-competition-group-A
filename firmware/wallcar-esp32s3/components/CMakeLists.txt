# 新增有 .c 文件的模块时，在这里登记目录名；下一行也会把它加入头文件搜索路径。
set(src_dirs MOTOR ENCODER PID MOTION ESC WIFI WEB_SERVER SAFETY TOF TOF/uld)
set(include_dirs BOARD ${src_dirs})
set(requires driver esp_wifi esp_event esp_netif nvs_flash esp_http_server esp_timer json)
idf_component_register(
    SRC_DIRS ${src_dirs}
    INCLUDE_DIRS ${include_dirs}
    REQUIRES ${requires}
    # 把网页装入固件。改网页后也要重新编译、烧录。
    EMBED_TXTFILES "WEB_SERVER/index.html" "TOF/heatmap.html"
)

