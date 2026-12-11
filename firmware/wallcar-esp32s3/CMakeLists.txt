# 先加载 ESP-IDF 的构建规则，再用 project(car) 指定固件名称。
cmake_minimum_required(VERSION 3.5)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(car)
