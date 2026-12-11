# 登记上电入口 main.c。各功能模块在 components/CMakeLists.txt 中统一管理。
idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS ".")
