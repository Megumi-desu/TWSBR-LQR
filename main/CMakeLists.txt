idf_component_register(SRCS "main.c" "app_lqr.c" "lqr_engine.c"
                            "ctrl_cycle.c" "console.c" "app_common.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES twsbr_platform twsbr_logger esp_driver_uart esp_app_format
                                     esp_hw_support esp_timer freertos log)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion)
