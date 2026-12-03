idf_component_register(SRCS "twsbr_logger.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES twsbr_platform fatfs sdmmc esp_driver_sdspi esp_driver_spi
                                     vfs esp_timer freertos log)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion)
