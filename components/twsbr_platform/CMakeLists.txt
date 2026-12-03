idf_component_register(SRCS "twsbr_safe_io.c" "twsbr_motor.c" "twsbr_encoder.c"
                            "twsbr_mpu6050.c" "twsbr_vbat.c" "twsbr_angle_filter.c" "twsbr_led.c"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio
                       PRIV_REQUIRES esp_driver_i2c esp_driver_ledc esp_driver_pcnt esp_adc
                                     esp_timer freertos log)

target_compile_options(${COMPONENT_LIB} PRIVATE -Wdouble-promotion)
