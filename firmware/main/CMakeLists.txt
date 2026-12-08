set(srcs "main.c" "settings.c" "tmc2209.c" "stepper.c" "motor.c" "buttons.c" "io.c" "matter_ctl.cpp")
if(CONFIG_JAL_POSITION_SENSOR)
    list(APPEND srcs "possensor.c")
endif()

idf_component_register(
    SRCS ${srcs}
    INCLUDE_DIRS "."
    PRIV_REQUIRES driver esp_driver_i2c esp_timer nvs_flash esp_matter
)

target_compile_options(${COMPONENT_LIB} PRIVATE "-DCHIP_HAVE_CONFIG_H")
