idf_component_register(
    SRCS "mini_camera.c"
    INCLUDE_DIRS "."
    REQUIRES
        fatfs
        sdmmc
        esp_driver_sdmmc
        esp_driver_gpio
        esp_driver_spi
        esp_lcd
        esp_adc
        esp_mm
        esp_driver_ledc
        esp_timer
)