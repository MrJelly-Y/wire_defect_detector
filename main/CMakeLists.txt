idf_component_register(
    SRCS
        "main.c"
        "hall_sensor.c"
        "ws2812_led.c"
        "buzzer.c"
        "detection.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_adc
)
