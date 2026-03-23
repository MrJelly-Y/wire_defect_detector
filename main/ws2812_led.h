/**
 * @file ws2812_led.h
 * @brief WS2812 全彩LED驱动 (GPIO 48)
 *
 * LED状态: 蓝色=校准中, 绿色=正常, 红色闪烁=断线, 橙色闪烁=缺陷
 */

#ifndef WS2812_LED_H
#define WS2812_LED_H

#include "esp_err.h"

#define WS2812_GPIO    48

esp_err_t ws2812_init(void);
esp_err_t ws2812_set_color(uint8_t r, uint8_t g, uint8_t b);
esp_err_t ws2812_off(void);

#endif
