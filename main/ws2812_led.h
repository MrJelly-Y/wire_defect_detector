/**
 * @file ws2812_led.h
 * @brief WS2812 全彩LED驱动 (GPIO 48) - 6颗灯珠，每颗对应一个霍尔传感器
 *
 * LED颜色:
 *   绿色 = 传感器正常
 *   黄色 = 轻微偏差 (10%~20%)
 *   橙色 = 中等偏差 (20%~40%)
 *   红色 = 严重偏差 (>40%)
 *   蓝色 = 校准中
 *   紫色闪烁 = 断线
 */

#ifndef WS2812_LED_H
#define WS2812_LED_H

#include "esp_err.h"

#define WS2812_GPIO         48
#define WS2812_LED_COUNT    6

esp_err_t ws2812_init(void);

/* 设置单颗灯珠颜色 (index: 0~5, 对应 S0~S5) */
esp_err_t ws2812_set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b);

/* 设置所有灯珠同一颜色 */
esp_err_t ws2812_set_all(uint8_t r, uint8_t g, uint8_t b);

/* 根据偏差百分比自动选颜色并设置对应灯珠 */
esp_err_t ws2812_set_deviation(uint8_t index, float deviation_pct);

/* 关闭所有灯珠 */
esp_err_t ws2812_off(void);

#endif
