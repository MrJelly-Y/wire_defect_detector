/**
 * @file hall_sensor.h
 * @brief 6路线性霍尔传感器驱动 (GPIO 4-9, 60度均匀分布)
 *
 * 传感器布局 (俯视图, 钢丝穿过中心):
 *              S0 (0度)
 *         S5(300度)   S1(60度)
 *         S4(240度)   S2(120度)
 *              S3 (180度)
 */

#ifndef HALL_SENSOR_H
#define HALL_SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#define HALL_SENSOR_COUNT     6
#define HALL_ADC_SAMPLES      32

#define HALL_GPIO_S0          4
#define HALL_GPIO_S1          5
#define HALL_GPIO_S2          6
#define HALL_GPIO_S3          7
#define HALL_GPIO_S4          8
#define HALL_GPIO_S5          9

typedef struct {
    float raw[HALL_SENSOR_COUNT];
    float voltage_mv[HALL_SENSOR_COUNT];
} hall_readings_t;

esp_err_t hall_sensor_init(void);
esp_err_t hall_sensor_read(hall_readings_t *readings);

#endif
