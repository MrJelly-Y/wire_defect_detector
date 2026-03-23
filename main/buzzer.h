/**
 * @file buzzer.h
 * @brief 无源蜂鸣器驱动 (GPIO 10, LEDC PWM)
 */

#ifndef BUZZER_H
#define BUZZER_H

#include "esp_err.h"

#define BUZZER_GPIO    10

esp_err_t buzzer_init(void);
esp_err_t buzzer_on(uint32_t freq_hz);
esp_err_t buzzer_off(void);
esp_err_t buzzer_beep(uint32_t duration_ms, uint32_t freq_hz);

#endif
