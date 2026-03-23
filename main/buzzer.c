/**
 * @file buzzer.c
 * @brief 无源蜂鸣器驱动实现 (LEDC PWM)
 *
 * Timer: 13-bit, LEDC_TIMER_0, 默认2kHz, 占空比50%
 */

#include "buzzer.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "BUZZER";

#define LEDC_MODE       LEDC_LOW_SPEED_MODE
#define LEDC_TIMER      LEDC_TIMER_0
#define LEDC_CHANNEL    LEDC_CHANNEL_0
#define LEDC_DUTY       4096
#define LEDC_FREQ_DEF   2000

static uint32_t current_freq = LEDC_FREQ_DEF;

esp_err_t buzzer_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode      = LEDC_MODE,
        .duty_resolution = LEDC_TIMER_13_BIT,
        .timer_num       = LEDC_TIMER,
        .freq_hz         = (uint32_t)LEDC_FREQ_DEF,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg),
                        TAG, "Failed to config LEDC timer");

    ledc_channel_config_t ch_cfg = {
        .gpio_num   = BUZZER_GPIO,
        .speed_mode = LEDC_MODE,
        .channel    = LEDC_CHANNEL,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_TIMER,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_cfg),
                        TAG, "Failed to config LEDC channel");

    ESP_LOGI(TAG, "Buzzer ready (GPIO %d)", BUZZER_GPIO);
    return ESP_OK;
}

esp_err_t buzzer_on(uint32_t freq_hz)
{
    if (freq_hz > 0 && freq_hz != current_freq) {
        ESP_RETURN_ON_ERROR(ledc_set_freq(LEDC_MODE, LEDC_TIMER, freq_hz),
                            TAG, "Failed to set frequency");
        current_freq = freq_hz;
    }
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, LEDC_DUTY);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
    return ESP_OK;
}

esp_err_t buzzer_off(void)
{
    ledc_set_duty(LEDC_MODE, LEDC_CHANNEL, 0);
    ledc_update_duty(LEDC_MODE, LEDC_CHANNEL);
    return ESP_OK;
}

esp_err_t buzzer_beep(uint32_t duration_ms, uint32_t freq_hz)
{
    buzzer_on(freq_hz);
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
    buzzer_off();
    return ESP_OK;
}
