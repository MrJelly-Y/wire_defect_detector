/**
 * @file hall_sensor.c
 * @brief 6路线性霍尔传感器驱动实现
 *
 * ADC1 通道映射 (ESP32-S3):
 *   GPIO 4 -> ADC1_CH3,  GPIO 5 -> ADC1_CH4
 *   GPIO 6 -> ADC1_CH5,  GPIO 7 -> ADC1_CH6
 *   GPIO 8 -> ADC1_CH7,  GPIO 9 -> ADC1_CH8
 *
 * 12dB衰减 -> 0~3.3V, 每次读取32次采样取平均
 */

#include "hall_sensor.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "HALL";

static adc_oneshot_unit_handle_t adc_handle = NULL;
static adc_cali_handle_t         cali_handle = NULL;
static bool                      cali_ok     = false;

static const adc_channel_t adc_channels[HALL_SENSOR_COUNT] = {
    ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5,
    ADC_CHANNEL_6, ADC_CHANNEL_7, ADC_CHANNEL_8,
};

esp_err_t hall_sensor_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &adc_handle),
                        TAG, "Failed to create ADC unit");

    adc_oneshot_chan_cfg_t ch_cfg = {
        .atten      = ADC_ATTEN_DB_12,
        .bitwidth   = ADC_BITWIDTH_12,
    };
    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        ESP_RETURN_ON_ERROR(
            adc_oneshot_config_channel(adc_handle, adc_channels[i], &ch_cfg),
            TAG, "Failed to config channel %d", i);
    }

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id    = ADC_UNIT_1,
        .atten      = ADC_ATTEN_DB_12,
        .bitwidth   = ADC_BITWIDTH_12,
    };
    esp_err_t ret = adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle);
    if (ret == ESP_OK) {
        cali_ok = true;
        ESP_LOGI(TAG, "ADC calibration enabled");
    } else {
        ESP_LOGW(TAG, "ADC calibration unavailable, using raw estimate");
    }

    ESP_LOGI(TAG, "6x Hall sensors ready (GPIO 4-9)");
    return ESP_OK;
}

esp_err_t hall_sensor_read(hall_readings_t *readings)
{
    if (!readings || !adc_handle) return ESP_ERR_INVALID_ARG;

    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        uint32_t sum = 0;
        for (int s = 0; s < HALL_ADC_SAMPLES; s++) {
            int raw;
            esp_err_t ret = adc_oneshot_read(adc_handle, adc_channels[i], &raw);
            if (ret != ESP_OK) return ret;
            sum += (uint32_t)raw;
        }
        readings->raw[i] = (float)sum / HALL_ADC_SAMPLES;

        if (cali_ok) {
            int mv = 0;
            adc_cali_raw_to_voltage(cali_handle, (int)readings->raw[i], &mv);
            readings->voltage_mv[i] = (float)mv;
        } else {
            readings->voltage_mv[i] = readings->raw[i] * 3300.0f / 4095.0f;
        }
    }
    return ESP_OK;
}
