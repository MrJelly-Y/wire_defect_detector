/**
 * @file detection.c
 * @brief 钢丝缺陷检测算法实现
 *
 * 传感器方位角: S0=0, S1=60, S2=120, S3=180, S4=240, S5=300 (度)
 *
 * 检测流程:
 *   读取6路 -> EMA滤波 -> 均值/偏差计算
 *     -> 断线判定(所有传感器<基线40%)
 *     -> 缺陷判定(单传感器偏差>20% + 相邻确认 + 连续3次)
 *     -> 加权方位角计算
 */

#include "detection.h"
#include "esp_log.h"
#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DETECT";

static const float angle[HALL_SENSOR_COUNT] = {
    0.0f, 60.0f, 120.0f, 180.0f, 240.0f, 300.0f
};

static float baseline[HALL_SENSOR_COUNT] = {0};
static float filtered[HALL_SENSOR_COUNT] = {0};
static bool calibrated = false;
static int break_count    = 0;
static int defect_count   = 0;
static int defect_idx_buf = -1;

esp_err_t detection_calibrate(int sample_count, int interval_ms)
{
    if (sample_count <= 0 || interval_ms <= 0) return ESP_ERR_INVALID_ARG;

    float accum[HALL_SENSOR_COUNT] = {0};
    hall_readings_t rd;

    ESP_LOGI(TAG, "开始校准 (%d 次采样, 间隔 %d ms)...", sample_count, interval_ms);

    for (int s = 0; s < sample_count; s++) {
        esp_err_t ret = hall_sensor_read(&rd);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "校准过程中传感器读取失败");
            return ret;
        }
        for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
            accum[i] += rd.voltage_mv[i];
        }
        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }

    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        baseline[i] = accum[i] / sample_count;
        filtered[i] = baseline[i];
    }

    break_count    = 0;
    defect_count   = 0;
    defect_idx_buf = -1;
    calibrated = true;

    ESP_LOGI(TAG, "校准完成! 基线值:");
    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        ESP_LOGI(TAG, "  S%d [%3.0f deg] = %.1f mV", i, angle[i], baseline[i]);
    }
    return ESP_OK;
}

det_result_t detection_analyze(const hall_readings_t *readings)
{
    det_result_t result = {0};
    result.status        = DET_NORMAL;
    result.defect_sensor = -1;

    if (!calibrated) {
        result.status = DET_CALIBRATING;
        return result;
    }

    /* EMA 滤波 */
    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        filtered[i] = DET_EMA_ALPHA * readings->voltage_mv[i]
                    + (1.0f - DET_EMA_ALPHA) * filtered[i];
    }

    /* 计算均值 */
    float cur_mean = 0, base_mean = 0;
    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        cur_mean  += filtered[i];
        base_mean += baseline[i];
    }
    cur_mean  /= HALL_SENSOR_COUNT;
    base_mean /= HALL_SENSOR_COUNT;

    result.magnitude_ratio = (base_mean > 0.0f) ? (cur_mean / base_mean) : 0.0f;

    /* 断线检测: 所有传感器低于基线的40% */
    bool all_low = true;
    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        float ratio = (baseline[i] > 0.0f) ? (filtered[i] / baseline[i]) : 0.0f;
        if (ratio > DET_BREAK_RATIO) { all_low = false; break; }
    }
    if (all_low) {
        break_count++;
        if (break_count >= DET_CONFIRM_COUNT) {
            result.status     = DET_BREAK;
            result.confidence = fminf(1.0f, 1.0f - result.magnitude_ratio);
            return result;
        }
    } else {
        break_count = 0;
    }

    /* 缺陷检测: 单传感器偏差 > 阈值 */
    float max_dev = 0.0f;
    int   max_idx = -1;
    for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
        float dev = (cur_mean > 0.0f)
                  ? fabsf(filtered[i] - cur_mean) / cur_mean : 0.0f;
        result.deviations[i] = dev;
        if (dev > max_dev) { max_dev = dev; max_idx = i; }
    }

    if (max_dev > DET_DEFECT_THRESHOLD && max_idx >= 0) {
        int prev = (max_idx + HALL_SENSOR_COUNT - 1) % HALL_SENSOR_COUNT;
        int next = (max_idx + 1) % HALL_SENSOR_COUNT;
        float adj_dev = fmaxf(result.deviations[prev], result.deviations[next]);

        if (adj_dev >= DET_DEFECT_THRESHOLD * DET_ADJ_CONFIRM) {
            if (max_idx == defect_idx_buf) {
                defect_count++;
            } else {
                defect_count   = 1;
                defect_idx_buf = max_idx;
            }
            if (defect_count >= DET_CONFIRM_COUNT) {
                result.status        = DET_DEFECT;
                result.defect_sensor = max_idx;
                float w_sum = 0.0f, a_sum = 0.0f;
                for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
                    float w = result.deviations[i] * result.deviations[i];
                    w_sum += w;
                    a_sum += w * angle[i];
                }
                result.defect_angle_deg = (w_sum > 0.0f) ? a_sum / w_sum : angle[max_idx];
                result.confidence = fminf(1.0f, max_dev / (DET_DEFECT_THRESHOLD * 3.0f));
                return result;
            }
        } else {
            defect_count = 0;
            defect_idx_buf = -1;
        }
    } else {
        defect_count = 0;
        defect_idx_buf = -1;
    }

    result.confidence = 1.0f - fminf(1.0f, max_dev / DET_DEFECT_THRESHOLD);
    return result;
}

const float *detection_get_baseline(void) { return baseline; }
bool detection_is_calibrated(void) { return calibrated; }
