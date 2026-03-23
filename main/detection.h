/**
 * @file detection.h
 * @brief 钢丝缺陷检测算法
 *
 * 检测原理:
 *   6个线性霍尔传感器以60度间隔环绕钢丝排列。
 *   钢丝(铁磁体)会集中/扭曲磁场, 完好时各传感器读数对称。
 *   断线或局部缺陷会破坏这种对称性。
 *
 * 可调参数:
 *   DET_BREAK_RATIO      0.40  断线判定比例
 *   DET_DEFECT_THRESHOLD 0.20  缺陷偏差阈值
 *   DET_ADJ_CONFIRM      0.25  相邻确认系数
 *   DET_EMA_ALPHA        0.25  EMA滤波系数
 *   DET_CONFIRM_COUNT    3     连续确认次数
 */

#ifndef DETECTION_H
#define DETECTION_H

#include <stdint.h>
#include <stdbool.h>
#include "hall_sensor.h"

#define DET_BREAK_RATIO         0.40f
#define DET_DEFECT_THRESHOLD    0.20f
#define DET_ADJ_CONFIRM         0.25f
#define DET_EMA_ALPHA           0.25f
#define DET_CONFIRM_COUNT       3

typedef enum {
    DET_NORMAL      = 0,
    DET_BREAK       = 1,
    DET_DEFECT      = 2,
    DET_CALIBRATING = 3,
} det_status_t;

typedef struct {
    det_status_t status;
    int          defect_sensor;
    float        defect_angle_deg;
    float        confidence;
    float        deviations[6];
    float        magnitude_ratio;
} det_result_t;

esp_err_t detection_calibrate(int sample_count, int interval_ms);
det_result_t detection_analyze(const hall_readings_t *readings);
const float *detection_get_baseline(void);
bool detection_is_calibrated(void);

#endif
