/**
 * @file main.c
 * @brief 钢丝缺陷检测系统 - 主程序
 *
 * 硬件: ESP32-S3
 *   GPIO 4~9  -> 6x 线性霍尔传感器 (ADC)
 *   GPIO 48   -> WS2812 全彩LED x6 (RMT, 每颗对应一个传感器)
 *   GPIO 10   -> 无源蜂鸣器 (LEDC PWM)
 *
 * 传感器布局 (60度均匀分布):
 *               S0 (0度)
 *          S5(300)   S1(60)
 *               |钢丝|
 *          S4(240)   S2(120)
 *               S3 (180)
 *
 * LED (每颗对应一个传感器):
 *   绿色 = 正常 (偏差<10%)
 *   黄色 = 轻微偏差 (10%~20%)
 *   橙色 = 中等偏差 (20%~40%)
 *   红色 = 严重偏差 (>40%)
 *   蓝色 = 校准中 (全部)
 *   紫色闪烁 = 断线 (全部)
 * 蜂鸣: 静音=正常 持续2kHz=断线 间歇1.5kHz=缺陷
 * 串口: 'c' = 重新校准
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "hall_sensor.h"
#include "ws2812_led.h"
#include "buzzer.h"
#include "detection.h"

static const char *TAG = "WIRE_DET";

#define MAIN_LOOP_MS       100
#define LOG_EVERY_N_LOOPS  10

static uint32_t tick = 0;

static void print_sensor_ring(const hall_readings_t *r, const det_result_t *d)
{
    ESP_LOGI(TAG, "                 +-------------+");
    ESP_LOGI(TAG, "                 | S0: %6.1fmV |%s",
             r->voltage_mv[0], d->defect_sensor == 0 ? " <-- DEFECT" : "");
    ESP_LOGI(TAG, "    +------------+             +------------+");
    ESP_LOGI(TAG, "    | S5:%6.1fmV |   钢丝中心  | S1:%6.1fmV|%s",
             r->voltage_mv[5], r->voltage_mv[1],
             d->defect_sensor == 1 ? " <-- DEFECT" :
             d->defect_sensor == 5 ? " DEFECT -->" : "");
    ESP_LOGI(TAG, "    +------------+             +------------+");
    ESP_LOGI(TAG, "    | S4:%6.1fmV |             | S2:%6.1fmV|%s",
             r->voltage_mv[4], r->voltage_mv[2],
             d->defect_sensor == 2 ? " <-- DEFECT" :
             d->defect_sensor == 4 ? " DEFECT -->" : "");
    ESP_LOGI(TAG, "    +------------+-------------+------------+");
    ESP_LOGI(TAG, "                 | S3: %6.1fmV |%s",
             r->voltage_mv[3], d->defect_sensor == 3 ? " <-- DEFECT" : "");
    ESP_LOGI(TAG, "                 +-------------+");
}

/**
 * @brief 更新6颗LED, 每颗根据对应传感器的偏差百分比显示不同颜色
 *
 * 正常: 绿色 | 轻微: 黄色 | 中等: 橙色 | 严重: 红色
 * 断线时全部紫色闪烁, 校准时全部蓝色
 */
static void update_led(const det_result_t *result)
{
    switch (result->status) {
    case DET_NORMAL:
        /* 每颗灯珠根据对应传感器的偏差百分比显示颜色 */
        for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
            float dev_pct = fabsf(result->deviations[i]) * 100.0f;
            ws2812_set_deviation(i, dev_pct);
        }
        break;

    case DET_BREAK:
        /* 断线: 全部紫色闪烁 */
        if ((tick / 3) % 2 == 0) {
            ws2812_set_all(180, 0, 255);  /* 紫色 */
        } else {
            ws2812_set_all(40, 0, 60);    /* 暗紫 */
        }
        break;

    case DET_DEFECT:
        /* 缺陷: 正常传感器显示绿色, 缺陷传感器红色闪烁 */
        for (int i = 0; i < HALL_SENSOR_COUNT; i++) {
            if (i == result->defect_sensor) {
                /* 缺陷传感器: 红色闪烁 */
                if ((tick / 5) % 2 == 0) {
                    ws2812_set_pixel(i, 255, 0, 0);
                } else {
                    ws2812_set_pixel(i, 60, 0, 0);
                }
            } else {
                /* 其他传感器: 绿色 */
                ws2812_set_pixel(i, 0, 255, 0);
            }
        }
        break;

    default: break;
    }
}

static void update_buzzer(const det_result_t *result)
{
    switch (result->status) {
    case DET_NORMAL:  buzzer_off(); break;
    case DET_BREAK:   buzzer_on(2000); break;
    case DET_DEFECT:
        if ((tick / 5) % 2 == 0) buzzer_on(1500); else buzzer_off();
        break;
    default: break;
    }
}

static void check_serial_cmd(void)
{
    uint8_t buf[1];
    if (uart_read_bytes(UART_NUM_0, buf, 1, 0) <= 0) return;
    if (buf[0] == 'c' || buf[0] == 'C') {
        ESP_LOGI(TAG, ">>> 重新校准 <<<");
        ws2812_set_all(0, 0, 255);  /* 校准中: 全部蓝色 */
        buzzer_off();
        detection_calibrate(100, 30);
        buzzer_beep(200, 2000);
        tick = 0;
        ESP_LOGI(TAG, "校准完成! 发送 'c' 可重新校准.");
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "=== 钢丝缺陷检测系统 v2.0 ===");
    ESP_LOGI(TAG, "6x Hall Sensor + 6x WS2812 LED");

    ESP_ERROR_CHECK(hall_sensor_init());
    ESP_ERROR_CHECK(ws2812_init());
    ESP_ERROR_CHECK(buzzer_init());

    /* 校准: 全部蓝色 */
    ws2812_set_all(0, 0, 255);
    detection_calibrate(100, 30);
    buzzer_beep(200, 2000);
    ESP_LOGI(TAG, "校准完成! 发送 'c' 可重新校准.");

    while (1) {
        check_serial_cmd();

        hall_readings_t readings;
        if (hall_sensor_read(&readings) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_MS));
            continue;
        }

        det_result_t result = detection_analyze(&readings);
        update_led(&result);
        update_buzzer(&result);

        tick++;
        if (tick % LOG_EVERY_N_LOOPS == 0) {
            switch (result.status) {
            case DET_NORMAL:
                ESP_LOGI(TAG, "[OK] 均值:%.1fmV 比值:%.2f 置信:%.0f%%",
                         readings.voltage_mv[0], result.magnitude_ratio,
                         result.confidence * 100.0f);
                break;
            case DET_BREAK:
                ESP_LOGW(TAG, "!! 断线报警! 置信:%.1f%%", result.confidence * 100.0f);
                print_sensor_ring(&readings, &result);
                break;
            case DET_DEFECT:
                ESP_LOGW(TAG, "!! 缺陷报警! 方位:%.1f deg S%d 置信:%.1f%%",
                         result.defect_angle_deg, result.defect_sensor,
                         result.confidence * 100.0f);
                print_sensor_ring(&readings, &result);
                break;
            default: break;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_MS));
    }
}
