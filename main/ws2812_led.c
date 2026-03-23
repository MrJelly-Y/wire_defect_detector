/**
 * @file ws2812_led.c
 * @brief WS2812 全彩LED驱动实现 (RMT TX) - 6颗灯珠
 *
 * 时序 (10MHz): 0-bit: 400ns+800ns, 1-bit: 800ns+500ns, Reset: 60us
 * 数据格式: GRB, 级联发送6颗灯珠
 */

#include "ws2812_led.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "WS2812";

#define RMT_FREQ_HZ       (10 * 1000 * 1000)
#define T0H_TICKS          4
#define T0L_TICKS          8
#define T1H_TICKS          8
#define T1L_TICKS          5
#define RESET_TICKS        600
#define SYMBOL_PER_LED     24
#define TOTAL_SYMBOLS      (SYMBOL_PER_LED * WS2812_LED_COUNT + 1)  /* 6*24 + 1 reset */

static rmt_channel_handle_t  rmt_chan  = NULL;
static rmt_encoder_handle_t  copy_enc  = NULL;

/* 6颗灯珠的当前颜色缓存 */
static uint32_t led_colors[WS2812_LED_COUNT] = {0};

static esp_err_t ws2812_send_raw(const uint32_t *colors, int count)
{
    /* 6颗灯珠各24 bit GRB数据 + 末尾1个reset */
    rmt_symbol_word_t symbols[TOTAL_SYMBOLS];

    for (int led = 0; led < count; led++) {
        uint32_t c = colors[led];
        uint8_t grb[3] = {
            (uint8_t)((c >> 8)  & 0xFF),  /* G */
            (uint8_t)((c >> 16) & 0xFF),  /* R */
            (uint8_t)((c)      & 0xFF),  /* B */
        };

        int base = led * SYMBOL_PER_LED;
        for (int i = 0; i < 24; i++) {
            bool bit = (grb[i / 8] >> (7 - (i % 8))) & 1;
            symbols[base + i].duration0 = bit ? T1H_TICKS : T0H_TICKS;
            symbols[base + i].level0    = 1;
            symbols[base + i].duration1 = bit ? T1L_TICKS : T0L_TICKS;
            symbols[base + i].level1    = 0;
        }
    }
    /* 末尾只加一个 reset, 所有灯珠同时锁存 */
    symbols[count * SYMBOL_PER_LED].duration0 = RESET_TICKS;
    symbols[count * SYMBOL_PER_LED].level0    = 0;
    symbols[count * SYMBOL_PER_LED].duration1 = 0;
    symbols[count * SYMBOL_PER_LED].level1    = 0;

    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
    };
    esp_err_t ret = rmt_transmit(rmt_chan, copy_enc, symbols,
                                 sizeof(symbols), &tx_cfg);
    if (ret == ESP_OK) {
        rmt_tx_wait_all_done(rmt_chan, pdMS_TO_TICKS(100));
    }
    return ret;
}

esp_err_t ws2812_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src          = RMT_CLK_SRC_DEFAULT,
        .gpio_num         = WS2812_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz    = RMT_FREQ_HZ,
        .trans_queue_depth = 4,
        .flags            = { .invert_out = false, .with_dma = false },
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(
                            &tx_cfg, &rmt_chan),
                        TAG, "Failed to create RMT TX channel");
    ESP_RETURN_ON_ERROR(rmt_enable(rmt_chan),
                        TAG, "Failed to enable RMT TX channel");

    rmt_copy_encoder_config_t enc_cfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(
                            &enc_cfg, &copy_enc),
                        TAG, "Failed to create copy encoder");

    ws2812_off();
    ESP_LOGI(TAG, "WS2812 ready (GPIO %d, %d LEDs)", WS2812_GPIO, WS2812_LED_COUNT);
    return ESP_OK;
}

esp_err_t ws2812_set_pixel(uint8_t index, uint8_t r, uint8_t g, uint8_t b)
{
    if (index >= WS2812_LED_COUNT) return ESP_ERR_INVALID_ARG;

    led_colors[index] = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
    return ws2812_send_raw(led_colors, WS2812_LED_COUNT);
}

esp_err_t ws2812_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    uint32_t color = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
    for (int i = 0; i < WS2812_LED_COUNT; i++) {
        led_colors[i] = color;
    }
    return ws2812_send_raw(led_colors, WS2812_LED_COUNT);
}

esp_err_t ws2812_set_deviation(uint8_t index, float deviation_pct)
{
    if (index >= WS2812_LED_COUNT) return ESP_ERR_INVALID_ARG;

    uint8_t r, g, b;
    float dev = deviation_pct < 0 ? -deviation_pct : deviation_pct;

    if (dev < 10.0f) {
        /* 正常: 绿色 */
        r = 0; g = 255; b = 0;
    } else if (dev < 20.0f) {
        /* 轻微偏差: 黄色 (绿→黄渐变) */
        float t = (dev - 10.0f) / 10.0f;
        r = (uint8_t)(255 * t);
        g = 255;
        b = 0;
    } else if (dev < 40.0f) {
        /* 中等偏差: 橙色 (黄→橙渐变) */
        float t = (dev - 20.0f) / 20.0f;
        r = 255;
        g = (uint8_t)(255 * (1.0f - t));
        b = 0;
    } else {
        /* 严重偏差: 红色 */
        r = 255; g = 0; b = 0;
    }

    return ws2812_set_pixel(index, r, g, b);
}

esp_err_t ws2812_off(void)
{
    for (int i = 0; i < WS2812_LED_COUNT; i++) {
        led_colors[i] = 0;
    }
    return ws2812_send_raw(led_colors, WS2812_LED_COUNT);
}
