/**
 * @file ws2812_led.c
 * @brief WS2812 全彩LED驱动实现 (RMT TX)
 *
 * 时序 (10MHz): 0-bit: 400ns+800ns, 1-bit: 800ns+500ns, Reset: 60us
 * 数据格式: GRB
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
#define SYMBOL_COUNT       (24 + 1)

static rmt_channel_handle_t  rmt_chan  = NULL;
static rmt_encoder_handle_t  copy_enc  = NULL;

static esp_err_t ws2812_send_raw(uint32_t color)
{
    uint8_t grb[3] = {
        (uint8_t)((color >> 8)  & 0xFF),
        (uint8_t)((color >> 16) & 0xFF),
        (uint8_t)((color)       & 0xFF),
    };

    rmt_symbol_word_t symbols[SYMBOL_COUNT];
    for (int i = 0; i < 24; i++) {
        bool bit = (grb[i / 8] >> (7 - (i % 8))) & 1;
        symbols[i].duration0 = bit ? T1H_TICKS : T0H_TICKS;
        symbols[i].level0    = 1;
        symbols[i].duration1 = bit ? T1L_TICKS : T0L_TICKS;
        symbols[i].level1    = 0;
    }
    symbols[24].duration0 = RESET_TICKS;
    symbols[24].level0    = 0;
    symbols[24].duration1 = 0;
    symbols[24].level1    = 0;

    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    esp_err_t ret = rmt_transmit(rmt_chan, copy_enc,
                                 symbols, sizeof(symbols), &tx_cfg);
    if (ret == ESP_OK) rmt_tx_wait_all_done(rmt_chan, pdMS_TO_TICKS(100));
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
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_cfg, &rmt_chan),
                        TAG, "Failed to create RMT TX channel");
    ESP_RETURN_ON_ERROR(rmt_enable(rmt_chan),
                        TAG, "Failed to enable RMT TX channel");

    rmt_copy_encoder_config_t enc_cfg = {};
    ESP_RETURN_ON_ERROR(rmt_new_copy_encoder(&enc_cfg, &copy_enc),
                        TAG, "Failed to create copy encoder");

    ws2812_off();
    ESP_LOGI(TAG, "WS2812 ready (GPIO %d)", WS2812_GPIO);
    return ESP_OK;
}

esp_err_t ws2812_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    uint32_t color = ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
    return ws2812_send_raw(color);
}

esp_err_t ws2812_off(void)
{
    return ws2812_send_raw(0);
}
