/* Bit rev 3 battery gauge, following the stock firmware (BatteryRev3.cpp,
 * ADCReader.cpp): GPIO3 = battery / 4 on ADC1, 2.5 dB attenuation; GPIO2
 * switches a 2.5 V reference onto the same pin for a one-off offset
 * calibration. 0 % = 3600 mV, 100 % = 4150 mV after the stock adjustment. */
#include "bit_battery.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>

#define PIN_BATT 3
#define PIN_VREF 2
#define FACTOR   4.0f
#define EMA_A    0.05f
#define V_EMPTY  3600.0f
#define V_FULL   4150.0f
#define V_CHARGE 4300.0f /* the charger lifts the reading above a full cell */

static adc_oneshot_unit_handle_t unit;
static adc_cali_handle_t cali;
static adc_channel_t chan;
static bool ready;
static float offset_mv, ema = -1;
static int64_t last_us;

static bool read_mv(int *mv) {
    return adc_oneshot_get_calibrated_result(unit, cali, chan, mv) == ESP_OK;
}

void bit_battery_init(void) {
    adc_unit_t u;
    if (adc_oneshot_io_to_channel(PIN_BATT, &u, &chan) != ESP_OK) return;
    adc_oneshot_unit_init_cfg_t ucfg = {.unit_id = u};
    if (adc_oneshot_new_unit(&ucfg, &unit) != ESP_OK) return;
    adc_oneshot_chan_cfg_t ccfg = {.atten = ADC_ATTEN_DB_2_5, .bitwidth = ADC_BITWIDTH_12};
    adc_oneshot_config_channel(unit, chan, &ccfg);
    adc_cali_curve_fitting_config_t cc = {
        .unit_id = u, .chan = chan, .atten = ADC_ATTEN_DB_2_5, .bitwidth = ADC_BITWIDTH_12};
    if (adc_cali_create_scheme_curve_fitting(&cc, &cali) != ESP_OK) return;

    /* offset calibration against the 2.5 V reference (expected 2500 after x4) */
    gpio_set_direction(PIN_VREF, GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_VREF, 1);
    vTaskDelay(pdMS_TO_TICKS(100));
    int mv;
    for (int i = 0; i < 10; i++) {
        read_mv(&mv);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    float total = 0;
    int n = 0;
    for (int i = 0; i < 10; i++) {
        if (read_mv(&mv)) total += mv, n++;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    gpio_set_level(PIN_VREF, 0);
    if (!n) return;
    offset_mv = 2500.0f - FACTOR * total / n;
    vTaskDelay(pdMS_TO_TICKS(100));
    ready = true;
    for (int i = 0; i < 5; i++) {
        last_us = 0;
        bit_battery_sample();
    }
    printf("battery: ref offset %.0f mV, %.0f mV, %d%%\n", offset_mv, bit_battery_mv(), bit_battery_percent());
}

void bit_battery_sample(void) {
    int64_t now = esp_timer_get_time();
    int mv;
    if (!ready || (last_us && now - last_us < 100000) || !read_mv(&mv)) return;
    last_us = now;
    ema = ema < 0 ? (float)mv : ema + EMA_A * ((float)mv - ema);
}

float bit_battery_mv(void) {
    return ready && ema >= 0 ? FACTOR * ema + offset_mv : 0;
}

int bit_battery_percent(void) {
    if (!ready || ema < 0) return -1;
    float v = -1.1316f * (377.595f - bit_battery_mv()); /* stock adjustment */
    float p = (v - V_EMPTY) / (V_FULL - V_EMPTY) * 100.0f;
    return p < 0 ? 0 : p > 100 ? 100 : (int)(p + 0.5f);
}

bool bit_battery_charging(void) {
    return ready && bit_battery_mv() > V_CHARGE;
}

void bit_battery_draw(int x, int y) {
    const uint16_t frame = lcd_rgb(200, 200, 200), black = 0;
    int p = bit_battery_percent();
    lcd_fill_rect(x, y, 13, 6, black);
    lcd_fill_rect(x, y, 12, 1, frame);
    lcd_fill_rect(x, y + 5, 12, 1, frame);
    lcd_fill_rect(x, y, 1, 6, frame);
    lcd_fill_rect(x + 11, y, 1, 6, frame);
    lcd_fill_rect(x + 12, y + 2, 1, 2, frame); /* nub */
    if (p < 0) return;
    int px = (p + 5) / 10; /* 1 px = 10 % */
    uint16_t c = bit_battery_charging() ? lcd_rgb(0, 200, 255)
                 : p <= 20               ? lcd_rgb(255, 60, 60)
                 : p <= 40               ? lcd_rgb(255, 220, 0)
                                         : lcd_rgb(80, 230, 80);
    if (px) lcd_fill_rect(x + 1, y + 1, px, 4, c);
}
