/* LilyGO T3-S3 V1.2 front panel for the stock ESP-SDR firmware (T3_UI build).
 *
 * The board stays a full stock-protocol source (SPEC/IQS/RING included); this
 * adds a status screen on the SSD1306 OLED, the BOOT button (page select), the
 * LED (command activity) and the battery voltage.
 *
 * Pins (LilyGO utilities.h, T3-S3 V1.2, identical on V1.3): OLED I2C SDA 18 /
 * SCL 17 (0x3C), BOOT button GPIO0, LED GPIO37 (active high), battery ADC
 * GPIO1 via 100k/100k divider. SX1262 and microSD pins are left untouched.
 *
 * ESP-SDR's ring modes run with interrupts masked, so the UI task cannot draw
 * during a SPEC/IQS/RING run; t3_ui_streaming() draws a notice first. */
#include "t3_ui.h"
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_SDA    18
#define PIN_SCL    17
#define PIN_BUTTON 0
#define PIN_LED    37
#define OLED_ADDR  0x3C

extern const uint8_t bit_font5x7[95][5];

/* ------------------------------------------------------------------ OLED */
static i2c_master_dev_handle_t oled;
static uint8_t fb[1 + 128 * 8]; /* [0] = 0x40 data control byte, then 8 pages */
static bool oled_ok;

static void oled_cmds(const uint8_t *c, size_t n) {
    uint8_t buf[32] = {0x00}; /* control byte: command stream */
    memcpy(buf + 1, c, n);
    i2c_master_transmit(oled, buf, n + 1, 50);
}

static bool oled_init(void) {
    i2c_master_bus_config_t bc = {.i2c_port = -1, .sda_io_num = PIN_SDA, .scl_io_num = PIN_SCL,
                                  .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
                                  .flags.enable_internal_pullup = true};
    i2c_master_bus_handle_t bus;
    if (i2c_new_master_bus(&bc, &bus) != ESP_OK) return false;
    if (i2c_master_probe(bus, OLED_ADDR, 50) != ESP_OK) return false;
    i2c_device_config_t dc = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = OLED_ADDR,
                              .scl_speed_hz = 400000};
    if (i2c_master_bus_add_device(bus, &dc, &oled) != ESP_OK) return false;
    static const uint8_t init[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x00,
                                   0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF};
    oled_cmds(init, sizeof(init));
    return true;
}

static void oled_flush(void) {
    static const uint8_t win[] = {0x21, 0, 127, 0x22, 0, 7};
    oled_cmds(win, sizeof(win));
    fb[0] = 0x40;
    i2c_master_transmit(oled, fb, sizeof(fb), 100);
}

static void clear(void) {
    memset(fb + 1, 0, 128 * 8);
}

/* text on an 8-pixel page row (0..7), 6-pixel cells, 21 columns */
static void text(int col, int page, const char *s, bool invert) {
    for (int x = col * 6; *s && x + 6 <= 128; s++, x += 6) {
        unsigned ch = (unsigned char)*s;
        if (ch < 32 || ch > 126) ch = '?';
        for (int c = 0; c < 6; c++) {
            uint8_t v = c < 5 ? bit_font5x7[ch - 32][c] : 0;
            fb[1 + page * 128 + x + c] = invert ? (uint8_t)~v : v;
        }
    }
}

static void hline(int page, uint8_t bits) {
    for (int x = 0; x < 128; x++) fb[1 + page * 128 + x] |= bits;
}

/* ------------------------------------------------------------------ battery */
static adc_oneshot_unit_handle_t adc;
static adc_cali_handle_t cali;

static void battery_init(void) {
    adc_oneshot_unit_init_cfg_t uc = {.unit_id = ADC_UNIT_1};
    if (adc_oneshot_new_unit(&uc, &adc) != ESP_OK) return;
    adc_oneshot_chan_cfg_t cc = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    adc_oneshot_config_channel(adc, ADC_CHANNEL_0, &cc); /* GPIO1 = ADC1_CH0 */
    adc_cali_curve_fitting_config_t cf = {.unit_id = ADC_UNIT_1, .chan = ADC_CHANNEL_0,
                                          .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_DEFAULT};
    if (adc_cali_create_scheme_curve_fitting(&cf, &cali) != ESP_OK) cali = NULL;
}

static int battery_mv(void) {
    int raw = 0, mv = 0;
    if (!adc || adc_oneshot_read(adc, ADC_CHANNEL_0, &raw) != ESP_OK) return -1;
    if (cali) adc_cali_raw_to_voltage(cali, raw, &mv);
    else mv = raw * 3100 / 4095;
    return mv * 2; /* 100k/100k divider */
}

/* ------------------------------------------------------------------ state */
static char last_cmd[24];
static volatile uint32_t n_cmds, last_cmd_ms, led_until_ms;
static int page_sel;

static uint32_t millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void t3_ui_note(const char *line) {
    snprintf(last_cmd, sizeof(last_cmd), "%s", line);
    n_cmds++;
    last_cmd_ms = millis();
    led_until_ms = last_cmd_ms + 40;
    gpio_set_level(PIN_LED, 1);
}

static const char *activity(void) {
    if (!n_cmds || millis() - last_cmd_ms > 6000) return "idle";
    if (!strncmp(last_cmd, "CAP", 3)) return "burst capture";
    if (!strncmp(last_cmd, "FREQ", 4) || !strncmp(last_cmd, "GAIN", 4) || !strncmp(last_cmd, "BAND", 4))
        return "tuning";
    return "host active";
}

static void draw_status(void) {
    char t[40];
    unsigned mhz, gain;
    bool manual;
    int filter;
    t3_ui_get_status(&mhz, &gain, &manual, &filter);
    clear();
    text(0, 0, "ESP-SDR  T3-S3", true);
    for (int x = 14 * 6; x < 128; x++) fb[1 + x] = 0xFF;
    snprintf(t, sizeof(t), "LO   %u MHz", mhz);
    text(0, 1, t, false);
    snprintf(t, sizeof(t), "gain %s %u", manual ? "man" : "AGC", gain);
    text(0, 2, t, false);
    snprintf(t, sizeof(t), "LPF  %s", filter < 0 ? "PHY default" : filter == 0 ? "widest" : "narrow");
    text(0, 3, t, false);
    snprintf(t, sizeof(t), "%-13s %5lu", activity(), (unsigned long)n_cmds);
    text(0, 4, t, false);
    snprintf(t, sizeof(t), "%.21s", n_cmds ? last_cmd : "waiting for host");
    text(0, 5, t, false);
    hline(6, 0x01);
    int mv = battery_mv();
    uint32_t up = millis() / 1000;
    if (mv > 0)
        snprintf(t, sizeof(t), "%d.%02dV  up %lu:%02lu", mv / 1000, (mv % 1000) / 10, (unsigned long)(up / 60),
                 (unsigned long)(up % 60));
    else
        snprintf(t, sizeof(t), "up %lu:%02lu", (unsigned long)(up / 60), (unsigned long)(up % 60));
    text(0, 7, t, false);
}

static void draw_info(void) {
    char t[40];
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    clear();
    text(0, 0, "DEVICE INFO", true);
    snprintf(t, sizeof(t), "%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    text(0, 1, t, false);
    text(0, 2, "S3SDR stock protocol", false);
    text(0, 3, "SPEC IQS RING CAP16", false);
    text(0, 4, "USB Serial/JTAG", false);
    text(0, 6, "BOOT: next page", false);
}

void t3_ui_streaming(const char *what, unsigned duration_ms) {
    /* A full redraw costs ~25 ms of I2C. Short runs (retune-and-stitch views
     * issue many) skip it; only open-ended or >= 1 s runs get the notice. */
    if (!oled_ok || (duration_ms && duration_ms < 1000)) return;
    char t[40];
    clear();
    text(0, 0, "ESP-SDR  T3-S3", true);
    text(0, 2, "STREAMING", false);
    snprintf(t, sizeof(t), "%.21s", what);
    text(0, 3, t, false);
    text(0, 5, "screen paused while", false);
    text(0, 6, "the stream runs", false);
    oled_flush();
}

static void ui_task(void *arg) {
    bool was_down = false;
    uint32_t last_draw = 0;
    for (;;) {
        uint32_t now = millis();
        bool down = gpio_get_level(PIN_BUTTON) == 0;
        if (down && !was_down) {
            page_sel = (page_sel + 1) % 2;
            last_draw = 0;
        }
        was_down = down;
        if (led_until_ms && now > led_until_ms) {
            gpio_set_level(PIN_LED, 0);
            led_until_ms = 0;
        }
        /* while the host is busy, refresh slowly: each redraw is ~25 ms of I2C */
        uint32_t period = n_cmds && now - last_cmd_ms < 2000 ? 1000 : 250;
        if (oled_ok && now - last_draw >= period) {
            last_draw = now;
            if (page_sel == 0) draw_status();
            else draw_info();
            oled_flush();
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void t3_ui_start(void) {
    gpio_config_t led = {.pin_bit_mask = 1ULL << PIN_LED, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&led);
    gpio_set_level(PIN_LED, 0);
    gpio_config_t btn = {.pin_bit_mask = 1ULL << PIN_BUTTON, .mode = GPIO_MODE_INPUT,
                         .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&btn);
    battery_init();
    oled_ok = oled_init();
    if (oled_ok) {
        clear();
        text(0, 0, "ESP-SDR  T3-S3", true);
        text(0, 3, "starting radio...", false);
        oled_flush();
    }
    /* priority 0: below the command loop, so drawing never delays a command */
    xTaskCreate(ui_task, "t3ui", 4096, NULL, 0, NULL);
}
