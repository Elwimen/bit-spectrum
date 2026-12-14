/* Minimal ST7735S driver for the CircuitMess Bit (rev 3).
 * Pins and panel geometry from Bit-Firmware Pins.cpp (Revision3) and
 * Display.cpp (revision 3: 132x132 memory, offset 2/1, rotation 0, BGR).
 * Init sequence follows LovyanGFX Panel_ST7735S. */
#include "bit_lcd.h"
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_SCK  4
#define PIN_MOSI 5
#define PIN_DC   6
#define PIN_RST  7
#define OFS_X    2
#define OFS_Y    1

uint16_t lcd_fb[LCD_W * LCD_H];
static spi_device_handle_t dev;
extern const uint8_t bit_font5x7[95][5];

static void send(bool data, const void *buf, size_t len) {
    if (!len) return;
    gpio_set_level(PIN_DC, data);
    spi_transaction_t t = {.length = len * 8, .tx_buffer = buf};
    spi_device_polling_transmit(dev, &t);
}

static void cmd(uint8_t c, const uint8_t *args, size_t n) {
    send(false, &c, 1);
    send(true, args, n);
}

void lcd_init(void) {
    gpio_config_t io = {.pin_bit_mask = (1ULL << PIN_DC) | (1ULL << PIN_RST), .mode = GPIO_MODE_OUTPUT};
    gpio_config(&io);
    spi_bus_config_t bus = {.mosi_io_num = PIN_MOSI, .miso_io_num = -1, .sclk_io_num = PIN_SCK,
                            .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = sizeof(lcd_fb)};
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t devcfg = {.clock_speed_hz = 40000000, .mode = 0, .spics_io_num = -1,
                                            .queue_size = 2};
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &dev));

    gpio_set_level(PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));

    cmd(0x01, NULL, 0); /* SWRESET */
    vTaskDelay(pdMS_TO_TICKS(150));
    cmd(0x11, NULL, 0); /* SLPOUT */
    vTaskDelay(pdMS_TO_TICKS(255));
    static const uint8_t frm[] = {0x01, 0x2C, 0x2D, 0x01, 0x2C, 0x2D};
    cmd(0xB1, frm, 3);
    cmd(0xB2, frm, 3);
    cmd(0xB3, frm, 6);
    cmd(0xB4, (const uint8_t[]){0x07}, 1);
    cmd(0xC0, (const uint8_t[]){0xA2, 0x02, 0x84}, 3);
    cmd(0xC1, (const uint8_t[]){0xC5}, 1);
    cmd(0xC2, (const uint8_t[]){0x0A, 0x00}, 2);
    cmd(0xC3, (const uint8_t[]){0x8A, 0x2A}, 2);
    cmd(0xC4, (const uint8_t[]){0x8A, 0xEE}, 2);
    cmd(0xC5, (const uint8_t[]){0x0E}, 1);
    cmd(0xE0, (const uint8_t[]){0x02, 0x1c, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2d, 0x29, 0x25, 0x2B, 0x39, 0x00, 0x01,
                                0x03, 0x10}, 16);
    cmd(0xE1, (const uint8_t[]){0x03, 0x1d, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D, 0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00,
                                0x02, 0x10}, 16);
    cmd(0x20, NULL, 0);                         /* INVOFF */
    cmd(0x3A, (const uint8_t[]){0x55}, 1);      /* COLMOD 16 bpp */
    cmd(0x36, (const uint8_t[]){0x08}, 1);      /* MADCTL: rotation 0, BGR */
    cmd(0x13, NULL, 0);                         /* NORON */
    vTaskDelay(pdMS_TO_TICKS(10));
    memset(lcd_fb, 0, sizeof(lcd_fb));
    lcd_flush();
    cmd(0x29, NULL, 0);                         /* DISPON */
    vTaskDelay(pdMS_TO_TICKS(100));
}

void lcd_flush(void) {
    uint8_t caset[] = {0, OFS_X, 0, OFS_X + LCD_W - 1};
    uint8_t raset[] = {0, OFS_Y, 0, OFS_Y + LCD_H - 1};
    cmd(0x2A, caset, 4);
    cmd(0x2B, raset, 4);
    cmd(0x2C, NULL, 0);
    send(true, lcd_fb, sizeof(lcd_fb));
}

void lcd_fill_rect(int x, int y, int w, int h, uint16_t c) {
    for (int j = y; j < y + h; j++)
        for (int i = x; i < x + w; i++) lcd_px(i, j, c);
}

int lcd_text(int x, int y, const char *s, uint16_t fg, uint16_t bg) {
    for (; *s; s++, x += 6) {
        unsigned ch = (unsigned char)*s;
        if (ch < 32 || ch > 126) ch = '?';
        const uint8_t *g = bit_font5x7[ch - 32];
        for (int col = 0; col < 6; col++) {
            uint8_t bits = col < 5 ? g[col] : 0;
            for (int row = 0; row < 8; row++) {
                if (bits & (1u << row))
                    lcd_px(x + col, y + row, fg);
                else if (bg != fg)
                    lcd_px(x + col, y + row, bg);
            }
        }
    }
    return x;
}
