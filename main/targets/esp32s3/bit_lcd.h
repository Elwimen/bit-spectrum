/* Minimal ST7735S driver for the CircuitMess Bit (rev 3): 128x128 RGB565. */
#pragma once
#include <stdint.h>

#define LCD_W 128
#define LCD_H 128

/* Framebuffer in panel byte order (big-endian RGB565). Use lcd_px()/RGB(). */
extern uint16_t lcd_fb[LCD_W * LCD_H];

static inline uint16_t lcd_rgb(uint8_t r, uint8_t g, uint8_t b) {
    uint16_t c = (uint16_t)(((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3));
    return (uint16_t)((c >> 8) | (c << 8));
}

void lcd_init(void);
void lcd_flush(void);
void lcd_fill_rect(int x, int y, int w, int h, uint16_t c);
static inline void lcd_px(int x, int y, uint16_t c) {
    if ((unsigned)x < LCD_W && (unsigned)y < LCD_H) lcd_fb[y * LCD_W + x] = c;
}
/* 6x8 cell font; returns x after the text. bg == fg means transparent. */
int lcd_text(int x, int y, const char *s, uint16_t fg, uint16_t bg);
