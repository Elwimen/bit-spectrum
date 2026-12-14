/* CircuitMess Bit: video receiver for the ESP32-CAM raw 802.11 transmitter
 * (cam-tx/). Promiscuous Wi-Fi on one channel, chunks tagged "BCAM" with
 * BSSID B1:7C:A3:00:00:01 are reassembled into JPEG frames, which the ROM
 * TJpgDec decodes straight into the framebuffer (centre 128 columns).
 *
 * Controls
 *   Left / Right   channel down / up (stops searching)
 *   A              camera flash LED on / off (confirmed by the camera)
 *   Menu tap       search: hop channels until the camera is found
 *   B              status line on / off
 *   Up / Down      scroll the picture vertically (for frames taller than 128)
 *   Menu hold      back to spectrum mode (reboots)
 *
 * USB (bit-camera/viewer/bit_camview.py): V / v start / stop forwarding frames as
 *   "BJPG" u32 len | s8 rssi | u8 flags (bit0 LED) | u8 channel | u8 loss% | JPEG | u32 crc32
 * plus a = LED toggle, L / O = LED on / off, l / r = channel, m = search.
 */
#include <stdio.h>
#include <string.h>
#include "bit_lcd.h"
#include "bit_radio.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp32s3/rom/tjpgd.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_UP    11
#define PIN_DOWN  13
#define PIN_LEFT  12
#define PIN_RIGHT 9
#define PIN_A     14
#define PIN_B     15
#define PIN_MENU  21

static const uint8_t CAM_BSSID[6] = {0xB1, 0x7C, 0xA3, 0x00, 0x00, 0x01};
static const uint8_t CMD_BSSID[6] = {0xB1, 0x7C, 0xA3, 0x00, 0x00, 0x02};
static volatile bool cam_led;     /* LED state reported by the camera */
static bool led_want;

typedef struct __attribute__((packed)) {
    char magic[4];
    uint16_t frame;
    uint8_t chunk;
    uint8_t chunks;
    uint32_t total;
    uint16_t chunk_size;
    uint8_t flags;          /* bit0: flash LED on */
} chunk_hdr_t;

typedef struct __attribute__((packed)) {
    char magic[4];
    uint16_t seq;
    uint8_t cmd;
    uint8_t value;
} cmd_hdr_t;

/* Broadcast a command to the camera a few times (no ACKs on broadcasts). */
static void send_cmd(uint8_t cmd, uint8_t value) {
    static uint16_t seq;
    uint8_t pkt[24 + sizeof(cmd_hdr_t)];
    memset(pkt, 0, 24);
    pkt[0] = 0x08;
    memset(pkt + 4, 0xff, 6);
    esp_wifi_get_mac(WIFI_IF_STA, pkt + 10);
    memcpy(pkt + 16, CMD_BSSID, 6);
    cmd_hdr_t c = {.seq = ++seq, .cmd = cmd, .value = value};
    memcpy(c.magic, "BCMD", 4);
    memcpy(pkt + 24, &c, sizeof(c));
    for (int i = 0; i < 5; i++) {
        esp_wifi_80211_tx(WIFI_IF_STA, pkt, sizeof(pkt), true);
        vTaskDelay(pdMS_TO_TICKS(3));
    }
}

static uint32_t millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------------ reassembly
 * Two buffers: the Wi-Fi callback fills `asm_buf`; a finished frame is handed
 * over by swapping with `ready_buf` (if the decoder has released it). */
#define MAX_FRAME 16384   /* QQVGA ~2 KB, QVGA ~8-10 KB at quality 12 */
static uint8_t *asm_buf, *ready_buf;   /* heap: only this mode needs them */
static volatile bool ready_full;
static volatile uint32_t ready_len;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static uint16_t asm_frame = 0xffff;
static uint8_t asm_chunks;
static uint32_t asm_total;
static uint64_t asm_have;   /* bitmask of received chunks (max 64) */

static volatile uint32_t st_frames_ok, st_frames_lost, st_frames_busy, st_chunks;
static volatile int8_t st_rssi;
static volatile uint32_t last_rx_ms;

static void cam_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_DATA || !asm_buf) return;
    const wifi_promiscuous_pkt_t *p = buf;
    unsigned len = p->rx_ctrl.sig_len >= 4 ? p->rx_ctrl.sig_len - 4 : 0;
    const uint8_t *f = p->payload;
    if (len < 24 + sizeof(chunk_hdr_t) || p->rx_ctrl.rx_state) return;
    if (memcmp(f + 16, CAM_BSSID, 6)) return;
    const chunk_hdr_t *h = (const chunk_hdr_t *)(f + 24);
    if (memcmp(h->magic, "BCAM", 4) || h->chunks == 0 || h->chunks > 64 || h->total > MAX_FRAME) return;
    unsigned n = len - 24 - sizeof(chunk_hdr_t);
    uint32_t off = (uint32_t)h->chunk * h->chunk_size;
    if (off + n > h->total) return;

    st_chunks++;
    st_rssi = (int8_t)p->rx_ctrl.rssi;
    cam_led = h->flags & 1;
    last_rx_ms = millis();

    if (h->frame != asm_frame) {
        if (asm_frame != 0xffff && asm_have != ((h->chunks >= 64) ? ~0ull : ((1ull << asm_chunks) - 1)))
            st_frames_lost++;
        asm_frame = h->frame;
        asm_chunks = h->chunks;
        asm_total = h->total;
        asm_have = 0;
    }
    memcpy(asm_buf + off, f + 24 + sizeof(chunk_hdr_t), n);
    asm_have |= 1ull << h->chunk;
    uint64_t all = asm_chunks >= 64 ? ~0ull : ((1ull << asm_chunks) - 1);
    if (asm_have == all) {
        portENTER_CRITICAL(&lock);
        if (!ready_full) {
            uint8_t *t = ready_buf;
            ready_buf = asm_buf;
            asm_buf = t;
            ready_len = asm_total;
            ready_full = true;
            st_frames_ok++;
        } else {
            st_frames_busy++;   /* decoder still busy: frame skipped */
        }
        portEXIT_CRITICAL(&lock);
        asm_have = 0;
        asm_frame = 0xffff;
    }
}

/* ------------------------------------------------------------------ JPEG */
typedef struct {
    const uint8_t *data;
    uint32_t len, pos;
    int xoff, yoff;   /* image pixel that lands on screen (0,0) */
} jsrc_t;

static UINT jd_in(JDEC *jd, BYTE *buf, UINT n) {
    jsrc_t *s = jd->device;
    if (s->pos + n > s->len) n = s->len - s->pos;
    if (buf) memcpy(buf, s->data + s->pos, n);
    s->pos += n;
    return n;
}

static UINT jd_out(JDEC *jd, void *bitmap, JRECT *r) {
    jsrc_t *s = jd->device;
    const uint8_t *rgb = bitmap;
    for (int y = r->top; y <= r->bottom; y++) {
        int sy = y - s->yoff;
        for (int x = r->left; x <= r->right; x++, rgb += 3) {
            int sx = x - s->xoff;
            if ((unsigned)sx < LCD_W && (unsigned)sy < LCD_H) lcd_fb[sy * LCD_W + sx] = lcd_rgb(rgb[0], rgb[1], rgb[2]);
        }
    }
    return 1;
}

static uint8_t jd_work[4096];
static int scroll_y;
static unsigned img_w, img_h;

static bool decode(const uint8_t *data, uint32_t len) {
    JDEC jd;
    jsrc_t s = {.data = data, .len = len};
    if (jd_prepare(&jd, jd_in, jd_work, sizeof(jd_work), &s) != JDR_OK) return false;
    img_w = jd.width;
    img_h = jd.height;
    /* frames wider than 128 (QVGA 320, HQVGA 240): scale by 1/2 */
    BYTE scale = jd.width > 2 * LCD_W ? 1 : 0;
    unsigned w = jd.width >> scale, h = jd.height >> scale;
    s.xoff = w > LCD_W ? (int)(w - LCD_W) / 2 : -(int)(LCD_W - w) / 2;
    int maxs = h > LCD_H ? (int)(h - LCD_H) : 0;
    if (scroll_y > maxs) scroll_y = maxs;
    if (scroll_y < 0) scroll_y = 0;
    s.yoff = h > LCD_H ? scroll_y : -(int)(LCD_H - h) / 2;
    return jd_decomp(&jd, jd_out, scale) == JDR_OK;
}

/* ------------------------------------------------------------------ UI */
static int channel = 13;
static bool usb_stream;
static unsigned last_loss;
static bool searching = true;
static bool show_status = true;

static void set_channel(int ch) {
    if (ch < 1) ch = 13;
    if (ch > 13) ch = 1;
    channel = ch;
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
}

enum { B_UP, B_DOWN, B_LEFT, B_RIGHT, B_A, B_B, B_MENU, B_COUNT };
static const int pins[B_COUNT] = {PIN_UP, PIN_DOWN, PIN_LEFT, PIN_RIGHT, PIN_A, PIN_B, PIN_MENU};
typedef struct {
    bool stable, raw, long_fired;
    uint32_t raw_since, pressed_at, next_repeat;
} btn_t;
static btn_t btns[B_COUNT];

static void action(int b) {
    switch (b) {
        case B_LEFT: searching = false; set_channel(channel - 1); break;
        case B_RIGHT: searching = false; set_channel(channel + 1); break;
        case B_A:
            led_want = !cam_led;
            send_cmd(1, led_want);
            break;
        case B_B: show_status = !show_status; break;
        case B_UP: scroll_y -= 8; break;
        case B_DOWN: scroll_y += 8; break;
    }
}

static void scan_buttons(void) {
    uint32_t now = millis();
    for (int i = 0; i < B_COUNT; i++) {
        btn_t *s = &btns[i];
        bool raw = gpio_get_level(pins[i]) == 0;
        if (raw != s->raw) s->raw = raw, s->raw_since = now;
        if (s->raw != s->stable && now - s->raw_since >= 15) {
            s->stable = s->raw;
            if (s->stable) {
                s->pressed_at = now, s->long_fired = false, s->next_repeat = now + 350;
                if (i != B_MENU) action(i);
            } else if (i == B_MENU && !s->long_fired) {
                searching = true;
            }
        }
        if (!s->stable) continue;
        if (i == B_MENU) {
            if (!s->long_fired && now - s->pressed_at >= 700) {
                s->long_fired = true;
                bit_set_boot_mode(BIT_MODE_SPECTRUM);
            }
            continue;
        }
        if ((i == B_UP || i == B_DOWN) && now >= s->next_repeat) {
            action(i);
            s->next_repeat = now + 80;
        }
    }
}

static void serial_poll(void) {
    uint8_t c;
    while (usb_serial_jtag_read_bytes(&c, 1, 0) == 1) {
        switch (c) {
            case 'I': usb_serial_jtag_write_bytes("MODE camrx\n", 11, pdMS_TO_TICKS(20)); break;
            case 'P': bit_set_boot_mode(BIT_MODE_SPECTRUM); break;
            case 'H': bit_set_boot_mode(BIT_MODE_HOST); break;
            case 'l': action(B_LEFT); break;
            case 'r': action(B_RIGHT); break;
            case 'a': action(B_A); break;
            case 'V': usb_stream = true; break;
            case 'v': usb_stream = false; break;
            case 'm': searching = true; break;
            case 'L': send_cmd(1, 1); break;
            case 'O': send_cmd(1, 0); break;
        }
    }
}

static void draw_status(float fps, unsigned loss_pct) {
    char t[32];
    lcd_fill_rect(0, LCD_H - 9, LCD_W, 9, 0);
    bool live = millis() - last_rx_ms < 1000;
    if (live)
        snprintf(t, sizeof(t), "ch%d %4.1ffps %2u%% %ddBm", channel, fps, loss_pct, st_rssi);
    else
        snprintf(t, sizeof(t), "ch%d %s", channel, searching ? "searching..." : "no signal");
    lcd_text(1, LCD_H - 8, t, live ? lcd_rgb(120, 255, 120) : lcd_rgb(255, 200, 0), 0);
    if (live && cam_led) {
        lcd_fill_rect(LCD_W - 20, LCD_H - 9, 20, 9, lcd_rgb(255, 255, 200));
        lcd_text(LCD_W - 19, LCD_H - 8, "LED", 0, lcd_rgb(255, 255, 200));
    }
}

void bit_camrx_run(void) {
    uint64_t mask = 0;
    for (int i = 0; i < B_COUNT; i++) mask |= 1ULL << pins[i];
    gpio_config_t in = {.pin_bit_mask = mask, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);

    memset(lcd_fb, 0, sizeof(lcd_fb));
    lcd_text(16, 56, "camera receiver", lcd_rgb(255, 255, 255), 0);
    uint8_t *a = heap_caps_malloc(MAX_FRAME, MALLOC_CAP_8BIT), *b = heap_caps_malloc(MAX_FRAME, MALLOC_CAP_8BIT);
    if (!a || !b) {
        lcd_text(16, 70, "out of memory", lcd_rgb(255, 60, 60), 0);
        lcd_flush();
        for (;;) {
            serial_poll();
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    ready_buf = b;
    asm_buf = a;
    lcd_flush();

    /* STA interface is needed to transmit commands; we never associate. */
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_config_80211_tx_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M); /* robust */
    wifi_promiscuous_filter_t f = {.filter_mask = WIFI_PROMIS_FILTER_MASK_DATA};
    esp_wifi_set_promiscuous_filter(&f);
    esp_wifi_set_promiscuous_rx_cb(cam_cb);
    esp_wifi_set_promiscuous(true);
    set_channel(channel);

    uint32_t last_hop = 0, last_stat = millis(), frames_at = 0, lost_at = 0, shown = 0;
    float fps = 0;
    unsigned loss = 0;
    for (;;) {
        scan_buttons();
        serial_poll();
        uint32_t now = millis();
        if (searching && now - last_rx_ms > 1000 && now - last_hop > 300) {
            last_hop = now;
            set_channel(channel + 1);
        }
        if (now - last_stat >= 1000) {
            uint32_t ok = st_frames_ok - frames_at, lost = st_frames_lost - lost_at;
            fps = shown * 1000.f / (now - last_stat);
            loss = ok + lost ? lost * 100 / (ok + lost) : 0;
            last_loss = loss;
            frames_at = st_frames_ok;
            lost_at = st_frames_lost;
            last_stat = now;
            printf("camrx ch%d %.1f fps, %lu ok %lu lost %lu busy, rssi %d, img %ux%u\n", channel, fps,
                   (unsigned long)ok, (unsigned long)lost, (unsigned long)st_frames_busy, st_rssi, img_w, img_h);
            shown = 0;
        }
        if (ready_full) {
            if (decode(ready_buf, ready_len)) shown++;
            if (usb_stream && usb_serial_jtag_is_connected()) {
                uint8_t h[12];
                uint32_t n = ready_len;
                memcpy(h, "BJPG", 4);
                memcpy(h + 4, &n, 4);
                h[8] = (uint8_t)st_rssi;
                h[9] = cam_led ? 1 : 0;
                h[10] = (uint8_t)channel;
                h[11] = (uint8_t)last_loss;
                uint32_t crc = esp_rom_crc32_le(0, ready_buf, n);
                usb_serial_jtag_write_bytes(h, sizeof(h), pdMS_TO_TICKS(20));
                usb_serial_jtag_write_bytes(ready_buf, n, pdMS_TO_TICKS(40));
                usb_serial_jtag_write_bytes(&crc, 4, pdMS_TO_TICKS(20));
            }
            portENTER_CRITICAL(&lock);
            ready_full = false;
            portEXIT_CRITICAL(&lock);
            if (show_status) draw_status(fps, loss);
            lcd_flush();
        } else if (now - last_rx_ms > 1000) {
            static uint32_t last_idle;
            if (now - last_idle > 250) {
                last_idle = now;
                draw_status(0, 0);
                lcd_flush();
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            vTaskDelay(1);
        }
    }
}
