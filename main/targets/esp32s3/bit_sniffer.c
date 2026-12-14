/* CircuitMess Bit: Wi-Fi packet sniffer mode.
 *
 * Uses the ESP32-S3's own 802.11 receiver in promiscuous mode. Frames go to
 * the screen (networks, per-channel activity) and over USB in a small framed
 * format that tools/bit_pcap.py turns into a pcap stream for Wireshark.
 *
 * Controls
 *   Left / Right   channel down / up (stops hopping)
 *   Up / Down      scroll the network list
 *   A              cycle the USB filter: all / no beacons / data only
 *   B              clear statistics and the network list
 *   Menu tap       channel hopping on / off
 *   Menu hold      switch back to spectrum mode (reboots)
 *
 * USB frame: "BPK1" u16 len | header (bit_pkt_hdr_t) | 802.11 frame without FCS | u32 crc32
 * Serial commands: c<ch>\n channel (c0 = hop), h hop toggle, f<0-2>\n filter,
 *                  P spectrum mode, B BLE mode, I identify
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bit_lcd.h"
#include "bit_radio.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"

#define PIN_UP    11
#define PIN_DOWN  13
#define PIN_LEFT  12
#define PIN_RIGHT 9
#define PIN_A     14
#define PIN_B     15
#define PIN_MENU  21

typedef struct __attribute__((packed)) {
    uint32_t ts_us;
    int8_t rssi;
    int8_t noise;
    uint8_t channel;
    uint8_t second;
    uint8_t rate;     /* ESP legacy rate code (sig_mode 0) */
    uint8_t sig_mode; /* 0 legacy, 1 HT */
    uint8_t mcs;
    uint8_t flags;    /* bit0 40 MHz, bit1 short GI, bit2 FCS included */
    uint16_t orig_len;
    uint16_t cap_len;
} bit_pkt_hdr_t;

static uint32_t millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------------ state */
#define MAX_NETS 24
typedef struct {
    uint8_t bssid[6];
    char ssid[33];
    uint8_t channel;
    int8_t rssi;
    uint32_t last_seen;
    uint32_t beacons;
} net_t;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static net_t nets[MAX_NETS];
static int net_count;
static volatile uint32_t ch_count[14];   /* packets per channel, this second */
static uint32_t ch_rate[14];             /* last full second */
static volatile uint32_t n_mgmt, n_data, n_ctrl, n_bad, n_drop, n_sent;
static int channel = 1;
static bool hopping = true;
static int usb_filter = 0;               /* 0 all, 1 no beacons, 2 data only */
static const char *filter_names[] = {"all", "no bcn", "data"};
static int scroll;
static RingbufHandle_t ring;
static const unsigned SNAPLEN = 2400;

/* ------------------------------------------------------------------ capture */
static void track_beacon(const uint8_t *f, unsigned len, int8_t rssi, int rx_ch) {
    if (len < 38) return;
    const uint8_t *bssid = f + 16;
    char ssid[33] = "";
    int ch = rx_ch;
    for (unsigned o = 36; o + 2 <= len;) {
        unsigned id = f[o], l = f[o + 1];
        if (o + 2 + l > len) break;
        if (id == 0 && l <= 32) {
            memcpy(ssid, f + o + 2, l);
            ssid[l] = 0;
        } else if (id == 3 && l == 1) {
            ch = f[o + 2];
        }
        o += 2 + l;
    }
    for (char *p = ssid; *p; p++)
        if (*p < 32 || *p > 126) *p = '?';
    uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    int idx = -1, oldest = 0;
    for (int i = 0; i < net_count; i++) {
        if (!memcmp(nets[i].bssid, bssid, 6)) idx = i;
        if (nets[i].last_seen < nets[oldest].last_seen) oldest = i;
    }
    if (idx < 0) idx = net_count < MAX_NETS ? net_count++ : oldest;
    net_t *n = &nets[idx];
    if (memcmp(n->bssid, bssid, 6)) {
        memcpy(n->bssid, bssid, 6);
        n->beacons = 0;
        n->rssi = rssi;
    }
    strcpy(n->ssid, ssid[0] ? ssid : "<hidden>");
    n->channel = (uint8_t)ch;
    n->rssi = (int8_t)((n->rssi * 3 + rssi) / 4);
    n->last_seen = now;
    n->beacons++;
    portEXIT_CRITICAL(&lock);
}

static void sniff_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    const wifi_promiscuous_pkt_t *p = buf;
    const wifi_pkt_rx_ctrl_t *rc = &p->rx_ctrl;
    if (rc->rx_state) {
        n_bad++;
        return;
    }
    /* sig_len counts the FCS, but the last 4 payload bytes are not a valid
     * FCS on the S3 (checked against crc32), so they are dropped. */
    unsigned len = rc->sig_len >= 4 ? rc->sig_len - 4 : rc->sig_len;
    if (rc->channel >= 1 && rc->channel <= 14) ch_count[rc->channel - 1]++;
    bool beacon = type == WIFI_PKT_MGMT && len > 0 && p->payload[0] == 0x80;
    if (type == WIFI_PKT_MGMT) n_mgmt++;
    else if (type == WIFI_PKT_DATA) n_data++;
    else if (type == WIFI_PKT_CTRL) n_ctrl++;
    if (beacon) track_beacon(p->payload, len, rc->rssi, rc->channel);

    if (usb_filter == 1 && beacon) return;
    if (usb_filter == 2 && type != WIFI_PKT_DATA) return;

    unsigned cap = len > SNAPLEN ? SNAPLEN : len;
    unsigned total = 4 + 2 + sizeof(bit_pkt_hdr_t) + cap + 4;
    uint8_t *out;
    if (xRingbufferSendAcquire(ring, (void **)&out, total, 0) != pdTRUE) {
        n_drop++;
        return;
    }
    memcpy(out, "BPK1", 4);
    uint16_t body = (uint16_t)(sizeof(bit_pkt_hdr_t) + cap);
    memcpy(out + 4, &body, 2);
    bit_pkt_hdr_t h = {
        .ts_us = rc->timestamp,
        .rssi = (int8_t)rc->rssi,
        .noise = (int8_t)rc->noise_floor,
        .channel = (uint8_t)rc->channel,
        .second = (uint8_t)rc->secondary_channel,
        .rate = (uint8_t)rc->rate,
        .sig_mode = (uint8_t)rc->sig_mode,
        .mcs = (uint8_t)rc->mcs,
        .flags = (uint8_t)((rc->cwb ? 1 : 0) | (rc->sgi ? 2 : 0)),
        .orig_len = (uint16_t)len,
        .cap_len = (uint16_t)cap,
    };
    memcpy(out + 6, &h, sizeof(h));
    memcpy(out + 6 + sizeof(h), p->payload, cap);
    uint32_t crc = esp_rom_crc32_le(0, out + 6, body);
    memcpy(out + 6 + body, &crc, 4);
    xRingbufferSendComplete(ring, out);
}

static void usb_task(void *arg) {
    for (;;) {
        size_t n;
        uint8_t *item = xRingbufferReceive(ring, &n, portMAX_DELAY);
        if (!item) continue;
        if (usb_serial_jtag_is_connected())
            usb_serial_jtag_write_bytes(item, n, pdMS_TO_TICKS(50));
        n_sent++;
        vRingbufferReturnItem(ring, item);
    }
}

static void set_channel(int ch) {
    if (ch < 1) ch = 13;
    if (ch > 13) ch = 1;
    channel = ch;
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
}

/* ------------------------------------------------------------------ drawing */
static const uint8_t res_rgb[10][3] = {
    {45, 45, 45}, {139, 69, 19}, {230, 0, 0}, {255, 140, 0}, {255, 225, 0},
    {0, 190, 0},  {0, 90, 255},  {170, 60, 230}, {128, 128, 128}, {255, 255, 255},
};
static uint16_t res_color(int d) {
    return lcd_rgb(res_rgb[d][0], res_rgb[d][1], res_rgb[d][2]);
}

static int cmp_rssi(const void *a, const void *b) {
    return ((const net_t *)b)->rssi - ((const net_t *)a)->rssi;
}

static void draw(void) {
    const uint16_t black = 0, white = lcd_rgb(255, 255, 255), grey = lcd_rgb(90, 90, 90),
                   cyan = lcd_rgb(0, 200, 255), green = lcd_rgb(120, 255, 120), yellow = lcd_rgb(255, 220, 0);
    memset(lcd_fb, 0, sizeof(lcd_fb));
    char t[40];

    snprintf(t, sizeof(t), "SNIFF ch%-2d %s", channel, hopping ? "HOP" : "   ");
    lcd_text(0, 0, t, white, black);
    snprintf(t, sizeof(t), "%s", filter_names[usb_filter]);
    lcd_text(LCD_W - 6 * (int)strlen(t), 0, t, cyan, black);

    /* channel activity: 13 bars in resistor colours, height = log(packets/s) */
    const int by = 10, bh = 26, bw = 9;
    uint32_t mx = 1;
    for (int i = 0; i < 13; i++) mx = ch_rate[i] > mx ? ch_rate[i] : mx;
    for (int i = 0; i < 13; i++) {
        int ch = i + 1, x = 2 + i * (bw + 1);
        int h = ch_rate[i] ? 2 + (int)((bh - 2) * (31 - __builtin_clz(ch_rate[i] + 1)) / 10) : 0;
        if (h > bh) h = bh;
        if (ch < 10) {
            lcd_fill_rect(x, by + bh - h, bw, h, res_color(ch));
        } else {
            lcd_fill_rect(x, by + bh - h, bw / 2, h, res_color(1));
            lcd_fill_rect(x + bw / 2, by + bh - h, bw - bw / 2, h, res_color(ch % 10));
        }
        if (ch == channel) lcd_fill_rect(x, by + bh + 1, bw, 2, white);
        snprintf(t, sizeof(t), "%d", ch % 10);
        lcd_text(x + 2, by + bh + 4, t, ch == channel ? white : grey, black);
    }

    snprintf(t, sizeof(t), "M%lu D%lu C%lu", (unsigned long)n_mgmt, (unsigned long)n_data, (unsigned long)n_ctrl);
    lcd_text(0, 50, t, green, black);
    snprintf(t, sizeof(t), "usb%lu drop%lu bad%lu", (unsigned long)n_sent, (unsigned long)n_drop,
             (unsigned long)n_bad);
    lcd_text(0, 59, t, grey, black);

    /* network list sorted by RSSI */
    static net_t snap[MAX_NETS];
    portENTER_CRITICAL(&lock);
    int n = net_count;
    memcpy(snap, nets, sizeof(net_t) * n);
    portEXIT_CRITICAL(&lock);
    qsort(snap, n, sizeof(net_t), cmp_rssi);
    const int rows = 6;
    if (scroll > n - rows) scroll = n - rows;
    if (scroll < 0) scroll = 0;
    lcd_fill_rect(0, 69, LCD_W, 1, grey);
    uint32_t now = millis();
    for (int r = 0; r < rows && scroll + r < n; r++) {
        net_t *e = &snap[scroll + r];
        int y = 72 + r * 9;
        bool stale = now - e->last_seen > 10000;
        int c = e->channel >= 1 && e->channel <= 14 ? e->channel : 0;
        lcd_fill_rect(0, y, 3, 7, c < 10 ? res_color(c) : res_color(c % 10));
        snprintf(t, sizeof(t), "%-12.12s%2d %d", e->ssid, e->channel, e->rssi);
        lcd_text(5, y, t, stale ? grey : white, black);
    }
    if (!n) lcd_text(10, 90, "listening...", yellow, black);
    lcd_flush();
}

/* ------------------------------------------------------------------ input */
enum { B_UP, B_DOWN, B_LEFT, B_RIGHT, B_A, B_B, B_MENU, B_COUNT };
static const int pins[B_COUNT] = {PIN_UP, PIN_DOWN, PIN_LEFT, PIN_RIGHT, PIN_A, PIN_B, PIN_MENU};
typedef struct {
    bool stable, raw, long_fired;
    uint32_t raw_since, pressed_at, next_repeat;
} btn_t;
static btn_t btns[B_COUNT];

static void clear_stats(void) {
    portENTER_CRITICAL(&lock);
    net_count = 0;
    portEXIT_CRITICAL(&lock);
    n_mgmt = n_data = n_ctrl = n_bad = n_drop = n_sent = 0;
}

static void action(int b) {
    switch (b) {
        case B_LEFT: hopping = false; set_channel(channel - 1); break;
        case B_RIGHT: hopping = false; set_channel(channel + 1); break;
        case B_UP: scroll--; break;
        case B_DOWN: scroll++; break;
        case B_A: usb_filter = (usb_filter + 1) % 3; break;
        case B_B: clear_stats(); break;
    }
}

static void scan(void) {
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
                hopping = !hopping;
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
        if ((i == B_UP || i == B_DOWN || i == B_LEFT || i == B_RIGHT) && now >= s->next_repeat) {
            action(i);
            s->next_repeat = now + 150;
        }
    }
}

static void serial_poll(void) {
    static char num[8];
    static int nlen = -1;
    static char cmd;
    uint8_t c;
    while (usb_serial_jtag_read_bytes(&c, 1, 0) == 1) {
        if (nlen >= 0) {
            if (c >= '0' && c <= '9' && nlen < 6) {
                num[nlen++] = c;
                continue;
            }
            num[nlen] = 0;
            int v = atoi(num);
            nlen = -1;
            if (cmd == 'c' && v == 0) hopping = true;
            if (cmd == 'c' && v >= 1 && v <= 13) hopping = false, set_channel(v);
            if (cmd == 'f' && v >= 0 && v <= 2) usb_filter = v;
            continue;
        }
        switch (c) {
            case 'c':
            case 'f': cmd = c, nlen = 0; break;
            case 'h': hopping = !hopping; break;
            case 'P': bit_set_boot_mode(BIT_MODE_SPECTRUM); break;
            case 'B': bit_set_boot_mode(BIT_MODE_BLE); break;
            case 'C': bit_set_boot_mode(BIT_MODE_CAMRX); break;
            case 'H': bit_set_boot_mode(BIT_MODE_HOST); break;
            case 'I': usb_serial_jtag_write_bytes("MODE sniffer\n", 13, pdMS_TO_TICKS(20)); break;
        }
    }
}

/* ------------------------------------------------------------------ main */
void bit_sniffer_run(void) {
    uint64_t mask = 0;
    for (int i = 0; i < B_COUNT; i++) mask |= 1ULL << pins[i];
    gpio_config_t in = {.pin_bit_mask = mask, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);

    ring = xRingbufferCreate(24 * 1024, RINGBUF_TYPE_NOSPLIT);
    xTaskCreate(usb_task, "usbpkt", 3072, NULL, 5, NULL);

    wifi_promiscuous_filter_t f = {.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA |
                                                  WIFI_PROMIS_FILTER_MASK_CTRL};
    esp_wifi_set_promiscuous_filter(&f);
    wifi_promiscuous_filter_t cf = {.filter_mask = WIFI_PROMIS_CTRL_FILTER_MASK_ALL};
    esp_wifi_set_promiscuous_ctrl_filter(&cf);
    esp_wifi_set_promiscuous_rx_cb(sniff_cb);
    esp_wifi_set_promiscuous(true);
    set_channel(1);

    uint32_t last_hop = 0, last_sec = millis(), last_draw = 0;
    for (;;) {
        scan();
        serial_poll();
        uint32_t now = millis();
        if (hopping && now - last_hop >= 250) {
            last_hop = now;
            set_channel(channel + 1);
        }
        if (now - last_sec >= 1000) {
            last_sec = now;
            for (int i = 0; i < 14; i++) ch_rate[i] = ch_count[i], ch_count[i] = 0;
        }
        if (now - last_draw >= 100) {
            last_draw = now;
            draw();
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
