/* CircuitMess Bit: Bluetooth LE advertisement scanner.
 *
 * NimBLE in observer role. Every advertising report goes to the screen
 * (device list) and over USB as a "BLE1" frame; tools/bit_pcap.py rebuilds an
 * LE link-layer advertising packet from it for Wireshark.
 * Classic Bluetooth (BR/EDR) cannot be received: the ESP32-S3 has LE only.
 *
 * Controls
 *   Up / Down      scroll
 *   Left / Right   sort: signal / last seen / name
 *   A              hide devices not heard for 30 s (on / off)
 *   B              clear the list
 *   Menu tap       active <-> passive scanning (active sends scan requests,
 *                  which brings in scan responses, often holding the name)
 *   Menu hold      back to spectrum mode (reboots)
 *
 * USB frame: "BLE1" u16 len | bit_ble_hdr_t | advertising data | u32 crc32
 * Serial: I identify, P spectrum, S Wi-Fi sniffer, a active/passive toggle
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bit_lcd.h"
#include "bit_radio.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"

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
    uint8_t event_type; /* HCI LE advertising report type 0..4 */
    uint8_t addr_type;
    uint8_t addr[6];    /* little-endian, as on air */
    uint8_t direct_type;
    uint8_t direct[6];
    uint8_t data_len;
} bit_ble_hdr_t;

static uint32_t millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------------ devices */
#define MAX_DEV 48
typedef struct {
    uint8_t addr[6];
    uint8_t addr_type;
    char name[21];
    uint16_t company;   /* 0xffff = none */
    int8_t rssi;
    uint32_t first_seen, last_seen, reports;
} dev_t;

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static dev_t devs[MAX_DEV];
static int dev_count;
static volatile uint32_t n_reports, n_drop, n_sent;
static bool active_scan = true;
static bool hide_stale = false;
static int sort_mode;          /* 0 rssi, 1 recent, 2 name */
static const char *sort_names[] = {"rssi", "recent", "name"};
static int scroll;
static uint8_t own_addr_type;
static RingbufHandle_t ring;
static volatile bool restart_scan;

/* A few common Bluetooth SIG company identifiers (Wireshark decodes all of them). */
static const char *company_name(uint16_t id) {
    switch (id) {
        case 0x004C: return "Apple";
        case 0x0006: return "Microsoft";
        case 0x0075: return "Samsung";
        case 0x00E0: return "Google";
        case 0x0059: return "Nordic";
        case 0x0087: return "Garmin";
        case 0x02E5: return "Espressif";
        case 0x038F: return "Xiaomi";
        case 0x027D: return "Huawei";
        case 0x0171: return "Amazon";
        case 0x012D: return "Sony";
        default: return NULL;
    }
}

static void parse_adv(const uint8_t *d, unsigned len, char *name, size_t nlen, uint16_t *company) {
    for (unsigned o = 0; o + 1 < len;) {
        unsigned l = d[o];
        if (!l || o + 1 + l > len) break;
        unsigned type = d[o + 1];
        const uint8_t *v = d + o + 2;
        unsigned vl = l - 1;
        if ((type == 0x09 || (type == 0x08 && !name[0])) && vl) {
            unsigned n = vl < nlen - 1 ? vl : nlen - 1;
            memcpy(name, v, n);
            name[n] = 0;
            for (char *p = name; *p; p++)
                if (*p < 32 || *p > 126) *p = '?';
        } else if (type == 0xFF && vl >= 2) {
            *company = v[0] | (v[1] << 8);
        }
        o += 1 + l;
    }
}

static void track(const struct ble_gap_disc_desc *d) {
    char name[21] = "";
    uint16_t company = 0xffff;
    parse_adv(d->data, d->length_data, name, sizeof(name), &company);
    uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    int idx = -1, oldest = 0;
    for (int i = 0; i < dev_count; i++) {
        if (!memcmp(devs[i].addr, d->addr.val, 6) && devs[i].addr_type == d->addr.type) idx = i;
        if (devs[i].last_seen < devs[oldest].last_seen) oldest = i;
    }
    if (idx < 0) {
        idx = dev_count < MAX_DEV ? dev_count++ : oldest;
        memset(&devs[idx], 0, sizeof(dev_t));
        memcpy(devs[idx].addr, d->addr.val, 6);
        devs[idx].addr_type = d->addr.type;
        devs[idx].company = 0xffff;
        devs[idx].rssi = d->rssi;
        devs[idx].first_seen = now;
    }
    dev_t *e = &devs[idx];
    if (name[0]) strcpy(e->name, name);
    if (company != 0xffff) e->company = company;
    e->rssi = (int8_t)((e->rssi * 3 + d->rssi) / 4);
    e->last_seen = now;
    e->reports++;
    portEXIT_CRITICAL(&lock);
}

static void send_usb(const struct ble_gap_disc_desc *d) {
    unsigned dl = d->length_data > 31 ? 31 : d->length_data;
    unsigned body = sizeof(bit_ble_hdr_t) + dl;
    uint8_t *out;
    if (xRingbufferSendAcquire(ring, (void **)&out, 4 + 2 + body + 4, 0) != pdTRUE) {
        n_drop++;
        return;
    }
    bit_ble_hdr_t h = {
        .ts_us = (uint32_t)esp_timer_get_time(),
        .rssi = d->rssi,
        .event_type = d->event_type,
        .addr_type = d->addr.type,
        .direct_type = d->direct_addr.type,
        .data_len = (uint8_t)dl,
    };
    memcpy(h.addr, d->addr.val, 6);
    memcpy(h.direct, d->direct_addr.val, 6);
    memcpy(out, "BLE1", 4);
    uint16_t bl = (uint16_t)body;
    memcpy(out + 4, &bl, 2);
    memcpy(out + 6, &h, sizeof(h));
    memcpy(out + 6 + sizeof(h), d->data, dl);
    uint32_t crc = esp_rom_crc32_le(0, out + 6, body);
    memcpy(out + 6 + body, &crc, 4);
    xRingbufferSendComplete(ring, out);
}

static int gap_event(struct ble_gap_event *ev, void *arg);

static void start_scan(void) {
    struct ble_gap_disc_params p = {
        .itvl = 0x60,           /* 60 ms */
        .window = 0x60,         /* scan continuously */
        .filter_policy = 0,
        .limited = 0,
        .passive = active_scan ? 0 : 1,
        .filter_duplicates = 0, /* every report: RSSI over time, packet counts */
    };
    ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &p, gap_event, NULL);
}

static int gap_event(struct ble_gap_event *ev, void *arg) {
    if (ev->type == BLE_GAP_EVENT_DISC) {
        n_reports++;
        track(&ev->disc);
        send_usb(&ev->disc);
    } else if (ev->type == BLE_GAP_EVENT_DISC_COMPLETE) {
        start_scan();
    }
    return 0;
}

static void on_sync(void) {
    ble_hs_id_infer_auto(0, &own_addr_type);
    start_scan();
}

static void host_task(void *arg) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void usb_task(void *arg) {
    for (;;) {
        size_t n;
        uint8_t *item = xRingbufferReceive(ring, &n, portMAX_DELAY);
        if (!item) continue;
        if (usb_serial_jtag_is_connected()) usb_serial_jtag_write_bytes(item, n, pdMS_TO_TICKS(50));
        n_sent++;
        vRingbufferReturnItem(ring, item);
    }
}

/* ------------------------------------------------------------------ drawing */
static dev_t snap[MAX_DEV];

static int cmp_dev(const void *a, const void *b) {
    const dev_t *x = a, *y = b;
    if (sort_mode == 1) return (int)(y->last_seen - x->last_seen);
    if (sort_mode == 2) {
        const char *nx = x->name[0] ? x->name : "~", *ny = y->name[0] ? y->name : "~";
        int c = strcmp(nx, ny);
        if (c) return c;
    }
    return y->rssi - x->rssi;
}

static uint16_t rssi_color(int rssi) {
    if (rssi > -60) return lcd_rgb(0, 230, 0);
    if (rssi > -75) return lcd_rgb(255, 220, 0);
    if (rssi > -88) return lcd_rgb(255, 140, 0);
    return lcd_rgb(200, 40, 40);
}

static void draw(void) {
    const uint16_t black = 0, white = lcd_rgb(255, 255, 255), grey = lcd_rgb(90, 90, 90),
                   cyan = lcd_rgb(0, 200, 255);
    memset(lcd_fb, 0, sizeof(lcd_fb));
    uint32_t now = millis();
    portENTER_CRITICAL(&lock);
    int n = 0;
    for (int i = 0; i < dev_count; i++)
        if (!hide_stale || now - devs[i].last_seen < 30000) snap[n++] = devs[i];
    portEXIT_CRITICAL(&lock);
    qsort(snap, n, sizeof(dev_t), cmp_dev);

    char t[40];
    snprintf(t, sizeof(t), "BLE %s %d dev", active_scan ? "ACT" : "PAS", n);
    lcd_text(0, 0, t, white, black);
    lcd_text(LCD_W - 6 * (int)strlen(sort_names[sort_mode]), 0, sort_names[sort_mode], cyan, black);
    snprintf(t, sizeof(t), "rep%lu usb%lu drop%lu%s", (unsigned long)n_reports, (unsigned long)n_sent,
             (unsigned long)n_drop, hide_stale ? " 30s" : "");
    lcd_text(0, 9, t, grey, black);
    lcd_fill_rect(0, 18, LCD_W, 1, grey);

    const int rows = 12;
    if (scroll > n - rows) scroll = n - rows;
    if (scroll < 0) scroll = 0;
    for (int r = 0; r < rows && scroll + r < n; r++) {
        dev_t *e = &snap[scroll + r];
        int y = 20 + r * 9;
        bool stale = now - e->last_seen > 10000;
        char label[16];
        const char *co = e->company != 0xffff ? company_name(e->company) : NULL;
        if (e->name[0])
            snprintf(label, sizeof(label), "%.14s", e->name);
        else if (co)
            snprintf(label, sizeof(label), "[%s]", co);
        else /* address, most significant byte first */
            snprintf(label, sizeof(label), "%02x%02x%02x%02x%02x%02x", e->addr[5], e->addr[4], e->addr[3],
                     e->addr[2], e->addr[1], e->addr[0]);
        lcd_fill_rect(0, y, 3, 7, rssi_color(e->rssi));
        snprintf(t, sizeof(t), "%-14s %4d", label, e->rssi);
        lcd_text(5, y, t, stale ? grey : white, black);
        if (e->addr_type & 1) lcd_px(LCD_W - 1, y + 3, cyan); /* random address */
    }
    if (!n) lcd_text(10, 60, "scanning...", lcd_rgb(255, 220, 0), black);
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

static void toggle_active(void) {
    active_scan = !active_scan;
    restart_scan = true;
}

static void action(int b) {
    switch (b) {
        case B_UP: scroll--; break;
        case B_DOWN: scroll++; break;
        case B_LEFT: sort_mode = (sort_mode + 2) % 3; break;
        case B_RIGHT: sort_mode = (sort_mode + 1) % 3; break;
        case B_A: hide_stale = !hide_stale; break;
        case B_B:
            portENTER_CRITICAL(&lock);
            dev_count = 0;
            portEXIT_CRITICAL(&lock);
            n_reports = n_drop = n_sent = 0;
            break;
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
                toggle_active();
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
            s->next_repeat = now + 120;
        }
    }
}

static void serial_poll(void) {
    uint8_t c;
    while (usb_serial_jtag_read_bytes(&c, 1, 0) == 1) {
        switch (c) {
            case 'I': usb_serial_jtag_write_bytes("MODE ble\n", 9, pdMS_TO_TICKS(20)); break;
            case 'P': bit_set_boot_mode(BIT_MODE_SPECTRUM); break;
            case 'S': bit_set_boot_mode(BIT_MODE_SNIFFER); break;
            case 'C': bit_set_boot_mode(BIT_MODE_CAMRX); break;
            case 'H': bit_set_boot_mode(BIT_MODE_HOST); break;
            case 'a': toggle_active(); break;
        }
    }
}

/* ------------------------------------------------------------------ main */
void bit_ble_run(void) {
    uint64_t mask = 0;
    for (int i = 0; i < B_COUNT; i++) mask |= 1ULL << pins[i];
    gpio_config_t in = {.pin_bit_mask = mask, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);

    ring = xRingbufferCreate(8 * 1024, RINGBUF_TYPE_NOSPLIT);
    xTaskCreate(usb_task, "usbble", 3072, NULL, 5, NULL);

    lcd_text(10, 60, "starting BLE...", lcd_rgb(255, 220, 0), 0);
    lcd_flush();
    if (nimble_port_init() != ESP_OK) {
        lcd_text(10, 72, "BLE init failed", lcd_rgb(255, 60, 60), 0);
        lcd_flush();
        for (;;) {
            serial_poll();
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    ble_hs_cfg.sync_cb = on_sync;
    nimble_port_freertos_init(host_task);

    uint32_t last_draw = 0;
    for (;;) {
        scan_buttons();
        serial_poll();
        if (restart_scan) {
            restart_scan = false;
            ble_gap_disc_cancel();
            start_scan();
        }
        uint32_t now = millis();
        if (now - last_draw >= 150) {
            last_draw = now;
            draw();
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}
