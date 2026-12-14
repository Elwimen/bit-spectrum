/* LilyGO T3-S3 V1.2: SX1262 (868 MHz) as a LoRa test radio and RSSI scanner,
 * driven by "SX ..." line commands on the ESP-SDR host protocol (T3_UI build).
 *
 * Facts and opcodes: research/sx1262-capabilities.md (Semtech DS_SX1261-2 Rev 1.2,
 * page refs there). Board: SPI SCK 5, MISO 3, MOSI 6, CS 7, RST 8, DIO1 33,
 * BUSY 34; 32 MHz TCXO on DIO3 (1.8 V, as Meshtastic), RF switch on DIO2.
 *
 * Commands (one reply line each unless noted):
 *   SX INIT                     reset + init + self test -> "SX OK ..." / "ERR sx_..."
 *   SX STATUS?                  -> "SX STATUS {json}"
 *   SX LORA k=v ...             f=<Hz> sf=5..12 bw=<kHz> cr=5..8 sync=<hex byte> pre=<sym>
 *                               crc=0|1 iq=0|1 hdr=0|1 (0 explicit) ldro=auto|0|1 -> "OK ..."
 *   SX RX <ms>                  LoRa RX; each packet: "SXPKT <len> <rssi> <snr> <crc_ok> <hex>",
 *                               ends with "SXEND <packets>" (any host byte stops it; 0 = until then)
 *   SX FSK k=v ...              GFSK RX: f=<Hz> br=<bit/s> fdev=<Hz> rxbw=<kHz> sync=<hex, <=8 bytes>
 *                               len=<fixed bytes> pre=<detector bits 8|16|24|32> inv=0|1 -> "OK ..."
 *                               (SX RX then reports FSK packets; snr field is 0)
 *   SX TX <hex> [dBm]           LoRa TX after the EU policy check -> "SX TXDONE <toa_ms> <dBm> <subband>"
 *   SX SCAN <f0> <f1> <step> [rxbw_khz] [dwell_us]
 *                               GFSK-mode RSSI sweep (Hz) -> "SXSCAN <n> <f0> <step> <crc32>" + n bytes
 *                               (dBm = -byte/2), radio returns to LoRa afterwards
 *
 * TX POLICY. Enforced here so no host can request an unlawful transmission:
 * EU SRD 863-870 MHz sub-bands with ERP limits and a rolling 1 h duty-cycle
 * budget per sub-band. The table follows ERC Rec 70-03 Annex 1 / EN 300 220
 * from memory [Unverified -- check the current editions]. Conducted power cap =
 * ERP limit + 2.15 dB - ANT_GAIN_DBI. */
#include "t3_sx1262.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "burst_serial.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_SCK  5
#define PIN_MISO 3
#define PIN_MOSI 6
#define PIN_CS   7
#define PIN_RST  8
#define PIN_DIO1 33
#define PIN_BUSY 34

#define ANT_GAIN_DBI 3.0f /* assumed; stock T3-S3 868 MHz antenna gain is not documented */

static spi_device_handle_t spi;
static bool ready;
static uint16_t last_errors;

static void reply(const char *s) {
    burst_serial_send(s, strlen(s));
}

/* ------------------------------------------------------------------ SPI layer */
static bool wait_busy(uint32_t timeout_us) {
    int64_t t0 = esp_timer_get_time();
    while (gpio_get_level(PIN_BUSY)) {
        if (esp_timer_get_time() - t0 > timeout_us) return false;
    }
    return true;
}

/* One command: opcode + tx bytes; rx (optional) receives the full exchange. */
static bool xfer(const uint8_t *tx, uint8_t *rx, size_t n) {
    if (!wait_busy(20000)) return false;
    spi_transaction_t t = {.length = n * 8, .tx_buffer = tx, .rx_buffer = rx};
    return spi_device_polling_transmit(spi, &t) == ESP_OK;
}

static bool cmd(uint8_t op, const uint8_t *args, size_t n) {
    uint8_t b[264];
    b[0] = op;
    if (n) memcpy(b + 1, args, n);
    return xfer(b, NULL, n + 1);
}

#define CMD(op, ...)                                                          \
    do {                                                                      \
        const uint8_t a_[] = {__VA_ARGS__};                                   \
        cmd(op, a_, sizeof(a_));                                              \
    } while (0)

static bool read_cmd(uint8_t op, uint8_t *out, size_t n) { /* op, NOP, data... */
    uint8_t tx[16] = {op}, rx[16];
    if (!xfer(tx, rx, n + 2)) return false;
    memcpy(out, rx + 2, n);
    return true;
}

static void write_reg(uint16_t addr, uint8_t v) {
    CMD(0x0D, addr >> 8, addr & 0xFF, v);
}

static uint8_t read_reg(uint16_t addr) {
    uint8_t tx[5] = {0x1D, addr >> 8, addr & 0xFF, 0, 0}, rx[5] = {0};
    xfer(tx, rx, 5);
    return rx[4];
}

static uint8_t get_status(void) {
    uint8_t tx[2] = {0xC0, 0}, rx[2] = {0};
    xfer(tx, rx, 2);
    return rx[1];
}

static uint16_t get_irq(void) {
    uint8_t v[2] = {0};
    read_cmd(0x12, v, 2);
    return (uint16_t)(v[0] << 8 | v[1]);
}

static void clear_irq(void) {
    CMD(0x02, 0x03, 0xFF);
}

static uint16_t get_errors(void) {
    uint8_t v[2] = {0};
    read_cmd(0x17, v, 2);
    return (uint16_t)(v[0] << 8 | v[1]);
}

static void set_freq(uint32_t hz) {
    uint32_t w = (uint32_t)(((uint64_t)hz << 25) / 32000000u);
    CMD(0x86, w >> 24, w >> 16, w >> 8, w);
}

/* ------------------------------------------------------------------ LoRa config */
typedef struct {
    uint32_t freq_hz;
    uint8_t sf, cr;    /* cr 1..4 = 4/5..4/8 */
    float bw_khz;
    uint8_t sync;      /* one-byte form (0x12 private, 0x34 LoRaWAN, 0x2B Meshtastic) */
    uint16_t preamble;
    bool crc, iq_inv, implicit;
    int ldro;          /* -1 auto */
} lora_cfg_t;

static lora_cfg_t cfg = {869525000, 11, 1, 250, 0x2B, 16, true, false, false, -1};

typedef struct {
    uint32_t freq_hz, br, fdev;
    float rxbw_khz;
    uint8_t sync[8], sync_len, len, det_bits;
    bool inv;
} fsk_cfg_t;
static fsk_cfg_t fsk = {433920000, 11111, 35000, 117.3f, {0xCA, 0xCA, 0x54}, 3, 33, 16, false};
static bool mode_fsk;
static uint8_t cal_band; /* last CalibrateImage band (f/4 MHz) */

/* Image calibration for the band around f (datasheet: codes are f / 4 MHz,
 * e.g. 863-870 MHz -> D7 DB, 430-440 MHz -> 6B 6F). */
static void calibrate_image_for(uint32_t f) {
    uint8_t band = (uint8_t)(f / 4000000u);
    if (band == cal_band) return;
    uint8_t lo = (uint8_t)((f - 4000000u) / 4000000u), hi = (uint8_t)((f + 7999999u) / 4000000u);
    CMD(0x80, 0x00);
    CMD(0x98, lo, hi);
    wait_busy(50000);
    CMD(0x80, 0x01);
    cal_band = band;
}

static const struct { float khz; uint8_t code; } bw_codes[] = {
    {7.81f, 0x00},  {10.42f, 0x08}, {15.63f, 0x01}, {20.83f, 0x09}, {31.25f, 0x02},
    {41.67f, 0x0A}, {62.5f, 0x03},  {125, 0x04},    {250, 0x05},    {500, 0x06}};

static int bw_code(float khz) {
    for (unsigned i = 0; i < sizeof(bw_codes) / sizeof(bw_codes[0]); i++)
        if (fabsf(bw_codes[i].khz - khz) < 0.6f) return bw_codes[i].code;
    return -1;
}

static bool ldro_on(void) {
    if (cfg.ldro >= 0) return cfg.ldro;
    return (float)(1u << cfg.sf) / cfg.bw_khz >= 16.38f; /* symbol time in ms */
}

/* SetPacketType only takes effect in STDBY_RC (datasheet p.83, p.100). */
static void set_packet_type(uint8_t t) {
    CMD(0x80, 0x00); /* STDBY_RC */
    CMD(0x8A, t);
    CMD(0x80, 0x01); /* STDBY_XOSC: TCXO on again (DIO3 delay applies) */
}

static uint8_t get_packet_type(void) {
    uint8_t v = 0xFF;
    read_cmd(0x11, &v, 1);
    return v;
}

static void apply_lora(uint8_t payload_len) {
    set_packet_type(0x01); /* LoRa */
    calibrate_image_for(cfg.freq_hz);
    set_freq(cfg.freq_hz);
    CMD(0x8B, cfg.sf, (uint8_t)bw_code(cfg.bw_khz), cfg.cr, ldro_on());
    CMD(0x8C, cfg.preamble >> 8, cfg.preamble & 0xFF, cfg.implicit, payload_len, cfg.crc, cfg.iq_inv);
    /* errata 15.4: IQ polarity register */
    uint8_t iq = read_reg(0x0736);
    write_reg(0x0736, cfg.iq_inv ? (iq & ~0x04) : (iq | 0x04));
    write_reg(0x0740, (uint8_t)((cfg.sync & 0xF0) | 0x04));
    write_reg(0x0741, (uint8_t)(((cfg.sync & 0x0F) << 4) | 0x04));
}

static const struct { float khz; uint8_t code; } rxbw[] = {
    {4.8f, 0x1F},   {5.8f, 0x17},   {7.3f, 0x0F},   {9.7f, 0x1E},   {11.7f, 0x16},  {14.6f, 0x0E},  {19.5f, 0x1D},
    {23.4f, 0x15},  {29.3f, 0x0D},  {39.0f, 0x1C},  {46.9f, 0x14},  {58.6f, 0x0C},  {78.2f, 0x1B},  {93.8f, 0x13},
    {117.3f, 0x0B}, {156.2f, 0x1A}, {187.2f, 0x12}, {234.3f, 0x0A}, {312.0f, 0x19}, {373.6f, 0x11}, {467.0f, 0x09}};

static int rxbw_code(float khz) {
    for (unsigned i = 0; i < sizeof(rxbw) / sizeof(rxbw[0]); i++)
        if (fabsf(rxbw[i].khz - khz) < 0.6f) return rxbw[i].code;
    return -1;
}

static void apply_fsk(void) {
    set_packet_type(0x00); /* GFSK */
    calibrate_image_for(fsk.freq_hz);
    set_freq(fsk.freq_hz);
    uint32_t br = (uint32_t)(32ull * 32000000u / fsk.br), fd = (uint32_t)(((uint64_t)fsk.fdev << 25) / 32000000u);
    CMD(0x8B, br >> 16, br >> 8, br, 0x00, (uint8_t)rxbw_code(fsk.rxbw_khz), fd >> 16, fd >> 8, fd);
    uint8_t det = fsk.det_bits >= 32 ? 0x07 : fsk.det_bits >= 24 ? 0x06 : fsk.det_bits >= 16 ? 0x05 : 0x04;
    /* preamble 32 bits (TX only), detector, sync bits, no address, fixed length, len, CRC off, no whitening */
    CMD(0x8C, 0x00, 0x20, det, (uint8_t)(fsk.sync_len * 8), 0x00, 0x00, fsk.len, 0x01, 0x00);
    for (int i = 0; i < 8; i++)
        write_reg(0x06C0 + i, i < fsk.sync_len ? (fsk.inv ? (uint8_t)~fsk.sync[i] : fsk.sync[i]) : 0);
}

static float toa_ms(unsigned pl) {
    float tsym = (float)(1u << cfg.sf) / cfg.bw_khz;
    int de = ldro_on(), crc = cfg.crc ? 16 : 0, hdr = cfg.implicit ? 0 : 20;
    float n;
    if (cfg.sf <= 6) {
        int num = 8 * (int)pl + crc - 4 * cfg.sf + hdr;
        n = cfg.preamble + 6.25f + 8 + ceilf((float)(num > 0 ? num : 0) / (4 * cfg.sf)) * (cfg.cr + 4);
    } else {
        int num = 8 * (int)pl + crc - 4 * cfg.sf + 8 + hdr;
        n = cfg.preamble + 4.25f + 8 + ceilf((float)(num > 0 ? num : 0) / (4 * (cfg.sf - 2 * de))) * (cfg.cr + 4);
    }
    return n * tsym;
}

/* ------------------------------------------------------------------ TX policy */
typedef struct {
    const char *name;
    uint32_t lo, hi;    /* Hz */
    float erp_dbm;      /* ERP limit */
    float duty;         /* fraction per hour; 0 = none */
} subband_t;

static const subband_t subbands[] = {
    {"h1.3", 863000000, 865000000, 14.0f, 0.001f},  /* 25 mW, 0.1 % */
    {"h1.4", 865000000, 868000000, 14.0f, 0.01f},   /* 25 mW, 1 % */
    {"h1.5", 868000000, 868600000, 14.0f, 0.01f},   /* 25 mW, 1 % */
    {"h1.6", 868700000, 869200000, 14.0f, 0.001f},  /* 25 mW, 0.1 % */
    {"h1.7", 869400000, 869650000, 27.0f, 0.10f},   /* 500 mW, 10 % */
    {"h1.8", 869700000, 870000000, 7.0f, 0.0f},     /* 5 mW, no duty limit */
};
#define N_SUB ((int)(sizeof(subbands) / sizeof(subbands[0])))

#define TX_LOG 64
static struct { int64_t t_us; float ms; int sub; } tx_log[TX_LOG];
static int tx_log_n;

static float used_ms(int sub, int64_t now) {
    float sum = 0;
    for (int i = 0; i < tx_log_n; i++)
        if (tx_log[i].sub == sub && now - tx_log[i].t_us < 3600000000LL) sum += tx_log[i].ms;
    return sum;
}

static void log_tx(int sub, float ms, int64_t now) {
    if (tx_log_n == TX_LOG) { /* drop the oldest */
        memmove(tx_log, tx_log + 1, sizeof(tx_log[0]) * (TX_LOG - 1));
        tx_log_n--;
    }
    tx_log[tx_log_n].t_us = now;
    tx_log[tx_log_n].ms = ms;
    tx_log[tx_log_n].sub = sub;
    tx_log_n++;
}

/* Whole occupied channel (f +- bw/2) must lie in one sub-band. */
static int subband_for(uint32_t f, float bw_khz) {
    uint32_t half = (uint32_t)(bw_khz * 500.0f);
    for (int i = 0; i < N_SUB; i++)
        if (f >= subbands[i].lo + half && f + half <= subbands[i].hi) return i;
    return -1;
}

/* ------------------------------------------------------------------ init */
static bool sx_init(char *msg, size_t n) {
    if (!spi) {
        spi_bus_config_t bus = {.mosi_io_num = PIN_MOSI, .miso_io_num = PIN_MISO, .sclk_io_num = PIN_SCK,
                                .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 300};
        if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED) != ESP_OK) return false;
        spi_device_interface_config_t dev = {.clock_speed_hz = 8000000, .mode = 0, .spics_io_num = PIN_CS,
                                             .queue_size = 1};
        if (spi_bus_add_device(SPI2_HOST, &dev, &spi) != ESP_OK) return false;
        gpio_config_t out = {.pin_bit_mask = 1ULL << PIN_RST, .mode = GPIO_MODE_OUTPUT};
        gpio_config(&out);
        gpio_config_t in = {.pin_bit_mask = (1ULL << PIN_BUSY) | (1ULL << PIN_DIO1), .mode = GPIO_MODE_INPUT};
        gpio_config(&in);
    }
    ready = false;
    gpio_set_level(PIN_RST, 0);
    esp_rom_delay_us(1000);
    gpio_set_level(PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(5));
    if (!wait_busy(50000)) {
        snprintf(msg, n, "ERR sx_busy\n");
        return false;
    }
    CMD(0x80, 0x00);                         /* STDBY_RC */
    CMD(0x96, 0x01);                         /* DC-DC + LDO */
    CMD(0x97, 0x02, 0x00, 0x01, 0x40);       /* DIO3 TCXO 1.8 V, 5 ms */
    CMD(0x89, 0x7F);                         /* calibrate all */
    wait_busy(50000);
    vTaskDelay(pdMS_TO_TICKS(5));
    uint16_t err = get_errors();
    CMD(0x07, 0x00, 0x00);                   /* clear errors (XOSC_START from POR expected) */
    CMD(0x9D, 0x01);                         /* DIO2 = RF switch */
    CMD(0x98, 0xD7, 0xDB);                   /* image calibration 863-870 MHz */
    wait_busy(50000);
    cal_band = (uint8_t)(866000000u / 4000000u);
    write_reg(0x08D8, read_reg(0x08D8) | 0x1E); /* errata 15.2 TX clamping */
    CMD(0x8F, 0x00, 0x00);                   /* buffer base */
    CMD(0x08, 0x03, 0xFF, 0x03, 0xFF, 0x00, 0x00, 0x00, 0x00); /* all IRQs -> DIO1 */
    CMD(0x93, 0x30);                         /* fallback STDBY_XOSC */
    apply_lora(255);
    write_reg(0x08AC, 0x96);                 /* boosted RX gain */
    uint16_t err2 = get_errors();
    /* self test: register round trip + random numbers + mode */
    write_reg(0x06C0, 0xA5);
    uint8_t rt = read_reg(0x06C0);
    write_reg(0x06C0, 0x97);
    uint8_t st = get_status();
    unsigned mode = (st >> 4) & 7;
    last_errors = err2;
    bool ok = rt == 0xA5 && mode == 3 && (err2 & ~0x0020) == 0;
    snprintf(msg, n, "%s mode=%u errors_por=0x%04x errors=0x%04x regtest=%s\n", ok ? "SX OK" : "ERR sx_selftest",
             mode, err, err2, rt == 0xA5 ? "ok" : "fail");
    ready = ok;
    return ok;
}

/* ------------------------------------------------------------------ commands */
static void cmd_lora(const char *args) {
    lora_cfg_t c = cfg;
    char buf[160];
    snprintf(buf, sizeof(buf), "%s", args);
    for (char *tok = strtok(buf, " "); tok; tok = strtok(NULL, " ")) {
        char *eq = strchr(tok, '=');
        if (!eq) continue;
        *eq = 0;
        const char *v = eq + 1;
        if (!strcmp(tok, "f")) c.freq_hz = (uint32_t)strtoul(v, NULL, 10);
        else if (!strcmp(tok, "sf")) c.sf = (uint8_t)atoi(v);
        else if (!strcmp(tok, "bw")) c.bw_khz = strtof(v, NULL);
        else if (!strcmp(tok, "cr")) c.cr = (uint8_t)(atoi(v) - 4);
        else if (!strcmp(tok, "sync")) c.sync = (uint8_t)strtoul(v, NULL, 16);
        else if (!strcmp(tok, "pre")) c.preamble = (uint16_t)atoi(v);
        else if (!strcmp(tok, "crc")) c.crc = atoi(v);
        else if (!strcmp(tok, "iq")) c.iq_inv = atoi(v);
        else if (!strcmp(tok, "hdr")) c.implicit = atoi(v);
        else if (!strcmp(tok, "ldro")) c.ldro = !strcmp(v, "auto") ? -1 : atoi(v);
    }
    if (c.sf < 5 || c.sf > 12 || bw_code(c.bw_khz) < 0 || c.cr < 1 || c.cr > 4 || c.preamble < 6 ||
        c.freq_hz < 150000000 || c.freq_hz > 960000000) {
        reply("ERR args\n");
        return;
    }
    cfg = c;
    mode_fsk = false;
    apply_lora(255);
    char r[160];
    snprintf(r, sizeof(r), "OK f=%" PRIu32 " sf=%u bw=%.2f cr=4/%u sync=%02X pre=%u crc=%d iq=%d hdr=%d ldro=%d\n",
             cfg.freq_hz, cfg.sf, cfg.bw_khz, cfg.cr + 4, cfg.sync, cfg.preamble, cfg.crc, cfg.iq_inv,
             cfg.implicit, ldro_on());
    reply(r);
}

static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static void cmd_tx(const char *args) {
    uint8_t data[255];
    unsigned len = 0;
    const char *p = args;
    while (*p == ' ') p++;
    while (p[0] && p[0] != ' ') {
        int h = hexval(p[0]), l = p[1] ? hexval(p[1]) : -1;
        if (h < 0 || l < 0 || len >= sizeof(data)) {
            reply("ERR hex\n");
            return;
        }
        data[len++] = (uint8_t)(h << 4 | l);
        p += 2;
    }
    float want = *p ? strtof(p, NULL) : 22.0f;
    if (mode_fsk) {
        reply("ERR tx_lora_only (send SX LORA first)\n");
        return;
    }
    if (!len) {
        reply("ERR args\n");
        return;
    }
    int sub = subband_for(cfg.freq_hz, cfg.bw_khz);
    if (sub < 0) {
        reply("ERR policy_frequency\n");
        return;
    }
    const subband_t *sb = &subbands[sub];
    float cap = sb->erp_dbm + 2.15f - ANT_GAIN_DBI;
    int dbm = (int)floorf(fminf(fminf(want, cap), 22.0f));
    if (dbm < -9) dbm = -9;
    float ms = toa_ms(len);
    int64_t now = esp_timer_get_time();
    if (sb->duty > 0 && used_ms(sub, now) + ms > sb->duty * 3600000.0f) {
        char r[96];
        snprintf(r, sizeof(r), "ERR policy_duty %s used=%.0fms budget=%.0fms\n", sb->name, used_ms(sub, now),
                 sb->duty * 3600000.0f);
        reply(r);
        return;
    }
    apply_lora((uint8_t)len);
    CMD(0x95, 0x04, 0x07, 0x00, 0x01);       /* PA config +22 dBm table */
    write_reg(0x08E7, 0x38);                 /* OCP 140 mA, after SetPaConfig */
    CMD(0x8E, (uint8_t)(int8_t)dbm, 0x04);   /* power, 200 us ramp */
    uint8_t mod = read_reg(0x0889);          /* errata 15.1 */
    write_reg(0x0889, bw_code(cfg.bw_khz) == 0x06 ? (mod & 0xFB) : (mod | 0x04));
    uint8_t wb[2 + 255] = {0x0E, 0x00};
    memcpy(wb + 2, data, len);
    xfer(wb, NULL, len + 2);
    clear_irq();
    uint32_t to = (uint32_t)((ms * 2 + 100) * 64); /* x15.625 us */
    CMD(0x83, to >> 16, to >> 8, to);
    int64_t t0 = esp_timer_get_time();
    uint16_t irq = 0;
    while (!((irq = get_irq()) & 0x0201) && esp_timer_get_time() - t0 < (int64_t)(ms * 2000 + 200000))
        vTaskDelay(1);
    clear_irq();
    if (!(irq & 0x0001)) {
        reply("ERR tx_timeout\n");
        return;
    }
    log_tx(sub, ms, now);
    char r[96];
    snprintf(r, sizeof(r), "SX TXDONE %.1f %d %s\n", ms, dbm, sb->name);
    reply(r);
}

static void cmd_rx(const char *args) {
    unsigned ms = (unsigned)strtoul(args, NULL, 10);
    if (mode_fsk) apply_fsk();
    else apply_lora(255);
    clear_irq();
    CMD(0x82, 0xFF, 0xFF, 0xFF); /* continuous RX */
    reply("OK RX\n");
    int64_t t0 = esp_timer_get_time();
    unsigned n = 0;
    while (!burst_serial_stop_requested() && (ms == 0 || esp_timer_get_time() - t0 < (int64_t)ms * 1000)) {
        if (!gpio_get_level(PIN_DIO1)) {
            vTaskDelay(1);
            continue;
        }
        uint16_t irq = get_irq();
        clear_irq();
        if (!(irq & 0x0002)) continue; /* RxDone only */
        uint8_t bs[2] = {0}, ps[3] = {0};
        read_cmd(0x13, bs, 2);
        read_cmd(0x14, ps, 3);
        unsigned len = bs[0], start = bs[1];
        uint8_t tx[3 + 255] = {0x1E, (uint8_t)start, 0}, rx[3 + 255];
        xfer(tx, rx, len + 3);
        bool crc_ok = !(irq & 0x0060); /* HeaderErr / CrcErr */
        /* LoRa: rssiPkt, snr/4; FSK: rxStatus, rssiSync, rssiAvg */
        float rssi = mode_fsk ? -ps[1] / 2.0f : -ps[0] / 2.0f, snr = mode_fsk ? 0 : (int8_t)ps[1] / 4.0f;
        char line[48 + 2 * 255];
        int k = snprintf(line, sizeof(line), "SXPKT %u %.1f %.2f %d ", len, rssi, snr, crc_ok);
        for (unsigned i = 0; i < len; i++) k += snprintf(line + k, sizeof(line) - k, "%02x", rx[3 + i]);
        line[k++] = '\n';
        burst_serial_send(line, k);
        n++;
    }
    CMD(0x80, 0x01);
    char r[32];
    snprintf(r, sizeof(r), "SXEND %u\n", n);
    reply(r);
}



static void cmd_fsk(const char *args) {
    fsk_cfg_t c = fsk;
    char buf[200];
    snprintf(buf, sizeof(buf), "%s", args);
    for (char *tok = strtok(buf, " "); tok; tok = strtok(NULL, " ")) {
        char *eq = strchr(tok, '=');
        if (!eq) continue;
        *eq = 0;
        const char *v = eq + 1;
        if (!strcmp(tok, "f")) c.freq_hz = (uint32_t)strtoul(v, NULL, 10);
        else if (!strcmp(tok, "br")) c.br = (uint32_t)strtoul(v, NULL, 10);
        else if (!strcmp(tok, "fdev")) c.fdev = (uint32_t)strtoul(v, NULL, 10);
        else if (!strcmp(tok, "rxbw")) c.rxbw_khz = strtof(v, NULL);
        else if (!strcmp(tok, "len")) c.len = (uint8_t)atoi(v);
        else if (!strcmp(tok, "pre")) c.det_bits = (uint8_t)atoi(v);
        else if (!strcmp(tok, "inv")) c.inv = atoi(v);
        else if (!strcmp(tok, "sync")) {
            c.sync_len = 0;
            for (const char *p = v; p[0] && p[1] && c.sync_len < 8; p += 2) {
                int h = hexval(p[0]), l = hexval(p[1]);
                if (h < 0 || l < 0) break;
                c.sync[c.sync_len++] = (uint8_t)(h << 4 | l);
            }
        }
    }
    if (c.freq_hz < 150000000 || c.freq_hz > 960000000 || c.br < 600 || c.br > 300000 || c.fdev > 200000 ||
        rxbw_code(c.rxbw_khz) < 0 || !c.len || !c.sync_len) {
        reply("ERR args\n");
        return;
    }
    fsk = c;
    mode_fsk = true;
    apply_fsk();
    char r[160];
    int k = snprintf(r, sizeof(r), "OK FSK f=%" PRIu32 " br=%" PRIu32 " fdev=%" PRIu32 " rxbw=%.1f len=%u pre=%u inv=%d sync=",
                     fsk.freq_hz, fsk.br, fsk.fdev, fsk.rxbw_khz, fsk.len, fsk.det_bits, fsk.inv);
    for (int i = 0; i < fsk.sync_len; i++) k += snprintf(r + k, sizeof(r) - k, "%02X", fsk.sync[i]);
    snprintf(r + k, sizeof(r) - k, "\n");
    reply(r);
}

static void cmd_scan(const char *args) {
    unsigned long f0 = 0, f1 = 0, step = 0;
    float bw = 117.3f;
    unsigned dwell = 0;
    int k = sscanf(args, "%lu %lu %lu %f %u", &f0, &f1, &step, &bw, &dwell);
    if (k < 3 || f0 < 150000000 || f1 > 960000000 || f1 <= f0 || step < 1000 || (f1 - f0) / step > 20000) {
        reply("ERR args\n");
        return;
    }
    uint8_t code = 0x0B;
    for (unsigned i = 0; i < sizeof(rxbw) / sizeof(rxbw[0]); i++)
        if (fabsf(rxbw[i].khz - bw) < 0.6f) code = rxbw[i].code;
    /* Measured on the T3-S3: GetRssiInst is valid after ~<60 us (467 kHz),
     * ~150 us (117 kHz), ~800 us (23.4 kHz), >1.6 ms (4.8 kHz) -> ~20000/BW us. */
    if (k < 5) dwell = (unsigned)(20000.0f / bw) + 25;
    unsigned n = (unsigned)((f1 - f0) / step) + 1;
    uint8_t *out = malloc(n); /* heap: static BSS would reach the ring region */
    if (!out) {
        reply("ERR memory\n");
        return;
    }
    set_packet_type(0x00); /* GFSK */
    /* 4.8 kb/s, BT 0.5, rxbw, fdev 5 kHz: only the RX filter matters for RSSI */
    uint32_t br = 32u * 32000000u / 4800u, fdev = (uint32_t)((5000ull << 25) / 32000000u);
    CMD(0x8B, br >> 16, br >> 8, br, 0x09, code, fdev >> 16, fdev >> 8, fdev);
    CMD(0x8C, 0x00, 0x20, 0x04, 0x10, 0x00, 0x00, 0x10, 0x01, 0x00);
    /* verify the receiver really runs before sweeping */
    set_freq((uint32_t)f0);
    CMD(0x82, 0xFF, 0xFF, 0xFF);
    esp_rom_delay_us(200);
    unsigned rx_mode = (get_status() >> 4) & 7, ptype = get_packet_type();
    cmd(0xC1, NULL, 0);
    int64_t t0 = esp_timer_get_time();
    for (unsigned i = 0; i < n; i++) {
        set_freq((uint32_t)(f0 + i * step));
        CMD(0x82, 0xFF, 0xFF, 0xFF);
        esp_rom_delay_us(dwell);
        uint8_t v = 0;
        read_cmd(0x15, &v, 1);
        out[i] = v;
        cmd(0xC1, NULL, 0); /* FS for the next hop */
    }
    int64_t us = esp_timer_get_time() - t0;
    CMD(0x80, 0x01);
    if (mode_fsk) apply_fsk(); /* back to the active configuration */
    else apply_lora(255);
    char r[96];
    snprintf(r, sizeof(r), "SXSCAN %u %lu %lu %08" PRIx32 " %lld mode=%u ptype=%u\n", n, f0, step,
             esp_rom_crc32_le(0, out, n), (long long)us, rx_mode, ptype);
    reply(r);
    burst_serial_send(out, n);
    free(out);
}

static void cmd_status(void) {
    char r[256];
    uint8_t st = ready ? get_status() : 0;
    int sub = subband_for(cfg.freq_hz, cfg.bw_khz);
    int64_t now = esp_timer_get_time();
    snprintf(r, sizeof(r),
             "SX STATUS {\"ready\":%s,\"mode\":%u,\"errors\":%u,\"f\":%" PRIu32 ",\"sf\":%u,\"bw\":%.2f,"
             "\"cr\":%u,\"sync\":%u,\"subband\":\"%s\",\"used_ms\":%.0f,\"budget_ms\":%.0f,\"ptype\":%u}\n",
             ready ? "true" : "false", (st >> 4) & 7, last_errors, cfg.freq_hz, cfg.sf, cfg.bw_khz, cfg.cr + 4,
             cfg.sync, sub >= 0 ? subbands[sub].name : "none", sub >= 0 ? used_ms(sub, now) : 0,
             sub >= 0 ? subbands[sub].duty * 3600000.0f : 0, ready ? get_packet_type() : 255);
    reply(r);
}

bool t3_sx_command(const char *line) {
    if (strncmp(line, "SX ", 3)) return false;
    const char *a = line + 3;
    char msg[128];
    if (!strcmp(a, "INIT")) {
        sx_init(msg, sizeof(msg));
        reply(msg);
    } else if (!ready && strcmp(a, "STATUS?")) {
        reply("ERR sx_not_ready (send SX INIT)\n");
    } else if (!strcmp(a, "STATUS?")) {
        cmd_status();
    } else if (!strncmp(a, "LORA", 4)) {
        cmd_lora(a + 4);
    } else if (!strncmp(a, "FSK", 3)) {
        cmd_fsk(a + 3);
    } else if (!strncmp(a, "TX ", 3)) {
        cmd_tx(a + 3);
    } else if (!strncmp(a, "RX", 2)) {
        cmd_rx(a + 2);
    } else if (!strncmp(a, "SCAN ", 5)) {
        cmd_scan(a + 5);
    } else {
        reply("ERR command\n");
    }
    return true;
}
