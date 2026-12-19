/* CircuitMess Bit: on-device 2.4 GHz spectrum analyser + waterfall.
 *
 * Controls
 *   Left / Right   tune down / up (span/8 per step, hold to repeat)
 *   Up / Down      shift the colour/level window (brighter / darker)
 *   A / B          zoom in / out (16, 40, 80 MHz single capture; 120, 200 MHz swept)
 *   Menu tap       toggle detector: average <-> peak
 *   Menu hold      settings: Up/Down select, Left/Right change, A reset, B/Menu close
 *
 * Clicks: every peak above the click threshold (dB over the frame median, the
 * dashed line) clicks the buzzer once per frame, like a Geiger counter.
 * Lower pane: waterfall, or the accumulated spectrum since reset (detections
 * per column, log scale, with the mean power as a line), like a Radiacode.
 */
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "bit_lcd.h"
#include "bit_battery.h"
#include "nvs.h"
#include "dsps_fft2r.h"
#include "esp_err.h"
#include "bit_radio.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_UP    11
#define PIN_DOWN  13
#define PIN_LEFT  12
#define PIN_RIGHT 9
#define PIN_A     14
#define PIN_B     15
#define PIN_MENU  21
#define PIN_BL    8  /* active LOW */
#define PIN_BUZZ  16
#define PIN_VREF  2

static uint32_t millis(void) {
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ------------------------------------------------------------------ layout */
#define HDR_H    8
#define CH_Y     8   /* Wi-Fi channel strip, resistor-colour bars */
#define CH_H     8
#define AXIS_Y   16
#define AXIS_H   3
#define SPEC_Y   19
#define SPEC_H   36
#define WF_Y     (SPEC_Y + SPEC_H)
#define WF_H     (LCD_H - WF_Y)

/* ------------------------------------------------------------------ spans */
typedef struct {
    const char *name;
    float span;    /* MHz shown across the screen */
    unsigned div;  /* dump clock: 0 = 80, 1 = 40, 6 = 16 MS/s */
    float fs;      /* MHz */
    int tiles;     /* captures per frame */
    float usable;  /* MHz used from each capture */
    int bw;        /* analog low-pass request, MHz (0 = widest ~69 MHz) */
} span_cfg_t;

/* The S3 analog filter opens to ~69 MHz, so swept spans use ~50-60 MHz of
 * each 80 MS/s capture. */
static const span_cfg_t spans[] = {
    {"16M", 16, 6, 16, 1, 16, 16},
    {"40M", 40, 1, 40, 1, 40, 40},
    {"80M", 80, 0, 80, 1, 80, 0},
    {"120M", 120, 0, 80, 2, 60, 0},
    {"200M", 200, 0, 80, 4, 50, 0},
};
#define SPAN_COUNT ((int)(sizeof(spans) / sizeof(spans[0])))

#define FREQ_MIN 1850
#define FREQ_MAX 2790 /* display edge; LOs stay below it. LO verified on target to 2800 MHz
                       * (2784 MHz internal spur in its settled bin); unreliable from ~2810 */

/* ------------------------------------------------------------------ state */
static int span_idx = 2;
static int center_mhz = 2442;
static bool peak_detector = false;
/* Reuse the RX calibration within this distance: every stitched span stays
 * inside one calibration (bench: floor unchanged, DC removed in software). */
#define FASTTUNE_MHZ 150
static unsigned fasttune_mhz = FASTTUNE_MHZ;
static float ref_offset = 0;   /* dB, Up/Down */
static int range_db = 40;
/* Manual gain, measured on a Bit: index 36-78 is 1.0 dB/step and linear to
 * -1.5 dBFS (a step at index 30). Fixed gain keeps stitched tiles and
 * waterfall rows at one level; AGC changes it per capture. The displayed
 * floor stays at the baseband noise (~35-42 dB) up to 60 and follows the gain
 * 1:1 from ~66 on, so 66 keeps nearly all the sensitivity with 12 dB more
 * headroom than 78. */
#define GAIN_DEFAULT 66
#define GAIN_REF     60 /* "dB rel" scale: displayed dB at gain 60, minus 100 */
#define GAIN_MIN     36
#define GAIN_MAX     78
static bool gain_manual = true;
static int gain_code = GAIN_DEFAULT;
static int palette_idx = 0;
static int marks_mode = 2;      /* strip: 0 off, 1 Wi-Fi channels, 2 bands + Wi-Fi */
#define wifi_marks (marks_mode > 0)
static const char *marks_names[] = {"off", "WiFi", "bands"};
static int mode_target;         /* settings "Mode" selector: 0 Wi-Fi, 1 BLE, 2 camera */
static const char *mode_names[] = {"<WiFi>", "<BLE>", "<Camera>", "<Host>"};
static const bit_mode_t mode_ids[] = {BIT_MODE_SNIFFER, BIT_MODE_BLE, BIT_MODE_CAMRX, BIT_MODE_HOST};
#define MODE_TARGETS 4
static bool peak_hold = true;
static bool flatten = true;     /* subtract the learned receiver response */
/* Click threshold above the frame median; index 0 = clicks off */
static const uint8_t click_levels[] = {0, 6, 10, 15, 20, 30};
#define CLICK_LEVELS ((int)(sizeof(click_levels) / sizeof(click_levels[0])))
static int click_idx = 0;
static bool accum_view = false; /* lower pane: false waterfall, true accumulated spectrum */
#define SETTINGS_N 9
enum { S_GAIN, S_RANGE, S_COLORS, S_STRIP, S_HOLD, S_FLAT, S_CLICK, S_LOWER, S_MODE };
static bool settings_open = false;
static int settings_sel = 0;
static char toast[24];
static uint32_t toast_until;

static void show_toast(const char *s) {
    snprintf(toast, sizeof(toast), "%s", s);
    toast_until = millis() + 1500;
}

/* ------------------------------------------------------------------ clicks
 * Short LEDC bursts on the buzzer, queued per frame and spaced over the frame
 * time by a one-shot esp_timer (callback in the esp_timer task). */
#define CLICK_HZ        4000
#define CLICK_US        1200  /* burst length: ~5 cycles */
#define CLICK_GAP_MIN   2500  /* us between clicks */
#define CLICK_QUEUE_MAX 6
#define CLICK_LEDC_TIMER LEDC_TIMER_3
#define CLICK_LEDC_CH    LEDC_CHANNEL_7
static esp_timer_handle_t click_timer;
static portMUX_TYPE click_mux = portMUX_INITIALIZER_UNLOCKED;
static int click_queue;      /* clicks still to play */
static bool click_on;        /* burst sounding now */
static uint32_t click_gap_us = CLICK_GAP_MIN;
static uint32_t click_total; /* clicks requested since boot, for the rate */

static void click_cb(void *arg) {
    (void)arg;
    uint32_t next = 0;
    portENTER_CRITICAL(&click_mux);
    if (click_on) {
        click_on = false;
        next = click_queue > 0 ? click_gap_us : 0;
    } else if (click_queue > 0) {
        click_queue--;
        click_on = true;
        next = CLICK_US;
    }
    bool on = click_on;
    portEXIT_CRITICAL(&click_mux);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CLICK_LEDC_CH, on ? 512 : 0); /* 50 % of 10 bit */
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CLICK_LEDC_CH);
    if (next) esp_timer_start_once(click_timer, next);
}

static void click_init(void) {
    ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT,
                             .timer_num = CLICK_LEDC_TIMER, .freq_hz = CLICK_HZ, .clk_cfg = LEDC_AUTO_CLK};
    ledc_channel_config_t c = {.gpio_num = PIN_BUZZ, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = CLICK_LEDC_CH,
                               .timer_sel = CLICK_LEDC_TIMER, .duty = 0, .hpoint = 0};
    if (ledc_timer_config(&t) != ESP_OK || ledc_channel_config(&c) != ESP_OK) {
        printf("click: LEDC setup failed\n");
        return;
    }
    esp_timer_create_args_t a = {.callback = click_cb, .name = "click"};
    if (esp_timer_create(&a, &click_timer) != ESP_OK) click_timer = NULL;
}

/* Queue n clicks spread over frame_us (the time until the next frame's clicks). */
static void click_add(int n, uint32_t frame_us) {
    if (!click_timer || n <= 0) return;
    click_total += n;
    uint32_t gap = frame_us / (n + 1);
    if (gap < CLICK_GAP_MIN) gap = CLICK_GAP_MIN;
    if (gap > 30000) gap = 30000;
    bool idle;
    portENTER_CRITICAL(&click_mux);
    click_queue += n;
    if (click_queue > CLICK_QUEUE_MAX) click_queue = CLICK_QUEUE_MAX;
    click_gap_us = gap;
    idle = !click_on;
    portEXIT_CRITICAL(&click_mux);
    /* Idle and no timer pending: start now. If one is pending this fails
     * harmlessly and the pending callback picks the queue up. */
    if (idle && !esp_timer_is_active(click_timer)) esp_timer_start_once(click_timer, 50);
}

/* ------------------------------------------------------------------ FFT */
#define N        1024
#define LOG2N    10
static float win[N];
static float cbuf[2 * N] __attribute__((aligned(16))); /* interleaved re, im */
static uint16_t psd_src[N]; /* psd[d] = |cbuf bin at psd_src[d]|^2 (2 x bit-reversed, fftshifted) */
static float psd[N];
static float row_db[LCD_W];
static float hold_db[LCD_W];
static float floor_db = -1000;
static float base_db[LCD_W];      /* learned per-column receiver response */
static int base_frames;           /* frames since the baseline was reset */
static float disp_db[LCD_W];      /* what is drawn: row_db, or row_db - base_db */
static float disp_med;             /* median of disp_db this frame */

static void fft_init(void) {
    for (int i = 0; i < N; i++) win[i] = 0.5f - 0.5f * cosf(2 * (float)M_PI * i / (N - 1));
    for (int d = 0; d < N; d++) {
        unsigned k = (unsigned)d ^ (N / 2), r = 0; /* fftshift, then bit-reverse */
        for (int b = 0; b < LOG2N; b++)
            if (k & (1u << b)) r |= 1u << (LOG2N - 1 - b);
        psd_src[d] = (uint16_t)(2 * r);
    }
    /* esp-dsp: S3 SIMD radix-2 FFT, built-in 1024-point twiddle table */
    ESP_ERROR_CHECK(dsps_fft2r_init_fc32(NULL, N));
}

static inline float iq_i(uint32_t w) {
    return (float)((int32_t)(w << 22) >> 22);
}
static inline float iq_q(uint32_t w) {
    return (float)((int32_t)(w << 12) >> 22);
}

/* Capture at lo and fill psd[] (fftshifted, index N/2 = LO, increasing RF). */
static uint32_t prof_us[4]; /* tune, capture, mean, segment loop (last tile, us) */
static bool measure_tile(unsigned lo, const span_cfg_t *sc) {
    int64_t pt0 = esp_timer_get_time();
    bit_radio_tune(lo);
    int64_t pt1 = esp_timer_get_time();
    const unsigned segs = BIT_IQ_MAX / N; /* 15 */
    if (!bit_radio_capture(segs * N, sc->div)) return false;
    int64_t pt2 = esp_timer_get_time();
    const uint32_t *s = bit_radio_samples();

    /* DC removal over the whole capture */
    float mi = 0, mq = 0;
    for (unsigned j = 0; j < segs * N; j++) {
        mi += iq_i(s[j]);
        mq += iq_q(s[j]);
    }
    mi /= segs * N;
    mq /= segs * N;
    int64_t pt3 = esp_timer_get_time();

    for (int k = 0; k < N; k++) psd[k] = 0;
    for (unsigned seg = 0; seg < segs; seg++) {
        const uint32_t *p = s + seg * N;
        for (int k = 0; k < N; k++) {
            /* conjugate: raw S3 I+jQ is mirrored (RF = LO - f) */
            cbuf[2 * k] = (iq_i(p[k]) - mi) * win[k];
            cbuf[2 * k + 1] = (mq - iq_q(p[k])) * win[k];
        }
        dsps_fft2r_fc32(cbuf, N);
        /* output is bit-reversed; psd_src folds in the reorder and fftshift */
        if (peak_detector) {
            for (int d = 0; d < N; d++) {
                const float *c = &cbuf[psd_src[d]];
                float pw = c[0] * c[0] + c[1] * c[1];
                if (pw > psd[d]) psd[d] = pw;
            }
        } else {
            for (int d = 0; d < N; d++) {
                const float *c = &cbuf[psd_src[d]];
                psd[d] += c[0] * c[0] + c[1] * c[1];
            }
        }
    }
    if (!peak_detector)
        for (int d = 0; d < N; d++) psd[d] *= 1.0f / segs;
    int64_t pt4 = esp_timer_get_time();
    prof_us[0] = pt1 - pt0; prof_us[1] = pt2 - pt1; prof_us[2] = pt3 - pt2; prof_us[3] = pt4 - pt3;
    /* LO leakage / residual DC: bridge the centre bins */
    float edge = 0.5f * (psd[N / 2 - 3] + psd[N / 2 + 3]);
    for (int k = N / 2 - 2; k <= N / 2 + 2; k++) psd[k] = edge;
    return true;
}

static int median_cmp(const void *a, const void *b) {
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

static bool measure_frame(void) {
    const span_cfg_t *sc = &spans[span_idx];
    const float start = center_mhz - sc->span / 2;
    const float col_w = sc->span / LCD_W;
    for (int t = 0; t < sc->tiles; t++) {
        float tile_lo_f = start + sc->usable * (t + 0.5f);
        unsigned lo = (unsigned)lroundf(tile_lo_f);
        if (!measure_tile(lo, sc)) return false;
        const float bin_w = sc->fs / N;
        const float lo_edge = lo - sc->usable / 2, hi_edge = lo + sc->usable / 2;
        for (int x = 0; x < LCD_W; x++) {
            float f0 = start + x * col_w, f1 = f0 + col_w;
            float mid = 0.5f * (f0 + f1);
            if (mid < lo_edge || mid >= hi_edge) {
                if (sc->tiles > 1) continue;
            }
            int b0 = (int)floorf((f0 - (lo - sc->fs / 2)) / bin_w);
            int b1 = (int)ceilf((f1 - (lo - sc->fs / 2)) / bin_w);
            if (b0 < 0) b0 = 0;
            if (b1 > N) b1 = N;
            if (b1 <= b0) b1 = b0 + 1;
            float acc = 0;
            for (int b = b0; b < b1 && b < N; b++) acc = peak_detector ? fmaxf(acc, psd[b]) : acc + psd[b];
            if (!peak_detector) acc /= (b1 - b0);
            row_db[x] = 10.f * log10f(acc + 1e-3f);
        }
    }
    static float sorted[LCD_W];
    memcpy(sorted, row_db, sizeof(sorted));
    qsort(sorted, LCD_W, sizeof(float), median_cmp);
    float med = sorted[LCD_W / 2];
    floor_db = floor_db < -500 ? med : floor_db + 0.15f * (med - floor_db);

    /* Baseline: follows dips quickly and rises slowly, so it settles on the
     * noise shape of the receiver and ignores bursts. It depends on the span
     * (filter, tiles), not on the tuned frequency, so retuning keeps it. */
    float fast = base_frames < 20 ? 0.5f : 0.2f, slow = base_frames < 20 ? 0.3f : 0.01f;
    for (int x = 0; x < LCD_W; x++) {
        if (base_frames == 0) base_db[x] = row_db[x];
        float d = row_db[x] - base_db[x];
        base_db[x] += (d < 0 ? fast : slow) * d;
    }
    base_frames++;
    if (flatten) {
        memcpy(sorted, base_db, sizeof(sorted));
        qsort(sorted, LCD_W, sizeof(float), median_cmp);
        float bmed = sorted[LCD_W / 2];
        for (int x = 0; x < LCD_W; x++) disp_db[x] = row_db[x] - base_db[x] + bmed;
    } else {
        memcpy(disp_db, row_db, sizeof(disp_db));
    }
    memcpy(sorted, disp_db, sizeof(sorted));
    qsort(sorted, LCD_W, sizeof(float), median_cmp);
    disp_med = sorted[LCD_W / 2];
    return true;
}

/* ------------------------------------------------------------------ detection, accumulation
 * A peak is a run of columns above disp_med + threshold; its column is the
 * run's maximum. The accumulator counts peaks per column and integrates the
 * linear power of disp_db since the last reset (retune, span change, A). */
static uint32_t acc_count[LCD_W];
static double acc_pow[LCD_W];
static uint32_t acc_frames, acc_peaks, acc_start_ms;
static int acc_center = -1, acc_span = -1;

static void accum_reset(void) {
    memset(acc_count, 0, sizeof(acc_count));
    memset(acc_pow, 0, sizeof(acc_pow));
    acc_frames = acc_peaks = 0;
    acc_start_ms = millis();
    acc_center = center_mhz;
    acc_span = span_idx;
}

static float click_threshold(void) {
    return disp_med + (click_levels[click_idx] ? click_levels[click_idx] : click_levels[2]);
}

/* Returns the number of peaks found in this frame. */
static int detect_and_accumulate(void) {
    if (acc_center != center_mhz || acc_span != span_idx) accum_reset();
    const float thr = click_threshold();
    int peaks = 0;
    for (int x = 0; x < LCD_W;) {
        if (disp_db[x] <= thr) {
            x++;
            continue;
        }
        int best = x;
        for (; x < LCD_W && disp_db[x] > thr; x++)
            if (disp_db[x] > disp_db[best]) best = x;
        acc_count[best]++;
        peaks++;
    }
    for (int x = 0; x < LCD_W; x++) acc_pow[x] += powf(10.f, 0.1f * disp_db[x]);
    acc_frames++;
    acc_peaks += peaks;
    return peaks;
}

/* ------------------------------------------------------------------ colour */
static uint16_t palettes[3][256];
static const char *palette_names[] = {"Heat", "Ocean", "Gray"};

static void build_palettes(void) {
    for (int i = 0; i < 256; i++) {
        float t = i / 255.f;
        /* Heat: black - blue - magenta - red - yellow - white */
        float r = fminf(1, fmaxf(0, 3 * t - 0.9f)), g = fminf(1, fmaxf(0, 3 * t - 1.9f)),
              b = fminf(1, fmaxf(0, t < 0.35f ? t * 2.5f : 0.875f - (t - 0.35f) * 2.2f));
        b = fmaxf(b, fmaxf(0, 4 * t - 3));
        palettes[0][i] = lcd_rgb(r * 255, g * 255, b * 255);
        /* Ocean: black - navy - cyan - white */
        palettes[1][i] = lcd_rgb(fmaxf(0, 2 * t - 1) * 255, fminf(1, t * 1.4f) * 255, fminf(1, t * 2.2f) * 255);
        palettes[2][i] = lcd_rgb(t * 255, t * 255, t * 255);
    }
}

static inline int level_index(float db) {
    float bottom = floor_db - 3 + ref_offset;
    int v = (int)((db - bottom) * 255.f / range_db);
    return v < 0 ? 0 : v > 255 ? 255 : v;
}

/* ------------------------------------------------------------------ drawing */
static uint8_t wf[WF_H][LCD_W];
static int wf_head; /* row index of the newest line */

static void wf_clear(void) {
    memset(wf, 0, sizeof(wf));
    for (int x = 0; x < LCD_W; x++) hold_db[x] = -1000;
}

static int freq_to_x(float mhz) {
    const span_cfg_t *sc = &spans[span_idx];
    float start = center_mhz - sc->span / 2;
    return (int)floorf((mhz - start) / sc->span * LCD_W);
}

/* Wi-Fi channels 1-14 as bars in resistor colour code (two bands for 10-14),
 * 5 MHz wide at their centre frequency, numbered when there is room. */
static const uint8_t res_rgb[10][3] = {
    {45, 45, 45},   /* 0 black (lifted so it shows) */
    {139, 69, 19},  /* 1 brown */
    {230, 0, 0},    /* 2 red */
    {255, 140, 0},  /* 3 orange */
    {255, 225, 0},  /* 4 yellow */
    {0, 190, 0},    /* 5 green */
    {0, 90, 255},   /* 6 blue */
    {170, 60, 230}, /* 7 violet */
    {128, 128, 128},/* 8 grey */
    {255, 255, 255},/* 9 white */
};
static uint16_t res_color(int d) {
    return lcd_rgb(res_rgb[d][0], res_rgb[d][1], res_rgb[d][2]);
}
static uint16_t res_text(int d) {
    return (d == 3 || d == 4 || d == 5 || d == 8 || d == 9) ? 0 : lcd_rgb(255, 255, 255);
}
static int freq_to_x(float mhz);
static float channel_mhz(int ch) {
    return ch == 14 ? 2484.f : 2407.f + 5.f * ch;
}
static void outlined(int x, int y, const char *t) {
    for (int dy = -1; dy <= 1; dy++)
        for (int dx = -1; dx <= 1; dx++)
            if (dx || dy) lcd_text(x + dx, y + dy, t, 0, 0);
    lcd_text(x, y, t, lcd_rgb(255, 255, 255), lcd_rgb(255, 255, 255));
}

/* EU harmonised allocations in the Bit's tuning range (about 1.85-2.75 GHz).
 * Kind: 0 cellular downlink, 1 cellular uplink, 2 TDD, 3 DECT, 4 satellite,
 * 5 ISM, 6 radar. Croatian assignments may differ (HAKOM is authoritative). */
typedef struct {
    float lo, hi;
    const char *name;
    uint8_t kind;
} band_t;
static const band_t bands[] = {
    {1805, 1880, "B3 DL", 0},   {1880, 1900, "DECT", 3},    {1900, 1920, "B33", 2},
    {1920, 1980, "B1 UL", 1},   {1980, 2010, "MSS", 4},     {2010, 2025, "B34", 2},
    {2110, 2170, "B1 DL", 0},   {2170, 2200, "MSS", 4},     {2300, 2400, "B40", 2},
    {2400, 2483.5f, "ISM", 5},  {2483.5f, 2500, "MSS", 4},  {2500, 2570, "B7 UL", 1},
    {2570, 2620, "B38", 2},     {2620, 2690, "B7 DL", 0},   {2700, 2900, "RADAR", 6},
};
#define BAND_COUNT ((int)(sizeof(bands) / sizeof(bands[0])))
static const uint8_t band_rgb[7][3] = {
    {20, 70, 150},  /* downlink: blue */
    {0, 110, 100},  /* uplink: teal */
    {100, 40, 130}, /* TDD: purple */
    {170, 90, 0},   /* DECT: amber */
    {80, 80, 80},   /* satellite: grey */
    {30, 100, 30},  /* ISM: green */
    {140, 20, 20},  /* radar: red */
};

static const char *band_at(float mhz) {
    for (int i = 0; i < BAND_COUNT; i++)
        if (mhz >= bands[i].lo && mhz < bands[i].hi) return bands[i].name;
    return NULL;
}

static void draw_bands(void) {
    for (int i = 0; i < BAND_COUNT; i++) {
        const band_t *b = &bands[i];
        int x0 = freq_to_x(b->lo) + 1, x1 = freq_to_x(b->hi);
        if (x1 < 0 || x0 >= LCD_W) continue;
        if (x0 < 0) x0 = 0;
        if (x1 > LCD_W) x1 = LCD_W;
        if (x1 <= x0) continue;
        const uint8_t *c = band_rgb[b->kind];
        lcd_fill_rect(x0, CH_Y, x1 - x0, CH_H, lcd_rgb(c[0], c[1], c[2]));
        int tw = (int)strlen(b->name) * 6 - 1;
        if (tw + 2 <= x1 - x0) lcd_text((x0 + x1 - tw) / 2, CH_Y, b->name, lcd_rgb(255, 255, 255), lcd_rgb(255, 255, 255));
    }
}

static void draw_channels(const span_cfg_t *sc) {
    lcd_fill_rect(0, CH_Y, LCD_W, CH_H, 0);
    if (!wifi_marks) return;
    if (marks_mode == 2) draw_bands();
    const int slot = (int)(5.f * LCD_W / sc->span);
    const bool number_all = slot >= 14;
    char t[4];
    for (int ch = 1; ch <= 14; ch++) {
        float fc = channel_mhz(ch);
        int x0 = freq_to_x(fc - 2.5f) + 1, x1 = freq_to_x(fc + 2.5f);
        if (x1 <= x0) x1 = x0 + 1;
        if (x1 < 0 || x0 >= LCD_W) continue;
        int d1 = ch / 10, d2 = ch % 10;
        if (ch < 10) {
            lcd_fill_rect(x0, CH_Y, x1 - x0, CH_H, res_color(d2));
        } else {
            int xm = (x0 + x1) / 2;
            lcd_fill_rect(x0, CH_Y, xm - x0, CH_H, res_color(d1));
            lcd_fill_rect(xm, CH_Y, x1 - xm, CH_H, res_color(d2));
        }
        if (!number_all) continue;
        if (ch < 10) {
            t[0] = '0' + d2, t[1] = 0;
            lcd_text((x0 + x1) / 2 - 2, CH_Y, t, res_text(d2), res_text(d2));
        } else {
            int xm = (x0 + x1) / 2;
            t[0] = '0' + d1, t[1] = 0;
            lcd_text((x0 + xm) / 2 - 2, CH_Y, t, res_text(d1), res_text(d1));
            t[0] = '0' + d2;
            lcd_text((xm + x1) / 2 - 2, CH_Y, t, res_text(d2), res_text(d2));
        }
    }
    if (!number_all) {
        static const int main_ch[] = {1, 6, 11, 14};
        for (int i = 0; i < 4; i++) {
            int ch = main_ch[i];
            int xc = (freq_to_x(channel_mhz(ch) - 2.5f) + freq_to_x(channel_mhz(ch) + 2.5f)) / 2;
            snprintf(t, sizeof(t), "%d", ch);
            outlined(xc - (ch < 10 ? 2 : 5), CH_Y, t);
        }
    }
}

/* Accumulated spectrum in the lower pane: detections per column as bars (log
 * scale, colour by height), the mean power since reset as a yellow line (same
 * level window as the live trace), and the elapsed time, counts and rate. */
#define ACC_TXT_H 9
static void draw_accum(const uint16_t *pal) {
    const uint16_t white = lcd_rgb(255, 255, 255), grey = lcd_rgb(60, 60, 60), yellow = lcd_rgb(255, 220, 0);
    const int h = WF_H - ACC_TXT_H, base = WF_Y + WF_H - 1;
    lcd_fill_rect(0, WF_Y, LCD_W, WF_H, 0);
    lcd_fill_rect(0, WF_Y, LCD_W, 1, grey);

    uint32_t s = (millis() - acc_start_ms) / 1000, mx = 0;
    for (int x = 0; x < LCD_W; x++)
        if (acc_count[x] > mx) mx = acc_count[x];
    char t[32];
    if (s < 6000) snprintf(t, sizeof(t), "%02lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
    else snprintf(t, sizeof(t), "%luh%02lu", (unsigned long)(s / 3600), (unsigned long)(s / 60 % 60));
    lcd_text(0, WF_Y + 1, t, white, 0);
    snprintf(t, sizeof(t), "%lu", (unsigned long)acc_peaks);
    lcd_text(36, WF_Y + 1, t, lcd_rgb(0, 200, 255), 0);
    snprintf(t, sizeof(t), "%.1f/s", s ? (float)acc_peaks / s : 0.f);
    lcd_text(LCD_W - 6 * (int)strlen(t), WF_Y + 1, t, yellow, 0);

    /* log-scale grid: one dotted line per decade of counts */
    const float lmax = log10f(1.f + (mx > 9 ? mx : 9));
    for (int dec = 1; powf(10.f, dec) <= (mx > 9 ? mx : 9); dec++) {
        int y = base - (int)(log10f(1.f + powf(10.f, dec)) / lmax * (h - 1));
        for (int x = 0; x < LCD_W; x += 4) lcd_px(x, y, grey);
    }
    for (int x = 0; x < LCD_W; x++) {
        if (acc_count[x]) {
            int bh = 1 + (int)(log10f(1.f + acc_count[x]) / lmax * (h - 1));
            if (bh > h) bh = h;
            for (int y = 0; y < bh; y++) lcd_px(x, base - y, pal[64 + y * 191 / h]);
        }
        if (acc_frames) {
            float mdb = 10.f * log10f((float)(acc_pow[x] / acc_frames) + 1e-30f);
            int ly = level_index(mdb) * h / 256;
            lcd_px(x, base - (ly < h ? ly : h - 1), yellow);
        }
    }
}

static void draw(bool fresh_row) {
    const uint16_t *pal = palettes[palette_idx];
    const span_cfg_t *sc = &spans[span_idx];
    const uint16_t black = 0, white = lcd_rgb(255, 255, 255), grey = lcd_rgb(60, 60, 60),
                   yellow = lcd_rgb(255, 220, 0), red = lcd_rgb(255, 60, 60), cyan = lcd_rgb(0, 200, 255);

    if (fresh_row) {
        wf_head = (wf_head + WF_H - 1) % WF_H;
        for (int x = 0; x < LCD_W; x++) wf[wf_head][x] = (uint8_t)level_index(disp_db[x]);
    }

    /* header */
    char h[32];
    lcd_fill_rect(0, 0, LCD_W, HDR_H, black);
    snprintf(h, sizeof(h), "%dMHz", center_mhz);
    lcd_text(0, 0, h, white, black);
    lcd_text(44, 0, sc->name, cyan, black);
    if (gain_manual)
        snprintf(h, sizeof(h), "G%d", gain_code);
    else
        snprintf(h, sizeof(h), "AGC");
    lcd_text(70, 0, h, lcd_rgb(150, 255, 150), black);
    lcd_text(94, 0, peak_detector ? "PK" : "AV", yellow, black);
    bit_battery_draw(LCD_W - 13, 1);

    /* axis: 10 MHz ticks, 50 MHz long ticks, ISM band edges in red */
    lcd_fill_rect(0, AXIS_Y, LCD_W, AXIS_H, black);
    float start = center_mhz - sc->span / 2;
    int step = sc->span <= 20 ? 2 : 10;
    for (int f = ((int)start / step + 1) * step; f < start + sc->span; f += step) {
        int x = freq_to_x(f);
        int len = (f % 50 == 0) ? 3 : 1;
        lcd_fill_rect(x, AXIS_Y + AXIS_H - len, 1, len, grey);
    }
    lcd_fill_rect(freq_to_x(2400), AXIS_Y, 1, AXIS_H, red);
    lcd_fill_rect(freq_to_x(2483.5f), AXIS_Y, 1, AXIS_H, red);
    if (wifi_marks) { /* BLE advertising channels 37/38/39: 2 MHz wide, cyan */
        static const float adv[] = {2402, 2426, 2480};
        for (int i = 0; i < 3; i++) {
            int x0 = freq_to_x(adv[i] - 1), x1 = freq_to_x(adv[i] + 1);
            if (x1 <= x0) x1 = x0 + 1;
            lcd_fill_rect(x0, AXIS_Y, x1 - x0, AXIS_H, cyan);
        }
    }

    draw_channels(sc);

    /* spectrum trace */
    lcd_fill_rect(0, SPEC_Y, LCD_W, SPEC_H, black);
    if (gain_manual) {
        /* Lines at round "dB rel" values: displayed dB minus the gain above
         * GAIN_REF (1 dB/step), offset so gain 60 reads roughly as dBFS. They stay put on
         * the signal when the gain changes; the top one is labelled. */
        float rel_bottom = floor_db - 3 + ref_offset - (gain_code - GAIN_REF) - 100;
        int top_y = -1, top_v = 0;
        for (int v = (int)ceilf(rel_bottom / 10) * 10; v < rel_bottom + range_db; v += 10) {
            int y = SPEC_Y + SPEC_H - 1 - (int)((v - rel_bottom) * SPEC_H / range_db);
            if (y <= SPEC_Y || y >= SPEC_Y + SPEC_H - 1) continue;
            for (int x = 0; x < LCD_W; x += 4) lcd_px(x, y, grey);
            top_y = y, top_v = v;
        }
        if (top_y >= 0) {
            char lb[12];
            snprintf(lb, sizeof(lb), "%d", top_v);
            int ty = top_y + 1 + 8 <= SPEC_Y + SPEC_H ? top_y + 1 : top_y - 8;
            lcd_text(LCD_W - 6 * (int)strlen(lb), ty, lb, grey, grey);
        }
    } else {
        for (int d = 10; d < range_db; d += 10) {
            int y = SPEC_Y + SPEC_H - 1 - d * SPEC_H / range_db;
            for (int x = 0; x < LCD_W; x += 4) lcd_px(x, y, grey);
        }
    }
    for (int x = 0; x < LCD_W; x++) {
        int li = level_index(disp_db[x]);
        int hgt = li * SPEC_H / 256;
        for (int y = 0; y < hgt; y++) lcd_px(x, SPEC_Y + SPEC_H - 1 - y, pal[(y * 256 / SPEC_H + 64) > 255 ? 255 : (y * 256 / SPEC_H + 64)]);
        if (hgt > 0) lcd_px(x, SPEC_Y + SPEC_H - hgt, white);
        if (peak_hold) {
            if (fresh_row) hold_db[x] = fmaxf(disp_db[x], hold_db[x] - 0.4f);
            int ph = level_index(hold_db[x]) * SPEC_H / 256;
            if (ph > 0) lcd_px(x, SPEC_Y + SPEC_H - ph, red);
        }
    }

    /* click threshold: dashed cyan line */
    if (click_idx) {
        int th = level_index(click_threshold()) * SPEC_H / 256;
        if (th > 0 && th < SPEC_H)
            for (int x = 0; x < LCD_W; x += 3) lcd_px(x, SPEC_Y + SPEC_H - th, cyan);
    }

    if (accum_view) {
        draw_accum(pal);
    } else { /* waterfall (newest on top) */
        for (int r = 0; r < WF_H; r++) {
            const uint8_t *src = wf[(wf_head + r) % WF_H];
            uint16_t *dst = &lcd_fb[(WF_Y + r) * LCD_W];
            for (int x = 0; x < LCD_W; x++) dst[x] = pal[src[x]];
        }
    }

    if (toast[0] && millis() < toast_until) {
        int w = (int)strlen(toast) * 6 + 2;
        lcd_fill_rect(0, SPEC_Y, w, 9, black);
        lcd_text(1, SPEC_Y + 1, toast, white, black);
    }

    if (settings_open) {
        lcd_fill_rect(8, 17, 112, 110, black);
        lcd_fill_rect(8, 17, 112, 1, cyan);
        lcd_fill_rect(8, 126, 112, 1, cyan);
        lcd_text(12, 20, "SETTINGS", yellow, black);
        char line[96];
        const char *labels[SETTINGS_N];
        char v[SETTINGS_N][12];
        labels[S_GAIN] = "Gain";
        if (gain_manual) snprintf(v[S_GAIN], 12, "%d dB", gain_code);
        else snprintf(v[S_GAIN], 12, "AUTO");
        labels[S_RANGE] = "Range";
        snprintf(v[S_RANGE], 12, "%ddB", range_db);
        labels[S_COLORS] = "Colors";
        snprintf(v[S_COLORS], 12, "%s", palette_names[palette_idx]);
        labels[S_STRIP] = "Strip";
        snprintf(v[S_STRIP], 12, "%s", marks_names[marks_mode]);
        labels[S_HOLD] = "PeakHold";
        snprintf(v[S_HOLD], 12, "%s", peak_hold ? "on" : "off");
        labels[S_FLAT] = "Flatten";
        snprintf(v[S_FLAT], 12, "%s", flatten ? "on" : "off");
        labels[S_CLICK] = "Clicks";
        if (click_idx) snprintf(v[S_CLICK], 12, "+%ddB", click_levels[click_idx]);
        else snprintf(v[S_CLICK], 12, "off");
        labels[S_LOWER] = "Lower";
        snprintf(v[S_LOWER], 12, "%s", accum_view ? "Accum" : "Waterfal");
        labels[S_MODE] = "Mode";
        snprintf(v[S_MODE], 12, "%s", mode_names[mode_target]);
        for (int i = 0; i < SETTINGS_N; i++) {
            snprintf(line, sizeof(line), "%c%-8.8s %.11s", i == settings_sel ? '>' : ' ', labels[i], v[i]);
            lcd_text(12, 30 + i * 9, line, i == settings_sel ? white : grey, black);
        }
        const char *hint = settings_sel == S_MODE                                 ? "A start B close"
                           : settings_sel == S_LOWER || settings_sel == S_CLICK ? "A clear B close"
                                                                                : "A reset B close";
        lcd_text(12, 115, hint, lcd_rgb(150, 255, 150), black);
    }
    lcd_flush();
}

/* ------------------------------------------------------------------ input */
enum { B_UP, B_DOWN, B_LEFT, B_RIGHT, B_A, B_B, B_MENU, B_COUNT };
static const int btn_pins[B_COUNT] = {PIN_UP, PIN_DOWN, PIN_LEFT, PIN_RIGHT, PIN_A, PIN_B, PIN_MENU};
typedef struct {
    bool stable, raw, long_fired;
    uint32_t raw_since, pressed_at, next_repeat;
} btn_t;
static btn_t btns[B_COUNT];
static bool need_clear;

static void apply_gain(void) {
    unsigned mx = bit_radio_gain_max();
    if (gain_code > GAIN_MAX) gain_code = GAIN_MAX;
    if (gain_code < GAIN_MIN) gain_code = GAIN_MIN;
    if (gain_code > (int)mx) gain_code = mx;
    bit_radio_set_gain(gain_manual, (unsigned)gain_code);
}

/* ------------------------------------------------------------------ persistence */
/* Spectrum settings survive a power cycle in NVS ("bitui"/"spec"). Written
 * only after they have stayed unchanged for SETTINGS_SAVE_MS (flash wear). */
#define SETTINGS_VERSION 3 /* 2: manual gain default, range 36-78; 3: + clicks, lower pane */
#define SETTINGS_SAVE_MS 2000
typedef struct {
    uint8_t version, span_idx, palette_idx, marks_mode;
    uint8_t peak_detector, peak_hold, flatten, gain_manual;
    int16_t center_mhz, gain_code, range_db;
    float ref_offset;
    uint8_t click_idx, accum_view; /* version 3; a version 2 blob ends before these */
} saved_settings_t;
#define SETTINGS_V2_SIZE offsetof(saved_settings_t, click_idx)
static saved_settings_t settings_last; /* last value seen by settings_poll */
static uint32_t settings_changed_ms;
static bool settings_pending;

static void settings_capture(saved_settings_t *v) {
    memset(v, 0, sizeof(*v));
    v->version = SETTINGS_VERSION;
    v->span_idx = (uint8_t)span_idx;
    v->palette_idx = (uint8_t)palette_idx;
    v->marks_mode = (uint8_t)marks_mode;
    v->peak_detector = peak_detector;
    v->peak_hold = peak_hold;
    v->flatten = flatten;
    v->gain_manual = gain_manual;
    v->center_mhz = (int16_t)center_mhz;
    v->gain_code = (int16_t)gain_code;
    v->range_db = (int16_t)range_db;
    v->ref_offset = ref_offset;
    v->click_idx = (uint8_t)click_idx;
    v->accum_view = accum_view;
}

static void settings_load(void) {
    nvs_handle_t h;
    saved_settings_t v;
    memset(&v, 0, sizeof(v));
    size_t len = sizeof(v);
    if (nvs_open("bitui", NVS_READONLY, &h) != ESP_OK) return;
    esp_err_t e = nvs_get_blob(h, "spec", &v, &len);
    nvs_close(h);
    if (e != ESP_OK) return;
    if (!(v.version == SETTINGS_VERSION && len == sizeof(v)) && !(v.version == 2 && len == SETTINGS_V2_SIZE)) return;
    if (v.span_idx < SPAN_COUNT) span_idx = v.span_idx;
    if (v.palette_idx < sizeof(palettes) / sizeof(palettes[0])) palette_idx = v.palette_idx;
    if (v.marks_mode <= 2) marks_mode = v.marks_mode;
    peak_detector = v.peak_detector;
    peak_hold = v.peak_hold;
    flatten = v.flatten;
    gain_manual = v.gain_manual;
    if (v.center_mhz >= FREQ_MIN && v.center_mhz <= FREQ_MAX) center_mhz = v.center_mhz;
    if (v.gain_code >= GAIN_MIN && v.gain_code <= GAIN_MAX) gain_code = v.gain_code;
    if (v.range_db >= 10 && v.range_db <= 120) range_db = v.range_db;
    if (v.ref_offset > -100 && v.ref_offset < 100) ref_offset = v.ref_offset;
    if (v.click_idx < CLICK_LEVELS) click_idx = v.click_idx;
    accum_view = v.accum_view;
    printf("settings: restored\n");
}

/* Call every loop: saves once the settings have been stable for a while. */
static void settings_poll(void) {
    saved_settings_t now;
    settings_capture(&now);
    if (memcmp(&now, &settings_last, sizeof(now))) {
        settings_last = now; /* changed: restart the quiet period */
        settings_changed_ms = millis();
        settings_pending = true;
        return;
    }
    if (!settings_pending || millis() - settings_changed_ms < SETTINGS_SAVE_MS) return;
    settings_pending = false;
    nvs_handle_t h;
    if (nvs_open("bitui", NVS_READWRITE, &h) != ESP_OK) return;
    if (nvs_set_blob(h, "spec", &now, sizeof(now)) == ESP_OK) nvs_commit(h);
    nvs_close(h);
    printf("settings: saved\n");
}

static void tune_by(int dir) {
    const span_cfg_t *sc = &spans[span_idx];
    int stepm = (int)(sc->span / 8);
    if (stepm < 1) stepm = 1;
    center_mhz += dir * stepm;
    int lo = FREQ_MIN + (int)sc->span / 2, hi = FREQ_MAX - (int)sc->span / 2;
    if (center_mhz < lo) center_mhz = lo;
    if (center_mhz > hi) center_mhz = hi;
}

static void action(int b, bool repeat) {
    if (settings_open) {
        int d = b == B_RIGHT ? 1 : b == B_LEFT ? -1 : 0;
        switch (b) {
            case B_UP: settings_sel = (settings_sel + SETTINGS_N - 1) % SETTINGS_N; break;
            case B_DOWN: settings_sel = (settings_sel + 1) % SETTINGS_N; break;
            case B_LEFT:
            case B_RIGHT:
                if (settings_sel == S_GAIN) {
                    if (!gain_manual && d > 0) gain_manual = true, gain_code = GAIN_DEFAULT;
                    else if (gain_manual && d < 0 && gain_code <= GAIN_MIN) gain_manual = false;
                    else if (gain_manual) gain_code += d * 2;
                    apply_gain();
                } else if (settings_sel == S_RANGE) {
                    range_db += d * 5;
                    if (range_db < 15) range_db = 15;
                    if (range_db > 90) range_db = 90;
                } else if (settings_sel == S_COLORS && !repeat) {
                    palette_idx = (palette_idx + 3 + d) % 3;
                } else if (settings_sel == S_STRIP && !repeat) {
                    marks_mode = (marks_mode + 3 + d) % 3;
                } else if (settings_sel == S_HOLD && !repeat) {
                    peak_hold = !peak_hold;
                } else if (settings_sel == S_FLAT && !repeat) {
                    flatten = !flatten;
                    accum_reset();
                } else if (settings_sel == S_CLICK && !repeat) {
                    click_idx += d;
                    if (click_idx < 0) click_idx = 0;
                    if (click_idx >= CLICK_LEVELS) click_idx = CLICK_LEVELS - 1;
                } else if (settings_sel == S_LOWER && !repeat) {
                    accum_view = !accum_view;
                } else if (settings_sel == S_MODE && !repeat) {
                    mode_target = (mode_target + MODE_TARGETS + d) % MODE_TARGETS;
                }
                break;
            case B_A:
                if (!repeat && settings_sel == S_MODE) {
                    bit_set_boot_mode(mode_ids[mode_target]);
                } else if (!repeat && (settings_sel == S_LOWER || settings_sel == S_CLICK)) {
                    accum_reset();
                    show_toast("accum cleared");
                } else if (!repeat) {
                    center_mhz = 2442;
                    span_idx = 2;
                    bit_radio_set_bandwidth(spans[span_idx].bw);
                    ref_offset = 0;
                    range_db = 40;
                    gain_manual = true;
                    gain_code = GAIN_DEFAULT;
                    apply_gain();
                    need_clear = true;
                    show_toast("reset");
                }
                break;
            case B_B:
                if (!repeat) settings_open = false;
                break;
        }
        return;
    }
    char t[24];
    switch (b) {
        case B_LEFT:
        case B_RIGHT:
            tune_by(b == B_RIGHT ? 1 : -1);
            {
                const char *bn = band_at((float)center_mhz);
                snprintf(t, sizeof(t), "%d MHz %s", center_mhz, bn ? bn : "");
            }
            show_toast(t);
            break;
        case B_UP:
            ref_offset -= 2;
            snprintf(t, sizeof(t), "level %+.0f dB", -ref_offset);
            show_toast(t);
            break;
        case B_DOWN:
            ref_offset += 2;
            snprintf(t, sizeof(t), "level %+.0f dB", -ref_offset);
            show_toast(t);
            break;
        case B_A:
        case B_B: {
            int ni = span_idx + (b == B_A ? -1 : 1);
            if (ni < 0 || ni >= SPAN_COUNT) break;
            span_idx = ni;
            tune_by(0); /* re-clamp */
            bit_radio_set_bandwidth(spans[span_idx].bw);
            need_clear = true;
            snprintf(t, sizeof(t), "span %s", spans[span_idx].name);
            show_toast(t);
            break;
        }
    }
}

static void scan_buttons(void) {
    uint32_t now = millis();
    for (int i = 0; i < B_COUNT; i++) {
        btn_t *s = &btns[i];
        bool raw = gpio_get_level(btn_pins[i]) == 0;
        if (raw != s->raw) {
            s->raw = raw;
            s->raw_since = now;
        }
        if (s->raw != s->stable && now - s->raw_since >= 15) {
            s->stable = s->raw;
            if (s->stable) {
                s->pressed_at = now;
                s->long_fired = false;
                s->next_repeat = now + 350;
                if (i != B_MENU) action(i, false);
            } else if (i == B_MENU && !s->long_fired) {
                if (settings_open) {
                    settings_open = false;
                } else {
                    peak_detector = !peak_detector;
                    show_toast(peak_detector ? "peak detector" : "average detector");
                }
            }
        }
        if (!s->stable) continue;
        if (i == B_MENU) {
            if (!s->long_fired && now - s->pressed_at >= 700) {
                s->long_fired = true;
                settings_open = !settings_open;
            }
            continue;
        }
        if (now >= s->next_repeat) {
            action(i, true);
            s->next_repeat = now + 120;
        }
    }
}

/* ------------------------------------------------------------------ serial
 * Test hooks over USB: l r u d a b = buttons, m = Menu tap, M = Menu hold,
 * f<MHz><newline> = tune, s = print the current row as text, k = next click
 * level, x = toggle the lower pane, X = clear the accumulation, c = counts. */
static void dump_row(void) {
    static const char lv[] = " .:-=+*#%@";
    char line[LCD_W / 2 + 1];
    for (int i = 0; i < LCD_W / 2; i++) {
        float v = fmaxf(disp_db[2 * i], disp_db[2 * i + 1]) - (floor_db - 3 + ref_offset);
        if (flatten) {
            float bm = 0;
            for (int x = 0; x < LCD_W; x++) bm += disp_db[x];
            v = fmaxf(disp_db[2 * i], disp_db[2 * i + 1]) - bm / LCD_W;
        }
        int k = (int)(v / 3);
        line[i] = lv[k < 0 ? 0 : k > 9 ? 9 : k];
    }
    line[LCD_W / 2] = 0;
    float mn = 1e9, mx = -1e9;
    for (int x = 0; x < LCD_W; x++) mn = fminf(mn, row_db[x]), mx = fmaxf(mx, row_db[x]);
    printf("ROW %d %s |%s| raw %.1f..%.1f\n", center_mhz, spans[span_idx].name, line, mn, mx);
}

static void serial_poll(void) {
    static char num[8];
    static int nlen = -1;
    uint8_t c;
    while (usb_serial_jtag_read_bytes(&c, 1, 0) == 1) {
        if (nlen >= 0) {
            if (c >= '0' && c <= '9' && nlen < 6) {
                num[nlen++] = c;
                continue;
            }
            num[nlen] = 0;
            int f = atoi(num);
            nlen = -1;
            if (f >= FREQ_MIN && f <= FREQ_MAX) {
                center_mhz = f;
                tune_by(0);
            }
            continue;
        }
        switch (c) {
            case 'l': action(B_LEFT, false); break;
            case 'r': action(B_RIGHT, false); break;
            case 'u': action(B_UP, false); break;
            case 'd': action(B_DOWN, false); break;
            case 'a': action(B_A, false); break;
            case 'b': action(B_B, false); break;
            case 'm':
                if (settings_open) settings_open = false;
                else peak_detector = !peak_detector;
                break;
            case 'M': settings_open = !settings_open; break;
            case 's': dump_row(); break;
            case 'k':
                click_idx = (click_idx + 1) % CLICK_LEVELS;
                printf("CLICKS %d dB\n", click_levels[click_idx]);
                break;
            case 'x': accum_view = !accum_view; break;
            case 'X': accum_reset(); break;
            case 'c':
                printf("ACC %lu s frames %lu peaks %lu clicks %lu thr %.1f dB\n",
                       (unsigned long)((millis() - acc_start_ms) / 1000), (unsigned long)acc_frames,
                       (unsigned long)acc_peaks, (unsigned long)click_total, click_threshold() - disp_med);
                break;
            case 'S': bit_set_boot_mode(BIT_MODE_SNIFFER); break;
            case 'B': bit_set_boot_mode(BIT_MODE_BLE); break;
            case 'C': bit_set_boot_mode(BIT_MODE_CAMRX); break;
            case 'H': bit_set_boot_mode(BIT_MODE_HOST); break;
            case 'I': printf("MODE spectrum\n"); break;
            case 'F':
                fasttune_mhz = fasttune_mhz ? 0 : FASTTUNE_MHZ;
                bit_radio_set_fasttune(fasttune_mhz);
                printf("FASTTUNE %u\n", fasttune_mhz);
                break;
            case 'v': printf("BATT %.0f mV %d%% %s\n", bit_battery_mv(), bit_battery_percent(), bit_battery_charging() ? "charging" : "discharging"); break;
            case 'f': nlen = 0; break;
        }
    }
}

/* ------------------------------------------------------------------ main */
/* Boot mode lives in RTC memory, which keeps its contents across esp_restart. */
#define MODE_MAGIC 0xB17B17u
static RTC_NOINIT_ATTR uint32_t rtc_mode_magic, rtc_mode;

bit_mode_t bit_boot_mode(void) {
    if (rtc_mode_magic != MODE_MAGIC) return BIT_MODE_SPECTRUM;
    return rtc_mode <= BIT_MODE_HOST ? (bit_mode_t)rtc_mode : BIT_MODE_SPECTRUM;
}

void bit_set_boot_mode(bit_mode_t mode) {
    rtc_mode = mode;
    rtc_mode_magic = MODE_MAGIC;
    lcd_fill_rect(0, 56, LCD_W, 16, 0);
    lcd_text(4, 60,
             mode == BIT_MODE_SNIFFER ? "-> Wi-Fi sniffer"
             : mode == BIT_MODE_BLE   ? "-> BLE scanner"
             : mode == BIT_MODE_CAMRX ? "-> camera RX"
             : mode == BIT_MODE_HOST  ? "-> ESP-SDR host"
                                      : "-> spectrum",
             lcd_rgb(255, 220, 0), 0);
    lcd_flush();
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

void bit_lcd_on(void) {
    lcd_init();
    gpio_set_level(PIN_BL, 0);
}

/* ---------------------------------------------------------------- host mode UI
 * Runs beside burst_serial_serve(): shows what the host is doing; Menu hold
 * reboots to spectrum mode. No USB driver and no printf in this mode. */
static char host_last[40];
static volatile uint32_t host_cmds, host_last_ms;

void bit_host_note(const char *line) {
    snprintf(host_last, sizeof(host_last), "%s", line);
    host_cmds++;
    host_last_ms = millis();
}

static void host_ui_task(void *arg) {
    gpio_config_t in = {.pin_bit_mask = 1ULL << 21, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);
    uint32_t menu_since = 0;
    const uint16_t white = lcd_rgb(255, 255, 255), grey = lcd_rgb(110, 110, 110), cyan = lcd_rgb(0, 200, 255),
                   yellow = lcd_rgb(255, 220, 0), green = lcd_rgb(120, 255, 120);
    for (;;) {
        uint32_t now = millis();
        if (gpio_get_level(21) == 0) {
            if (!menu_since) menu_since = now;
            if (now - menu_since > 700) bit_set_boot_mode(BIT_MODE_SPECTRUM);
        } else {
            menu_since = 0;
        }
        unsigned mhz, gain;
        bool manual;
        int filter;
        bit_host_get_status(&mhz, &gain, &manual, &filter);
        char t[40];
        memset(lcd_fb, 0, sizeof(lcd_fb));
        lcd_text(4, 4, "ESP-SDR HOST MODE", yellow, 0);
        lcd_fill_rect(0, 14, LCD_W, 1, grey);
        snprintf(t, sizeof(t), "LO   %u MHz", mhz);
        lcd_text(4, 20, t, white, 0);
        snprintf(t, sizeof(t), "gain %s %u", manual ? "manual" : "AGC", gain);
        lcd_text(4, 30, t, white, 0);
        snprintf(t, sizeof(t), "LPF  %s", filter < 0 ? "PHY default" : filter == 0 ? "widest" : "set");
        lcd_text(4, 40, t, white, 0);
        snprintf(t, sizeof(t), "cmds %lu", (unsigned long)host_cmds);
        lcd_text(4, 54, t, cyan, 0);
        bool active = host_cmds && now - host_last_ms < 3000;
        snprintf(t, sizeof(t), "%.20s", host_cmds ? host_last : "waiting for host");
        lcd_text(4, 64, t, active ? green : grey, 0);
        lcd_text(4, 84, "burst capture only", grey, 0);
        lcd_text(4, 94, "(no RING/SPEC/IQS)", grey, 0);
        lcd_text(4, 112, "hold MENU: exit", grey, 0);
        lcd_flush();
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void bit_host_ui_start(void) {
    xTaskCreate(host_ui_task, "hostui", 4096, NULL, 1, NULL);
}

void bit_ui_common_init(void) {
    usb_serial_jtag_driver_config_t ucfg = {.tx_buffer_size = 8192, .rx_buffer_size = 256};
    usb_serial_jtag_driver_install(&ucfg);
    usb_serial_jtag_vfs_use_driver();
    lcd_init();
    gpio_set_level(PIN_BL, 0);
}

void bit_ui_early_init(void) {
    gpio_config_t out = {.pin_bit_mask = (1ULL << PIN_BL) | (1ULL << PIN_BUZZ) | (1ULL << PIN_VREF),
                         .mode = GPIO_MODE_OUTPUT};
    gpio_config(&out);
    gpio_set_level(PIN_BL, 1); /* off until the panel is initialised */
    gpio_set_level(PIN_BUZZ, 0);
    gpio_set_level(PIN_VREF, 0);
}

void bit_ui_run(void) {
    settings_load();
    settings_capture(&settings_last);
    bit_radio_set_bandwidth(spans[span_idx].bw);
    bit_radio_set_fasttune(fasttune_mhz);
    apply_gain();
    /* configure buttons after the SPI bus (GPIO13 is a default SPI pin) */
    uint64_t mask = 0;
    for (int i = 0; i < B_COUNT; i++) mask |= 1ULL << btn_pins[i];
    gpio_config_t in = {.pin_bit_mask = mask, .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&in);
    fft_init();
    build_palettes();
    wf_clear();
    bit_battery_init();
    click_init();
    accum_reset();
    show_toast("Bit spectrum");
    printf("bit-spectrum: gain max %u\n", bit_radio_gain_max());

    uint32_t last_log = 0;
    unsigned frames = 0, fails = 0;
    for (;;) {
        scan_buttons();
        serial_poll();
        bit_battery_sample();
        settings_poll();
        if (need_clear) {
            need_clear = false;
            wf_clear();
            floor_db = -1000;
            base_frames = 0;
            accum_reset();
        }
        uint32_t t0 = millis();
        bool ok = measure_frame();
        uint32_t t1 = millis();
        if (ok) {
            frames++;
            /* skip the baseline's settling frames: everything stands out then */
            int peaks = base_frames > 20 ? detect_and_accumulate() : 0;
            static uint32_t last_t0;
            if (click_idx && peaks) click_add(peaks, (t0 - last_t0) * 1000u);
            last_t0 = t0;
        } else {
            fails++;
        }
        draw(ok);
        if (t1 - last_log > 2000) {
            last_log = t1;
            printf("prof tune %lu cap %lu mean %lu fft %lu us\n", (unsigned long)prof_us[0],
                   (unsigned long)prof_us[1], (unsigned long)prof_us[2], (unsigned long)prof_us[3]);
            printf("span %s centre %d: measure %lu ms, frame %lu ms, frames %u fails %u floor %.1f dB\n",
                   spans[span_idx].name, center_mhz, (unsigned long)(t1 - t0), (unsigned long)(millis() - t0),
                   frames, fails, floor_db);
        }
        vTaskDelay(1);
    }
}
