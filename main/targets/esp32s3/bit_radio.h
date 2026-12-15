/* Interface between the ESP-SDR S3 receiver and the CircuitMess Bit UI. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define BIT_IQ_MAX 16380u

/* divider: 0 = 80 MS/s, 1 = 40 MS/s, 6 = 16 MS/s. Samples stay in the dump
 * buffer (bit_radio_samples) until the next capture: bits 0-9 I, 10-19 Q,
 * both signed 10-bit. Raw S3 orientation is mirrored (RF = LO - f). */
bool bit_radio_capture(unsigned n, unsigned divider);
const uint32_t *bit_radio_samples(void);
void bit_radio_tune(unsigned mhz);
/* reuse the RX calibration within this many MHz of where it was made (0 = off) */
void bit_radio_set_fasttune(unsigned mhz);
void bit_radio_set_gain(bool manual, unsigned code);
unsigned bit_radio_gain_max(void);
/* analog RX low-pass: MHz (0 = widest, ~69 MHz on S3), -1 = PHY default */
void bit_radio_set_bandwidth(int mhz);

typedef enum {
    BIT_MODE_SPECTRUM = 0,
    BIT_MODE_SNIFFER = 1,
    BIT_MODE_BLE = 2,
    BIT_MODE_CAMRX = 3,
    BIT_MODE_HOST = 4, /* ESP-SDR host protocol over USB (burst commands only) */
} bit_mode_t;
bit_mode_t bit_boot_mode(void);           /* survives esp_restart via RTC memory */
void bit_set_boot_mode(bit_mode_t mode);  /* stores the mode and reboots */
void bit_ui_common_init(void);            /* USB serial driver, LCD, backlight */
void bit_lcd_on(void);                    /* LCD + backlight only (host mode: no USB driver) */
void bit_host_ui_start(void);             /* host-mode status screen + Menu-hold exit */
void bit_host_note(const char *line);     /* last host command, for the status screen */
void bit_host_get_status(unsigned *mhz, unsigned *gain, bool *manual, int *filter); /* receiver.c */
void bit_sniffer_run(void);
void bit_ble_run(void);
void bit_camrx_run(void);

void bit_ui_early_init(void);
void bit_ui_run(void);
