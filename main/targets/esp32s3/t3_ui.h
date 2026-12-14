/* LilyGO T3-S3 front panel for the stock ESP-SDR firmware (T3_UI build). */
#pragma once
#include <stdbool.h>

void t3_ui_start(void);                   /* OLED, button, LED, battery; starts the UI task */
void t3_ui_note(const char *line);        /* every host command line */
void t3_ui_streaming(const char *what, unsigned duration_ms); /* before an interrupt-masked ring run;
                                                                draws only for long/open-ended runs */
void t3_ui_get_status(unsigned *mhz, unsigned *gain, bool *manual, int *filter); /* receiver.c */
