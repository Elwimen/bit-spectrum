/* CircuitMess Bit rev 3 battery gauge (GPIO3, ADC1) and header icon. */
#pragma once
#include <stdbool.h>
#include "bit_lcd.h"

void bit_battery_init(void);     /* ADC setup + ~0.4 s reference calibration */
void bit_battery_sample(void);   /* call often; samples at most every 100 ms */
float bit_battery_mv(void);      /* filtered cell voltage, mV (0 = no reading) */
int bit_battery_percent(void);   /* 0-100, -1 = no reading */
bool bit_battery_charging(void);
void bit_battery_draw(int x, int y); /* 13x6 icon: 10 fill px, 1 px = 10 % */
