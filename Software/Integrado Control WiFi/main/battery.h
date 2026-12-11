/**
 * @file battery.h
 * @brief Battery voltage of the power board (motors) and the control board, on ADC1.
 *
 * Pins, divider ratio, trim and the empty/full voltages are in app_config.h (section 3c).
 * A background task samples both channels; battery_get() returns the latest filtered values.
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool  ok;           /* channel configured and at least one reading taken */
    bool  present;      /* ok and volt >= BAT_PRESENT_MIN_V (battery connected) */
    float volt;         /* battery voltage (V), filtered */
    float pct;          /* 0..100, linear between V_EMPTY and V_FULL */
    int   adc_mv;       /* last averaged voltage at the ADC pin (mV), for calibration */
} battery_reading_t;

typedef struct {
    battery_reading_t motors;   /* power board */
    battery_reading_t ctrl;     /* control board */
} battery_state_t;

/** Configure ADC1, both channels and their calibration, and start the sampling task. */
esp_err_t battery_init(void);

/** Latest readings. Safe from any task. */
void battery_get(battery_state_t *out);

#ifdef __cplusplus
}
#endif
