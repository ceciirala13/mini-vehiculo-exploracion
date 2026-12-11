/**
 * @file motor_drv.h
 * @brief Un DRV8873H (modo PWM) por MCPWM: el motor bajo prueba. El otro puente queda deshabilitado.
 *
 *   u > 0: PWM en IN1, IN2 bajo      u < 0: PWM en IN2, IN1 bajo
 *   freno: IN1 = IN2 = 1 (lado bajo)  rueda libre: IN1 = IN2 = 0 (Hi-Z)
 */

#pragma once

#include "esp_err.h"

esp_err_t motor_drv_init(void);

/* % con signo (-100..100). 0 = rueda libre */
void motor_drv_set_pct(float pct);

/* Freno activo (ambas entradas en alto) */
void motor_drv_brake(void);
