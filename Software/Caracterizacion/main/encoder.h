/**
 * @file encoder.h
 * @brief Encoder en cuadratura (x4) del motor bajo prueba, contado por el PCNT.
 *        Cuentas crudas (sin ENC_SIGN); la conversion a grados la hace motor_test.c.
 */

#pragma once

#include <stdint.h>

#include "esp_err.h"

esp_err_t encoder_init(void);
void encoder_reset(void);
int32_t encoder_get_count(void);
