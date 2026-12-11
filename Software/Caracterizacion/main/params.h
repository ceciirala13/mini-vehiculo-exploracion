/**
 * @file params.h
 * @brief Parametros en tiempo de ejecucion del motor bajo prueba. Arrancan con los DEF_* de
 *        app_config.h, se pisan con lo guardado en NVS (si hay) y se cambian con PARAM.
 *        Lectura sin lock: cada valor es un float de 32 bits (escritura atomica).
 */

#pragma once

#include <stdbool.h>

#include "esp_err.h"

typedef enum {
  P_CPR = 0,
  P_GEAR,
  P_ENC_SIGN,
  P_MOTOR_SIGN,
  P_KP,
  P_KI,
  P_KD,
  P_U_MAX,
  P_DEADBAND,
  P_TOL,
  P_VMAX,
  P_ACCEL,
  P_TEST_UCAP,
  P_SLEW,
  P_SETTLE_MS,
  P_STALL_U,
  P_KFF_V,
  P_KFF_A,
  P_VKP,
  P_VKI,
  P_VACC,
  P_VEL_N,
  P_COUNT,
} param_t;

esp_err_t prm_init(void);
float prm_get(param_t p);
const char *prm_name(param_t p);
bool prm_by_name(const char *name, param_t *out);   // Sin distinguir mayusculas

// Valida el rango y aplica. false si esta fuera de rango
bool prm_set(param_t p, float v);

esp_err_t prm_save(void);
