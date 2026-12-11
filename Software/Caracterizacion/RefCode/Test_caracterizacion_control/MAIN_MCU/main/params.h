// params.h
// Parametros en tiempo de ejecucion del MAIN (base, hombro y codo). Arrancan con los valores de
// main_config.h, se pisan con lo guardado en NVS (si hay) y se cambian con R1_CMD_PARAM.
// Lectura sin lock: cada valor es un float de 32 bits (escritura atomica en Xtensa).

#ifndef PARAMS_H
#define PARAMS_H

#include "esp_err.h"
#include "r1_protocol.h"

// Carga los valores por defecto y despues los de NVS. Inicializa NVS si hace falta
esp_err_t prm_init(void);

float prm_get(r1_joint_t j, r1_param_t p);

// Valida rango y aplica. R1_RES_BAD_ARG si la junta o el parametro no corresponden al MAIN
r1_result_t prm_set(r1_joint_t j, r1_param_t p, float v);

// Guarda todo en NVS
esp_err_t prm_save(void);

#endif
