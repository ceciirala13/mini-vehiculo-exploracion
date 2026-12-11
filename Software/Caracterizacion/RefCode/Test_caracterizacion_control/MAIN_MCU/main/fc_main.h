// fc_main.h
// Finales de carrera de base, hombro y codo: SOLO LECTURA (con antirrebote). No detienen ningun motor.

#ifndef FC_MAIN_H
#define FC_MAIN_H

#include <stdint.h>

#include "esp_err.h"

esp_err_t fc_main_init(void);

// Bits R1_FC_MAIN_* (1 = presionado)
uint8_t fc_main_mask(void);

#endif
