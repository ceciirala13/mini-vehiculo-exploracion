// encoder.h
// Lectura de encoder incremental en cuadratura (x4) con el periferico PCNT de ESP-IDF.
// La conversion a grados la hace la aplicacion con las cuentas por vuelta de cada motor

#ifndef ENCODER_H
#define ENCODER_H

#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_err.h"

typedef struct {
  gpio_num_t pin_a;          // Canal A
  gpio_num_t pin_b;          // Canal B
  pcnt_unit_handle_t unit;   // Interno, lo completa encoder_init
} encoder_t;

// Configura la unidad PCNT en cuadratura x4 y arranca el conteo en 0
esp_err_t encoder_init(encoder_t *e);

// Fija la posicion actual como 0
esp_err_t encoder_reset(encoder_t *e);

// Cuentas acumuladas con signo
int encoder_get_count(encoder_t *e);

#endif
