// fc_inputs.h
// Lectura con antirrebote de los finales de carrera (solo para mostrar el estado).
// El corte del carrito no pasa por aca: lo hace la ISR del DRV8825 leyendo el pin directo.

#ifndef FC_INPUTS_H
#define FC_INPUTS_H

#include <stdbool.h>

#include "driver/gpio.h"
#include "esp_err.h"

typedef enum {
  FC_CART_1 = 0,   // Extremo x = 0
  FC_CART_2,       // Extremo x = maximo
  FC_VENTOSA,
  FC_COUNT,
} fc_id_t;

// Configura los pines como entrada y arranca la lectura periodica
esp_err_t limits_init(void);

// true = presionado (estado con antirrebote)
bool limits_get(fc_id_t id);

gpio_num_t limits_pin(fc_id_t id);

#endif
