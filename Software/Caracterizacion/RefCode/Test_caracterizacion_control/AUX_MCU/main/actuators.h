// actuators.h
// Herramienta (motor DC sin encoder) y bomba de vacio: los dos en un L298N, solo encendido/apagado
// a un % de PWM fijo (configurable en aux_config.h; la pagina de prueba lo puede cambiar en caliente).

#ifndef ACTUATORS_H
#define ACTUATORS_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
  ACT_TOOL = 0,
  ACT_PUMP,
  ACT_COUNT,
} act_id_t;

typedef struct {
  bool on;
  uint32_t pct;   // % de PWM cuando esta encendido
  int dir;        // 1 = primer pin del canal (IN1/IN3) con PWM, 0 = segundo (IN2/IN4)
} act_status_t;

// Deja los pines en bajo, configura el PWM y arranca con todo apagado
esp_err_t actuators_init(void);

void act_set_on(act_id_t id, bool on);
void act_set_pct(act_id_t id, uint32_t pct);   // Se limita a [ACT_PCT_MIN, ACT_PCT_MAX]
void act_set_dir(act_id_t id, int dir);
void act_get(act_id_t id, act_status_t *st);
void act_stop_all(void);

#endif
