// dc_joints.h
// Base y hombro: DRV8874 + encoder, manejados por una tarea de control propia (core 1, Tm = 8 ms).
// Cada junta esta en un modo (r1_dc_mode_t):
//   IDLE  frenada
//   OPEN  % de PWM fijo (con limite de variacion SLEW). El encoder solo frena en el limite por software
//   TEST  prueba de caracterizacion (r1_test_t) con las muestras guardadas en RAM
//   POS   PID de posicion con perfil de referencia (VMAX, ACCEL), zona muerta y gravedad
// Todas las funciones son thread-safe (mutex interno). Los eventos que genera la tarea de control
// se sacan con dc_pop_event (los informa link_main).

#ifndef DC_JOINTS_H
#define DC_JOINTS_H

#include <stdbool.h>

#include "esp_err.h"
#include "r1_protocol.h"

typedef enum {
  DC_BASE = 0,
  DC_SHOULDER,
  DC_COUNT,
} dc_id_t;

esp_err_t dc_init(void);

// Lazo abierto: % con signo; 0 = freno. R1_RES_BUSY si hay una prueba en curso
r1_result_t dc_set_duty(dc_id_t id, float pct, bool referenced);

// PID: posicion absoluta (requiere cero) o relativa [grados de junta]. Se recorta a los limites
r1_result_t dc_move(dc_id_t id, float deg, bool relative, bool referenced);

void dc_stop_all(void);                // Corta pruebas y frena ambas juntas
void dc_link_lost(void);               // Corta pruebas; PID: sostiene (HOLD_LINK) o frena; OPEN: frena
void dc_zero(void);                    // Frena todo y el angulo actual de ambas pasa a ser 0
void dc_set_limits(dc_id_t id, float min_deg, float max_deg);
void dc_params_changed(dc_id_t id, r1_param_t p);   // Llamar despues de prm_set

// Pruebas
r1_result_t dc_test_start(dc_id_t id, r1_test_t type, float a, float b, float c, float d,
                          bool referenced);
void dc_test_abort(r1_test_reason_t why);
r1_result_t dc_mark(void);
bool dc_test_running(void);
r1_result_t dc_test_chunk(uint16_t idx, r1_test_chunk_t *out);

// Completa los campos de base/hombro y de la prueba del estado
void dc_fill_status(r1_main_status_t *s);

// Eventos generados por la tarea de control (fin de prueba, PID listo / cortado, limite)
bool dc_pop_event(r1_main_event_t *ev);

dc_id_t dc_of_joint(r1_joint_t j, bool *ok);

#endif
