// elbow.h
// Codo: NEMA + DRV8825 en lazo abierto (posicion = pasos contados). El FC solo corta el SEEK.
// No es thread-safe: lo llama link_main con su mutex tomado.

#ifndef ELBOW_H
#define ELBOW_H

#include <stdbool.h>

#include "esp_err.h"
#include "r1_protocol.h"

esp_err_t elbow_init(void);

// Requiere cero (R1_RES_NO_REF). Con cero, el objetivo se recorta a los limites (R1_RES_CLIPPED)
r1_result_t elbow_move_abs(float deg, bool referenced);
r1_result_t elbow_move_rel(float ddeg, bool referenced);
// Giro continuo con signo [grados/s] hasta elbow_run(0) / elbow_stop. Con cero se detiene en el
// limite por software (R1_RES_LIMIT si ya esta ahi)
r1_result_t elbow_run(float dps, bool referenced);
void elbow_stop(void);
r1_result_t elbow_set_speed(float dps);
void elbow_zero(void);
void elbow_set_limits(float min_deg, float max_deg);

float elbow_angle(void);
float elbow_target(void);
bool elbow_moving(void);

// true una sola vez cuando termina un movimiento. *was_run = true si era un giro continuo
// (entonces termino por llegar al limite)
bool elbow_finished(bool *was_run);

// Pasos desde el cero
int32_t elbow_steps(void);

// Gira a dps (con signo) hasta que se presione el FC del codo o hasta max_deg (0 = 360).
// El fin lo detecta elbow_seek_poll (llamar periodicamente con el estado del FC):
// 1 = encontro el FC (elbow_seek_steps), -1 = no lo encontro, 0 = sigue / no hay SEEK
r1_result_t elbow_seek(float dps, float max_deg);
int elbow_seek_poll(bool fc_pressed);
int32_t elbow_seek_steps(void);

#endif
