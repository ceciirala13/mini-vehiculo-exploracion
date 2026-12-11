/**
 * @file motor_test.h
 * @brief Caracterizacion y control del motor bajo prueba. Tarea de control propia (core 1, Tm = CTRL_PERIOD_MS).
 *
 * Modos:
 *   IDLE  frenado
 *   TEST  prueba en curso, con las muestras guardadas en RAM
 *   POS   PID de posicion sosteniendo el objetivo (queda asi al terminar un PID_STEP; STOP lo frena)
 *   VEL   control de velocidad continuo (orden VEL <grados/s>; VEL 0 o STOP lo frenan)
 *
 * Control de velocidad: u = KFF_V * vref + DEADBAND * sign(vref) + PI(vref - w), con w la velocidad medida
 * en VEL_N periodos y vref la referencia, que sigue al objetivo con la rampa VACC (0 = escalon).
 *
 * Pruebas (argumentos a b c d; 0 = valor por defecto):
 *   STEP      u con signo [%] (TEST_UCAP/2) | duracion [ms] (1000) | recorrido max [grados] (3600) |
 *             0 freno / 1 rueda libre despues
 *   RAMP      u max [%] (TEST_UCAP) | ms por cada 1 % (100) | recorrido max [grados] (360000)
 *             Escalera 0 -> +u -> 0 -> -u -> 0 de a 1 %: zona muerta en ambos sentidos
 *   CPR       u con signo [%] (20) | tiempo max [s] (60) | recorrido max [grados] (36000) |
 *             marcas para terminar (0 = hasta el tiempo)
 *   PID_STEP  escalon [grados] (obligatorio) | duracion [ms] (3000) | 1 = con perfil VMAX/ACCEL, 0 = escalon puro
 *   VEL_STEP  velocidad [grados/s] (obligatorio) | duracion [ms] (2000) | 1 = con rampa VACC, 0 = escalon
 *             0,5 s en 0, la velocidad durante la duracion y 1 s de vuelta a 0 (con el lazo cerrado)
 *
 * Todas: |u| <= TEST_UCAP (lazo abierto) o U_MAX (lazo cerrado), corte por recorrido (lazo abierto), por
 * bloqueo (|u| >= STALL_U sin cuentas durante STALL_MS), STOP, TESTABORT y watchdog de la PC.
 * Todas las funciones son thread-safe.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "params.h"

typedef enum { MT_IDLE = 0, MT_TEST, MT_POS, MT_VEL } mt_mode_t;

typedef enum {
  TEST_NONE = 0,
  TEST_STEP,
  TEST_RAMP,
  TEST_CPR,
  TEST_PID_STEP,
  TEST_VEL_STEP,
  TEST_COUNT
} test_type_t;

typedef enum { TS_IDLE = 0, TS_RUNNING, TS_DONE, TS_ABORTED } test_state_t;

typedef enum {
  TR_NONE = 0,   // Termino normalmente
  TR_STOP,       // STOP
  TR_USER,       // TESTABORT o cambio de CPR / signos
  TR_TRAVEL,     // Recorrido maximo
  TR_STALL,      // Bloqueo
  TR_FULL,       // Buffer lleno
  TR_MARKS,      // CPR: llego a las marcas pedidas
  TR_PC,         // Watchdog de la PC
} test_reason_t;

typedef enum { RES_OK = 0, RES_CLIPPED, RES_BUSY, RES_BAD_ARG } mt_result_t;

typedef enum { EV_TEST_DONE = 0, EV_TEST_ABORTED, EV_POS_DONE, EV_FAULT } mt_event_t;

// Banderas de cada muestra (mismos valores que la referencia)
#define SF_MARK 1   // MARK en esta muestra
#define SF_REF  4   // PID_STEP / VEL_STEP: el escalon de referencia ya se aplico

typedef struct {
  int32_t counts;    // Con ENC_SIGN
  int32_t ref_x100;  // Referencia x100: grados (PID_STEP) o grados/s (VEL_STEP); 0 en lazo abierto
  int16_t u_x100;    // u en centesimas de %
  uint8_t flags;
} mt_sample_t;

typedef struct {
  int32_t counts;
  float deg, vel, u, ref, target, vref, vtarget;
  mt_mode_t mode;
  test_state_t test_state;
  test_type_t test_type;
  test_reason_t test_reason;
  uint8_t test_id, test_marks, test_dt_ms;
  uint16_t test_n;
} mt_status_t;

esp_err_t mt_init(void);

mt_result_t mt_test_start(test_type_t type, float a, float b, float c, float d);
void mt_test_abort(test_reason_t why);
mt_result_t mt_mark(void);
mt_result_t mt_set_vel(float deg_s);   // Control de velocidad continuo; 0 = frenar
void mt_stop(void);                    // Corta la prueba y frena
void mt_pc_lost(void);                 // Watchdog de la PC: corta la prueba y frena
void mt_zero(void);                    // Frena y pone el encoder en 0
void mt_params_changed(param_t p);     // Llamar despues de prm_set

void mt_status(mt_status_t *s);
bool mt_pop_event(mt_event_t *ev);

// Muestras de la ultima prueba. RES_BUSY si sigue en curso
mt_result_t mt_test_samples(uint16_t first, uint16_t max, mt_sample_t *out, uint16_t *n_out);

const char *mt_test_name(test_type_t t);
bool mt_test_by_name(const char *name, test_type_t *out);
const char *mt_state_name(test_state_t s);
const char *mt_reason_name(test_reason_t r);
const char *mt_mode_name(mt_mode_t m);
