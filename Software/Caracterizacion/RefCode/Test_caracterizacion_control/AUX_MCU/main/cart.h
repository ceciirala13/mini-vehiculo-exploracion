// cart.h
// Carrito lineal: NEMA + DRV8825 con dos finales de carrera.
// Unidades en mm. x = 0 en FC1 (por homing) o donde se fije el cero; x crece hacia FC2.
// Todas las funciones se pueden llamar desde cualquier tarea: las ordenes van a una cola y las
// ejecuta la tarea del carrito, que es la unica que toca el driver.

#ifndef CART_H
#define CART_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

typedef enum {
  CART_IDLE = 0,
  CART_MOVE,          // Hacia una posicion
  CART_JOG,           // Mientras se mantenga la orden
  CART_HOME_SEEK,     // Buscando FC1
  CART_HOME_BACKOFF,  // Retrocediendo desde FC1
  CART_SEEK,          // Buscando un FC (prueba): sin limites por software, hasta el FC o el maximo
} cart_mode_t;

// Ultimo evento, para mostrar en la pagina / informar al HOST
typedef enum {
  CART_EV_NONE = 0,
  CART_EV_DONE,           // Llego al objetivo
  CART_EV_STOPPED,        // Detenido por orden
  CART_EV_LIMIT_FC1,      // Cortado por FC1
  CART_EV_LIMIT_FC2,      // Cortado por FC2
  CART_EV_DIR_INVERTED,   // Se presiono el FC de atras: revisar CART_DIR_POSITIVE
  CART_EV_SOFT_LIMIT,     // El objetivo se recorto a [CART_X_MIN_MM, CART_X_MAX_MM]
  CART_EV_NO_REF,         // Movimiento absoluto rechazado: falta fijar el cero o hacer homing
  CART_EV_HOME_OK,
  CART_EV_HOME_FAIL,      // No encontro FC1 (tiempo agotado o detenido)
  CART_EV_JOG_TIMEOUT,    // Dejo de llegar el refresco del jog
  CART_EV_LINK_LOST,      // (los pone link_aux) Se perdio / recupero el enlace con el HOST
  CART_EV_LINK_OK,
  CART_EV_SEEK_DONE,      // SEEK: se presiono el FC del sentido de giro (seek_steps)
  CART_EV_SEEK_FAIL,      // SEEK: recorrido maximo sin FC, o detenido
} cart_event_t;

typedef struct {
  cart_mode_t mode;
  bool moving;            // El driver esta generando pulsos
  bool referenced;        // Hay cero valido: rigen los limites por software
  float pos_mm;
  float target_mm;        // Solo en CART_MOVE
  int dir;                // Sentido del ultimo movimiento: 1 = x crece, -1 = x decrece
  float speed_mms;
  int32_t steps;          // Pasos crudos del driver (para depurar)
  int32_t x_steps;        // Pasos desde el cero
  int32_t seek_steps;     // Pasos desde el cero donde actuo el FC en el ultimo SEEK
  cart_event_t event;
  uint32_t event_seq;     // Sube con cada evento nuevo
} cart_status_t;

esp_err_t cart_init(void);   // Llamar despues de limits_init (usa los pines de FC como entrada)

void cart_move_abs(float x_mm);      // Requiere cero; se recorta a los limites por software
void cart_move_rel(float dx_mm);     // Con cero, tambien se recorta
void cart_jog(int dir);              // +1 / -1: mover; 0: parar. Repetir cada < CART_JOG_TIMEOUT_MS
void cart_run(float mms);            // Giro continuo con signo [mm/s] hasta cart_run(0) / stop;
                                     // con cero se detiene en el limite por software
void cart_stop(void);
void cart_set_speed(float mms);      // Se limita a [CART_SPEED_MIN_MMS, CART_SPEED_MAX_MMS]
void cart_set_zero(void);            // La posicion actual pasa a ser x = 0
void cart_home(void);                // Solo con CART_FC_STOP_ENABLE = 1. Busca FC1, fija x = 0 ahi y retrocede CART_HOME_BACKOFF_MM
void cart_set_limits(float min_mm, float max_mm);   // Limites por software (activos con cero)
void cart_get_limits(float *min_mm, float *max_mm);
void cart_post_event(cart_event_t ev);               // Registra un evento externo (enlace)
// Prueba: gira a mms (con signo; + = hacia FC2) hasta que se presione el FC de ese lado o hasta
// max_mm (0 = 1.5 * recorrido). Ignora los limites por software. Eventos SEEK_DONE / SEEK_FAIL
void cart_seek(float mms, float max_mm);
void cart_set_mm_per_rev(float mm);                  // Parametro MM_PER_REV (> 0)
float cart_get_mm_per_rev(void);

void cart_get_status(cart_status_t *st);
const char *cart_event_name(cart_event_t ev);

#endif
