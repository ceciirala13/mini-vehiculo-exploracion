// drv8825.h
// Driver DRV8825 para ESP-IDF en modo STEP/DIR (solo STEP y DIR conectados al ESP32; RESET y SLEEP puenteados, ENABLE sin conectar)

#ifndef DRV8825_H
#define DRV8825_H

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

// Limites del rango de velocidad (pasos por segundo)
#define DRV8825_STEP_RATE_MIN 1
#define DRV8825_STEP_RATE_MAX 10000

typedef struct {
  gpio_num_t pin_step;
  gpio_num_t pin_dir;

  // Finales de carrera (opcional; el carrito del AUX los usa, el codo del MAIN no). Con
  // use_limits = false (valor por defecto con inicializacion designada) se ignoran. Con use_limits = true, antes de cada
  // flanco de subida de STEP la ISR lee:
  //   - lim_pin[dir_cur]: el FC al que se llega girando con ese nivel de DIR. Si esta activo
  //     lim_confirm lecturas seguidas, se detiene sin dar el paso y lim_hit = dir_cur + 1.
  //   - lim_pin[!dir_cur]: el FC de atras. Si estaba libre al arrancar y se presiona, el sentido
  //     configurado esta al reves: se detiene y lim_hit = dir_cur + 3.
  // Se puede salir de un FC presionado. Los pines los configura como entrada la aplicacion.
  bool use_limits;
  gpio_num_t lim_pin[2];      // [0] = FC al girar con DIR = 0, [1] = FC al girar con DIR = 1
  int lim_active_level;       // Nivel del pin con el FC presionado
  int lim_confirm;            // Lecturas activas seguidas para cortar (>= 1)
  volatile int lim_cnt;
  volatile bool lim_back_armed;
  volatile int lim_hit;       // 0 = no; 1/2 = FC de DIR 0/1; 3/4 = FC de atras girando con DIR 0/1

  // Estado interno del giro continuo (no tocar, lo maneja drv8825_run)
  void *timer;
  volatile int32_t position;  // Pasos con signo desde drv8825_init
  volatile int dir_cur;
  volatile int dir_req;
  volatile int step_level;
  volatile bool active;       // El timer esta generando pulsos
  volatile int32_t remaining; // Pasos que faltan (-1 = sin limite)
  volatile uint32_t half_us;  // Semiperiodo pedido [us]
  uint32_t cur_half_us;       // Semiperiodo que usa la ISR
} drv8825_t;

// Configura STEP y DIR como salidas en bajo
esp_err_t drv8825_init(drv8825_t *m);

// Fija el sentido de giro (0 o 1)
esp_err_t drv8825_set_dir(drv8825_t *m, int dir);

// Genera 'steps' pulsos en STEP a 'steps_per_s' pasos por segundo (bloqueante)
esp_err_t drv8825_move(drv8825_t *m, uint32_t steps, uint32_t steps_per_s);

// Giro por timer: un timer por hardware genera el tren de pulsos sin ocupar la CPU.
// La interrupcion queda en el core desde el que se llama por primera vez drv8825_run*

// Gira sin limite a 'steps_per_s' pasos por segundo hasta drv8825_stop
esp_err_t drv8825_run(drv8825_t *m, uint32_t steps_per_s);

// Da 'steps' pasos en el sentido vigente y se detiene solo (no bloquea)
esp_err_t drv8825_run_steps(drv8825_t *m, uint32_t steps, uint32_t steps_per_s);

// Detiene el tren de pulsos (STEP queda en bajo)
esp_err_t drv8825_stop(drv8825_t *m);

// Cambia la velocidad, tambien con el motor girando (rige desde el proximo ciclo)
esp_err_t drv8825_set_rate(drv8825_t *m, uint32_t steps_per_s);

// Pide un sentido (0 o 1). Se aplica entre dos pulsos, respetando el setup de DIR.
// Usarla en lugar de drv8825_set_dir mientras el motor esta girando
void drv8825_set_dir_async(drv8825_t *m, int dir);

// Pasos con signo desde drv8825_init: suma con dir = 1 y resta con dir = 0
int32_t drv8825_get_position(const drv8825_t *m);

// true mientras el timer genera pulsos
bool drv8825_is_active(const drv8825_t *m);

// Pasos que faltan en un drv8825_run_steps (-1 si gira sin limite, 0 si esta detenido)
int32_t drv8825_get_remaining(const drv8825_t *m);

// 0 = el ultimo movimiento no fue cortado por un FC; 1 a 4 = cortado (ver lim_hit)
int drv8825_get_limit_hit(const drv8825_t *m);

#endif
