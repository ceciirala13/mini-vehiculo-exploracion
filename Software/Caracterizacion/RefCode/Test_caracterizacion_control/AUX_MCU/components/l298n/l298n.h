// l298n.h
// Driver L298N para ESP-IDF: ENA con jumper (siempre habilitado) y PWM sobre IN1/IN2.
// Con ENA en alto, IN1 = IN2 (ambos en 0 o ambos en 1) frena el motor: no hay rueda libre

#ifndef L298N_H
#define L298N_H

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

// El L298N conmuta lento (transistores bipolares): unos pocos kHz como maximo
#define L298N_PWM_FREQ_HZ 2000
#define L298N_PWM_RES     LEDC_TIMER_10_BIT
#define L298N_SPEED_MAX   255

typedef struct {
  gpio_num_t     pin_in1;
  gpio_num_t     pin_in2;
  ledc_channel_t ch_in1;
  ledc_channel_t ch_in2;
  ledc_timer_t   timer_num;  // No compartir con un driver que use otra frecuencia
} l298n_t;

// Inicializa los canales PWM de IN1/IN2 y deja el motor detenido
esp_err_t l298n_init(l298n_t *m);

// Establece velocidad y direccion (-255 a 255). 0 = detenido (IN1 = IN2 = 0)
esp_err_t l298n_set_speed(l298n_t *m, int speed);

// Detiene el motor (IN1 = IN2 = 0: con ENA en alto frena)
esp_err_t l298n_stop(l298n_t *m);

#endif
