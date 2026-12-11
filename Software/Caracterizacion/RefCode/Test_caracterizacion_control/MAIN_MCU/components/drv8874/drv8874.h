// drv8874.h
// Driver DRV8874 para ESP-IDF en modo PWM (PMODE = High, control IN1/IN2)

#ifndef DRV8874_H
#define DRV8874_H

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_err.h"

#define DRV8874_PWM_FREQ_HZ 20000
#define DRV8874_PWM_RES     LEDC_TIMER_10_BIT
#define DRV8874_SPEED_MAX   255

typedef struct {
  gpio_num_t     pin_in1;    // EN/IN1
  gpio_num_t     pin_in2;    // PH/IN2
  gpio_num_t     pin_pmode;  // GPIO_NUM_NC si PMODE esta cableado a 3.3V
  ledc_channel_t ch_in1;
  ledc_channel_t ch_in2;
  ledc_timer_t   timer_num;  // LEDC_TIMER_0, LEDC_TIMER_1, etc.
} drv8874_t;

// Inicializa PMODE (si se usa) y los canales PWM de IN1/IN2
esp_err_t drv8874_init(drv8874_t *m);

// Establece velocidad y direccion (-255 a 255). 0 = coast (rueda libre)
esp_err_t drv8874_set_speed(drv8874_t *m, int speed);

// Igual que drv8874_set_speed pero en % con signo (-100..100) y la resolucion completa del PWM.
// 0 = coast
esp_err_t drv8874_set_pct(drv8874_t *m, float pct);

// Freno (IN1 = IN2 = 1, low-side slow decay)
esp_err_t drv8874_brake(drv8874_t *m);

#endif
