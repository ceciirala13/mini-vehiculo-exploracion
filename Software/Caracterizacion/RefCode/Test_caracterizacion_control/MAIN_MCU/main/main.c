// MAIN MCU (ESP32-S3 #1)
// Base y hombro (DC + encoder) y codo (stepper). Todas las ordenes llegan del HOST por ESP-NOW.
// Proyecto de caracterizacion y control: pruebas ejecutadas por el MCU y PID de posicion.

#include "esp_log.h"

#include "dc_joints.h"
#include "elbow.h"
#include "fc_main.h"
#include "link_main.h"
#include "main_config.h"
#include "params.h"

static const char *TAG = "main";

void app_main(void) {
  // Primero los drivers: dejan los motores frenados / sin pulsos lo antes posible
  ESP_ERROR_CHECK(prm_init());   // Antes que los motores: CPR, signos y ganancias
  ESP_ERROR_CHECK(fc_main_init());
  ESP_ERROR_CHECK(dc_init());
  ESP_ERROR_CHECK(elbow_init());
  ESP_ERROR_CHECK(link_main_start());
  ESP_LOGI(TAG, "Listo, esperando al HOST");
}
