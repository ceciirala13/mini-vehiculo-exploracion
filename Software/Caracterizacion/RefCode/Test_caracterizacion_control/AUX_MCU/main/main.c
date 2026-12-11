// AUX MCU (ESP32)
// Carrito (NEMA + DRV8825 + 2 FC), herramienta y bomba (L298N) y FC de la ventosa.
// Sin WiFi propio ni pagina web: todas las ordenes llegan del HOST por ESP-NOW (link_aux).
// Proyecto de caracterizacion: ademas, SEEK (buscar FC) y parametro MM_PER_REV en marcha (NVS).

#include "esp_log.h"

#include "actuators.h"
#include "aux_config.h"
#include "cart.h"
#include "fc_inputs.h"
#include "link_aux.h"

static const char *TAG = "aux";

void app_main(void) {
  // Primero los actuadores: dejan IN1-IN4 en bajo lo antes posible
  ESP_ERROR_CHECK(actuators_init());
  ESP_ERROR_CHECK(limits_init());
  ESP_ERROR_CHECK(cart_init());
  ESP_ERROR_CHECK(link_aux_start());

  ESP_LOGI(TAG, "Listo, esperando al HOST. FC1=%d FC2=%d ventosa=%d", limits_get(FC_CART_1),
           limits_get(FC_CART_2), limits_get(FC_VENTOSA));
}
