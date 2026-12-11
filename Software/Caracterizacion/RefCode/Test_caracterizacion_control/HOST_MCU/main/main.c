// HOST MCU (ESP32-S3 #2)
// Puente entre la PC (puerto USB nativo, comandos de texto: ver COMANDOS.md) y MAIN/AUX (ESP-NOW).
// No mueve motores: valida limites, reenvia cada orden al nodo que corresponde, espera su ACK y
// le devuelve a la PC el estado, los eventos y los finales de carrera de ambos nodos.

#include "esp_log.h"

#include "host_cmd.h"
#include "host_link.h"
#include "pc_serial.h"

static const char *TAG = "host";

void app_main(void) {
  ESP_ERROR_CHECK(host_link_start());
  ESP_ERROR_CHECK(pc_serial_start(host_cmd_line, host_cmd_idle));
  pc_printf("# R1 HOST listo. HELP para ver los comandos");
  ESP_LOGI(TAG, "Listo. Comandos por el puerto USB nativo");
}
