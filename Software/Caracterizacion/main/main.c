/**
 * @file main.c
 * @brief Caracterizacion de un motor de rueda del rover: pruebas STEP (escalon a lazo abierto),
 *        PID_STEP (escalon a lazo cerrado) y CPR (calibracion del encoder), manejadas desde la PC
 *        por el USB nativo (PC_INTERFACE/motor_web.py).
 */

#include "app_config.h"
#include "cmd.h"
#include "esp_log.h"
#include "motor_test.h"
#include "params.h"
#include "pc_link.h"

static const char *TAG = "MAIN";

void app_main(void) {
  prm_init();
  ESP_ERROR_CHECK(cmd_start());   // USB y logs primero, para ver los errores siguientes en la PC
  esp_err_t e = mt_init();
  if (e != ESP_OK) {
    ESP_LOGE(TAG, "No se pudo iniciar el motor / encoder: %s", esp_err_to_name(e));
    return;
  }
  pc_printf("# Caracterizacion lista: motor %s. HELP para ver los comandos", TEST_MOTOR_NAME);
}
