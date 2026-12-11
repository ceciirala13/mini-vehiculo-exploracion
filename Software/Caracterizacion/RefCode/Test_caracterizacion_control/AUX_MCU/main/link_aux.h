// link_aux.h
// Enlace del AUX con el HOST (ESP-NOW): ejecuta las ordenes R1_MSG_CMD llamando a cart_* / act_*,
// responde con R1_MSG_ACK, envia R1_MSG_AUX_STATUS a 20 Hz (y apenas hay un evento nuevo) y vigila
// que el HOST siga presente.
// Sin mensajes del HOST por R1_LINK_TIMEOUT_MS: detiene el carrito y apaga la herramienta.
// La bomba queda como estaba (para no soltar la pieza).

#ifndef LINK_AUX_H
#define LINK_AUX_H

#include "esp_err.h"

// Llamar despues de actuators_init, limits_init y cart_init
esp_err_t link_aux_start(void);

#endif
