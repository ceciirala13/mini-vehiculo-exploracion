// link_main.h
// Enlace del MAIN con el HOST (ESP-NOW): ejecuta las ordenes R1_MSG_CMD sobre dc_joints y elbow,
// responde con R1_MSG_ACK, envia R1_MSG_MAIN_STATUS a 20 Hz (y apenas hay un evento o cambia un FC)
// y vigila que el HOST siga presente.
// Sin mensajes del HOST por R1_LINK_TIMEOUT_MS: frena base y hombro y detiene el codo.

#ifndef LINK_MAIN_H
#define LINK_MAIN_H

#include "esp_err.h"

// Llamar despues de dc_init, elbow_init y fc_main_init
esp_err_t link_main_start(void);

#endif
