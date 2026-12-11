// r1_link.h
// Capa ESP-NOW comun a los tres MCU. No se conecta a ninguna red WiFi: solo enciende el radio en
// modo STA, en el canal R1_WIFI_CHANNEL, y registra como pares las MAC de r1_protocol.h:
//   - HOST: MAIN y AUX
//   - MAIN / AUX: solo el HOST (cualquier otro remitente se descarta)
// Los mensajes recibidos se validan (r1_msg_check) y se entregan al callback desde una tarea
// propia (no desde la tarea del WiFi), asi que el callback puede usar colas, mutex, logs, etc.

#ifndef R1_LINK_H
#define R1_LINK_H

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "r1_protocol.h"

typedef void (*r1_link_rx_cb_t)(r1_node_t from, uint8_t type, const void *msg, size_t len);

// Inicializa NVS, WiFi (STA, sin conectarse), ESP-NOW y los pares segun 'self'
esp_err_t r1_link_init(r1_node_t self, r1_link_rx_cb_t cb);

// Completa hdr (magic, version, type, seq nuevo) y envia. msg debe empezar con r1_hdr_t.
// Devuelve el seq usado en *seq_out (puede ser NULL)
esp_err_t r1_link_send(r1_node_t to, r1_msg_type_t type, void *msg, size_t len, uint8_t *seq_out);

#endif
