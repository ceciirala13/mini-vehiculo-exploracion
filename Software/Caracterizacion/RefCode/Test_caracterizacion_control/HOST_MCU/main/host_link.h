// host_link.h
// Lado HOST del enlace ESP-NOW: envia ordenes con ACK y reintentos, manda el heartbeat, guarda el
// ultimo estado de MAIN y AUX, e informa a la PC cambios de enlace, eventos y (si esta activado)
// la linea de estado periodica "ST".

#ifndef HOST_LINK_H
#define HOST_LINK_H

#include <stdbool.h>

#include "esp_err.h"
#include "r1_protocol.h"

esp_err_t host_link_start(void);

// Envia una orden y espera el ACK (R1_ACK_RETRIES reintentos). R1_RES_TIMEOUT si no responde.
// Llamar desde una sola tarea a la vez (la de la PC)
r1_result_t host_send_cmd(r1_node_t node, r1_cmd_t cmd, r1_joint_t joint, float a, float b);

// Igual, con todos los campos de r1_cmd_msg_t
r1_result_t host_send_cmd_ex(r1_node_t node, r1_cmd_t cmd, r1_joint_t joint, uint8_t sub, float a,
                             float b, float c, float d);

// Pide la parte idx de la ultima prueba del MAIN (R1_CMD_TEST_FETCH) y espera el R1_MSG_TEST_CHUNK
r1_result_t host_fetch_chunk(uint16_t idx, r1_test_chunk_t *out);

// Copia del ultimo estado del MAIN / AUX
void host_get_main_status(r1_main_status_t *s);
void host_get_aux_status(r1_aux_status_t *s);

// Imprime una linea "ST ..." con el ultimo estado conocido
void host_print_status(void);

void host_set_stream_hz(int hz);

// true si hay estado reciente del nodo
bool host_node_online(r1_node_t node);

#endif
