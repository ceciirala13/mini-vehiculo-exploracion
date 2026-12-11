/**
 * @file pc_link.h
 * @brief Enlace de texto con la PC por el USB nativo (USB-Serial-JTAG, el mismo puerto de flasheo).
 *        Los logs de ESP-IDF tambien salen por aca, como lineas que empiezan con "# ".
 */

#pragma once

#include "esp_err.h"

typedef void (*pc_line_cb_t)(char *line);   // Una linea recibida (sin \r\n)
typedef void (*pc_idle_cb_t)(void);         // Se llama al menos cada 100 ms

esp_err_t pc_link_start(pc_line_cb_t line_cb, pc_idle_cb_t idle_cb);

// Escribe una linea completa (agrega \r\n). Thread-safe: las lineas nunca se mezclan
void pc_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
