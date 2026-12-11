// pc_serial.h
// Puerto USB nativo (USB Serial/JTAG) hacia la PC: lectura por lineas y escritura protegida.

#ifndef PC_SERIAL_H
#define PC_SERIAL_H

#include "esp_err.h"

typedef void (*pc_line_cb_t)(char *line);
typedef void (*pc_idle_cb_t)(void);

// Instala el driver y arranca la tarea que llama a cb por cada linea recibida (sin \r\n) y a
// idle (puede ser NULL) cada ~100 ms desde la misma tarea
esp_err_t pc_serial_start(pc_line_cb_t cb, pc_idle_cb_t idle);

// Escribe una linea con formato printf (agrega \r\n). Se puede llamar desde cualquier tarea
void pc_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif
