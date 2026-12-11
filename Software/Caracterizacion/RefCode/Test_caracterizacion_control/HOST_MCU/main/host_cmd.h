// host_cmd.h
// Comandos de texto de la PC (una orden por linea, mayusculas o minusculas). Ver HOST_MCU/COMANDOS.md

#ifndef HOST_CMD_H
#define HOST_CMD_H

// Procesa una linea y responde "OK ..." o "ERR ..." por pc_printf
void host_cmd_line(char *line);

// Llamar periodicamente desde la misma tarea: vigila el watchdog de la PC (WATCHDOG <ms>)
void host_cmd_idle(void);

#endif
