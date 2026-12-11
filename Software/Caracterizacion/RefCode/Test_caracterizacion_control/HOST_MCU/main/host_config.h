// host_config.h
// HOST MCU (ESP32-S3 #2): puente entre la PC (USB nativo, texto) y MAIN/AUX (ESP-NOW).
// Conexion fisica: la PC usa el puerto "USB" de la placa (USB Serial/JTAG nativo, GPIO 19/20).
// Los logs de ESP-IDF salen por el puerto "UART" (UART0), asi no se mezclan con el protocolo.

#ifndef HOST_CONFIG_H
#define HOST_CONFIG_H

#define PC_RX_BUF            512
#define PC_TX_BUF            4096
#define PC_LINE_MAX          128
#define PC_WRITE_TIMEOUT_MS  100    // Si la PC no lee, se descarta la salida en vez de trabar al HOST

#define STREAM_HZ_DEFAULT    0      // Lineas "ST" periodicas al arrancar (0 = solo con STATUS)
#define STREAM_HZ_MAX        20

// Nodo sin estado por este tiempo -> se informa "LINK <nodo> 0"
#define NODE_OFFLINE_MS      500

#define PC_TASK_PRIORITY     6
#define PC_TASK_STACK        6144
#define HOST_TASK_PRIORITY   7
#define HOST_TASK_STACK      6144

#endif
