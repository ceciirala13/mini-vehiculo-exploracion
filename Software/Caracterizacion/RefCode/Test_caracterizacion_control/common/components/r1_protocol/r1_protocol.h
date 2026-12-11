// r1_protocol.h
// Protocolo comun del robot R1 (PRRRR): HOST (ESP32-S3 #2) <-> MAIN (ESP32-S3 #1) y AUX (ESP32) por ESP-NOW.
// Fuente unica para los tres MCU: direcciones MAC, canal, limites por defecto de cada junta,
// tipos de mensaje y estructuras. Si se cambia algo de las estructuras, subir R1_PROTO_VERSION
// y flashear los tres MCU.
//
// Topologia en estrella: el HOST habla con MAIN y con AUX; MAIN y AUX no se hablan entre si.
// Unidades: carrito en mm, juntas rotatorias en grados (en el eje de la junta, no del motor).
//
// Proyecto Test_caracterizacion_control (protocolo v4): ademas del lazo abierto de v3 agrega
//   - pruebas de caracterizacion que ejecuta el propio MCU (R1_CMD_TEST_*), con los datos guardados en
//     RAM y descargados por partes (R1_MSG_TEST_CHUNK);
//   - control de posicion PID de base y hombro (R1_CMD_DC_MOVE / DC_REL / PID);
//   - parametros en tiempo de ejecucion (R1_CMD_PARAM), guardados en NVS (R1_CMD_PARAM_SAVE);
//   - busqueda de final de carrera para los steppers (R1_CMD_SEEK).

#ifndef R1_PROTOCOL_H
#define R1_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ---------------------------------------------------------------------------
// Red
// ---------------------------------------------------------------------------
#define R1_PROTO_MAGIC    0xA5
#define R1_PROTO_VERSION  4

// Los tres MCU tienen que estar en el mismo canal (ninguno se conecta a un router)
#define R1_WIFI_CHANNEL   1

// MAC de la interfaz STA de cada placa (ESP-NOW usa WIFI_IF_STA en los tres).
// Al arrancar, cada firmware imprime su propia MAC (r1_log_own_mac): copiarla aca.
#define R1_MAC_HOST  { 0x10, 0xB4, 0x1D, 0xC2, 0xE0, 0x10 } //MAC STA de HOST: 10:b4:1d:c2:e0:10
#define R1_MAC_MAIN  { 0x80, 0xB5, 0x4E, 0xC8, 0x1D, 0xA8 } //MAC STA de MAIN: 80:b5:4e:c8:1d:a8
#define R1_MAC_AUX   { 0x8C, 0x4F, 0x00, 0xAC, 0xFC, 0x5C } //MAC STA de AUX: 8c:4f:00:ac:fc:5c

typedef enum {
  R1_NODE_HOST = 0,
  R1_NODE_MAIN,
  R1_NODE_AUX,
  R1_NODE_COUNT,
} r1_node_t;

// ---------------------------------------------------------------------------
// Tiempos del enlace
// ---------------------------------------------------------------------------
#define R1_HEARTBEAT_MS      100   // HOST -> MAIN/AUX
#define R1_LINK_TIMEOUT_MS   500   // MAIN/AUX sin mensajes del HOST -> modo seguro
#define R1_STATUS_PERIOD_MS  50    // MAIN/AUX -> HOST (20 Hz), ademas de uno inmediato por evento
#define R1_ACK_TIMEOUT_MS    30    // Espera del ACK antes de reintentar
#define R1_ACK_RETRIES       3

// ---------------------------------------------------------------------------
// Juntas y limites por defecto (se pueden cambiar en tiempo de ejecucion con R1_CMD_LIMIT)
// ---------------------------------------------------------------------------
typedef enum {
  R1_J_CART = 0,     // Carrito, lineal [mm]      -> AUX  (stepper)
  R1_J_BASE,         // Base, rotatoria [grados]  -> MAIN (DC, lazo abierto, encoder solo lectura)
  R1_J_SHOULDER,     // Hombro [grados]           -> MAIN (DC, lazo abierto, encoder solo lectura)
  R1_J_ELBOW,        // Codo [grados]             -> MAIN (stepper)
  R1_J_COUNT,
} r1_joint_t;

#define R1_LIM_CART_MIN_MM       0.0f
#define R1_LIM_CART_MAX_MM       1200.0f
#define R1_LIM_BASE_MIN_DEG      -90.0f
#define R1_LIM_BASE_MAX_DEG      90.0f
#define R1_LIM_SHOULDER_MIN_DEG  -20.0f
#define R1_LIM_SHOULDER_MAX_DEG  100.0f
#define R1_LIM_ELBOW_MIN_DEG     -120.0f
#define R1_LIM_ELBOW_MAX_DEG     120.0f

typedef struct {
  float min;
  float max;
} r1_limit_t;

// Limites por defecto indexados por r1_joint_t
#define R1_LIMITS_DEFAULT {                              \
  { R1_LIM_CART_MIN_MM,      R1_LIM_CART_MAX_MM },      \
  { R1_LIM_BASE_MIN_DEG,     R1_LIM_BASE_MAX_DEG },     \
  { R1_LIM_SHOULDER_MIN_DEG, R1_LIM_SHOULDER_MAX_DEG }, \
  { R1_LIM_ELBOW_MIN_DEG,    R1_LIM_ELBOW_MAX_DEG },    \
}

// ---------------------------------------------------------------------------
// Mensajes
// ---------------------------------------------------------------------------
typedef enum {
  R1_MSG_HEARTBEAT = 1,   // HOST -> MAIN/AUX
  R1_MSG_ACK,             // MAIN/AUX -> HOST, respuesta a cada R1_MSG_CMD
  R1_MSG_CMD,             // HOST -> MAIN/AUX
  R1_MSG_MAIN_STATUS,     // MAIN -> HOST
  R1_MSG_AUX_STATUS,      // AUX -> HOST
  R1_MSG_TEST_CHUNK,      // MAIN -> HOST, respuesta a R1_CMD_TEST_FETCH (se envia antes del ACK)
} r1_msg_type_t;

// Ordenes (todas se confirman con R1_MSG_ACK; el HOST reintenta si no llega)
typedef enum {
  R1_CMD_NONE = 0,
  // Comunes
  R1_CMD_STOP_ALL,     // Detiene todo el movimiento del nodo (AUX: carrito y herramienta; la bomba no cambia)
  R1_CMD_ZERO,         // La posicion actual de todas las juntas del nodo pasa a ser 0
  R1_CMD_SPEED,        // joint, a = velocidad [mm/s o grados/s] (solo steppers: carrito y codo)
  R1_CMD_LIMIT,        // joint, a = min, b = max
  // MAIN
  R1_CMD_DC_DUTY,      // joint (base u hombro), a = % de PWM con signo [-100, 100]; 0 = parar
  R1_CMD_ELBOW_MOVE,   // a = angulo absoluto [grados] (requiere cero)
  R1_CMD_ELBOW_REL,    // a = delta [grados]
  // AUX
  R1_CMD_CART_MOVE,    // a = x absoluto [mm] (requiere cero)
  R1_CMD_CART_REL,     // a = delta [mm]
  R1_CMD_TOOL,         // a = 0 / 1
  R1_CMD_PUMP,         // a = 0 / 1
  // Giro continuo hasta nueva orden (encender / apagar desde la interfaz)
  R1_CMD_ELBOW_RUN,    // MAIN: a = velocidad con signo [grados/s]; 0 = parar
  R1_CMD_CART_RUN,     // AUX:  a = velocidad con signo [mm/s]; 0 = parar
  // --- v4 ---
  R1_CMD_DC_MOVE,      // MAIN: joint, a = angulo absoluto [grados] con PID (requiere cero)
  R1_CMD_DC_REL,       // MAIN: joint, a = delta [grados] con PID
  R1_CMD_PID,          // MAIN: joint, a = kp, b = ki, c = kd  [% de PWM por grado, por grado.s, por grado/s]
  R1_CMD_PARAM,        // joint, sub = r1_param_t, a = valor
  R1_CMD_PARAM_SAVE,   // Guarda todos los parametros del nodo en NVS
  R1_CMD_TEST_START,   // MAIN: joint, sub = r1_test_t, a..d = argumentos (ver r1_test_t)
  R1_CMD_TEST_ABORT,
  R1_CMD_TEST_FETCH,   // MAIN: a = indice de parte. Responde R1_MSG_TEST_CHUNK y despues el ACK
  R1_CMD_MARK,         // MAIN: marca la muestra actual de la prueba en curso (prueba CPR)
  R1_CMD_SEEK,         // joint (CODO en MAIN, CARRITO en AUX), a = velocidad con signo, b = recorrido
                       // maximo [grados o mm]. Gira hasta que se presiona el FC (evento seek_done)
  R1_CMD_COUNT,
} r1_cmd_t;

typedef enum {
  R1_RES_OK = 0,
  R1_RES_BAD_MSG,      // Largo, version o campos invalidos
  R1_RES_BAD_ARG,      // Junta, orden o valor que no corresponde a este nodo
  R1_RES_NO_REF,       // Movimiento absoluto sin cero fijado
  R1_RES_BUSY,         // No se puede ahora
  R1_RES_CLIPPED,      // Aceptado, pero el objetivo se recorto a los limites
  R1_RES_LIMIT,        // Rechazado: ya esta en el limite en ese sentido
  R1_RES_TIMEOUT,      // (solo HOST) el nodo no respondio
} r1_result_t;

// Bits de flags en los estados
#define R1_FLAG_REFERENCED  (1u << 0)   // Hay cero valido
#define R1_FLAG_LINK_LOST   (1u << 1)   // Esta en modo seguro por perdida del HOST
#define R1_FLAG_MOVING_0    (1u << 2)   // MAIN: base     | AUX: carrito
#define R1_FLAG_MOVING_1    (1u << 3)   // MAIN: hombro
#define R1_FLAG_MOVING_2    (1u << 4)   // MAIN: codo
#define R1_FLAG_TOOL_ON     (1u << 5)   // AUX
#define R1_FLAG_PUMP_ON     (1u << 6)   // AUX

// ---------------------------------------------------------------------------
// v4: parametros en tiempo de ejecucion (R1_CMD_PARAM)
// ---------------------------------------------------------------------------
typedef enum {
  // Juntas DC (base y hombro)
  R1_P_CPR = 0,        // Cuentas x4 por vuelta del eje de salida del motorreductor
  R1_P_GEAR,           // Reduccion externa motor -> junta (codo: reduccion; carrito: no aplica)
  R1_P_ENC_SIGN,       // +1 / -1
  R1_P_MOTOR_SIGN,     // +1 / -1
  R1_P_KP,
  R1_P_KI,
  R1_P_KD,
  R1_P_U_MAX,          // Saturacion de la salida del PID [%]
  R1_P_DEADBAND,       // Compensacion de zona muerta [%] (se suma con el signo de u)
  R1_P_TOL,            // Tolerancia de posicion [grados]
  R1_P_VMAX,           // Perfil de referencia: velocidad maxima [grados/s] (0 = escalon)
  R1_P_ACCEL,          // Perfil: aceleracion [grados/s^2] (0 = sin rampa de velocidad)
  R1_P_GRAV,           // Prealimentacion de gravedad [%]: u += GRAV * cos(angulo + GRAV_OFS)
  R1_P_GRAV_OFS,       // [grados]
  R1_P_TEST_UCAP,      // Tope de |u| en las pruebas de lazo abierto [%]
  R1_P_SLEW,           // Variacion maxima de u en lazo abierto y pruebas [%/s] (0 = sin limite)
  R1_P_HOLD_LINK,      // 1 = al perder el enlace con PID activo, sostener la posicion; 0 = frenar
  R1_P_SETTLE_MS,      // Tiempo dentro de la tolerancia para dar el movimiento por terminado
  R1_P_STALL_U,        // Bloqueo: |u| >= esto sin cuentas nuevas por 1 s -> se corta [%]
  R1_P_FC_STOP,        // 1 = el FC de la junta corta las pruebas y el PID
  // Steppers
  R1_P_MM_PER_REV,     // Carrito: avance por vuelta del motor [mm]
  // Prealimentacion (al final para no mover los indices anteriores)
  R1_P_KFF_V,          // u += KFF_V * vref  [% por grado/s]  (= 1/K del modelo; 0 = sin FF)
  R1_P_KFF_A,          // u += KFF_A * aref  [% por grado/s^2] (= tau/K del modelo)
  R1_P_COUNT,
} r1_param_t;

// ---------------------------------------------------------------------------
// v4: pruebas de caracterizacion (R1_CMD_TEST_START, solo base y hombro)
// ---------------------------------------------------------------------------
// Todas: |u| <= TEST_UCAP; se cortan por recorrido maximo, FC, limite por software (con cero),
// bloqueo, STOP, TEST_ABORT o perdida de enlace. La otra junta DC queda frenada.
typedef enum {
  R1_TEST_NONE = 0,
  R1_TEST_DIR,         // a = u [%], b = duracion de cada pulso [ms]. 0.2 s quieto, +u, freno, -u, freno
  R1_TEST_RAMP,        // a = u maximo [%], b = ms por cada 1 %, c = recorrido maximo [grados].
                       // 0 -> +a -> 0 -> -a -> 0 (zona muerta en ambos sentidos)
  R1_TEST_VELMAP,      // a = u maximo [%], b = paso de u [%], c = recorrido maximo, d = ms por nivel.
                       // Para cada nivel: +u, freno, -u, freno (ida y vuelta)
  R1_TEST_STEP,        // a = u con signo [%], b = duracion del escalon [ms], c = recorrido maximo,
                       // d = 0 freno / 1 rueda libre despues. 0.5 s quieto antes y 1 s despues.
                       // El escalon NO pasa por SLEW (es la idea de la prueba)
  R1_TEST_CPR,         // a = u con signo [%], b = tiempo maximo [s], c = recorrido maximo [grados],
                       // d = cantidad de marcas para terminar (0 = hasta el tiempo). Muestreo 40 ms;
                       // MARK y los cambios del FC quedan marcados en las muestras
  R1_TEST_PID_STEP,    // a = escalon de referencia [grados] (relativo), b = duracion [ms],
                       // c = 1 usa el perfil VMAX/ACCEL, 0 escalon puro. 0.5 s sosteniendo antes
  R1_TEST_COUNT,
} r1_test_t;

typedef enum {
  R1_TS_IDLE = 0,
  R1_TS_RUNNING,
  R1_TS_DONE,          // Termino (completa o recortada: ver reason)
  R1_TS_ABORTED,
} r1_test_state_t;

typedef enum {
  R1_TR_NONE = 0,
  R1_TR_USER,          // TEST_ABORT
  R1_TR_STOP,          // STOP general
  R1_TR_LINK,          // Perdida de enlace
  R1_TR_FC,            // Se presiono el FC de la junta
  R1_TR_TRAVEL,        // Recorrido maximo (los datos sirven hasta ahi: estado DONE)
  R1_TR_STALL,         // Bloqueo
  R1_TR_LIMIT,         // Limite por software
  R1_TR_FULL,          // Buffer lleno (estado DONE)
  R1_TR_MARKS,         // Se juntaron las marcas pedidas (estado DONE)
} r1_test_reason_t;

// Modo de cada junta DC (r1_main_status_t.base_mode / shoulder_mode)
typedef enum {
  R1_DC_IDLE = 0,      // Frenada
  R1_DC_OPEN,          // % de PWM fijo
  R1_DC_TEST,
  R1_DC_POS,           // PID de posicion (moviendose o sosteniendo)
} r1_dc_mode_t;

// Bits de r1_sample_t.flags
#define R1_SF_MARK   (1u << 0)   // MARK recibido en esta muestra
#define R1_SF_FC     (1u << 1)   // FC de la junta presionado
#define R1_SF_REF    (1u << 2)   // PID_STEP: la referencia ya cambio

// Bits de fc_mask (1 = presionado)
#define R1_FC_MAIN_BASE      (1u << 0)
#define R1_FC_MAIN_SHOULDER  (1u << 1)
#define R1_FC_MAIN_ELBOW     (1u << 2)
#define R1_FC_AUX_CART_1     (1u << 0)
#define R1_FC_AUX_CART_2     (1u << 1)
#define R1_FC_AUX_VENTOSA    (1u << 2)

// Eventos del MAIN (r1_main_status_t.event)
typedef enum {
  R1_MAIN_EV_NONE = 0,
  R1_MAIN_EV_ELBOW_DONE,   // El codo llego al objetivo
  R1_MAIN_EV_STOPPED,
  R1_MAIN_EV_ZERO_OK,
  R1_MAIN_EV_LIMIT_BASE,   // Base frenada por llegar al limite por software (con cero fijado)
  R1_MAIN_EV_LIMIT_SHOULDER,
  R1_MAIN_EV_LIMIT_ELBOW,  // Objetivo del codo recortado
  R1_MAIN_EV_LINK_LOST,
  R1_MAIN_EV_LINK_OK,
  // v4
  R1_MAIN_EV_TEST_DONE,
  R1_MAIN_EV_TEST_ABORTED,
  R1_MAIN_EV_DONE_BASE,       // PID: llego al objetivo (sigue sosteniendo)
  R1_MAIN_EV_DONE_SHOULDER,
  R1_MAIN_EV_FAULT_BASE,      // PID cortado (bloqueo o FC): queda frenada
  R1_MAIN_EV_FAULT_SHOULDER,
  R1_MAIN_EV_SEEK_DONE,       // Codo: FC encontrado (elbow_seek_steps)
  R1_MAIN_EV_SEEK_FAIL,
} r1_main_event_t;

// Eventos del AUX (r1_aux_status_t.event): mismos valores que cart_event_t de AUX_MCU/main/cart.h
typedef enum {
  R1_AUX_EV_NONE = 0,
  R1_AUX_EV_DONE,
  R1_AUX_EV_STOPPED,
  R1_AUX_EV_LIMIT_FC1,
  R1_AUX_EV_LIMIT_FC2,
  R1_AUX_EV_DIR_INVERTED,
  R1_AUX_EV_SOFT_LIMIT,
  R1_AUX_EV_NO_REF,
  R1_AUX_EV_HOME_OK,
  R1_AUX_EV_HOME_FAIL,
  R1_AUX_EV_JOG_TIMEOUT,
  R1_AUX_EV_LINK_LOST,
  R1_AUX_EV_LINK_OK,
  R1_AUX_EV_SEEK_DONE,        // v4: FC encontrado (cart_seek_steps)
  R1_AUX_EV_SEEK_FAIL,
} r1_aux_event_t;

// ---------------------------------------------------------------------------
// Estructuras (little endian, empaquetadas; las tres placas son Xtensa little endian)
// ---------------------------------------------------------------------------
typedef struct __attribute__((packed)) {
  uint8_t magic;     // R1_PROTO_MAGIC
  uint8_t version;   // R1_PROTO_VERSION
  uint8_t type;      // r1_msg_type_t
  uint8_t seq;       // Sube con cada mensaje enviado por el nodo
} r1_hdr_t;

typedef struct __attribute__((packed)) {
  r1_hdr_t hdr;
} r1_heartbeat_t;

typedef struct __attribute__((packed)) {
  r1_hdr_t hdr;
  uint8_t ack_seq;   // seq del R1_MSG_CMD que se confirma
  uint8_t result;    // r1_result_t
} r1_ack_t;

typedef struct __attribute__((packed)) {
  r1_hdr_t hdr;
  uint8_t cmd;       // r1_cmd_t
  uint8_t joint;     // r1_joint_t (si aplica)
  uint8_t sub;       // r1_param_t / r1_test_t (si aplica)
  uint8_t pad;
  float a;
  float b;
  float c;
  float d;
} r1_cmd_msg_t;

typedef struct __attribute__((packed)) {
  r1_hdr_t hdr;
  float base_deg;         // Medido por el encoder
  float shoulder_deg;     // Medido por el encoder
  float elbow_deg;        // Pasos contados
  float elbow_target_deg;
  int8_t base_duty;       // % de PWM aplicado [-100, 100]
  int8_t shoulder_duty;
  uint8_t flags;          // R1_FLAG_*
  uint8_t fc_mask;        // R1_FC_MAIN_*
  uint8_t event;          // r1_main_event_t (ultimo)
  uint8_t event_seq;      // Sube con cada evento nuevo
  // v4
  int32_t base_counts;    // Cuentas del encoder con ENC_SIGN aplicado
  int32_t shoulder_counts;
  float base_u;           // % aplicado (con decimales)
  float shoulder_u;
  float base_ref;         // PID: referencia del perfil en este instante
  float shoulder_ref;
  float base_target;      // PID: objetivo final
  float shoulder_target;
  int32_t elbow_steps;    // Pasos del codo desde el cero
  int32_t elbow_seek_steps; // Pasos (desde el cero) donde se encontro el FC en el ultimo SEEK
  uint8_t base_mode;      // r1_dc_mode_t
  uint8_t shoulder_mode;
  uint8_t test_state;     // r1_test_state_t
  uint8_t test_type;      // r1_test_t
  uint8_t test_joint;     // r1_joint_t
  uint8_t test_id;        // Sube con cada prueba nueva
  uint8_t test_reason;    // r1_test_reason_t
  uint8_t test_marks;
  uint16_t test_n;        // Muestras guardadas
  uint8_t test_dt_ms;     // Periodo de muestreo de la prueba
  uint8_t pad;
} r1_main_status_t;

// Muestra de una prueba: u en centesimas de %, cuentas del encoder (con ENC_SIGN) y flags R1_SF_*
typedef struct __attribute__((packed)) {
  int32_t counts;
  int16_t u_x100;
  uint8_t flags;
} r1_sample_t;

#define R1_CHUNK_SAMPLES 32
typedef struct __attribute__((packed)) {
  r1_hdr_t hdr;
  uint8_t test_id;
  uint8_t joint;
  uint8_t type;           // r1_test_t
  uint8_t dt_ms;
  uint16_t chunk;         // Indice de esta parte
  uint16_t total;         // Muestras totales de la prueba
  uint8_t n;              // Muestras validas en esta parte
  uint8_t pad;
  r1_sample_t s[R1_CHUNK_SAMPLES];
} r1_test_chunk_t;

typedef struct __attribute__((packed)) {
  r1_hdr_t hdr;
  float cart_mm;
  float cart_target_mm;
  uint8_t cart_mode;      // cart_mode_t del AUX
  uint8_t flags;          // R1_FLAG_*
  uint8_t fc_mask;        // R1_FC_AUX_*
  uint8_t event;          // r1_aux_event_t (ultimo)
  uint8_t event_seq;
  // v4
  int32_t cart_steps;      // Pasos desde el cero
  int32_t cart_seek_steps; // Pasos (desde el cero) donde se encontro el FC en el ultimo SEEK
} r1_aux_status_t;

// ESP-NOW admite hasta 250 bytes por paquete
#define R1_MAX_MSG_LEN 250
_Static_assert(sizeof(r1_hdr_t) == 4, "r1_hdr_t");
_Static_assert(sizeof(r1_cmd_msg_t) <= R1_MAX_MSG_LEN, "r1_cmd_msg_t");
_Static_assert(sizeof(r1_main_status_t) <= R1_MAX_MSG_LEN, "r1_main_status_t");
_Static_assert(sizeof(r1_aux_status_t) <= R1_MAX_MSG_LEN, "r1_aux_status_t");
_Static_assert(sizeof(r1_test_chunk_t) <= R1_MAX_MSG_LEN, "r1_test_chunk_t");

// ---------------------------------------------------------------------------
// Utilidades (r1_protocol.c)
// ---------------------------------------------------------------------------

// Completa la cabecera con magic, version y tipo; seq lo pone quien envia
void r1_hdr_init(r1_hdr_t *h, r1_msg_type_t type, uint8_t seq);

// Largo esperado de un tipo de mensaje (0 si el tipo no existe)
size_t r1_msg_len(uint8_t type);

// Valida magic, version, tipo conocido y largo exacto. Devuelve el tipo o 0 si no es valido
uint8_t r1_msg_check(const void *data, size_t len);

// MAC de un nodo segun las constantes R1_MAC_*
void r1_node_mac(r1_node_t node, uint8_t mac[6]);

// false si la MAC sigue en FF:FF:FF:FF:FF:FF (todavia no se anoto)
bool r1_mac_is_set(const uint8_t mac[6]);

// Imprime por log la MAC STA de esta placa, para copiarla en R1_MAC_*
void r1_log_own_mac(const char *node_name);

// Recorta v a los limites. Devuelve true si hubo que recortar
bool r1_clamp(const r1_limit_t *lim, float *v);

const char *r1_joint_name(r1_joint_t j);
const char *r1_result_name(r1_result_t r);
const char *r1_main_event_name(r1_main_event_t e);
const char *r1_aux_event_name(r1_aux_event_t e);
const char *r1_param_name(r1_param_t p);       // Nombre corto en mayusculas (CPR, KP, ...)
int r1_param_from_name(const char *name);      // -1 si no existe
const char *r1_test_name(r1_test_t t);         // DIR, RAMP, ...
int r1_test_from_name(const char *name);
const char *r1_test_state_name(r1_test_state_t s);
const char *r1_test_reason_name(r1_test_reason_t r);
const char *r1_dc_mode_name(r1_dc_mode_t m);

#ifdef __cplusplus
}
#endif

#endif
