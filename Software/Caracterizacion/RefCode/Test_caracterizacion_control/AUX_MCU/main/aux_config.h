// aux_config.h
// Pinout y parametros del AUX MCU (ESP32): carrito, herramienta, bomba y finales de carrera.
// Todo lo que se pueda querer cambiar despues esta aca. Pinout segun DiagramaElectrico.drawio.
// Sin WiFi propio: todas las ordenes llegan del HOST por ESP-NOW (r1_link).

#ifndef AUX_CONFIG_H
#define AUX_CONFIG_H

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "r1_protocol.h"   // Limites por defecto y canal, comunes a los tres MCU

// ---------------------------------------------------------------------------
// Pinout
// ---------------------------------------------------------------------------
// Carrito: NEMA con DRV8825 (STEP/DIR; M0-M2, RESET, SLEEP y ENABLE como en TestNema)
#define PIN_CART_STEP  GPIO_NUM_21
#define PIN_CART_DIR   GPIO_NUM_23

// Finales de carrera
#define PIN_FC1        GPIO_NUM_4   // FC 1 carrito: extremo x = 0 (homing)
#define PIN_FC2        GPIO_NUM_22   // FC 2 carrito: extremo x = maximo
#define PIN_FC_VENTOSA GPIO_NUM_15   // FC de la ventosa (solo se lee y se muestra)

// L298N: canal A (IN1/IN2, GPIO 25/26) = bomba de vacio, canal B (IN3/IN4, GPIO 18/19) = herramienta
// (End effector). ENA/ENB con jumper
#define PIN_PUMP_IN1   GPIO_NUM_27
#define PIN_PUMP_IN2   GPIO_NUM_14
#define PIN_TOOL_IN3   GPIO_NUM_18
#define PIN_TOOL_IN4   GPIO_NUM_19

// ---------------------------------------------------------------------------
// Finales de carrera
// ---------------------------------------------------------------------------
// Contacto NA a GND: presionado = 0.
// Los FC del carrito SIEMPRE usan el pull-up interno (no hay resistencia externa).
// El de la ventosa se puede cambiar si se usa un sensor con salida propia.
#define FC_ACTIVE_LEVEL         0
#define FC_VENTOSA_PULLUP       1
#define FC_POLL_MS          5      // Lectura para mostrar el estado (con antirrebote)
#define FC_DEBOUNCE_MS      20
#define FC_ISR_CONFIRM      2      // Lecturas activas seguidas en la ISR del stepper para cortar
// 0 = los FC del carrito solo se leen y se informan (etapa actual): NO detienen el motor y el
//     homing queda deshabilitado. Cuidado con los extremos del riel.
// 1 = la ISR del DRV8825 corta el movimiento al llegar a FC1/FC2 y se habilita el homing
#define CART_FC_STOP_ENABLE 0

// ---------------------------------------------------------------------------
// Carrito
// ---------------------------------------------------------------------------
#define CART_STEPS_PER_REV  200      // NEMA 1.8 grados
#define CART_MICROSTEPS     1        // M0-M2 sin conectar = paso completo
// Avance del carrito por vuelta del motor [mm]. MEDIR Y AJUSTAR:
//   correa GT2 + polea de 20 dientes = 40 mm; husillo T8 = 8 mm; cremallera = pi * diametro primitivo
#define CART_MM_PER_REV     40.0f
// Nivel de DIR con el que el carrito se aleja de FC1 (x crece). Si al pedir +x va hacia FC1, cambiar a 0
#define CART_DIR_POSITIVE   1

#define CART_X_MIN_MM       R1_LIM_CART_MIN_MM   // Limites por software (activos una vez fijado el cero)
#define CART_X_MAX_MM       R1_LIM_CART_MAX_MM

#define CART_SPEED_MIN_MMS     5.0f
#define CART_SPEED_MAX_MMS     150.0f   // Sin rampa: subir con cuidado (el NEMA pierde pasos)
#define CART_SPEED_DEFAULT_MMS 50.0f

#define CART_HOME_SPEED_MMS    20.0f   // Busqueda de FC1
#define CART_HOME_BACKOFF_MM   5.0f    // Al tocar FC1 se fija x = 0 y se retrocede esto
#define CART_HOME_TIMEOUT_MS   90000   // 1.2 m a 20 mm/s = 60 s

// Jog (mantener presionado): si deja de llegar el refresco de la orden, el carrito se detiene
#define CART_JOG_TIMEOUT_MS    400

// ---------------------------------------------------------------------------
// Herramienta y bomba (L298N, PWM sobre INx, 2 kHz)
// ---------------------------------------------------------------------------
#define TOOL_PCT_DEFAULT    50       // Velocidad fija de la herramienta [% PWM]
#define TOOL_DIR_DEFAULT    1        // 1 = IN3 con PWM, 0 = IN4 con PWM
#define PUMP_PCT_DEFAULT    100
#define PUMP_DIR_DEFAULT    1        // 1 = IN1 con PWM, 0 = IN2 con PWM. Respetar la polaridad
#define ACT_PCT_MIN         20       // Debajo de esto el motor suele no arrancar
#define ACT_PCT_MAX         100

// Ambos canales del L298N comparten el timer (misma frecuencia)
#define ACT_LEDC_TIMER      LEDC_TIMER_0
#define PUMP_CH_IN1         LEDC_CHANNEL_0
#define PUMP_CH_IN2         LEDC_CHANNEL_1
#define TOOL_CH_IN3         LEDC_CHANNEL_2
#define TOOL_CH_IN4         LEDC_CHANNEL_3

// ---------------------------------------------------------------------------
// Tareas (ESP32 de dos nucleos; las prioridades siguen valiendo)
// ---------------------------------------------------------------------------
#define CART_TASK_PRIORITY  10
#define CART_TASK_STACK     4096
#define CART_QUEUE_LEN      8
#define CART_TASK_PERIOD_MS 20

#define LINK_TASK_PRIORITY  9
#define LINK_TASK_STACK     4096
#define LINK_TASK_PERIOD_MS 10

#endif
