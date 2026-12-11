// main_config.h
// Pinout y parametros del MAIN MCU (ESP32-S3 #1): base y hombro (DC + encoder) y codo (stepper).
// Proyecto de caracterizacion y control: base y hombro en lazo abierto (% de PWM), en pruebas de
// caracterizacion ejecutadas por el MCU, o con PID de posicion. Todas las ordenes llegan del HOST.
// EL PINOUT ES EL MISMO QUE EN Test_integrado_control_LC: no cambiarlo.
// Pinout segun TestNema y DiagramaElectrico.drawio (revision 2026-11-15).
// Los limites de cada junta estan en r1_protocol.h (comunes a los tres MCU).

#ifndef MAIN_CONFIG_H
#define MAIN_CONFIG_H

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "r1_protocol.h"

// ---------------------------------------------------------------------------
// Pinout
// ---------------------------------------------------------------------------
// Base: DRV8874 derecho (PMODE en alto = control PWM por IN1/IN2)
#define BASE_PIN_EN      GPIO_NUM_21   
#define BASE_PIN_PH      GPIO_NUM_20  
#define BASE_PIN_PMODE   GPIO_NUM_47
#define BASE_ENC_A       GPIO_NUM_4
#define BASE_ENC_B       GPIO_NUM_5

// Hombro: DRV8874 izquierdo
#define SHOULDER_PIN_EN     GPIO_NUM_1
#define SHOULDER_PIN_PH     GPIO_NUM_2
#define SHOULDER_PIN_PMODE  GPIO_NUM_38   
#define SHOULDER_ENC_A      GPIO_NUM_6
#define SHOULDER_ENC_B      GPIO_NUM_7

// Codo: NEMA + DRV8825
#define ELBOW_PIN_STEP   GPIO_NUM_17
#define ELBOW_PIN_DIR    GPIO_NUM_14

// Finales de carrera (contacto NA a GND, pull-up interno: presionado = 0). Solo se leen y se muestran
#define FC_PIN_BASE      GPIO_NUM_11
#define FC_PIN_SHOULDER  GPIO_NUM_9
#define FC_PIN_ELBOW     GPIO_NUM_13
#define FC_ACTIVE_LEVEL  0
#define FC_POLL_MS       5
#define FC_DEBOUNCE_MS   20

// ---------------------------------------------------------------------------
// Juntas DC (base y hombro): valores POR DEFECTO de los parametros
// ---------------------------------------------------------------------------
// Todos se pueden cambiar en marcha (R1_CMD_PARAM / "PARAM <junta> <nombre> <valor>") y se guardan en
// NVS con PARAM_SAVE; lo guardado en NVS tiene prioridad sobre estos valores.
// grados de junta = cuentas * 360 / (CPR * GEAR) * ENC_SIGN
//
// Base: JGB37-520 12 V, encoder Hall 11 PPR en el eje del motor, reduccion 1:810 (12 rpm en vacio,
// 93 kg.cm de torque de bloqueo). CPR = 11 * 4 * 810 = 35640 cuentas x4 por vuelta del eje de salida.
#define BASE_CPR            35640.0f
#define BASE_GEAR_RATIO     1.0f     // Reduccion externa motor -> junta. MEDIR (prueba CPR)
#define BASE_ENC_SIGN       1        // -1 si el angulo baja con PWM positivo (prueba DIR)
#define BASE_MOTOR_SIGN     1        // -1 para invertir el sentido del motor sin recablear

// Hombro: 36GP-555 planetario 12 V, encoder 16 PPR en el eje del motor. La hoja de datos no dice
// que reduccion se compro (1:5.2 ... 1:721): se usa 1:369 (22 rpm, 45 kg.cm) como valor inicial.
// CPR = 16 * 4 * 369 = 23616. CONFIRMAR CON LA PRUEBA CPR antes de usar el PID.
#define SHOULDER_CPR        23616.0f
#define SHOULDER_GEAR_RATIO 1.0f
#define SHOULDER_ENC_SIGN   1
#define SHOULDER_MOTOR_SIGN 1

// PID de posicion: valores GENERICOS para arrancar, a reemplazar con los de la identificacion
// (r1_ident.py). Unidades: u en % de PWM, error en grados de junta.
#define DC_KP_DEFAULT        2.0f    // % por grado
#define DC_KI_DEFAULT        0.5f    // % por grado.s
#define DC_KD_DEFAULT        0.05f   // % por grado/s
#define DC_U_MAX_DEFAULT     60.0f   // Saturacion del PID [%]
#define DC_DEADBAND_DEFAULT  0.0f    // Compensacion de zona muerta [%] (sale de la prueba RAMP)
#define DC_TOL_DEFAULT       0.5f    // [grados]
#define DC_VMAX_DEFAULT      20.0f   // Perfil de referencia [grados/s]
#define DC_ACCEL_DEFAULT     40.0f   // [grados/s^2]
#define DC_SETTLE_MS_DEFAULT 300
#define DC_HOLD_LINK_DEFAULT 1       // Con PID activo y sin enlace: sostener la posicion
// Prealimentacion de velocidad y aceleracion del perfil: u_ff = KFF_V * vref + KFF_A * aref.
// Del modelo G_pos = K / (s (tau s + 1)): KFF_V = 1 / K, KFF_A = tau / K. 0 = desactivada.
#define DC_KFF_V_DEFAULT     0.0f    // % por grado/s
#define DC_KFF_A_DEFAULT     0.0f    // % por grado/s^2

// Seguridad de las pruebas (los motores son muy fuertes: arrancar con topes bajos)
#define DC_TEST_UCAP_DEFAULT 40.0f   // Tope de |u| en pruebas de lazo abierto [%]
#define DC_SLEW_DEFAULT      200.0f  // Variacion maxima de u [%/s] en lazo abierto (no en STEP)
#define DC_STALL_U_DEFAULT   30.0f   // Bloqueo: |u| >= esto sin cuentas nuevas por DC_STALL_MS
#define DC_STALL_MS          1000
#define DC_FC_STOP_DEFAULT   1       // El FC de la junta corta pruebas y PID

// Lazo abierto: % de PWM pedido por el HOST, con signo
#define DC_DUTY_MAX_PCT     100      // Tope del % aceptado (bajar para las primeras pruebas)

// Proteccion por encoder: con el cero fijado, si la junta pasa su limite por software girando hacia
// afuera, se frena (lazo abierto) o se corta la prueba. 0 = desactivada
#define DC_SOFT_LIMIT_STOP  1

// Lazo de control (tarea en el core 1)
#define CTRL_PERIOD_MS      8        // Tm, igual que el informe
#define CTRL_TASK_PRIORITY  10
#define CTRL_TASK_STACK     4096
#define TEST_BUF_SAMPLES    4000     // 4000 * 7 B = 28 kB; 32 s a 8 ms
#define TEST_CPR_DT_MS      40       // Muestreo de la prueba CPR

// PWM de los DRV8874: ambos comparten el timer (misma frecuencia)
#define DC_LEDC_TIMER       LEDC_TIMER_0
#define BASE_CH_IN1         LEDC_CHANNEL_0
#define BASE_CH_IN2         LEDC_CHANNEL_1
#define SHOULDER_CH_IN1     LEDC_CHANNEL_2
#define SHOULDER_CH_IN2     LEDC_CHANNEL_3

// ---------------------------------------------------------------------------
// Codo (stepper, lazo abierto)
// ---------------------------------------------------------------------------
#define ELBOW_STEPS_PER_REV 200      // NEMA 1.8 grados
#define ELBOW_MICROSTEPS    1        // M0-M2 sin conectar = paso completo
#define ELBOW_GEAR_RATIO    1.0f     // Valor por defecto del parametro GEAR del codo. MEDIR
#define ELBOW_DIR_POSITIVE  1        // Nivel de DIR con el que el angulo crece
#define ELBOW_SPEED_DPS     30.0f    // Velocidad inicial (se cambia con SPEED CODO)
#define ELBOW_SPEED_MIN_DPS 1.0f
#define ELBOW_SPEED_MAX_DPS 90.0f    // Sin rampa: subir con cuidado (el NEMA pierde pasos)

// ---------------------------------------------------------------------------
// Tareas
// ---------------------------------------------------------------------------
#define LINK_TASK_PRIORITY  9
#define LINK_TASK_STACK     4096
#define LINK_TASK_PERIOD_MS 10       // Supervision (limites, fin del codo) y envio de estado

#endif
