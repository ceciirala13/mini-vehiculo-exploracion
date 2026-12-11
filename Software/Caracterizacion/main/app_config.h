/**
 * @file app_config.h
 * @brief Caracterizacion de UN motor de rueda del rover (ESP32-S3).
 *
 * Los dos motores traseros son iguales: se caracteriza uno solo (MOTOR_UNDER_TEST) y los
 * resultados valen para los dos. Pines tomados del rover (Integrado Control WiFi).
 */

#pragma once

#include "driver/gpio.h"

/* =========================================================================
 * 1. MOTOR BAJO PRUEBA
 *    1 = M1 (rueda trasera izquierda, encoder izquierdo)
 *    2 = M2 (rueda trasera derecha,   encoder derecho)
 * ========================================================================= */
#define MOTOR_UNDER_TEST                1

/* DRV8873H en modo PWM: IN1/IN2 con PWM, DISABLE activo en alto (salidas Hi-Z) */
#define MOTOR_PWM_FREQ_HZ               20000

#define M1_PIN_IN1                      GPIO_NUM_7
#define M1_PIN_IN2                      GPIO_NUM_8
#define M1_PIN_DISABLE                  GPIO_NUM_42

#define M2_PIN_IN1                      GPIO_NUM_14
#define M2_PIN_IN2                      GPIO_NUM_15
#define M2_PIN_DISABLE                  GPIO_NUM_16

/* Encoders Hall en cuadratura (PCNT, x4). 11 PPR x 4 x 1:45 = 1980 cuentas por vuelta de rueda */
#define ENC_LEFT_PIN_A                  GPIO_NUM_44     /* RXD0 */
#define ENC_LEFT_PIN_B                  GPIO_NUM_43     /* TXD0 (la ROM escribe el log de arranque) */
#define ENC_RIGHT_PIN_A                 GPIO_NUM_21
#define ENC_RIGHT_PIN_B                 GPIO_NUM_38
#define ENC_GLITCH_NS                   1000

#if MOTOR_UNDER_TEST == 1
#define TEST_PIN_IN1                    M1_PIN_IN1
#define TEST_PIN_IN2                    M1_PIN_IN2
#define TEST_PIN_DISABLE                M1_PIN_DISABLE
#define OTHER_PIN_IN1                   M2_PIN_IN1
#define OTHER_PIN_IN2                   M2_PIN_IN2
#define OTHER_PIN_DISABLE               M2_PIN_DISABLE
#define TEST_ENC_A                      ENC_LEFT_PIN_A
#define TEST_ENC_B                      ENC_LEFT_PIN_B
#define TEST_MOTOR_NAME                 "M1 (izquierda)"
#elif MOTOR_UNDER_TEST == 2
#define TEST_PIN_IN1                    M2_PIN_IN1
#define TEST_PIN_IN2                    M2_PIN_IN2
#define TEST_PIN_DISABLE                M2_PIN_DISABLE
#define OTHER_PIN_IN1                   M1_PIN_IN1
#define OTHER_PIN_IN2                   M1_PIN_IN2
#define OTHER_PIN_DISABLE               M1_PIN_DISABLE
#define TEST_ENC_A                      ENC_RIGHT_PIN_A
#define TEST_ENC_B                      ENC_RIGHT_PIN_B
#define TEST_MOTOR_NAME                 "M2 (derecha)"
#else
#error "MOTOR_UNDER_TEST debe ser 1 o 2"
#endif

/* =========================================================================
 * 2. PARAMETROS POR DEFECTO (se cambian en marcha con PARAM y se guardan en NVS con PARAMSAVE)
 *    Angulos en grados de RUEDA, u en % de PWM.
 * ========================================================================= */
#define DEF_CPR                         1980.0f  /* cuentas x4 por vuelta de rueda */
#define DEF_GEAR                        1.0f     /* reduccion externa (no hay) */
#define DEF_ENC_SIGN                    -1.0f    /* el rover cuenta al reves con u > 0 (ENC_*_INVERT = 1) */
#define DEF_MOTOR_SIGN                  1.0f
#define DEF_KP                          0.5f     /* % por grado */
#define DEF_KI                          0.0f     /* % por grado*s */
#define DEF_KD                          0.01f    /* % por grado/s */
#define DEF_U_MAX                       60.0f    /* saturacion del PID [%] */
#define DEF_DEADBAND                    0.0f     /* compensacion de zona muerta [%] */
#define DEF_TOL                         2.0f     /* tolerancia de posicion [grados] */
#define DEF_VMAX                        360.0f   /* perfil [grados/s] (0 = escalon puro) */
#define DEF_ACCEL                       1500.0f  /* perfil [grados/s^2] (0 = sin rampa) */
#define DEF_TEST_UCAP                   60.0f    /* tope de |u| en STEP y CPR [%] */
#define DEF_SLEW                        200.0f   /* variacion max de u en CPR [%/s] (0 = sin limite) */
#define DEF_SETTLE_MS                   300.0f   /* tiempo dentro de TOL para "llego" [ms] */
#define DEF_STALL_U                     30.0f    /* bloqueo: |u| >= esto sin cuentas por STALL_MS */
#define DEF_KFF_V                       0.0f     /* prealimentacion u += KFF_V * vref (= 1/K) */
#define DEF_KFF_A                       0.0f     /* prealimentacion u += KFF_A * aref (= tau/K) */
/* Control de velocidad (modo VEL y prueba VEL_STEP). Usa tambien KFF_V, DEADBAND y U_MAX */
#define DEF_VKP                         0.05f    /* % por grado/s de error */
#define DEF_VKI                         0.5f     /* % por grado */
#define DEF_VACC                        0.0f     /* rampa de la referencia [grados/s^2] (0 = escalon) */
#define DEF_VEL_N                       5.0f     /* velocidad medida en VEL_N periodos (5 x 8 ms = 40 ms) */

/* =========================================================================
 * 3. CONTROL Y PRUEBAS
 * ========================================================================= */
#define CTRL_PERIOD_MS                  8        /* Tm (igual que r1_ident / motor_ident.py) */
#define CTRL_TASK_CORE                  1
#define CTRL_TASK_PRIO                  10
#define CTRL_TASK_STACK                 4096

#define TEST_BUF_SAMPLES                8000     /* 64 s a 8 ms; CPR muestrea cada 40 ms */
#define TEST_CPR_DT_MS                  40
#define STALL_MS                        1000
#define VEL_N_MAX                       25       /* ventana maxima de la velocidad medida (200 ms) */
#define VEL_MAX_DEG_S                   5000.0f  /* tope de la referencia de velocidad */

/* =========================================================================
 * 4. ENLACE CON LA PC (USB nativo, protocolo de texto; ver README)
 * ========================================================================= */
#define PC_LINE_MAX                     160
#define PC_RX_BUF                       1024
#define PC_TX_BUF                       4096
#define PC_WRITE_TIMEOUT_MS             50
#define PC_TASK_STACK                   6144
#define PC_TASK_PRIO                    5
#define STREAM_MAX_HZ                   50
#define STREAM_TASK_STACK               4096
#define STREAM_TASK_PRIO                4
