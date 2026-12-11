/**
 * @file app_config.h
 * @brief Single-board rover configuration: pins, Wi-Fi, camera, task layout, motion tunables.
 *
 * Target: ESP32-S3-WROOM-1-N8R8 (8 MB flash, 8 MB octal PSRAM), custom board
 * SDK:    ESP-IDF v6.x
 *
 * This board does everything: sensors, motors, steering, ArduCAM camera,
 * Wi-Fi access point and web GUI.
 *
 * Core split:
 *   core 0 - Wi-Fi / lwIP, both HTTP servers, WebSocket telemetry, camera, drive bridge
 *   core 1 - motion control, IMU, BME690
 * so network and camera load never delays the 50 Hz motor loop.
 *
 * Never use GPIO26-32 (flash) or GPIO35-37 (octal PSRAM) on this module.
 * UART0 (GPIO43/44) is not used as a serial port: the left encoder has those pins.
 * Console and flashing go through the native USB (GPIO19/20).
 */

#pragma once

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "hal/adc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* =========================================================================
 * 1. I2C BUSES (the S3 has two hardware controllers)
 * ========================================================================= */

/* --- Bus 0: MPU6050 6-axis IMU ---
 * To lend I2C0 to the camera instead: MPU6050_ENABLED 0 and CAM_I2C_PORT 0. */
#define MPU6050_ENABLED                 1
#define MPU6050_I2C_PORT                0
#define MPU6050_PIN_SDA                 GPIO_NUM_40
#define MPU6050_PIN_SCL                 GPIO_NUM_41
#define MPU6050_I2C_FREQ_HZ             400000
#define MPU6050_I2C_ADDR                0x68

/* Mounting: rotate the sensor axes 90 deg about z before the orientation filter.
 * Robot frame: x = width, y = length, z = normal to the robot plane.
 *   1: new x = -old y, new y = old x   (old x is now y, old y is now -x)
 *   0: sensor axes used as they are */
#define IMU_ROTATE_Z_90                 1
/* Flip the sign of the horizon angles if one moves the wrong way (1 or -1) */
#define IMU_ROLL_SIGN                   1
#define IMU_PITCH_SIGN                  1

/* --- Bus 1: BME690 environmental sensor --- */
#define BME690_I2C_PORT                 1
#define BME690_PIN_SDA                  GPIO_NUM_5
#define BME690_PIN_SCL                  GPIO_NUM_6
#define BME690_I2C_FREQ_HZ              400000
#define BME690_I2C_ADDR                 0x76  /* SDO to GND -> 0x76, SDO to VDD -> 0x77 */

/* BME690 (gas sensing disabled; temperature, humidity and pressure only) */
#define BME690_AMB_TEMP_INIT_C          25

/* =========================================================================
 * 2. STEERING SERVO (LEDC PWM, 50 Hz)
 * ========================================================================= */
#define SERVO_PIN_PWM                   GPIO_NUM_39
#define SERVO_LEDC_TIMER                LEDC_TIMER_0
#define SERVO_LEDC_MODE                 LEDC_LOW_SPEED_MODE
#define SERVO_LEDC_CHANNEL              LEDC_CHANNEL_0
#define SERVO_LEDC_DUTY_RES             LEDC_TIMER_13_BIT
#define SERVO_LEDC_FREQ_HZ              50

#define SERVO_MIN_PULSE_US              500     /* 0 deg   */
#define SERVO_MAX_PULSE_US              2500    /* 180 deg */

/* Steering geometry: steering angle (deg, + = right) -> servo angle */
#define SERVO_CENTER_DEG                90.0f   /* servo angle with wheels straight (trim here) */
/* Largest wheel angle the servo really reaches, each side. With the steering
 * linkage connected the servo only gets the front wheels to ~20 deg, however far
 * it is commanded (unloaded it turns fine, and the supply does not sag: it runs
 * out of torque). Commanding more only stalls it: it heats up and draws its
 * stall current without moving the wheels. A full steering command (+-45 from
 * the GUI) is scaled to this angle, and the rear wheels add the rest of the turn
 * (STEER_ASSIST_GAIN, section 4). Raise it only after a stronger servo or a
 * lighter linkage has been checked with the servo test. */
#define SERVO_MAX_STEER_DEG             20.0f
#define SERVO_INVERT                    1       /* 1 if + steering turns the wheels left (checked: inverted) */

/* =========================================================================
 * 3. DC MOTORS (MCPWM -> 2x DRV8873H)
 * ========================================================================= */
#define MOTOR_PWM_FREQ_HZ               20000

/* Motor 1 */
#define M1_PIN_IN1                      GPIO_NUM_7
#define M1_PIN_IN2                      GPIO_NUM_8
#define M1_PIN_DISABLE                  GPIO_NUM_42     /* active HIGH = outputs Hi-Z (was GPIO9, now the power-board battery ADC) */

/* Motor 2 */
#define M2_PIN_IN1                      GPIO_NUM_14
#define M2_PIN_IN2                      GPIO_NUM_15
#define M2_PIN_DISABLE                  GPIO_NUM_16
/* The DRV8873 nFAULT outputs are no longer read (GPIO21/38 now go to the encoders).
 * The drivers still protect themselves (over-current, over-temperature), the
 * firmware just isn't told. */

/* =========================================================================
 * 3b. WHEEL ENCODERS (Hall, quadrature, PCNT)
 *     11 PPR on the motor shaft, 1:34 gearbox, built-in pull-ups.
 *     Measured on the bench (Software/Caracterizacion, CPR test, 3 runs of 10
 *     marks): 1497.6 +- 71 counts per wheel turn = 11 x 4 x 34 = 1496, so the
 *     gearbox is 1:34, not the 1:45 assumed before (that gave 1980).
 *     POWER THE ENCODERS FROM 3.3 V: their pull-ups go to their supply.
 * ========================================================================= */
#define ENC_LEFT_PIN_A                  GPIO_NUM_44     /* RXD0, module pin 36 */
#define ENC_LEFT_PIN_B                  GPIO_NUM_43     /* TXD0, module pin 37. The ROM prints its boot log
                                                         * here for ~100 ms after reset; tested OK without a
                                                         * series resistor. encoders_init() takes the pin back. */
#define ENC_RIGHT_PIN_A                 GPIO_NUM_21     /* old M1 nFAULT */
#define ENC_RIGHT_PIN_B                 GPIO_NUM_38     /* old M2 nFAULT */

#define ENC_LEFT_INVERT                 1       /* counted backwards when driving forward (bench test) */
#define ENC_RIGHT_INVERT                1       /* counted backwards when driving forward (bench test) */

#define ENC_MOTOR_PPR                   11      /* pulses per motor revolution, per phase */
#define ENC_GEAR_RATIO                  34.0f   /* motor revolutions per wheel revolution (measured, see above) */
#define ENC_COUNTS_PER_WHEEL_REV        (ENC_MOTOR_PPR * 4 * ENC_GEAR_RATIO)   /* x4 decoding = 1496 */
#define WHEEL_DIAMETER_M                0.060f  /* rear (driven) wheels, measured: 60 mm */
/* The other wheels have no encoder; their sizes are kept here for reference.
 * Front 60 mm (same as rear). Middle 55 mm: its axle sits 2.5 mm higher
 * relative to the ground than the front and rear ones, so on flat ground the
 * middle wheels carry less weight unless their suspension makes up for it. */
#define WHEEL_FRONT_DIAMETER_M          0.060f
#define WHEEL_MIDDLE_DIAMETER_M         0.055f

#define ENC_GLITCH_NS                   1000    /* ignore pulses shorter than 1 us (motor noise) */
#define ENC_SPEED_WINDOW_SAMPLES        2       /* speed over 2 motion periods = 40 ms (the speed PI below was
                                                 * tuned with a 40 ms window: a longer one adds delay and the
                                                 * PI overshoots ~30 %). 1 count in 40 ms = 6 deg/s = 1 rpm. */
#define ENC_PCNT_HIGH_LIMIT             30000   /* hardware counter range, accumulated in software */
#define ENC_PCNT_LOW_LIMIT              -30000

/* 1 = count every edge of ENC_DIAG_PIN_1 and ENC_DIAG_PIN_2 separately on the two
 * spare PCNT units and log them every 2 s with the level of all four encoder pins.
 * A phase whose edge count stays at 0 while the wheel turns is not reaching the S3. */
#define ENC_DIAG                        0
#define ENC_DIAG_PIN_1                  ENC_LEFT_PIN_A
#define ENC_DIAG_PIN_2                  ENC_LEFT_PIN_B

/* =========================================================================
 * 3c. BATTERY VOLTAGE (ADC1, works with Wi-Fi on)
 *     Same conditioning circuit on both boards (battery_sensor.kicad_sch):
 *     ENT_BAT -> 65k / 10k divider -> two unity-gain Sallen-Key low-pass
 *     stages (LM358 on 3.3 V) -> ADC_BAT.  V_adc = V_bat * 10 / 75.
 *     The LM358 output tops out at ~1.8 V on a 3.3 V supply, so the highest
 *     voltage it can report is ~13.5 V (a full 3S pack gives 1.68 V).
 * ========================================================================= */
#define BAT_ADC_ATTEN                   ADC_ATTEN_DB_12 /* 0..~3.1 V input range */
#define BAT_ADC_SAMPLES                 16      /* samples averaged per reading */
#define BAT_FILTER_ALPHA                0.2f    /* EMA on the readings (1.0 = no filter) */
/* Below this the battery counts as not connected (GUI shows N/D). With the battery
 * off the power board's LM358 loses its supply and GPIO9 floats at ~0.2-1.5 V. */
#define BAT_PRESENT_MIN_V               4.0f

/* Power board battery (motors), ADC_BAT of the drivers board */
#define BAT_MOTORS_PIN                  GPIO_NUM_9      /* ADC1_CH8 (was M1 DISABLE) */
#define BAT_MOTORS_DIV_RATIO            (75.0f / 10.0f) /* (R4 + R15) / R15 */
#define BAT_MOTORS_CAL                  1.009f  /* trim: multimeter volts / reported volts (11.77 / 11.66) */
#define BAT_MOTORS_V_EMPTY              9.9f    /* 0 %   (3S LiPo, 3.3 V/cell) */
#define BAT_MOTORS_V_FULL               12.6f   /* 100 % (3S LiPo, 4.2 V/cell) */

/* Control board battery (ESP32-S3 board), ADC_BAT of the control board */
#define BAT_CTRL_PIN                    GPIO_NUM_2      /* ADC1_CH1 */
#define BAT_CTRL_DIV_RATIO              (75.0f / 10.0f) /* (R4 + R15) / R15 */
#define BAT_CTRL_CAL                    1.007f  /* 12.35 / 12.26 */
#define BAT_CTRL_V_EMPTY                9.9f    /* 0 %   (3S LiPo) */
#define BAT_CTRL_V_FULL                 12.6f   /* 100 % */

/* =========================================================================
 * 4. MOTION CONTROL TUNABLES (see motion_control.c / kinematics.c)
 * ========================================================================= */

/* Wheel mapping: which H-bridge drives which rear wheel, and polarity */
#define MOTOR_LEFT_IS_M1                1       /* 1: M1 = left rear, M2 = right rear */
#define MOTOR_LEFT_INVERT               0       /* 1 if + duty makes the left wheel go backwards */
#define MOTOR_RIGHT_INVERT              0

/* Ackermann geometry (meters) - STILL PLACEHOLDERS, MEASURE ON THE ROVER
 * (docs/tareas_pendientes.ipynb). With 6 wheels the middle and rear axles are
 * both fixed, so the turn centre lies between them: use the distance from the
 * front axle to the midpoint of the middle and rear axles as the wheelbase.
 * The track is wheel centre to wheel centre; the chassis alone is 220 mm wide
 * and the rear wheels sit outside it, so 0.16 is surely too small. */
#define VEHICLE_WHEELBASE_M             0.20f   /* front axle to middle/rear midpoint */
#define VEHICLE_TRACK_M                 0.16f   /* distance between rear wheel centres */

/* Electronic differential in turns: the OUTER wheel keeps the commanded speed and
 * the INNER wheel slows down by the geometric ratio (R - T/2) / (R + T/2),
 * computed from the real front wheel angle (at most SERVO_MAX_STEER_DEG).
 * EDIFF_GAIN: 0.0 = both wheels same speed, 1.0 = full geometric ratio.
 *
 * Steering assist (the servo only reaches ~20 deg): the inner wheel is slowed
 * down a further STEER_ASSIST_GAIN x |steering command| (0..1, 1 = full
 * command). The speed difference between the rear wheels makes the rover yaw
 * (like a tank), so it turns tighter than the front wheels alone allow.
 * 0 = pure Ackermann, no assist.
 *
 * EDIFF_MIN_INNER_RATIO: the inner wheel never goes below this fraction of the
 * outer one, so it never stops or reverses. */
#define EDIFF_GAIN                      1.0f
#define STEER_ASSIST_GAIN               0.35f
#define EDIFF_MIN_INNER_RATIO           0.3f

/* Closed-loop wheel speed (encoders). A command of c % asks the wheel for
 * vref = c / 100 x WHEEL_MAX_RPM, and the duty is
 *
 *     duty = SPEED_CTRL_DEADBAND_PCT x sign(vref) + SPEED_CTRL_KFF_V x vref      (feed-forward)
 *          + SPEED_CTRL_KP x (vref - w) + SPEED_CTRL_KI x integral(vref - w)     (PI, at most +-MAX_CORR)
 *
 * with speeds in deg/s of the wheel. This keeps both wheels at the same speed
 * going straight and makes the slow inner wheel actually turn in curves.
 * 0 = open loop (duty = command, remapped by MOTOR_MIN_DUTY_PCT below).
 *
 * Values identified on the bench (Software/Caracterizacion, rear motor, wheel in
 * the air, 3S battery), see Caracterizacion/REPORTE_MOTOR.md:
 *   - steady state u = 44.7 % + 0.0473 %/(deg/s) x w for 150..700 deg/s
 *     (25..117 rpm); the wheel starts at u ~ 51 % and stops below ~ 41 %.
 *   - DEADBAND 42 % (a bit under 44.7, so slow speeds do not overshoot).
 *   - KP / KI: tuned in simulation of this loop (20 ms, 40 ms speed window)
 *     on the identified model; the same feed-forward with KP 0.03 / KI 0.2 at
 *     8 ms gave 3-11 % overshoot on the bench (150..700 deg/s steps).
 * Below ~100 deg/s (~17 rpm) static friction makes the wheel move in jerks. */
#define SPEED_CTRL_ENABLED              1
#define WHEEL_MAX_RPM                   119.0f  /* wheel rpm meant by a 100 % command (714 deg/s). Was 90 with the
                                                 * wrong 1980 counts/rev, i.e. the same real speed: 90 x 45 / 34.
                                                 * Keep it a bit below what the SLOWER wheel reaches at 100 % duty
                                                 * on the ground. */
#define SPEED_CTRL_DEADBAND_PCT         42.0f   /* feed-forward duty to get past the dead zone [%] */
#define SPEED_CTRL_KFF_V                0.0473f /* feed-forward [% duty per deg/s] */
#define SPEED_CTRL_KP                   0.02f   /* [% duty per deg/s of error] */
#define SPEED_CTRL_KI                   0.1f    /* [% duty per deg of accumulated error] */
#define SPEED_CTRL_MAX_CORR_PCT         30.0f   /* max PI correction added to the feed-forward duty */

/* Command limits */
#define MOTION_MAX_SPEED_PCT            100.0f  /* global cap on |duty| */

/* Slew-rate limits (smooth acceleration / deceleration) */
#define MOTION_ACCEL_PCT_PER_S          150.0f  /* |speed| increasing */
#define MOTION_DECEL_PCT_PER_S          300.0f  /* |speed| decreasing (normal) */
#define MOTION_ESTOP_DECEL_PCT_PER_S    1000.0f /* failsafe / e-stop: 100% -> 0 in 100 ms */
#define MOTION_STEER_DEG_PER_S          360.0f  /* steering command slew (command units, +-45 = full) */

/* Servo test (GUI "Prueba de servo"): moves the raw servo to 90 + offset deg,
 * offset -90..+90, ignoring the steering limits. The drive speed is forced to 0
 * while it is active, and it ends this long after the last test message. */
#define SERVO_TEST_TIMEOUT_MS           1500

/* Motor dead-band compensation: |cmd| below DEADBAND -> 0 (also with the speed
 * loop: below it the wheel is stopped). In OPEN LOOP (SPEED_CTRL_ENABLED 0 or
 * encoders not working) the output is remapped to MIN_DUTY..100 so small
 * commands still move; the speed loop has its own feed-forward instead.
 * Measured: the wheel needs ~51 % to start and stops below ~41 %. */
#define MOTOR_DEADBAND_PCT              2.0f
#define MOTOR_MIN_DUTY_PCT              42.0f   /* open loop only: measured dead zone (was 12) */

/* Arming: a command is "neutral" if |speed| is below this */
#define MOTION_NEUTRAL_SPEED_PCT        1.0f

/* Fail-safe: FAILSAFE if the drive bridge has not submitted a command for this long
 * (only happens if the bridge task stalls; a silent GUI gives neutral, see GUI_TIMEOUT_MS) */
#define LINK_TIMEOUT_MS                 500

/* =========================================================================
 * 5. WI-FI SOFT-AP
 * ========================================================================= */
#define WIFI_AP_SSID                    "ROVER_EXPLORER_AP"
#define WIFI_AP_PASS                    "rover1234"     /* >= 8 chars, "" = open network */
#define WIFI_AP_CHANNEL                 1
#define WIFI_AP_MAX_CONN                4
/* AP IP is the IDF default: 192.168.4.1 */

/* =========================================================================
 * 6. ARDUCAM MINI 2MP PLUS (OV2640) - original schematic pinout
 * ========================================================================= */
/* SPI: GPIO10-13 are the S3's FSPI IO_MUX pins, so SPI2_HOST uses them directly */
#define CAM_SPI_HOST                    SPI2_HOST
#define CAM_PIN_CS                      GPIO_NUM_10     /* CS_cam   */
#define CAM_PIN_MOSI                    GPIO_NUM_11     /* MOSI_cam */
#define CAM_PIN_SCK                     GPIO_NUM_12     /* SCK_cam  */
#define CAM_PIN_MISO                    GPIO_NUM_13     /* MISO_cam */
#define CAM_SPI_FREQ_HZ                 8000000         /* ArduChip limit */

/* SCCB: hardware I2C port, or -1 for software (bit-banged) SCCB.
 * Must not be a port used by an enabled sensor (MPU6050 = 0, BME690 = 1). */
#define CAM_I2C_PORT                    -1              /* software: both controllers are taken */
#define CAM_PIN_SDA                     GPIO_NUM_47     /* SDA_cam */
#define CAM_PIN_SCL                     GPIO_NUM_48     /* SCL_cam */
#define CAM_I2C_FREQ_HZ                 100000

#if MPU6050_ENABLED && (CAM_I2C_PORT == MPU6050_I2C_PORT)
#error "CAM_I2C_PORT collides with the MPU6050 bus: disable the MPU6050 or set CAM_I2C_PORT to -1"
#endif
#if CAM_I2C_PORT == BME690_I2C_PORT
#error "CAM_I2C_PORT collides with the BME690 bus: set CAM_I2C_PORT to -1"
#endif

/* Frame buffers (x2). With PSRAM they go there and up to 1600x1200 is allowed.
 * If PSRAM is missing, camera_service falls back to internal RAM and VGA. */
#define CAM_FRAME_BUF_SIZE_PSRAM        (512 * 1024)
#define CAM_MAX_RES_PSRAM               8               /* OV2640_RES_1600x1200 */
#define CAM_FRAME_BUF_SIZE_INTERNAL     (40 * 1024)
#define CAM_MAX_RES_INTERNAL            4               /* OV2640_RES_640x480 */
#define CAM_DEFAULT_RES                 2               /* OV2640_RES_320x240 */
#define CAM_MIN_FRAME_INTERVAL_MS       40              /* cap at ~25 fps */

/* 1 = no camera: step through the six camera lines forever so they can be
 * checked with a multimeter at the camera pins (see camera_service.c).
 * Driving and the GUI keep working. Set back to 0 for normal use. */
#define CAM_WIRING_TEST                 0

/* =========================================================================
 * 7. CONTROL INPUT / SAFETY
 * ========================================================================= */
/* No control message from any web/Python client for this long -> neutral */
#define GUI_TIMEOUT_MS                  500
#define DRIVE_MAX_SPEED_PCT             100.0f
#define DRIVE_MAX_STEER_DEG             45.0f   /* full steering command from the GUI / Python client.
                                                 * It is a demand, not a wheel angle: +-45 maps to
                                                 * +-SERVO_MAX_STEER_DEG at the wheels plus full assist. */

/* =========================================================================
 * 8. WEB SERVER
 * ========================================================================= */
#define WEB_HTTP_PORT                   80      /* GUI, WebSocket, REST, /capture */
#define WEB_STREAM_PORT                 81      /* MJPEG /stream (separate server) */
#define WEB_MAX_WS_CLIENTS              4
#define WEB_SERVER_CORE                 0

/* =========================================================================
 * 9. TASK LAYOUT (core, priority, period)
 * ========================================================================= */
#define TASK_MOTION_CORE                1
#define TASK_MOTION_PRIO                9
#define TASK_MOTION_STACK               4096
#define TASK_MOTION_PERIOD_MS           20      /* 50 Hz */

#define TASK_IMU_CORE                   1
#define TASK_IMU_PRIO                   6
#define TASK_IMU_STACK                  4096
#define TASK_IMU_PERIOD_MS              20      /* 50 Hz */

#define TASK_ENV_CORE                   1
#define TASK_ENV_PRIO                   4
#define TASK_ENV_STACK                  4096
#define TASK_ENV_PERIOD_MS              1000    /* forced mode, ~10 ms */

/* Web command -> motion_control, fixed rate */
#define TASK_DRIVE_BRIDGE_CORE          0
#define TASK_DRIVE_BRIDGE_PRIO          8
#define TASK_DRIVE_BRIDGE_STACK         3072
#define TASK_DRIVE_BRIDGE_PERIOD_MS     50      /* 20 Hz */

#define TASK_WS_TLM_CORE                0
#define TASK_WS_TLM_PRIO                5
#define TASK_WS_TLM_STACK               4096
#define TASK_WS_TLM_PERIOD_MS           50      /* 20 Hz telemetry push to browsers */

#define TASK_CAM_CORE                   0
#define TASK_CAM_PRIO                   4
#define TASK_CAM_STACK                  4096

#define TASK_BAT_CORE                   0
#define TASK_BAT_PRIO                   3
#define TASK_BAT_STACK                  3072
#define TASK_BAT_PERIOD_MS              500     /* 2 Hz */

#define TASK_LOG_CORE                   0
#define TASK_LOG_PRIO                   2
#define TASK_LOG_STACK                  4096
#define TASK_LOG_PERIOD_MS              2000    /* human-readable status line */

#ifdef __cplusplus
}
#endif
