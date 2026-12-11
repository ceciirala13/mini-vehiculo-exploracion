/**
 * @file motion_control.h
 * @brief Motion controller: the single owner of the motors and steering servo.
 *
 * Pipeline executed every TASK_MOTION_PERIOD_MS:
 *
 *   latest command (mailbox)
 *     -> safety state machine (DISARMED / ARMED / FAILSAFE)
 *     -> slew-rate limiter on vehicle speed and steering (smooth accel/decel)
 *     -> kinematics (Ackermann + electronic differential + steering assist)
 *     -> closed-loop wheel speed (PI on the encoders, SPEED_CTRL_ENABLED)
 *     -> dead-band / minimum duty compensation
 *     -> wheel-to-H-bridge mapping and polarity
 *     -> dc_motors / servo
 *
 * Each stage is a separate static function in motion_control.c so it can be
 * changed without touching the others. Tunables live in app_config.h.
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>
#include "rover_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Command coming from any source (drive bridge, test code...). */
typedef struct {
    float speed_pct;        /* -100..100 % (+ = forward) */
    float steer_deg;        /* steering command, -DRIVE_MAX_STEER_DEG..+DRIVE_MAX_STEER_DEG, + = right */
    bool  estop;
} motion_cmd_t;

typedef struct {
    rp_motion_state_t state;
    bool  link_ok;          /* fresh command available (< LINK_TIMEOUT_MS) */
    float speed_pct;        /* ramped vehicle speed */
    float steer_deg;        /* front wheel angle sent to the servo (ramped, scaled, + = right) */
    float left_pct;         /* applied left wheel duty (after compensation) */
    float right_pct;        /* applied right wheel duty */
    bool  servo_test;       /* servo test mode active (see motion_control_servo_test) */
    float servo_test_deg;   /* servo test offset from 90 deg (-90..90) */
} motion_status_t;

/**
 * @brief Create the command mailbox. Call after dc_motors_init() and servo_init().
 */
esp_err_t motion_control_init(void);

/**
 * @brief Start the periodic motion task (pinned per app_config.h).
 */
esp_err_t motion_control_start(void);

/**
 * @brief Submit the newest command (overwrites any pending one). Safe from any task.
 */
void motion_control_submit(const motion_cmd_t *cmd);

/**
 * @brief Servo test: move the raw servo to 90 + offset_deg (offset -90..90),
 *        ignoring SERVO_MAX_STEER_DEG, SERVO_CENTER_DEG and SERVO_INVERT.
 *        Drive speed is forced to 0 while active. Call again at least every
 *        SERVO_TEST_TIMEOUT_MS to keep it active. Safe from any task.
 */
void motion_control_servo_test(float offset_deg);

/** @brief End the servo test now; normal steering resumes. */
void motion_control_servo_test_stop(void);

/**
 * @brief Thread-safe copy of the controller status.
 */
void motion_control_get_status(motion_status_t *out);

#ifdef __cplusplus
}
#endif
