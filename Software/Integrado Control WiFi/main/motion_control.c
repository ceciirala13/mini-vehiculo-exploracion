/**
 * @file motion_control.c
 * @brief Motion controller implementation (see motion_control.h for the pipeline).
 */

#include "motion_control.h"
#include "app_config.h"
#include "kinematics.h"
#include "dc_motors.h"
#include "servo.h"
#include "encoders.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "esp_log.h"
#include <math.h>
#include <string.h>

static const char *TAG = "MOTION";

typedef struct {
    motion_cmd_t cmd;
    uint32_t     rx_ms;
} mailbox_item_t;

static QueueHandle_t   s_mailbox = NULL;      /* length 1, xQueueOverwrite */
static portMUX_TYPE    s_status_lock = portMUX_INITIALIZER_UNLOCKED;
static motion_status_t s_status;

/* Controller internal state (only touched by the motion task) */
static rp_motion_state_t s_state = RP_MOTION_DISARMED;
static float s_speed_pct = 0.0f;   /* ramped */
static float s_steer_deg = 0.0f;   /* ramped steering command (-DRIVE_MAX..+DRIVE_MAX) */

/* Servo test request (written by the web server, read by the motion task) */
static portMUX_TYPE s_test_lock = portMUX_INITIALIZER_UNLOCKED;
static float    s_test_deg = 0.0f;
static uint32_t s_test_until_ms = 0;
static bool     s_test_was_active = false;   /* motion task only */

static const kinematics_cfg_t s_kin_cfg = {
    .wheelbase_m   = VEHICLE_WHEELBASE_M,
    .track_m       = VEHICLE_TRACK_M,
    .ediff_gain    = EDIFF_GAIN,
    .min_inner_ratio = EDIFF_MIN_INNER_RATIO,
    .max_speed_pct = MOTION_MAX_SPEED_PCT,
    .max_steer_deg = SERVO_MAX_STEER_DEG,
    .cmd_max_steer_deg = DRIVE_MAX_STEER_DEG,
    .steer_assist_gain = STEER_ASSIST_GAIN,
};

static inline uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static const char *state_name(rp_motion_state_t s)
{
    switch (s) {
    case RP_MOTION_DISARMED: return "DISARMED";
    case RP_MOTION_ARMED:    return "ARMED";
    case RP_MOTION_FAILSAFE: return "FAILSAFE";
    default:                 return "?";
    }
}

/* =========================================================================
 * Stage 1: input - newest command and its freshness
 * ========================================================================= */
static bool read_command(motion_cmd_t *cmd, bool *link_ok)
{
    mailbox_item_t item;
    if (xQueuePeek(s_mailbox, &item, 0) != pdTRUE) {
        *link_ok = false;
        memset(cmd, 0, sizeof(*cmd));
        return false;
    }
    *cmd = item.cmd;
    *link_ok = (uint32_t)(now_ms() - item.rx_ms) <= LINK_TIMEOUT_MS;
    return true;
}

static bool is_neutral(const motion_cmd_t *cmd)
{
    return fabsf(cmd->speed_pct) < MOTION_NEUTRAL_SPEED_PCT;
}

/* =========================================================================
 * Stage 2: safety state machine -> returns the target to track
 * ========================================================================= */
static void set_state(rp_motion_state_t next, const char *reason)
{
    if (next == s_state) return;
    ESP_LOGW(TAG, "State %s -> %s (%s)", state_name(s_state), state_name(next), reason);
    s_state = next;
}

static void update_state(const motion_cmd_t *cmd, bool link_ok,
                         float *target_speed, float *target_steer)
{
    bool can_arm = link_ok && !cmd->estop && is_neutral(cmd);

    switch (s_state) {
    case RP_MOTION_DISARMED:
        if (can_arm) set_state(RP_MOTION_ARMED, "neutral command received");
        break;
    case RP_MOTION_ARMED:
        if (!link_ok)          set_state(RP_MOTION_FAILSAFE, "link timeout");
        else if (cmd->estop)   set_state(RP_MOTION_FAILSAFE, "e-stop");
        break;
    case RP_MOTION_FAILSAFE:
        /* re-arm only once stopped and the operator is back at neutral */
        if (can_arm && s_speed_pct == 0.0f) set_state(RP_MOTION_ARMED, "link restored, neutral");
        break;
    }

    if (s_state == RP_MOTION_ARMED) {
        *target_speed = cmd->speed_pct;
        *target_steer = cmd->steer_deg;
    } else {
        *target_speed = 0.0f;
        *target_steer = 0.0f;
    }
}

/* =========================================================================
 * Stage 3: slew-rate limiter
 * ========================================================================= */
static float slew(float cur, float target, float up_rate, float down_rate, float dt)
{
    /* "up" = magnitude growing in the same direction; anything else is braking */
    bool growing = (fabsf(target) > fabsf(cur)) && (target * cur >= 0.0f);
    float max_step = (growing ? up_rate : down_rate) * dt;
    float diff = target - cur;
    if (diff > max_step)  diff = max_step;
    if (diff < -max_step) diff = -max_step;
    float next = cur + diff;
    /* don't overshoot through zero with the braking rate in one step */
    if (!growing && cur * next < 0.0f) next = 0.0f;
    return next;
}

static void apply_ramps(float target_speed, float target_steer, float dt)
{
    float decel = (s_state == RP_MOTION_ARMED) ? MOTION_DECEL_PCT_PER_S
                                               : MOTION_ESTOP_DECEL_PCT_PER_S;
    s_speed_pct = slew(s_speed_pct, target_speed, MOTION_ACCEL_PCT_PER_S, decel, dt);
    s_steer_deg = slew(s_steer_deg, target_steer, MOTION_STEER_DEG_PER_S, MOTION_STEER_DEG_PER_S, dt);
}

/* =========================================================================
 * Stage 4: closed-loop wheel speed (feed-forward from the identified motor
 * model + PI on the encoder speed, see SPEED_CTRL_* in app_config.h)
 * ========================================================================= */
typedef struct {
    float integ;            /* integral term, % duty */
    float last_target;      /* to reset on direction change */
} speed_pi_t;

static speed_pi_t s_pi_left, s_pi_right;

static float clampf_(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

static void speed_pi_reset(speed_pi_t *pi)
{
    pi->integ = 0.0f;
    pi->last_target = 0.0f;
}

/* target_pct: wheel command (-100..100), meas_rpm: encoder wheel speed (+ = forward).
 * Returns the motor duty (-100..100); it already includes the dead-zone feed-forward. */
static float speed_pi(speed_pi_t *pi, float target_pct, float meas_rpm, float dt)
{
    /* stopped, or direction change: start the integral from zero */
    if (fabsf(target_pct) < MOTOR_DEADBAND_PCT || target_pct * pi->last_target < 0.0f) {
        pi->integ = 0.0f;
    }
    pi->last_target = target_pct;
    if (fabsf(target_pct) < MOTOR_DEADBAND_PCT) {
        return 0.0f;
    }

    /* speeds in deg/s of the wheel (1 rpm = 6 deg/s) */
    const float vref = target_pct / 100.0f * WHEEL_MAX_RPM * 6.0f;
    const float err  = vref - meas_rpm * 6.0f;
    const float ff   = copysignf(SPEED_CTRL_DEADBAND_PCT, vref) + SPEED_CTRL_KFF_V * vref;

    float integ = clampf_(pi->integ + SPEED_CTRL_KI * err * dt,
                          -SPEED_CTRL_MAX_CORR_PCT, SPEED_CTRL_MAX_CORR_PCT);
    float corr  = clampf_(SPEED_CTRL_KP * err + integ, -SPEED_CTRL_MAX_CORR_PCT, SPEED_CTRL_MAX_CORR_PCT);
    float out   = ff + corr;

    /* anti-windup: at full duty, don't keep integrating further into the limit */
    if (fabsf(out) > MOTION_MAX_SPEED_PCT) {
        out = copysignf(MOTION_MAX_SPEED_PCT, out);
        if ((err > 0.0f) == (out > 0.0f)) integ = pi->integ;
    }
    pi->integ = integ;

    /* the correction may slow a wheel down, never drive it the other way */
    if (out * target_pct < 0.0f) out = 0.0f;
    return out;
}

/* =========================================================================
 * Stage 5: dead-band / minimum duty compensation
 * ========================================================================= */
static float deadband_comp(float duty)
{
    float mag = fabsf(duty);
    if (mag < MOTOR_DEADBAND_PCT) {
        return 0.0f;
    }
    float out = MOTOR_MIN_DUTY_PCT +
                (mag - MOTOR_DEADBAND_PCT) * (100.0f - MOTOR_MIN_DUTY_PCT) / (100.0f - MOTOR_DEADBAND_PCT);
    return copysignf(fminf(out, 100.0f), duty);
}

/* =========================================================================
 * Servo test
 * ========================================================================= */
static bool servo_test_get(float *deg)
{
    taskENTER_CRITICAL(&s_test_lock);
    bool active = (int32_t)(s_test_until_ms - now_ms()) > 0;
    *deg = s_test_deg;
    taskEXIT_CRITICAL(&s_test_lock);
    return active;
}

void motion_control_servo_test(float offset_deg)
{
    if (offset_deg != offset_deg) offset_deg = 0.0f;     /* NaN */
    offset_deg = clampf_(offset_deg, -90.0f, 90.0f);
    taskENTER_CRITICAL(&s_test_lock);
    s_test_deg = offset_deg;
    s_test_until_ms = now_ms() + SERVO_TEST_TIMEOUT_MS;
    taskEXIT_CRITICAL(&s_test_lock);
}

void motion_control_servo_test_stop(void)
{
    taskENTER_CRITICAL(&s_test_lock);
    s_test_until_ms = now_ms();
    taskEXIT_CRITICAL(&s_test_lock);
}

/* =========================================================================
 * Stage 6: output - wheel mapping, polarity, enable, hardware
 * ========================================================================= */
static void drive_outputs(const wheel_cmd_t *w, float dt)
{
    bool outputs_on = (s_state == RP_MOTION_ARMED) ||
                      (s_state == RP_MOTION_FAILSAFE && s_speed_pct != 0.0f);

    float left_cmd  = w->left_pct;
    float right_cmd = w->right_pct;

    bool closed_loop = false;
#if SPEED_CTRL_ENABLED
    encoders_state_t enc;
    encoders_get(&enc);
    if (outputs_on && enc.ok) {
        /* the speed loop gives the duty directly (its feed-forward covers the dead zone) */
        left_cmd  = speed_pi(&s_pi_left,  w->left_pct,  enc.rpm_left,  dt);
        right_cmd = speed_pi(&s_pi_right, w->right_pct, enc.rpm_right, dt);
        closed_loop = true;
    } else {
        speed_pi_reset(&s_pi_left);
        speed_pi_reset(&s_pi_right);
    }
#else
    (void)dt;
#endif

    float left  = !outputs_on ? 0.0f : closed_loop ? left_cmd  : deadband_comp(left_cmd);
    float right = !outputs_on ? 0.0f : closed_loop ? right_cmd : deadband_comp(right_cmd);

#if MOTOR_LEFT_INVERT
    left = -left;
#endif
#if MOTOR_RIGHT_INVERT
    right = -right;
#endif

    if (outputs_on && !dc_motors_is_enabled()) {
        dc_motors_enable(true);
    } else if (!outputs_on && dc_motors_is_enabled()) {
        dc_motors_enable(false);            /* also sets duty to 0 -> coast */
    }

    if (outputs_on) {
#if MOTOR_LEFT_IS_M1
        dc_motors_set_speed(left, right);
#else
        dc_motors_set_speed(right, left);
#endif
    }

    float test_deg;
    bool test = servo_test_get(&test_deg);
    if (test) {
        servo_set_angle_deg(90.0f + test_deg);      /* raw servo, no steering limits */
    } else if (s_test_was_active || fabsf(w->steer_deg - steering_get_deg()) > 0.05f) {
        steering_set_deg(w->steer_deg);             /* also restores steering after a test */
    }
    if (test != s_test_was_active) {
        ESP_LOGW(TAG, "Servo test %s", test ? "started (drive speed forced to 0)" : "ended");
    }
    s_test_was_active = test;

    taskENTER_CRITICAL(&s_status_lock);
    s_status.left_pct  = outputs_on ? left  : 0.0f;
    s_status.right_pct = outputs_on ? right : 0.0f;
    taskEXIT_CRITICAL(&s_status_lock);
}

/* =========================================================================
 * Task
 * ========================================================================= */
static void motion_task(void *arg)
{
    (void)arg;
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    const float dt = TASK_MOTION_PERIOD_MS / 1000.0f;
    TickType_t last_wake = xTaskGetTickCount();

    ESP_LOGI(TAG, "Motion task running at %d Hz (link timeout %d ms)",
             1000 / TASK_MOTION_PERIOD_MS, LINK_TIMEOUT_MS);

    while (1) {
        motion_cmd_t cmd;
        bool link_ok = false;
        read_command(&cmd, &link_ok);
        encoders_update();                  /* measured wheel speed (speed control + telemetry) */

        float target_speed, target_steer;
        update_state(&cmd, link_ok, &target_speed, &target_steer);
        float test_deg;
        bool test = servo_test_get(&test_deg);
        if (test) {
            target_speed = 0.0f;            /* no driving while the servo is being tested */
        }
        apply_ramps(target_speed, target_steer, dt);

        wheel_cmd_t wheels;
        kinematics_ackermann(s_speed_pct, s_steer_deg, &s_kin_cfg, &wheels);
        drive_outputs(&wheels, dt);

        taskENTER_CRITICAL(&s_status_lock);
        s_status.state     = s_state;
        s_status.link_ok   = link_ok;
        s_status.speed_pct = s_speed_pct;
        s_status.steer_deg = wheels.steer_deg;     /* front wheel angle actually commanded */
        s_status.servo_test = test;
        s_status.servo_test_deg = test_deg;
        taskEXIT_CRITICAL(&s_status_lock);

        esp_task_wdt_reset();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(TASK_MOTION_PERIOD_MS));
    }
}

esp_err_t motion_control_init(void)
{
    s_mailbox = xQueueCreate(1, sizeof(mailbox_item_t));
    if (s_mailbox == NULL) {
        return ESP_ERR_NO_MEM;
    }
    memset(&s_status, 0, sizeof(s_status));
    s_status.state = RP_MOTION_DISARMED;
    dc_motors_enable(false);
    return ESP_OK;
}

esp_err_t motion_control_start(void)
{
    BaseType_t ok = xTaskCreatePinnedToCore(motion_task, "motion", TASK_MOTION_STACK, NULL,
                                            TASK_MOTION_PRIO, NULL, TASK_MOTION_CORE);
    return (ok == pdPASS) ? ESP_OK : ESP_ERR_NO_MEM;
}

void motion_control_submit(const motion_cmd_t *cmd)
{
    if (s_mailbox == NULL || cmd == NULL) return;
    mailbox_item_t item = { .cmd = *cmd, .rx_ms = now_ms() };
    xQueueOverwrite(s_mailbox, &item);
}

void motion_control_get_status(motion_status_t *out)
{
    taskENTER_CRITICAL(&s_status_lock);
    *out = s_status;
    taskEXIT_CRITICAL(&s_status_lock);
}
