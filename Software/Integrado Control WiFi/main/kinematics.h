/**
 * @file kinematics.h
 * @brief Pure vehicle kinematics (no hardware access): Ackermann steering
 *        with an electronic differential on the two rear wheels.
 */

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float wheelbase_m;      /* front axle to rear axle */
    float track_m;          /* rear wheel separation */
    float ediff_gain;       /* 0 = same speed both wheels, 1 = full geometric differential */
    float min_inner_ratio;  /* inner wheel never slower than this fraction of the outer wheel */
    float max_speed_pct;    /* output |duty| cap */
    float max_steer_deg;    /* largest front wheel angle the servo reaches, each side */
    float cmd_max_steer_deg;/* full steering command (input scale), each side */
    float steer_assist_gain;/* extra inner-wheel slowdown at full command (0 = none) */
} kinematics_cfg_t;

typedef struct {
    float left_pct;         /* rear-left wheel, -100..100 % (+ = forward) */
    float right_pct;        /* rear-right wheel */
    float steer_deg;        /* front steering, + = right */
} wheel_cmd_t;

/**
 * @brief Map a vehicle command (speed, steering) to rear wheel speeds + front wheel angle.
 *
 * The steering command is a demand: s = steer_cmd / cmd_max_steer_deg (-1..1).
 *   - front wheel angle  delta = s * max_steer_deg (what the servo can really reach)
 *   - rear wheels: the outer wheel keeps the commanded speed, the inner one runs at
 *         ratio = (1 - k) / (1 + k) - steer_assist_gain * |s|,   k = gain * (T/2) * tan|delta| / L
 *     The first term is the geometric (Ackermann) ratio (R - T/2) / (R + T/2), the
 *     second one is the steering assist: an extra speed difference that yaws the
 *     rover like a tank, because the servo cannot turn the front wheels further.
 *     ratio is clamped to [min_inner_ratio, 1], so the inner wheel never stops or reverses.
 *
 * @param speed_pct Vehicle speed, -100..100 % (+ = forward).
 * @param steer_cmd Steering command, -cmd_max_steer_deg..+cmd_max_steer_deg, + = right.
 * @param out       out->steer_deg is the front wheel angle to send to the servo.
 */
void kinematics_ackermann(float speed_pct, float steer_cmd,
                          const kinematics_cfg_t *cfg, wheel_cmd_t *out);

#ifdef __cplusplus
}
#endif
