/**
 * @file kinematics.c
 * @brief Ackermann + electronic differential (pure math).
 */

#include "kinematics.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static float clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

void kinematics_ackermann(float speed_pct, float steer_cmd,
                          const kinematics_cfg_t *cfg, wheel_cmd_t *out)
{
    speed_pct = clampf(speed_pct, -cfg->max_speed_pct, cfg->max_speed_pct);

    /* Steering demand -1..1 -> front wheel angle the servo can really reach */
    float s = (cfg->cmd_max_steer_deg > 0.0f) ? steer_cmd / cfg->cmd_max_steer_deg : 0.0f;
    s = clampf(s, -1.0f, 1.0f);
    float steer_deg = s * cfg->max_steer_deg;

    float ratio = 1.0f;
    if (s != 0.0f) {
        if (cfg->wheelbase_m > 0.0f) {
            float delta = fabsf(steer_deg) * (float)M_PI / 180.0f;
            float k = cfg->ediff_gain * (cfg->track_m * 0.5f) * tanf(delta) / cfg->wheelbase_m;
            k = clampf(k, 0.0f, 1.0f);
            ratio = (1.0f - k) / (1.0f + k);
        }
        /* Steering assist: the servo stops at max_steer_deg, the rear wheels do the rest */
        ratio -= cfg->steer_assist_gain * fabsf(s);
        ratio = clampf(ratio, clampf(cfg->min_inner_ratio, 0.0f, 1.0f), 1.0f);
    }

    /* Outer wheel = commanded speed, inner wheel slower.
     * Steering right (+) -> right is the inner wheel. */
    float left  = speed_pct;
    float right = speed_pct;
    if (s > 0.0f) {
        right *= ratio;
    } else if (s < 0.0f) {
        left *= ratio;
    }

    out->left_pct  = left;
    out->right_pct = right;
    out->steer_deg = steer_deg;
}
