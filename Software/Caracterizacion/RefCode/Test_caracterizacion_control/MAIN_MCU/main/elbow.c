#include "elbow.h"

#include <math.h>
#include <stdlib.h>

#include "esp_log.h"

#include "drv8825.h"
#include "main_config.h"
#include "params.h"

static const char *TAG = "codo";

// La reduccion es el parametro GEAR del codo (por defecto ELBOW_GEAR_RATIO)
#define STEPS_PER_DEG \
  ((float)(ELBOW_STEPS_PER_REV * ELBOW_MICROSTEPS) * prm_get(R1_J_ELBOW, R1_P_GEAR) / 360.0f)
// Nivel de DIR para que el angulo crezca (d > 0) o baje
#define DIR_LEVEL(d) ((d) > 0 ? ELBOW_DIR_POSITIVE : !ELBOW_DIR_POSITIVE)
// El driver suma pasos con DIR = 1
#define A_SIGN (ELBOW_DIR_POSITIVE ? 1 : -1)

// Sin finales de carrera en el driver (use_limits = false): solo se leen en fc_main
static drv8825_t motor = {
  .pin_step = ELBOW_PIN_STEP,
  .pin_dir = ELBOW_PIN_DIR,
  .use_limits = false,
};

static int32_t zero_raw;
static float target_deg;
static float speed_dps = ELBOW_SPEED_DPS;
static r1_limit_t lim = { R1_LIM_ELBOW_MIN_DEG, R1_LIM_ELBOW_MAX_DEG };
static bool was_moving;
static bool run_mode;      // El ultimo movimiento fue un giro continuo (elbow_run)
static bool seeking;       // SEEK en curso: termina al presionarse el FC
static int32_t seek_steps; // Pasos desde el cero donde se encontro el FC

static int32_t steps_now(void) {
  return A_SIGN * (drv8825_get_position(&motor) - zero_raw);
}

static uint32_t rate(void) {
  long r = lroundf(speed_dps * STEPS_PER_DEG);
  if (r < DRV8825_STEP_RATE_MIN) {
    r = DRV8825_STEP_RATE_MIN;
  } else if (r > DRV8825_STEP_RATE_MAX) {
    r = DRV8825_STEP_RATE_MAX;
  }
  return (uint32_t)r;
}

esp_err_t elbow_init(void) {
  esp_err_t err = drv8825_init(&motor);
  if (err == ESP_OK) {
    ESP_LOGI(TAG, "%.3f pasos/grado, %.0f grados/s", STEPS_PER_DEG, speed_dps);
  }
  return err;
}

float elbow_angle(void) {
  return steps_now() / STEPS_PER_DEG;
}

float elbow_target(void) {
  return target_deg;
}

bool elbow_moving(void) {
  return drv8825_is_active(&motor);
}

static r1_result_t go_to(float deg, bool referenced) {
  r1_result_t res = R1_RES_OK;
  seeking = false;
  if (referenced && r1_clamp(&lim, &deg)) {
    res = R1_RES_CLIPPED;
  }
  target_deg = deg;
  drv8825_stop(&motor);
  const int32_t delta = (int32_t)lroundf(deg * STEPS_PER_DEG) - steps_now();
  if (delta == 0) {
    return res;
  }
  drv8825_set_dir(&motor, DIR_LEVEL(delta));
  const esp_err_t err = drv8825_run_steps(&motor, (uint32_t)labs(delta), rate());
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "No se pudo mover: %s", esp_err_to_name(err));
    return R1_RES_BUSY;
  }
  was_moving = true;
  run_mode = false;
  ESP_LOGI(TAG, "a %.1f grados (%ld pasos)", deg, (long)delta);
  return res;
}

r1_result_t elbow_move_abs(float deg, bool referenced) {
  if (!isfinite(deg)) {
    return R1_RES_BAD_ARG;
  }
  if (!referenced) {
    return R1_RES_NO_REF;
  }
  return go_to(deg, referenced);
}

r1_result_t elbow_move_rel(float ddeg, bool referenced) {
  if (!isfinite(ddeg)) {
    return R1_RES_BAD_ARG;
  }
  return go_to(elbow_angle() + ddeg, referenced);
}

r1_result_t elbow_run(float dps, bool referenced) {
  if (!isfinite(dps)) {
    return R1_RES_BAD_ARG;
  }
  if (dps == 0.0f) {
    elbow_stop();
    return R1_RES_OK;
  }
  const int d = dps > 0.0f ? 1 : -1;
  seeking = false;
  r1_result_t res = elbow_set_speed(fabsf(dps));

  // Con cero, el giro termina en el limite por software; sin cero, gira hasta que se apague
  int32_t steps = -1;
  if (referenced) {
    const float end = d > 0 ? lim.max : lim.min;
    steps = (int32_t)lroundf((end - elbow_angle()) * d * STEPS_PER_DEG);
    if (steps <= 0) {
      elbow_stop();
      return R1_RES_LIMIT;
    }
    target_deg = end;
  } else {
    target_deg = elbow_angle();
  }

  // Mismo sentido y ya girando en modo continuo: elbow_set_speed ya cambio la velocidad
  if (run_mode && drv8825_is_active(&motor) && drv8825_get_remaining(&motor) != 0 &&
      ((d > 0) == (DIR_LEVEL(1) == motor.dir_cur))) {
    return res;
  }
  drv8825_stop(&motor);
  drv8825_set_dir(&motor, DIR_LEVEL(d));
  const esp_err_t err = steps < 0 ? drv8825_run(&motor, rate())
                                  : drv8825_run_steps(&motor, (uint32_t)steps, rate());
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "No se pudo girar: %s", esp_err_to_name(err));
    return R1_RES_BUSY;
  }
  was_moving = true;
  run_mode = true;
  ESP_LOGI(TAG, "girando %+.1f grados/s", dps);
  return res;
}

void elbow_stop(void) {
  drv8825_stop(&motor);
  seeking = false;
  target_deg = elbow_angle();
  was_moving = false;
}

r1_result_t elbow_set_speed(float dps) {
  if (!isfinite(dps) || dps <= 0.0f) {
    return R1_RES_BAD_ARG;
  }
  r1_result_t res = R1_RES_OK;
  if (dps < ELBOW_SPEED_MIN_DPS || dps > ELBOW_SPEED_MAX_DPS) {
    dps = dps < ELBOW_SPEED_MIN_DPS ? ELBOW_SPEED_MIN_DPS : ELBOW_SPEED_MAX_DPS;
    res = R1_RES_CLIPPED;
  }
  speed_dps = dps;
  if (drv8825_is_active(&motor)) {
    drv8825_set_rate(&motor, rate());
  }
  return res;
}

void elbow_zero(void) {
  drv8825_stop(&motor);
  zero_raw = drv8825_get_position(&motor);
  target_deg = 0.0f;
  was_moving = false;
}

void elbow_set_limits(float min_deg, float max_deg) {
  lim.min = min_deg;
  lim.max = max_deg;
}

bool elbow_finished(bool *was_run) {
  if (was_moving && !drv8825_is_active(&motor)) {
    was_moving = false;
    if (was_run != NULL) {
      *was_run = run_mode;
    }
    return true;
  }
  return false;
}

int32_t elbow_steps(void) {
  return steps_now();
}

int32_t elbow_seek_steps(void) {
  return seek_steps;
}

r1_result_t elbow_seek(float dps, float max_deg) {
  if (!isfinite(dps) || dps == 0.0f || !isfinite(max_deg)) {
    return R1_RES_BAD_ARG;
  }
  if (max_deg <= 0.0f) {
    max_deg = 360.0f;
  }
  const r1_result_t res = elbow_set_speed(fabsf(dps));
  const int d = dps > 0.0f ? 1 : -1;
  drv8825_stop(&motor);
  drv8825_set_dir(&motor, DIR_LEVEL(d));
  const esp_err_t err =
      drv8825_run_steps(&motor, (uint32_t)lroundf(max_deg * STEPS_PER_DEG), rate());
  if (err != ESP_OK) {
    return R1_RES_BUSY;
  }
  target_deg = elbow_angle() + d * max_deg;
  seeking = true;
  was_moving = false;   // El fin lo informa elbow_seek_poll, no elbow_finished
  run_mode = false;
  ESP_LOGI(TAG, "SEEK a %+.1f grados/s, maximo %.1f grados", dps, max_deg);
  return res;
}

int elbow_seek_poll(bool fc_pressed) {
  if (!seeking) {
    return 0;
  }
  if (fc_pressed) {
    drv8825_stop(&motor);
    seeking = false;
    seek_steps = steps_now();
    target_deg = elbow_angle();
    ESP_LOGI(TAG, "SEEK: FC en %ld pasos (%.2f grados)", (long)seek_steps, elbow_angle());
    return 1;
  }
  if (!drv8825_is_active(&motor)) {
    seeking = false;
    ESP_LOGW(TAG, "SEEK: recorrido maximo sin encontrar el FC");
    return -1;
  }
  return 0;
}
