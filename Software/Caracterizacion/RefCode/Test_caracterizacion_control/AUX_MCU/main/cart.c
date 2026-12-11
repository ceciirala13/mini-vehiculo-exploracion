#include "cart.h"

#include <math.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "aux_config.h"
#include "drv8825.h"
#include "fc_inputs.h"

static const char *TAG = "cart";

// Avance por vuelta: parametro MM_PER_REV (por defecto CART_MM_PER_REV, se cambia en marcha)
static volatile float mm_per_rev = CART_MM_PER_REV;
#define STEPS_PER_MM ((float)(CART_STEPS_PER_REV * CART_MICROSTEPS) / mm_per_rev)
// Nivel de DIR para mover en +x (xdir > 0) o en -x
#define DIR_LEVEL(xdir) ((xdir) > 0 ? CART_DIR_POSITIVE : !CART_DIR_POSITIVE)
// El driver suma pasos con DIR = 1: signo para pasar de pasos crudos a x
#define X_SIGN (CART_DIR_POSITIVE ? 1 : -1)

typedef enum { C_MOVE_ABS, C_MOVE_REL, C_JOG, C_RUN, C_STOP, C_SPEED, C_ZERO, C_HOME, C_SEEK } cmd_type_t;

typedef struct {
  cmd_type_t type;
  float value;
  float value2;
} cmd_t;

// Con DIR = CART_DIR_POSITIVE el carrito va hacia FC2; con el otro nivel, hacia FC1
static drv8825_t motor = {
  .pin_step = PIN_CART_STEP,
  .pin_dir = PIN_CART_DIR,
  .use_limits = CART_FC_STOP_ENABLE,
  .lim_pin = { [CART_DIR_POSITIVE] = PIN_FC2, [!CART_DIR_POSITIVE] = PIN_FC1 },
  .lim_active_level = FC_ACTIVE_LEVEL,
  .lim_confirm = FC_ISR_CONFIRM,
};

static QueueHandle_t queue;
static SemaphoreHandle_t lock;   // Protege S (la tarea del carrito y los pedidos de estado)

static struct {
  cart_mode_t mode;
  bool referenced;
  int32_t zero_raw;        // Pasos crudos del driver en x = 0
  float speed_mms;
  float target_mm;
  bool clipped;            // El objetivo actual se recorto a los limites por software
  int dir;
  int64_t jog_deadline;
  bool jog_hold;           // Giro continuo (cart_run): el jog no vence por falta de refresco
  int64_t home_deadline;
  cart_event_t event;
  uint32_t event_seq;
  float xmin, xmax;        // Limites por software vigentes
  int32_t seek_steps;      // Pasos desde el cero donde actuo el FC en el ultimo SEEK
} S = {
  .speed_mms = CART_SPEED_DEFAULT_MMS,
  .xmin = CART_X_MIN_MM,
  .xmax = CART_X_MAX_MM,
  .dir = 1,
};

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// --- Llamar todo lo que sigue con lock tomado -------------------------------

static int32_t x_steps(void) {
  return X_SIGN * (drv8825_get_position(&motor) - S.zero_raw);
}

static float x_mm(void) {
  return x_steps() / STEPS_PER_MM;
}

static uint32_t rate_of(float mms) {
  long r = lroundf(mms * STEPS_PER_MM);
  if (r < DRV8825_STEP_RATE_MIN) {
    r = DRV8825_STEP_RATE_MIN;
  } else if (r > DRV8825_STEP_RATE_MAX) {
    r = DRV8825_STEP_RATE_MAX;
  }
  return (uint32_t)r;
}

static void set_event(cart_event_t ev) {
  S.event = ev;
  S.event_seq++;
  ESP_LOGI(TAG, "%s (x = %.2f mm)", cart_event_name(ev), x_mm());
}

// Evento segun el FC que corto el ultimo movimiento (CART_EV_NONE si ninguno)
static cart_event_t limit_event(void) {
  const int hit = drv8825_get_limit_hit(&motor);
  if (hit == 0) {
    return CART_EV_NONE;
  }
  if (hit >= 3) {
    return CART_EV_DIR_INVERTED;
  }
  return (hit - 1) == CART_DIR_POSITIVE ? CART_EV_LIMIT_FC2 : CART_EV_LIMIT_FC1;
}

// Reemplaza lo que estuviera haciendo el motor. steps < 0: sin limite (hasta stop o FC)
static void start(int xdir, int32_t steps, float mms) {
  drv8825_stop(&motor);
  S.dir = xdir > 0 ? 1 : -1;
  if (steps == 0) {
    return;
  }
  drv8825_set_dir(&motor, DIR_LEVEL(xdir));
  const esp_err_t err = steps < 0 ? drv8825_run(&motor, rate_of(mms))
                                  : drv8825_run_steps(&motor, (uint32_t)steps, rate_of(mms));
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "No se pudo arrancar el motor: %s", esp_err_to_name(err));
  }
}

static void go_to(float x) {
  S.clipped = false;
  if (S.referenced) {
    const float c = clampf(x, S.xmin, S.xmax);
    S.clipped = c != x;
    x = c;
  }
  S.target_mm = x;
  const int32_t delta = (int32_t)lroundf(x * STEPS_PER_MM) - x_steps();
  if (delta == 0) {
    drv8825_stop(&motor);
    S.mode = CART_IDLE;
    set_event(S.clipped ? CART_EV_SOFT_LIMIT : CART_EV_DONE);
    return;
  }
  S.mode = CART_MOVE;
  start(delta > 0 ? 1 : -1, labs(delta), S.speed_mms);
}

static void jog(int dir) {
  const int64_t now = esp_timer_get_time();
  if (dir == 0) {
    if (S.mode == CART_JOG) {
      drv8825_stop(&motor);
      S.mode = CART_IDLE;
      set_event(CART_EV_STOPPED);
    }
    return;
  }
  dir = dir > 0 ? 1 : -1;
  S.jog_deadline = now + CART_JOG_TIMEOUT_MS * 1000LL;
  if (S.mode == CART_JOG && S.dir == dir && drv8825_is_active(&motor)) {
    return;   // Solo refresco
  }

  // Con cero valido el jog llega como mucho al limite por software
  int32_t steps = -1;
  if (S.referenced) {
    const float end = dir > 0 ? S.xmax : S.xmin;
    steps = (int32_t)lroundf((end - x_mm()) * dir * STEPS_PER_MM);
    if (steps <= 0) {
      drv8825_stop(&motor);
      S.mode = CART_IDLE;
      set_event(CART_EV_SOFT_LIMIT);
      return;
    }
  }
  S.mode = CART_JOG;
  start(dir, steps, S.speed_mms);
}

static void handle(const cmd_t *c) {
  switch (c->type) {
    case C_MOVE_ABS:
      if (!S.referenced) {
        set_event(CART_EV_NO_REF);
        break;
      }
      go_to(c->value);
      break;
    case C_MOVE_REL:
      go_to(x_mm() + c->value);
      break;
    case C_JOG:
      S.jog_hold = false;
      jog((int)c->value);
      break;
    case C_RUN: {
      // Encendido / apagado desde la interfaz: como un jog que no vence
      if (c->value == 0.0f) {
        S.jog_hold = false;
        jog(0);
        break;
      }
      const int dir = c->value > 0.0f ? 1 : -1;
      S.speed_mms = clampf(fabsf(c->value), CART_SPEED_MIN_MMS, CART_SPEED_MAX_MMS);
      if (S.mode == CART_JOG && S.dir == dir && drv8825_is_active(&motor)) {
        drv8825_set_rate(&motor, rate_of(S.speed_mms));   // Solo cambia la velocidad
      } else {
        jog(dir);
      }
      S.jog_hold = true;
      break;
    }
    case C_SEEK: {
      const int dir = c->value > 0.0f ? 1 : -1;
      const float mms = clampf(fabsf(c->value), CART_SPEED_MIN_MMS, CART_SPEED_MAX_MMS);
      const float max_mm = c->value2 > 0.0f ? c->value2 : 1.5f * (CART_X_MAX_MM - CART_X_MIN_MM);
      S.mode = CART_SEEK;
      S.target_mm = x_mm() + dir * max_mm;
      ESP_LOGI(TAG, "SEEK hacia FC%d a %.1f mm/s, maximo %.0f mm", dir > 0 ? 2 : 1, mms, max_mm);
      start(dir, (int32_t)lroundf(max_mm * STEPS_PER_MM), mms);
      break;
    }
    case C_STOP:
      drv8825_stop(&motor);
      if (S.mode == CART_SEEK) {
        set_event(CART_EV_SEEK_FAIL);
      } else if (S.mode == CART_HOME_SEEK || S.mode == CART_HOME_BACKOFF) {
        set_event(CART_EV_HOME_FAIL);
      } else if (S.mode != CART_IDLE) {
        set_event(CART_EV_STOPPED);
      }
      S.mode = CART_IDLE;
      break;
    case C_SPEED:
      S.speed_mms = clampf(c->value, CART_SPEED_MIN_MMS, CART_SPEED_MAX_MMS);
      if (S.mode == CART_MOVE || S.mode == CART_JOG) {
        drv8825_set_rate(&motor, rate_of(S.speed_mms));   // Rige desde el proximo paso
      }
      break;
    case C_ZERO:
      if (S.mode != CART_IDLE) {
        drv8825_stop(&motor);
        S.mode = CART_IDLE;
      }
      S.zero_raw = drv8825_get_position(&motor);
      S.referenced = true;
      ESP_LOGI(TAG, "Cero fijado en la posicion actual");
      break;
    case C_HOME:
      if (!CART_FC_STOP_ENABLE) {
        ESP_LOGW(TAG, "Homing deshabilitado: los FC son solo de lectura (CART_FC_STOP_ENABLE = 0)");
        set_event(CART_EV_HOME_FAIL);
        break;
      }
      S.mode = CART_HOME_SEEK;
      S.home_deadline = esp_timer_get_time() + CART_HOME_TIMEOUT_MS * 1000LL;
      ESP_LOGI(TAG, "Homing: buscando FC1");
      start(-1, -1, CART_HOME_SPEED_MMS);
      break;
  }
}

// Seguimiento de lo que esta en curso
static void supervise(void) {
  const bool active = drv8825_is_active(&motor);
  const int64_t now = esp_timer_get_time();
  cart_event_t ev;

  switch (S.mode) {
    case CART_IDLE:
      break;

    case CART_MOVE:
      if (!active) {
        ev = limit_event();
        S.mode = CART_IDLE;
        set_event(ev != CART_EV_NONE ? ev : (S.clipped ? CART_EV_SOFT_LIMIT : CART_EV_DONE));
      }
      break;

    case CART_JOG:
      if (!active) {
        ev = limit_event();   // Sin FC: llego al limite por software
        S.mode = CART_IDLE;
        set_event(ev != CART_EV_NONE ? ev : CART_EV_SOFT_LIMIT);
      } else if (!S.jog_hold && now > S.jog_deadline) {
        drv8825_stop(&motor);
        S.mode = CART_IDLE;
        set_event(CART_EV_JOG_TIMEOUT);
      }
      break;

    case CART_HOME_SEEK:
      if (!active) {
        ev = limit_event();
        if (ev == CART_EV_LIMIT_FC1) {
          // x = 0 justo donde actua FC1; despues se retrocede para liberarlo
          S.zero_raw = drv8825_get_position(&motor);
          S.referenced = true;
          S.mode = CART_HOME_BACKOFF;
          start(1, (int32_t)lroundf(CART_HOME_BACKOFF_MM * STEPS_PER_MM), CART_HOME_SPEED_MMS);
        } else {
          S.mode = CART_IDLE;
          set_event(ev == CART_EV_DIR_INVERTED ? ev : CART_EV_HOME_FAIL);
        }
      } else if (now > S.home_deadline) {
        drv8825_stop(&motor);
        S.mode = CART_IDLE;
        set_event(CART_EV_HOME_FAIL);
      }
      break;

    case CART_HOME_BACKOFF:
      if (!active) {
        ev = limit_event();
        S.mode = CART_IDLE;
        set_event(ev != CART_EV_NONE ? ev : CART_EV_HOME_OK);
      }
      break;

    case CART_SEEK: {
      // FC del lado hacia donde gira (o el que corto la ISR si CART_FC_STOP_ENABLE = 1)
      const bool fc = limits_get(S.dir > 0 ? FC_CART_2 : FC_CART_1) ||
                      (!active && (limit_event() == CART_EV_LIMIT_FC1 ||
                                   limit_event() == CART_EV_LIMIT_FC2));
      if (fc) {
        drv8825_stop(&motor);
        S.seek_steps = x_steps();
        S.mode = CART_IDLE;
        S.target_mm = x_mm();
        set_event(CART_EV_SEEK_DONE);
      } else if (!active) {
        S.mode = CART_IDLE;
        set_event(CART_EV_SEEK_FAIL);
      }
      break;
    }
  }
}

static void cart_task(void *arg) {
  cmd_t c;
  while (1) {
    if (xQueueReceive(queue, &c, pdMS_TO_TICKS(CART_TASK_PERIOD_MS)) == pdTRUE) {
      xSemaphoreTake(lock, portMAX_DELAY);
      handle(&c);
      xSemaphoreGive(lock);
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    supervise();
    xSemaphoreGive(lock);
  }
}

// --- API ----------------------------------------------------------------------

static void send2(cmd_type_t type, float value, float value2, bool urgent) {
  const cmd_t c = { .type = type, .value = value, .value2 = value2 };
  const BaseType_t ok = urgent ? xQueueSendToFront(queue, &c, pdMS_TO_TICKS(10))
                               : xQueueSend(queue, &c, pdMS_TO_TICKS(10));
  if (ok != pdTRUE) {
    ESP_LOGW(TAG, "Cola llena, orden %d descartada", type);
  }
}

static void send(cmd_type_t type, float value, bool urgent) {
  send2(type, value, 0.0f, urgent);
}

esp_err_t cart_init(void) {
  esp_err_t err = drv8825_init(&motor);
  if (err != ESP_OK) {
    return err;
  }
  queue = xQueueCreate(CART_QUEUE_LEN, sizeof(cmd_t));
  lock = xSemaphoreCreateMutex();
  if (queue == NULL || lock == NULL) {
    return ESP_ERR_NO_MEM;
  }
  if (xTaskCreate(cart_task, "cart", CART_TASK_STACK, NULL, CART_TASK_PRIORITY, NULL) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  ESP_LOGI(TAG, "%.3f pasos/mm, recorrido %.0f a %.0f mm, FC %s", STEPS_PER_MM, CART_X_MIN_MM,
           CART_X_MAX_MM, CART_FC_STOP_ENABLE ? "cortan el movimiento" : "solo lectura");
  return ESP_OK;
}

void cart_move_abs(float x_mm_) { send(C_MOVE_ABS, x_mm_, false); }
void cart_move_rel(float dx_mm) { send(C_MOVE_REL, dx_mm, false); }
void cart_jog(int dir)          { send(C_JOG, (float)dir, dir == 0); }
void cart_run(float mms)        { send(C_RUN, mms, mms == 0.0f); }
void cart_stop(void)            { send(C_STOP, 0.0f, true); }
void cart_set_speed(float mms)  { send(C_SPEED, mms, false); }
void cart_set_zero(void)        { send(C_ZERO, 0.0f, false); }
void cart_home(void)            { send(C_HOME, 0.0f, false); }
void cart_seek(float mms, float max_mm) { send2(C_SEEK, mms, max_mm, false); }

void cart_set_mm_per_rev(float mm) {
  if (mm > 0.0f) {
    xSemaphoreTake(lock, portMAX_DELAY);
    mm_per_rev = mm;
    xSemaphoreGive(lock);
    ESP_LOGI(TAG, "MM_PER_REV = %.3f (%.3f pasos/mm)", mm, STEPS_PER_MM);
  }
}

float cart_get_mm_per_rev(void) {
  return mm_per_rev;
}

void cart_set_limits(float min_mm, float max_mm) {
  xSemaphoreTake(lock, portMAX_DELAY);
  S.xmin = min_mm;
  S.xmax = max_mm;
  xSemaphoreGive(lock);
}

void cart_get_limits(float *min_mm, float *max_mm) {
  xSemaphoreTake(lock, portMAX_DELAY);
  *min_mm = S.xmin;
  *max_mm = S.xmax;
  xSemaphoreGive(lock);
}

void cart_post_event(cart_event_t ev) {
  xSemaphoreTake(lock, portMAX_DELAY);
  set_event(ev);
  xSemaphoreGive(lock);
}

void cart_get_status(cart_status_t *st) {
  xSemaphoreTake(lock, portMAX_DELAY);
  st->mode = S.mode;
  st->moving = drv8825_is_active(&motor);
  st->referenced = S.referenced;
  st->pos_mm = x_mm();
  st->target_mm = S.target_mm;
  st->dir = S.dir;
  st->speed_mms = S.speed_mms;
  st->steps = drv8825_get_position(&motor);
  st->x_steps = x_steps();
  st->seek_steps = S.seek_steps;
  st->event = S.event;
  st->event_seq = S.event_seq;
  xSemaphoreGive(lock);
}

const char *cart_event_name(cart_event_t ev) {
  switch (ev) {
    case CART_EV_NONE:         return "none";
    case CART_EV_DONE:         return "done";
    case CART_EV_STOPPED:      return "stopped";
    case CART_EV_LIMIT_FC1:    return "limit_fc1";
    case CART_EV_LIMIT_FC2:    return "limit_fc2";
    case CART_EV_DIR_INVERTED: return "dir_inverted";
    case CART_EV_SOFT_LIMIT:   return "soft_limit";
    case CART_EV_NO_REF:       return "no_ref";
    case CART_EV_HOME_OK:      return "home_ok";
    case CART_EV_HOME_FAIL:    return "home_fail";
    case CART_EV_JOG_TIMEOUT:  return "jog_timeout";
    case CART_EV_LINK_LOST:    return "link_lost";
    case CART_EV_LINK_OK:      return "link_ok";
    case CART_EV_SEEK_DONE:    return "seek_done";
    case CART_EV_SEEK_FAIL:    return "seek_fail";
  }
  return "?";
}
