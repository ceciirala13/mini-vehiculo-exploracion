#include "dc_joints.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "drv8874.h"
#include "encoder.h"
#include "fc_main.h"
#include "main_config.h"
#include "params.h"
#include "pid.h"

static const char *TAG = "dc";

#define DT_S        (CTRL_PERIOD_MS / 1000.0f)
#define PRE_MS      500     // STEP / PID_STEP: tiempo quieto antes del escalon
#define POST_MS     1000    // STEP: tiempo despues del escalon
#define BRAKE_MS    300     // DIR / VELMAP: freno entre pulsos
#define DIR_PRE_MS  200

typedef struct {
  const char *name;
  r1_joint_t joint;
  uint8_t fc_bit;
  drv8874_t drv;
  encoder_t enc;
  r1_limit_t lim;

  r1_dc_mode_t mode;
  float u;             // % aplicado (antes de MOTOR_SIGN)
  float u_cmd;         // OPEN: % pedido (se llega con SLEW)
  bool coast;          // Con u = 0: rueda libre en vez de freno
  int32_t counts;      // Ultima lectura, con ENC_SIGN
  float deg;

  // POS
  pid_ctrl_t pid;
  float target;
  float ref;
  float vref;
  float aref;          // Aceleracion del perfil en este ciclo (para la prealimentacion)
  uint32_t settle_ms;
  bool done_sent;

  // Bloqueo
  int32_t stall_counts;
  uint32_t stall_ms;

  bool fc_prev;
} dc_t;

static dc_t J[DC_COUNT] = {
  [DC_BASE] = {
    .name = "base",
    .joint = R1_J_BASE,
    .fc_bit = R1_FC_MAIN_BASE,
    .drv = { .pin_in1 = BASE_PIN_EN, .pin_in2 = BASE_PIN_PH, .pin_pmode = BASE_PIN_PMODE,
             .ch_in1 = BASE_CH_IN1, .ch_in2 = BASE_CH_IN2, .timer_num = DC_LEDC_TIMER },
    .enc = { .pin_a = BASE_ENC_A, .pin_b = BASE_ENC_B },
    .lim = { R1_LIM_BASE_MIN_DEG, R1_LIM_BASE_MAX_DEG },
  },
  [DC_SHOULDER] = {
    .name = "hombro",
    .joint = R1_J_SHOULDER,
    .fc_bit = R1_FC_MAIN_SHOULDER,
    .drv = { .pin_in1 = SHOULDER_PIN_EN, .pin_in2 = SHOULDER_PIN_PH,
             .pin_pmode = SHOULDER_PIN_PMODE, .ch_in1 = SHOULDER_CH_IN1,
             .ch_in2 = SHOULDER_CH_IN2, .timer_num = DC_LEDC_TIMER },
    .enc = { .pin_a = SHOULDER_ENC_A, .pin_b = SHOULDER_ENC_B },
    .lim = { R1_LIM_SHOULDER_MIN_DEG, R1_LIM_SHOULDER_MAX_DEG },
  },
};

// Prueba en curso (una sola a la vez)
static struct {
  r1_test_state_t state;
  r1_test_t type;
  int jid;
  uint8_t id;
  r1_test_reason_t reason;
  float a, b, c, d;
  uint32_t t_ms;          // Desde el arranque
  uint16_t n;
  uint8_t dt_ms;
  uint32_t next_sample_ms;
  uint8_t marks;
  bool mark_pending;
  float start_deg;
  bool step_on;           // PID_STEP: la referencia ya cambio
} T = { .jid = DC_BASE };

static r1_sample_t *buf;
static SemaphoreHandle_t lock;
static QueueHandle_t events;
static bool referenced;

#define P(j, p) prm_get(J[j].joint, (p))

// ---------------------------------------------------------------------------
// Utilidades (con lock tomado)
// ---------------------------------------------------------------------------
static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static float sgnf(float v) {
  return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f);
}

static void post(r1_main_event_t ev) {
  const uint8_t e = (uint8_t)ev;
  xQueueSend(events, &e, 0);
}

static float counts_to_deg(int j, int32_t c) {
  return c * 360.0f / (P(j, R1_P_CPR) * P(j, R1_P_GEAR));
}

static void read_encoder(int j) {
  dc_t *m = &J[j];
  m->counts = (int32_t)(P(j, R1_P_ENC_SIGN) * (float)encoder_get_count(&m->enc));
  m->deg = counts_to_deg(j, m->counts);
}

static void output(int j) {
  dc_t *m = &J[j];
  if (m->u == 0.0f) {
    if (m->coast) {
      drv8874_set_pct(&m->drv, 0.0f);
    } else {
      drv8874_brake(&m->drv);
    }
  } else {
    drv8874_set_pct(&m->drv, P(j, R1_P_MOTOR_SIGN) * m->u);
  }
}

static void set_idle(int j) {
  dc_t *m = &J[j];
  m->mode = R1_DC_IDLE;
  m->u = m->u_cmd = 0.0f;
  m->coast = false;
  output(j);
}

// Lleva *u hacia target respetando SLEW. Bajar el modulo o frenar es inmediato
static float slew(int j, float u, float target) {
  const float rate = P(j, R1_P_SLEW);
  if (target == 0.0f || rate <= 0.0f) {
    return target;
  }
  if (sgnf(u) != sgnf(target) && u != 0.0f) {
    return 0.0f;   // Cambio de sentido: pasa por 0
  }
  if (fabsf(target) <= fabsf(u)) {
    return target;
  }
  const float step = rate * DT_S;
  return fabsf(target - u) <= step ? target : u + sgnf(target) * step;
}

static bool beyond_limit(int j, float u) {
  const dc_t *m = &J[j];
  return DC_SOFT_LIMIT_STOP && referenced &&
         ((u > 0.0f && m->deg >= m->lim.max) || (u < 0.0f && m->deg <= m->lim.min));
}

// Bloqueo: |u| alto sin cuentas nuevas por DC_STALL_MS
static bool stalled(int j) {
  dc_t *m = &J[j];
  if (fabsf(m->u) < P(j, R1_P_STALL_U) || P(j, R1_P_STALL_U) <= 0.0f) {
    m->stall_ms = 0;
    m->stall_counts = m->counts;
    return false;
  }
  if (abs(m->counts - m->stall_counts) > 2) {
    m->stall_counts = m->counts;
    m->stall_ms = 0;
    return false;
  }
  m->stall_ms += CTRL_PERIOD_MS;
  return m->stall_ms >= DC_STALL_MS;
}

// ---------------------------------------------------------------------------
// PID de posicion
// ---------------------------------------------------------------------------
static void pos_begin(int j) {
  dc_t *m = &J[j];
  if (m->mode != R1_DC_POS && m->mode != R1_DC_TEST) {
    m->ref = m->deg;
    m->vref = 0.0f;
    pid_reset(&m->pid);
  }
  m->settle_ms = 0;
  m->done_sent = false;
  m->stall_ms = 0;
  m->stall_counts = m->counts;
}

// Avanza la referencia hacia el objetivo con VMAX / ACCEL
static void profile_step(int j);

static void profile(int j) {
  dc_t *m = &J[j];
  const float v0 = m->vref;
  profile_step(j);
  // aref solo con rampa de aceleracion (sin ACCEL el perfil salta de velocidad y la derivada seria un
  // pico) y mientras el perfil se mueve (al llegar, vref pasa a 0 de golpe: no es una frenada real)
  const float acc = P(j, R1_P_ACCEL);
  m->aref = (acc > 0.0f && m->vref != 0.0f) ? clampf((m->vref - v0) / DT_S, -acc, acc) : 0.0f;
}

static void profile_step(int j) {
  dc_t *m = &J[j];
  const float vmax = P(j, R1_P_VMAX);
  const float acc = P(j, R1_P_ACCEL);
  const float dist = m->target - m->ref;
  if (vmax <= 0.0f || dist == 0.0f) {
    m->ref = m->target;
    m->vref = 0.0f;
    return;
  }
  const float dir = sgnf(dist);
  float v_des = dir * vmax;
  if (acc > 0.0f) {
    const float v_stop = sqrtf(2.0f * acc * fabsf(dist));
    v_des = dir * fminf(vmax, v_stop);
    const float dv = acc * DT_S;
    m->vref = fabsf(v_des - m->vref) <= dv ? v_des : m->vref + sgnf(v_des - m->vref) * dv;
  } else {
    m->vref = v_des;
  }
  const float step = m->vref * DT_S;
  if (sgnf(m->vref) == dir && fabsf(step) >= fabsf(dist)) {
    m->ref = m->target;
    m->vref = 0.0f;
  } else {
    m->ref += step;
  }
}

// u = PID(ref - deg) + prealimentacion
// Prealimentacion: KFF_V * vref + KFF_A * aref (perfil), gravedad y, mientras el perfil se mueve,
// DEADBAND con el signo de vref (friccion). Quieto, DEADBAND se suma con el signo de u como antes.
// El PID satura en [-U_MAX - ff, U_MAX - ff] para que el anti-windup vea la salida total.
static float pid_output(int j) {
  dc_t *m = &J[j];
  const float umax = P(j, R1_P_U_MAX);
  const float db = P(j, R1_P_DEADBAND);
  const bool moving = m->vref != 0.0f;

  float ff = P(j, R1_P_KFF_V) * m->vref + P(j, R1_P_KFF_A) * m->aref;
  if (moving && P(j, R1_P_KFF_V) > 0.0f) {
    ff += sgnf(m->vref) * db;
  }
  const float g = P(j, R1_P_GRAV);
  if (g != 0.0f) {
    ff += g * cosf((m->deg + P(j, R1_P_GRAV_OFS)) * (float)M_PI / 180.0f);
  }
  ff = clampf(ff, -umax, umax);

  m->pid.out_min = -umax - ff;
  m->pid.out_max = umax - ff;
  pid_set_gains(&m->pid, P(j, R1_P_KP), P(j, R1_P_KI), P(j, R1_P_KD));
  float u = pid_update(&m->pid, m->ref, m->deg, DT_S);
  const bool ff_friction = moving && P(j, R1_P_KFF_V) > 0.0f;
  if (!ff_friction && db > 0.0f && u != 0.0f && fabsf(m->ref - m->deg) > P(j, R1_P_TOL)) {
    u += sgnf(u) * db;
  }
  return clampf(u + ff, -umax, umax);
}

// Un ciclo en POS. true si se corto (fault)
static bool pos_step(int j, bool report) {
  dc_t *m = &J[j];
  profile(j);
  m->u = pid_output(j);
  m->coast = false;
  if (stalled(j)) {
    ESP_LOGW(TAG, "%s: bloqueo con PID, frenada", m->name);
    return true;
  }
  if (report) {
    if (m->ref == m->target && fabsf(m->target - m->deg) <= P(j, R1_P_TOL)) {
      m->settle_ms += CTRL_PERIOD_MS;
      if (!m->done_sent && m->settle_ms >= (uint32_t)P(j, R1_P_SETTLE_MS)) {
        m->done_sent = true;
        post(j == DC_BASE ? R1_MAIN_EV_DONE_BASE : R1_MAIN_EV_DONE_SHOULDER);
      }
    } else {
      m->settle_ms = 0;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// Pruebas
// ---------------------------------------------------------------------------
static void test_end(r1_test_state_t st, r1_test_reason_t why) {
  dc_t *m = &J[T.jid];
  T.state = st;
  T.reason = why;
  if (T.type == R1_TEST_PID_STEP && st == R1_TS_DONE) {
    m->mode = R1_DC_POS;   // Queda sosteniendo la posicion final
    m->done_sent = true;
  } else if (T.type == R1_TEST_STEP && T.d != 0.0f && st == R1_TS_DONE) {
    m->mode = R1_DC_IDLE;  // Termino en rueda libre: frenar recien ahora
    m->u = m->u_cmd = 0.0f;
    m->coast = false;
    output(T.jid);
  } else {
    set_idle(T.jid);
  }
  post(st == R1_TS_DONE ? R1_MAIN_EV_TEST_DONE : R1_MAIN_EV_TEST_ABORTED);
  ESP_LOGI(TAG, "prueba %s %s: %s (%s), %u muestras", r1_test_name(T.type), m->name,
           r1_test_state_name(st), r1_test_reason_name(why), T.n);
}

// u pedido por la prueba en el instante t (lazo abierto). *end = true cuando termina
static float test_u(uint32_t t, bool *end, bool *coast) {
  *end = false;
  *coast = false;
  switch (T.type) {
    case R1_TEST_DIR: {
      const uint32_t pw = (uint32_t)T.b;
      if (t < DIR_PRE_MS) return 0.0f;
      t -= DIR_PRE_MS;
      if (t < pw) return T.a;
      t -= pw;
      if (t < BRAKE_MS) return 0.0f;
      t -= BRAKE_MS;
      if (t < pw) return -T.a;
      t -= pw;
      if (t >= BRAKE_MS) *end = true;
      return 0.0f;
    }
    case R1_TEST_RAMP: {
      const int n = (int)ceilf(T.a);
      const uint32_t k = t / (uint32_t)T.b;
      if (k >= 4u * n) {
        if (t >= 4u * n * (uint32_t)T.b + BRAKE_MS) *end = true;
        return 0.0f;
      }
      const int seg = k / n, i = k % n;
      float lvl = (seg == 0 || seg == 2) ? (float)(i + 1) : (float)(n - 1 - i);
      lvl = fminf(lvl, T.a);
      return seg < 2 ? lvl : -lvl;
    }
    case R1_TEST_VELMAP: {
      const int n = (int)ceilf(T.a / T.b);
      const uint32_t dw = (uint32_t)T.d;
      const uint32_t per = 2 * dw + 2 * BRAKE_MS;
      const uint32_t lvl = t / per;
      if (lvl >= (uint32_t)n) {
        *end = true;
        return 0.0f;
      }
      const float u = fminf((lvl + 1) * T.b, T.a);
      const uint32_t r = t % per;
      if (r < dw) return u;
      if (r < dw + BRAKE_MS) return 0.0f;
      if (r < 2 * dw + BRAKE_MS) return -u;
      return 0.0f;
    }
    case R1_TEST_STEP: {
      const uint32_t on = (uint32_t)T.b;
      if (t < PRE_MS) return 0.0f;
      if (t < PRE_MS + on) return T.a;
      *coast = T.d != 0.0f;
      if (t >= PRE_MS + on + POST_MS) *end = true;
      return 0.0f;
    }
    case R1_TEST_CPR:
      if (t >= (uint32_t)(T.b * 1000.0f)) {
        *end = true;
        return 0.0f;
      }
      return T.a;
    default:
      *end = true;
      return 0.0f;
  }
}

static void test_log(int j) {
  if (T.t_ms < T.next_sample_ms) {
    return;
  }
  T.next_sample_ms += T.dt_ms;
  if (T.n >= TEST_BUF_SAMPLES) {
    test_end(R1_TS_DONE, R1_TR_FULL);
    return;
  }
  const dc_t *m = &J[j];
  r1_sample_t *s = &buf[T.n++];
  s->counts = m->counts;
  s->u_x100 = (int16_t)lroundf(clampf(m->u, -100.0f, 100.0f) * 100.0f);
  s->flags = (T.mark_pending ? R1_SF_MARK : 0) | ((fc_main_mask() & m->fc_bit) ? R1_SF_FC : 0) |
             (T.step_on ? R1_SF_REF : 0);
  T.mark_pending = false;
}

static void test_step(void) {
  const int j = T.jid;
  dc_t *m = &J[j];
  const uint32_t t = T.t_ms;

  // Seguridad
  const bool fc = (fc_main_mask() & m->fc_bit) != 0;
  if (fc && !m->fc_prev && P(j, R1_P_FC_STOP) != 0.0f && T.type != R1_TEST_CPR) {
    test_end(R1_TS_ABORTED, R1_TR_FC);
    return;
  }
  if (T.type == R1_TEST_RAMP) {
    // RAMP: si el sentido + llega al recorrido, salta a la rampa en sentido - en lugar de terminar
    // (con el brazo armado el hombro sigue subiendo mientras u crece y nunca llegaba al sentido -).
    // En sentido - el recorrido se cuenta hasta start - c (puede recorrer hasta 2c en total).
    const uint32_t neg_t0 = 2u * (uint32_t)ceilf(T.a) * (uint32_t)T.b;
    const float dd = m->deg - T.start_deg;
    if (t < neg_t0 && dd > T.c) {
      T.t_ms = neg_t0;
      T.next_sample_ms = neg_t0;
      m->u = 0.0f;
      output(j);
      return;
    }
    if (t < neg_t0 ? dd < -T.c : dd < -T.c || dd > 2.0f * T.c) {
      test_end(R1_TS_DONE, R1_TR_TRAVEL);
      return;
    }
  } else if (T.type != R1_TEST_PID_STEP && fabsf(m->deg - T.start_deg) > T.c) {
    test_end(R1_TS_DONE, R1_TR_TRAVEL);
    return;
  }
  if (beyond_limit(j, m->u)) {
    test_end(R1_TS_ABORTED, R1_TR_LIMIT);
    return;
  }
  if (stalled(j)) {
    test_end(R1_TS_ABORTED, R1_TR_STALL);
    return;
  }
  if (T.type == R1_TEST_CPR && T.d > 0.0f && T.marks >= (uint8_t)T.d) {
    test_end(R1_TS_DONE, R1_TR_MARKS);
    return;
  }

  if (T.type == R1_TEST_PID_STEP) {
    if (!T.step_on && t >= PRE_MS) {
      T.step_on = true;
      m->target = T.start_deg + T.a;
      if (T.c == 0.0f) {
        m->ref = m->target;   // Escalon puro
        m->vref = 0.0f;
      }
    }
    if (t >= PRE_MS + (uint32_t)T.b) {
      test_end(R1_TS_DONE, R1_TR_NONE);
      return;
    }
    if (pos_step(j, false)) {
      test_end(R1_TS_ABORTED, R1_TR_STALL);
      return;
    }
  } else {
    bool end, coast;
    const float ut = test_u(t, &end, &coast);
    if (end) {
      test_end(R1_TS_DONE, R1_TR_NONE);
      return;
    }
    m->u = T.type == R1_TEST_STEP ? ut : slew(j, m->u, ut);
    m->coast = coast;
  }
  output(j);
  test_log(j);
  T.t_ms += CTRL_PERIOD_MS;
}

// ---------------------------------------------------------------------------
// Tarea de control
// ---------------------------------------------------------------------------
static void ctrl_task(void *arg) {
  TickType_t wake = xTaskGetTickCount();
  while (1) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
    xSemaphoreTake(lock, portMAX_DELAY);
    for (int j = 0; j < DC_COUNT; j++) {
      read_encoder(j);
    }
    for (int j = 0; j < DC_COUNT; j++) {
      dc_t *m = &J[j];
      const bool fc = (fc_main_mask() & m->fc_bit) != 0;
      switch (m->mode) {
        case R1_DC_IDLE:
          break;
        case R1_DC_OPEN:
          if (beyond_limit(j, m->u_cmd)) {
            set_idle(j);
            post(j == DC_BASE ? R1_MAIN_EV_LIMIT_BASE : R1_MAIN_EV_LIMIT_SHOULDER);
            ESP_LOGW(TAG, "%s: limite por software (%.1f grados), frenado", m->name, m->deg);
            break;
          }
          m->u = slew(j, m->u, m->u_cmd);
          output(j);
          break;
        case R1_DC_TEST:
          if (T.state == R1_TS_RUNNING && T.jid == j) {
            test_step();
          } else {
            set_idle(j);
          }
          break;
        case R1_DC_POS: {
          const bool fc_hit = fc && !m->fc_prev && P(j, R1_P_FC_STOP) != 0.0f;
          if (fc_hit || pos_step(j, true)) {
            set_idle(j);
            post(j == DC_BASE ? R1_MAIN_EV_FAULT_BASE : R1_MAIN_EV_FAULT_SHOULDER);
            if (fc_hit) {
              ESP_LOGW(TAG, "%s: FC presionado con PID, frenada", m->name);
            }
            break;
          }
          output(j);
          break;
        }
      }
      m->fc_prev = fc;
    }
    xSemaphoreGive(lock);
  }
}

// ---------------------------------------------------------------------------
// API
// ---------------------------------------------------------------------------
esp_err_t dc_init(void) {
  lock = xSemaphoreCreateMutex();
  events = xQueueCreate(16, sizeof(uint8_t));
  buf = heap_caps_malloc(TEST_BUF_SAMPLES * sizeof(r1_sample_t), MALLOC_CAP_8BIT);
  if (lock == NULL || events == NULL || buf == NULL) {
    return ESP_ERR_NO_MEM;
  }
  for (int i = 0; i < DC_COUNT; i++) {
    esp_err_t err = drv8874_init(&J[i].drv);
    if (err == ESP_OK) {
      err = encoder_init(&J[i].enc);
    }
    if (err != ESP_OK) {
      ESP_LOGE(TAG, "%s: %s", J[i].name, esp_err_to_name(err));
      return err;
    }
    pid_init(&J[i].pid, 0, 0, 0, -DC_U_MAX_DEFAULT, DC_U_MAX_DEFAULT);
    set_idle(i);
  }
  if (xTaskCreatePinnedToCore(ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIORITY, NULL,
                              1) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  ESP_LOGI(TAG, "Control a %d ms, buffer de pruebas %d muestras", CTRL_PERIOD_MS,
           TEST_BUF_SAMPLES);
  return ESP_OK;
}

dc_id_t dc_of_joint(r1_joint_t j, bool *ok) {
  *ok = j == R1_J_BASE || j == R1_J_SHOULDER;
  return j == R1_J_SHOULDER ? DC_SHOULDER : DC_BASE;
}

bool dc_test_running(void) {
  return T.state == R1_TS_RUNNING;
}

r1_result_t dc_set_duty(dc_id_t id, float pct, bool ref) {
  if (!isfinite(pct)) {
    return R1_RES_BAD_ARG;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  referenced = ref;
  r1_result_t res = R1_RES_OK;
  dc_t *m = &J[id];
  if (T.state == R1_TS_RUNNING) {
    res = R1_RES_BUSY;
  } else {
    if (fabsf(pct) > DC_DUTY_MAX_PCT) {
      pct = copysignf(DC_DUTY_MAX_PCT, pct);
      res = R1_RES_CLIPPED;
    }
    read_encoder(id);
    if (pct == 0.0f) {
      set_idle(id);
    } else if (beyond_limit(id, pct)) {
      set_idle(id);
      res = R1_RES_LIMIT;
    } else {
      if (m->mode != R1_DC_OPEN) {
        m->u = 0.0f;
      }
      m->mode = R1_DC_OPEN;
      m->u_cmd = pct;
      m->coast = false;
      ESP_LOGI(TAG, "%s: %.1f %%", m->name, pct);
    }
  }
  xSemaphoreGive(lock);
  return res;
}

r1_result_t dc_move(dc_id_t id, float deg, bool relative, bool ref) {
  if (!isfinite(deg)) {
    return R1_RES_BAD_ARG;
  }
  if (!relative && !ref) {
    return R1_RES_NO_REF;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  referenced = ref;
  r1_result_t res = R1_RES_OK;
  dc_t *m = &J[id];
  if (T.state == R1_TS_RUNNING) {
    res = R1_RES_BUSY;
  } else {
    read_encoder(id);
    // Relativo respecto del objetivo vigente si ya esta en POS (encadenar pasos), si no del angulo
    const float base = (m->mode == R1_DC_POS) ? m->target : m->deg;
    float goal = relative ? base + deg : deg;
    if (ref && r1_clamp(&m->lim, &goal)) {
      res = R1_RES_CLIPPED;
    }
    pos_begin(id);
    m->target = goal;
    m->mode = R1_DC_POS;
    ESP_LOGI(TAG, "%s: PID a %.2f grados (desde %.2f)", m->name, goal, m->deg);
  }
  xSemaphoreGive(lock);
  return res;
}

void dc_stop_all(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == R1_TS_RUNNING) {
    test_end(R1_TS_ABORTED, R1_TR_STOP);
  }
  for (int i = 0; i < DC_COUNT; i++) {
    set_idle(i);
  }
  xSemaphoreGive(lock);
}

void dc_link_lost(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == R1_TS_RUNNING) {
    test_end(R1_TS_ABORTED, R1_TR_LINK);
  }
  for (int i = 0; i < DC_COUNT; i++) {
    dc_t *m = &J[i];
    if (m->mode == R1_DC_POS && P(i, R1_P_HOLD_LINK) != 0.0f) {
      m->target = m->ref;   // Se queda donde va la referencia
      m->vref = 0.0f;
      ESP_LOGW(TAG, "%s: sin enlace, sosteniendo %.2f grados", m->name, m->target);
    } else {
      set_idle(i);
    }
  }
  xSemaphoreGive(lock);
}

void dc_zero(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == R1_TS_RUNNING) {
    test_end(R1_TS_ABORTED, R1_TR_STOP);
  }
  for (int i = 0; i < DC_COUNT; i++) {
    set_idle(i);
    encoder_reset(&J[i].enc);
    read_encoder(i);
  }
  referenced = true;
  xSemaphoreGive(lock);
}

void dc_set_limits(dc_id_t id, float min_deg, float max_deg) {
  xSemaphoreTake(lock, portMAX_DELAY);
  J[id].lim.min = min_deg;
  J[id].lim.max = max_deg;
  xSemaphoreGive(lock);
}

void dc_params_changed(dc_id_t id, r1_param_t p) {
  // Cambiar la conversion o los signos con el PID o una prueba andando seria peligroso: frenar
  if (p == R1_P_CPR || p == R1_P_GEAR || p == R1_P_ENC_SIGN || p == R1_P_MOTOR_SIGN) {
    xSemaphoreTake(lock, portMAX_DELAY);
    if (T.state == R1_TS_RUNNING && T.jid == (int)id) {
      test_end(R1_TS_ABORTED, R1_TR_USER);
    }
    if (J[id].mode == R1_DC_POS) {
      set_idle(id);
    }
    read_encoder(id);
    xSemaphoreGive(lock);
  }
}

r1_result_t dc_test_start(dc_id_t id, r1_test_t type, float a, float b, float c, float d,
                          bool ref) {
  if (!isfinite(a) || !isfinite(b) || !isfinite(c) || !isfinite(d) || type <= R1_TEST_NONE ||
      type >= R1_TEST_COUNT) {
    return R1_RES_BAD_ARG;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  referenced = ref;
  r1_result_t res = R1_RES_OK;
  if (T.state == R1_TS_RUNNING) {
    xSemaphoreGive(lock);
    return R1_RES_BUSY;
  }
  const float cap = P(id, R1_P_TEST_UCAP);
  // Valores por defecto (0 = por defecto) y topes
  switch (type) {
    case R1_TEST_DIR:
      if (a == 0.0f) a = 15.0f;
      if (b <= 0.0f) b = 300.0f;
      a = fabsf(a);
      c = c > 0.0f ? c : 90.0f;
      break;
    case R1_TEST_RAMP:
      if (a == 0.0f) a = cap;
      a = fabsf(a);
      if (b <= 0.0f) b = 100.0f;
      if (c <= 0.0f) c = 180.0f;
      break;
    case R1_TEST_VELMAP:
      if (a == 0.0f) a = cap;
      a = fabsf(a);
      if (b <= 0.0f) b = 10.0f;
      if (c <= 0.0f) c = 360.0f;
      if (d <= 0.0f) d = 1000.0f;
      break;
    case R1_TEST_STEP:
      if (a == 0.0f) a = cap / 2.0f;
      if (b <= 0.0f) b = 1000.0f;
      if (c <= 0.0f) c = 360.0f;
      break;
    case R1_TEST_CPR:
      if (a == 0.0f) a = 15.0f;
      if (b <= 0.0f) b = 60.0f;
      if (c <= 0.0f) c = 3600.0f;
      break;
    case R1_TEST_PID_STEP:
      if (a == 0.0f || fabsf(a) > 180.0f) {
        xSemaphoreGive(lock);
        return R1_RES_BAD_ARG;
      }
      if (b <= 0.0f) b = 3000.0f;
      break;
    default:
      break;
  }
  if (type != R1_TEST_PID_STEP && fabsf(a) > cap) {
    a = copysignf(cap, a);
    res = R1_RES_CLIPPED;
  }
  if (type == R1_TEST_VELMAP && b > a) {
    b = a;
  }
  // La otra junta queda frenada; la de la prueba arranca desde su estado actual
  for (int i = 0; i < DC_COUNT; i++) {
    if (i != (int)id) {
      set_idle(i);
    }
  }
  dc_t *m = &J[id];
  read_encoder(id);
  if (type == R1_TEST_PID_STEP) {
    if (m->mode != R1_DC_POS) {
      pos_begin(id);
      m->target = m->deg;
    }
    m->ref = m->target = m->deg;   // Sostiene donde esta durante PRE_MS
    m->vref = 0.0f;
    m->settle_ms = 0;
  } else {
    m->u = m->u_cmd = 0.0f;
  }
  m->mode = R1_DC_TEST;
  m->stall_ms = 0;
  m->stall_counts = m->counts;
  m->fc_prev = (fc_main_mask() & m->fc_bit) != 0;

  T.state = R1_TS_RUNNING;
  T.type = type;
  T.jid = id;
  T.id++;
  T.reason = R1_TR_NONE;
  T.a = a;
  T.b = b;
  T.c = c;
  T.d = d;
  T.t_ms = 0;
  T.n = 0;
  T.dt_ms = type == R1_TEST_CPR ? TEST_CPR_DT_MS : CTRL_PERIOD_MS;
  T.next_sample_ms = 0;
  T.marks = 0;
  T.mark_pending = false;
  T.start_deg = m->deg;
  T.step_on = false;
  ESP_LOGI(TAG, "prueba %s %s: a=%.2f b=%.2f c=%.2f d=%.2f", r1_test_name(type), m->name, a, b,
           c, d);
  xSemaphoreGive(lock);
  return res;
}

void dc_test_abort(r1_test_reason_t why) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == R1_TS_RUNNING) {
    test_end(R1_TS_ABORTED, why);
  }
  xSemaphoreGive(lock);
}

r1_result_t dc_mark(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  const bool run = T.state == R1_TS_RUNNING;
  if (run) {
    T.mark_pending = true;
    if (T.marks < 255) {
      T.marks++;
    }
  }
  xSemaphoreGive(lock);
  return run ? R1_RES_OK : R1_RES_BUSY;
}

r1_result_t dc_test_chunk(uint16_t idx, r1_test_chunk_t *out) {
  xSemaphoreTake(lock, portMAX_DELAY);
  r1_result_t res = R1_RES_OK;
  const uint32_t first = (uint32_t)idx * R1_CHUNK_SAMPLES;
  if (T.state == R1_TS_RUNNING) {
    res = R1_RES_BUSY;
  } else if (T.n == 0 || first >= T.n) {
    res = R1_RES_BAD_ARG;
  } else {
    memset(out, 0, sizeof(*out));
    out->test_id = T.id;
    out->joint = (uint8_t)J[T.jid].joint;
    out->type = (uint8_t)T.type;
    out->dt_ms = T.dt_ms;
    out->chunk = idx;
    out->total = T.n;
    const uint32_t n = T.n - first < R1_CHUNK_SAMPLES ? T.n - first : R1_CHUNK_SAMPLES;
    out->n = (uint8_t)n;
    memcpy(out->s, &buf[first], n * sizeof(r1_sample_t));
  }
  xSemaphoreGive(lock);
  return res;
}

void dc_fill_status(r1_main_status_t *s) {
  xSemaphoreTake(lock, portMAX_DELAY);
  const dc_t *b = &J[DC_BASE], *h = &J[DC_SHOULDER];
  s->base_deg = b->deg;
  s->shoulder_deg = h->deg;
  s->base_counts = b->counts;
  s->shoulder_counts = h->counts;
  s->base_u = b->u;
  s->shoulder_u = h->u;
  s->base_duty = (int8_t)lroundf(b->u);
  s->shoulder_duty = (int8_t)lroundf(h->u);
  s->base_ref = b->ref;
  s->shoulder_ref = h->ref;
  s->base_target = b->target;
  s->shoulder_target = h->target;
  s->base_mode = (uint8_t)b->mode;
  s->shoulder_mode = (uint8_t)h->mode;
  s->test_state = (uint8_t)T.state;
  s->test_type = (uint8_t)T.type;
  s->test_joint = (uint8_t)J[T.jid].joint;
  s->test_id = T.id;
  s->test_reason = (uint8_t)T.reason;
  s->test_marks = T.marks;
  s->test_n = T.n;
  s->test_dt_ms = T.dt_ms;
  xSemaphoreGive(lock);
}

bool dc_pop_event(r1_main_event_t *ev) {
  uint8_t e;
  if (xQueueReceive(events, &e, 0) != pdTRUE) {
    return false;
  }
  *ev = (r1_main_event_t)e;
  return true;
}
