/**
 * @file motor_test.c
 * @brief Pruebas STEP / CPR / PID_STEP del motor bajo prueba (ver motor_test.h).
 *        Version de un solo motor de dc_joints.c (RefCode/Test_caracterizacion_control/MAIN_MCU).
 */

#include "motor_test.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "app_config.h"
#include "encoder.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "motor_drv.h"
#include "pid.h"

static const char *TAG = "TEST";

#define DT_S    (CTRL_PERIOD_MS / 1000.0f)
#define PRE_MS   500    // STEP / PID_STEP / VEL_STEP: tiempo quieto antes del escalon
#define POST_MS  1000   // STEP / VEL_STEP: tiempo despues del escalon
#define BRAKE_MS 300    // RAMP: freno al final
#define RAMP_MOVED_COUNTS 20   // RAMP: cuentas para dar por arrancada la rueda (~3,6 grados de rueda)
#define VEL_RING (VEL_N_MAX + 1)
#define VEL_STOP_DEG_S 5.0f   // VEL: con objetivo 0 y |w| menor que esto, frena

static struct {
  mt_mode_t mode;
  float u;             // % aplicado (antes de MOTOR_SIGN)
  bool coast;          // Con u = 0: rueda libre en vez de freno
  int32_t counts;      // Ultima lectura, con ENC_SIGN
  float deg;
  int32_t vel_hist[VEL_RING];
  int vel_idx, vel_fill;
  float vel;           // Velocidad medida en VEL_N periodos [grados/s]

  // VEL
  pid_ctrl_t vpid;
  float vtarget;       // Objetivo de velocidad
  float vref_v;        // Referencia (sigue al objetivo con VACC)
  bool vramp;          // Usa la rampa VACC

  // POS
  pid_ctrl_t pid;
  float target, ref, vref, aref;
  uint32_t settle_ms;
  bool done_sent;

  // Bloqueo
  int32_t stall_counts;
  uint32_t stall_ms;
} M;

// Prueba en curso (una sola a la vez)
static struct {
  test_state_t state;
  test_type_t type;
  uint8_t id;
  test_reason_t reason;
  float a, b, c, d;
  uint32_t t_ms;
  uint16_t n;
  uint8_t dt_ms;
  uint32_t next_sample_ms;
  uint8_t marks;
  bool mark_pending;
  float start_deg;
  bool step_on;       // PID_STEP / VEL_STEP: la referencia ya cambio
  int ramp_half;      // RAMP: 0 = sentido +, 1 = sentido -
  int32_t ramp_cnt0;  // RAMP: cuentas al empezar el sentido actual
  bool ramp_moved;    // RAMP: la rueda ya arranco en este sentido
} T;

static mt_sample_t *buf;
static SemaphoreHandle_t lock;
static QueueHandle_t events;

#define P(p) prm_get(p)

// ---------------------------------------------------------------------------
// Utilidades (con lock tomado)
// ---------------------------------------------------------------------------
static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static float sgnf(float v) {
  return v > 0.0f ? 1.0f : (v < 0.0f ? -1.0f : 0.0f);
}

static void post(mt_event_t ev) {
  const uint8_t e = (uint8_t)ev;
  xQueueSend(events, &e, 0);
}

static float counts_to_deg(int32_t c) {
  return c * 360.0f / (P(P_CPR) * P(P_GEAR));
}

static void read_encoder(void) {
  M.counts = (int32_t)(P(P_ENC_SIGN) * (float)encoder_get_count());
  M.deg = counts_to_deg(M.counts);
}

static void update_vel(void) {
  M.vel_hist[M.vel_idx] = M.counts;
  if (M.vel_fill < VEL_RING) {
    M.vel_fill++;
  }
  int n = (int)P(P_VEL_N);
  if (n > M.vel_fill - 1) {
    n = M.vel_fill - 1;
  }
  if (n <= 0) {
    M.vel = 0.0f;
  } else {
    const int old = (M.vel_idx - n + VEL_RING) % VEL_RING;
    M.vel = counts_to_deg(M.counts - M.vel_hist[old]) / (n * DT_S);
  }
  M.vel_idx = (M.vel_idx + 1) % VEL_RING;
}

static void output(void) {
  if (M.u == 0.0f) {
    if (M.coast) {
      motor_drv_set_pct(0.0f);
    } else {
      motor_drv_brake();
    }
  } else {
    motor_drv_set_pct(P(P_MOTOR_SIGN) * M.u);
  }
}

static void set_idle(void) {
  M.mode = MT_IDLE;
  M.u = 0.0f;
  M.coast = false;
  M.vtarget = M.vref_v = 0.0f;
  output();
}

// Lleva u hacia target respetando SLEW. Bajar el modulo o frenar es inmediato
static float slew(float u, float target) {
  const float rate = P(P_SLEW);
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

// Bloqueo: |u| alto sin cuentas nuevas por STALL_MS
static bool stalled(void) {
  if (fabsf(M.u) < P(P_STALL_U) || P(P_STALL_U) <= 0.0f) {
    M.stall_ms = 0;
    M.stall_counts = M.counts;
    return false;
  }
  if (abs(M.counts - M.stall_counts) > 2) {
    M.stall_counts = M.counts;
    M.stall_ms = 0;
    return false;
  }
  M.stall_ms += CTRL_PERIOD_MS;
  return M.stall_ms >= STALL_MS;
}

// ---------------------------------------------------------------------------
// PID de posicion
// ---------------------------------------------------------------------------
// Avanza la referencia hacia el objetivo con VMAX / ACCEL
static void profile_step(void) {
  const float vmax = P(P_VMAX);
  const float acc = P(P_ACCEL);
  const float dist = M.target - M.ref;
  if (vmax <= 0.0f || dist == 0.0f) {
    M.ref = M.target;
    M.vref = 0.0f;
    return;
  }
  const float dir = sgnf(dist);
  float v_des = dir * vmax;
  if (acc > 0.0f) {
    const float v_stop = sqrtf(2.0f * acc * fabsf(dist));
    v_des = dir * fminf(vmax, v_stop);
    const float dv = acc * DT_S;
    M.vref = fabsf(v_des - M.vref) <= dv ? v_des : M.vref + sgnf(v_des - M.vref) * dv;
  } else {
    M.vref = v_des;
  }
  const float step = M.vref * DT_S;
  if (sgnf(M.vref) == dir && fabsf(step) >= fabsf(dist)) {
    M.ref = M.target;
    M.vref = 0.0f;
  } else {
    M.ref += step;
  }
}

static void profile(void) {
  const float v0 = M.vref;
  profile_step();
  // aref solo con rampa de aceleracion y mientras el perfil se mueve (al llegar vref pasa a 0 de golpe)
  const float acc = P(P_ACCEL);
  M.aref = (acc > 0.0f && M.vref != 0.0f) ? clampf((M.vref - v0) / DT_S, -acc, acc) : 0.0f;
}

// u = PID(ref - deg) + prealimentacion (KFF_V * vref + KFF_A * aref y, mientras el perfil se mueve,
// DEADBAND con el signo de vref). Quieto, DEADBAND se suma con el signo de u.
// El PID satura en [-U_MAX - ff, U_MAX - ff] para que el anti-windup vea la salida total.
static float pid_output(void) {
  const float umax = P(P_U_MAX);
  const float db = P(P_DEADBAND);
  const bool moving = M.vref != 0.0f;
  const bool ff_friction = moving && P(P_KFF_V) > 0.0f;

  float ff = P(P_KFF_V) * M.vref + P(P_KFF_A) * M.aref;
  if (ff_friction) {
    ff += sgnf(M.vref) * db;
  }
  ff = clampf(ff, -umax, umax);

  M.pid.out_min = -umax - ff;
  M.pid.out_max = umax - ff;
  pid_set_gains(&M.pid, P(P_KP), P(P_KI), P(P_KD));
  float u = pid_update(&M.pid, M.ref, M.deg, DT_S);
  if (!ff_friction && db > 0.0f && u != 0.0f && fabsf(M.ref - M.deg) > P(P_TOL)) {
    u += sgnf(u) * db;
  }
  return clampf(u + ff, -umax, umax);
}

static void pos_begin(void) {
  if (M.mode != MT_POS) {
    M.ref = M.deg;
    M.vref = 0.0f;
    M.aref = 0.0f;
    pid_reset(&M.pid);
  }
  M.settle_ms = 0;
  M.done_sent = false;
  M.stall_ms = 0;
  M.stall_counts = M.counts;
}

// Un ciclo en POS. true si se corto por bloqueo
static bool pos_step(bool report) {
  profile();
  M.u = pid_output();
  M.coast = false;
  if (stalled()) {
    ESP_LOGW(TAG, "bloqueo con PID, frenado");
    return true;
  }
  if (report) {
    if (M.ref == M.target && fabsf(M.target - M.deg) <= P(P_TOL)) {
      M.settle_ms += CTRL_PERIOD_MS;
      if (!M.done_sent && M.settle_ms >= (uint32_t)P(P_SETTLE_MS)) {
        M.done_sent = true;
        post(EV_POS_DONE);
      }
    } else {
      M.settle_ms = 0;
    }
  }
  return false;
}

// ---------------------------------------------------------------------------
// Control de velocidad
// ---------------------------------------------------------------------------
static void vel_begin(void) {
  if (M.mode != MT_VEL) {
    M.vref_v = M.vel;   // Sin salto si la rueda ya giraba
    pid_reset(&M.vpid);
  }
  M.stall_ms = 0;
  M.stall_counts = M.counts;
}

// u = KFF_V * vref + DEADBAND * sign(vref) + PI(vref - w). El PI satura en [-U_MAX - ff, U_MAX - ff]
static float vel_output(void) {
  const float umax = P(P_U_MAX);
  const float db = P(P_DEADBAND);
  float ff = P(P_KFF_V) * M.vref_v;
  if (M.vref_v != 0.0f && db > 0.0f) {
    ff += sgnf(M.vref_v) * db;
  }
  ff = clampf(ff, -umax, umax);
  M.vpid.out_min = -umax - ff;
  M.vpid.out_max = umax - ff;
  pid_set_gains(&M.vpid, P(P_VKP), P(P_VKI), 0.0f);
  const float u = pid_update(&M.vpid, M.vref_v, M.vel, DT_S);
  return clampf(u + ff, -umax, umax);
}

// Un ciclo del lazo de velocidad. true si se corto por bloqueo
static bool vel_step(void) {
  const float acc = P(P_VACC);
  if (!M.vramp || acc <= 0.0f) {
    M.vref_v = M.vtarget;
  } else {
    const float dv = acc * DT_S, d = M.vtarget - M.vref_v;
    M.vref_v = fabsf(d) <= dv ? M.vtarget : M.vref_v + sgnf(d) * dv;
  }
  M.coast = false;
  if (M.vtarget == 0.0f && M.vref_v == 0.0f && fabsf(M.vel) < VEL_STOP_DEG_S) {
    M.u = 0.0f;   // Objetivo 0 alcanzado: freno, sin integral acumulada
    pid_reset(&M.vpid);
    return false;
  }
  M.u = vel_output();
  if (stalled()) {
    ESP_LOGW(TAG, "bloqueo con control de velocidad, frenado");
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// Pruebas
// ---------------------------------------------------------------------------
static void test_end(test_state_t st, test_reason_t why) {
  T.state = st;
  T.reason = why;
  if (T.type == TEST_PID_STEP && st == TS_DONE) {
    M.mode = MT_POS;   // Queda sosteniendo la posicion final
    M.done_sent = true;
  } else {
    set_idle();   // STEP con rueda libre (d = 1) tambien frena recien ahora
  }
  post(st == TS_DONE ? EV_TEST_DONE : EV_TEST_ABORTED);
  ESP_LOGI(TAG, "%s: %s (%s), %u muestras", mt_test_name(T.type), mt_state_name(st),
           mt_reason_name(why), T.n);
}

// u pedido por la prueba en el instante t (lazo abierto). *end = true cuando termina
static float test_u(uint32_t t, bool *end, bool *coast) {
  *end = false;
  *coast = false;
  switch (T.type) {
    case TEST_STEP: {
      const uint32_t on = (uint32_t)T.b;
      if (t < PRE_MS) return 0.0f;
      if (t < PRE_MS + on) return T.a;
      *coast = T.d != 0.0f;
      if (t >= PRE_MS + on + POST_MS) *end = true;
      return 0.0f;
    }
    case TEST_RAMP: {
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
    case TEST_CPR:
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

static void test_log(void) {
  if (T.t_ms < T.next_sample_ms) {
    return;
  }
  T.next_sample_ms += T.dt_ms;
  if (T.n >= TEST_BUF_SAMPLES) {
    test_end(TS_DONE, TR_FULL);
    return;
  }
  mt_sample_t *s = &buf[T.n++];
  s->counts = M.counts;
  const float ref = T.type == TEST_PID_STEP ? M.ref : (T.type == TEST_VEL_STEP ? M.vref_v : 0.0f);
  s->ref_x100 = (int32_t)lroundf(clampf(ref, -2e7f, 2e7f) * 100.0f);
  s->u_x100 = (int16_t)lroundf(clampf(M.u, -100.0f, 100.0f) * 100.0f);
  s->flags = (T.mark_pending ? SF_MARK : 0) | (T.step_on ? SF_REF : 0);
  T.mark_pending = false;
}

static void test_step(void) {
  const uint32_t t = T.t_ms;

  // Seguridad
  const bool closed = T.type == TEST_PID_STEP || T.type == TEST_VEL_STEP;
  if (!closed && fabsf(M.deg - T.start_deg) > T.c) {
    test_end(TS_DONE, TR_TRAVEL);
    return;
  }
  // En RAMP la rueda esta quieta a proposito por debajo de la zona muerta (subiendo antes de arrancar y bajando
  // despues de parar): el corte por bloqueo solo cuenta mientras u sube y despues de que la rueda arranco en ese
  // sentido (si se frena ahi, algo la traba). La escalera ya esta acotada por TEST_UCAP y por el tiempo.
  bool check_stall = true;
  if (T.type == TEST_RAMP) {
    const uint32_t n = (uint32_t)ceilf(T.a);
    const uint32_t seg = (t / (uint32_t)T.b) / n;   // 0 sube +, 1 baja +, 2 sube -, 3 baja -
    const int half = seg >= 2u ? 1 : 0;
    if (half != T.ramp_half) {
      T.ramp_half = half;
      T.ramp_moved = false;
      T.ramp_cnt0 = M.counts;
    }
    if (!T.ramp_moved && abs(M.counts - T.ramp_cnt0) > RAMP_MOVED_COUNTS) {
      T.ramp_moved = true;
    }
    check_stall = T.ramp_moved && (seg == 0u || seg == 2u);
  }
  if (!check_stall) {
    M.stall_ms = 0;
    M.stall_counts = M.counts;
  } else if (stalled()) {
    test_end(TS_ABORTED, TR_STALL);
    return;
  }
  // Termina despues de guardar la muestra con la ultima marca
  if (T.type == TEST_CPR && T.d > 0.0f && T.marks >= (uint8_t)T.d && !T.mark_pending) {
    test_end(TS_DONE, TR_MARKS);
    return;
  }

  if (T.type == TEST_PID_STEP) {
    if (!T.step_on && t >= PRE_MS) {
      T.step_on = true;
      M.target = T.start_deg + T.a;
      if (T.c == 0.0f) {
        M.ref = M.target;   // Escalon puro
        M.vref = 0.0f;
      }
    }
    if (t >= PRE_MS + (uint32_t)T.b) {
      test_end(TS_DONE, TR_NONE);
      return;
    }
    if (pos_step(false)) {
      test_end(TS_ABORTED, TR_STALL);
      return;
    }
  } else if (T.type == TEST_VEL_STEP) {
    if (!T.step_on && t >= PRE_MS) {
      T.step_on = true;
      M.vtarget = T.a;
    }
    if (t >= PRE_MS + (uint32_t)T.b) {
      M.vtarget = 0.0f;   // Vuelta a 0 con el lazo cerrado
    }
    if (t >= PRE_MS + (uint32_t)T.b + POST_MS) {
      test_end(TS_DONE, TR_NONE);
      return;
    }
    if (vel_step()) {
      test_end(TS_ABORTED, TR_STALL);
      return;
    }
  } else {
    bool end, coast;
    const float ut = test_u(t, &end, &coast);
    if (end) {
      test_end(TS_DONE, TR_NONE);
      return;
    }
    M.u = T.type == TEST_STEP ? ut : slew(M.u, ut);   // El escalon no pasa por SLEW
    M.coast = coast;
  }
  output();
  test_log();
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
    read_encoder();
    update_vel();
    switch (M.mode) {
      case MT_IDLE:
        break;
      case MT_TEST:
        if (T.state == TS_RUNNING) {
          test_step();
        } else {
          set_idle();
        }
        break;
      case MT_POS:
        if (pos_step(true)) {
          set_idle();
          post(EV_FAULT);
        } else {
          output();
        }
        break;
      case MT_VEL:
        if (vel_step()) {
          set_idle();
          post(EV_FAULT);
        } else {
          output();
        }
        break;
    }
    xSemaphoreGive(lock);
  }
}

// ---------------------------------------------------------------------------
// API
// ---------------------------------------------------------------------------
esp_err_t mt_init(void) {
  lock = xSemaphoreCreateMutex();
  events = xQueueCreate(16, sizeof(uint8_t));
  buf = heap_caps_malloc(TEST_BUF_SAMPLES * sizeof(mt_sample_t), MALLOC_CAP_8BIT);
  if (lock == NULL || events == NULL || buf == NULL) {
    return ESP_ERR_NO_MEM;
  }
  esp_err_t e = motor_drv_init();
  if (e == ESP_OK) {
    e = encoder_init();
  }
  if (e != ESP_OK) {
    return e;
  }
  pid_init(&M.pid, 0, 0, 0, -DEF_U_MAX, DEF_U_MAX);
  pid_init(&M.vpid, 0, 0, 0, -DEF_U_MAX, DEF_U_MAX);
  read_encoder();
  set_idle();
  if (xTaskCreatePinnedToCore(ctrl_task, "ctrl", CTRL_TASK_STACK, NULL, CTRL_TASK_PRIO, NULL,
                              CTRL_TASK_CORE) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  ESP_LOGI(TAG, "Control a %d ms, buffer de %d muestras", CTRL_PERIOD_MS, TEST_BUF_SAMPLES);
  return ESP_OK;
}

mt_result_t mt_test_start(test_type_t type, float a, float b, float c, float d) {
  if (!isfinite(a) || !isfinite(b) || !isfinite(c) || !isfinite(d) || type <= TEST_NONE ||
      type >= TEST_COUNT) {
    return RES_BAD_ARG;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == TS_RUNNING) {
    xSemaphoreGive(lock);
    return RES_BUSY;
  }
  mt_result_t res = RES_OK;
  const float cap = P(P_TEST_UCAP);
  // Valores por defecto (0 = por defecto) y topes
  switch (type) {
    case TEST_STEP:
      if (a == 0.0f) a = cap / 2.0f;
      if (b <= 0.0f) b = 1000.0f;
      if (c <= 0.0f) c = 3600.0f;
      break;
    case TEST_RAMP:
      if (a == 0.0f) a = cap;
      a = fabsf(a);
      if (b <= 0.0f) b = 100.0f;
      if (c <= 0.0f) c = 360000.0f;
      break;
    case TEST_CPR:
      if (a == 0.0f) a = 20.0f;
      if (b <= 0.0f) b = 60.0f;
      if (c <= 0.0f) c = 36000.0f;
      break;
    case TEST_PID_STEP:
      if (a == 0.0f || fabsf(a) > 3600.0f) {
        xSemaphoreGive(lock);
        return RES_BAD_ARG;
      }
      if (b <= 0.0f) b = 3000.0f;
      break;
    case TEST_VEL_STEP:
      if (a == 0.0f) {
        xSemaphoreGive(lock);
        return RES_BAD_ARG;
      }
      if (fabsf(a) > VEL_MAX_DEG_S) {
        a = copysignf(VEL_MAX_DEG_S, a);
        res = RES_CLIPPED;
      }
      if (b <= 0.0f) b = 2000.0f;
      break;
    default:
      break;
  }
  if (type != TEST_PID_STEP && type != TEST_VEL_STEP && fabsf(a) > cap) {
    a = copysignf(cap, a);
    res = RES_CLIPPED;
  }
  // Duracion acotada por el buffer
  const uint32_t max_ms = (uint32_t)TEST_BUF_SAMPLES * (type == TEST_CPR ? TEST_CPR_DT_MS : CTRL_PERIOD_MS);
  if (type == TEST_CPR && b * 1000.0f > max_ms) {
    b = max_ms / 1000.0f;
    res = RES_CLIPPED;
  } else if (type == TEST_RAMP) {
    const float steps = 4.0f * ceilf(a);
    if (steps * b + BRAKE_MS > max_ms) {
      b = floorf((max_ms - BRAKE_MS) / steps);
      res = RES_CLIPPED;
    }
  } else if (type != TEST_CPR && PRE_MS + b + POST_MS > max_ms) {
    b = max_ms - PRE_MS - POST_MS;
    res = RES_CLIPPED;
  }

  read_encoder();
  if (type == TEST_PID_STEP) {
    pos_begin();
    M.ref = M.target = M.deg;   // Sostiene donde esta durante PRE_MS
    M.vref = 0.0f;
  } else if (type == TEST_VEL_STEP) {
    vel_begin();
    M.vtarget = 0.0f;
    M.vramp = c != 0.0f;
  } else {
    M.u = 0.0f;
  }
  M.mode = MT_TEST;
  M.stall_ms = 0;
  M.stall_counts = M.counts;

  T.state = TS_RUNNING;
  T.type = type;
  T.id++;
  T.reason = TR_NONE;
  T.a = a;
  T.b = b;
  T.c = c;
  T.d = d;
  T.t_ms = 0;
  T.n = 0;
  T.dt_ms = type == TEST_CPR ? TEST_CPR_DT_MS : CTRL_PERIOD_MS;
  T.next_sample_ms = 0;
  T.marks = 0;
  T.mark_pending = false;
  T.start_deg = M.deg;
  T.step_on = false;
  T.ramp_half = 0;
  T.ramp_moved = false;
  T.ramp_cnt0 = M.counts;
  ESP_LOGI(TAG, "%s: a=%.2f b=%.2f c=%.2f d=%.2f", mt_test_name(type), a, b, c, d);
  xSemaphoreGive(lock);
  return res;
}

void mt_test_abort(test_reason_t why) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == TS_RUNNING) {
    test_end(TS_ABORTED, why);
  }
  xSemaphoreGive(lock);
}

mt_result_t mt_mark(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  const bool run = T.state == TS_RUNNING;
  if (run) {
    T.mark_pending = true;
    if (T.marks < 255) {
      T.marks++;
    }
  }
  xSemaphoreGive(lock);
  return run ? RES_OK : RES_BUSY;
}

mt_result_t mt_set_vel(float v) {
  if (!isfinite(v)) {
    return RES_BAD_ARG;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  mt_result_t res = RES_OK;
  if (T.state == TS_RUNNING) {
    res = RES_BUSY;
  } else if (v == 0.0f) {
    set_idle();
    M.vtarget = M.vref_v = 0.0f;
  } else {
    if (fabsf(v) > VEL_MAX_DEG_S) {
      v = copysignf(VEL_MAX_DEG_S, v);
      res = RES_CLIPPED;
    }
    vel_begin();
    M.vtarget = v;
    M.vramp = true;
    M.mode = MT_VEL;
    ESP_LOGI(TAG, "velocidad %.1f grados/s", v);
  }
  xSemaphoreGive(lock);
  return res;
}

void mt_stop(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == TS_RUNNING) {
    test_end(TS_ABORTED, TR_STOP);
  }
  set_idle();
  xSemaphoreGive(lock);
}

void mt_pc_lost(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == TS_RUNNING) {
    test_end(TS_ABORTED, TR_PC);
  }
  set_idle();
  xSemaphoreGive(lock);
}

void mt_zero(void) {
  xSemaphoreTake(lock, portMAX_DELAY);
  if (T.state == TS_RUNNING) {
    test_end(TS_ABORTED, TR_STOP);
  }
  set_idle();
  encoder_reset();
  read_encoder();
  M.vel_fill = 0;
  xSemaphoreGive(lock);
}

void mt_params_changed(param_t p) {
  // Cambiar la conversion o los signos con el PID o una prueba andando seria peligroso: frenar
  if (p == P_CPR || p == P_GEAR || p == P_ENC_SIGN || p == P_MOTOR_SIGN) {
    xSemaphoreTake(lock, portMAX_DELAY);
    if (T.state == TS_RUNNING) {
      test_end(TS_ABORTED, TR_USER);
    }
    if (M.mode == MT_POS || M.mode == MT_VEL) {
      set_idle();
    }
    read_encoder();
    M.vel_fill = 0;
    xSemaphoreGive(lock);
  }
}

void mt_status(mt_status_t *s) {
  xSemaphoreTake(lock, portMAX_DELAY);
  s->counts = M.counts;
  s->deg = M.deg;
  s->vel = M.vel;
  s->u = M.u;
  s->ref = M.ref;
  s->target = M.target;
  s->vref = M.vref_v;
  s->vtarget = M.vtarget;
  s->mode = M.mode;
  s->test_state = T.state;
  s->test_type = T.type;
  s->test_reason = T.reason;
  s->test_id = T.id;
  s->test_marks = T.marks;
  s->test_dt_ms = T.dt_ms;
  s->test_n = T.n;
  xSemaphoreGive(lock);
}

bool mt_pop_event(mt_event_t *ev) {
  uint8_t e;
  if (xQueueReceive(events, &e, 0) != pdTRUE) {
    return false;
  }
  *ev = (mt_event_t)e;
  return true;
}

mt_result_t mt_test_samples(uint16_t first, uint16_t max, mt_sample_t *out, uint16_t *n_out) {
  xSemaphoreTake(lock, portMAX_DELAY);
  mt_result_t res = RES_OK;
  *n_out = 0;
  if (T.state == TS_RUNNING) {
    res = RES_BUSY;
  } else if (first >= T.n) {
    res = RES_BAD_ARG;
  } else {
    const uint16_t n = (T.n - first) < max ? (T.n - first) : max;
    memcpy(out, &buf[first], n * sizeof(mt_sample_t));
    *n_out = n;
  }
  xSemaphoreGive(lock);
  return res;
}

// ---------------------------------------------------------------------------
// Nombres (los usa el protocolo de texto)
// ---------------------------------------------------------------------------
static const char *TEST_NAMES[TEST_COUNT] = { "NONE", "STEP", "RAMP", "CPR", "PID_STEP", "VEL_STEP" };

const char *mt_test_name(test_type_t t) {
  return (t >= 0 && t < TEST_COUNT) ? TEST_NAMES[t] : "?";
}

bool mt_test_by_name(const char *name, test_type_t *out) {
  for (int i = 1; i < TEST_COUNT; i++) {
    if (strcasecmp(name, TEST_NAMES[i]) == 0) {
      *out = (test_type_t)i;
      return true;
    }
  }
  return false;
}

const char *mt_state_name(test_state_t s) {
  static const char *n[] = { "idle", "running", "done", "aborted" };
  return (s >= 0 && s <= TS_ABORTED) ? n[s] : "?";
}

const char *mt_reason_name(test_reason_t r) {
  static const char *n[] = { "none", "stop", "user", "travel", "stall", "full", "marks", "pc" };
  return (r >= 0 && r <= TR_PC) ? n[r] : "?";
}

const char *mt_mode_name(mt_mode_t m) {
  static const char *n[] = { "idle", "test", "pos", "vel" };
  return (m >= 0 && m <= MT_VEL) ? n[m] : "?";
}
