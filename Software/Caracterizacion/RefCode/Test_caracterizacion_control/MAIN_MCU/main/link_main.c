#include "link_main.h"

#include <math.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "dc_joints.h"
#include "elbow.h"
#include "fc_main.h"
#include "main_config.h"
#include "params.h"
#include "r1_link.h"

static const char *TAG = "link";

// Protege elbow y el estado de abajo (tarea de r1_link + tarea de este modulo).
// dc_joints tiene su propio mutex (orden: primero este, despues el de dc_joints)
static SemaphoreHandle_t lock;

static volatile TickType_t last_rx;
static bool link_lost = true;    // Hasta el primer mensaje del HOST
static bool referenced;
static r1_main_event_t event;
static uint8_t event_seq;

static void post_event(r1_main_event_t ev) {
  event = ev;
  event_seq++;
  ESP_LOGI(TAG, "evento: %s", r1_main_event_name(ev));
}

static void stop_all(void) {
  dc_stop_all();
  elbow_stop();
}

static r1_result_t elbow_cmd(r1_result_t r) {
  if (r == R1_RES_CLIPPED) {
    post_event(R1_MAIN_EV_LIMIT_ELBOW);
  }
  return r;
}

static r1_result_t do_cmd(const r1_cmd_msg_t *m) {
  bool is_dc = false;
  const dc_id_t dc = dc_of_joint((r1_joint_t)m->joint, &is_dc);
  const bool testing = dc_test_running();

  switch ((r1_cmd_t)m->cmd) {
    case R1_CMD_STOP_ALL:
      stop_all();
      post_event(R1_MAIN_EV_STOPPED);
      return R1_RES_OK;

    case R1_CMD_ZERO:
      stop_all();
      dc_zero();
      elbow_zero();
      referenced = true;
      post_event(R1_MAIN_EV_ZERO_OK);
      return R1_RES_OK;

    case R1_CMD_SPEED:
      return m->joint == R1_J_ELBOW ? elbow_set_speed(m->a) : R1_RES_BAD_ARG;

    case R1_CMD_LIMIT:
      if (!isfinite(m->a) || !isfinite(m->b) || !(m->a < m->b)) {
        return R1_RES_BAD_ARG;
      }
      if (is_dc) {
        dc_set_limits(dc, m->a, m->b);
        return R1_RES_OK;
      }
      if (m->joint == R1_J_ELBOW) {
        elbow_set_limits(m->a, m->b);
        return R1_RES_OK;
      }
      return R1_RES_BAD_ARG;

    case R1_CMD_DC_DUTY:
      return is_dc ? dc_set_duty(dc, m->a, referenced) : R1_RES_BAD_ARG;

    case R1_CMD_DC_MOVE:
    case R1_CMD_DC_REL:
      if (!is_dc) {
        return R1_RES_BAD_ARG;
      }
      return dc_move(dc, m->a, m->cmd == R1_CMD_DC_REL, referenced);

    case R1_CMD_PID: {
      if (!is_dc || !isfinite(m->a) || !isfinite(m->b) || !isfinite(m->c) || m->a < 0.0f ||
          m->b < 0.0f || m->c < 0.0f) {
        return R1_RES_BAD_ARG;
      }
      prm_set((r1_joint_t)m->joint, R1_P_KP, m->a);
      prm_set((r1_joint_t)m->joint, R1_P_KI, m->b);
      prm_set((r1_joint_t)m->joint, R1_P_KD, m->c);
      return R1_RES_OK;
    }

    case R1_CMD_PARAM: {
      const r1_result_t r = prm_set((r1_joint_t)m->joint, (r1_param_t)m->sub, m->a);
      if (is_dc && (r == R1_RES_OK || r == R1_RES_CLIPPED)) {
        dc_params_changed(dc, (r1_param_t)m->sub);
      }
      return r;
    }

    case R1_CMD_PARAM_SAVE:
      return prm_save() == ESP_OK ? R1_RES_OK : R1_RES_BUSY;

    case R1_CMD_TEST_START:
      if (!is_dc) {
        return R1_RES_BAD_ARG;
      }
      if (elbow_moving()) {
        elbow_stop();   // Una sola cosa moviendose durante la prueba
      }
      return dc_test_start(dc, (r1_test_t)m->sub, m->a, m->b, m->c, m->d, referenced);

    case R1_CMD_TEST_ABORT:
      dc_test_abort(R1_TR_USER);
      return R1_RES_OK;

    case R1_CMD_MARK:
      return dc_mark();

    case R1_CMD_TEST_FETCH: {
      if (!isfinite(m->a) || m->a < 0.0f || m->a > 65535.0f) {
        return R1_RES_BAD_ARG;
      }
      r1_test_chunk_t ch;
      const r1_result_t r = dc_test_chunk((uint16_t)m->a, &ch);
      if (r == R1_RES_OK) {
        r1_link_send(R1_NODE_HOST, R1_MSG_TEST_CHUNK, &ch, sizeof(ch), NULL);
      }
      return r;
    }

    // Codo: durante una prueba de base/hombro queda bloqueado
    case R1_CMD_ELBOW_MOVE:
      return testing ? R1_RES_BUSY : elbow_cmd(elbow_move_abs(m->a, referenced));

    case R1_CMD_ELBOW_REL:
      return testing ? R1_RES_BUSY : elbow_cmd(elbow_move_rel(m->a, referenced));

    case R1_CMD_ELBOW_RUN:
      return testing ? R1_RES_BUSY : elbow_run(m->a, referenced);

    case R1_CMD_SEEK:
      if (m->joint != R1_J_ELBOW) {
        return R1_RES_BAD_ARG;
      }
      return testing ? R1_RES_BUSY : elbow_seek(m->a, m->b);

    default:
      return R1_RES_BAD_ARG;   // Ordenes del AUX u ordenes desconocidas
  }
}

// Llamado desde la tarea de r1_link
static void on_msg(r1_node_t from, uint8_t type, const void *msg, size_t len) {
  xSemaphoreTake(lock, portMAX_DELAY);
  last_rx = xTaskGetTickCount();
  if (link_lost) {
    link_lost = false;
    post_event(R1_MAIN_EV_LINK_OK);
  }
  if (type == R1_MSG_CMD) {
    const r1_cmd_msg_t *m = (const r1_cmd_msg_t *)msg;
    const r1_result_t res = do_cmd(m);
    if (res != R1_RES_OK) {
      ESP_LOGW(TAG, "Orden %u: %s", m->cmd, r1_result_name(res));
    }
    r1_ack_t ack = { .ack_seq = m->hdr.seq, .result = (uint8_t)res };
    r1_link_send(R1_NODE_HOST, R1_MSG_ACK, &ack, sizeof(ack), NULL);
  }
  xSemaphoreGive(lock);
}

// Con lock tomado
static void fill_status(r1_main_status_t *s) {
  *s = (r1_main_status_t){ 0 };
  dc_fill_status(s);
  s->elbow_deg = elbow_angle();
  s->elbow_target_deg = elbow_target();
  s->elbow_steps = elbow_steps();
  s->elbow_seek_steps = elbow_seek_steps();
  s->flags = (referenced ? R1_FLAG_REFERENCED : 0) | (link_lost ? R1_FLAG_LINK_LOST : 0) |
             (s->base_u != 0.0f ? R1_FLAG_MOVING_0 : 0) |
             (s->shoulder_u != 0.0f ? R1_FLAG_MOVING_1 : 0) |
             (elbow_moving() ? R1_FLAG_MOVING_2 : 0);
  s->fc_mask = fc_main_mask();
  s->event = (uint8_t)event;
  s->event_seq = event_seq;
}

static void link_task(void *arg) {
  TickType_t last_status = 0;
  uint8_t sent_event_seq = 0;
  uint8_t sent_fc = 0xFF;

  while (1) {
    const TickType_t now = xTaskGetTickCount();
    r1_main_status_t s;

    xSemaphoreTake(lock, portMAX_DELAY);
    // Watchdog del enlace
    if (!link_lost && now - last_rx > pdMS_TO_TICKS(R1_LINK_TIMEOUT_MS)) {
      link_lost = true;
      dc_link_lost();
      elbow_stop();
      post_event(R1_MAIN_EV_LINK_LOST);
    }
    // Eventos de la tarea de control (uno por vuelta, para que el HOST vea cada uno)
    r1_main_event_t ev;
    if (dc_pop_event(&ev)) {
      post_event(ev);
    } else {
      bool was_run = false;
      const int sk = elbow_seek_poll((fc_main_mask() & R1_FC_MAIN_ELBOW) != 0);
      if (sk != 0) {
        post_event(sk > 0 ? R1_MAIN_EV_SEEK_DONE : R1_MAIN_EV_SEEK_FAIL);
      } else if (elbow_finished(&was_run)) {
        post_event(was_run ? R1_MAIN_EV_LIMIT_ELBOW : R1_MAIN_EV_ELBOW_DONE);
      }
    }
    fill_status(&s);
    xSemaphoreGive(lock);

    if (s.event_seq != sent_event_seq || s.fc_mask != sent_fc ||
        now - last_status >= pdMS_TO_TICKS(R1_STATUS_PERIOD_MS)) {
      sent_event_seq = s.event_seq;
      sent_fc = s.fc_mask;
      last_status = now;
      r1_link_send(R1_NODE_HOST, R1_MSG_MAIN_STATUS, &s, sizeof(s), NULL);
    }
    vTaskDelay(pdMS_TO_TICKS(LINK_TASK_PERIOD_MS));
  }
}

esp_err_t link_main_start(void) {
  lock = xSemaphoreCreateMutex();
  if (lock == NULL) {
    return ESP_ERR_NO_MEM;
  }
  esp_err_t err = r1_link_init(R1_NODE_MAIN, on_msg);
  if (err != ESP_OK) {
    return err;
  }
  if (xTaskCreatePinnedToCore(link_task, "link_main", LINK_TASK_STACK, NULL, LINK_TASK_PRIORITY,
                              NULL, 0) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
