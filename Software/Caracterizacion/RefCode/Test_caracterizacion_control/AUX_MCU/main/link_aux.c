#include "link_aux.h"

#include <math.h>
#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "actuators.h"
#include "aux_config.h"
#include "cart.h"
#include "fc_inputs.h"
#include "r1_link.h"

static const char *TAG = "link";

static volatile TickType_t last_rx;   // Ultimo mensaje del HOST
static volatile bool link_lost = true; // Hasta el primer mensaje del HOST

static void send_ack(uint8_t seq, r1_result_t res) {
  r1_ack_t ack = { .ack_seq = seq, .result = (uint8_t)res };
  r1_link_send(R1_NODE_HOST, R1_MSG_ACK, &ack, sizeof(ack), NULL);
}

#define NVS_NS "r1prm"
#define NVS_KEY_MMREV "mmrev"

static void load_params(void) {
  nvs_handle_t h;
  if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
    return;
  }
  float v;
  size_t len = sizeof(v);
  if (nvs_get_blob(h, NVS_KEY_MMREV, &v, &len) == ESP_OK && len == sizeof(v) && v > 0.0f) {
    cart_set_mm_per_rev(v);
  }
  nvs_close(h);
}

static esp_err_t save_params(void) {
  nvs_handle_t h;
  esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
  if (err != ESP_OK) {
    return err;
  }
  const float v = cart_get_mm_per_rev();
  err = nvs_set_blob(h, NVS_KEY_MMREV, &v, sizeof(v));
  if (err == ESP_OK) {
    err = nvs_commit(h);
  }
  nvs_close(h);
  return err;
}

static r1_result_t do_cmd(const r1_cmd_msg_t *m) {
  cart_status_t st;
  float lo, hi;

  switch ((r1_cmd_t)m->cmd) {
    case R1_CMD_STOP_ALL:
      cart_stop();
      act_set_on(ACT_TOOL, false);   // La bomba no se toca
      return R1_RES_OK;

    case R1_CMD_ZERO:
      cart_set_zero();
      return R1_RES_OK;

    case R1_CMD_SPEED:
      if (m->joint != R1_J_CART || !(m->a > 0.0f)) {
        return R1_RES_BAD_ARG;
      }
      cart_set_speed(m->a);
      return (m->a < CART_SPEED_MIN_MMS || m->a > CART_SPEED_MAX_MMS) ? R1_RES_CLIPPED : R1_RES_OK;

    case R1_CMD_LIMIT:
      if (m->joint != R1_J_CART || !isfinite(m->a) || !isfinite(m->b) || !(m->a < m->b)) {
        return R1_RES_BAD_ARG;
      }
      cart_set_limits(m->a, m->b);
      return R1_RES_OK;

    case R1_CMD_CART_MOVE:
      if (!isfinite(m->a)) {
        return R1_RES_BAD_ARG;
      }
      cart_get_status(&st);
      if (!st.referenced) {
        return R1_RES_NO_REF;
      }
      cart_get_limits(&lo, &hi);
      cart_move_abs(m->a);
      return (m->a < lo || m->a > hi) ? R1_RES_CLIPPED : R1_RES_OK;

    case R1_CMD_CART_REL: {
      if (!isfinite(m->a)) {
        return R1_RES_BAD_ARG;
      }
      cart_get_status(&st);
      cart_get_limits(&lo, &hi);
      const float dest = st.pos_mm + m->a;
      cart_move_rel(m->a);
      return (st.referenced && (dest < lo || dest > hi)) ? R1_RES_CLIPPED : R1_RES_OK;
    }

    case R1_CMD_CART_RUN: {
      if (!isfinite(m->a)) {
        return R1_RES_BAD_ARG;
      }
      const float v = fabsf(m->a);
      cart_get_status(&st);
      cart_get_limits(&lo, &hi);
      if (v != 0.0f && st.referenced &&
          ((m->a > 0.0f && st.pos_mm >= hi) || (m->a < 0.0f && st.pos_mm <= lo))) {
        return R1_RES_LIMIT;
      }
      cart_run(m->a);
      return (v != 0.0f && (v < CART_SPEED_MIN_MMS || v > CART_SPEED_MAX_MMS)) ? R1_RES_CLIPPED
                                                                                : R1_RES_OK;
    }

    case R1_CMD_SEEK:
      if (m->joint != R1_J_CART || !isfinite(m->a) || m->a == 0.0f || !isfinite(m->b)) {
        return R1_RES_BAD_ARG;
      }
      cart_seek(m->a, m->b);
      return R1_RES_OK;

    case R1_CMD_PARAM:
      if (m->joint != R1_J_CART || m->sub != R1_P_MM_PER_REV || !isfinite(m->a) || !(m->a > 0.0f)) {
        return R1_RES_BAD_ARG;
      }
      cart_get_status(&st);
      if (st.mode != CART_IDLE) {
        return R1_RES_BUSY;
      }
      cart_set_mm_per_rev(m->a);
      return R1_RES_OK;

    case R1_CMD_PARAM_SAVE:
      return save_params() == ESP_OK ? R1_RES_OK : R1_RES_BUSY;

    case R1_CMD_TOOL:
      act_set_on(ACT_TOOL, m->a != 0.0f);
      return R1_RES_OK;

    case R1_CMD_PUMP:
      act_set_on(ACT_PUMP, m->a != 0.0f);
      return R1_RES_OK;

    default:
      return R1_RES_BAD_ARG;   // Ordenes del MAIN u ordenes desconocidas
  }
}

// Llamado desde la tarea de r1_link
static void on_msg(r1_node_t from, uint8_t type, const void *msg, size_t len) {
  last_rx = xTaskGetTickCount();
  if (link_lost) {
    link_lost = false;
    cart_post_event(CART_EV_LINK_OK);
  }
  if (type == R1_MSG_CMD) {
    const r1_cmd_msg_t *m = (const r1_cmd_msg_t *)msg;
    const r1_result_t res = do_cmd(m);
    if (res != R1_RES_OK) {
      ESP_LOGW(TAG, "Orden %u: %s", m->cmd, r1_result_name(res));
    }
    send_ack(m->hdr.seq, res);
  }
}

static void send_status(void) {
  cart_status_t c;
  act_status_t tool, pump;
  cart_get_status(&c);
  act_get(ACT_TOOL, &tool);
  act_get(ACT_PUMP, &pump);

  r1_aux_status_t s = {
    .cart_mm = c.pos_mm,
    .cart_target_mm = c.target_mm,
    .cart_mode = (uint8_t)c.mode,
    .flags = (c.referenced ? R1_FLAG_REFERENCED : 0) | (link_lost ? R1_FLAG_LINK_LOST : 0) |
             (c.moving ? R1_FLAG_MOVING_0 : 0) | (tool.on ? R1_FLAG_TOOL_ON : 0) |
             (pump.on ? R1_FLAG_PUMP_ON : 0),
    .fc_mask = (limits_get(FC_CART_1) ? R1_FC_AUX_CART_1 : 0) |
               (limits_get(FC_CART_2) ? R1_FC_AUX_CART_2 : 0) |
               (limits_get(FC_VENTOSA) ? R1_FC_AUX_VENTOSA : 0),
    .event = (uint8_t)c.event,
    .event_seq = (uint8_t)c.event_seq,
    .cart_steps = c.x_steps,
    .cart_seek_steps = c.seek_steps,
  };
  r1_link_send(R1_NODE_HOST, R1_MSG_AUX_STATUS, &s, sizeof(s), NULL);
}

static void link_task(void *arg) {
  TickType_t last_status = 0;
  uint32_t last_event_seq = 0;
  uint8_t last_fc = 0xFF;

  while (1) {
    const TickType_t now = xTaskGetTickCount();

    // Watchdog del enlace
    if (!link_lost && now - last_rx > pdMS_TO_TICKS(R1_LINK_TIMEOUT_MS)) {
      link_lost = true;
      cart_stop();
      act_set_on(ACT_TOOL, false);
      cart_post_event(CART_EV_LINK_LOST);
    }

    // Estado: periodico, o enseguida si hay evento nuevo o cambio un FC
    cart_status_t c;
    cart_get_status(&c);
    const uint8_t fc = (limits_get(FC_CART_1) ? 1 : 0) | (limits_get(FC_CART_2) ? 2 : 0) |
                       (limits_get(FC_VENTOSA) ? 4 : 0);
    if (c.event_seq != last_event_seq || fc != last_fc ||
        now - last_status >= pdMS_TO_TICKS(R1_STATUS_PERIOD_MS)) {
      last_event_seq = c.event_seq;
      last_fc = fc;
      last_status = now;
      send_status();
    }
    vTaskDelay(pdMS_TO_TICKS(LINK_TASK_PERIOD_MS));
  }
}

esp_err_t link_aux_start(void) {
  esp_err_t err = r1_link_init(R1_NODE_AUX, on_msg);   // Tambien inicializa NVS
  if (err != ESP_OK) {
    return err;
  }
  load_params();
  if (xTaskCreate(link_task, "link_aux", LINK_TASK_STACK, NULL, LINK_TASK_PRIORITY, NULL) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
