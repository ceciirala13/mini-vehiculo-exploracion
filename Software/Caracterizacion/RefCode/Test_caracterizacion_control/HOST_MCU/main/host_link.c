#include "host_link.h"

#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "host_config.h"
#include "pc_serial.h"
#include "r1_link.h"

static const char *TAG = "host_link";

typedef struct {
  r1_node_t from;
  uint8_t ack_seq;
  uint8_t result;
} ack_item_t;

static QueueHandle_t ack_queue;
static QueueHandle_t chunk_queue;   // R1_MSG_TEST_CHUNK recibidos
static SemaphoreHandle_t st_lock;   // Protege los estados guardados

static r1_main_status_t main_st;
static r1_aux_status_t aux_st;
static TickType_t last_seen[R1_NODE_COUNT];
static bool have_status[R1_NODE_COUNT];
static volatile int stream_hz = STREAM_HZ_DEFAULT;

// Llamado desde la tarea de r1_link
static void on_msg(r1_node_t from, uint8_t type, const void *msg, size_t len) {
  switch (type) {
    case R1_MSG_ACK: {
      const r1_ack_t *a = (const r1_ack_t *)msg;
      const ack_item_t item = { .from = from, .ack_seq = a->ack_seq, .result = a->result };
      xQueueSend(ack_queue, &item, 0);
      break;
    }
    case R1_MSG_TEST_CHUNK:
      if (from == R1_NODE_MAIN) {
        xQueueSend(chunk_queue, msg, 0);
      }
      break;
    case R1_MSG_MAIN_STATUS:
      if (from == R1_NODE_MAIN) {
        xSemaphoreTake(st_lock, portMAX_DELAY);
        memcpy(&main_st, msg, sizeof(main_st));
        last_seen[from] = xTaskGetTickCount();
        have_status[from] = true;
        xSemaphoreGive(st_lock);
      }
      break;
    case R1_MSG_AUX_STATUS:
      if (from == R1_NODE_AUX) {
        xSemaphoreTake(st_lock, portMAX_DELAY);
        memcpy(&aux_st, msg, sizeof(aux_st));
        last_seen[from] = xTaskGetTickCount();
        have_status[from] = true;
        xSemaphoreGive(st_lock);
      }
      break;
    default:
      break;
  }
}

r1_result_t host_send_cmd(r1_node_t node, r1_cmd_t cmd, r1_joint_t joint, float a, float b) {
  return host_send_cmd_ex(node, cmd, joint, 0, a, b, 0.0f, 0.0f);
}

r1_result_t host_send_cmd_ex(r1_node_t node, r1_cmd_t cmd, r1_joint_t joint, uint8_t sub, float a,
                             float b, float c, float d) {
  for (int attempt = 0; attempt <= R1_ACK_RETRIES; attempt++) {
    r1_cmd_msg_t m = { .cmd = (uint8_t)cmd, .joint = (uint8_t)joint, .sub = sub,
                       .a = a, .b = b, .c = c, .d = d };
    uint8_t seq;
    xQueueReset(ack_queue);   // Descarta ACK viejos (de intentos anteriores ya vencidos)
    if (r1_link_send(node, R1_MSG_CMD, &m, sizeof(m), &seq) != ESP_OK) {
      vTaskDelay(pdMS_TO_TICKS(R1_ACK_TIMEOUT_MS));
      continue;
    }
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(R1_ACK_TIMEOUT_MS);
    ack_item_t item;
    while (true) {
      const TickType_t now = xTaskGetTickCount();
      if ((int32_t)(deadline - now) <= 0) {
        break;
      }
      if (xQueueReceive(ack_queue, &item, deadline - now) != pdTRUE) {
        break;
      }
      if (item.from == node && item.ack_seq == seq) {
        return (r1_result_t)item.result;
      }
    }
    ESP_LOGW(TAG, "Sin ACK del nodo %d (intento %d)", node, attempt + 1);
  }
  return R1_RES_TIMEOUT;
}

r1_result_t host_fetch_chunk(uint16_t idx, r1_test_chunk_t *out) {
  r1_result_t r = R1_RES_TIMEOUT;
  for (int attempt = 0; attempt < 3; attempt++) {
    xQueueReset(chunk_queue);
    r = host_send_cmd(R1_NODE_MAIN, R1_CMD_TEST_FETCH, 0, (float)idx, 0.0f);
    if (r != R1_RES_OK) {
      if (r != R1_RES_TIMEOUT) {
        return r;   // busy / bad_arg: no tiene sentido reintentar
      }
      continue;
    }
    // El MAIN manda la parte antes del ACK: ya deberia estar en la cola
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(30);
    while (true) {
      const TickType_t now = xTaskGetTickCount();
      if ((int32_t)(deadline - now) <= 0 || xQueueReceive(chunk_queue, out, deadline - now) != pdTRUE) {
        break;
      }
      if (out->chunk == idx) {
        return R1_RES_OK;
      }
    }
    r = R1_RES_TIMEOUT;
  }
  return r;
}

void host_get_main_status(r1_main_status_t *s) {
  xSemaphoreTake(st_lock, portMAX_DELAY);
  *s = main_st;
  xSemaphoreGive(st_lock);
}

void host_get_aux_status(r1_aux_status_t *s) {
  xSemaphoreTake(st_lock, portMAX_DELAY);
  *s = aux_st;
  xSemaphoreGive(st_lock);
}

bool host_node_online(r1_node_t node) {
  xSemaphoreTake(st_lock, portMAX_DELAY);
  const bool on = have_status[node] &&
                  xTaskGetTickCount() - last_seen[node] < pdMS_TO_TICKS(NODE_OFFLINE_MS);
  xSemaphoreGive(st_lock);
  return on;
}

void host_set_stream_hz(int hz) {
  stream_hz = hz < 0 ? 0 : (hz > STREAM_HZ_MAX ? STREAM_HZ_MAX : hz);
}

static int bit(uint8_t v, uint8_t mask) {
  return (v & mask) ? 1 : 0;
}

void host_print_status(void) {
  const bool mon = host_node_online(R1_NODE_MAIN);
  const bool aon = host_node_online(R1_NODE_AUX);
  r1_main_status_t m;
  r1_aux_status_t x;
  xSemaphoreTake(st_lock, portMAX_DELAY);
  m = main_st;
  x = aux_st;
  xSemaphoreGive(st_lock);

  pc_printf("ST main=%d aux=%d ref_main=%d ref_aux=%d "
            "base=%.2f hombro=%.2f codo=%.2f codo_obj=%.2f carrito=%.2f carrito_obj=%.2f "
            "pwm_base=%d pwm_hombro=%d mov_base=%d mov_hombro=%d mov_codo=%d mov_carrito=%d "
            "tool=%d pump=%d fc_base=%d fc_hombro=%d fc_codo=%d fc_c1=%d fc_c2=%d fc_ventosa=%d",
            mon, aon, bit(m.flags, R1_FLAG_REFERENCED), bit(x.flags, R1_FLAG_REFERENCED),
            m.base_deg, m.shoulder_deg, m.elbow_deg, m.elbow_target_deg, x.cart_mm,
            x.cart_target_mm, m.base_duty, m.shoulder_duty, bit(m.flags, R1_FLAG_MOVING_0),
            bit(m.flags, R1_FLAG_MOVING_1), bit(m.flags, R1_FLAG_MOVING_2),
            bit(x.flags, R1_FLAG_MOVING_0), bit(x.flags, R1_FLAG_TOOL_ON),
            bit(x.flags, R1_FLAG_PUMP_ON), bit(m.fc_mask, R1_FC_MAIN_BASE),
            bit(m.fc_mask, R1_FC_MAIN_SHOULDER), bit(m.fc_mask, R1_FC_MAIN_ELBOW),
            bit(x.fc_mask, R1_FC_AUX_CART_1), bit(x.fc_mask, R1_FC_AUX_CART_2),
            bit(x.fc_mask, R1_FC_AUX_VENTOSA));
  // Segunda linea con lo agregado en v4 (la PC la junta con la anterior)
  pc_printf("SX cnt_base=%ld cnt_hombro=%ld u_base=%.2f u_hombro=%.2f ref_base=%.3f "
            "ref_hombro=%.3f obj_base=%.3f obj_hombro=%.3f modo_base=%s modo_hombro=%s "
            "test=%s test_tipo=%s test_junta=%s test_id=%u test_n=%u test_marcas=%u "
            "test_motivo=%s test_dt=%u pasos_codo=%ld seek_codo=%ld pasos_carrito=%ld "
            "seek_carrito=%ld",
            (long)m.base_counts, (long)m.shoulder_counts, m.base_u, m.shoulder_u, m.base_ref,
            m.shoulder_ref, m.base_target, m.shoulder_target,
            r1_dc_mode_name((r1_dc_mode_t)m.base_mode),
            r1_dc_mode_name((r1_dc_mode_t)m.shoulder_mode),
            r1_test_state_name((r1_test_state_t)m.test_state),
            r1_test_name((r1_test_t)m.test_type), r1_joint_name((r1_joint_t)m.test_joint),
            m.test_id, m.test_n, m.test_marks, r1_test_reason_name((r1_test_reason_t)m.test_reason),
            m.test_dt_ms, (long)m.elbow_steps, (long)m.elbow_seek_steps, (long)x.cart_steps,
            (long)x.cart_seek_steps);
}

// Heartbeat, cambios de enlace, eventos, cambios de FC y estado periodico
static void host_task(void *arg) {
  bool online[R1_NODE_COUNT] = { 0 };
  uint8_t ev_seq[R1_NODE_COUNT] = { 0 };
  bool ev_init[R1_NODE_COUNT] = { 0 };
  int fc_prev[R1_NODE_COUNT] = { -1, -1, -1 };
  TickType_t last_hb = 0, last_st = 0;

  while (1) {
    const TickType_t now = xTaskGetTickCount();

    if (now - last_hb >= pdMS_TO_TICKS(R1_HEARTBEAT_MS)) {
      last_hb = now;
      r1_heartbeat_t hb;
      r1_link_send(R1_NODE_MAIN, R1_MSG_HEARTBEAT, &hb, sizeof(hb), NULL);
      r1_link_send(R1_NODE_AUX, R1_MSG_HEARTBEAT, &hb, sizeof(hb), NULL);
    }

    for (int n = R1_NODE_MAIN; n <= R1_NODE_AUX; n++) {
      const bool on = host_node_online((r1_node_t)n);
      const char *name = n == R1_NODE_MAIN ? "MAIN" : "AUX";
      if (on != online[n]) {
        online[n] = on;
        pc_printf("LINK %s %d", name, on ? 1 : 0);
      }
      if (!on) {
        continue;
      }
      uint8_t seq, ev, fc;
      xSemaphoreTake(st_lock, portMAX_DELAY);
      if (n == R1_NODE_MAIN) {
        seq = main_st.event_seq; ev = main_st.event; fc = main_st.fc_mask;
      } else {
        seq = aux_st.event_seq; ev = aux_st.event; fc = aux_st.fc_mask;
      }
      xSemaphoreGive(st_lock);

      if (!ev_init[n]) {
        ev_init[n] = true;   // No repetir el ultimo evento viejo al conectarse
        ev_seq[n] = seq;
      } else if (seq != ev_seq[n]) {
        ev_seq[n] = seq;
        pc_printf("EV %s %s", name,
                  n == R1_NODE_MAIN ? r1_main_event_name((r1_main_event_t)ev)
                                    : r1_aux_event_name((r1_aux_event_t)ev));
      }
      if (fc != fc_prev[n]) {
        fc_prev[n] = fc;
        if (n == R1_NODE_MAIN) {
          pc_printf("FC MAIN base=%d hombro=%d codo=%d", bit(fc, R1_FC_MAIN_BASE),
                    bit(fc, R1_FC_MAIN_SHOULDER), bit(fc, R1_FC_MAIN_ELBOW));
        } else {
          pc_printf("FC AUX c1=%d c2=%d ventosa=%d", bit(fc, R1_FC_AUX_CART_1),
                    bit(fc, R1_FC_AUX_CART_2), bit(fc, R1_FC_AUX_VENTOSA));
        }
      }
    }

    const int hz = stream_hz;
    if (hz > 0 && now - last_st >= pdMS_TO_TICKS(1000 / hz)) {
      last_st = now;
      host_print_status();
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

esp_err_t host_link_start(void) {
  ack_queue = xQueueCreate(8, sizeof(ack_item_t));
  chunk_queue = xQueueCreate(2, sizeof(r1_test_chunk_t));
  st_lock = xSemaphoreCreateMutex();
  if (ack_queue == NULL || chunk_queue == NULL || st_lock == NULL) {
    return ESP_ERR_NO_MEM;
  }
  esp_err_t err = r1_link_init(R1_NODE_HOST, on_msg);
  if (err != ESP_OK) {
    return err;
  }
  if (xTaskCreate(host_task, "host", HOST_TASK_STACK, NULL, HOST_TASK_PRIORITY, NULL) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }
  return ESP_OK;
}
