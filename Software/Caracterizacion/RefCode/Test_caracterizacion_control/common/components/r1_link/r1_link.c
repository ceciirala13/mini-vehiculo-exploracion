#include "r1_link.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "r1_link";

#define RX_QUEUE_LEN    16
#define RX_TASK_STACK   4096
#define RX_TASK_PRIO    8

typedef struct {
  r1_node_t from;
  uint8_t len;
  uint8_t data[R1_MAX_MSG_LEN];
} rx_item_t;

static QueueHandle_t rx_queue;
static r1_link_rx_cb_t rx_cb;
static r1_node_t self_node;
static uint8_t macs[R1_NODE_COUNT][6];
static uint8_t seq_counter;
static portMUX_TYPE seq_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t rx_dropped;

// Se ejecuta en la tarea del WiFi: solo validar el remitente y copiar
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  if (info == NULL || data == NULL || len <= 0 || len > R1_MAX_MSG_LEN) {
    return;
  }
  for (int n = 0; n < R1_NODE_COUNT; n++) {
    if (n == self_node || memcmp(info->src_addr, macs[n], 6) != 0) {
      continue;
    }
    // MAIN y AUX solo aceptan al HOST
    if (self_node != R1_NODE_HOST && n != R1_NODE_HOST) {
      return;
    }
    rx_item_t item = { .from = (r1_node_t)n, .len = (uint8_t)len };
    memcpy(item.data, data, len);
    if (xQueueSend(rx_queue, &item, 0) != pdTRUE) {
      rx_dropped++;
    }
    return;
  }
}

static void rx_task(void *arg) {
  rx_item_t item;
  while (1) {
    if (xQueueReceive(rx_queue, &item, portMAX_DELAY) != pdTRUE) {
      continue;
    }
    const uint8_t type = r1_msg_check(item.data, item.len);
    if (type == 0) {
      ESP_LOGW(TAG, "Mensaje invalido de nodo %d (%u bytes); revisar R1_PROTO_VERSION", item.from,
               item.len);
      continue;
    }
    if (rx_cb != NULL) {
      rx_cb(item.from, type, item.data, item.len);
    }
  }
}

static esp_err_t add_peer(r1_node_t n) {
  esp_now_peer_info_t peer = {
    .channel = R1_WIFI_CHANNEL,
    .ifidx = WIFI_IF_STA,
    .encrypt = false,
  };
  memcpy(peer.peer_addr, macs[n], 6);
  return esp_now_add_peer(&peer);
}

esp_err_t r1_link_init(r1_node_t self, r1_link_rx_cb_t cb) {
  self_node = self;
  rx_cb = cb;
  for (int n = 0; n < R1_NODE_COUNT; n++) {
    r1_node_mac((r1_node_t)n, macs[n]);
  }

  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);
  ESP_ERROR_CHECK(esp_netif_init());
  err = esp_event_loop_create_default();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    return err;
  }

  wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
  ESP_ERROR_CHECK(esp_wifi_init(&cfg));
  ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
  ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
  ESP_ERROR_CHECK(esp_wifi_start());
  ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));   // Sin ahorro de energia: menor latencia
  ESP_ERROR_CHECK(esp_wifi_set_channel(R1_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE));

  rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(rx_item_t));
  if (rx_queue == NULL) {
    return ESP_ERR_NO_MEM;
  }
  if (xTaskCreate(rx_task, "r1_link", RX_TASK_STACK, NULL, RX_TASK_PRIO, NULL) != pdPASS) {
    return ESP_ERR_NO_MEM;
  }

  ESP_ERROR_CHECK(esp_now_init());
  ESP_ERROR_CHECK(esp_now_register_recv_cb(on_recv));

  if (self == R1_NODE_HOST) {
    ESP_ERROR_CHECK(add_peer(R1_NODE_MAIN));
    ESP_ERROR_CHECK(add_peer(R1_NODE_AUX));
  } else {
    ESP_ERROR_CHECK(add_peer(R1_NODE_HOST));
  }

  r1_log_own_mac(self == R1_NODE_HOST ? "HOST" : (self == R1_NODE_MAIN ? "MAIN" : "AUX"));
  ESP_LOGI(TAG, "ESP-NOW listo en el canal %d", R1_WIFI_CHANNEL);
  return ESP_OK;
}

esp_err_t r1_link_send(r1_node_t to, r1_msg_type_t type, void *msg, size_t len, uint8_t *seq_out) {
  if ((unsigned)to >= R1_NODE_COUNT || to == self_node || msg == NULL || len < sizeof(r1_hdr_t) ||
      len > R1_MAX_MSG_LEN) {
    return ESP_ERR_INVALID_ARG;
  }
  taskENTER_CRITICAL(&seq_lock);
  const uint8_t seq = ++seq_counter;
  taskEXIT_CRITICAL(&seq_lock);

  r1_hdr_init((r1_hdr_t *)msg, type, seq);
  if (seq_out != NULL) {
    *seq_out = seq;
  }
  return esp_now_send(macs[to], (const uint8_t *)msg, len);
}
