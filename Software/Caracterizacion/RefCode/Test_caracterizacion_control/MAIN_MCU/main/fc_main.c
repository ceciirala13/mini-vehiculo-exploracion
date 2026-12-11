#include "fc_main.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "main_config.h"

static const char *TAG = "fc";

static const gpio_num_t pins[] = { FC_PIN_BASE, FC_PIN_SHOULDER, FC_PIN_ELBOW };
static const uint8_t bits[] = { R1_FC_MAIN_BASE, R1_FC_MAIN_SHOULDER, R1_FC_MAIN_ELBOW };
static const char *const names[] = { "base", "hombro", "codo" };
#define N (sizeof(pins) / sizeof(pins[0]))

static volatile uint8_t mask;

static void fc_task(void *arg) {
  int raw[N];
  TickType_t since[N];
  for (size_t i = 0; i < N; i++) {
    raw[i] = gpio_get_level(pins[i]) == FC_ACTIVE_LEVEL;
    since[i] = xTaskGetTickCount();
    if (raw[i]) {
      mask |= bits[i];
    }
  }
  while (1) {
    const TickType_t now = xTaskGetTickCount();
    for (size_t i = 0; i < N; i++) {
      const int pressed = gpio_get_level(pins[i]) == FC_ACTIVE_LEVEL;
      if (pressed != raw[i]) {
        raw[i] = pressed;
        since[i] = now;
        continue;
      }
      const bool shown = (mask & bits[i]) != 0;
      if (pressed != shown && now - since[i] >= pdMS_TO_TICKS(FC_DEBOUNCE_MS)) {
        mask = pressed ? (mask | bits[i]) : (mask & ~bits[i]);
        ESP_LOGI(TAG, "%s: %s", names[i], pressed ? "PRESIONADO" : "libre");
      }
    }
    vTaskDelay(pdMS_TO_TICKS(FC_POLL_MS));
  }
}

esp_err_t fc_main_init(void) {
  uint64_t m = 0;
  for (size_t i = 0; i < N; i++) {
    m |= 1ULL << pins[i];
  }
  const gpio_config_t in = {
    .pin_bit_mask = m,
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_ENABLE,
  };
  esp_err_t err = gpio_config(&in);
  if (err != ESP_OK) {
    return err;
  }
  return xTaskCreate(fc_task, "fc", 2560, NULL, 5, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

uint8_t fc_main_mask(void) {
  return mask;
}
