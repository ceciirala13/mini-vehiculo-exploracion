#include "actuators.h"

#include <math.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "aux_config.h"
#include "l298n.h"

static const char *TAG = "act";

typedef struct {
  const char *name;
  l298n_t drv;
  act_status_t st;
} actuator_t;

static actuator_t act[ACT_COUNT] = {
  [ACT_TOOL] = {
    .name = "herramienta",
    .drv = { .pin_in1 = PIN_TOOL_IN3, .pin_in2 = PIN_TOOL_IN4,
             .ch_in1 = TOOL_CH_IN3, .ch_in2 = TOOL_CH_IN4, .timer_num = ACT_LEDC_TIMER },
    .st = { .on = false, .pct = TOOL_PCT_DEFAULT, .dir = TOOL_DIR_DEFAULT },
  },
  [ACT_PUMP] = {
    .name = "bomba",
    .drv = { .pin_in1 = PIN_PUMP_IN1, .pin_in2 = PIN_PUMP_IN2,
             .ch_in1 = PUMP_CH_IN1, .ch_in2 = PUMP_CH_IN2, .timer_num = ACT_LEDC_TIMER },
    .st = { .on = false, .pct = PUMP_PCT_DEFAULT, .dir = PUMP_DIR_DEFAULT },
  },
};

static SemaphoreHandle_t lock;

// Llamar con lock tomado
static void apply(actuator_t *a) {
  if (!a->st.on) {
    l298n_stop(&a->drv);
    return;
  }
  const int u = (int)lroundf(a->st.pct * L298N_SPEED_MAX / 100.0f);
  l298n_set_speed(&a->drv, a->st.dir ? u : -u);
}

static uint32_t clamp_pct(uint32_t pct) {
  if (pct < ACT_PCT_MIN) {
    return ACT_PCT_MIN;
  }
  return pct > ACT_PCT_MAX ? ACT_PCT_MAX : pct;
}

esp_err_t actuators_init(void) {
  lock = xSemaphoreCreateMutex();
  if (lock == NULL) {
    return ESP_ERR_NO_MEM;
  }

  // Primero como GPIO en bajo y sin pull-ups, para que nada arranque antes de configurar el PWM
  uint64_t mask = 0;
  for (int i = 0; i < ACT_COUNT; i++) {
    mask |= (1ULL << act[i].drv.pin_in1) | (1ULL << act[i].drv.pin_in2);
  }
  const gpio_config_t io = {
    .pin_bit_mask = mask,
    .mode = GPIO_MODE_OUTPUT,
    .pull_up_en = GPIO_PULLUP_DISABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
  };
  esp_err_t err = gpio_config(&io);
  if (err != ESP_OK) {
    return err;
  }
  for (int i = 0; i < ACT_COUNT; i++) {
    gpio_set_level(act[i].drv.pin_in1, 0);
    gpio_set_level(act[i].drv.pin_in2, 0);
  }

  for (int i = 0; i < ACT_COUNT; i++) {
    act[i].st.pct = clamp_pct(act[i].st.pct);
    err = l298n_init(&act[i].drv);   // Arranca detenido
    if (err != ESP_OK) {
      return err;
    }
  }
  return ESP_OK;
}

void act_set_on(act_id_t id, bool on) {
  if (id >= ACT_COUNT) {
    return;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  act[id].st.on = on;
  apply(&act[id]);
  xSemaphoreGive(lock);
  ESP_LOGI(TAG, "%s %s", act[id].name, on ? "ON" : "OFF");
}

void act_set_pct(act_id_t id, uint32_t pct) {
  if (id >= ACT_COUNT) {
    return;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  act[id].st.pct = clamp_pct(pct);
  apply(&act[id]);
  xSemaphoreGive(lock);
}

void act_set_dir(act_id_t id, int dir) {
  if (id >= ACT_COUNT) {
    return;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  act[id].st.dir = dir ? 1 : 0;
  apply(&act[id]);
  xSemaphoreGive(lock);
}

void act_get(act_id_t id, act_status_t *st) {
  if (id >= ACT_COUNT) {
    return;
  }
  xSemaphoreTake(lock, portMAX_DELAY);
  *st = act[id].st;
  xSemaphoreGive(lock);
}

void act_stop_all(void) {
  for (int i = 0; i < ACT_COUNT; i++) {
    act_set_on((act_id_t)i, false);
  }
}
