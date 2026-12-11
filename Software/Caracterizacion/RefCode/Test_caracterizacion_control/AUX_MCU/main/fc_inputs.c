#include "fc_inputs.h"

#include "esp_timer.h"

#include "aux_config.h"

static const gpio_num_t fc_pins[FC_COUNT] = { PIN_FC1, PIN_FC2, PIN_FC_VENTOSA };

#define DEBOUNCE_TICKS ((FC_DEBOUNCE_MS + FC_POLL_MS - 1) / FC_POLL_MS)

static volatile bool fc_state[FC_COUNT];
static int fc_cnt[FC_COUNT];
static esp_timer_handle_t fc_timer;

static bool read_raw(fc_id_t id) {
  return gpio_get_level(fc_pins[id]) == FC_ACTIVE_LEVEL;
}

// El estado cambia solo si la lectura cruda se mantiene distinta durante FC_DEBOUNCE_MS
static void poll_cb(void *arg) {
  for (int i = 0; i < FC_COUNT; i++) {
    const bool raw = read_raw((fc_id_t)i);
    if (raw == fc_state[i]) {
      fc_cnt[i] = 0;
    } else if (++fc_cnt[i] >= DEBOUNCE_TICKS) {
      fc_state[i] = raw;
      fc_cnt[i] = 0;
    }
  }
}

esp_err_t limits_init(void) {
  // FC del carrito: entrada con pull-up interno siempre
  gpio_config_t io = {
    .pin_bit_mask = (1ULL << PIN_FC1) | (1ULL << PIN_FC2),
    .mode = GPIO_MODE_INPUT,
    .pull_up_en = GPIO_PULLUP_ENABLE,
    .pull_down_en = GPIO_PULLDOWN_DISABLE,
    .intr_type = GPIO_INTR_DISABLE,
  };
  esp_err_t err = gpio_config(&io);
  if (err != ESP_OK) {
    return err;
  }

  // FC de la ventosa: pull-up interno configurable
  io.pin_bit_mask = 1ULL << PIN_FC_VENTOSA;
  io.pull_up_en = FC_VENTOSA_PULLUP ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
  err = gpio_config(&io);
  if (err != ESP_OK) {
    return err;
  }

  for (int i = 0; i < FC_COUNT; i++) {
    fc_state[i] = read_raw((fc_id_t)i);
    fc_cnt[i] = 0;
  }

  const esp_timer_create_args_t args = { .callback = poll_cb, .name = "fc" };
  err = esp_timer_create(&args, &fc_timer);
  if (err != ESP_OK) {
    return err;
  }
  return esp_timer_start_periodic(fc_timer, FC_POLL_MS * 1000);
}

bool limits_get(fc_id_t id) {
  return id < FC_COUNT ? fc_state[id] : false;
}

gpio_num_t limits_pin(fc_id_t id) {
  return id < FC_COUNT ? fc_pins[id] : GPIO_NUM_NC;
}
