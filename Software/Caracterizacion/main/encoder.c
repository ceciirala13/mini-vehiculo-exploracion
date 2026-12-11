/**
 * @file encoder.c
 * @brief Encoder del motor bajo prueba en el PCNT (ver encoder.h).
 */

#include "encoder.h"

#include "app_config.h"
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"

static const char *TAG = "ENCODER";

#define ENC_HIGH_LIMIT 30000
#define ENC_LOW_LIMIT  -30000

static pcnt_unit_handle_t s_unit;

esp_err_t encoder_init(void) {
  // Toma los pines (GPIO43 es TX del UART0 despues del log de la ROM)
  gpio_reset_pin(TEST_ENC_A);
  gpio_reset_pin(TEST_ENC_B);

  pcnt_unit_config_t ucfg = {
    .low_limit = ENC_LOW_LIMIT,
    .high_limit = ENC_HIGH_LIMIT,
    .flags.accum_count = 1,   // Sigue contando mas alla del limite de 16 bits del hardware
  };
  esp_err_t e = pcnt_new_unit(&ucfg, &s_unit);
  if (e != ESP_OK) return e;

  pcnt_glitch_filter_config_t filter = { .max_glitch_ns = ENC_GLITCH_NS };
  e = pcnt_unit_set_glitch_filter(s_unit, &filter);
  if (e != ESP_OK) return e;

  // x4: el canal A cuenta flancos de A segun el nivel de B y el canal B al reves
  pcnt_chan_config_t ca = { .edge_gpio_num = TEST_ENC_A, .level_gpio_num = TEST_ENC_B };
  pcnt_chan_config_t cb = { .edge_gpio_num = TEST_ENC_B, .level_gpio_num = TEST_ENC_A };
  pcnt_channel_handle_t ha = NULL, hb = NULL;
  e = pcnt_new_channel(s_unit, &ca, &ha);
  if (e != ESP_OK) return e;
  e = pcnt_new_channel(s_unit, &cb, &hb);
  if (e != ESP_OK) return e;
  pcnt_channel_set_edge_action(ha, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  pcnt_channel_set_level_action(ha, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  pcnt_channel_set_edge_action(hb, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  pcnt_channel_set_level_action(hb, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

  // El encoder tiene sus pull-ups; las internas son de respaldo
  gpio_pullup_en(TEST_ENC_A);
  gpio_pullup_en(TEST_ENC_B);

  // accum_count necesita los limites como watch points
  e = pcnt_unit_add_watch_point(s_unit, ENC_HIGH_LIMIT);
  if (e != ESP_OK) return e;
  e = pcnt_unit_add_watch_point(s_unit, ENC_LOW_LIMIT);
  if (e != ESP_OK) return e;
  e = pcnt_unit_enable(s_unit);
  if (e != ESP_OK) return e;
  e = pcnt_unit_clear_count(s_unit);
  if (e != ESP_OK) return e;
  e = pcnt_unit_start(s_unit);
  if (e != ESP_OK) return e;
  ESP_LOGI(TAG, "A=GPIO%d B=GPIO%d", TEST_ENC_A, TEST_ENC_B);
  return ESP_OK;
}

void encoder_reset(void) {
  pcnt_unit_clear_count(s_unit);
}

int32_t encoder_get_count(void) {
  int c = 0;
  pcnt_unit_get_count(s_unit, &c);
  return (int32_t)c;
}
