#include "encoder.h"

#define ENCODER_HIGH_LIMIT 10000
#define ENCODER_LOW_LIMIT  -10000
#define ENCODER_GLITCH_NS  1000

esp_err_t encoder_init(encoder_t *e) {
  esp_err_t err;

  // accum_count: al llegar a un limite el driver acumula el valor y el conteo sigue
  pcnt_unit_config_t unit_config = {
    .high_limit = ENCODER_HIGH_LIMIT,
    .low_limit = ENCODER_LOW_LIMIT,
    .flags.accum_count = true,
  };
  err = pcnt_new_unit(&unit_config, &e->unit);
  if (err != ESP_OK) {
    return err;
  }

  pcnt_glitch_filter_config_t filter_config = {
    .max_glitch_ns = ENCODER_GLITCH_NS,
  };
  err = pcnt_unit_set_glitch_filter(e->unit, &filter_config);
  if (err != ESP_OK) {
    return err;
  }

  pcnt_chan_config_t chan_a_config = {
    .edge_gpio_num = e->pin_a,
    .level_gpio_num = e->pin_b,
  };
  pcnt_channel_handle_t chan_a = NULL;
  err = pcnt_new_channel(e->unit, &chan_a_config, &chan_a);
  if (err != ESP_OK) {
    return err;
  }

  pcnt_chan_config_t chan_b_config = {
    .edge_gpio_num = e->pin_b,
    .level_gpio_num = e->pin_a,
  };
  pcnt_channel_handle_t chan_b = NULL;
  err = pcnt_new_channel(e->unit, &chan_b_config, &chan_b);
  if (err != ESP_OK) {
    return err;
  }

  // Cuadratura x4: cuenta ambos flancos de A y de B
  err = pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
  if (err != ESP_OK) {
    return err;
  }
  err = pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  if (err != ESP_OK) {
    return err;
  }
  err = pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
  if (err != ESP_OK) {
    return err;
  }
  err = pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
  if (err != ESP_OK) {
    return err;
  }

  // accum_count necesita watch points en los limites para detectar el desborde
  err = pcnt_unit_add_watch_point(e->unit, ENCODER_LOW_LIMIT);
  if (err != ESP_OK) {
    return err;
  }
  err = pcnt_unit_add_watch_point(e->unit, ENCODER_HIGH_LIMIT);
  if (err != ESP_OK) {
    return err;
  }

  err = pcnt_unit_enable(e->unit);
  if (err != ESP_OK) {
    return err;
  }
  err = pcnt_unit_clear_count(e->unit);
  if (err != ESP_OK) {
    return err;
  }
  return pcnt_unit_start(e->unit);
}

esp_err_t encoder_reset(encoder_t *e) {
  return pcnt_unit_clear_count(e->unit);
}

int encoder_get_count(encoder_t *e) {
  int count = 0;
  pcnt_unit_get_count(e->unit, &count);
  return count;
}
