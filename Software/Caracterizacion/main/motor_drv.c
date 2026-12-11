/**
 * @file motor_drv.c
 * @brief DRV8873H del motor bajo prueba (ver motor_drv.h).
 */

#include "motor_drv.h"

#include <math.h>

#include "app_config.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "MOTOR";

#define MCPWM_RESOLUTION_HZ 1000000

static mcpwm_cmpr_handle_t s_cmpr[2];
static mcpwm_gen_handle_t s_gen[2];
static uint32_t s_period;

static esp_err_t check(esp_err_t e) {
  if (e != ESP_OK) {
    ESP_LOGE(TAG, "MCPWM: %s", esp_err_to_name(e));
  }
  return e;
}

esp_err_t motor_drv_init(void) {
  // El otro puente: deshabilitado (Hi-Z) y con las entradas en bajo
  gpio_config_t io = {
    .pin_bit_mask = (1ULL << OTHER_PIN_DISABLE) | (1ULL << OTHER_PIN_IN1) | (1ULL << OTHER_PIN_IN2) |
                    (1ULL << TEST_PIN_DISABLE),
    .mode = GPIO_MODE_OUTPUT,
  };
  esp_err_t e = gpio_config(&io);
  if (e != ESP_OK) {
    return e;
  }
  gpio_set_level(OTHER_PIN_DISABLE, 1);
  gpio_set_level(OTHER_PIN_IN1, 0);
  gpio_set_level(OTHER_PIN_IN2, 0);
  gpio_set_level(TEST_PIN_DISABLE, 1);   // Habilitado recien con el freno puesto

  s_period = MCPWM_RESOLUTION_HZ / MOTOR_PWM_FREQ_HZ;
  mcpwm_timer_handle_t timer;
  mcpwm_timer_config_t tcfg = {
    .group_id = 0,
    .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
    .resolution_hz = MCPWM_RESOLUTION_HZ,
    .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    .period_ticks = s_period,
  };
  if (check(mcpwm_new_timer(&tcfg, &timer)) != ESP_OK) return ESP_FAIL;

  mcpwm_oper_handle_t oper;
  mcpwm_operator_config_t ocfg = { .group_id = 0 };
  if (check(mcpwm_new_operator(&ocfg, &oper)) != ESP_OK) return ESP_FAIL;
  if (check(mcpwm_operator_connect_timer(oper, timer)) != ESP_OK) return ESP_FAIL;

  const gpio_num_t pins[2] = { TEST_PIN_IN1, TEST_PIN_IN2 };
  for (int i = 0; i < 2; i++) {
    mcpwm_comparator_config_t ccfg = { .flags.update_cmp_on_tez = true };
    if (check(mcpwm_new_comparator(oper, &ccfg, &s_cmpr[i])) != ESP_OK) return ESP_FAIL;
    mcpwm_comparator_set_compare_value(s_cmpr[i], 0);
    mcpwm_generator_config_t gcfg = { .gen_gpio_num = pins[i] };
    if (check(mcpwm_new_generator(oper, &gcfg, &s_gen[i])) != ESP_OK) return ESP_FAIL;
    // Alto al empezar el periodo, bajo en la comparacion: duty = compare / periodo
    mcpwm_generator_set_action_on_timer_event(
        s_gen[i], MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                               MCPWM_GEN_ACTION_HIGH));
    mcpwm_generator_set_action_on_compare_event(
        s_gen[i], MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmpr[i],
                                                 MCPWM_GEN_ACTION_LOW));
  }
  if (check(mcpwm_timer_enable(timer)) != ESP_OK) return ESP_FAIL;
  if (check(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP)) != ESP_OK) return ESP_FAIL;

  motor_drv_brake();
  gpio_set_level(TEST_PIN_DISABLE, 0);
  vTaskDelay(pdMS_TO_TICKS(2));   // t(WAKE) del DRV8873
  ESP_LOGI(TAG, "%s: IN1=GPIO%d IN2=GPIO%d DISABLE=GPIO%d, %d Hz (otro puente deshabilitado)",
           TEST_MOTOR_NAME, TEST_PIN_IN1, TEST_PIN_IN2, TEST_PIN_DISABLE, MOTOR_PWM_FREQ_HZ);
  return ESP_OK;
}

void motor_drv_set_pct(float pct) {
  if (!(pct == pct)) {   // NaN
    pct = 0.0f;
  }
  if (pct > 100.0f) pct = 100.0f;
  if (pct < -100.0f) pct = -100.0f;
  if (pct == 0.0f) {
    mcpwm_generator_set_force_level(s_gen[0], 0, true);
    mcpwm_generator_set_force_level(s_gen[1], 0, true);
    return;
  }
  const int on = pct > 0.0f ? 0 : 1;   // Entrada con PWM
  const uint32_t ticks = (uint32_t)(fabsf(pct) / 100.0f * (float)s_period);
  mcpwm_comparator_set_compare_value(s_cmpr[on], ticks);
  mcpwm_generator_set_force_level(s_gen[1 - on], 0, true);
  if (ticks >= s_period) {
    mcpwm_generator_set_force_level(s_gen[on], 1, true);
  } else {
    mcpwm_generator_set_force_level(s_gen[on], -1, true);   // Libera: sigue el PWM
  }
}

void motor_drv_brake(void) {
  mcpwm_generator_set_force_level(s_gen[0], 1, true);
  mcpwm_generator_set_force_level(s_gen[1], 1, true);
}
